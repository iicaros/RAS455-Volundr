"""Hot-wire slicer for rotationally symmetric parts.

Machine (see server.py for the numbers):
  - the wire is horizontal, along Y; X moves it toward / away from the plate centre,
    Z moves it up / down
  - the turntable (A) spins the foam about a vertical axis

The part's outer surface is reduced to a profile R(h): radius vs height above the
lowest wire position. One pass puts the wire above the stock, traces x = R(h) down
the profile on the +X side (cutting off everything beyond it, through the whole
block), exits sideways at the bottom, and returns around the outside. The plate then
turns 360/N degrees and the next pass runs. After N passes each horizontal slice is an
N-sided polygon around the true circle.

Wire moves through foam run at the cut speed; moves through air run at travel speed.
To know which is which, the remaining foam is tracked as one convex polygon per
height level and clipped after every pass.
"""

import math
import struct

# ---------------------------------------------------------------- STL --------

def read_stl(data: bytes):
    """Return a list of triangles ((x,y,z), (x,y,z), (x,y,z)) from binary or ASCII STL."""
    if len(data) >= 84:
        n = struct.unpack_from("<I", data, 80)[0]
        if 84 + 50 * n == len(data):
            tris = []
            for i in range(n):
                v = struct.unpack_from("<12f", data, 84 + 50 * i)
                tris.append((v[3:6], v[6:9], v[9:12]))
            return tris
    text = data.decode("ascii", errors="replace")
    verts = []
    for line in text.splitlines():
        parts = line.split()
        if len(parts) == 4 and parts[0].lower() == "vertex":
            verts.append(tuple(float(p) for p in parts[1:]))
    if not verts or len(verts) % 3:
        raise ValueError("not a readable STL file")
    return [tuple(verts[i:i + 3]) for i in range(0, len(verts), 3)]


def profile_from_mesh(tris, dh):
    """Outer radius vs height, about the vertical axis through the XY bounding-box centre.

    Returns (heights, radii, info). radii[j] is the largest radius of the mesh anywhere
    in the band [h_j - dh/2, h_j + dh/2], so straight wire moves between samples never
    cut into the part.
    """
    xs = [p[0] for t in tris for p in t]
    ys = [p[1] for t in tris for p in t]
    zs = [p[2] for t in tris for p in t]
    cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    z0, height = min(zs), max(zs) - min(zs)
    if height <= 0:
        raise ValueError("model is flat")

    n = int(math.ceil(height / dh)) + 1
    heights = [min(j * dh, height) for j in range(n)]
    radii = [0.0] * n

    def r(p):
        return math.hypot(p[0] - cx, p[1] - cy)

    for tri in tris:
        pts = [(p[0], p[1], p[2] - z0) for p in tri]
        lo, hi = min(p[2] for p in pts), max(p[2] for p in pts)
        j0 = max(0, int(math.floor((lo + dh / 2) / dh)))
        j1 = min(n - 1, int(math.ceil((hi - dh / 2) / dh)) + 1)
        for j in range(j0, j1 + 1):
            b0, b1 = heights[j] - dh / 2, heights[j] + dh / 2
            if hi < b0 or lo > b1:
                continue
            # Radius is convex, so its max over the triangle clipped to the band is
            # at a vertex of the clipped polygon: corners inside the band, or where
            # an edge crosses the band's top or bottom plane.
            best = radii[j]
            for p in pts:
                if b0 <= p[2] <= b1:
                    best = max(best, r(p))
            for a, b in ((pts[0], pts[1]), (pts[1], pts[2]), (pts[2], pts[0])):
                if a[2] == b[2]:
                    continue
                for plane in (b0, b1):
                    t = (plane - a[2]) / (b[2] - a[2])
                    if 0 <= t <= 1:
                        best = max(best, r((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))))
            radii[j] = best

    max_r = max(radii)
    return heights, radii, {"height": height, "max_radius": max_r, "triangles": len(tris)}


# ------------------------------------------------------- foam tracking -------

def clip(poly, ux, uy, d):
    """Keep the part of convex polygon poly with p . u <= d."""
    out = []
    n = len(poly)
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        da, db = a[0] * ux + a[1] * uy - d, b[0] * ux + b[1] * uy - d
        if da <= 0:
            out.append(a)
        if (da < 0) != (db < 0) and da != db:
            t = da / (da - db)
            out.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
    return out


def area(poly):
    return abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(poly, poly[1:] + poly[:1]))) / 2


def support(poly, ux, uy):
    """How far the polygon reaches in direction u (-inf if empty)."""
    return max((p[0] * ux + p[1] * uy for p in poly), default=-math.inf)


def pass_order(n):
    """Coarse-to-fine order of pass indices: 0, n/2, n/4, 3n/4, ... so early passes
    take the big slabs and later ones only shave."""
    order, seen = [], set()
    step = n
    while step >= 1:
        for k in range(0, n, step):
            if k not in seen:
                seen.add(k)
                order.append(k)
        step //= 2
    order += [k for k in range(n) if k not in seen]
    return order


# ------------------------------------------------------------- planner -------

def plan_cut(stl_bytes, *, machine, units="mm", scale=1.0, fit=False, passes=40,
             kerf_in=0.03, offcut_pause_in=0.3, dh_in=0.025, part_off=True):
    """Build a cut plan.

    part_off: finish with a horizontal cut at the lowest wire height that frees the
    part from the stock below it. The part then sits half a kerf above that height,
    so the part-off cut only melts foam beneath it.

    machine: dict with
        spi_x, spi_z        steps per inch
        steps_per_rev       A steps per plate revolution
        xc_steps            X step position with the wire over the plate centre
        z_low_steps         lowest wire Z position (steps) = bottom of the cut zone
        cut_height_in       usable stock height above z_low (inches)
        stock_w_in          stock width along machine X at the load angle (inches)
        stock_d_in          stock depth along the wire (machine Y) (inches)
        stock_h_in          stock height above the plate (inches; for the summary)
        placement_tol_in    how far off-centre the stock may sit, each way (inches)
        x_max_steps         X soft max
        z_max_steps         Z soft max
        cut_speed, travel_speed   steps/s
    """
    m = machine
    if m["steps_per_rev"] % passes:
        raise ValueError(f"passes must divide {m['steps_per_rev']} (plate steps per turn)")

    tris = read_stl(stl_bytes)
    unit_in = {"mm": 1 / 25.4, "in": 1.0, "cm": 1 / 2.54}[units]

    # Size from the vertices first (radius is convex, so its max is at a vertex),
    # so a model that can't fit is rejected before the slow profile step.
    xs = [p[0] for t in tris for p in t]
    ys = [p[1] for t in tris for p in t]
    zs = [p[2] for t in tris for p in t]
    cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    height_in = (max(zs) - min(zs)) * unit_in
    radius_in = max(math.hypot(x - cx, y - cy) for x, y in zip(xs, ys)) * unit_in
    if height_in <= 0 or radius_in <= 0:
        raise ValueError("model is flat")
    tol = m.get("placement_tol_in", 0.0)
    hx, hy = m["stock_w_in"] / 2, m["stock_d_in"] / 2
    half_in = min(hx, hy)                      # largest circle inside the stock
    safe_r = half_in - tol                     # fits even with the stock off-centre
    if safe_r <= 0:
        raise ValueError(f"the stock is too small: with up to {tol:g} in placement error "
                         "nothing is guaranteed to fit")
    half_kerf = kerf_in / 2
    lift = half_kerf if part_off else 0.0      # part bottom above the lowest wire
    room = m["cut_height_in"] - lift           # height available for the part
    if fit:
        # As big as fits: the full cuttable height, and the diameter that is safe even
        # with the stock up to the placement tolerance off-centre.
        scale = 0.999 * min(room / height_in, safe_r / radius_in)
    if height_in * scale > room + 1e-6:
        raise ValueError(f"part is {height_in * scale:.2f} in tall; only {m['cut_height_in']:.2f} in "
                         "of the stock can be cut. Check the model units, scale it down, or use Fit.")
    k = unit_in * scale
    heights, radii, info = profile_from_mesh(tris, dh_in / k)
    heights = [h * k + lift for h in heights]
    radii = [r * k for r in radii]
    height_in, radius_in = info["height"] * k, info["max_radius"] * k
    part_top_in = height_in + lift

    warnings, errors = [], []
    if part_top_in > m["cut_height_in"] + 1e-6:
        errors.append(f"part is {height_in:.2f} in tall; only {m['cut_height_in']:.2f} in "
                      "of the stock can be cut. Scale it down or use Fit.")
    if radius_in > half_in + 1e-6:
        warnings.append(f"part is {2 * radius_in:.2f} in across, wider than the "
                        f"{2 * half_in:g} in stock: it will have flat sides.")
    elif radius_in > safe_r + 1e-6:
        warnings.append(f"part is {2 * radius_in:.2f} in across; with the stock up to {tol:g} in "
                        f"off-centre only {2 * safe_r:.2f} in is guaranteed, so a side may come out flat.")

    stock_top_in = m["cut_height_in"]
    clear_in = 0.3                                            # above the stock top
    corner_in = math.hypot(hx + tol, hy + tol)                # off-centre block's corner reach
    x_out_in = corner_in + 0.3                                # outside the spinning stock
    z_clear_in = stock_top_in + clear_in
    air_margin = 0.1     # treat foam as this much bigger than modelled before going fast

    # Top-off: if there is stock above the part, the first pass starts with a
    # horizontal cut across the whole block just above the part (the kerf melts down
    # to the part's top), then pauses so the slab can be lifted off. After that no
    # foam is left above the part.
    top_off = stock_top_in - part_top_in > kerf_in + 0.05
    z_top_in = part_top_in + half_kerf
    # Height the passes start and end at: 0.5 in above the part. Without a top-off the
    # stock is (nearly) no taller than the part, so also stay clear of its top.
    z_pass_in = part_top_in + 0.5 if top_off else max(z_clear_in, part_top_in + 0.5)

    # Wire path for one pass, as (offset from plate centre, height), both inches.
    if top_off:
        # Nothing above the part: drop straight down beside its top through air.
        path = [(x_out_in, z_pass_in), (radii[-1] + half_kerf, z_pass_in)]
    else:
        # Above the part the profile is 0: the wire cuts down the centre line, which
        # clears the stock above the part within the first opposite pair of passes.
        path = [(x_out_in, z_pass_in), (half_kerf, z_pass_in), (half_kerf, stock_top_in + air_margin)]
        h = stock_top_in
        while h > part_top_in + 1e-9:
            path.append((half_kerf, h))
            h -= dh_in
    for h, r in reversed(list(zip(heights, radii))):
        path.append((r + half_kerf, h))
    # Exit level with the part's bottom, so the move splits into a short cut and fast
    # travel once the wire is out of the foam.
    path.append((x_out_in, heights[0]))
    path.append((x_out_in, z_pass_in))

    # Foam model: one convex polygon per path level. Start from every place the block
    # can be (placed square to the frame, up to tol off-centre), up to just above the
    # stock top. Polygons are in the plate's frame at the start of the cut.
    level_h = sorted({round(p[1], 6) for p in path})
    sx, sy = hx + tol + 0.05, hy + tol + 0.05
    square = [(sx, sy), (-sx, sy), (-sx, -sy), (sx, -sy)]
    # With a top-off, everything above the part's top is gone before the first pass.
    foam_top = part_top_in if top_off else stock_top_in + air_margin
    foam = {h: (list(square) if h <= foam_top + 1e-9 else []) for h in level_h}

    def in_foam(theta, a, b):
        """Could the wire (with its kerf, plus a margin) touch foam moving from a to b?
        A move down onto a level only reaches that level's top surface, so for
        vertical moves the lower end's level doesn't count."""
        ux, uy = math.cos(theta), math.sin(theta)
        lo, hi = min(a[1], b[1]), max(a[1], b[1])
        off = min(a[0], b[0]) - half_kerf - air_margin
        if hi - lo < 1e-9:
            levels = [round(lo, 6)]
        else:
            levels = [h for h in level_h if lo + 1e-9 < h <= hi + 1e-9]
        return any(support(foam[h], ux, uy) > off for h in levels)

    def split_horizontal(theta, a, b):
        """Split a horizontal move at the foam edge so the air part runs fast."""
        if abs(a[1] - b[1]) > 1e-9:
            return [(a, b)]
        edge = support(foam[round(a[1], 6)], math.cos(theta), math.sin(theta)) + half_kerf + air_margin
        lo, hi = min(a[0], b[0]), max(a[0], b[0])
        if not (lo < edge < hi):
            return [(a, b)]
        mid = (edge, a[1])
        return [(a, mid), (mid, b)]

    def to_steps(pt):
        return (int(round(m["xc_steps"] + pt[0] * m["spi_x"])),
                int(round(m["z_low_steps"] + pt[1] * m["spi_z"])))

    def straight_segs(pts):
        """Segments for a list of ((x, z) inches, cutting) points; returns (segs, s, cut_s)."""
        segs, t, cut_t = [], 0.0, 0.0
        prev_steps = to_steps(pts[0][0])
        for pt, cutting in pts[1:]:
            speed = m["cut_speed"] if cutting else m["travel_speed"]
            bx, bz = to_steps(pt)
            dom = max(abs(bx - prev_steps[0]), abs(bz - prev_steps[1]))
            if dom == 0:
                continue
            segs.append((bx, bz, speed))
            t += dom / speed
            if cutting:
                cut_t += dom / speed
            prev_steps = (bx, bz)
        return segs, t, cut_t

    # Plate at its load angle (the first pass's), so the wire crosses the block's width.
    reach = hx + tol + half_kerf + air_margin
    top_segs, top_s, top_cut_s = [], 0.0, 0.0
    if top_off:
        top_segs, top_s, top_cut_s = straight_segs([
            ((x_out_in, z_pass_in), False), ((x_out_in, z_top_in), False), ((reach, z_top_in), False),
            ((-reach, z_top_in), True), ((-x_out_in, z_top_in), False),
            # The cut slab is still on the block: cross back over its top.
            ((-x_out_in, z_clear_in), False), ((x_out_in, z_clear_in), False),
            ((x_out_in, z_pass_in), False)])

    a_step = m["steps_per_rev"] // passes
    plan_passes = []
    total_s = 0.0
    a_prev = 0
    order = pass_order(passes)
    assert order[0] == 0          # the top-off runs at the load angle
    for idx in order:
        theta = -2 * math.pi * idx / passes          # wire direction in the foam's frame
        ux, uy = math.cos(theta), math.sin(theta)
        segs, cut_s, prev = [], 0.0, path[0]
        prev_steps = to_steps(prev)
        for pt in path[1:]:
            for a, b in split_horizontal(theta, prev, pt):
                cutting = in_foam(theta, a, b)
                speed = m["cut_speed"] if cutting else m["travel_speed"]
                bx, bz = to_steps(b)
                dom = max(abs(bx - prev_steps[0]), abs(bz - prev_steps[1]))
                if dom == 0:
                    continue
                segs.append((bx, bz, speed))
                dur = dom / speed
                total_s += dur
                if cutting:
                    cut_s += dur
                prev_steps = (bx, bz)
            prev = pt

        # Remove what this pass cut off, and note the deepest slab for offcut pauses.
        deepest = 0.0
        for h in level_h:
            if not foam[h]:
                continue
            r = next((x for x, hh in path if round(hh, 6) == h and x < x_out_in), None)
            if r is None:
                continue
            surface = r - half_kerf             # the wire melts kerf/2 either side
            before = support(foam[h], ux, uy)
            deepest = max(deepest, before - surface)
            foam[h] = clip(foam[h], ux, uy, surface)
            if len(foam[h]) < 3 or area(foam[h]) < 1e-6:
                foam[h] = []
        entry = {
            "index": idx,
            "a_offset": idx * a_step,
            "segments": segs,
            "cut_seconds": cut_s,
            "pause_after": offcut_pause_in > 0 and deepest >= offcut_pause_in,
        }
        if top_off and not plan_passes:
            entry["top_off"] = {"segments": top_segs, "z_in": z_top_in, "cut_seconds": top_cut_s}
            entry["cut_seconds"] += top_cut_s
            total_s += top_s
        plan_passes.append(entry)
        total_s += abs(idx * a_step - a_prev) / m["travel_speed"]   # plate turn
        a_prev = idx * a_step

    # Part-off: turn the plate back square to the frame, then run the wire straight
    # across the block at the lowest wire height, freeing the part from the uncut base.
    # Only the stock's width (plus margins) is cut at cut speed; the rest is travel.
    if part_off:
        segs, t, cut_s = straight_segs([
            ((x_out_in, z_pass_in), False), ((x_out_in, 0.0), False), ((reach, 0.0), False),
            ((-reach, 0.0), True), ((-x_out_in, 0.0), False), ((-x_out_in, z_pass_in), False),
            ((x_out_in, z_pass_in), False)])
        total_s += t
        total_s += abs(a_prev) / m["travel_speed"]         # plate back to 0
        plan_passes.append({"index": None, "label": "part-off", "a_offset": 0, "segments": segs,
                            "cut_seconds": cut_s, "pause_after": False})

    # Every target must sit inside the soft limits.
    for p in plan_passes:
        for x, z, _ in p.get("top_off", {}).get("segments", []) + p["segments"]:
            if not (0 <= x <= m["x_max_steps"] and 0 <= z <= m["z_max_steps"]):
                errors.append(f"path leaves the machine's travel (X {x}, Z {z} steps)")
                break
        else:
            continue
        break

    entry = to_steps(path[0])
    return {
        "ok": not errors,
        "errors": errors,
        "warnings": warnings,
        "scale": scale,
        "units": units,
        "height_in": height_in,
        "diameter_in": 2 * radius_in,
        "passes": passes,
        "degrees_per_pass": 360 / passes,
        "kerf_in": kerf_in,
        "part_off": part_off,
        "top_off": top_off,
        "part_lift_in": lift,
        "profile": [[round(h, 4), round(r, 4)] for h, r in zip(heights, radii)],
        "stock": {"half_in": half_in, "half_x_in": hx, "half_y_in": hy,
                  "size_in": [m["stock_w_in"], m["stock_d_in"], m["stock_h_in"]],
                  "cut_height_in": m["cut_height_in"]},
        "pauses": sum(p["pause_after"] for p in plan_passes) + top_off,
        "segments": sum(len(p["segments"]) for p in plan_passes) + len(top_segs),
        "estimate_s": total_s,
        "entry_steps": entry,
        "clear_box_steps": {"x_lo": int(m["xc_steps"] - x_out_in * m["spi_x"]),
                            "x_hi": entry[0], "z_hi": entry[1]},
        "pass_list": plan_passes,
    }
