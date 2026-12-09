"""G-code for the foam cutter: written by the slicer, streamed by the server.

The Arduino never sees G-code. The server parses each line here and turns it into
the firmware's simple commands (Q = coordinated X+Z line, G A = plate turn).

Dialect (a small, standard subset):
    G20 / G90            inches, absolute (the only modes supported)
    G0 X Z [F]           travel move: wire in air, runs at travel speed unless F given
    G1 X Z F             cutting move; F is feed along the path in inches/min
    G0 A                 turn the plate to A degrees, relative to where it was when
                         the job started (A0 = start orientation)
    M0 [; message]       pause until the operator confirms (e.g. remove an offcut)
    M2                   end of program
    ; ...                comment
X and Z are machine coordinates in inches from home (the page's readout).
"""

import math
import re

WORD_RE = re.compile(r"([A-Z])\s*(-?\d+(?:\.\d*)?|-?\.\d+)")


# ------------------------------------------------------------- writing ------

def to_gcode(plan, machine, name="part"):
    m = machine
    spi_x, spi_z = m["spi_x"], m["spi_z"]
    deg_per_step = 360 / m["steps_per_rev"]

    def xz(xs, zs):
        return f"X{xs / spi_x:.4f} Z{zs / spi_z:.4f}"

    est = plan["estimate_s"]
    out = [
        f"; RAS455 foam cutter: {name}",
        f"; part {plan['height_in']:.3f} in tall x {plan['diameter_in']:.3f} in diameter "
        f"(scale {plan['scale']:.4f}, model units {plan['units']})",
        f"; {plan['passes']} passes of {plan['degrees_per_pass']:g} deg, kerf {plan['kerf_in']:g} in"
        + (", first cutting off the stock above the part" if plan.get("top_off") else "")
        + (", then a part-off cut" if plan.get("part_off") else ""),
        f"; estimated time {int(est // 3600)} h {int(est % 3600 // 60)} min, "
        f"{plan['pauses']} offcut pauses",
        f"; cut speed {m['cut_speed']} steps/s, travel {m['travel_speed']} steps/s",
        "G20 G90",
    ]
    def moves(segs, pos):
        px, pz = pos
        for x, z, speed in segs:
            dom = max(abs(x - px), abs(z - pz))
            if dom == 0:
                continue
            length = math.hypot((x - px) / spi_x, (z - pz) / spi_z)
            feed = length / (dom / speed) * 60           # in/min along the path
            code = "G1" if speed < m["travel_speed"] else "G0"
            out.append(f"{code} {xz(x, z)} F{feed:.4f}")
            px, pz = x, z
        return px, pz

    entry = plan["entry_steps"]
    n = sum(1 for p in plan["pass_list"] if not p.get("label"))
    i = 0
    for p in plan["pass_list"]:
        if p.get("label"):
            out.append(f"; {p['label']}: frees the part from the stock below it")
        else:
            i += 1
            out.append(f"; pass {i}/{n}")
        out.append(f"G0 {xz(*entry)}")
        out.append(f"G0 A{p['a_offset'] * deg_per_step:.2f}")
        pos = entry
        if p.get("top_off"):
            out.append(f"; top-off: cut across the block {p['top_off']['z_in']:.3f} in above the lowest wire, just over the part")
            pos = moves(p["top_off"]["segments"], pos)
            out.append("M0 ; lift off the top offcut, then continue")
        moves(p["segments"], pos)
        if p["pause_after"]:
            out.append("M0 ; remove the offcut, then continue")
    out.append(f"G0 {xz(*entry)}")
    out.append("M2")
    return "\n".join(out) + "\n"


# ------------------------------------------------------------- reading ------

class GcodeError(ValueError):
    pass


def parse(text):
    """Return a list of ops:
        ("move", lineno, x_in or None, z_in or None, feed_in_per_min or None, is_cut)
        ("rotate", lineno, a_deg)
        ("pause", lineno, message)
        ("end", lineno)
    """
    ops = []
    for lineno, raw in enumerate(text.splitlines(), 1):
        line, _, comment = raw.partition(";")
        line = re.sub(r"\(.*?\)", "", line).strip().upper()
        if not line:
            continue
        words = WORD_RE.findall(line)
        if not words or "".join(f"{a}{b}" for a, b in words).replace(" ", "") != line.replace(" ", ""):
            raise GcodeError(f"line {lineno}: can't read '{raw.strip()}'")
        vals = {}
        codes = []
        for letter, num in words:
            if letter in "GM":
                codes.append(f"{letter}{int(float(num))}")
            else:
                vals[letter] = float(num)
        unknown = set(vals) - {"X", "Z", "A", "F"}
        if unknown:
            raise GcodeError(f"line {lineno}: unsupported axis/word {sorted(unknown)}")
        for c in codes:
            if c in ("G20", "G90"):
                continue
            if c in ("G21", "G91"):
                raise GcodeError(f"line {lineno}: {c} not supported (use G20 inches, G90 absolute)")
            if c in ("G0", "G1"):
                if "A" in vals:
                    if "X" in vals or "Z" in vals:
                        raise GcodeError(f"line {lineno}: turn the plate (A) on its own line")
                    ops.append(("rotate", lineno, vals["A"]))
                elif "X" in vals or "Z" in vals:
                    if c == "G1" and "F" not in vals:
                        raise GcodeError(f"line {lineno}: G1 needs a feed (F, in/min)")
                    ops.append(("move", lineno, vals.get("X"), vals.get("Z"), vals.get("F"), c == "G1"))
            elif c in ("M0", "M1"):
                ops.append(("pause", lineno, comment.strip() or "paused"))
            elif c in ("M2", "M30"):
                ops.append(("end", lineno))
            else:
                raise GcodeError(f"line {lineno}: {c} not supported")
    return ops
