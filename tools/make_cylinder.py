"""Write a cylinder STL (inches) for test cuts.

    python tools/make_cylinder.py out.stl --diameter 4 --height 3
"""
import argparse
import math
import struct

ap = argparse.ArgumentParser()
ap.add_argument("out")
ap.add_argument("--diameter", type=float, default=4.0)
ap.add_argument("--height", type=float, default=3.0)
ap.add_argument("--segments", type=int, default=180)
a = ap.parse_args()

r, h, n = a.diameter / 2, a.height, a.segments
ring = [(r * math.cos(2 * math.pi * i / n), r * math.sin(2 * math.pi * i / n)) for i in range(n)]
tris = []
for i in range(n):
    (x0, y0), (x1, y1) = ring[i], ring[(i + 1) % n]
    tris += [((x0, y0, 0), (x1, y1, 0), (x1, y1, h)), ((x0, y0, 0), (x1, y1, h), (x0, y0, h)),
             ((0, 0, 0), (x1, y1, 0), (x0, y0, 0)), ((0, 0, h), (x0, y0, h), (x1, y1, h))]
with open(a.out, "wb") as f:
    f.write(b"cylinder".ljust(80, b" ") + struct.pack("<I", len(tris)))
    for t in tris:
        f.write(struct.pack("<12fH", 0, 0, 0, *t[0], *t[1], *t[2], 0))
print(f"{a.out}: {a.diameter} in x {a.height} in cylinder, {len(tris)} triangles")
