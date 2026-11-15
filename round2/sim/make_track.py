"""Builds a Round-2-like test course (guessed geometry) for sim.cpp, plus a PNG preview.

Sections in order: start, zig-zag, loop, parallel lines, dashed lines, four circles,
inverted (white on black), finish. Units: mm.

usage: python3 sim/make_track.py sim/course.txt [variant]
"""
import math
import sys

STEP = 2.0
variant = int(sys.argv[2]) if len(sys.argv) > 2 else 0

pts = []          # main path
tags = []         # per point: section name
x, y, th = 0.0, 0.0, 0.0


def add(tag):
    pts.append((x, y))
    tags.append(tag)


def straight(L, tag):
    global x, y
    n = max(1, int(L / STEP))
    for _ in range(n):
        x += STEP * math.cos(th)
        y += STEP * math.sin(th)
        add(tag)


def arc(r, ang_deg, tag):
    global x, y, th
    ang = math.radians(ang_deg)
    L = abs(ang) * r
    n = max(1, int(L / STEP))
    for _ in range(n):
        th += ang / n
        x += (L / n) * math.cos(th)
        y += (L / n) * math.sin(th)
        add(tag)


add("start")
straight(300, "start")
# zig-zag: sharp corners
zz = 100 if variant == 0 else 120
straight(100, "zig")
for i in range(5):
    arc(8, zz if i % 2 == 0 else -zz, "zig")
    straight(140, "zig")
arc(8, -zz / 2 if True else 0, "zig")
straight(150, "zig")
# first loop
# teardrop loop: the exit crosses the entry line
straight(250, "loop")
arc(150, -300, "loop")
straight(450, "loop")
arc(200, 90, "bend")
straight(150, "bend")
# parallel lines (main path is the centreline; paint is two offset lines)
straight(700, "par")
straight(150, "post")
# dashed lines on a gentle S
arc(400, 40, "dash")
arc(400, -40, "dash")
straight(200, "dash")
straight(100, "post")
arc(200, -60, "bend")
straight(100, "bend")
# four circles centred on the path
circ_start = len(pts)
straight(900, "circ")
straight(100, "post")
arc(200, -150, "bend")
straight(100, "bend")
inv_start = len(pts)
straight(600, "inv")
arc(250, -90, "inv")
straight(300, "inv")
inv_end = len(pts)
straight(300, "finish")

# ---- paint ----
strokes = []
cur = []


def flush():
    global cur
    if len(cur) > 1:
        strokes.append(cur)
    cur = []


s_along = 0.0
par_off = 32.0 if variant == 0 else 40.0
par_pts = ([], [])
for i, (px, py) in enumerate(pts):
    t = tags[i]
    if i > 0:
        s_along += math.hypot(px - pts[i - 1][0], py - pts[i - 1][1])
    if t == "par":
        flush()
        # direction
        j = min(i + 1, len(pts) - 1)
        k = max(i - 1, 0)
        dx, dy = pts[j][0] - pts[k][0], pts[j][1] - pts[k][1]
        d = math.hypot(dx, dy) or 1
        nx, ny = -dy / d, dx / d
        # lines split from the centre over the first 100 mm and rejoin over the last 100 mm
        idx = [q for q in range(len(tags)) if tags[q] == "par"]
        a = (i - idx[0]) * STEP
        b = (idx[-1] - i) * STEP
        off = par_off * min(1.0, a / 100.0, b / 100.0)
        par_pts[0].append((px + nx * off, py + ny * off))
        par_pts[1].append((px - nx * off, py - ny * off))
        continue
    if t == "dash":
        idx0 = tags.index("dash")
        a = (i - idx0) * STEP
        if (a % 80.0) >= 40.0:   # 40 mm paint, 40 mm gap
            flush()
            continue
    cur.append((px, py))
flush()
strokes.append(par_pts[0])
strokes.append(par_pts[1])

# four circles of radius 90 mm centred on the path, 200 mm apart
circles = []
for c in range(4):
    i = circ_start + int((150 + c * 200) / STEP)
    cx, cy = pts[i]
    circ = [(cx + 90 * math.cos(a / 90 * 2 * math.pi), cy + 90 * math.sin(a / 90 * 2 * math.pi)) for a in range(91)]
    strokes.append(circ)
    circles.append((cx, cy))

# inverted area: bounding box of the inverted section, padded
# black band ~240 mm wide along the inverted section (union of squares)
invs = [(px - 120, py - 120, px + 120, py + 120) for px, py in pts[inv_start:inv_end:20]]

with open(sys.argv[1], "w") as f:
    f.write("P 0 0 0\n")
    f.write(f"M {len(pts)}\n" + "\n".join(f"{a:.1f} {b:.1f}" for a, b in pts) + "\n")
    for s in strokes:
        f.write(f"S {len(s)}\n" + "\n".join(f"{a:.1f} {b:.1f}" for a, b in s) + "\n")
    for r in invs:
        f.write("I %.1f %.1f %.1f %.1f\n" % r)

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9, 9))
    for r in invs:
        ax.add_patch(plt.Rectangle((r[0], r[1]), r[2] - r[0], r[3] - r[1], color="black"))
    for s in strokes:
        ax.plot([p[0] for p in s], [p[1] for p in s], "-", color="0.3", lw=2)
    ax.plot([p[0] for p in pts], [p[1] for p in pts], ":", color="tab:blue", lw=0.6)
    ax.set_aspect("equal")
    fig.savefig(sys.argv[1].replace(".txt", ".png"), dpi=80)
except Exception as e:  # noqa
    print("no preview:", e)
print("points", len(pts), "length %.0f mm" % s_along)
