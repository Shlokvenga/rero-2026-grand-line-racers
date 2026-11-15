"""Real Round 2 track, measured from the organisers' photo (rectified, assuming 3 x 1220 mm panels,
board 2440 x 3660 mm). Board coords: u = right, v = down (mm). Sim coords: x = u, y = -v.
Route: start marker -> zig-zag -> loop -> fork (right branch) -> dead end -> dashes -> U -> circles
(left, right, left) -> inverted strip -> rectangle -> start marker.

usage: python3 sim/make_real.py sim/real.txt [start]      start = start | fork | dash | circ | inv
"""
import math, sys
STEP = 4.0

def seg(a, b):
    n = max(1, int(math.dist(a, b) / STEP))
    return [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n + 1)]

def poly(pts):
    out = []
    for a, b in zip(pts, pts[1:]):
        s = seg(a, b)
        out += s if not out else s[1:]
    return out

def arc(c, r0, a0, a1, r1=None):
    """angles in degrees, math convention in sim coords (y up): on the board, angle a is at (c.u + r cos a, c.v - r sin a)"""
    r1 = r0 if r1 is None else r1
    L = abs(math.radians(a1 - a0)) * max(r0, r1)
    n = max(2, int(L / STEP))
    out = []
    for i in range(n + 1):
        t = i / n
        a = math.radians(a0 + (a1 - a0) * t)
        r = r0 + (r1 - r0) * t
        out.append((c[0] + r * math.cos(a), c[1] - r * math.sin(a)))
    return out

def join(*parts):
    out = []
    for p in parts:
        out += p if not out else p[1:]
    return out

START = (1690, 925)      # real Start: axle still inside the inverted strip, sensor bar at its exit (stream + first log lines)
TOPR = (2180, 300)
# --- main solid line from the start marker to the dead end before the dashes ---
zig = [(2180, 300), (2165, 1220), (2310, 1390), (2010, 1550), (2300, 1720), (2010, 1900), (2290, 2050),
       (2010, 2220), (2140, 2320), (2135, 3050)]
LC = (2130, 3265)                       # loop centre, outer radius 150
a_in = 115.0
p_in = (LC[0] + 150 * math.cos(math.radians(a_in)), LC[1] - 150 * math.sin(math.radians(a_in)))
loop_outer = arc(LC, 150, a_in, 360)    # down the left side, bottom, up the right side
loop_inner = arc((2195, 3265), 85, 0, 180)   # over the top, curling in; ends at (2110,3265) heading down
FORK = (1520, 3255)
A = [FORK, (1390, 3120), (220, 3150)]
part1 = join(poly([START, (1690, 690), (680, 690), (690, 305)] + zig + [p_in]), loop_outer, loop_inner, poly([(2110, 3265), (2110, 3255), FORK]), poly(A))
# --- dashes (u = 215), bottom to top ---
dashes = [(3045, 2920), (2790, 2650), (2540, 2410), (2300, 2170), (2050, 1930), (1794, 1650), (1510, 1380)]
# --- solid from the last dash to the circles ---
UL, UR, LL, LR = (1390, 2347), (1690, 2347), (1345, 2650), (1660, 2652)
part3 = join(poly([(215, 1255), (215, 1050)]), arc((402, 1050), 188, 180, 0), poly([(590, 1050), (580, 2495), (1390, 2497)]))
# route through the circles: UL bottom -> UL right (kiss) -> UR left -> UR top
circ_route = join(arc(UL, 150, 270, 360), arc(UR, 150, 180, 90))
part4 = poly([(1690, 2197), (1690, 940)])

main = join(part1, poly([(220, 3150), (215, 3045), (215, 1255)]), part3, circ_route, part4)

strokes = [part1]
for a, b in dashes:
    strokes.append(poly([(215, a), (215, b)]))
strokes.append(part3)
for c, r in ((UL, 150), (UR, 150), (LL, 150), (LR, 155)):
    strokes.append(arc(c, r, 0, 360))
strokes.append(poly([(1690, 2197), START]))
# fork left branch (dead-end stub) and the decoy parallel line
strokes.append(poly([FORK, (1400, 3400), (1330, 3415)]))
strokes.append(poly([(1190, 3415), (720, 3415), (540, 3250)]))
inv = (1560, 810, 1820, 2040)

starts = {
    "start": (START[0], START[1], 90.0),
    "zig": (2170, 900, -90.0),
    "loop": (2137, 2700, -90.0),
    "fork": (1800, 3255, 180.0),
    "dash": (700, 3138, 180.0),
    "u": (215, 1300, 90.0),
    "circ": (800, 2496, 0.0),
    "inv": (1690, 2150, 90.0),
}
which = sys.argv[2] if len(sys.argv) > 2 else "start"
su, sv, sth = starts[which]

def f(p):
    return "%.1f %.1f" % (p[0], -p[1])

with open(sys.argv[1], "w") as fo:
    fo.write("P %.1f %.1f %.4f\n" % (su, -sv, math.radians(sth)))
    fo.write("M %d\n" % len(main) + "\n".join(f(p) for p in main) + "\n")
    for s in strokes:
        fo.write("S %d\n" % len(s) + "\n".join(f(p) for p in s) + "\n")
    fo.write("I %.1f %.1f %.1f %.1f\n" % (inv[0], -inv[3], inv[2], -inv[1]))
    fo.write("B 0 -3660 2440 0\n")      # board; outside it the floor reads dark

L = sum(math.dist(a, b) for a, b in zip(main, main[1:]))
def along(pt):
    i = min(range(len(main)), key=lambda k: math.dist(main[k], pt))
    return sum(math.dist(a, b) for a, b in zip(main[:i + 1], main[1:i + 1]))
if which == "start":
    print("lap length %.0f mm" % L)
    for name, pt in [("corner 1", (1690, 690)), ("corner 2", (680, 690)), ("corner 3", (690, 305)), ("corner 4", (2180, 300)), ("zigzag first kink", (2165, 1220)), ("tip 1", (2310, 1390)), ("tip 3", (2300, 1720)), ("tip 6", (2010, 2220)), ("zigzag end", (2140, 2320)), ("loop entry", p_in),
                     ("fork", FORK), ("dead end", (220, 3150)), ("last dash end", (215, 1380)),
                     ("circles entry", (1390, 2497)), ("circles exit", (1690, 2197)), ("strip in", (1690, 2040)),
                     ("strip out", (1690, 810))]:
        print("  %-20s %6.0f mm" % (name, along(pt)))
try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(7, 10))
    ax.add_patch(plt.Rectangle((inv[0], -inv[3]), inv[2] - inv[0], inv[3] - inv[1], color="black"))
    for s in strokes:
        ax.plot([p[0] for p in s], [-p[1] for p in s], "-", color="0.3", lw=2)
    ax.plot([p[0] for p in main], [-p[1] for p in main], ":", color="tab:blue", lw=0.8)
    ax.set_aspect("equal"); ax.set_xlim(0, 2440); ax.set_ylim(-3660, 0)
    fig.savefig(sys.argv[1].replace(".txt", ".png"), dpi=70)
except Exception as e:
    print("no preview:", e)
