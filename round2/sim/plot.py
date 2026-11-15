"""usage: python3 sim/plot.py course.txt trace.csv out.png [xmin xmax ymin ymax]"""
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
strokes, main, inv = [], [], []
tok = open(sys.argv[1]).read().split()
i = 0
while i < len(tok):
    t = tok[i]
    if t in ("M", "S"):
        n = int(tok[i + 1]); v = [(float(tok[i + 2 + 2 * k]), float(tok[i + 3 + 2 * k])) for k in range(n)]
        (main.extend(v) if t == "M" else strokes.append(v)); i += 2 + 2 * n
    elif t == "I":
        inv.append([float(a) for a in tok[i + 1:i + 5]]); i += 5
    elif t == "P":
        i += 4
    else:
        i += 1
tr = [list(map(float, l.split(","))) for l in open(sys.argv[2])]
fig, ax = plt.subplots(figsize=(10, 10))
for r in inv:
    ax.add_patch(plt.Rectangle((r[0], r[1]), r[2] - r[0], r[3] - r[1], color="black"))
for s in strokes:
    ax.plot([p[0] for p in s], [p[1] for p in s], "-", color="0.5", lw=3)
ax.plot([p[1] for p in tr], [p[2] for p in tr], "-", color="tab:red", lw=1)
ax.plot(tr[-1][1], tr[-1][2], "o", color="tab:red")
if len(sys.argv) > 4:
    a = list(map(float, sys.argv[4:8])); ax.set_xlim(a[0], a[1]); ax.set_ylim(a[2], a[3])
ax.set_aspect("equal")
fig.savefig(sys.argv[3], dpi=70)
