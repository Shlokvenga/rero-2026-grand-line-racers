"""Run your controller on the practice tracks.

    python run.py                  both practice tracks
    python run.py lagoon_run       one track (a name in tracks/ or a path to your own .json)
    python run.py --seed 7         repeat the exact same noise every time
    python run.py --no-plot        skip the pictures in runs/
    python run.py --check          what the GitHub check runs on every push

DO NOT EDIT. Only controller.py and answers.yaml are read by the final grader.
"""
import argparse
import glob
import importlib.util
import json
import os
import sys

from island import Track, answers, rules, run, team_id

HERE = os.path.dirname(os.path.abspath(__file__))


def load_controller(path):
    spec = importlib.util.spec_from_file_location("controller", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.control


def plot(track, res, out):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return print("   (pip install matplotlib to get a picture of each run)")
    import numpy as np
    fr = (np.arange(track.n) + 0.5) / track.n
    fig, ax = plt.subplots(figsize=(8, 7))
    ax.plot(*np.vstack([track.a, track.a[:1]]).T, color="0.75", lw=3, label="path")
    for kind, col in (("shade", "tab:green"), ("sand", "goldenrod"), ("gap", "white")):
        m = np.array([track.zone(f, kind) for f in fr])
        if m.any():
            ax.scatter(track.a[m, 0], track.a[m, 1], s=14, color=col, edgecolors="0.4" if kind == "gap" else "none",
                       linewidths=0.3, label=kind, zorder=2)
    ax.plot(*np.array(res["path"]).T, color="tab:red", lw=1, label="your bot", zorder=3)
    ax.scatter(*track.a[0], color="k", marker="^", s=90, label="start", zorder=4)
    ax.set_aspect("equal")
    ax.legend(loc="upper right")
    ax.set_title("%s: %s" % (track.name, "lap in %.2f s" % res["time"] if res["finished"] else
                             "stopped at %d%%" % (100 * res["progress"])))
    os.makedirs(os.path.dirname(out), exist_ok=True)
    fig.savefig(out, dpi=80)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("tracks", nargs="*")
    ap.add_argument("--seed", type=int)
    ap.add_argument("--no-plot", action="store_true")
    ap.add_argument("--check", action="store_true")
    a = ap.parse_args()

    team = team_id()
    print("Isla ReRo practice run. Team id: %s" % team)
    if team == "demo":
        print("  (no git remote found, so this is the demo bot, NOT your bot. Clone your own repo.)")

    src = os.path.join(HERE, "controller.py")
    with open(src, encoding="utf-8-sig", errors="replace") as f:
        broken = rules.check(f.read())
    for b in broken:
        print("  RULE BROKEN in controller.py: " + b)
    if broken and a.check:
        print("Fix these. A controller that breaks the rules scores 0 in Part B.")
    control = None if broken and a.check else load_controller(src)

    results = []
    names = a.tracks or sorted(os.path.splitext(os.path.basename(p))[0] for p in glob.glob(os.path.join(HERE, "tracks", "*.json")))
    for name in names if control else []:
        track = Track(name)
        res = run(control, track, seed=a.seed, record=not (a.no_plot or a.check))
        if res["finished"]:
            how = "lap in %6.2f s  (avg %.2f m/s, off the path %.1f s)" % (res["time"], res["length"] / res["time"], res["off_path_time"])
        else:
            how = "stopped at %3d%%: %s" % (100 * res["progress"], res["reason"])
        print("  %-16s %-58s score %5.1f / 100" % (track.name, how, res["score"]))
        if "path" in res:
            plot(track, res, os.path.join(HERE, "runs", os.path.splitext(os.path.basename(name))[0] + ".png"))
            del res["path"]
        results.append(res)
    practice = round(sum(r["score"] for r in results) / len(results), 1) if results else 0.0
    print("Practice score: %.1f / 100. Practice only: the ranking is decided on hidden tracks." % practice)

    ans = answers.load(os.path.join(HERE, "answers.yaml"))
    filled = sum(1 for i in range(1, 13) if isinstance(ans.get("q%d" % i), float))
    print("Part A: %d of 12 answers filled in (they are marked after the deadline). Team name: %s" % (filled, ans.get("team") or "MISSING"))

    if a.check:
        with open(os.path.join(HERE, "score.json"), "w") as f:
            json.dump({"team_id": team, "team_name": ans.get("team"), "rule_violations": broken,
                       "practice_score": practice, "practice_runs": results, "answers_filled": filled}, f, indent=1)
        sys.exit(1 if broken else 0)


if __name__ == "__main__":
    main()
