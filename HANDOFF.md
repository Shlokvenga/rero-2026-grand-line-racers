# Handoff: Isla ReRo Round 1, tuning the controller

**Do not commit this file or `tuning/`.** Only stage `controller.py` (and `answers.yaml` if ever needed):
`git add controller.py && git commit ... && git push`. Never `git add .` / `git add -A`.

## Deadline and current state

- Hard cutoff: **23:00 IST, Fri 13 Nov 2026** (GitHub server time). Pushes after that are ignored.
- Last good submission on `main`: **`ebc529e`** ("Controller v10"). If anything goes wrong:
  `git checkout ebc529e -- controller.py`, then commit and push.
- Part A (`answers.yaml`) is **done and verified**. Team: "Grand Line Racers". Do not touch it.
- Part B practice score: **81.2** (Boardwalk 84.7, Lagoon 77.8).

## Rules that matter (from README)

- Only `controller.py` and `answers.yaml` are graded. Everything must live in `controller.py`.
- `controller.py` may import only `math`, `numpy`, `collections`, `itertools`, `functools`. No `getattr`,
  no `_private` attribute access, no file I/O. Always run `python3 run.py --check` before pushing.
  Delete the `score.json` it writes.
- Do not edit `island/`, `run.py`, `tracks/` or the workflow.
- Scoring per run: DNF = 15 × progress. Finish = 15 + 85 × (avg speed − 0.25)/0.75, minus 5 per second
  off the path (max 15). **A crash or DNF costs far more than a little speed.** Ranking uses hidden
  tracks with longer gaps, more shade, tighter corners, sand in awkward places, and crossings.

## This bot (team id `isla-rero-r1-shlokvenga`, measured)

- Right motor is weak: gain (1.0, 0.9268). Deadband 0.12. Motor lag tau 0.15 s. Sensor 4 is dirty (×0.55).
- Grip is 2.0 m/s² (sand 1.0, and wheels at 0.7× on sand). Bar of 8 sensors is 7 cm ahead of the axle.
- Top straight speed is about 0.927 m/s, capped by the weak right motor. Left turns at speed are
  motor-limited, so Boardwalk is already near this bot's physical limit.

## Controller structure (`controller.py`)

- `P` dict at the top holds every tunable parameter, with a comment on each.
- `_line()`: corrects the dirty sensor, subtracts the background and normalises contrast (handles shade),
  finds contiguous blobs and picks the one nearest the previous estimate. A blob is "wide"
  (crossing or corner seen side-on) if it spans 4+ sensors, there are 3+ blobs, or its strength exceeds `wide_str`.
- `control()` has three branches:
  1. **Tracking:** omega = v·kp·e + kd·de. Speed limit = alat/|omega| (fast attack, slow `release`), times an error slow-down.
  2. **Wide:** hold course, slow to `wide_v`, and remember which side the paint went (corner memory).
  3. **Lost:** decided once when the line disappears.
     - **Pivot** toward the side the line left by (up to `pivot_max` for side-on corners, or
       `pivot_max_slide` when the line slid off), then assume a right-angle bend.
     - **Gap:** follow a virtual line through the last seen points, using odometry from the motor model
       and carrying on the previous curvature, fading over `gap_curve_len`. After `gap_dist` metres it
       searches sideways. After a search, a U-turn guard checks it is not now going the wrong way.
- `_drive()`: steering priority when a wheel saturates, then an inverse motor-lag model (`wheel_k`) and
  deadband handling. Also updates the odometry (x, y, th) and a curvature estimate `kf`.

## Tuning harness (`tuning/`, untracked)

Run everything from the repo root. Each takes a few seconds, using all CPU cores.

```bash
python3 tuning/ev.py 10                 # per-track mean/min score, speed, failures over 10 seeds
python3 tuning/ev.py 10 hairpins sharp  # only tracks whose path contains these words
CTRL=/path/other_controller.py python3 tuning/ev.py 10   # evaluate a different controller file
python3 tuning/sw.py '{"alat":[2.0,2.3],"kp":[450,550]}' 4   # grid sweep over P entries
python3 tuning/sw.py '{"gap_v":[0.45,0.5]}' 30
```

`sw.py` patches `P` in memory. It never edits the file.
Debugging, run from inside `tuning/`:

```bash
cd tuning
python3 tr.py tracks/chicane.json 150 3   # trace: sensors, e, side, mode, heading, search, uturn, lost, v, omega, outputs
python3 zgrid.py plots/z.png tracks/q05.json tracks/r03.json   # zoomed plots where the bot left the path (SEED env var)
```

### Test tracks in `tuning/tracks/` (48, plus the 2 practice tracks)

- Hand-made: tight_rect, fig8 (90° crossing), hairpins, sharp (polygon vertices), gappy, chicane, bowtie
  (oblique crossing), sandcorners, mixed, star, shadegaps, shadetight.
- `r00`–`r15`: random tracks with **hard** gaps (up to 30 cm, often on bends).
- `q00`–`q19`: random tracks with moderate gaps.
- Some random tracks are pathological artifacts of my generator, so don't overfit them: q17/q18 start on an
  acute vertex, q05 has a near-zero-radius acute corner, and r04 is an acute hairpin in sand.

### Baselines for v10 (`ebc529e`)

| Command | Result |
|---|---|
| `python3 tuning/ev.py 20` (all 50 tracks) | see output. Practice tracks have 0 failures. |
| `python3 tuning/ev.py 2` | OVERALL 49.05 (22 failures, almost all on r*/q* hard random tracks) |
| `python3 tuning/sw.py '{"gap_v":[0.5]}' 30` before r*/q* were added | 63.50 mean, 5 failures |

## Known weaknesses (where the remaining points are)

1. **Long gaps (20–30 cm) that cover a whole tight bend.** The virtual line goes straight or under-turns,
   then the side search can't recover (r00, r03, r06, q16). This is the biggest failure source.
2. **Gap right after a shallow crossing:** the bot latches onto the other branch (r07).
   A "jump rejection" attempt made things much worse and was reverted.
3. **Acute corners where the bar sees both legs at once** (q05, q02, q06), partly generator artifacts.
4. Occasional hairpins/chicane failure on about 1 in 20–30 seeds (gap right after a hairpin in shade).
5. Speed: tight tracks average 0.6–0.7 m/s and are grip-limited. No sand detection exists, so the bot
   slides on sand corners and recovers. Sweeps of alat/kp/kd/release/vmax/e_slow have plateaued (±1 point).

### What has already been tried

- Sweeps: alat (2.3 best, 2.6+ adds failures), kp 550, kd 4, release 1.2 (faster adds failures),
  wheel_k 8, e_slow 0.2, wide_v 0.4, gap_dist 0.35, gap_curve_len 0.2, pivot_max 1.6, gap_v 0.5, vmax 0.92.
- Jump rejection for crossing + gap: **much worse**, reverted.
- Pivot fallback "treat as a plain gap" instead of "assume 90°": worse.

## Acceptance bar before pushing anything

1. `python3 run.py --check` passes with no rule violations. Practice score must not drop.
2. `python3 tuning/ev.py 20` has **no new failures** on any track, and the overall mean is not lower than v10's.
3. Compare old and new on the same seeds:
   `git show ebc529e:controller.py > /tmp/v10.py; CTRL=/tmp/v10.py python3 tuning/ev.py 20`
4. Stage only `controller.py`. Push well before 23:00 IST and confirm with `git fetch && git status -sb`.
