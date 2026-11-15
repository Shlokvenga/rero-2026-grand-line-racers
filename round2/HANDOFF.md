# UPDATE 6 (Sun 15 Nov, ~4:30 PM) - speed

- After the strip-entry fix (strip mode only once the bar reads dark), **the full run from Start went round**
  (team report; recording `~/Documents/Screen Recording 2026-11-15 at 2.05.34 PM.mov`).
- **Known-good build frozen:** `user_code.cpp` = `user_code_v13_good.cpp`, paste files in `paste/` and `paste/good_v13/`.
- **Faster variants** (only speed constants differ, 6 lines): `paste/fast/mode0_race_fast1.cpp` (V_MAX 60, strip 45,
  gap 40, adv/pivot 35) and `paste/fast/mode0_race_fast2.cpp` (V_MAX 68, strip 50, gap 45, adv/pivot 40).
  Sources `user_code_fast1.cpp` / `user_code_fast2.cpp`; regenerate with `sim/make_fast.sh`.
- Sim, same 50-run matrix (realistic sensor + variations): good 50/50, 103 s; fast1 49/50, 87.5 s; fast2 48/50, 78.4 s.
  Failures at speed are in the circles (AHEAD 135) and once near the loop.
- Plan: fast1 first. If it goes round, fast2. If fast1 fails anywhere, go back to `paste/mode0_race.cpp`.

---

# UPDATE 5 (Sun 15 Nov, slot 14:05-14:30) - real-robot results with v12

- **Timed run from Start: everything up to the strip worked.** Rectangle, all six zig-zag tips, loop, fork, dashes
  (`g=5`), U, corner, circles (armed, step 1, step 2, exit branch). Reached the strip at t=113 s, o=15377.
- **Strip failed in both runs (placed circles run and timed run), the same way:** `strip: in (exit turn done)` and then
  `cnt=8` light the whole time in `STRIP` (in strip mode cnt counts LIGHT sensors), i.e. the bar never got over the
  black strip. Placed run: `strip: edge on the right` with dark on the left = the strip was to the robot's LEFT.
  Then `strip: out after 700 mm` fired falsely (all-white since entry) and `finish: stopped` 300 mm later.
- The black strip IS darker than the tape (start calibration: outer sensors capped at 1365 = saw something darker).
- Likely cause: the exit T fires late / the turn happens past the T, so the robot ends up right of the stub to the
  strip, and the heading-based strip entry (within 20 deg of hdgEast+90) skips following the stub tape.
- Fix to make next: do NOT enter strip mode on heading; after the exit turn keep normal tracking on the stub tape until
  6+ sensors read dark; only count `strip: out` if the strip was actually seen dark; if all-light for >150 mm in strip
  mode, sweep towards the last edge side.

---

# UPDATE 4 (Sun 15 Nov, ~1 PM) - READ THIS FIRST

**Slot moved: Sun 15 Nov, 14:05-14:30 IST** (organisers running early). Older text below says 2:20 / 3:55 PM; ignore that.

## What changed in `user_code.cpp` (v12; v11 kept as `user_code_v11_backup.cpp`, old paste files in `paste/old_v11/`)

1. **Strip tracker** (`STRIP_MODE`). After the circles (`c=3`), once 6+ sensors read dark (or the exit turn has
   brought the heading to the strip direction), state prints as `STRIP`. On the strip it:
   - finds the white line by contrast with the strip itself (raw values; works even though the strip reads darker
     than the tape and saturates the normal calibration),
   - holds the strip heading (`hdgEast + 90`, refined while it sees the white line) when no white line is visible,
   - steers away when the normal floor shows at one end of the bar (`strip: edge on the left/right`),
   - leaves strip mode when 6+ sensors read white for 3 frames after 700 mm (or after 1700 mm anyway): `strip: out`.
2. **Circles exit -> strip**: right after the exit T, as soon as the heading is within 20 deg of the strip direction it
   goes straight into strip mode; if it swings >40 deg off (latching a circle arc) it pivots back
   (`strip: swung off the exit, turning back`). This fixed a sim failure under weak contrast.
3. **Finish stop**: `FINISH_STOP_MM` 300 after `strip: out` -> `finish: stopped`. No lap 2 (set 0 to keep going).
4. **Calibration**: `calMax` capped at `CAL_MAX_CAP` 1600 (slot-1 real maxima were 890-1383, so no change there; protects
   against the start spin sweeping every sensor over the strip). Race start always forces `inverted=0`.

## Simulator (new env vars `SIM_STRIP` strip raw, `SIM_WLINE` white line width, `SIM_SOFT` edge blur, `SIM_RUNON` ms
to keep running after the finish; `sim/build_variant.sh`, `paste/make_paste.sh` regenerates + compile-checks paste/)

- Placed circles and placed strip: finish in every variant, including realistic (tape ~1000 raw, strip 2500,
  10 mm white line, blurry sensor) and **no white line at all** (heading hold + edges carry it).
  The old v11 build drove off the strip in the realistic case.
- Full lap: same results as v11 through the front half. Realistic-sensor failures at zig-zag/loop/dashes placed starts
  are identical in v11 (pre-existing sim harshness, not new). ~2.5 s slower lap because the strip runs at 35 rpm.
- Not real-robot tested: everything in this update.

## Run sheet for 14:05-14:30

1. Paste `paste/mode0_placed_circles.cpp`. Coco: "place the robot on the straight line leading into the four circles,
   about 50 cm before them, facing the circles." Expect `circles: armed`, `step 1/2 done`, `exit branch`,
   `strip: in (...)`, `STRIP` lines, `strip: out after ~1200-1350 mm (finish)`, `finish: stopped`.
2. If the circles fail but there is time, `paste/mode0_placed_strip.cpp`. Coco: "place the robot on the short line
   between the circles' exit and the inverted strip, facing the strip (into the black area)." Expect `strip: in`.
3. Then `paste/mode0_race.cpp` from Start (timed). Remember every Start run is scored.
4. Paste the terminal text back after each run. If `strip: edge` fires constantly, or it never sees the white line
   (pos stays 0 in STRIP lines), the heading hold is doing the work: still fine if it gets through.

Tuning knobs if needed: `STRIP_RPM` (35; 45 once proven), `STRIP_KH` (1.0 rpm/deg), `STRIP_WL` (0.35),
`FINISH_STOP_MM` (300).

---

# START HERE (written Sun 15 Nov for the agent taking over)

**Final slot: Sun 15 Nov, 3:55 PM IST, 30 minutes. It is the last chance; every run from the Start line is scored.**

Read order: this section, then UPDATE 3, UPDATE 2 and UPDATE (in that order, newest first). Everything below those
three (sections 1-9) is the original handoff: the event rules, API and code rules in sections 1-2 are still right, but
its track description, controller description and simulator results are obsolete.

## Where things stand

- `user_code.cpp` is the current controller. `paste/` holds ready-to-paste copies generated from it:
  `mode0_race.cpp` (from Start), `mode0_placed_{zigzag,loop,dashes,circles}.cpp`, `mode1_sensor_check.cpp`,
  `mode2_geometry.cpp`. All have the measured robot values in them. `user_code_v1_backup.cpp` is the pre-slot original.
- Simulator on the measured track and robot: 36 of 36 full-lap variations finish; all four placed files finish.
- **On the real robot this exact build has never run.** What older builds proved and where they failed is the table in
  UPDATE 3. Never reached at all: loop, fork, inverted strip.
- **An independent review was started and produced nothing**: all five agents (video track check, full OCR of every
  run, realistic sensor model, inverted-strip analysis, logic review) died on an API connection error. That work is
  still worth doing.

## What I would do before 3:55 PM, in priority order

1. **Inverted strip.** Never driven, and it is the last section before the finish. Unknowns: how dark the wide black
   area reads compared with the tape line (line peaks ~900-1100 raw; one sensor once read 2500), and whether the white
   line (narrower than the black tape) is visible to a sensor that only sees the black line on 1-2 sensors.
   Calibration happens at the Start with the axle inside the strip, so the spin may or may not sweep the black area,
   and `calibrate()` caps any sensor max at 1.3x the median. A fallback that just holds heading across the strip
   (it is straight, 1230 mm) if no white line is seen does not exist yet and probably should.
2. **Second lap.** The robot need not stop at the finish, and the code does not. After the finish the odometer keeps
   counting, so every zone (`ZIG_*`, `DASH_FROM_MM`, `CROSS_FROM_MM`, circles script already at step 3) is wrong on
   lap 2. Decide: stop after the strip exit, or reset the lap state there.
3. **Make the simulator's sensor look like the real one** (line on 1-2 sensors, half-sensor position steps, single
   dropouts, ~11 ms loop) and re-run everything. Every real failure so far came from a sensor behaviour the simulator
   did not have: weak contrast, false side-branch hints, the dark floor past the board edge.
4. **Review leftover state** between sections (`pivotBack`, `stepWide`, `zigRef`, `hintTrav`, `lostFrames`, `crossOdo`,
   `searchRev`) and zone thresholds against a 5-10 % odometer error.
5. Speed (`V_MAX` 50) only after a clean lap. A lap is ~100 s simulated.

## Run sheet for the slot

1. Paste `paste/mode0_placed_circles.cpp`. Ask Coco: "place the robot on the straight line leading into the four
   circles, about 50 cm before them, facing the circles." Let it run through the circles, the strip and past Start.
   Expect `circles: armed`, `step 1 done`, `step 2 done`, `exit branch`, then `inv=1` on the strip.
2. If that gets round: `paste/mode0_race.cpp` from the Start line. If not: fix from the log, or use
   `paste/mode0_placed_zigzag.cpp` ("on the straight line before the zig-zag, 50 cm before it, facing it") to at least
   prove the front half.
3. Calibration spins the robot at start-up; if the crew touches it then, tell Coco (they compensated last time).
   Leave `USE_SAVED_CAL` at 0 unless there is time to spare.

Ask the team to paste the terminal text after each run. Status line: `t=<ms> <STATE> pos=<x100> cnt=<sensors on>
inv=<0/1> v=<rpm limit> L=<rpm> R=<rpm> o=<odometer mm> g=<gaps bridged> c=<circle step, +10 when armed>`.
States: TRACK, ADV (driving the axle onto a corner), PIVOT, GAP, SEARCH, STOP.

## Working notes

```bash
# from round2/
g++ -std=gnu++17 -O2 -I sim user_code.cpp sim/sim.cpp -o sim/run
python3 sim/make_real.py sim/real.txt            # full lap from Start; add zig|loop|fork|dash|u|circ|inv for placed starts
./sim/run sim/real.txt 1 - q                     # seed 1, result line only
./sim/run sim/real.txt 1 sim/trace.csv > sim/log.txt && python3 sim/plot.py sim/real.txt sim/trace.csv sim/p.png
```

- Simulator env vars: `SIM_AHEAD SIM_TRACK SIM_D SIM_TAU SIM_LINEW SIM_NOISE SIM_READMS SIM_FLOOR SIM_EDGE`. Defaults
  are the measured robot (79 / 130 / 125 mm). In zsh, `env $c` does not split a string holding several assignments;
  use `bash -c` for that.
- The simulator flags OFF_TRACK at 200 mm from the intended path, so taking the left fork branch shows as a failure
  even though that branch also leads on.
- After editing `user_code.cpp`, regenerate `paste/` with `sed`: `#define MODE 0` -> 1 or 2 for the check modes, and
  `START_ODO_MM  = 0.0f;` / `START_HDG_DEG = 0.0f;` / `START_CIRCLES = 0;` for placed starts (values in the table at
  the top of the file: zigzag 3300 / -180 / 0, loop 6600 / -180 / 0, dashes 9300 / 0 / 0, circles 12500 / 0 / 1).
- Nothing in `round2/` is committed, and the repo rule is never `git add .`.
- The slot recording is 3 GB: `~/Documents/Screen Recording 2026-11-14 at 11.16.15 PM.mov`. The character before "PM"
  is U+202F, so open it by glob. Terminal text in it OCRs well (crop, grey, invert, 2x, threshold, `tesseract --psm 6`);
  the stream shows two cameras side by side. `logs/` has the one run extracted so far.
- Track coordinates: `sim/make_real.py` (board mm, u right, v down), measured from `sim/real_track_rectified.png`
  (0.5 px/mm) assuming three 1220 mm panels. Distances the robot has driven agree with it to about 5 %.

---

# UPDATE 3 (Sun 15 Nov, after midnight) - after the whole first slot.

**Next and final slot: Sun 15 Nov, 3:55 PM IST.**

## Facts established in slot 1 (Sat 11:16-11:46 PM)

- **Start line = just after the inverted strip's exit**, facing the rectangle (seen on the stream; the robot starts with
  its axle still inside the strip). So the lap order is: rectangle (left, right, right, right) -> right-hand straight ->
  zig-zag -> loop -> fork -> dashes -> U -> four circles -> inverted strip -> Start. `sim/make_real.py` now uses this.
- Robot: `FLIP_SENSORS 0`, `TRACK_MM` 130, `AHEAD_MM` 125, `WHEEL_D_MM` 79. The real odometer reads ~5 % above the map.
- Sensors: white ~113 raw, black line peaks only ~900-1100 and covers 1-2 sensors; position moves in half-sensor steps.
- **The zig-zag tips are right at the board edge. Beyond the edge the floor reads dark.** At an east tip the bar's outer
  end hangs over the floor and reports a "line" there.
- Dash gaps read ~40-50 mm (pitch ~270 mm). There is paint at the corner into the dashes (the robot turns right there).

## What has run on the real robot

| Section | Result |
|---|---|
| Start, rectangle (4 corners), right-hand straight | OK (race run, odometer 0-4100) |
| Zig-zag tip 1 (right), tip 2 (left) | OK |
| Zig-zag tip 3 | **Failed** (race run): the floor past the board edge was read as a line on the left, the code turned left instead of right and got stuck. Old build. |
| Corner into dashes, 7 dashes, U, long straight, corner before circles | OK twice |
| Four circles | **Failed** (old build): it chased the top-left circle's arc at the entry, then went round the wrong circles |
| Loop, fork, inverted strip | **Never reached** |

Logs: `logs/race_from_start_2346_ocr.txt` (OCR of the terminal from the team's screen recording, columns: frame, t,
state, pos, cnt, inv, v, L, R, o) and `logs/race_stream_frames.jpg` (both stream cameras during that run).
The recording itself: `~/Documents/Screen Recording 2026-11-14 at 11.16.15 PM.mov` (the space before PM is U+202F).

## Code changes since UPDATE 2

- **Zig-zag zone** (`ZIG_FROM_MM`..`ZIG_TO_MM` on the odometer): the heading on the straight before it is stored; at a
  tip the turn is always back towards that heading, whatever the sensors saw. A jump of the tracked position by more than
  2 sensors in one reading is treated as the floor (line lost). While turning at a corner, a reading at the far outer end
  of the bar is ignored.
- **Zones re-based on the real Start**: `DASH_FROM_MM` 7600, loop crossing = full-width reading after `CROSS_FROM_MM`
  with heading 40..140 deg left of the Start direction. Placed runs now set `START_ODO_MM`, `START_HDG_DEG`,
  `START_CIRCLES` (table in the code); `paste/mode0_placed_{zigzag,loop,dashes,circles}.cpp` have them filled in.
- **Circles**: arcs coming in from the side are ignored until the lines merge (a wide reading); then the code follows
  the left edge of the paint (entry) / the right edge (where the upper circles touch); exit turn also from heading;
  a lost line inside the circles turns on the spot towards the wanted side.
- Simulator: real Start pose, robot defaults = measured values, dark floor outside the board (`SIM_FLOOR`, `SIM_EDGE`).
  36 of 36 full-lap variations finish, all four placed files finish. **None of the zig-zag, circles, loop, fork or
  inverted-strip logic in this build has run on the real robot.**

---

# UPDATE 2 (Sat 14 Nov, ~11:45 PM) - after the first slot on the real robot

**Measured on the robot:** steering sign OK (`FLIP_SENSORS 0`), `TRACK_MM` 130 (a full turn read 362 deg), `AHEAD_MM` ~125
(MODE 2 said 122, MODE 1 implied ~138), wheel 79 mm (team measured; odometer distances match the map).
**Sensors:** white ~113 raw, black line peaks only ~900-1100 and is seen by 1-2 sensors, so `LINE_TH` is 0.18 and
calibration caps outlier maxima. Position moves in half-sensor steps.

**Proven on the robot (placed run before the dashes, second attempt):** right turn onto the dashes at the end of the
long line (there is paint at that corner; it is not a bare dead end), all 7 dash gaps bridged (they read ~40-50 mm,
pitch ~270), the U, the 1430 mm straight, the left corner, `circles: armed`. The slot ended ~200 mm before the circles.

**Never run on the robot:** zig-zag, loop, fork, four circles, inverted strip, rectangle, anything from the Start line.

**Faults found and fixed in that slot:** false "side branch" hints from half-sensor position steps; single-reading
dropouts treated as a lost line; corner pivots running to 170 deg and picking up the line the robot came on (now 135 deg,
then back to the old heading); circles steps now also advance from heading; in the circles the code follows the left
edge of the paint to the Y and the right edge near the touch point; the exit T also triggers from heading.

**Paste files** (`paste/`): `mode0_race.cpp` (Start), `mode0_placed_zigzag.cpp`, `mode0_placed_dashes.cpp`,
`mode0_placed_circles.cpp`, `mode1_sensor_check.cpp`, `mode2_geometry.cpp`. Regenerate with `sed` after edits.

**Simulator at the measured geometry:** 28 of 30 full laps finish (one takes the left fork branch, one fails only with an
unrealistically wide line).

---

# UPDATE (Sat 14 Nov, ~10:25 PM) - read this first

The organisers' photo of the real track arrived and changed the picture. Sections 3, 5, 6 and 7 below describe the
OLD guessed track and the OLD controller; where they disagree with this update, this update wins.

## The real track (measured from the photo)

`sim/real_track_rectified.png` is the photo warped to a top-down view (assuming three 1220 mm panels, board
2440 x 3660 mm; the 19 mm tape width checks out). `sim/make_real.py` holds every coordinate. The lap is a closed
circuit, about 16.5 m:

| Odometer (mm) | What |
|---|---|
| 0 | Start marker on the top line, heading towards the corner |
| 1250-3300 | Zig-zag: six ~120 deg turns, 330 mm legs, **tips only ~130 mm from the board edge** |
| 4135 | Loop: 150 mm radius, spirals in to ~85 mm, a 90 deg right kink, then crosses itself at 90 deg |
| 5643 | Fork ("parallel lines"): right branch is continuous (45 deg right, 45 deg left); left branch is a dead-end stub, a 140 mm gap, a decoy line and another gap |
| 7001 | **Dead end.** The dashes start 100 mm away after a 90 deg right turn (the corner is missing) |
| 7100-8770 | Seven dashes, 125-145 mm paint, **105-140 mm gaps** |
| 8770-11950 | U-turn (radius ~190 mm), long straight, 90 deg left corner, straight |
| 11947 | Four circles, radius 150 mm, 2x2 and touching. The line enters between the two left ones (a Y), the exit is a T on top of the upper right one. Route: **left at the Y, right where the upper circles touch, left at the T** |
| 12574-13805 | Inverted strip (white line on a 260 mm wide black strip), straight |
| 13805-16480 | Rectangle: left, right, right, back to the start marker |

## What the controller does now (user_code.cpp)

- **Corners seen side-on** (zig-zag tips, 90 deg corners): `sense()` reports a "hint" when paint branches off to one
  side. If the line is lost within `HINT_MM` of a hint, the robot drives `ADV_FRAC * AHEAD_MM` further (state `ADV`),
  then pivots to that side. No more blind driving past a zig-zag tip.
- **Gaps:** `GAP_MM` 60 early in the lap, `GAP_LONG_MM` 170 once the odometer passes `DASH_FROM_MM` (4800).
- **Dead end:** the search is a step list: sweep +110, turn 90 to the preferred side (`PROBE_SIDE`, right), drive
  90 mm, sweep +/-75 there, undo, repeat on the other side.
- **Fork:** `FORK_SIDE` (right) is applied 200-900 mm after the loop's crossing (a full-width reading after
  `CROSS_FROM_MM`), only when the two blobs straddle the old line position.
- **Four circles:** `CIRC_SCRIPT` = left, right, left. It arms itself after >= `CIRC_GAPS` dashes, `CIRC_ARM_MM`
  after the last one, once the heading is 90 deg right of the dashed line. A step counts only when two blobs are
  seen moving apart. Serial prints `circles: armed`, `step N done`, `exit branch`.
- `LOOP_MS` is 10 and the loop always calls `waitMS` (review finding: at 4 ms the real loop would never yield).
- Status line gained `o=` (odometer), `g=` (dashes bridged), `c=` (circle step, +10 when armed).
- **Placed test runs must set `START_ODO_MM` / `START_CIRCLES`** (table in the code).
- **MODE 1** now turns ~14 deg left and prints `STEER SIGN OK` or `STEER SIGN WRONG: set FLIP_SENSORS n`.
- **MODE 2** spins on the line and prints `TRACK_MM_new` and `AHEAD_MM` to paste in. Needs a straight line under it.
- `paste/mode0_race.cpp`, `paste/mode1_sensor_check.cpp`, `paste/mode2_geometry.cpp` are ready to paste (regenerate
  them with `sed` after any edit to `user_code.cpp`). `user_code_v1_backup.cpp` is the controller before this update.

## Simulator results on the real track

`python3 sim/make_real.py sim/real.txt` (add `zig|loop|fork|dash|u|circ|inv` for placed starts), then `./sim/run sim/real.txt 1 - q`.
New env vars: `SIM_AHEAD`, `SIM_LINEW`, `SIM_READMS`, `SIM_NOISE`.

- Old controller: stops at the dead end (42 %).
- New controller: full lap, 102 s, 12 of 12 seeds. Also finishes with each of these changed alone: sensor offset
  40-110 mm (code assumes 70), wheel diameter 70-90 (80), wheel spacing 110-160 (130), motor lag up to 0.25 s, line
  width 15-24 mm, sensor read 6 ms. All six placed starts finish.
- **It fails when wheel diameter, spacing and sensor offset are all wrong together**, at the dead end or the circles.
  Run MODE 2 first and paste its numbers.

## Not known / not tested

- Everything above is simulation on a track traced from one photo. Nothing has run on the robot.
- Wheel diameter: the team measured 78-80 mm; `WHEEL_D_MM` is 79. Cross-check on the first run: `o=` at the dead end should be ~7000.
- The robot does **not** need to stop at the finish (confirmed by the team).
- What the "white line" at start/finish physically is.
- The lap is slow (102 s simulated at `V_MAX` 50). Speed tuning comes after one clean lap.

---

# Handoff: ReRo Hackathon 2026, Round 2 (real line-follower robot)

This file is for whoever writes or tunes the Round 2 code next. It covers:

- the event rules
- the robot and its API, with the full header
- the track
- the code that already exists, and why it is built the way it is
- the local simulator, and what it has and hasn't shown
- the open questions

Everything below comes from the organisers' Discord posts (pasted in by the team) or from work done in this folder. Facts that are guesses are labelled as guesses.

Team: **Grand Line Racers**. This team got through from Round 1. The Round 1 repo is the parent folder, and its own `HANDOFF.md` covers Round 1 only.

---

## 1. What Round 2 is

- A **24-hour remote hackathon on one shared physical robot**, run by IEEE RAS PESU in the **PES ReRo Lab**, PES University.
- One real line-following robot sits on a real track in the lab. Teams book time slots. During a slot you write C++ in a web editor, then **Compile** and **Run** on the robot remotely. You watch it on a Discord voice-channel stream and read its serial output on the website.
- Started Sat 14 Nov 2026, 2:00 PM IST, with an orientation call. Every time below is IST.

### Schedule (from #island-schedule, updated 14 Nov 7:30 PM)

| When | What |
|---|---|
| Sat 14 Nov, 2:00 PM | Round 2 started with the orientation call (moved from 1:36 PM) |
| Sat 3:20 PM | First slot booking opened |
| Sat 7:25–7:30 PM | Second slot booking opened: each team can now hold **2 bookings** |
| Overnight | Slots keep running through the night |
| Sun 15 Nov | Slots all day. **The last slot ends at about 10:00 PM.** |
| Later | Results revealed in **#results** |

- An earlier announcement said Round 2 "runs until Sun 15 Nov, 6:00 PM IST". The schedule and later posts say slots run until about 10 PM Sunday. **The 10 PM schedule is the newer one.** If a run near the end matters, ask @Coco which cut-off counts.
- Any change is posted in **#announcements**.

### Website and login

- https://rero-hackathon.pages.dev
- **Only the team leader logs in**, with the registered leader email. A 6-digit code is emailed from `ieee.ras.rr@pes.edu`, so check spam.
- Website tabs: **Slots** for booking, plus an editor page with **Compile**, **Run**, **Stop** and a serial terminal.

### Slots

- **30 minutes each, with a 3-minute break** between slots so the crew can reset the robot. Every slot is still a full 30 minutes.
- The orientation post said 20-minute slots. **That is out of date; it's 30.**
- **Late starts do not get extra time.**
- Each team can hold **2 bookings**. The very first post mentioned a possible third slot on Sunday morning "if the robot holds up". That hasn't been announced.
- **Compensation slots:** if something on the organisers' side breaks during your slot (battery swap, Compile/Run down), the crew keeps a list and books extra time for you. These **don't count toward the 2**, and the crew books them, not you.
- **A booking cannot be cancelled in its first 30 seconds.** The briefing doesn't say whether that means 30 seconds after booking or the first 30 seconds of the slot. One team cancelled a compensation slot by accident and had to ask for it back, so be careful with the cancel button.
- **Coco** (the organisers' bot) pings your team's hut channel **10 minutes before your slot and when it starts**.
- **#slot-booking** shows who is on the track now and who is next.
- Our known booking: the 3-minute-break reshuffle moved **Grand Line Racers** from Sat 10:55 PM to **Sat 11:16 PM – 11:46 PM**. Check the Slots tab for this and the second booking.

### Discord channels

| Channel | What's in it |
|---|---|
| **#announcements** | Official updates |
| **#island-schedule** | The timetable |
| **#round-2-briefing** | The rules summary |
| **#resource-shack** | `UserAPI.h`, the starter `user_code.cpp`, tips, track section names |
| **#slot-booking** | Live track status |
| **#customs** | Verify your Discord account with your registered email. Unverified accounts can't see Arena Live and are removed after 30 minutes. Rejoin: https://discord.gg/tGsZS7uWKS |
| **Arena Live** | Voice channel with the robot's live stream: join it, then click the stream |
| **Your team's hut** | Private channel. Tag **@Coco** here for placements or problems; it alerts the organisers. |
| **#results** | Final results |

### Scoring (as far as it's known)

- **Every run that starts from the Start line is timed and counts.** There are no free practice runs from Start.
- "**Everything is counted**: your code, your speed, the distance your robot covers." **The exact formula and weights have not been published.** Unknowns:
  - whether the best run, the average or every run counts
  - whether a run that doesn't finish earns credit for distance
  - how "code" is judged
- Runs where you asked the crew to place the robot somewhere else are **test runs, not timed** (a "false run").
- **The leaderboard is hidden.** Winners are announced later.
- An earlier message said nothing was being scored. The organisers retracted it: scoring happens in every slot.

**What this means:** only start from Start when the code is ready, because a crash on a timed run may count against you. Use placed test runs for the hard sections first.

---

## 2. The robot

Corrected by the organisers at 7:30 PM Sat. The orientation post listed a Cytron MDD3A driver and wheel encoders; **both were wrong.**

- **MCU:** ESP32-S3
- **Line sensor:** Pololu **QTR-8RC**, 8 channels, index 0 = leftmost (per the header comment). Pitch on a stock QTR-8RC is 9.525 mm, so the bar is about 67 mm wide.
- **Motors:** 2× Waveshare **DDSM210** direct-drive servo motors in velocity mode (`readMotorMode` returns 2 = velocity).
  - **Speed is capped at 70 rpm.** On `setLeftSpeed`/`setRightSpeed`, 0–255 maps linearly to 0–70 rpm. `setWheelRPM()` is capped at ±70.
  - **There are no separate encoders.** Rotations and counts are integrated from the motors' own rpm feedback, at 78.4 counts per revolution.
- **Unknown:**
  - wheel diameter
  - distance between the wheels
  - how far the sensor bar is ahead of the axle
  - motor response time
  - battery behaviour (it was swapped mid-event once)

  The code has guesses for the first two (`WHEEL_D_MM = 80`, `TRACK_MM = 130`). MODE 2 measures their ratio.
- **Calibration rule:** **the crew will not move the robot by hand to calibrate it.** If you calibrate, the robot has to sweep its own sensor over the line, for example by turning slowly in place. It starts on the line.
- **Raw sensor values:** `readIRRawArray()` gives 0 (white) to 2500 (black / no reflection). `readIRArray()` gives 1 where the line is.

### Firmware behaviour (from the tips)

- **Compile** checks the code without moving the robot. Errors appear in the terminal on the editor page.
- **Run** builds, flashes and drives. Always Compile first.
- **Stop** can take a few seconds. After Stop the robot is reset to an empty program, so press Run again for the next attempt.
- **Print slowly:** a few lines per second, for example one line every 100 ms. Very fast printing gets cut off and lines are lost.
- **Keep the editor tab open** while the code runs. If the browser disconnects for too long, the run is stopped.
- The fixed firmware handles boot, safety and the Stop button. You submit **only `user_code.cpp`**.

### Code rules

- **The only allowed include is `#include <UserAPI.h>`.** Any other include, even `<math.h>`, is rejected before compiling. `UserAPI.h` already includes `math.h` (`fabsf`, `sinf`, `expf`, …) and `stdio.h` (`snprintf`), so those just work. No STL.
- `userLoop()` is called repeatedly, forever. An optional `userSetup()` runs once before it.
- Use `waitMS()` for delays. It sleeps without blocking the firmware's safety task.

### Full `UserAPI.h` (the version the robot actually builds against)

A copy is in `sim/UserAPI.h`. Verbatim:

```cpp
#ifndef USERAPI_H
#define USERAPI_H
#include <stdint.h>

// ============================================================================
//  ReRo User API -- the ONLY header participant code may include.
//  Your code implements:   void userLoop();   (called repeatedly, forever)
// ============================================================================

// ---- Timing ----
void waitMS(uint32_t ms);      // sleep without blocking the safety task
uint32_t getTimeMS();          // milliseconds since boot

// ---- Serial output (shown in the web terminal) ----
class UserSerial {
public:
    void print(const char* msg);
    void print(int value);
    void print(float value, int decimals = 2);
    void println(const char* msg = "");
    void println(int value);
    void println(float value, int decimals = 2);
    void printf(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
};
extern UserSerial userserial;

// ---- IR line sensor array ----
int  getIRSensorCount();              // number of sensors (left -> right)
void readIRArray(int* valuesOut);     // 1 = line under sensor, 0 = no line
void readIRRawArray(int* valuesOut);  // raw reflectance, 0 (white) to 2500 (black / no reflection)

// ---- Motors ----
#define FORWARD  1
#define BACKWARD 0
void motors_init();                               // optional; already done at boot
void setLeftSpeed(int direction, int value);      // value 0-255
void setRightSpeed(int direction, int value);     // value 0-255
void stopMotors();

// ---- Wheel encoders ----
void getEncoderCounts(int32_t* leftCount, int32_t* rightCount);
void resetEncoders();
void getWheelRotations(float* leftRot, float* rightRot);
void getWheelRPM(float* leftRPM, float* rightRPM);   // averaged since last call

// Internal: called once by the firmware before userLoop() starts.
void userapi_init();

// ============================================================================
//  Extras for this bot (ESP32-S3 + QTR-8RC + 2x Waveshare DDSM210).
//  Everything above is the RERO-26 platform contract, unchanged. The lines
//  below are additions; platform team code does not need them.
//  Speed 0-255 maps linearly to 0-70 rpm (safety cap). There are no encoders: rotations
//  and counts are integrated from the motors' rpm feedback (78.4 counts/rev).
//  Optional: define void userSetup() to run once before userLoop().
// ============================================================================
#include <stdio.h>   // snprintf
#include <math.h>    // fabsf, sinf, ...

uint32_t millisNow();                     // same as getTimeMS()
void calibrateIR(int samples = 100);      // sweep the sensor over line and floor while this runs
int  readLinePosition();                  // 0..7000 after calibrateIR(), 3500 = centred
void setWheelRPM(float leftRPM, float rightRPM);   // RPM, positive = forward, capped at +/-70
void setLeftRPM(float rpm);
void setRightRPM(float rpm);
void brakeMotors();                       // brake now (stopMotors() ramps down)
void getWheelRPMNow(float* leftRPM, float* rightRPM);  // latest motor feedback, not averaged
bool motorsOnline(bool* leftOk, bool* rightOk);     // true if both motors answer
bool readMotorMode(int* leftMode, int* rightMode);  // 2 = velocity mode, -1 = no reply

#endif
```

An earlier "base" version of the header lacked everything from "Extras for this bot" down. It is superseded.

### Starter `user_code.cpp` (as provided)

```cpp
#include <UserAPI.h>

void userLoop() {
    userserial.println("Hello from ESP32");
    waitMS(1000);
}
```

### The organisers' calibration example

```cpp
void userSetup() {
    setWheelRPM(15, -15);   // turn slowly in place
    calibrateIR(200);       // about 1 second of samples
    stopMotors();
}
```

After this, `readLinePosition()` returns 0–7000 (3500 = centred). **Our code doesn't use `calibrateIR`/`readLinePosition`.** It does its own calibration from the raw readings; section 5 explains why.

---

## 3. The track

The robot runs it **in this order** from the Start:

1. **Start**: the start line is right after the **white line**.
2. **Zig-zag**: sharp alternating corners. Angles unknown.
3. **First loop**: probably a loop where the line crosses itself. Shape unknown.
4. **Parallel lines**: two lines side by side. Whether they're separate paths or one path drawn twice, and how far apart, is unknown.
5. **Dashed lines**: line with gaps. Dash and gap lengths unknown.
6. **Four circles**: probably circles the line passes through, which means crossings. Exact layout unknown.
7. **Inverted track**: **white line on black**.
8. **Finish**: back at the **white line**, the end of the course.

Unknowns:

- whether the robot has to **stop** at the finish or the clock just stops when it crosses
- line width; 19–25 mm is typical
- floor colour on the normal sections (assumed white with a black line)

### Asking for a placement (test runs only)

1. Press **Stop**.
2. Tag **@Coco** in your hut with the section and direction, for example: "Please place the robot at the start of the dashed lines, facing along the track."
3. Use the section names above.

Timed runs are always measured from the Start. Any run started elsewhere is a false run and isn't counted.

---

## 4. Files in this folder

| Path | What |
|---|---|
| `user_code.cpp` | **The Round 2 controller.** This is the only file you submit (paste it into the web editor). |
| `HANDOFF.md` | This file |
| `sim/UserAPI.h` | Exact copy of the real header (the version with the extras) |
| `sim/sim.cpp` | Kinematic simulator that implements every UserAPI function, used to check the logic |
| `sim/make_track.py` | Generates a guessed Round-2-style course plus a PNG preview |
| `sim/plot.py` | Plots a simulated trajectory over the course |
| `sim/course.txt`/`.png` | Default test course (variant 0) |
| `sim/course1.txt`/`.png` | Harder variant 1: 120° zig-zag corners, parallel lines 40 mm apart |
| `sim/run`, `sim/trace.csv`, `sim/p.png` | Build output and the last trace and plot (scratch) |

Nothing in `round2/` is committed. It lives untracked inside the Round 1 repo; the Round 1 rules said never to `git add .` there.

---

## 5. The current controller (`user_code.cpp`) in detail

### Modes (`#define MODE` at the top)

- **0 = race.**
- **1 = sensor check.** Runs the calibration spin, then motors stay off. Prints every 250 ms:
  - the raw values of all 8 sensors
  - `kind` (0 = no line, 1 = line, 2 = wide)
  - `pos`, ×100
  - `inv` (inverted mode on or off)

  It also prints `SAVED_MIN`/`SAVED_MAX` ready to paste into the code. Use it to check left/right orientation: put a line under the left sensors and `pos` should go positive. If not, set `FLIP_SENSORS 1`.
- **2 = motor check.** Spins in place at 20 rpm until the code *thinks* it has turned 360°, using wheel rotations and `WHEEL_D_MM`/`TRACK_MM`. Watch the stream. If it really turned some other amount, set `TRACK_MM_new = TRACK_MM × 360 / actual`. It also prints the rotation counts.

### Why it reads the raw sensors instead of using `readLinePosition()`

`readLinePosition()` returns one weighted average, which breaks in three places on this track:

- On the **parallel lines** it averages the two lines and steers between them.
- On the **inverted track** it reads backwards.
- At **crossings** it gives no signal that you're on one.

So the code normalises the raw values with its own per-sensor min/max and runs its own blob detection (ported from the Round 1 Python controller).

### Calibration (`calibrate()`)

1. If `USE_SAVED_CAL = 1`, it uses `SAVED_MIN`/`SAVED_MAX` and doesn't move. Use this for timed runs, since every second counts.
2. Otherwise it spins left `CAL_MS` (700 ms) at `CAL_RPM` (20), right 1400 ms, then left 700 ms back to the middle. All the while it records each sensor's min and max from `readIRRawArray`. Then it brakes.
3. Any sensor with a range below 300 falls back to its `SAVED_*` value, with a `WARN` line.
4. It prints `SAVED_MIN = {…};` and `SAVED_MAX = {…};`.
5. **Starting polarity:** if 5 or more sensors read dark, it assumes it's starting on the inverted section.
6. **Re-centring** (not in saved mode): it turns towards the line until |pos| < 0.6, for up to 1.5 s.

In the simulator the 700 ms sweep took every sensor through its full range. On the real robot that depends on the unknown geometry, so watch for `WARN`.

### Sensing (`sense()`)

1. `n[i]` = normalised darkness, 0–1, after applying `FLIP_SENSORS`.
2. **Polarity detection** (`AUTO_INVERT`):
   - In normal mode, the evidence for "inverted" is exactly one run of 1–3 *light* sensors with *dark* sensors on both ends, which means a white line with black either side.
   - In inverted mode, the reverse pattern is the evidence for switching back.
   - The pattern must hold for `INV_CONFIRM_MM` (25 mm) of wheel travel before the mode flips. This filters out crossings and parallel lines.
   - A crossing (everything dark) gives no evidence either way, so the mode stays as it is.
3. `lineV[i]` = `n` in normal mode, or `1 − n` when inverted. A sensor is "on" if `lineV > 0.5`.
4. **0 sensors on:** no line (`kind 0`).
5. **6 or more sensors on:** **wide** (`kind 2`), meaning a crossing or a corner seen side-on. Position = centroid of all sensors.
6. **Otherwise:**
   - Find contiguous runs of "on" sensors and take each one's centroid (including one neighbour on each side, weights `lineV − 0.15`).
   - Pick the run **closest to the previous position**. This is how it sticks to one of the parallel lines.
   - If that run is 4 or more sensors wide (`WIDE_SENSORS`), or there are 3 or more runs, it's **wide**.
   - Otherwise it's a **line** (`kind 1`).
7. **Position units:** sensor widths, −3.5 to +3.5, where **+ means the line is to the LEFT**. Position = 3.5 − index.

### Control loop (MODE 0, `userLoop()`)

- **Loop rate:** waits until `nextTick` for a fixed `LOOP_MS` (4 ms) period. dt is clamped to 1–50 ms.
- **Distance travelled** comes from `getWheelRotations()` × π × `WHEEL_D_MM`. It feeds the polarity confirmation and the GAP/SEARCH distances. **Angles turned** come from (right rotations − left rotations) × π × D / `TRACK_MM`.
- **`drive(base, steer)`:**
  - left = base − steer, right = base + steer.
  - If one wheel would go over ±70, both are shifted together, so it gives up speed rather than steering. This is the "steering priority" from Round 1.
  - Then it calls `setWheelRPM`.

The controller has five states:

**TRACK** (`kind 1`)

- `eF` = smoothed position (α 0.6). `de` = smoothed rate of change (α 0.3).
- steer = `KP`·eF + `KD`·de.
- target speed = clamp(`V_MAX` − `CORNER_K`·|steer|, `V_MIN`, `V_MAX`) × (1 − `E_SLOW`·|eF|/3.5).
- The speed limit `vlim` drops instantly and recovers at `RELEASE` rpm/s.
- `steerAvg` is a ~0.1 s average of steer.
- `lastSide` = whichever of the raw or smoothed position is larger.

**WIDE** (`kind 2`; the state variable stays TRACK)

- Caps speed at `WIDE_RPM` (30) and steers at `steerAvg × 0.5`, i.e. holds course.
- If |pos| > 1, it records the side and time (`cornerSide`, `cornerT`) as corner memory.

**Lost, the moment the line disappears** (decided once)

- If the line ran off the side (|lastSide| > `EDGE` = 2.4) or a corner was seen side-on in the last `CORNER_MEM_MS` (250 ms), go to **PIVOT** towards that side.
  - The pivot limit is `PIVOT_MAX_DEG` (100°) after a side-on corner, or `PIVOT_SLIDE_DEG` (170°) if the line slid off, which could be a hairpin.
- Otherwise go to **GAP**.

**PIVOT**

- Turns in place at `PIVOT_RPM` (30), with `PIVOT_FWD` forward speed (0).
- If it passes the limit without finding the line, it assumes a right-angle bend that runs into a gap, and goes to GAP driving straight.

**GAP**

- Drives at `GAP_RPM` (35). Steering is `gapSteer` × exp(−distance / `GAP_CURVE_MM`), so the last curve fades out over about 40 mm.
- After `GAP_MM` (90 mm) without seeing a line, it goes to SEARCH.

**SEARCH**

- **Phase −1:** reverses at `SEARCH_RPM` (35) until it's back to `SEARCH_BACK_MM` (20 mm) past where the gap started. **Sensors are ignored while reversing**, so it can't re-latch onto the line behind it.
- **Phases 0, 1, 2:** sweep to +`SEARCH_DEG` (130°) towards the preferred side, then to −130°, then back to 0.
- **Phase 3:** creep forward `SEARCH_FWD_MM` (50 mm), then repeat the sweeps.

**STOPPED**

- After `LOST_STOP_MS` (9 s) without a line, it brakes and stays stopped.
- `LAP_STOP_MS` (0 = off) optionally stops the robot after a fixed time.

**Any line seen in any state** goes straight back to TRACK, with the smoothing reset.

**Serial output** every `PRINT_MS` (100 ms):

```
t=<ms> <STATE> pos=<×100> cnt=<sensors on> inv=<0/1> v=<vlim> L=<rpm> R=<rpm>
```

Integers only; floats aren't passed to printf. Start-up prints the motor online check, the motor mode, the sensor count, the calibration arrays and `start, inverted=X`.

### All tunable parameters (current values)

| Group | Parameter | Value | Meaning |
|---|---|---|---|
| geometry | `WHEEL_D_MM` | 80 | wheel diameter (guess) |
| | `TRACK_MM` | 130 | distance between wheel centres (guess; MODE 2 checks the TRACK/D ratio) |
| speed | `RPM_CAP` | 70 | firmware cap |
| | `V_MAX` | 50 | straight-line speed; **cautious, raise in steps of 5–10** |
| | `V_MIN` | 20 | slowest speed while tracking |
| | `CORNER_K` | 0.9 | rpm of speed lost per rpm of steering |
| | `E_SLOW` | 0.25 | extra slow-down when the line is at the edge |
| | `RELEASE` | 90 | rpm/s of speed recovery after a corner |
| steering | `KP` | 9.0 | rpm per sensor of error |
| | `KD` | 0.30 | rpm per (sensor/s) |
| detection | `FLIP_SENSORS` | 0 | set to 1 if index 0 is actually the rightmost sensor |
| | `AUTO_INVERT` | 1 | detect the white-on-black section |
| | `INV_CONFIRM_MM` | 25 | how far the pattern must hold before polarity flips |
| | `WIDE_SENSORS` | 4 | a run this wide counts as wide |
| | `EDGE` | 2.4 | \|error\| above this at loss means the line ran off the side |
| crossings | `WIDE_RPM` | 30 | speed while the bar sees a crossing |
| | `CORNER_MEM_MS` | 250 | how long corner memory lasts |
| lost | `PIVOT_RPM` | 30 | pivot turn speed |
| | `PIVOT_FWD` | 0 | forward speed while pivoting |
| | `PIVOT_MAX_DEG` | 100 | pivot limit after a side-on corner |
| | `PIVOT_SLIDE_DEG` | 170 | pivot limit after the line slid off |
| | `GAP_RPM` | 35 | speed across a gap |
| | `GAP_MM` | 90 | blind distance before searching; **set from the real dash/gap length** |
| | `GAP_CURVE_MM` | 40 | distance over which the last curve fades into a gap |
| | `SEARCH_RPM` | 35 | search speed |
| | `SEARCH_BACK_MM` | 20 | reverse to this far past the gap start |
| | `SEARCH_DEG` | 130 | sweep this far each side |
| | `SEARCH_FWD_MM` | 50 | creep forward this far between sweeps |
| | `LOST_STOP_MS` | 9000 | stop after this long without a line |
| run | `LAP_STOP_MS` | 0 | stop after this long (0 = never) |
| | `LOOP_MS` | 4 | control period |
| | `PRINT_MS` | 100 | serial output period |
| calibration | `USE_SAVED_CAL` | 0 | 1 = skip the calibration spin |
| | `SAVED_MIN[8]` | all 100 | paste real values from a MODE 1 run |
| | `SAVED_MAX[8]` | all 2000 | paste real values from a MODE 1 run |
| | `CAL_RPM` | 20 | calibration spin speed |
| | `CAL_MS` | 700 | one side of the sweep |

---

## 6. Simulator (local logic check only)

### Build and run

Run from `round2/`. The `-I sim` flag makes `#include <UserAPI.h>` resolve to `sim/UserAPI.h`.

```bash
g++ -std=gnu++17 -O2 -Wall -Wextra -I sim user_code.cpp sim/sim.cpp -o sim/run
python3 sim/make_track.py sim/course.txt 0        # variant 0 (default)
python3 sim/make_track.py sim/course1.txt 1       # variant 1 (harder)
./sim/run sim/course.txt 1 sim/trace.csv          # seed 1, writes a trace, prints serial output with sim time
./sim/run sim/course.txt 1 - q                    # quiet: result line only
python3 sim/plot.py sim/course.txt sim/trace.csv sim/p.png [xmin xmax ymin ymax]
SIM_D=65 SIM_TRACK=160 SIM_TAU=0.2 ./sim/run sim/course1.txt 3 - q   # change robot geometry
```

On macOS zsh, use `bash -c '…'` for loops that rely on `set -- $cfg` word-splitting.

To test MODE 1 or 2, `sed` the `#define MODE` line into a scratch copy and build that.

### What the simulator models

- **Robot:** differential drive. The wheels follow the commanded rpm with a first-order lag (`TAU`, default 0.08 s), capped at ±70.
- **Sensor bar:** 70 mm ahead of the axle (a guess). 9.525 mm pitch. Index 0 = left.
- **Raw values:** 120 to 2320, a soft edge on 19 mm lines, plus Gaussian noise (σ 40). Each `readIRRawArray` costs 1 ms of sim time. Inverted areas swap black and white.
- **Start:** a random placement error of ±4 mm and ±0.08 rad. 1.5 s of boot time.
- **Pass/fail:** progress is measured along the main path.
  - `OFF_TRACK` if the robot gets more than 120 mm from the path
  - `FINISH` at the end of the path
  - `STOPPED` or `TIMEOUT` (180 s)

### Test course

The course follows the real section order, with guessed geometry:

1. 300 mm straight start
2. Zig-zag: 5 sharp corners (±100°, or ±120° in variant 1)
3. Teardrop loop that crosses its own entry line
4. 700 mm of parallel lines, ±32 mm (±40 in variant 1), that split from and rejoin the centreline
5. Dashed S-curve: 40 mm paint, 40 mm gap
6. Four circles of radius 90 mm centred on the path, 200 mm apart (90° crossings)
7. Inverted section: a black band about 240 mm wide along the path
8. Finish straight

### Results (current code)

| Geometry (D mm / track mm / τ s) | course (v0) | course1 (v1, 120°) |
|---|---|---|
| 80 / 130 / 0.08 | FINISH 51.1 s | FINISH 65.0 s |
| 65 / 130 / 0.08 | FINISH 62.5 s | FINISH 76.5 s |
| 100 / 130 / 0.08 | FINISH 41.2 s | FINISH 117.0 s |
| 80 / 160 / 0.08 | FINISH 53.1 s | FINISH 67.2 s |
| 80 / 110 / 0.15 | FINISH 50.4 s | FINISH 50.8 s |
| 65 / 160 / 0.2 | FINISH 66.4 s | FINISH 104.0 s |
| 100 / 110 / 0.2 | FINISH 41.7 s | FINISH 42.2 s |

On v0, the states seen in order were:

1. Zig-zag corners → **PIVOT**
2. The loop crossing and the four circles → WIDE, holding course
3. Parallel lines → it locks onto one line; 34 mm max off the centreline is the line offset
4. Each dash → **GAP**
5. Inverted section → polarity flips to `inv=1`, then back to 0

It never entered SEARCH on v0. MODE 1 and MODE 2 compile; the only warnings are unused variables in those modes, which is harmless.

### Changes made because of the simulator

1. The search used to sweep only ±60° after driving 90 mm blind. At an acute corner that geometrically can't reach the outgoing leg. **Fix:** reverse to 20 mm past the gap start (sensors ignored), then sweep ±130°.
2. The search was too slow for the old 5 s stop timeout. **Fix:** `SEARCH_RPM` 25 → 35, `LOST_STOP_MS` 5000 → 9000.
3. A loop drawn as a tangent touch made the robot skip it. That was a flaw in the test course, not the code. The course now uses a teardrop loop that crosses itself.

### Simulator limits

- **Unknown on the real robot:** geometry, sensor bar position, latency, motor command rate, wheel slip, line width and track shapes. Passing in the simulator only means the logic is sensible. **Gains and speeds have to be tuned on the real robot.**
- The simulator doesn't model QTR-8RC timing, ambient light, or DDSM210 RS485 command latency.

---

## 7. Known weaknesses and ideas

1. **Acute corners (about 120° and sharper)** look like a dash ending. The outgoing leg is behind the sensor bar when the line vanishes, so the robot goes GAP → SEARCH and only recovers by backing up and sweeping. It finishes, but slowly (v1 times above). Ideas:
   - detect the corner earlier from how fast the blob is moving sideways, or from a wide reading at the edge
   - shorter `GAP_MM` if the real dashes allow it
   - a faster pivot
   - if the real zig-zag is only about 90°, this may not matter
2. **The real dash and gap lengths are unknown.** `GAP_MM` must be longer than the longest gap. Measure it on a placed test run at the dashed lines.
3. **Parallel lines:** the code follows the nearer line. If the two lines are separate paths that don't rejoin, check which one is correct. If they're close together (2 or fewer sensors of white between them) they may merge into one wide run, which is treated as a crossing and the robot holds course.
4. **Inverted detection** needs a centred white line with black on both outer sensors for 25 mm. If the robot enters the inverted section off-centre, the flip comes late, and it holds course (wide) meanwhile. If the inverted section starts with a sharp bend, this could fail. Test it with a placed run at the inverted track.
5. **The Start/Finish white line** may be a white bar across the track. Behaviour there is unknown. If the robot must stop at the finish, add detection, e.g. a wide reading after the inverted section followed by the normal pattern, or a timer.
6. **Motor command rate:** `setWheelRPM` is called every 4 ms. If the DDSM210 bus can't keep up (jerky motion, motors dropping out, `motorsOnline` false), raise `LOOP_MS` to 8–10, or only send when the value changes.
7. **Corner speed** uses a simple linear slow-down. Round 1 used a lateral-acceleration limit (speed ∝ 1/|turn rate|), which could be ported.
8. **The calibration spin costs about 3 s** on every run. Timed runs should use saved calibration (`USE_SAVED_CAL 1`) with values from a MODE 1 run. Recalibrate if the lighting or battery changes.
9. **Not tried:** `calibrateIR()`/`readLinePosition()` as a simpler fallback, and `getWheelRPMNow()` for feedback.

---

## 8. Plan for a slot

1. **Before the slot:** Compile in the editor to catch errors. Compile doesn't move the robot, but check whether it's allowed outside your slot. Have MODE 1, MODE 2 and MODE 0 versions ready to paste.
2. **MODE 1** (about 2 min): check left/right with `pos` and `FLIP_SENSORS`, check the calibration ranges, and copy `SAVED_MIN`/`SAVED_MAX`.
3. **MODE 2** (about 1 min): correct `TRACK_MM`.
4. **MODE 0 placed test runs:** Stop → @Coco → "place at <section>, facing along the track". Order:
   1. **dashed lines** (tune `GAP_MM`)
   2. **inverted track** (check that `inv` flips)
   3. **zig-zag** (PIVOT behaviour, `KP`/`KD`)
   4. **parallel lines**
   5. **four circles**

   Watch Arena Live and the serial lines.
5. **Timed runs from Start**, only when every section works. Set `USE_SAVED_CAL 1`. Raise `V_MAX` from 50 in steps of 5–10. Remember that every run from Start is scored.
6. Note what failed and where (the serial output shows the state), and fix it before the next slot.

### Questions worth asking @Coco or the organisers

- How are runs combined: best, average or all? Does a run that doesn't finish get credit for distance?
- Must the robot stop at the finish?
- Does the last slot at about 10 PM Sunday count, or does the 6 PM end apply?
- Line width, dash/gap lengths, the zig-zag corner angle, the parallel line spacing.
- Wheel diameter, distance between the wheels, and how far the sensor bar is ahead of the axle.

---

## 9. Lessons carried over from Round 1 (simulated robot)

- **A crash or DNF costs far more than a little speed.** Get reliability first, then speed.
- What worked in Round 1:
  - choosing the blob nearest the previous position (for crossings and distractions)
  - corner memory from wide readings
  - a pivot decision made once, at the moment of loss
  - steering priority when a motor saturates
  - virtual-line gap bridging using odometry
- What made things worse in Round 1: "jump rejection" after crossings, and treating a failed pivot as a plain gap instead of assuming a 90° bend.
- Round 1's code is `../controller.py`, in Python. Its structure (`_line()` blob detection, the three-branch `control()`, `_drive()`) is what `user_code.cpp` was ported from.
