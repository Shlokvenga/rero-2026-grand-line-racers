# Isla ReRo: Round 1 of the ReRo Online Hackathon 2026

Welcome to **Isla ReRo**, a small resort island where little delivery bots carry coconuts
from hut to hut by following painted paths. You have just been handed one of those bots.
It has a few quirks. Get it round the island as fast as you can without ending up in the lagoon.

Run by IEEE RAS PESU, PES University. The top teams go through to Round 2 (the 24 hour
remote hackathon on real bots, 14 and 15 Nov).

## The short version

- **Your clock is already running.** You have **3 hours from the moment this repo was created**,
  and nothing pushed after **23:00 IST on Friday 13 November 2026** counts, whichever comes first.
- Edit **only** `controller.py` and `answers.yaml`. Nothing else is read by the grader.
- **Submit by pushing to `main`.** Your last push before your cutoff is your submission.
- Score is out of 1000: **Part A** (12 questions) is 300, **Part B** (your controller) is 700.
- Part B is ranked on **hidden tracks you never see**, on **your own bot**, which is not the
  same as anybody else's.
- AI tools are allowed. Pasting this README into one and pushing whatever comes back will not
  get you far. Making it run experiments on your bot and test on tracks you build will.

## Get going (5 minutes)

You need Python 3.9 or newer.

```bash
git clone <your repo url>
cd <your repo>
pip install numpy matplotlib
python run.py
```

No local Python? Edit `controller.py` and `answers.yaml` right on github.com (open the file, click
the pencil icon, then **Commit changes**). Every commit runs the practice check automatically: open
the **Actions** tab of your repo and click the latest run to see your lap times and practice score.
(GitHub Codespaces is not available for these repos.)

`python run.py` drives your controller round both practice tracks, prints your lap times and
saves a picture of each run in `runs/`. More options:

```bash
python run.py lagoon_run        # one track
python run.py --seed 7          # same noise every time, so you can compare changes
python run.py my_track.json     # a track you made yourself
python lab.py                   # the test bench for measuring your bot
```

## Part B: the controller (700 points)

Write `control()` in `controller.py`. It is called 100 times a second:

```python
def control(sensors, dt, state):
    # sensors: 8 floats in [0, 1], index 0 is the leftmost. High = that sensor sees the line.
    # dt:      0.01 (seconds since the last call)
    # state:   a dict, empty at the start of each run, yours to remember things in
    return left_motor, right_motor      # each in [-1, 1]
```

### The bot

- Two driven wheels 12 cm apart. A motor command of 1.0 is roughly 1 m/s.
- A bar of 8 line sensors, 12 mm apart, 7 cm in front of the axle. The line is 20 mm wide.
- Sensor readings are noisy.
- **Grip is limited.** Take a corner too fast and the bot slides wide instead of turning.

### Your bot is not like the others

Every team's bot is built slightly differently. Yours is decided by your repo name, and it is
the same bot in practice and in final grading. All bots have:

- one motor that is weaker than the other, so it does not drive straight on equal commands
- a deadband: motors ignore commands that are too small
- lag: motors take a moment to reach the speed you ask for
- one dirty sensor that reads low

How weak, how much lag, which sensor? That is for you to measure. See `lab.py` and Part A.

### The island

Paths are closed loops made of straights and corners, some of them tight. Besides that:

| Hazard | What happens |
| --- | --- |
| **Broken boardwalk** (gap) | The paint is missing for a stretch. Keep going and pick the line up again. |
| **Palm shade** | Sensors see much less contrast: the line reads lower and the ground reads higher. |
| **Sand** | Wheels turn slower and there is far less grip. |
| **Crossings** | A path can cross itself. Go straight over. |

The two practice tracks only show you mild versions of some of these. **The hidden tracks have
longer gaps, more shade, tighter corners, sand in awkward places, and crossings.** A controller
tuned only to the practice tracks will not survive them. Build your own test tracks: the format
is a small JSON file, described at the top of `Track` in `island/sim.py`.

### How a run is scored (0 to 100 per run)

- **Did not finish:** `15 x (fraction of the lap completed)`.
- **Finished:** `15 + 85 x (average speed - 0.25) / 0.75`, with speed in m/s. A lap at 1 m/s
  average would be 100. A lap at 0.25 m/s or slower is 15.
- **Minus** 5 points for every second the sensor bar is more than 5 cm from the path (max 15).

A run ends early if you stray 30 cm from the path, stay off it for 3 seconds, turn round and
head the wrong way, or take far too long. So: finishing beats not finishing, then speed counts,
and a fast controller that falls off scores less than a slow one that gets home.

Your Part B score is the average over every hidden track, each run several times with
different noise, scaled to 700. The starter controller in this repo finishes the practice
tracks slowly. That is your floor, not your target.

## Part A: fundamentals (300 points)

12 short questions in `QUESTIONS.md`, 25 points each. Half are PID and robotics fundamentals.
The other half ask you to **measure your own bot**, so every team has different right answers.
Those measurements are also exactly what you need to do well in Part B. Put numbers in
`answers.yaml`, and fill in your team name there too.

## How to submit

```bash
git add controller.py answers.yaml
git commit -m "better controller"
git push
```

Push early and push often. Only the last push before your cutoff is graded, so there is no
penalty for pushing 30 times. Every push also runs a quick check (the **Actions** tab) that
tells you if your controller breaks a rule and shows your practice score. That check is only
feedback. The real ranking is computed by the organisers after the deadline.

## Rules

1. **One repo per team**, started by the registered team leader. Registered teammates are invited
   to it and can push too. Whatever is on `main` at your cutoff is the team's one submission.
2. Only `controller.py` and `answers.yaml` are graded. Everything must be inside
   `controller.py`: the grader does not see any other file you add.
3. `controller.py` may import only `math`, `numpy`, `collections`, `itertools` and `functools`.
   No file access, no network, no reaching into the simulator. A controller that breaks this
   scores 0 for Part B. `python run.py --check` tells you if you are breaking it.
4. Do not edit anything else (`island/`, `run.py`, `tracks/`, the workflow). The grader uses
   its own copies, so editing them only fools your own practice runs, and it gets flagged.
5. Your cutoff is 3 hours after this repo was created, or 23:00 IST, whichever is earlier.
   Pushes after that are ignored. Times are taken from GitHub's servers, not from your commits.
6. AI tools are allowed. Sharing code or answers with other teams is not.
7. Keep this repo private. The organisers' decision on the ranking is final.

## A few honest tips

- Measure first. Ten minutes in `lab.py` tells you what your bot actually does.
- Finish every track before you chase speed. One crash costs more than a second of lap time.
- Each practice run has different noise. If it only works on `--seed 7`, it does not work.
- Fill in `answers.yaml` early. It is 30% of the score and does not need a perfect controller.

## Help

Something broken on our side (not in your controller)? Message the organisers in the event
WhatsApp group. Have fun, and mind the lagoon.
