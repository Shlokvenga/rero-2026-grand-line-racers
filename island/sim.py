"""Isla ReRo line follower sim.

DO NOT EDIT. The final grader uses its own copy of this file, so changes here
only make your practice runs lie to you.
"""
import json
import math
import os
import random
import subprocess
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

DT = 0.01               # control period (s). control() is called 100 times a second
N_SENSORS = 8           # index 0 is the leftmost sensor, 7 the rightmost
SENSOR_SPACING = 0.012  # m between neighbouring sensors
SENSOR_AHEAD = 0.07     # m, the sensor bar sits this far in front of the axle
WHEEL_BASE = 0.12       # m between the two wheels
V_MAX = 1.0             # m/s wheel speed at command 1.0 on a perfect motor
GRIP = 2.0              # m/s^2 of sideways grip. Corner faster than this and you slide wide
BLUR = 0.006            # m, soft edge of the painted line as the sensors see it
SAND_SPEED = 0.7        # wheels only reach this fraction of their speed on sand
SAND_GRIP = 0.5         # and sand has only this fraction of the grip
OFF_PATH = 0.05         # m, sensor bar further than this from the path counts as off the path
LOST_DIST = 0.30        # m, this far from the path and the run is over
LOST_TIME = 3.0         # s continuously off the path and the run is over
MIN_AVG_SPEED = 0.12    # m/s, slower than this on average and the run times out
WALL_LIMIT = 60.0       # s of real time allowed for one run


def team_id():
    """Your team id is the name of your GitHub repo. It decides which bot you got."""
    t = os.environ.get("RERO_TEAM") or os.environ.get("GITHUB_REPOSITORY") or ""
    if not t:
        try:
            t = subprocess.run(["git", "config", "--get", "remote.origin.url"], cwd=ROOT,
                               capture_output=True, text=True).stdout.strip()
        except OSError:
            t = ""
    t = t.replace("\\", "/").rstrip("/").split("/")[-1].split(":")[-1]
    return (t[:-4] if t.endswith(".git") else t).lower() or "demo"


class Bot:
    """One delivery bot. No two bots on the island are quite the same.

    Use it on its own as a test bench (see lab.py):
        bot = Bot(noise=False)
        bot.step(0.5, 0.5)      # one 10 ms tick with these motor commands
        bot.x, bot.y, bot.heading, bot.speed
    """

    def __init__(self, team=None, noise=True, rng=None):
        self.team = team or team_id()
        q = random.Random("isla-rero-2026:" + self.team)
        weak, m = q.choice("LR"), q.uniform(0.06, 0.10)
        self._gain = (1 - m, 1.0) if weak == "L" else (1.0, 1 - m)
        self._deadband = round(q.uniform(0.10, 0.16), 2)
        self._tau = round(q.uniform(0.12, 0.18), 2)
        self._dirty = q.randrange(2, 6)
        self._noise = noise
        self._rng = rng or random.Random()
        self.reset()

    def reset(self, x=0.0, y=0.0, heading=0.0):
        self.x, self.y, self.heading = x, y, heading
        self._w = [0.0, 0.0]
        self.speed = 0.0

    def step(self, left, right, sand=False):
        """Advance one tick (DT seconds) with motor commands in [-1, 1]."""
        terrain = SAND_SPEED if sand else 1.0
        v = []
        for i, c in enumerate((left, right)):
            c = max(-1.0, min(1.0, float(c)))
            target = 0.0 if abs(c) < self._deadband else c * V_MAX * self._gain[i] * terrain
            self._w[i] += (target - self._w[i]) * DT / self._tau
            v.append(self._w[i] * (1 + self._rng.gauss(0, 0.02)) if self._noise else self._w[i])
        fwd = (v[0] + v[1]) / 2
        turn = (v[1] - v[0]) / WHEEL_BASE
        lim = GRIP * (SAND_GRIP if sand else 1.0) / max(abs(fwd), 1e-6)
        turn = max(-lim, min(lim, turn))
        self.x += fwd * math.cos(self.heading) * DT
        self.y += fwd * math.sin(self.heading) * DT
        self.heading += turn * DT
        self.speed = fwd

    def sensor_points(self):
        c, s = math.cos(self.heading), math.sin(self.heading)
        cx, cy = self.x + SENSOR_AHEAD * c, self.y + SENSOR_AHEAD * s
        off = (np.arange(N_SENSORS) - (N_SENSORS - 1) / 2) * -SENSOR_SPACING  # + is left
        return np.stack([cx - s * off, cy + c * off], axis=1), (cx, cy)

    def read(self, track, shade=False):
        """Sensor readings in [0, 1]. High means the sensor is over the painted line."""
        pts, _ = self.sensor_points()
        v = track.paint(pts)
        v = v * 0.5 + 0.18 if shade else v * 0.9 + 0.04
        v[self._dirty] *= 0.55
        if self._noise:
            v = v + np.array([self._rng.gauss(0, 0.03) for _ in range(N_SENSORS)])
        return [float(a) for a in np.clip(v, 0.0, 1.0)]


class Track:
    """A closed loop of painted line, loaded from JSON.

    {"name": "...", "points": [[x, y], ...], "zones": [{"type": "gap", "from": 0.30, "to": 0.32}]}
    points are in metres and the loop closes itself. Zones are fractions of the lap:
      gap   no paint (the boardwalk is broken), drive on and find the line again
      shade sensors see less contrast under the palms
      sand  wheels are slower and there is much less grip
    Paths may also cross themselves. Go straight over a crossing.
    """

    def __init__(self, path):
        if not os.path.exists(path):
            path = os.path.join(ROOT, "tracks", path + ".json")
        with open(path) as f:
            d = json.load(f)
        self.name = d.get("name", os.path.basename(path))
        self.width = d.get("line_width", 0.02)
        self.zones = d.get("zones", [])
        p = np.array(d["points"], float)
        p = np.vstack([p, p[:1]])
        s = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
        self.length = float(s[-1])
        self.n = max(8, int(round(self.length / 0.01)))
        u = np.linspace(0, self.length, self.n, endpoint=False)
        self.a = np.stack([np.interp(u, s, p[:, 0]), np.interp(u, s, p[:, 1])], axis=1)
        self.d = np.roll(self.a, -1, axis=0) - self.a
        self.inv = 1.0 / np.maximum((self.d ** 2).sum(1), 1e-12)
        mid = (np.arange(self.n) + 0.5) / self.n
        painted = np.ones(self.n, bool)
        for z in self.zones:
            if z["type"] == "gap":
                painted &= ~((mid >= z["from"]) & (mid < z["to"]))
        self._pa, self._pd, self._pinv = self.a[painted], self.d[painted], self.inv[painted]

    def zone(self, frac, kind):
        frac %= 1.0
        return any(z["type"] == kind and z["from"] <= frac < z["to"] for z in self.zones)

    def paint(self, pts):
        """How much painted line each point sees, 0 to 1."""
        c = pts.mean(0)
        near = (np.abs(self._pa[:, 0] - c[0]) < 0.09) & (np.abs(self._pa[:, 1] - c[1]) < 0.09)
        if not near.any():
            return np.zeros(len(pts))
        pa, pd = self._pa[near], self._pd[near]
        ap = pts[:, None, :] - pa[None]
        t = np.clip((ap * pd).sum(-1) * self._pinv[near], 0, 1)
        dist = np.hypot(ap[..., 0] - t * pd[:, 0], ap[..., 1] - t * pd[:, 1]).min(1)
        return np.clip((self.width / 2 + BLUR - dist) / (2 * BLUR), 0, 1)

    def locate(self, x, y, k=None):
        """Nearest point on the path near segment k. Returns (k, fraction along it, distance)."""
        idx = np.arange(self.n) if k is None else np.arange(k - 5, k + 31)
        a, d = self.a[idx % self.n], self.d[idx % self.n]
        t = np.clip(((x - a[:, 0]) * d[:, 0] + (y - a[:, 1]) * d[:, 1]) * self.inv[idx % self.n], 0, 1)
        dist = np.hypot(x - a[:, 0] - t * d[:, 0], y - a[:, 1] - t * d[:, 1])
        j = int(dist.argmin())
        return int(idx[j]), float(t[j]), float(dist[j])

    def start_pose(self):
        return float(self.a[0, 0]), float(self.a[0, 1]), math.atan2(self.d[0, 1], self.d[0, 0])


def run(control, track, team=None, seed=None, record=False):
    """Drive one lap of `track` with `control`. Returns a dict describing how it went."""
    rng = random.Random(seed)
    bot = Bot(team, rng=rng)
    bot.reset(*track.start_pose())
    _, (cx, cy) = bot.sensor_points()
    k, t, _ = track.locate(cx, cy)
    start = (k + t) / track.n
    state, off_time, off_run, reason, path = {}, 0.0, 0.0, "", []
    t_max = track.length / MIN_AVG_SPEED
    wall0 = time.perf_counter()
    steps, lap, best = 0, 0.0, 0.0
    while True:
        frac = start + lap
        try:
            out = control(bot.read(track, track.zone(frac, "shade")), DT, state)
            left, right = float(out[0]), float(out[1])
            if not (math.isfinite(left) and math.isfinite(right)):
                raise ValueError("control() returned a non-finite number")
        except Exception as e:  # their code, their crash
            reason = "controller crashed: %s: %s" % (type(e).__name__, e)
            break
        bot.step(left, right, track.zone(frac, "sand"))
        steps += 1
        _, (cx, cy) = bot.sensor_points()
        k, t, dist = track.locate(cx, cy, k)
        lap = (k + t) / track.n - start
        if record:
            path.append((bot.x, bot.y))
        if dist > OFF_PATH:
            off_time += DT
            off_run += DT
        else:
            off_run = 0.0
        best = max(best, lap)
        if lap >= 1.0:
            break
        if lap < best - 0.05:
            reason = "turned around and headed back the wrong way"
            break
        if dist > LOST_DIST or off_run > LOST_TIME:
            reason = "wandered off the path and into the lagoon"
            break
        if steps * DT > t_max:
            reason = "ran out of time (the coconuts went warm)"
            break
        if steps % 500 == 0 and time.perf_counter() - wall0 > WALL_LIMIT:
            reason = "controller is too slow to run in real life"
            break
    res = {"track": track.name, "finished": not reason, "time": round(steps * DT, 2),
           "progress": round(max(0.0, min(1.0, best)), 4), "off_path_time": round(off_time, 2),
           "length": round(track.length, 2), "reason": reason}
    res["score"] = score(res)
    if record:
        res["path"] = path
    return res


def score(res):
    """0 to 100 for one run. Finish first, then go fast, and stay on the path.

    Not finished: 15 x the fraction of the lap you covered.
    Finished:     15 + 85 x (average speed - 0.25) / 0.75, speed in m/s, so a 1 m/s lap is 100
                  and anything at or under 0.25 m/s is 15. Minus 5 per second off the path (max 15).
    """
    if not res["finished"]:
        return round(15 * res["progress"], 2)
    speed = res["length"] / res["time"]
    fast = 85 * max(0.0, min(1.0, (speed - 0.25) / 0.75))
    return round(max(15 * res["progress"], 15 + fast - min(15.0, 5 * res["off_path_time"])), 2)
