"""YOUR CONTROLLER. This and answers.yaml are the only files that count.

control() is called 100 times a second. Everything must live in this one file.
Allowed imports: math, numpy, collections, itertools, functools. Nothing else.

Team Grand Line Racers. Bot measured in the lab (noise off):
  right motor is the weak one (gain 0.9268), deadband 0.12, motor lag tau 0.15 s,
  sensor 4 is dirty (reads x0.55).
"""
import math

# ---- measured bot parameters -------------------------------------------------
GAIN = (1.0, 0.9268)      # left, right wheel speed per unit command (m/s)
DEADBAND = 0.12
TAU = 0.15
DIRTY = 4
DIRTY_K = 0.55
SPACING = 0.012
AHEAD = 0.07
HALF_W = 0.06             # half wheel base

# ---- tuning -------------------------------------------------------------------
P = {
    "vmax": 0.92,         # top forward speed asked for
    "alat": 1.55,         # lateral accel budget (grip is 2.0, sand 1.0)
    "kp": 330.0,          # omega = v * kp * e  (rad/s per m per m/s)
    "kd": 4.0,            # omega += kd * de/dt
    "kmin": 2.0,          # minimum effective speed used for the proportional term
    "wheel_k": 5.0,       # how hard we drive the motor model towards the wanted speed
    "e_slow": 0.5,        # speed drop at large error
    "release": 1.2,       # how fast (per s) the corner speed limit is relaxed
    "gap_v": 0.45,        # speed while bridging a gap
    "gap_dist": 0.45,     # m driven blind before starting to search
    "search_w": 7.0,      # rad/s pivot when searching for an overshot line
    "edge": 0.027,        # |e| beyond this when lost = we ran off the side
}


def _line(sensors, prev_e):
    """Returns (seen, e, wide). e is the line offset at the bar in m, + = left."""
    s = list(sensors)
    s[DIRTY] = s[DIRTY] / DIRTY_K
    srt = sorted(s)
    bg = (srt[0] + srt[1] + srt[2]) / 3.0
    peak = srt[-1]
    con = peak - bg
    if con < 0.22:
        return False, prev_e, False
    n = [(v - bg) / con for v in s]
    on = [v > 0.4 for v in n]
    # group contiguous sensors that see paint
    blobs, i = [], 0
    while i < 8:
        if on[i]:
            j = i
            while j + 1 < 8 and on[j + 1]:
                j += 1
            blobs.append((i, j))
            i = j + 1
        else:
            i += 1
    best, bd = None, 1e9
    for a, b in blobs:
        lo, hi = max(0, a - 1), min(7, b + 1)
        ws = sum(max(0.0, n[k] - 0.15) for k in range(lo, hi + 1))
        if ws <= 0:
            continue
        c = sum(max(0.0, n[k] - 0.15) * (3.5 - k) * SPACING for k in range(lo, hi + 1)) / ws
        d = abs(c - prev_e)
        if d < bd:
            bd, best = d, (a, b, c)
    if best is None:
        return False, prev_e, False
    a, b, c = best
    wide = (b - a) >= 3 or len(blobs) > 2
    return True, c, wide


def control(sensors, dt, state):
    if not state:
        state.update(w=[0.0, 0.0], e=0.0, ef=0.0, de=0.0, lost=0.0, blind=0.0,
                     vlim=P["vmax"], wf=0.0, side=0.0, t=0.0, v=0.0, om=0.0)
    st = state
    st["t"] += dt
    seen, e, wide = _line(sensors, st["e"])

    if seen and not wide:
        if st["lost"] > 0:
            st["ef"] = e
            st["de"] = 0.0
        ef_new = st["ef"] + (e - st["ef"]) * 0.6
        st["de"] += ((ef_new - st["ef"]) / dt - st["de"]) * 0.3
        st["ef"] = ef_new
        st["e"] = e
        st["lost"] = 0.0
        st["blind"] = 0.0
        e = st["ef"]
        vcur = max(st["v"], 0.0)
        om = max(vcur, P["kmin"] * 0.1) * P["kp"] * e + P["kd"] * st["de"]
        # corner speed limit: fast attack, slow release
        need = abs(om)
        lim = P["vmax"] if need < 1e-3 else min(P["vmax"], P["alat"] / need)
        if lim < st["vlim"]:
            st["vlim"] = lim
        else:
            st["vlim"] = min(lim, st["vlim"] + P["release"] * dt)
        v = st["vlim"] * (1.0 - P["e_slow"] * min(1.0, abs(e) / 0.04))
        st["wf"] += (om - st["wf"]) * 0.05
        st["side"] = e
    elif seen and wide:
        # crossing or junk: hold course
        om = st["wf"]
        v = st["vlim"]
        st["lost"] = 0.0
    else:
        st["lost"] += dt
        if abs(st["side"]) > P["edge"]:
            # ran off the side of the line in a corner: pivot back towards it
            sgn = 1.0 if st["side"] > 0 else -1.0
            om = sgn * P["search_w"]
            v = 0.05
            st["vlim"] = min(st["vlim"], 0.3)
        else:
            st["blind"] += max(st["v"], 0.0) * dt
            if st["blind"] < P["gap_dist"]:
                om = st["wf"]
                v = min(st["vlim"], P["gap_v"])
            else:
                # sweep search, growing
                k = st["lost"]
                om = P["search_w"] * math.sin(k * 3.0)
                v = 0.05

    # wheel speeds wanted
    # keep the omega within what grip allows at this speed
    vl = v - om * HALF_W
    vr = v + om * HALF_W
    st["v"] = v
    st["om"] = om
    out = []
    for i, u in enumerate((vl, vr)):
        w = st["w"][i]
        tgt = w + (u - w) * P["wheel_k"]
        c = tgt / GAIN[i]
        c = max(-1.0, min(1.0, c))
        if abs(c) < DEADBAND:
            c = 0.0 if abs(c) < DEADBAND * 0.5 else math.copysign(DEADBAND, c)
        real = 0.0 if abs(c) < DEADBAND else c * GAIN[i]
        st["w"][i] = w + (real - w) * dt / TAU
        out.append(c)
    return out[0], out[1]
