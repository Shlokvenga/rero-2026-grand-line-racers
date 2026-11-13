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
    "alat": 2.0,          # lateral accel budget (grip is 2.0, sand 1.0)
    "kp": 550.0,          # omega = v * kp * e  (rad/s per m per m/s)
    "kd": 4.0,            # omega += kd * de/dt
    "kmin": 2.0,          # minimum effective speed used for the proportional term
    "wheel_k": 8.0,       # how hard we drive the motor model towards the wanted speed
    "e_slow": 0.2,        # speed drop at large error
    "release": 1.2,       # how fast (per s) the corner speed limit is relaxed
    "gap_v": 0.45,        # speed while bridging a gap
    "gap_dist": 0.45,     # m driven blind before starting to search
    "search_w": 7.0,      # rad/s pivot when searching for an overshot line
    "edge": 0.027,        # |e| beyond this when lost = we ran off the side
    "pivot_max": 2.0,     # rad of pivoting before we assume the bend runs into a gap
    "corner_mem": 0.3,    # s we remember a sharp corner seen side-on
    "wide_v": 0.4,        # speed limit when the bar sees a crossing / corner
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
    if wide:
        ws = sum(max(0.0, v - 0.3) for v in n)
        c = sum(max(0.0, n[k] - 0.3) * (3.5 - k) * SPACING for k in range(8)) / max(ws, 1e-9)
    return True, c, wide


def _fit(h, th):
    """Straight line (point, unit direction) leaving the last line point seen.

    Uses a second order backward difference over the last ~6 cm of line points,
    so at the exit of a bend we get the tangent at the end, not the chord.
    """
    ch, sh = math.cos(th), math.sin(th)
    if len(h) < 3:
        return (h[-1][0] if h else 0.0, h[-1][1] if h else 0.0, ch, sh)
    cx, cy = h[-1]
    b = a = None
    for qx, qy in reversed(h[:-1]):
        d = math.hypot(cx - qx, cy - qy)
        if b is None and d > 0.03:
            b = (qx, qy, d)
        if d > 0.06:
            a = (qx, qy, d)
            break
    if b is None:
        return (cx, cy, ch, sh)
    if a is None:
        dx, dy = cx - b[0], cy - b[1]
    else:
        # tangent at C from points A, B, C (about evenly spaced)
        dx = 3 * cx - 4 * b[0] + a[0]
        dy = 3 * cy - 4 * b[1] + a[1]
    n = math.hypot(dx, dy)
    if n < 1e-6:
        return (cx, cy, ch, sh)
    dx, dy = dx / n, dy / n
    if dx * ch + dy * sh < 0.3:
        return (cx, cy, ch, sh)
    return (cx, cy, dx, dy)


def control(sensors, dt, state):
    if not state:
        state.update(w=[0.0, 0.0], e=0.0, ef=0.0, de=0.0, lost=0.0, blind=0.0,
                     vlim=P["vmax"], wf=0.0, side=0.0, corner=0.0, corner_t=-9.0,
                     x=0.0, y=0.0, th=0.0, hist=[], gl=None, mode=0.0, th0=0.0, t=0.0, v=0.0, om=0.0)
    st = state
    st["t"] += dt
    seen, e, wide = _line(sensors, st["e"])

    cth, sth = math.cos(st["th"]), math.sin(st["th"])
    bx, by = st["x"] + AHEAD * cth, st["y"] + AHEAD * sth
    if seen and not wide:
        h = st["hist"]
        pe = st["ef"] + (e - st["ef"]) * 0.6
        h.append((bx - pe * sth, by + pe * cth))
        if len(h) > 40:
            del h[0]
        st["gl"] = None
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
        # crossing, or a sharp corner seen side-on: hold course, slow a bit,
        # remember which way the paint went in case the line ends here
        om = st["wf"] * 0.5
        st["vlim"] = min(st["vlim"], P["wide_v"])
        v = st["vlim"]
        st["lost"] = 0.0
        if abs(e) > 0.008:
            st["corner"] = e
            st["corner_t"] = st["t"]
    else:
        if st["lost"] == 0.0:
            # just lost the line: decide once whether we overshot a bend or hit a gap
            recent = st["t"] - st["corner_t"] < P["corner_mem"]
            if abs(st["side"]) > P["edge"] or recent:
                sd = st["corner"] if recent else st["side"]
                st["mode"] = 1.0 if sd > 0 else -1.0
                st["th0"] = st["th"]
            else:
                st["mode"] = 0.0
        st["lost"] += dt
        if st["mode"] != 0.0 and abs(st["th"] - st["th0"]) > P["pivot_max"]:
            # turned a long way and still nothing: the line must carry on in a gap
            # assume it was a right-angle bend and head off along it
            ang = st["th0"] + st["mode"] * 1.5708
            st["mode"] = 0.0
            st["blind"] = 0.0
            st["gl"] = (bx, by, math.cos(ang), math.sin(ang))
        if st["mode"] != 0.0:
            # ran off the side of the line in a corner: pivot back towards it
            om = st["mode"] * P["search_w"]
            v = 0.05
            st["vlim"] = min(st["vlim"], 0.3)
        else:
            st["blind"] += max(st["v"], 0.0) * dt
            if st["blind"] < P["gap_dist"]:
                v = min(st["vlim"], P["gap_v"])
                if st["gl"] is None:
                    st["gl"] = _fit(st["hist"], st["th"])
                px, py, dx, dy = st["gl"]
                # where would the remembered straight line cross the sensor bar?
                lx, ly = -sth, cth
                den = lx * dy - ly * dx
                if abs(den) < 0.3:
                    den = 0.3 if den >= 0 else -0.3
                ve = ((px - bx) * dy - (py - by) * dx) / den
                ve = max(-0.04, min(0.04, ve))
                om = v * P["kp"] * ve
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
    fwd = (st["w"][0] + st["w"][1]) / 2
    turn = (st["w"][1] - st["w"][0]) / (2 * HALF_W)
    lim = 2.0 / max(abs(fwd), 1e-6)
    turn = max(-lim, min(lim, turn))
    st["x"] += fwd * math.cos(st["th"]) * dt
    st["y"] += fwd * math.sin(st["th"]) * dt
    st["th"] += turn * dt
    return out[0], out[1]
