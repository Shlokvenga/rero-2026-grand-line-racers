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
    "alat": 2.3,          # lateral accel budget (grip is 2.0, sand 1.0)
    "kp": 550.0,          # omega = v * kp * e  (rad/s per m per m/s)
    "kd": 4.0,            # omega += kd * de/dt
    "kmin": 2.0,          # minimum effective speed used for the proportional term
    "wheel_k": 8.0,       # how hard we drive the motor model towards the wanted speed
    "e_slow": 0.2,        # speed drop at large error
    "release": 1.2,       # how fast (per s) the corner speed limit is relaxed
    "gap_v": 0.45,        # speed while bridging a gap
    "gap_curve_len": 0.2,   # m over which a bend is assumed to carry on into a gap
    "search_run": 0.25,   # m to creep sideways on the first search leg
    "gap_dist": 0.35,     # m driven blind before starting to search
    "search_w": 7.0,      # rad/s pivot when searching for an overshot line
    "edge": 0.027,        # |e| beyond this when lost = we ran off the side
    "pivot_max": 1.6,     # rad of pivoting before we assume the bend runs into a gap
    "wide_str": 2.6,      # summed paint on one blob above this = two lines merging
    "pivot_fail_90": 1,   # after a failed pivot assume a right-angle bend (else: plain gap)
    "steer_prio": 1,      # keep the turn rate when a wheel would saturate
    "pivot_max_slide": 2.9,  # rad of pivoting allowed when the line slid off the side
    "lead": 0.0,          # s of line drift used to guess which side the line left by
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
    strength = sum(n[k] for k in range(a, b + 1))
    wide = (b - a) >= 3 or len(blobs) > 2 or strength > P["wide_str"]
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
                     x=0.0, y=0.0, th=0.0, hist=[], gl=None, mode=0.0, th0=0.0, kf=0.0, gk=0.0, gs=0.0, srch=None, chk=None, uturn=0.0, pmax=1.6, t=0.0, v=0.0, om=0.0)
    st = state
    st["t"] += dt
    seen, e, wide = _line(sensors, st["e"])

    cth, sth = math.cos(st["th"]), math.sin(st["th"])
    ck = st["chk"]
    if st["uturn"] == 0.0 and ck is not None and st["t"] < ck[2] and cth * ck[0] + sth * ck[1] < -0.3:
        st["uturn"] = 1.0 if (cth * ck[1] - sth * ck[0]) > 0 else -1.0
    if st["uturn"] != 0.0:
        if cth * ck[0] + sth * ck[1] > 0.6:
            st["uturn"] = 0.0
            st["chk"] = None
            st["lost"] = 0.01
        else:
            return _drive(st, 0.0, st["uturn"] * P["search_w"], dt)
    bx, by = st["x"] + AHEAD * cth, st["y"] + AHEAD * sth
    if seen and not wide:
        h = st["hist"]
        pe = st["ef"] + (e - st["ef"]) * 0.6
        h.append((bx - pe * sth, by + pe * cth))
        if len(h) > 40:
            del h[0]
        st["gl"] = None
        if st["srch"] is not None:
            # found a line after searching: make sure we follow it the right way
            st["chk"] = (st["srch"][0], st["srch"][1], st["t"] + 0.8)
        st["srch"] = None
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
            pred = st["side"] + st["de"] * P["lead"]
            if abs(pred) > P["edge"] or recent:
                sd = st["corner"] if recent else pred
                st["mode"] = 1.0 if sd > 0 else -1.0
                st["th0"] = st["th"]
                # a corner seen side-on is about a right angle; a line that slid
                # off the side may be a hairpin, so keep turning for longer
                st["pmax"] = P["pivot_max"] if recent else P["pivot_max_slide"]
            else:
                st["mode"] = 0.0
        st["lost"] += dt
        if st["mode"] != 0.0 and abs(st["th"] - st["th0"]) > st["pmax"]:
            # turned a long way and still nothing: the line must carry on in a gap
            if P["pivot_fail_90"]:
                # assume it was a right-angle bend and head off along it
                ang = st["th0"] + st["mode"] * 1.5708
                st["gl"] = (bx, by, math.cos(ang), math.sin(ang))
            else:
                # treat it as a gap after all, along the line we last saw
                st["gl"] = None
            st["mode"] = 0.0
            st["blind"] = 0.0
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
                    st["gk"] = max(-12.0, min(12.0, st["kf"]))
                    st["gs"] = 0.0
                px, py, dx, dy = st["gl"]
                # bend the remembered line the way the path was curving, fading out
                ds = max(st["v"], 0.0) * dt
                k = st["gk"] * math.exp(-st["gs"] / P["gap_curve_len"])
                st["gs"] += ds
                ca, sa = math.cos(k * ds), math.sin(k * ds)
                px, py = px + dx * ds, py + dy * ds
                dx, dy = dx * ca - dy * sa, dx * sa + dy * ca
                st["gl"] = (px, py, dx, dy)
                # where would the remembered straight line cross the sensor bar?
                lx, ly = -sth, cth
                den = lx * dy - ly * dx
                if abs(den) < 0.3:
                    den = 0.3 if den >= 0 else -0.3
                ve = ((px - bx) * dy - (py - by) * dx) / den
                ve = max(-0.04, min(0.04, ve))
                om = v * P["kp"] * ve
            else:
                # still nothing: turn towards the side the path was bending and
                # creep across where it should be, then try the other side
                if st["srch"] is None:
                    sg = 1.0 if st["gk"] >= 0 else -1.0
                    st["srch"] = [st["gl"][2], st["gl"][3], sg, 0, 0.0]
                dx0, dy0, sg, ph, run_ = st["srch"]
                base = math.atan2(dy0, dx0)
                want = base + sg * (1.5708 if ph == 0 else -1.5708)
                err = math.atan2(math.sin(want - st["th"]), math.cos(want - st["th"]))
                if abs(err) > 0.25:
                    om = max(-P["search_w"], min(P["search_w"], 12.0 * err))
                    v = 0.05
                else:
                    om = 8.0 * err
                    v = 0.3
                    run_ += max(st["v"], 0.0) * dt
                    lim_run = P["search_run"] * (1 if ph == 0 else 2)
                    if run_ > lim_run and ph == 0:
                        ph, run_ = 1, 0.0
                st["srch"] = [dx0, dy0, sg, ph, run_]

    return _drive(st, v, om, dt)


def _drive(st, v, om, dt):
    """Turn wanted forward speed and turn rate into motor commands via the motor model."""
    # wheel speeds wanted
    # keep the omega within what grip allows at this speed
    vl = v - om * HALF_W
    vr = v + om * HALF_W
    if P["steer_prio"]:
        # the weak motor tops out first: give up forward speed, not steering
        over = max(vl / GAIN[0], vr / GAIN[1]) - 1.0
        if over > 0 and v > 0:
            sh = over * min(GAIN)
            vl -= sh
            vr -= sh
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
    if fwd > 0.05:
        st["kf"] += (turn / fwd - st["kf"]) * min(1.0, fwd * dt / 0.03)
    return out[0], out[1]
