#include <UserAPI.h>

// ============================================================================
//  Grand Line Racers - Round 2 line follower
//  ESP32-S3 + QTR-8RC + 2x DDSM210 (speed in RPM, capped at 70).
//
//  How it works
//   - Calibrates itself: spins left/right on the line and records each
//     sensor's min/max (or uses SAVED_MIN/SAVED_MAX if USE_SAVED_CAL is 1).
//   - Reads the raw sensors itself, so it can handle the inverted section
//     (white line on black) and pick ONE of two parallel lines.
//   - TRACK:  PD steering, slows down for corners, speeds up on straights.
//   - WIDE:   bar sees a crossing / corner side-on -> hold course, slow down,
//             remember which side the paint went.
//   - LOST:   line ran off the side (sharp corner) -> PIVOT towards it.
//             line vanished in the middle (dashed line) -> GAP: carry on
//             along the last curve for GAP_MM, then SEARCH by sweeping.
//
//  MODE 0 = race
//  MODE 1 = sensor check: calibrates, then prints sensors. Motors stay off
//           after calibration. Use it to check left/right and to get
//           SAVED_MIN/SAVED_MAX values.
//  MODE 2 = motor check: spins in place until it THINKS it turned 360 deg.
//           Watch the stream. If it really turned more than 360, TRACK_MM
//           is too big (and vice versa): TRACK_MM_new = TRACK_MM * 360 / real.
// ============================================================================
#define MODE 0

// ---- robot geometry (guesses: check with MODE 2) ----
static const float WHEEL_D_MM = 80.0f;    // wheel diameter
static const float TRACK_MM   = 130.0f;   // distance between wheel centres

// ---- speed (wheel RPM, the robot caps at 70) ----
static const float RPM_CAP   = 70.0f;
static const float V_MAX     = 50.0f;   // top speed on straights. Raise once it is reliable.
static const float V_MIN     = 20.0f;   // slowest speed while tracking
static const float CORNER_K  = 0.9f;    // speed drop per rpm of steering
static const float E_SLOW    = 0.25f;   // extra slow-down when the line is at the edge
static const float RELEASE   = 90.0f;   // rpm per second the speed recovers after a corner

// ---- steering (error is in sensor widths, -3.5..+3.5, + = line is to the LEFT) ----
static const float KP = 9.0f;     // rpm per sensor of error, added to one wheel, taken off the other
static const float KD = 0.30f;    // rpm per (sensor/second)

// ---- line detection ----
static const int   FLIP_SENSORS  = 0;     // 1 if index 0 turns out to be the RIGHTMOST sensor
static const int   AUTO_INVERT   = 1;     // detect the white-on-black section
static const float INV_CONFIRM_MM = 25.0f; // pattern must hold this far before switching polarity
static const int   WIDE_SENSORS  = 4;     // a single blob this wide = corner/crossing seen side-on
static const float EDGE          = 2.4f;  // |error| above this when lost = ran off the side

// ---- crossings / corners ----
static const float WIDE_RPM      = 30.0f; // speed while the bar sees a crossing
static const uint32_t CORNER_MEM_MS = 250; // how long a side-on corner is remembered

// ---- lost line ----
static const float PIVOT_RPM     = 30.0f; // in-place turn speed when the line ran off the side
static const float PIVOT_FWD     = 0.0f;  // forward speed while pivoting
static const float PIVOT_MAX_DEG = 100.0f; // give up pivoting after this (corner seen side-on)
static const float PIVOT_SLIDE_DEG = 170.0f; // ... or this if the line slid off (hairpin)
static const float GAP_RPM       = 35.0f; // speed across a gap (dashed line)
static const float GAP_MM        = 90.0f; // drive this far blind before searching
static const float GAP_CURVE_MM  = 40.0f; // a bend fades out over this distance into a gap
static const float SEARCH_RPM    = 35.0f;
static const float SEARCH_BACK_MM = 20.0f; // first reverse to this far past where the gap started
static const float SEARCH_DEG    = 130.0f; // then sweep this far each side
static const float SEARCH_FWD_MM = 50.0f; // then creep forward this far and sweep again
static const uint32_t LOST_STOP_MS = 9000; // give up and stop after this long without a line

// ---- run control ----
static const uint32_t LAP_STOP_MS = 0;    // stop after this long (0 = never)
static const uint32_t LOOP_MS     = 4;    // control period
static const uint32_t PRINT_MS    = 100;  // serial output period

// ---- calibration ----
static const int   USE_SAVED_CAL = 0;     // 1 = skip the calibration spin (saves ~3 s per timed run)
static const int   SAVED_MIN[8] = {100, 100, 100, 100, 100, 100, 100, 100};
static const int   SAVED_MAX[8] = {2000, 2000, 2000, 2000, 2000, 2000, 2000, 2000};
static const float CAL_RPM = 20.0f;
static const uint32_t CAL_MS = 700;       // one side of the sweep

// ============================================================================
static const int NS = 8;
static const float PI_F = 3.14159265f;

enum { TRACK, PIVOT, GAP, SEARCH, STOPPED };
static const char* STATE_NAME[] = {"TRACK", "PIVOT", "GAP", "SEARCH", "STOP"};

static int   calMin[NS], calMax[NS];
static float n[NS];            // 0 = white, 1 = black (calibrated)
static float lineV[NS];        // 0..1, 1 = line (after polarity)
static bool  inverted = false;
static float invRun = 0.0f;    // mm the "other polarity" pattern has held

static int   state = TRACK;
static float eF = 0.0f, de = 0.0f, steerAvg = 0.0f, vlim = V_MIN;
static float lastSide = 0.0f, cornerSide = 0.0f;
static uint32_t cornerT = 0, lostT = 0, startT = 0, lastT = 0, lastPrint = 0, nextTick = 0;
static float rotL = 0.0f, rotR = 0.0f;          // latest wheel rotations
static float markL = 0.0f, markR = 0.0f;        // rotations when the state started
static float gapL = 0.0f, gapR = 0.0f;          // rotations when the gap started
static int   sd = 1;                             // side to turn to (+1 left, -1 right)
static float pivotLimit = 0.0f, gapSteer = 0.0f;
static int   searchPhase = 0, searchRound = 0;
static float outL = 0.0f, outR = 0.0f;
static int   lastCnt = 0;
static float lastPos = 0.0f;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
static float sgn(float x) { return x >= 0.0f ? 1.0f : -1.0f; }
static float mmPerRot() { return PI_F * WHEEL_D_MM; }

// distance driven (mm) and angle turned (deg, + = left) since the mark
static float distSinceMark() { return ((rotL - markL) + (rotR - markR)) * 0.5f * mmPerRot(); }
static float degSinceMark() {
    return ((rotR - markR) - (rotL - markL)) * mmPerRot() / TRACK_MM * 180.0f / PI_F;
}
static void mark() { markL = rotL; markR = rotR; }

static void drive(float base, float steer) {
    float L = base - steer, R = base + steer;
    float hi = L > R ? L : R;
    if (hi > RPM_CAP) { L -= hi - RPM_CAP; R -= hi - RPM_CAP; }   // keep the turn, lose speed
    float lo = L < R ? L : R;
    if (lo < -RPM_CAP) { L += -RPM_CAP - lo; R += -RPM_CAP - lo; }
    L = clampf(L, -RPM_CAP, RPM_CAP);
    R = clampf(R, -RPM_CAP, RPM_CAP);
    outL = L; outR = R;
    setWheelRPM(L, R);
}

static void readNorm() {
    int raw[NS];
    readIRRawArray(raw);
    for (int i = 0; i < NS; i++) {
        int k = FLIP_SENSORS ? (NS - 1 - i) : i;
        int span = calMax[k] - calMin[k];
        if (span < 50) span = 50;
        n[i] = clampf((float)(raw[k] - calMin[k]) / (float)span, 0.0f, 1.0f);
    }
}

// exactly one run of `want` sensors, 1..3 long, not touching either end
static bool oneInteriorRun(const bool* dark, bool want) {
    int runs = 0, len = 0;
    for (int i = 0; i < NS; i++) {
        if (dark[i] == want) {
            if (i == 0 || dark[i - 1] != want) runs++;
            len++;
        }
    }
    return runs == 1 && len >= 1 && len <= 3 && dark[0] != want && dark[NS - 1] != want;
}

// Updates polarity, fills lineV. Returns 0 = no line, 1 = line, 2 = wide. pos in sensor widths.
static int sense(float prevPos, float movedMM, float* pos, int* cntOut) {
    readNorm();
    bool dark[NS];
    for (int i = 0; i < NS; i++) dark[i] = n[i] > 0.5f;

    if (AUTO_INVERT) {
        // inverted = white line with black on both sides; normal = black line with white on both sides
        bool other = inverted ? oneInteriorRun(dark, true) : oneInteriorRun(dark, false);
        invRun = other ? invRun + movedMM : 0.0f;
        if (invRun > INV_CONFIRM_MM) { inverted = !inverted; invRun = 0.0f; }
    }

    int cnt = 0;
    bool on[NS];
    for (int i = 0; i < NS; i++) {
        lineV[i] = inverted ? 1.0f - n[i] : n[i];
        on[i] = lineV[i] > 0.5f;
        if (on[i]) cnt++;
    }
    *cntOut = cnt;
    if (cnt == 0) return 0;

    if (cnt >= 6) {   // almost everything is "line": a crossing, or the bar is across a corner
        float ws = 0, c = 0;
        for (int k = 0; k < NS; k++) { float w = lineV[k]; ws += w; c += w * (3.5f - k); }
        *pos = c / (ws > 1e-3f ? ws : 1e-3f);
        return 2;
    }

    // contiguous blobs, pick the one closest to where the line was
    int nb = 0, bestA = -1, bestB = -1;
    float bestC = 0.0f, bestD = 1e9f;
    int i = 0;
    while (i < NS) {
        if (!on[i]) { i++; continue; }
        int j = i;
        while (j + 1 < NS && on[j + 1]) j++;
        nb++;
        int lo = i > 0 ? i - 1 : 0, hi = j < NS - 1 ? j + 1 : NS - 1;
        float ws = 0, c = 0;
        for (int k = lo; k <= hi; k++) {
            float w = lineV[k] - 0.15f;
            if (w > 0) { ws += w; c += w * (3.5f - k); }
        }
        if (ws > 0) {
            c /= ws;
            float d = fabsf(c - prevPos);
            if (d < bestD) { bestD = d; bestC = c; bestA = i; bestB = j; }
        }
        i = j + 1;
    }
    if (bestA < 0) return 0;
    *pos = bestC;
    if ((bestB - bestA + 1) >= WIDE_SENSORS || nb > 2) {
        float ws = 0, c = 0;
        for (int k = 0; k < NS; k++) { float w = lineV[k] - 0.3f; if (w > 0) { ws += w; c += w * (3.5f - k); } }
        if (ws > 0) *pos = c / ws;
        return 2;
    }
    return 1;
}

static void updateRotations() {
    getWheelRotations(&rotL, &rotR);
}

static void sweep(float l, float r, uint32_t ms) {
    setWheelRPM(l, r);
    uint32_t end = getTimeMS() + ms;
    int raw[NS];
    while (getTimeMS() < end) {
        readIRRawArray(raw);
        for (int k = 0; k < NS; k++) {
            if (raw[k] < calMin[k]) calMin[k] = raw[k];
            if (raw[k] > calMax[k]) calMax[k] = raw[k];
        }
        waitMS(2);
    }
}

static void calibrate() {
    if (USE_SAVED_CAL) {
        for (int k = 0; k < NS; k++) { calMin[k] = SAVED_MIN[k]; calMax[k] = SAVED_MAX[k]; }
    } else {
        for (int k = 0; k < NS; k++) { calMin[k] = 2500; calMax[k] = 0; }
        sweep(-CAL_RPM, CAL_RPM, CAL_MS);        // left
        sweep(CAL_RPM, -CAL_RPM, 2 * CAL_MS);    // right
        sweep(-CAL_RPM, CAL_RPM, CAL_MS);        // back to the middle
        brakeMotors();
        waitMS(100);
        int bad = 0;
        for (int k = 0; k < NS; k++) {
            if (calMax[k] - calMin[k] < 300) {   // this sensor never saw both line and floor
                bad++;
                calMin[k] = SAVED_MIN[k]; calMax[k] = SAVED_MAX[k];
            }
        }
        if (bad) userserial.printf("WARN: %d sensors had low contrast, used SAVED values\n", bad);
    }
    userserial.print("SAVED_MIN = {");
    for (int k = 0; k < NS; k++) userserial.printf("%d%s", calMin[k], k < NS - 1 ? ", " : "};\n");
    userserial.print("SAVED_MAX = {");
    for (int k = 0; k < NS; k++) userserial.printf("%d%s", calMax[k], k < NS - 1 ? ", " : "};\n");

    // starting polarity: mostly dark under the bar = we are on the inverted section
    readNorm();
    int darkCnt = 0;
    for (int k = 0; k < NS; k++) if (n[k] > 0.5f) darkCnt++;
    inverted = AUTO_INVERT && darkCnt >= 5;

    if (!USE_SAVED_CAL) {
        // turn until the line is under the middle of the bar
        uint32_t end = getTimeMS() + 1500;
        float pos = 0; int cnt = 0;
        while (getTimeMS() < end) {
            int kind = sense(0.0f, 0.0f, &pos, &cnt);
            if (kind == 0) break;
            if (fabsf(pos) < 0.6f) break;
            float s = sgn(pos) * CAL_RPM;
            setWheelRPM(-s, s);
            waitMS(LOOP_MS);
        }
        brakeMotors();
        waitMS(100);
    }
}

void userSetup() {
    userserial.println("Grand Line Racers R2");
    bool lOk = false, rOk = false;
    if (!motorsOnline(&lOk, &rOk)) userserial.printf("WARN: motors online L=%d R=%d\n", (int)lOk, (int)rOk);
    int lm = -1, rm = -1;
    readMotorMode(&lm, &rm);
    userserial.printf("motor mode L=%d R=%d (2 = velocity)\n", lm, rm);
    if (getIRSensorCount() != NS) userserial.printf("WARN: %d IR sensors, expected 8\n", getIRSensorCount());

#if MODE == 2
    resetEncoders();
    updateRotations();
    mark();
    setWheelRPM(-20.0f, 20.0f);
    uint32_t end = getTimeMS() + 15000;
    while (getTimeMS() < end) {
        updateRotations();
        if (degSinceMark() >= 360.0f) break;
        waitMS(5);
    }
    brakeMotors();
    userserial.printf("MODE 2: thinks it turned %d deg. rotL=%d/100 rotR=%d/100\n",
                      (int)degSinceMark(), (int)((rotL - markL) * 100), (int)((rotR - markR) * 100));
    return;
#endif

    calibrate();
    resetEncoders();
    updateRotations();
    mark();
    startT = lastT = lastPrint = getTimeMS();
    nextTick = startT;
    vlim = V_MIN;
    userserial.printf("start, inverted=%d\n", (int)inverted);
}

#if MODE == 1
void userLoop() {
    float pos = 0; int cnt = 0;
    int kind = sense(lastPos, 0.0f, &pos, &cnt);
    if (kind) lastPos = pos;
    int raw[NS];
    readIRRawArray(raw);
    userserial.printf("raw %4d %4d %4d %4d %4d %4d %4d %4d | kind=%d pos=%d/100 inv=%d\n",
                      raw[0], raw[1], raw[2], raw[3], raw[4], raw[5], raw[6], raw[7],
                      kind, (int)(pos * 100), (int)inverted);
    waitMS(250);
}
#elif MODE == 2
void userLoop() { waitMS(1000); }
#else
void userLoop() {
    // fixed-rate loop
    uint32_t now = getTimeMS();
    if ((int32_t)(nextTick - now) > 0) { waitMS(nextTick - now); now = getTimeMS(); }
    nextTick = now + LOOP_MS;
    float dt = (now - lastT) * 0.001f;
    if (dt <= 0.0f) dt = 0.001f;
    if (dt > 0.05f) dt = 0.05f;
    lastT = now;

    if (state == STOPPED) { stopMotors(); waitMS(50); return; }
    if (LAP_STOP_MS && now - startT > LAP_STOP_MS) {
        state = STOPPED; brakeMotors(); userserial.println("lap timer: stopped"); return;
    }

    float pL = rotL, pR = rotR;
    updateRotations();
    float moved = (fabsf(rotL - pL) + fabsf(rotR - pR)) * 0.5f * mmPerRot();

    float pos = lastPos;
    int cnt = 0;
    int kind = sense(lastPos, moved, &pos, &cnt);
    if (state == SEARCH && searchPhase == -1) kind = 0;   // don't re-latch the line behind us
    lastCnt = cnt;
    float a = clampf(dt / 0.1f, 0.0f, 1.0f);   // ~0.1 s smoothing

    if (kind == 1) {
        if (state != TRACK) { eF = pos; de = 0.0f; state = TRACK; }
        float eNew = eF + (pos - eF) * 0.6f;
        de += ((eNew - eF) / dt - de) * 0.3f;
        eF = eNew;
        lastPos = pos;
        float steer = KP * eF + KD * de;
        float target = clampf(V_MAX - CORNER_K * fabsf(steer), V_MIN, V_MAX);
        target *= 1.0f - E_SLOW * clampf(fabsf(eF) / 3.5f, 0.0f, 1.0f);
        if (target < vlim) vlim = target;
        else vlim = target < vlim + RELEASE * dt ? target : vlim + RELEASE * dt;
        steerAvg += (steer - steerAvg) * a;
        lastSide = fabsf(pos) > fabsf(eF) ? pos : eF;   // raw reading reacts faster when the line slides off
        drive(vlim, steer);
    } else if (kind == 2) {
        // crossing or corner side-on: hold course, slow down, remember the side
        state = TRACK;
        if (vlim > WIDE_RPM) vlim = WIDE_RPM;
        if (fabsf(pos) > 1.0f) { cornerSide = pos; cornerT = now; }
        drive(vlim, steerAvg * 0.5f);
    } else {
        if (state == TRACK) {
            // just lost it: overshot a bend, or a gap in a dashed line?
            lostT = now;
            mark();
            bool recent = cornerT != 0 && (now - cornerT) < CORNER_MEM_MS;
            if (fabsf(lastSide) > EDGE || recent) {
                state = PIVOT;
                sd = (int)sgn(recent ? cornerSide : lastSide);
                pivotLimit = recent ? PIVOT_MAX_DEG : PIVOT_SLIDE_DEG;
            } else {
                state = GAP;
                gapSteer = steerAvg;
                gapL = rotL; gapR = rotR;
            }
        }
        if (now - lostT > LOST_STOP_MS) {
            state = STOPPED;
            brakeMotors();
            userserial.println("lost the line for too long: stopped");
            return;
        }
        if (state == PIVOT) {
            if (fabsf(degSinceMark()) > pivotLimit) {
                // turned a long way and nothing: treat it as a right-angle bend running into a gap
                state = GAP; gapSteer = 0.0f; mark();
                gapL = rotL; gapR = rotR;
            } else {
                drive(PIVOT_FWD, sd * PIVOT_RPM);
            }
        }
        if (state == GAP) {
            float d = distSinceMark();
            if (d > GAP_MM) {
                state = SEARCH; searchPhase = -1; searchRound = 0; mark();
                sd = (int)sgn(gapSteer != 0.0f ? gapSteer : lastSide);
            } else {
                drive(GAP_RPM, gapSteer * expf(-d / GAP_CURVE_MM));
            }
        }
        if (state == SEARCH) {
            // back up near where the line ended, then sweep +SEARCH_DEG, -SEARCH_DEG,
            // back to the middle, creep forward, repeat
            if (searchPhase == -1) {
                float back = ((rotL - gapL) + (rotR - gapR)) * 0.5f * mmPerRot();
                if (back > SEARCH_BACK_MM) { drive(-SEARCH_RPM, 0.0f); }
                else { searchPhase = 0; mark(); }
            }
            float ang = degSinceMark() * sd;   // + = towards the preferred side
            float want[3] = {SEARCH_DEG, -SEARCH_DEG, 0.0f};
            if (searchPhase >= 0 && searchPhase < 3) {
                float err = want[searchPhase] - ang;
                if ((searchPhase == 0 && err <= 0) || (searchPhase == 1 && err >= 0) ||
                    (searchPhase == 2 && err <= 0)) {
                    searchPhase++;
                    if (searchPhase == 3) mark();
                } else {
                    drive(0.0f, sgn(err) * sd * SEARCH_RPM);
                }
            }
            if (searchPhase == 3) {
                if (distSinceMark() > SEARCH_FWD_MM) { searchPhase = 0; searchRound++; mark(); }
                else drive(SEARCH_RPM, 0.0f);
            }
        }
    }

    if (now - lastPrint >= PRINT_MS) {
        lastPrint = now;
        userserial.printf("t=%lu %s pos=%d cnt=%d inv=%d v=%d L=%d R=%d\n",
                          (unsigned long)(now - startT), STATE_NAME[state], (int)(lastPos * 100), lastCnt,
                          (int)inverted, (int)vlim, (int)outL, (int)outR);
    }
}
#endif
