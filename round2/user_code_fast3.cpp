#include <UserAPI.h>

// ============================================================================
//  Grand Line Racers - Round 2 line follower  [FAST3: FAST2 speeds, but loop + fork zone capped at 45 rpm, adv/pivot 35 there]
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
//  MODE 1 = sensor check: calibrates, turns a little left and says whether the steering sign is right
//           (STEER SIGN OK / WRONG), then prints sensors. Motors stay off
//           after calibration. Use it to check left/right and to get
//           SAVED_MIN/SAVED_MAX values.
//  MODE 2 = geometry check: spins on the line and prints TRACK_MM_new and AHEAD_MM to paste in.
//           (old note:) spins in place until it THINKS it turned 360 deg.
//           Watch the stream. If it really turned more than 360, TRACK_MM
//           is too big (and vice versa): TRACK_MM_new = TRACK_MM * 360 / real.
// ============================================================================
#define MODE 0

// ---- robot geometry (guesses: check with MODE 2) ----
static const float WHEEL_D_MM = 79.0f;    // wheel diameter (team measured 78-80 mm)
static const float TRACK_MM   = 130.0f;   // distance between wheel centres
static const float AHEAD_MM   = 125.0f;   // axle -> sensor bar (measured on the robot: MODE 2 122, MODE 1 ~138)

// ---- where the run starts (real track; odometer values are what the real robot printed, ~5% above the map) ----
// The Start line is just after the inverted strip. The code keeps an odometer and a heading and behaves
// differently along the lap, so a placed test run must say where it begins:
//                                        START_ODO_MM  START_HDG_DEG  START_CIRCLES
//   Start line (timed runs)                    0            0             0
//   straight before the zig-zag             3300         -180             0
//   straight between zig-zag and loop       6600         -180             0
//   long line before the dashes             9300            0             0
//   on the dashes / the U / the line into the four circles
//                                          12500            0             1
//   after the circles                      16000            0             0
static const float START_ODO_MM  = 0.0f;
static const float START_HDG_DEG = 0.0f;  // heading at the placement relative to the Start direction (+ = left)
static const int   START_CIRCLES = 0;     // 1 = the left/right/left choices for the four circles are armed from the start

// ---- speed (wheel RPM, the robot caps at 70) ----
static const float RPM_CAP   = 70.0f;
static const float V_MAX     = 68.0f;   // top speed on straights. Raise once it is reliable.
static const float V_MIN     = 20.0f;   // slowest speed while tracking
static const float CORNER_K  = 0.9f;    // speed drop per rpm of steering
static const float E_SLOW    = 0.25f;   // extra slow-down when the line is at the edge
static const float RELEASE   = 90.0f;   // rpm per second the speed recovers after a corner
static const float LOOPZ_VMAX = 45.0f;     // FAST3: speed cap from the end of the zig-zag to after the fork
static const float LOOPZ_FROM = 6300.0f;   // odometer (zig-zag ends ~6300, loop ~7100, fork ~8600, dead end ~10100)
static const float LOOPZ_TO   = 9400.0f;

// ---- steering (error is in sensor widths, -3.5..+3.5, + = line is to the LEFT) ----
static const float KP = 9.0f;     // rpm per sensor of error, added to one wheel, taken off the other
static const float KD = 0.30f;    // rpm per (sensor/second)

// ---- line detection ----
static const int   FLIP_SENSORS  = 0;     // 1 if index 0 turns out to be the RIGHTMOST sensor
static const int   AUTO_INVERT   = 1;     // detect the white-on-black section
static const float INV_CONFIRM_MM = 25.0f; // pattern must hold this far before switching polarity
static const float LINE_TH       = 0.18f; // a sensor is "on the line" above this (real line straddling two sensors reads only ~0.45 each)
static const int   WIDE_SENSORS  = 4;     // a single blob this wide = corner/crossing seen side-on
static const float EDGE          = 2.4f;  // |error| above this when lost = ran off the side

// ---- crossings / corners ----
static const float WIDE_RPM      = 30.0f; // speed while the bar sees a crossing

// ---- lost line ----
static const float PIVOT_RPM     = 40.0f; // in-place turn speed when the line ran off the side
static const float PIVOT_FWD     = 0.0f;  // forward speed while pivoting
static const float PIVOT_SLIDE_DEG = 170.0f; // ... or this if the line slid off (hairpin)
static const float PIVOT_MIN_DEG = 30.0f;  // corner turn: ignore the sensors for the first part of the turn
static const float GAP_RPM       = 45.0f; // speed across a gap (dashed line)
static const float GAP_MM        = 60.0f; // blind distance before searching, early part of the lap (zig-zag is 130 mm from the board edge)
static const float GAP_LONG_MM   = 170.0f; // same, once the dashed section can come up (real gaps are 105-140 mm)
static const float DASH_FROM_MM  = 7600.0f; // odometer after which gaps may be long (zig-zag ends ~6300, dead end ~10100)
static const float ZIG_FROM_MM   = 3700.0f; // zig-zag zone: from the straight before it (4th corner is at ~3150, 1st tip ~4300)
static const float ZIG_TO_MM     = 6500.0f; // ... to after the 6th tip (~6150); the loop starts at ~7100
static const float CROSS_FROM_MM = 6500.0f; // the loop's crossing can only come after this
static const float ADV_FRAC      = 0.6f;  // corner: drive this fraction of AHEAD_MM before turning (stopping short is safe, overshooting is not)
static const float CIRC_ADV_MM   = 25.0f; // circles exit: the branch is only 150 mm long, so turn almost at once
static const float ADV_RPM       = 40.0f; // speed while driving the axle onto a corner
static const int   LOST_FRAMES   = 3;     // empty readings in a row before the line counts as lost
static const float PIVOT_CORNER_DEG = 135.0f; // corner turn limit: further round we would find the line we came on
static const float HINT_MM       = 60.0f; // a side branch seen this recently = the line turned that way
static const int   FORK_SIDE     = -1;    // at the fork after the loop take the right branch (-1) / left (+1) / nearest (0)
static const int   PROBE_SIDE    = -1;    // dead end with no clue: look right first (the dashes start to the right)
static const float PROBE_DEG     = 90.0f;  // dead end: turn this far, drive PROBE_MM, sweep +/-PROBE_SWEEP there
static const float PROBE_MM      = 90.0f;
static const float PROBE_SWEEP   = 75.0f;
static const float PROBE_PAST_MM = 15.0f; // before probing, put the axle this far past where the line ended
// four circles: left at the Y, right where the two circles touch, left at the T on top
static const int   CIRC_SCRIPT[3] = {+1, -1, +1};
static const int   CIRC_GAPS     = 3;     // dashes bridged before the circles logic may arm
static const float CIRC_ARM_MM   = 1200.0f; // ... and this far after the last dash
static const float GAP_CURVE_MM  = 40.0f; // a bend fades out over this distance into a gap
static const float SEARCH_RPM    = 35.0f;
static const float SEARCH_BACK_MM = 20.0f; // first reverse to this far past where the gap started
static const float SEARCH_DEG    = 110.0f; // then sweep this far each side
static const float SEARCH_FWD_MM = 50.0f; // then creep forward this far and sweep again
static const uint32_t LOST_STOP_MS = 25000; // give up and stop after this long without a line

// ---- inverted strip (after the circles) and finish ----
// The strip reads darker than the black tape (calibration saturates there), so a narrow white line half under
// a sensor is invisible to the normal sensing. The strip tracker looks for the white line by contrast with the
// strip itself, holds the strip's heading when it cannot see it, and steers away from the strip's edges.
static const int   STRIP_MODE    = 1;       // 1 = use the strip tracker after the circles
static const float STRIP_RPM     = 50.0f;   // speed on the strip
static const float STRIP_KH      = 1.0f;    // heading hold: rpm of steering per degree off
static const float STRIP_WL      = 0.35f;   // white line: a sensor this much lighter than the strip (0..1) sees it
static const float STRIP_MIN_MM  = 700.0f;  // the strip is ~1230 mm: do not take the floor for its end before this
static const float STRIP_MAX_MM  = 1700.0f; // ... and leave strip mode after this whatever the sensors say
static const float FINISH_STOP_MM = 300.0f; // stop this far after leaving the strip (= past the Start/finish); 0 = keep going

// ---- run control ----
static const uint32_t LAP_STOP_MS = 0;    // stop after this long (0 = never)
static const uint32_t LOOP_MS     = 10;   // control period (sensor read + motor bus need ~6-10 ms; 4 ms would never yield)
static const uint32_t PRINT_MS    = 100;  // serial output period

// ---- calibration ----
static const int   USE_SAVED_CAL = 0;     // 1 = skip the calibration spin (saves ~3 s per timed run)
static const int   SAVED_MIN[8] = {100, 100, 100, 100, 100, 100, 100, 100};
static const int   SAVED_MAX[8] = {2000, 2000, 2000, 2000, 2000, 2000, 2000, 2000};
static const float CAL_RPM = 20.0f;
static const uint32_t CAL_MS = 700;       // one side of the sweep
static const int   CAL_MAX_CAP = 1600;    // no sensor's "black" above this (real tape peaks ~900-1100, slot 1 maxima 890-1383)

// ---- diagnostics (MODE 1 and MODE 2 only) ----
static const float DIAG_RPM       = 12.0f;   // wheel rpm for the diagnostic pivots
static const float DIAG_STEER_DEG = 14.0f;   // MODE 1: pivot this far left (believed degrees)
static const float DIAG_PRE_DEG   = 45.0f;   // MODE 2: first back off this far to the right
static const float DIAG_SPIN_DEG  = 560.0f;  // MODE 2: then spin left at most this far (stops once the line is back)
static const float SENSOR_PITCH_MM = 9.525f; // QTR-8RC sensor spacing

// ============================================================================
static const int NS = 8;
static const float PI_F = 3.14159265f;

enum { TRACK, PIVOT, GAP, SEARCH, STOPPED, ADVANCE };
static const char* STATE_NAME[] = {"TRACK", "PIVOT", "GAP", "SEARCH", "STOP", "ADV"};

static int   calMin[NS], calMax[NS];
static float n[NS];            // 0 = white, 1 = black (calibrated)
static int   rawF[NS];         // raw readings, in the same order as n[]
static float lineV[NS];        // 0..1, 1 = line (after polarity)
static bool  inverted = false;
static float invRun = 0.0f;    // mm the "other polarity" pattern has held

static int   state = TRACK;
static float eF = 0.0f, de = 0.0f, steerAvg = 0.0f, vlim = V_MIN;
static float lastSide = 0.0f;
static uint32_t lostT = 0, startT = 0, lastT = 0, lastPrint = 0, nextTick = 0;
static float rotL = 0.0f, rotR = 0.0f;          // latest wheel rotations
static float markL = 0.0f, markR = 0.0f;        // rotations when the state started
static float gapL = 0.0f, gapR = 0.0f;          // rotations when the gap started
static int   sd = 1;                             // side to turn to (+1 left, -1 right)
static float pivotLimit = 0.0f, gapSteer = 0.0f;
static int   searchPhase = 0, searchRound = 0;
static float outL = 0.0f, outR = 0.0f;
static int   lastCnt = 0;
static float lastPos = 0.0f;
// extra sensing results (set by sense)
static int   sNb = 0;             // number of separate blobs
static int   edgeMode = 0;        // +1/-1: follow the left/right edge of the paint (takes that branch at a split)
static bool  forceFar = false;    // scripted choice may take a blob anywhere on the bar
static float sSep = 0.0f;         // distance between the two blobs when there are exactly two
static float minSep = 9.0f;
static bool  sForced = false;     // a scripted left/right choice was applied this frame
static int   sHint = 0;           // +1/-1: paint branches off to the left/right of the tracked line
// bookkeeping along the lap
static float odo = 0.0f;          // mm driven forward while following (believed, depends on WHEEL_D_MM)
static float trav = 0.0f;         // mm of wheel travel, any direction
static int   hintSide = 0;  static float hintTrav = -1e9f;
static float pivotMin = 0.0f;  static bool pivotCorner = false;
static float gapLimit = 60.0f;
static int   gapCount = 0;  static float lastGapOdo = 0.0f, hdgRef = 0.0f;
static bool  scriptArmed = false;  static int scriptStep = 0;
static float stepSeen = 0.0f, stepClean = 0.0f;
static float advMM = 0.0f, hdgOff = 0.0f;
static bool  stepWide = false;
static float hdgZig = 0.0f;  static bool zigRef = false;   // heading on the straight before the zig-zag
static int   prevHint = 0, lostFrames = 0;
static bool  pivotBack = false;
static float hdgEast = 0.0f, hdgMax = -1e9f;   // circles: heading on the way in, and the most-left heading since the Y
static float crossOdo = -1e9f;
static float wideTrav = -1e9f;   // wheel travel when the bar last saw a wide blob (lines merged)
static float angL = 0.0f, angR = 0.0f;  static int phaseDir = 0;  static bool searchLong = false, searchRev = false;
static int   strip = 0;            // 0 = before the strip, 1 = on it, 2 = past it
static int   stripDark = 0, stripLight = 0, stripEdge = 0;
static float stripOdo0 = 0.0f, hdgStrip = 0.0f, finishTrav = 0.0f, stripPos = 0.0f;
static bool  stripSeen = false;
static bool  stripDarkSeen = false;
static float exitOdo = -1e9f;      // odometer at the circles' exit T

static float heading();
static void stripEnter(const char* why) {
    strip = 1; stripDarkSeen = true; stripOdo0 = odo; stripLight = stripEdge = 0; stripSeen = false; stripPos = 0.0f;
    float hT = hdgEast + 90.0f;   // the strip runs 90 deg left of the way into the circles
    hdgStrip = fabsf(heading() - hT) < 30.0f ? hT : heading();
    userserial.printf("strip: in (%s), heading now %d, holding %d\n", why, (int)heading(), (int)hdgStrip);
    state = TRACK; if (vlim > STRIP_RPM) vlim = STRIP_RPM;
    eF = 0.0f; de = 0.0f;
}

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
static float sgn(float x) { return x >= 0.0f ? 1.0f : -1.0f; }
static float mmPerRot() { return PI_F * WHEEL_D_MM; }

// distance driven (mm) and angle turned (deg, + = left) since the mark
static float distSinceMark() { return ((rotL - markL) + (rotR - markR)) * 0.5f * mmPerRot(); }
static float degSinceMark() {
    return ((rotR - markR) - (rotL - markL)) * mmPerRot() / TRACK_MM * 180.0f / PI_F;
}
static void mark() { markL = rotL; markR = rotR; }
static float heading() { return (rotR - rotL) * mmPerRot() / TRACK_MM * 180.0f / PI_F; }   // deg, + = left, since start
static float degSinceAng() { return ((rotR - angR) - (rotL - angL)) * mmPerRot() / TRACK_MM * 180.0f / PI_F; }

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
        rawF[i] = raw[k];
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
// force: 0 = follow the blob nearest prevPos; +1/-1 = when the line splits in two, take the left/right one.
// straddle: only apply `force` when the two blobs are on opposite sides of prevPos (a real fork).
static int sense(float prevPos, float movedMM, float* pos, int* cntOut, int force = 0, bool straddle = false) {
    readNorm();
    bool dark[NS];
    for (int i = 0; i < NS; i++) dark[i] = n[i] > 0.5f;
    sNb = 0; sForced = false; sHint = 0;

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
        on[i] = lineV[i] > LINE_TH;
        if (on[i]) cnt++;
    }
    *cntOut = cnt;
    if (cnt == 0) return 0;

    if (edgeMode != 0 && cnt <= 6) {
        // edge following: among the blobs near the old position take the outermost one on the wanted side
        // and steer on its outer edge. Through a Y this takes the wanted branch by itself.
        int bi = -1, a0 = 0, b0 = 0;
        int i2 = 0;
        while (i2 < NS) {
            if (!on[i2]) { i2++; continue; }
            int j2 = i2;
            while (j2 + 1 < NS && on[j2 + 1]) j2++;
            float nearEdge = edgeMode > 0 ? (3.5f - j2) : (3.5f - i2);      // the side of this blob closest to us
            float lo2 = 3.5f - j2, hi2 = 3.5f - i2;
            bool reach = (prevPos >= lo2 - 2.5f && prevPos <= hi2 + 2.5f);
            (void)nearEdge;
            if (reach) {
                if (bi < 0 || (edgeMode > 0 ? i2 < a0 : j2 > b0)) { bi = 1; a0 = i2; b0 = j2; }
            }
            sNb++;
            i2 = j2 + 1;
        }
        if (bi >= 0) {
            float e = edgeMode > 0 ? (3.5f - a0) - 0.5f : (3.5f - b0) + 0.5f;
            if (b0 == a0) e = 3.5f - a0;
            *pos = e;
            sForced = sNb >= 2 || (b0 - a0) >= 2;
            if (b0 - a0 >= 3) {   // still report a side branch (the T at the exit)
                float eL = (3.5f - a0) - prevPos, eR = prevPos - (3.5f - b0);
                if (eL >= 2.5f && eR <= 1.0f) sHint = 1;
                else if (eR >= 2.5f && eL <= 1.0f) sHint = -1;
            }
            return 1;
        }
        sNb = 0;
    }

    if (cnt >= 6) {   // almost everything is "line": a crossing, or the bar is across a corner
        float ws = 0, c = 0;
        for (int k = 0; k < NS; k++) { float w = lineV[k]; ws += w; c += w * (3.5f - k); }
        *pos = c / (ws > 1e-3f ? ws : 1e-3f);
        sNb = 1;
        if (!on[NS - 1] && !on[NS - 2]) sHint = 1;      // right end still clear: the extra paint is on the left
        else if (!on[0] && !on[1]) sHint = -1;
        return 2;
    }

    // contiguous blobs
    int nb = 0, bA[4], bB[4];
    float bC[4];
    int i = 0;
    while (i < NS) {
        if (!on[i]) { i++; continue; }
        int j = i;
        while (j + 1 < NS && on[j + 1]) j++;
        int lo = i > 0 ? i - 1 : 0, hi = j < NS - 1 ? j + 1 : NS - 1;
        float ws = 0, c = 0;
        for (int k = lo; k <= hi; k++) {
            float w = lineV[k] - 0.08f;
            if (w > 0) { ws += w; c += w * (3.5f - k); }
        }
        if (ws > 0 && nb < 4) { bA[nb] = i; bB[nb] = j; bC[nb] = c / ws; nb++; }
        i = j + 1;
    }
    if (nb == 0) return 0;
    sNb = nb;
    int best = 0;
    for (int k = 1; k < nb; k++) if (fabsf(bC[k] - prevPos) < fabsf(bC[best] - prevPos)) best = k;
    if (nb == 2) {
        // blob 0 is the left one (higher pos)
        bool isFork = bC[0] - prevPos > 0.8f && prevPos - bC[1] > 0.8f;
        sSep = bC[0] - bC[1];
        int want = force > 0 ? 0 : 1;
        // scripted choice: only a blob that is close by (splitting off), not one coming in from the edge
        if (force != 0 && (straddle ? isFork : (forceFar || fabsf(bC[want] - prevPos) < 2.2f))) { best = want; sForced = true; }
        else if (!isFork) sHint = best == 0 ? -1 : 1;    // a second line next to ours: remember its side
    }
    *pos = bC[best];
    int len = bB[best] - bA[best] + 1;
    if (len >= 3) {   // our blob has grown to one side: a branch / the far leg of a sharp corner
        float eL = (3.5f - bA[best]) - prevPos, eR = prevPos - (3.5f - bB[best]);
        if (eL >= 2.5f && eR <= 1.0f) sHint = 1;
        else if (eR >= 2.5f && eL <= 1.0f) sHint = -1;
    }
    if (len >= WIDE_SENSORS || nb > 2) {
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
    int tick = 0;
    while (getTimeMS() < end) {
        if (++tick % 20 == 0) setWheelRPM(l, r);   // re-send in case a motor frame was lost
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
        // one sensor that saw something much darker than the line (board edge, a gap) must not stretch its scale
        int srt[NS];
        for (int k = 0; k < NS; k++) srt[k] = calMax[k];
        for (int a2 = 0; a2 < NS; a2++) for (int b2 = a2 + 1; b2 < NS; b2++) if (srt[b2] < srt[a2]) { int t = srt[a2]; srt[a2] = srt[b2]; srt[b2] = t; }
        int med = (srt[3] + srt[4]) / 2;
        for (int k = 0; k < NS; k++) if (calMax[k] > med * 13 / 10) calMax[k] = med * 13 / 10;
        // the start spin can sweep every sensor over the inverted strip (much darker than the tape, which peaks
        // at ~900-1100 on this robot): never let that stretch the scale
        for (int k = 0; k < NS; k++) if (calMax[k] > CAL_MAX_CAP) calMax[k] = CAL_MAX_CAP;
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
#if MODE == 0
    if (inverted) userserial.println("NOTE: bar reads dark at the start; every start is on normal floor, so inverted=0");
    inverted = false;   // the Start and every placed start are on the normal (black-on-white) track
#endif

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

#if MODE != 0
    // diagnostics measure every angle from the heading the robot booted at
    resetEncoders();
    updateRotations();
    mark();
    calibrate();
    updateRotations();
#else
    calibrate();
    resetEncoders();
    updateRotations();
    mark();
#endif
    startT = lastT = lastPrint = getTimeMS();
    nextTick = startT;
    vlim = V_MIN;
    odo = START_ODO_MM;
    hdgOff = START_HDG_DEG;
    if (START_CIRCLES) { scriptArmed = true; gapCount = 1; hdgEast = 0.0f; }
    if (START_ODO_MM > 15500.0f) { scriptStep = 3; hdgEast = -90.0f; exitOdo = odo; }   // circles behind us, placed facing along the strip
    userserial.printf("start, inverted=%d\n", (int)inverted);
}

#if MODE != 0
// ---------------------------------------------------------------------------
//  Diagnostics. Everything here is self-driving: the robot starts centred on
//  a straight line and nobody touches it. Angles are "believed" degrees from
//  the wheel feedback (+ = left), measured from the heading at boot.
// ---------------------------------------------------------------------------
static bool diagDone = false;

static void printTenths(float x) {   // prints x with one decimal, integers only
    int v = (int)(x * 10.0f + (x >= 0.0f ? 0.5f : -0.5f));
    int a = v < 0 ? -v : v;
    userserial.printf("%s%d.%d", v < 0 ? "-" : "", a / 10, a % 10);
}

// believed deg/s of the robot when pivoting at `rpm`
static float pivotRate(float rpm) { return rpm * 6.0f * WHEEL_D_MM / TRACK_MM; }

// average of 10 readings with the motors stopped. Returns 0 = no line, 1 = line, 2 = wide.
static int readAvg(float* posOut) {
    float sum = 0.0f;
    int seen = 0, wide = 0;
    for (int i = 0; i < 10; i++) {
        float p = lastPos; int c = 0;
        int k = sense(lastPos, 0.0f, &p, &c);
        if (k) { sum += p; seen++; lastPos = p; if (k == 2) wide++; }
        waitMS(5);
    }
    if (seen < 5) return 0;
    *posOut = sum / seen;
    return wide * 2 > seen ? 2 : 1;
}

// pivot in place until the believed angle reaches `target`, then brake
static void turnTo(float target, float rpm) {
    updateRotations();
    float err = target - degSinceMark();
    float dir = sgn(err);
    uint32_t end = getTimeMS() + 500 + (uint32_t)(fabsf(err) / pivotRate(rpm) * 2500.0f);
    setWheelRPM(-dir * rpm, dir * rpm);
    while (getTimeMS() < end) {
        updateRotations();
        if ((target - degSinceMark()) * dir <= 0.0f) break;
        waitMS(LOOP_MS);
    }
    brakeMotors();
    waitMS(200);
    updateRotations();
}

// calibrate() ends by turning towards the line. With the sensor order reversed
// it turns AWAY from it, so if the line is not near the middle go back to the
// heading the robot booted at (it was centred on the line then).
static void backToLine() {
    float p = 0.0f;
    int k = readAvg(&p);
    if (k == 1 && fabsf(p) < 1.5f) return;
    userserial.printf("NOTE: after calibration kind=%d pos=%d/100 at %d deg: going back to the start heading\n",
                      k, (int)(p * 100), (int)degSinceMark());
    turnTo(0.0f, DIAG_RPM);
}
#endif

#if MODE == 1
static void diagSteer() {
    backToLine();
    float p0 = 0.0f;
    int k0 = readAvg(&p0);
    if (k0 == 0) {
        userserial.println("STEER SIGN UNKNOWN: line not seen at the start (is the robot on the line?)");
        return;
    }
    updateRotations();
    float d0 = degSinceMark(), l0 = rotL, r0 = rotR;
    float pLast = p0;
    uint32_t end = getTimeMS() + 300 + (uint32_t)(DIAG_STEER_DEG / pivotRate(DIAG_RPM) * 2500.0f);
    setWheelRPM(-DIAG_RPM, DIAG_RPM);                 // pivot LEFT
    while (getTimeMS() < end) {
        updateRotations();
        if (degSinceMark() - d0 >= DIAG_STEER_DEG) break;
        float p = lastPos; int c = 0;
        int k = sense(lastPos, 0.0f, &p, &c);
        if (k == 1) {
            lastPos = p; pLast = p;
            if (fabsf(p - p0) >= 2.0f) break;         // moved far enough, keep it on the bar
        }
        waitMS(LOOP_MS);
    }
    brakeMotors();
    waitMS(200);
    updateRotations();
    float turned = degSinceMark() - d0;
    float p1 = 0.0f;
    int k1 = readAvg(&p1);
    if (k1 == 0) p1 = pLast;                          // slid off the bar: use the last sighting
    float dp = p1 - p0;
    userserial.printf("pivot LEFT: believed %d deg, wheel rot L=%d/1000 R=%d/1000\n",
                      (int)turned, (int)((rotL - l0) * 1000), (int)((rotR - r0) * 1000));
    userserial.printf("line pos %d/100 -> %d/100 (kind %d -> %d), expected to go NEGATIVE\n",
                      (int)(p0 * 100), (int)(p1 * 100), k0, k1);
    if (!(rotR - r0 > 0.002f && rotL - l0 < -0.002f))
        userserial.println("WARN: wheel feedback does not show a left pivot (want L<0, R>0): check motor sides/directions");
    if (dp < -0.5f)      userserial.println("STEER SIGN OK");
    else if (dp > 0.5f)  userserial.printf("STEER SIGN WRONG: set FLIP_SENSORS %d\n", FLIP_SENSORS ? 0 : 1);
    else if (k1 == 0)    userserial.println("STEER SIGN UNKNOWN: line not seen after the pivot");
    else                 userserial.println("STEER SIGN UNKNOWN: line did not move (did the robot turn?)");
    turnTo(d0, DIAG_RPM);                             // pivot back to the centre
    brakeMotors();
}

void userLoop() {
    if (!diagDone) { diagDone = true; diagSteer(); stopMotors(); waitMS(250); return; }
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
// One "sweep" = the line passing across the bar once while the robot spins.
static const int DG_SWEEPS = 6, DG_SAMPLES = 200;
static float swDeg[DG_SWEEPS][DG_SAMPLES], swPos[DG_SWEEPS][DG_SAMPLES];
static int   swN[DG_SWEEPS];
static bool  swHas[DG_SWEEPS];       // the line crossed the bar centre in this sweep
static float swCross[DG_SWEEPS];     // believed angle of that crossing
static int   resTrack10 = 0, resAhead10 = 0;   // results x10 (0 = not measured)

// AHEAD from one sweep: the line crosses the bar at  y = -AHEAD * tan(angle from the crossing),
// so fit y (mm) against tan(true angle) over a window symmetric about the crossing.
static bool fitAhead(int w, float scale, float* out) {
    float c = swCross[w], hiA = 0.0f, loA = 0.0f;
    for (int i = 0; i < swN[w]; i++) {
        float a = (swDeg[w][i] - c) * scale;
        if (a > hiA) hiA = a;
        if (a < loA) loA = a;
    }
    float win = hiA < -loA ? hiA : -loA;
    if (win < 5.0f) return false;                     // need at least +/-5 deg either side
    float sn = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (int i = 0; i < swN[w]; i++) {
        float a = (swDeg[w][i] - c) * scale;
        if (fabsf(a) > win) continue;
        float x = tanf(a * PI_F / 180.0f), y = swPos[w][i] * SENSOR_PITCH_MM;
        sn += 1.0f; sx += x; sy += y; sxx += x * x; sxy += x * y;
    }
    float den = sn * sxx - sx * sx;
    if (sn < 8.0f || den < 1e-6f) return false;
    *out = fabsf((sn * sxy - sx * sy) / den);
    return true;
}

static void diagGeometry() {
    backToLine();
    float p0 = 0.0f;
    if (readAvg(&p0) == 0) userserial.println("WARN: line not seen at the start, results may be wrong");

    // 1. back off to the right so the first pass of the line over the bar is a complete one
    setWheelRPM(DIAG_RPM, -DIAG_RPM);
    uint32_t end = getTimeMS() + 500 + (uint32_t)(DIAG_PRE_DEG / pivotRate(DIAG_RPM) * 2500.0f);
    int gone = 0;
    while (getTimeMS() < end) {
        updateRotations();
        if (degSinceMark() <= -DIAG_PRE_DEG) break;
        float p = lastPos; int c = 0;
        int k = sense(lastPos, 0.0f, &p, &c);
        if (k) { lastPos = p; gone = 0; } else if (++gone >= 8) break;   // line is off the bar
        waitMS(LOOP_MS);
    }
    brakeMotors();
    waitMS(200);
    updateRotations();
    userserial.printf("MODE 2: backed off to %d deg, now spinning left (at most to %d deg)\n",
                      (int)degSinceMark(), (int)DIAG_SPIN_DEG);

    // 2. spin left, logging every pass of the line
    int sw = -1, lostCnt = 99, firstSide = 0, nCross = 0;
    bool onLine = false, rec = false, crossed = false, havePrev = false;
    float side = 0.0f, pPrev = 0.0f, dPrev = 0.0f, lastStored = -1e9f, firstDeg = 0.0f;
    end = getTimeMS() + 1000 + (uint32_t)((DIAG_SPIN_DEG + DIAG_PRE_DEG) / pivotRate(DIAG_RPM) * 2500.0f);
    setWheelRPM(-DIAG_RPM, DIAG_RPM);
    while (getTimeMS() < end) {
        updateRotations();
        float dA = degSinceMark();
        float p = lastPos; int c = 0;
        int k = sense(lastPos, 0.0f, &p, &c);
        updateRotations();
        float d = (dA + degSinceMark()) * 0.5f;       // angle at the middle of the sensor read
        if (d >= DIAG_SPIN_DEG) break;
        if (k == 0) {
            if (++lostCnt >= 5) {
                // the line has come back and gone right across again: that is the full turn, enough
                if (onLine && crossed && nCross >= 2 && dPrev - firstDeg > 300.0f) break;
                onLine = false; havePrev = false;
            }
        } else {
            lostCnt = 0;
            lastPos = p;
            if (k == 1) {
                if (!onLine) {                        // a line just came onto the bar
                    onLine = true; crossed = false; havePrev = false; side = 0.0f; lastStored = -1e9f;
                    rec = sw < DG_SWEEPS - 1;
                    if (rec) { sw++; swN[sw] = 0; swHas[sw] = false; }
                }
                if (rec && fabsf(p) <= 2.5f && d - lastStored >= 0.25f && swN[sw] < DG_SAMPLES) {
                    swDeg[sw][swN[sw]] = d; swPos[sw][swN[sw]] = p; swN[sw]++;
                    lastStored = d;
                }
                if (!crossed) {
                    if (side == 0.0f) { if (fabsf(p) > 0.7f) side = sgn(p); }
                    else if (p * side <= 0.0f && havePrev) {
                        float dc = dPrev + (d - dPrev) * pPrev / (pPrev - p);
                        crossed = true;
                        if (rec) { swHas[sw] = true; swCross[sw] = dc; }
                        if (nCross == 0) { firstSide = (int)side; firstDeg = dc; }
                        nCross++;
                        userserial.print("line centred at ");
                        printTenths(dc);
                        userserial.println(" deg");
                    }
                }
                pPrev = p; dPrev = d; havePrev = true;
            }
        }
        waitMS(3);
    }
    brakeMotors();
    waitMS(200);
    updateRotations();
    userserial.printf("spin done at %d deg (believed), %d crossings. rotL=%d/100 rotR=%d/100\n",
                      (int)degSinceMark(), nCross, (int)((rotL - markL) * 100), (int)((rotR - markR) * 100));
    waitMS(120);
    if (firstSide < 0) {
        userserial.println("NOTE: the line moved the wrong way across the bar: run MODE 1 (FLIP_SENSORS)");
        waitMS(120);
    }

    // 3. which crossing is the start line again? The first one is the start line (near 0 deg);
    //    the one nearest 360 deg after it is the full turn. One near half of that = line behind the robot.
    int first = -1, full = -1, half = -1;
    for (int i = 0; i <= sw; i++) if (swHas[i]) { first = i; break; }
    if (first >= 0) {
        float best = 1e9f;
        for (int i = first + 1; i <= sw; i++) {
            if (!swHas[i]) continue;
            float t = swCross[i] - swCross[first];
            if (t < 200.0f || t > 560.0f) continue;
            if (fabsf(t - 360.0f) < best) { best = fabsf(t - 360.0f); full = i; }
        }
    }
    if (first < 0 || fabsf(swCross[first]) > 40.0f) {
        userserial.println("WARN: no crossing near 0 deg: the robot did not start on the line?");
        waitMS(120);
    }
    float scale = 1.0f;                               // true degrees per believed degree
    if (full >= 0) {
        float turn = swCross[full] - swCross[first];
        scale = 360.0f / turn;
        for (int i = first + 1; i < full; i++)
            if (swHas[i] && fabsf((swCross[i] - swCross[first]) * 2.0f - turn) < 0.1f * turn) half = i;
        userserial.print("full turn = ");
        printTenths(turn);
        userserial.print(" believed deg");
        if (half >= 0) { userserial.print(", line behind at "); printTenths(swCross[half] - swCross[first]); }
        userserial.println("");
        waitMS(120);
        float tr = TRACK_MM * turn / 360.0f;
        resTrack10 = (int)(tr * 10.0f + 0.5f);
        userserial.print("TRACK_MM_new = ");
        printTenths(tr);
        userserial.printf("  (x10 = %d; was %d; assumes WHEEL_D_MM = %d)\n", resTrack10, (int)TRACK_MM, (int)WHEEL_D_MM);
        waitMS(120);
        userserial.print("check: the robot really turned about ");
        printTenths((degSinceMark() + DIAG_PRE_DEG) * scale / 360.0f);
        userserial.println(" turns to the left in total; if not, the wrong crossing was picked");
    } else {
        userserial.println("TRACK_MM_new = ? (the line never came back near 360 deg; see the crossings above)");
    }
    waitMS(120);

    // 4. AHEAD from each complete pass of the start line (and the line behind, if any)
    float sum = 0.0f;
    int cntA = 0;
    for (int i = 0; i <= sw; i++) {
        if (!swHas[i]) continue;
        if (full >= 0 && i != first && i != full && i != half) continue;
        float a = 0.0f;
        if (!fitAhead(i, scale, &a)) continue;
        userserial.print("  pass at ");
        printTenths(swCross[i]);
        userserial.print(" deg: AHEAD ");
        printTenths(a);
        userserial.printf(" mm (%d samples)\n", swN[i]);
        waitMS(120);
        sum += a; cntA++;
    }
    if (cntA) {
        resAhead10 = (int)(sum / cntA * 10.0f + 0.5f);
        userserial.printf("AHEAD_MM ~ %d%s\n", (resAhead10 + 5) / 10,
                          full >= 0 ? "" : "  (UNCORRECTED: turn scale unknown)");
    } else {
        userserial.println("AHEAD_MM ~ ? (no complete pass of the line over the bar)");
    }
    waitMS(120);

    // 5. finish back on the line so the next run can start from here
    if (full >= 0) turnTo(swCross[full], DIAG_RPM);
    brakeMotors();
}

void userLoop() {
    if (!diagDone) { diagDone = true; diagGeometry(); }
    stopMotors();
    waitMS(5000);
    // repeat the result in case the terminal was opened late
    userserial.printf("MODE 2 result: TRACK_MM_new x10 = %d, AHEAD_MM x10 = %d (0 = not measured)\n",
                      resTrack10, resAhead10);
}
#else
static void status(uint32_t now) {
    if (now - lastPrint < PRINT_MS) return;
    lastPrint = now;
    userserial.printf("t=%lu %s pos=%d cnt=%d inv=%d v=%d L=%d R=%d o=%d g=%d c=%d\n",
                      (unsigned long)(now - startT), strip == 1 ? "STRIP" : STATE_NAME[state], (int)(lastPos * 100), lastCnt,
                      (int)inverted, (int)vlim, (int)outL, (int)outR, (int)odo, gapCount,
                      scriptArmed ? scriptStep + 10 : scriptStep);
}

// On the strip: look for the white line by contrast with the strip. Returns +1/-1 when a strip edge (normal
// floor) shows at the left/right end of the bar, 0 otherwise; *seen/*pos = the white line.
static int stripSense(bool* seen, float* pos) {
    *seen = false;
    int light = 0;
    for (int i = 0; i < NS; i++) if (n[i] < 0.4f) light++;
    // edge: a light run of 3+ touching one end of the bar
    int runL = 0, runR = 0;
    while (runL < NS && n[runL] < 0.4f) runL++;
    while (runR < NS && n[NS - 1 - runR] < 0.4f) runR++;
    if (light < 6) {
        if (runL >= 3 && runR == 0) return 1;
        if (runR >= 3 && runL == 0) return -1;
    }
    // strip darkness = second-darkest reading
    int hi1 = 0, hi2 = 0;
    for (int i = 0; i < NS; i++) {
        if (rawF[i] > hi1) { hi2 = hi1; hi1 = rawF[i]; } else if (rawF[i] > hi2) hi2 = rawF[i];
    }
    float l[NS];
    int m = 0, wide = 0;
    for (int i = 0; i < NS; i++) {
        int k = FLIP_SENSORS ? (NS - 1 - i) : i;
        float span = (float)(hi2 - calMin[k]);
        l[i] = span > 200.0f ? clampf((float)(hi2 - rawF[i]) / span, 0.0f, 1.0f) : 0.0f;
        if (l[i] > l[m]) m = i;
        if (l[i] > 0.5f) wide++;
    }
    if (l[m] < STRIP_WL || wide > 3) return 0;
    float ws = 0.0f, c = 0.0f;
    for (int k = (m > 0 ? m - 1 : 0); k <= (m < NS - 1 ? m + 1 : NS - 1); k++) {
        float w = l[k] - 0.1f;
        if (w > 0.0f) { ws += w; c += w * (3.5f - k); }
    }
    *pos = ws > 0.0f ? c / ws : 3.5f - m;
    *seen = true;
    return 0;
}

void userLoop() {
    // fixed-rate loop
    uint32_t now = getTimeMS();
    { int32_t w = (int32_t)(nextTick - now); waitMS(w > 1 ? (uint32_t)w : 1); now = getTimeMS(); }   // always yield to the firmware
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
    float fwd = ((rotL - pL) + (rotR - pR)) * 0.5f * mmPerRot();
    trav += moved;
    if (fwd > 0.0f && (state == TRACK || state == GAP || state == ADVANCE)) odo += fwd;

    // four circles: arm the scripted choices once the dashes are behind us and we have turned
    // right 180 (the U) and left 90 (the corner), i.e. we are heading 90 deg right of the dashed line
    if (!scriptArmed && scriptStep < 3 && gapCount >= CIRC_GAPS && odo - lastGapOdo > CIRC_ARM_MM &&
        fabsf((heading() - hdgRef) + 90.0f) < 40.0f) {
        scriptArmed = true; stepSeen = stepClean = 0.0f; hdgEast = hdgRef - 90.0f;
        userserial.println("circles: armed");
    }
    int force = 0; bool straddle = false;
    // only choose a side just after the lines were merged (they are splitting), not while they approach
    if (scriptArmed && scriptStep < 2) force = 0;   // in the circles the edge following makes the choice
    else if (FORK_SIDE != 0 && odo - crossOdo > 200.0f && odo - crossOdo < 900.0f) { force = FORK_SIDE; straddle = true; }   // the fork comes ~460 mm after the loop crossing

    // near the point where the two upper circles touch (we have turned ~50 deg left on the first circle)
    bool nearTouch = scriptArmed && scriptStep == 1 && heading() - hdgEast > 50.0f;
    forceFar = nearTouch;
    // follow an edge only once the lines have merged (a wide reading): before that the circle arcs come in
    // steeply from the side and must not be chased
    edgeMode = 0;
    if (scriptArmed && scriptStep == 0 && stepWide) edgeMode = CIRC_SCRIPT[0];
    else if (nearTouch && stepWide) edgeMode = CIRC_SCRIPT[1];
    float pos = lastPos;
    int cnt = 0;
    int kind = sense(lastPos, moved, &pos, &cnt, force, straddle);
    if (STRIP_MODE && strip == 0 && scriptStep >= 3 && !scriptArmed && !(state == SEARCH && (searchPhase == -1 || searchRev))) {
        int darkN = 0;
        for (int i = 0; i < NS; i++) if (n[i] > 0.6f) darkN++;
        if (darkN >= 6 && ++stripDark >= 2) stripEnter("dark");
        else if (darkN < 6) stripDark = 0;
    }
    if (strip == 1) {
        inverted = true; invRun = 0.0f;
        bool seen = false; float sp = 0.0f;
        int edge = stripSense(&seen, &sp);
        if (seen && stripSeen && fabsf(sp - stripPos) > 2.0f) seen = false;   // a jump is not the line
        int light = 0;
        for (int i = 0; i < NS; i++) if (n[i] < 0.4f) light++;
        lastCnt = light;
        float along = odo - stripOdo0;
        if ((light >= 6 && ++stripLight >= 3 && along > STRIP_MIN_MM) || along > STRIP_MAX_MM) {
            strip = 2; inverted = false; finishTrav = trav;
            state = TRACK; lastPos = 0.0f; eF = 0.0f; de = 0.0f; steerAvg = 0.0f; lostFrames = 0;
            hintTrav = -1e9f; prevHint = 0;
            userserial.printf("strip: out after %d mm (finish)\n", (int)along);
        } else {
            if (light < 6) stripLight = 0;
            state = TRACK;
            if (edge != 0) {
                // the normal floor shows at one end: we are drifting off that side
                hdgStrip -= edge * 0.1f;
                drive(STRIP_RPM * 0.8f, -edge * 12.0f);
                stripSeen = false;
                if (stripEdge++ % 20 == 0) userserial.printf("strip: edge on the %s\n", edge > 0 ? "left" : "right");
            } else if (seen) {
                stripPos = sp; stripSeen = true; lastPos = sp;
                float eNew = eF + (sp - eF) * 0.6f;
                de += ((eNew - eF) / dt - de) * 0.3f;
                eF = eNew;
                float steer = KP * eF + KD * de;
                if (fabsf(eF) < 0.8f) hdgStrip += (heading() - hdgStrip) * 0.02f;   // learn the strip's direction
                if (vlim < STRIP_RPM) vlim = vlim + RELEASE * dt < STRIP_RPM ? vlim + RELEASE * dt : STRIP_RPM;
                else vlim = STRIP_RPM;
                drive(vlim, steer);
            } else {
                stripSeen = false;
                drive(STRIP_RPM, clampf(STRIP_KH * (hdgStrip - heading()), -15.0f, 15.0f));
            }
            status(now);
            return;
        }
    }
    if (strip == 2 && FINISH_STOP_MM > 0.0f && trav - finishTrav > FINISH_STOP_MM) {
        state = STOPPED; brakeMotors();
        userserial.println("finish: stopped");
        return;
    }
    // between the circles' exit T and the strip (~150 mm): the strip is straight ahead. Once the exit turn has
    // brought the heading round to the strip direction, hold it; never follow a circle arc away from it.
    if (STRIP_MODE && strip == 0 && scriptStep >= 3 && !scriptArmed && odo - exitOdo < 400.0f &&
        state != ADVANCE && !(state == SEARCH && (searchPhase == -1 || searchRev))) {
        float hT = hdgEast + 90.0f, off = heading() - hT;
        if (fabsf(off) < 20.0f && state == PIVOT) {
            // exit turn done: go straight on (or follow the tape) until the bar actually reads the dark strip
            state = GAP; gapSteer = 0.0f; mark(); gapL = rotL; gapR = rotR; gapLimit = GAP_LONG_MM;
            userserial.println("strip: exit turn done, heading for the strip");
        }
        if (fabsf(off) > 40.0f && state != PIVOT) {
            state = PIVOT; mark(); lostT = now; sd = off < 0.0f ? 1 : -1;
            pivotLimit = PIVOT_SLIDE_DEG; pivotMin = 0.0f; pivotCorner = false; pivotBack = false;
            userserial.println("strip: swung off the exit, turning back");
        }
        if (state == PIVOT) kind = 0;   // keep turning until the heading is right
    }
    if (state == SEARCH && (searchPhase == -1 || searchRev)) kind = 0;   // reversing: don't re-latch
    if (state == ADVANCE) kind = 0;
    if (state == PIVOT && pivotCorner && !pivotBack &&
        (kind != 1 || (fabsf(degSinceMark()) < pivotMin && pos * sd < 1.0f))) kind = 0;
    // zig-zag: its tips are right at the board edge, where the outer sensors see the dark floor
    bool inZig = odo >= ZIG_FROM_MM && odo < ZIG_TO_MM && gapCount == 0;
    if (inZig && !zigRef) { zigRef = true; hdgZig = heading(); }
    if (inZig && state == TRACK && kind == 1 && fabsf(pos - lastPos) > 2.0f) kind = 0;   // a jump to the bar's end is the floor, not the line
    if (state == PIVOT && pivotCorner && !pivotBack && kind == 1 && pos * sd < -1.5f) kind = 0;   // nor is something at the far outer end while turning
    lastCnt = cnt;
    float a = clampf(dt / 0.1f, 0.0f, 1.0f);   // ~0.1 s smoothing
    if (kind != 0 && sHint != 0 && sHint == prevHint) { hintSide = sHint; hintTrav = trav; }   // two frames in a row
    prevHint = kind != 0 ? sHint : 0;
    if (kind == 2) wideTrav = trav;
    if (scriptArmed && cnt >= 5 && (scriptStep == 0 || nearTouch)) stepWide = true;
    // the loop's crossing: a full-width reading while heading ~180 deg from the start direction (the loop adds a full left turn)
    { float h = heading() + hdgOff;
      if (kind == 2 && cnt >= 6 && odo > CROSS_FROM_MM && h > 40.0f && h < 140.0f && gapCount == 0 && odo - crossOdo > 900.0f) crossOdo = odo; }   // the loop's crossing

    // scripted junctions in the four circles
    // backup for the blob logic, from the heading alone: turned 30 deg left of the way in = on the first
    // circle (Y done); then 25 deg back to the right = on the second circle (touch point done)
    if (scriptArmed && scriptStep == 0 && heading() - hdgEast > 30.0f) {
        scriptStep = 1; stepWide = false; stepSeen = stepClean = 0.0f; minSep = 9.0f; hdgMax = heading();
        userserial.println("circles: step 1 done (heading)");
    }
    if (scriptArmed && scriptStep == 1) {
        if (heading() > hdgMax) hdgMax = heading();
        if (hdgMax - heading() > 25.0f) {
            scriptStep = 2; stepSeen = stepClean = 0.0f;
            userserial.println("circles: step 2 done (heading)");
        }
    }
    if (scriptArmed && scriptStep < 2 && kind != 0) {
        // a step is done once two blobs were seen moving APART (a split, not two lines coming together)
        // and after that the line is single again for a while
        if (sNb == 2) {
            if (sSep < minSep) minSep = sSep;
            if (sForced && sSep - minSep > 0.7f) stepSeen = 10.0f;
            stepClean = 0.0f;
        } else if (kind == 2) { minSep = 9.0f; stepClean = 0.0f; }
        else if (kind == 1 && sNb == 1 && stepSeen > 3.0f) {
            stepClean += moved;
            if (stepClean > 40.0f) {
                scriptStep++; stepWide = false; stepSeen = stepClean = 0.0f; minSep = 9.0f; hdgMax = heading();
                userserial.printf("circles: step %d done\n", scriptStep);
            }
        } else stepClean = 0.0f;
    }
    // the exit T: seen as a branch on the left, or (backup) the heading says the bar has just passed the top
    // of the second circle (radius ~150 mm: the bar is there when we are asin(AHEAD/300) short of facing "east")
    bool tHeading = heading() - hdgEast < asinf(clampf(AHEAD_MM / 300.0f, 0.0f, 1.0f)) * 57.3f - 8.0f;
    if (scriptArmed && scriptStep == 2 && state == TRACK && kind != 0 && (sHint == CIRC_SCRIPT[2] || tHeading)) {
        // the T on top of the circle: drive the axle onto it, then turn onto the branch
        scriptStep = 3; scriptArmed = false;
        userserial.println("circles: exit branch");
        state = ADVANCE; sd = CIRC_SCRIPT[2]; lostT = now; mark(); advMM = CIRC_ADV_MM; exitOdo = odo;
        kind = 0;
    }

    if (kind != 0) lostFrames = 0;
    if (kind == 1) {
        if (state != TRACK) {
            pivotBack = false;
            if (state == GAP && distSinceMark() > 15.0f) { gapCount++; lastGapOdo = odo; hdgRef = heading(); }
            eF = pos; de = 0.0f; state = TRACK;
        }
        float eNew = eF + (pos - eF) * 0.6f;
        de += ((eNew - eF) / dt - de) * 0.3f;
        eF = eNew;
        lastPos = pos;
        float steer = KP * eF + KD * de;
        float target = clampf(V_MAX - CORNER_K * fabsf(steer), V_MIN, V_MAX);
        target *= 1.0f - E_SLOW * clampf(fabsf(eF) / 3.5f, 0.0f, 1.0f);
        if (odo > LOOPZ_FROM && odo < LOOPZ_TO && gapCount == 0 && target > LOOPZ_VMAX) target = LOOPZ_VMAX;
        if (target < vlim) vlim = target;
        else vlim = target < vlim + RELEASE * dt ? target : vlim + RELEASE * dt;
        steerAvg += (steer - steerAvg) * a;
        lastSide = fabsf(pos) > fabsf(eF) ? pos : eF;   // raw reading reacts faster when the line slides off
        drive(vlim, steer);
    } else if (kind == 2) {
        // crossing or corner side-on: hold course, slow down
        state = TRACK;
        if (vlim > WIDE_RPM) vlim = WIDE_RPM;
        float bias = (scriptArmed && scriptStep < 2 && stepWide) ? CIRC_SCRIPT[scriptStep] * 4.0f : 0.0f;   // lean towards the wanted branch
        drive(vlim, steerAvg * 0.5f + bias);
    } else if (state == TRACK && ++lostFrames < LOST_FRAMES) {
        // one or two empty readings: the real line flickers, keep going as we were
        drive(vlim, steerAvg);
    } else {
        if (state == TRACK) {
            // just lost it: sharp corner, overshot bend, or a gap in a dashed line?
            lostT = now;
            mark();
            stepSeen = stepClean = 0.0f;
            bool recent = (trav - hintTrav) < HINT_MM;
            float hT = hdgEast + 90.0f;
            if (scriptArmed && scriptStep < 3) {
                state = ADVANCE; advMM = 0.0f;
                sd = CIRC_SCRIPT[scriptStep < 2 ? scriptStep : 2];
            } else if (STRIP_MODE && strip == 0 && scriptStep >= 3 && odo - exitOdo < 400.0f && fabsf(heading() - hT) < 35.0f) {
                // between the circles' exit and the strip: the strip is straight ahead, never follow a circle arc
                state = GAP; gapSteer = 0.0f; gapL = rotL; gapR = rotR; gapLimit = GAP_LONG_MM;
            } else if (STRIP_MODE && strip == 0 && scriptStep >= 3 && odo - exitOdo < 400.0f) {
                state = PIVOT; mark(); sd = heading() < hT ? 1 : -1;
                pivotLimit = PIVOT_SLIDE_DEG; pivotMin = 0.0f; pivotCorner = false;
            } else if (inZig && zigRef && fabsf(heading() - hdgZig) > 15.0f) {
                // zig-zag tip: the legs swing left and right of the straight we came down, so the turn is
                // always back towards it. Do not trust what the sensors saw: the floor is in view here.
                state = ADVANCE; advMM = AHEAD_MM * ADV_FRAC;
                sd = heading() - hdgZig > 0.0f ? -1 : 1;
            } else if (recent) {
                // the far leg of a corner was in view: put the axle on the corner, then turn onto it
                state = ADVANCE; advMM = AHEAD_MM * ADV_FRAC;
                sd = hintSide;
            } else if (fabsf(lastSide) > EDGE) {
                state = PIVOT;
                sd = (int)sgn(lastSide);
                pivotLimit = PIVOT_SLIDE_DEG; pivotCorner = false;
            } else {
                state = GAP;
                gapSteer = steerAvg;
                gapL = rotL; gapR = rotR;
                gapLimit = odo >= DASH_FROM_MM ? GAP_LONG_MM : GAP_MM;
            }
        }
        if (now - lostT > LOST_STOP_MS) {
            state = STOPPED;
            brakeMotors();
            userserial.println("lost the line for too long: stopped");
            return;
        }
        if (state == ADVANCE) {
            if (distSinceMark() >= advMM) {
                state = PIVOT; mark();
                pivotLimit = PIVOT_SLIDE_DEG; pivotMin = PIVOT_MIN_DEG; pivotCorner = true;
            } else {
                drive((odo > LOOPZ_FROM && odo < LOOPZ_TO && gapCount == 0) ? 35.0f : ADV_RPM, 0.0f);
            }
        }
        if (state == PIVOT) {
            if (pivotBack) {
                // corner turn found nothing: come back to the heading we had, then treat it as a gap
                if (degSinceMark() * sd <= 3.0f) {
                    pivotBack = false;
                    state = GAP; gapSteer = 0.0f; mark();
                    gapL = rotL; gapR = rotR;
                    gapLimit = odo >= DASH_FROM_MM ? GAP_LONG_MM : GAP_MM;
                } else {
                    drive(0.0f, -sd * PIVOT_RPM);
                }
            } else if (pivotCorner && fabsf(degSinceMark()) > PIVOT_CORNER_DEG) {
                pivotBack = true;
            } else if (fabsf(degSinceMark()) > pivotLimit) {
                // turned a long way and nothing: treat it as a bend running into a gap
                state = GAP; gapSteer = 0.0f; mark();
                gapL = rotL; gapR = rotR;
                gapLimit = odo >= DASH_FROM_MM ? GAP_LONG_MM : GAP_MM;
            } else {
                drive(PIVOT_FWD, sd * ((odo > LOOPZ_FROM && odo < LOOPZ_TO && gapCount == 0) ? 35.0f : PIVOT_RPM));
            }
        }
        if (state == GAP) {
            float d = distSinceMark();
            if (d > gapLimit) {
                state = SEARCH; searchPhase = -1; searchRound = 0; searchRev = false; mark();
                searchLong = gapLimit > GAP_MM;
                if (fabsf(gapSteer) > 3.0f) sd = (int)sgn(gapSteer);
                else if (fabsf(lastSide) > 1.2f) sd = (int)sgn(lastSide);
                else sd = PROBE_SIDE;
            } else {
                drive(GAP_RPM, gapSteer * expf(-d / GAP_CURVE_MM));
            }
        }
        if (state == SEARCH) {
            // -1: back up near where the line ended.  0: sweep to +SEARCH_DEG (preferred side).
            // 1-3: turn to +PROBE_DEG, drive PROBE_MM out and back.  4-7: same on the other side.
            // 8: back to straight.  9: creep forward, then repeat.
            if (searchPhase == -1) {
                float back = ((rotL - gapL) + (rotR - gapR)) * 0.5f * mmPerRot();
                float want = searchLong ? AHEAD_MM + PROBE_PAST_MM : SEARCH_BACK_MM;
                if (back > want) { drive(-SEARCH_RPM, 0.0f); }
                else { searchPhase = 0; phaseDir = 0; angL = rotL; angR = rotR; mark(); }
            }
            if (searchPhase >= 0) {
                // step list: T = turn to an angle (deg, + = preferred side, relative to the heading when the
                // search began), F = drive forward mm (looking), R = reverse mm (not looking)
                static const char  LT[] = {'T', 'T', 'F', 'T', 'T', 'T', 'R', 'T', 'T', 'F', 'T', 'T', 'T', 'R', 'T', 'F'};
                static const float LV[] = {SEARCH_DEG, PROBE_DEG, PROBE_MM, PROBE_DEG + PROBE_SWEEP, PROBE_DEG - PROBE_SWEEP, PROBE_DEG, PROBE_MM,
                                           -SEARCH_DEG, -PROBE_DEG, PROBE_MM, -PROBE_DEG - PROBE_SWEEP, -PROBE_DEG + PROBE_SWEEP, -PROBE_DEG, PROBE_MM,
                                           0.0f, SEARCH_FWD_MM};
                static const char  ST[] = {'T', 'T', 'T', 'F'};
                static const float SV[] = {SEARCH_DEG, -SEARCH_DEG, 0.0f, SEARCH_FWD_MM};
                const char* T = searchLong ? LT : ST;
                const float* V = searchLong ? LV : SV;
                int nPh = searchLong ? 16 : 4;
                if (searchPhase >= nPh) { searchPhase = 0; searchRound++; }
                float ang = degSinceAng() * sd;
                bool done = false;
                if (T[searchPhase] == 'T') {
                    float err = V[searchPhase] - ang;
                    if (phaseDir == 0) phaseDir = err >= 0 ? 1 : -1;
                    if (err * phaseDir <= 0.0f) done = true;
                    else drive(0.0f, phaseDir * sd * SEARCH_RPM);
                } else if (T[searchPhase] == 'F') {
                    if (distSinceMark() > V[searchPhase]) done = true;
                    else drive(SEARCH_RPM, 0.0f);
                } else {
                    if (distSinceMark() < -V[searchPhase]) done = true;
                    else drive(-SEARCH_RPM, 0.0f);
                }
                if (done) { searchPhase++; phaseDir = 0; mark(); }
                searchRev = searchPhase < nPh && T[searchPhase] == 'R';
            }
        }
    }

    status(now);
}
#endif
