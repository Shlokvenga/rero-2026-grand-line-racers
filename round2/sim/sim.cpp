// Tiny kinematic simulator implementing UserAPI.h, for logic checks only.
// The real robot's geometry, friction and latency are unknown, so passing here
// only means the state machine does sensible things.
//
// Build:  g++ -std=gnu++17 -O2 -I sim user_code.cpp sim/sim.cpp -o sim/run
// Run:    sim/run sim/course.txt [seed] [trace.csv]
#include "UserAPI.h"
#include <cstdarg>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <string>
#include <fstream>
#include <sstream>
#include <random>

void userSetup();
void userLoop();

// ---- sim geometry (mm) ----
static double WHEEL_D = 79.0, TRACK = 130.0, AHEAD = 125.0, PITCH = 9.525, LINE_W = 14.0;   // measured on the real robot
static double TAU = 0.08;           // motor lag (s)
static int READ_MS = 1;             // sim time per sensor read
static double NOISE = 40.0, RAW_LO = 120.0, RAW_SPAN = 2200.0;
static double STRIP_RAW = -1;       // raw value of the black strip (default: same as the line, RAW_LO + RAW_SPAN)
static double WLINE_W = -1;         // width of the white line on the strip (default: LINE_W; 0 = no white line at all)
static double SOFT = 1.5;           // sensor edge softness (mm)

struct Pt { double x, y; };
static std::vector<Pt> mainPath;
static std::vector<std::vector<Pt>> strokes;
struct Rect { double x0, y0, x1, y1; };
static std::vector<Rect> invRects;
static Rect board{-1e9, -1e9, 1e9, 1e9};
static double FLOOR = 1.0;   // how dark the floor outside the board reads (0..1)
static double X, Y, TH;
static double tgtL = 0, tgtR = 0, wl = 0, wr = 0, rotLs = 0, rotRs = 0;
static double simT = 0;  // ms
static std::mt19937 rng(1);
static std::normal_distribution<double> noise(0.0, 1.0);
static FILE* trace = nullptr;
static std::string serialBuf;
static bool quiet = false;

static double segDist(Pt p, Pt a, Pt b) {
    double dx = b.x - a.x, dy = b.y - a.y, L = dx * dx + dy * dy;
    double t = L > 0 ? ((p.x - a.x) * dx + (p.y - a.y) * dy) / L : 0;
    t = t < 0 ? 0 : (t > 1 ? 1 : t);
    double ex = a.x + t * dx - p.x, ey = a.y + t * dy - p.y;
    return sqrt(ex * ex + ey * ey);
}

static double paintDist(Pt p) {
    double best = 1e9;
    for (auto& s : strokes)
        for (size_t i = 0; i + 1 < s.size(); i++) {
            // quick reject
            if (fabs(s[i].x - p.x) > 40 && fabs(s[i + 1].x - p.x) > 40) continue;
            if (fabs(s[i].y - p.y) > 40 && fabs(s[i + 1].y - p.y) > 40) continue;
            double d = segDist(p, s[i], s[i + 1]);
            if (d < best) best = d;
        }
    return best;
}

static bool inInv(Pt p) {
    for (auto& r : invRects) if (p.x > r.x0 && p.x < r.x1 && p.y > r.y0 && p.y < r.y1) return true;
    return false;
}

// progress index along main path and distance from it
static size_t progIdx = 0;
static double offPath = 0;
static void updateProgress() {
    size_t lo = progIdx > 50 ? progIdx - 50 : 0, hi = std::min(mainPath.size() - 1, progIdx + 150);
    double best = 1e9; size_t bi = progIdx;
    for (size_t i = lo; i < hi; i++) {
        double d = segDist({X, Y}, mainPath[i], mainPath[i + 1]);
        if (d < best) { best = d; bi = i; }
    }
    progIdx = bi; offPath = best;
}

static void step1ms() {
    double dt = 0.001;
    wl += (tgtL - wl) * dt / TAU;
    wr += (tgtR - wr) * dt / TAU;
    double vl = wl / 60.0 * M_PI * WHEEL_D, vr = wr / 60.0 * M_PI * WHEEL_D;  // mm/s
    double v = (vl + vr) / 2, om = (vr - vl) / TRACK;
    X += v * cos(TH) * dt; Y += v * sin(TH) * dt; TH += om * dt;
    rotLs += wl / 60.0 * dt; rotRs += wr / 60.0 * dt;
    simT += 1.0;
    if (((int)simT) % 5 == 0) updateProgress();
}

// ---- API ----
void waitMS(uint32_t ms) { for (uint32_t i = 0; i < ms; i++) step1ms(); }
uint32_t getTimeMS() { return (uint32_t)simT; }
uint32_t millisNow() { return (uint32_t)simT; }
UserSerial userserial;
static void emit(const char* s) {
    if (quiet) return;
    serialBuf += s;
    size_t p;
    while ((p = serialBuf.find('\n')) != std::string::npos) {
        printf("[%7.3f] %s\n", simT / 1000.0, serialBuf.substr(0, p).c_str());
        serialBuf.erase(0, p + 1);
    }
}
void UserSerial::print(const char* m) { emit(m); }
void UserSerial::print(int v) { char b[32]; snprintf(b, 32, "%d", v); emit(b); }
void UserSerial::print(float v, int d) { char b[32]; snprintf(b, 32, "%.*f", d, v); emit(b); }
void UserSerial::println(const char* m) { emit(m); emit("\n"); }
void UserSerial::println(int v) { print(v); emit("\n"); }
void UserSerial::println(float v, int d) { print(v, d); emit("\n"); }
void UserSerial::printf(const char* f, ...) { char b[512]; va_list a; va_start(a, f); vsnprintf(b, 512, f, a); va_end(a); emit(b); }

int getIRSensorCount() { return 8; }
void readIRRawArray(int* out) {
    for (int k = 0; k < READ_MS; k++) step1ms();  // a QTR-8RC read takes ~1-2.5 ms
    double c = cos(TH), s = sin(TH);
    for (int i = 0; i < 8; i++) {
        double lat = (3.5 - i) * PITCH;   // + = left
        Pt p{X + AHEAD * c - lat * s, Y + AHEAD * s + lat * c};
        double d = paintDist(p);
        // soft edge over ~6 mm
        double cov = 1.0 / (1.0 + exp((d - LINE_W / 2) / SOFT));
        double v;
        if (inInv(p)) {
            double ww = WLINE_W < 0 ? LINE_W : WLINE_W;
            double cw = ww > 0 ? 1.0 / (1.0 + exp((d - ww / 2) / SOFT)) : 0.0;
            double dark = STRIP_RAW < 0 ? RAW_LO + RAW_SPAN : STRIP_RAW;
            v = dark * (1 - cw) + RAW_LO * cw;
        } else {
            if (p.x < board.x0 || p.x > board.x1 || p.y < board.y0 || p.y > board.y1) cov = FLOOR;
            v = RAW_LO + cov * RAW_SPAN;
        }
        v += noise(rng) * NOISE;
        out[i] = (int)(v < 0 ? 0 : (v > 2500 ? 2500 : v));
    }
}
void readIRArray(int* out) { int r[8]; readIRRawArray(r); for (int i = 0; i < 8; i++) out[i] = r[i] > 1200; }
static double cap(double r) { return r > 70 ? 70 : (r < -70 ? -70 : r); }
void motors_init() {}
void setLeftSpeed(int d, int v) { tgtL = (d ? 1 : -1) * v / 255.0 * 70; }
void setRightSpeed(int d, int v) { tgtR = (d ? 1 : -1) * v / 255.0 * 70; }
void stopMotors() { tgtL = tgtR = 0; }
void brakeMotors() { tgtL = tgtR = 0; wl = wr = 0; }
void setWheelRPM(float l, float r) { tgtL = cap(l); tgtR = cap(r); }
void setLeftRPM(float r) { tgtL = cap(r); }
void setRightRPM(float r) { tgtR = cap(r); }
void getEncoderCounts(int32_t* l, int32_t* r) { *l = (int32_t)(rotLs * 78.4); *r = (int32_t)(rotRs * 78.4); }
void resetEncoders() { rotLs = rotRs = 0; }
void getWheelRotations(float* l, float* r) { *l = (float)rotLs; *r = (float)rotRs; }
void getWheelRPM(float* l, float* r) { *l = (float)wl; *r = (float)wr; }
void getWheelRPMNow(float* l, float* r) { *l = (float)wl; *r = (float)wr; }
bool motorsOnline(bool* l, bool* r) { *l = *r = true; return true; }
bool readMotorMode(int* l, int* r) { *l = *r = 2; return true; }
void calibrateIR(int) {}
int readLinePosition() { return 3500; }
void userapi_init() {}

static void load(const char* fn) {
    std::ifstream f(fn);
    std::string tag;
    while (f >> tag) {
        if (tag == "M" || tag == "S") {
            int n; f >> n;
            std::vector<Pt> v(n);
            for (auto& p : v) f >> p.x >> p.y;
            if (tag == "M") mainPath = v; else strokes.push_back(v);
        } else if (tag == "I") {
            Rect r; f >> r.x0 >> r.y0 >> r.x1 >> r.y1; invRects.push_back(r);
        } else if (tag == "B") {
            f >> board.x0 >> board.y0 >> board.x1 >> board.y1;
        } else if (tag == "P") {
            f >> X >> Y >> TH;
        }
    }
}

int main(int argc, char** argv) {
    if (argc < 2) { fprintf(stderr, "usage: run course.txt [seed] [trace.csv] [quiet]\n"); return 1; }
    load(argv[1]);
    if (argc > 2) rng.seed(atoi(argv[2]));
    if (argc > 3 && strcmp(argv[3], "-")) trace = fopen(argv[3], "w");
    if (argc > 4) quiet = true;
    if (const char* e = getenv("SIM_D")) WHEEL_D = atof(e);
    if (const char* e = getenv("SIM_TRACK")) TRACK = atof(e);
    if (const char* e = getenv("SIM_TAU")) TAU = atof(e);
    if (const char* e = getenv("SIM_AHEAD")) AHEAD = atof(e);
    if (const char* e = getenv("SIM_FLOOR")) FLOOR = atof(e);
    if (const char* e = getenv("SIM_EDGE")) board.x1 = atof(e);   // right-hand board edge (the zig-zag tips are close to it)
    if (const char* e = getenv("SIM_LINEW")) LINE_W = atof(e);
    if (const char* e = getenv("SIM_READMS")) READ_MS = atoi(e);
    if (const char* e = getenv("SIM_NOISE")) NOISE = atof(e);
    if (const char* e = getenv("SIM_LO")) RAW_LO = atof(e);
    if (const char* e = getenv("SIM_SPAN")) RAW_SPAN = atof(e);
    if (const char* e = getenv("SIM_STRIP")) STRIP_RAW = atof(e);
    if (const char* e = getenv("SIM_WLINE")) WLINE_W = atof(e);
    if (const char* e = getenv("SIM_SOFT")) SOFT = atof(e);
    if (const char* e = getenv("SIM_HDG")) TH += atof(e) * M_PI / 180.0;   // extra start heading error (deg)
    // small random placement error
    std::uniform_real_distribution<double> u(-1, 1);
    Y += u(rng) * 4; TH += u(rng) * 0.08;
    simT = 1500;  // boot time
    { double best = 1e9; for (size_t i = 0; i + 1 < mainPath.size(); i++) { double d = segDist({X, Y}, mainPath[i], mainPath[i + 1]); if (d < best) { best = d; progIdx = i; } } }
    size_t startIdx = progIdx;
    updateProgress();
    userSetup();
    double tStart = simT, maxOff = 0;
    double lastTrace = 0;
    const char* result = "TIMEOUT";
    while (simT - tStart < 180000) {
        userLoop();
        if (trace && simT - lastTrace >= 10) { fprintf(trace, "%.0f,%.1f,%.1f,%.3f,%zu\n", simT, X, Y, TH, progIdx); lastTrace = simT; }
        if (offPath > maxOff) maxOff = offPath;
        if (offPath > 200) { result = "OFF_TRACK"; break; }
        if (progIdx + 3 >= mainPath.size() && progIdx > startIdx + 100) {
            result = "FINISH";
            if (const char* e = getenv("SIM_RUNON")) {   // keep going after the finish to see what the robot does
                double tF = simT, fx = X, fy = Y;
                while (simT - tF < atof(e)) userLoop();
                printf("RUNON after finish: moved to (%.0f,%.0f), %.0f mm from the finish point, wheels %.0f/%.0f\n",
                       X, Y, hypot(X - fx, Y - fy), tgtL, tgtR);
            }
            break;
        }
        if (tgtL == 0 && tgtR == 0 && wl == 0 && wr == 0 && simT - tStart > 3000) {
            // stopped for good?
            double t0 = simT; userLoop(); userLoop();
            if (tgtL == 0 && tgtR == 0 && simT - t0 > 60) { result = "STOPPED"; break; }
        }
    }
    printf("RESULT %s time=%.2fs progress=%.1f%% maxOff=%.0fmm at=(%.0f,%.0f)\n", result, (simT - tStart) / 1000.0,
           100.0 * progIdx / (mainPath.size() - 1), maxOff, X, Y);
    if (trace) fclose(trace);
    return 0;
}
