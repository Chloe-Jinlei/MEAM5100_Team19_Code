// field_map.h — Vive raw reading (us) <-> field position (mm) for OUR car (Team 19, chassis strategy C), 2026-12-08.
// Plain C++ (no Arduino calls): used by field_score.h on the S3 and by ../host_sim_field/field_sim.cpp on the PC.
//
// Field frame (same as the teammate's FIELD_MAP_DATA.md and the rules drawing, 60 x 144 in):
//   u = 0 .. 1524 mm   across the field, u = 0 is the outer wall on the ramp side
//   v = 0 .. 3657.6 mm along the field, v = 0 is the near (red / start) end wall
//   heading = atan2(dv, du), +u = 0 deg, +v = 90 deg, a left (CCW) turn is positive.
//
// Vive model (one Lighthouse v1 base station): a sweep time t (us) is an angle, and the tangents of the two angles
// are projective coordinates of the sensor seen from the base station, so ANY flat plane (the floor) is an exact
// homography H of (tan ax, tan ay):  [u w, v w, w] = H . [a, b, 1],  a = tan((x - centre) * pi / period).
// H is fitted on site from the car pressed into field corners (rear on one wall, one side on the other wall): the
// position of both Vive photodiodes is then known from the car geometry below. Re-fit whenever the base station moved.
//
// Robot reference point P = middle of the drive axle (the in-place turn centre). The two Vive sensors sit about
// 115 mm AHEAD of it, so the old "sensor midpoint" centre swings on a 115 mm circle during every in-place turn.
// toNav() shifts both sensors back by the midpoint offset, so GoalNav::Controller (unchanged) works on P directly.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>

namespace FieldMap {

constexpr double PI_D = 3.14159265358979323846;
constexpr float FIELD_W = 1524.0f;    // u extent, mm (rules: 60 in)
constexpr float FIELD_L = 3657.6f;    // v extent, mm (rules: 144 in)

struct Pt { float u = 0, v = 0; };
inline Pt pt(float u, float v) { Pt p; p.u = u; p.v = v; return p; }

// ---------------------------------------------------------------- Vive sweep model
struct Lens {
    float centreUs = 4067.0f;   // sweep time that points straight out of the base station
    float periodUs = 8333.3f;   // one 180 deg sweep (120 Hz rotor)
};
inline void rawToTan(const Lens& L, float x, float y, double& a, double& b) {
    a = tan((x - L.centreUs) * PI_D / L.periodUs);
    b = tan((y - L.centreUs) * PI_D / L.periodUs);
}
inline void tanToRaw(const Lens& L, double a, double b, float& x, float& y) {
    x = (float)(atan(a) * L.periodUs / PI_D + L.centreUs);
    y = (float)(atan(b) * L.periodUs / PI_D + L.centreUs);
}

// ---------------------------------------------------------------- homography (h[8] = 1)
struct Homography { double h[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1}; bool ok = false; };

inline bool apply(const Homography& H, double a, double b, float& u, float& v) {
    const double* h = H.h;
    const double w = h[6] * a + h[7] * b + h[8];
    if (fabs(w) < 1e-9) return false;
    u = (float)((h[0] * a + h[1] * b + h[2]) / w * 1000.0);   // H works in metres, we return mm
    v = (float)((h[3] * a + h[4] * b + h[5]) / w * 1000.0);
    return true;
}
inline bool invert3(const double* m, double* r) {
    const double A = m[4] * m[8] - m[5] * m[7], B = -(m[3] * m[8] - m[5] * m[6]), C = m[3] * m[7] - m[4] * m[6];
    const double det = m[0] * A + m[1] * B + m[2] * C;
    if (fabs(det) < 1e-15) return false;
    r[0] = A / det; r[1] = -(m[1] * m[8] - m[2] * m[7]) / det; r[2] = (m[1] * m[5] - m[2] * m[4]) / det;
    r[3] = B / det; r[4] = (m[0] * m[8] - m[2] * m[6]) / det;  r[5] = -(m[0] * m[5] - m[2] * m[3]) / det;
    r[6] = C / det; r[7] = -(m[0] * m[7] - m[1] * m[6]) / det; r[8] = (m[0] * m[4] - m[1] * m[3]) / det;
    return true;
}
inline bool rawToField(const Lens& L, const Homography& H, float x, float y, Pt& p) {
    if (!H.ok || x <= 0 || y <= 0) return false;
    double a, b; rawToTan(L, x, y, a, b);
    return apply(H, a, b, p.u, p.v);
}
inline bool fieldToRaw(const Lens& L, const Homography& H, Pt p, float& x, float& y) {
    double r[9];
    if (!H.ok || !invert3(H.h, r)) return false;
    const double U = p.u * 0.001, V = p.v * 0.001;
    const double w = r[6] * U + r[7] * V + r[8];
    if (fabs(w) < 1e-12) return false;
    tanToRaw(L, (r[0] * U + r[1] * V + r[2]) / w, (r[3] * U + r[4] * V + r[5]) / w, x, y);
    return true;
}

// ---------------------------------------------------------------- our car (CAD strategy C, 2026-12-03 export)
// Body frame: origin = drive-axle midpoint P, fwd = toward the gripper, right = robot right. mm.
// Source: DesignC_source_model_2026-12-03/robot_export_2026-12-03/parts.json (x right, y forward, axle at y = 42):
//   L2_VivR_board x 66..114.3, y 141..185.5 -> centre (90.1, 163.2);  L2_VivL_board x -116.6..-72.2, y 126.5..174.8 -> (-94.4, 150.6)
//   (photodiode assumed at the board centre: MEASURE it, see FIELD_NAV_Design), rear face y = 0 (L1, L2, rear wall),
//   sides: wheels +-122.35, whisker body +123.17; L1 front edge y 190; cube (jaws closed, lift down) centre y 175.6.
struct Car {
    float rFwd = 121.2f, rRight = 90.1f;    // right Vive (GPIO12) relative to P
    float lFwd = 108.6f, lRight = -94.4f;   // left Vive (GPIO11) relative to P
    float rearMm = 42.0f;                   // P -> rear face
    float rightMm = 122.8f;                 // centre line -> right side touching a wall (wheel 122.35 / whisker body 123.2)
    float leftMm = 122.4f;                  // centre line -> left side touching a wall (wheel 122.35)
    float cubeFwd = 145.0f;                 // P -> centre of the held cube with the lift UP (133.6 + ~11 lift travel)
    float noseMm = 148.0f;                  // P -> L1 front edge (the part that meets the wall under the goal opening)
    float tofFwd = 147.0f;                  // P -> front ToF window (tof_front at y 189)
};
inline float midFwd(const Car& c) { return 0.5f * (c.rFwd + c.lFwd); }
inline float midRight(const Car& c) { return 0.5f * (c.rRight + c.lRight); }
inline float halfSep(const Car& c) { return 0.5f * sqrtf((c.rFwd - c.lFwd) * (c.rFwd - c.lFwd) + (c.rRight - c.lRight) * (c.rRight - c.lRight)); }
// GoalNav heading = angle(R - L) + 90 deg + offset. Our right Vive sits 12.6 mm ahead of the left one -> about -3.9 deg.
inline float dualOffsetDeg(const Car& c) { return (float)(-atan2(c.rFwd - c.lFwd, c.rRight - c.lRight) * 180.0 / PI_D); }

inline Pt bodyToField(Pt P, float th, float fwd, float right) {
    const float c = cosf(th), s = sinf(th);
    return pt(P.u + fwd * c + right * s, P.v + fwd * s - right * c);   // right of heading = (sin, -cos)
}

// ---------------------------------------------------------------- calibration poses (rear on a wall, a side on the other)
// a = rear on the END wall (v = 0 or L), facing along the field;  b = rear on the LONG wall (u = 0 or W), facing across.
constexpr int NPOSE = 8;
struct PoseDef { const char* id; const char* text; float cu, cv, headingDeg; int side; };   // side +1 right on wall, -1 left
inline const PoseDef& poseDef(int i) {
    static const PoseDef P[NPOSE] = {
        {"C1a", "C1 (start corner, ramp side): rear on the near end wall, LEFT side on the ramp-side wall, facing down the field",      0.0f,    0.0f,    90.0f, -1},
        {"C1b", "C1: rear on the ramp-side wall, RIGHT side on the near end wall, facing across",                                     0.0f,    0.0f,     0.0f, +1},
        {"C2a", "C2 (near end, far long wall): rear on the near end wall, RIGHT side on the long wall, facing down the field",          FIELD_W, 0.0f,    90.0f, +1},
        {"C2b", "C2: rear on the long wall, LEFT side on the near end wall, facing across",                                           FIELD_W, 0.0f,   180.0f, -1},
        {"C3a", "C3 (far end, far long wall): rear on the far end wall, LEFT side on the long wall, facing back up the field",          FIELD_W, FIELD_L, -90.0f, -1},
        {"C3b", "C3: rear on the long wall, RIGHT side on the far end wall, facing across",                                           FIELD_W, FIELD_L, 180.0f, +1},
        {"C4a", "C4 (far end, ramp side): rear on the far end wall, RIGHT side on the ramp-side wall, facing back up the field",        0.0f,    FIELD_L, -90.0f, +1},
        {"C4b", "C4: rear on the ramp-side wall, LEFT side on the far end wall, facing across",                                       0.0f,    FIELD_L,   0.0f, -1},
    };
    return P[i < 0 ? 0 : (i >= NPOSE ? NPOSE - 1 : i)];
}
// Where P (axle middle) and the two sensors are in pose i.
inline void poseTruth(const Car& c, int i, Pt& P, float& th, Pt& R, Pt& L) {
    const PoseDef& d = poseDef(i);
    th = (float)(d.headingDeg * PI_D / 180.0);
    const float co = cosf(th), si = sinf(th);
    const Pt f = pt(co, si), r = pt(si, -co);
    const float side = d.side > 0 ? -c.rightMm : c.leftMm;   // right side on the wall: P is rightMm to the LEFT of it
    P = pt(d.cu + f.u * c.rearMm + r.u * side, d.cv + f.v * c.rearMm + r.v * side);
    R = bodyToField(P, th, c.rFwd, c.rRight);
    L = bodyToField(P, th, c.lFwd, c.lRight);
}

// One captured pose: medians of the raw readings (0 = sensor not seen).
struct CalSample { uint16_t rx = 0, ry = 0, lx = 0, ly = 0; uint16_t nR = 0, nL = 0; };

// ---------------------------------------------------------------- homography fit
struct FitPoint { double a, b, u, v; };   // tangents -> metres
struct FitResult {
    bool ok = false;
    Homography H;
    int nPoints = 0, nPoses = 0, nCorners = 0;
    float rmsMm = 0, maxMm = 0;
    float poseErrMm[NPOSE] = {0};        // worst of the two sensors per pose (-1 = not used)
    float sepMm[NPOSE] = {0};            // fitted |R - L| per pose (should be ~2 * halfSep)
    bool swapped = false;                // L/R plugs look swapped (the swapped assignment fitted much better)
    char why[96] = {0};
};

// Solve n x n (n <= 8) normal equations by Gauss-Jordan with partial pivoting. Returns false if singular.
inline bool solve8(double A[8][8], double* x, int n) {
    for (int c = 0; c < n; ++c) {
        int p = c; for (int r = c + 1; r < n; ++r) if (fabs(A[r][c]) > fabs(A[p][c])) p = r;
        if (fabs(A[p][c]) < 1e-14) return false;
        if (p != c) { for (int k = 0; k < n; ++k) { double t = A[c][k]; A[c][k] = A[p][k]; A[p][k] = t; } double t = x[c]; x[c] = x[p]; x[p] = t; }
        for (int r = 0; r < n; ++r) {
            if (r == c) continue;
            const double f = A[r][c] / A[c][c];
            if (f == 0) continue;
            for (int k = c; k < n; ++k) A[r][k] -= f * A[c][k];
            x[r] -= f * x[c];
        }
    }
    for (int c = 0; c < n; ++c) x[c] /= A[c][c];
    return true;
}

// Linear DLT (h8 = 1) then 4 Gauss-Newton steps on the true distance error. pts in tangent / metre units.
inline bool fitH(const FitPoint* pts, int n, Homography& H, double* rms = nullptr) {
    if (n < 4) return false;
    double p[8];
    {
        double A[8][8] = {{0}}, y[8] = {0};
        for (int i = 0; i < n; ++i) {
            const FitPoint& q = pts[i];
            const double r1[8] = {q.a, q.b, 1, 0, 0, 0, -q.u * q.a, -q.u * q.b};
            const double r2[8] = {0, 0, 0, q.a, q.b, 1, -q.v * q.a, -q.v * q.b};
            for (int j = 0; j < 8; ++j) {
                y[j] += r1[j] * q.u + r2[j] * q.v;
                for (int k = 0; k < 8; ++k) A[j][k] += r1[j] * r1[k] + r2[j] * r2[k];
            }
        }
        if (!solve8(A, y, 8)) return false;
        for (int j = 0; j < 8; ++j) p[j] = y[j];
    }
    for (int it = 0; it < 4; ++it) {   // Gauss-Newton on geometric residuals
        double A[8][8] = {{0}}, g[8] = {0};
        for (int i = 0; i < n; ++i) {
            const FitPoint& q = pts[i];
            const double w = p[6] * q.a + p[7] * q.b + 1.0;
            if (fabs(w) < 1e-9) return false;
            const double U = (p[0] * q.a + p[1] * q.b + p[2]) / w, V = (p[3] * q.a + p[4] * q.b + p[5]) / w;
            const double ju[8] = {q.a / w, q.b / w, 1 / w, 0, 0, 0, -U * q.a / w, -U * q.b / w};
            const double jv[8] = {0, 0, 0, q.a / w, q.b / w, 1 / w, -V * q.a / w, -V * q.b / w};
            const double eu = q.u - U, ev = q.v - V;
            for (int j = 0; j < 8; ++j) {
                g[j] += ju[j] * eu + jv[j] * ev;
                for (int k = 0; k < 8; ++k) A[j][k] += ju[j] * ju[k] + jv[j] * jv[k];
            }
        }
        for (int j = 0; j < 8; ++j) A[j][j] *= 1.0 + 1e-6;
        if (!solve8(A, g, 8)) break;
        for (int j = 0; j < 8; ++j) p[j] += g[j];
    }
    for (int j = 0; j < 8; ++j) H.h[j] = p[j];
    H.h[8] = 1.0; H.ok = true;
    if (rms) {
        double s = 0;
        for (int i = 0; i < n; ++i) {
            float U, V; apply(H, pts[i].a, pts[i].b, U, V);
            s += (U - pts[i].u * 1000.0) * (U - pts[i].u * 1000.0) + (V - pts[i].v * 1000.0) * (V - pts[i].v * 1000.0);
        }
        *rms = sqrt(s / n);
    }
    return true;
}

// Fit from the captured poses. Uses every pose where at least one sensor was seen (each sensor = one point).
// Tries the L/R assignment as wired and swapped; keeps the swapped one only if it is clearly better.
inline FitResult fitFromPoses(const Lens& lens, const Car& car, const CalSample* cal, bool swapLR) {
    FitResult best;
    for (int attempt = 0; attempt < 2; ++attempt) {
        const bool sw = attempt == 1 ? !swapLR : swapLR;
        FitPoint pts[2 * NPOSE]; int n = 0, poses = 0; bool corner[4] = {false, false, false, false};
        int owner[2 * NPOSE];
        for (int i = 0; i < NPOSE; ++i) {
            const CalSample& c = cal[i];
            const bool rOk = c.nR > 0 && c.rx && c.ry, lOk = c.nL > 0 && c.lx && c.ly;
            if (!rOk && !lOk) continue;
            Pt P, R, L; float th; poseTruth(car, i, P, th, R, L);
            if (sw) { const Pt t = R; R = L; L = t; }
            if (rOk) { double a, b; rawToTan(lens, c.rx, c.ry, a, b); pts[n] = {a, b, R.u * 0.001, R.v * 0.001}; owner[n++] = i; }
            if (lOk) { double a, b; rawToTan(lens, c.lx, c.ly, a, b); pts[n] = {a, b, L.u * 0.001, L.v * 0.001}; owner[n++] = i; }
            ++poses; corner[i / 2] = true;
        }
        FitResult r;
        r.nPoints = n; r.nPoses = poses; r.nCorners = corner[0] + corner[1] + corner[2] + corner[3];
        r.swapped = sw != swapLR;
        if (n < 5 || r.nCorners < 3) {
            snprintf(r.why, sizeof r.why, "need >= 3 corners and >= 5 sensor points (have %d corners, %d points)", r.nCorners, n);
            if (attempt == 0) best = r;
            break;
        }
        double rms = 0;
        if (!fitH(pts, n, r.H, &rms)) { snprintf(r.why, sizeof r.why, "fit failed (singular)"); if (attempt == 0) best = r; continue; }
        r.rmsMm = (float)rms; r.maxMm = 0;
        for (int i = 0; i < NPOSE; ++i) { r.poseErrMm[i] = -1; r.sepMm[i] = 0; }
        for (int k = 0; k < n; ++k) {
            float U, V; apply(r.H, pts[k].a, pts[k].b, U, V);
            const float e = hypotf(U - (float)(pts[k].u * 1000.0), V - (float)(pts[k].v * 1000.0));
            if (e > r.maxMm) r.maxMm = e;
            if (e > r.poseErrMm[owner[k]]) r.poseErrMm[owner[k]] = e;
        }
        for (int i = 0; i < NPOSE; ++i) {
            const CalSample& c = cal[i];
            if (!(c.nR && c.nL && c.rx && c.lx)) continue;
            Pt R, L;
            if (rawToField(lens, r.H, c.rx, c.ry, R) && rawToField(lens, r.H, c.lx, c.ly, L)) r.sepMm[i] = hypotf(R.u - L.u, R.v - L.v);
        }
        r.ok = true;
        snprintf(r.why, sizeof r.why, "rms %.1f mm, worst %.1f mm, %d poses / %d corners%s", r.rmsMm, r.maxMm, poses, r.nCorners,
                 r.swapped ? ", L/R SWAPPED" : "");
        if (attempt == 0) best = r;
        else if (r.ok && (!best.ok || r.rmsMm * 2.0f < best.rmsMm)) best = r;   // swapped wiring only if clearly better
    }
    return best;
}

// ---------------------------------------------------------------- raw readings -> controller input (field mm, P frame)
// Shifts each sensor reading back by the sensor-midpoint offset so the controller's "centre" is the axle middle P.
// With both sensors the heading comes from the same sample; with one sensor it uses thPrev (controller estimate).
struct NavSensors { bool rOk = false, lOk = false; Pt R, L; bool headingFromDual = false; float th = 0; };

inline bool inField(Pt p, float margin) {
    return p.u > -margin && p.u < FIELD_W + margin && p.v > -margin && p.v < FIELD_L + margin;
}
inline NavSensors toNav(const Lens& lens, const Homography& H, const Car& car, bool swapLR,
                        bool rok, float rx, float ry, bool lok, float lx, float ly, bool haveTh, float thPrev,
                        bool shift = true) {
    NavSensors o;
    if (swapLR) { bool t = rok; rok = lok; lok = t; float a = rx; rx = lx; lx = a; a = ry; ry = ly; ly = a; }
    Pt R, L;
    const bool rIn = rok && rawToField(lens, H, rx, ry, R) && inField(R, 250.0f);
    const bool lIn = lok && rawToField(lens, H, lx, ly, L) && inField(L, 250.0f);
    float th = thPrev;
    if (rIn && lIn) {
        const float sep = hypotf(R.u - L.u, R.v - L.v), want = 2.0f * halfSep(car);
        if (sep > 0.5f * want && sep < 1.8f * want) {
            th = atan2f(R.v - L.v, R.u - L.u) + (float)(PI_D * 0.5) + dualOffsetDeg(car) * (float)(PI_D / 180.0);
            o.headingFromDual = true; haveTh = true;
        }
    }
    o.th = th;
    const float mf = shift ? midFwd(car) : 0.0f, mr = shift ? midRight(car) : 0.0f;
    const float c = cosf(th), s = sinf(th);
    const float du = (haveTh ? mf * c + mr * s : 0.0f), dv = (haveTh ? mf * s - mr * c : 0.0f);
    if (rIn) { o.rOk = true; o.R = pt(R.u - du, R.v - dv); }
    if (lIn) { o.lOk = true; o.L = pt(L.u - du, L.v - dv); }
    return o;
}

}  // namespace FieldMap
