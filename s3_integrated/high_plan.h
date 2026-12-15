// high_plan.h — waypoints of a high-goal run, computed in field mm through the floor H (2026-12-08).
// Plain C++ (no Arduino calls): used by goal_score.h on the S3 and by ../host_sim_high/high_sim.cpp.
//
// Why: the Vive raw units are far from uniform (teammate H, 12-07): 0.67..1.65 units/mm along the field, 1.37..1.59
// across. A single units/mm number misplaces the pocket waypoints by ~100 mm, and the pocket is only 334 mm deep.
// So the geometry is done in mm and mapped back to raw with the same H:
//   - a taught pose (raw R and L) -> both sensors in H-mm -> axle P and heading th (CAD sensor positions)
//   - on the plateau the sensors are ~216 mm higher: the floor H then sees every point pushed away from the base
//     station by the same factor kappa = hB / (hB - z). kappa is measured from the taught pose itself
//     (|R - L| in H-mm / real 184.9 mm), so offsets around the release pose are scaled by kappa and stay exact.
// Waypoints (all raw Vive units, C = sensor midpoint, which is what GoalNav::Controller steers):
//   preAxle  GOTO target (axle, not C) beside the pocket: axle preFootMm toward the field + preUpMm up-ramp of the foot axle
//            (out in the field: the in-place turn there clears the end wall)
//   pocketS  start of the pocket line (axle preFootMm out on the foot axle's line, facing the ramp side)
//   footT    end of the pocket line: axle on the taught foot axle, still facing along the end wall
//   turnC    C at the turn point T on the plateau, facing along the plateau (T = release axle - relIn along the
//            release heading); the climb is foot C -> taught top C (slope) -> turnC (plateau), see goal_nav_core.h
//   kFoot / kTop: local raw units per mm (pocket / plateau) for distances
#pragma once
#include "goal_nav_core.h"
#include "field_map.h"

namespace HighPlan {

struct Pose { FieldMap::Pt P; float th = 0, kappa = 1; bool ok = false; };

// Taught pose from raw R / L medians (after any L/R swap) -> axle pose in H-mm.
inline Pose poseOf(const FieldMap::Lens& lens, const FieldMap::Homography& H, const FieldMap::Car& car, GoalNav::Vec R, GoalNav::Vec L) {
    Pose p;
    FieldMap::Pt r, l;
    if (!FieldMap::rawToField(lens, H, R.x, R.y, r) || !FieldMap::rawToField(lens, H, L.x, L.y, l)) return p;
    const float sep = hypotf(r.u - l.u, r.v - l.v), want = 2.0f * FieldMap::halfSep(car);
    if (sep < 0.6f * want || sep > 1.6f * want) return p;
    p.kappa = sep / want;
    p.th = atan2f(r.v - l.v, r.u - l.u) + GoalNav::PI_F * 0.5f + FieldMap::dualOffsetDeg(car) * GoalNav::D2R;
    const FieldMap::Pt m = FieldMap::pt(0.5f * (r.u + l.u), 0.5f * (r.v + l.v));
    const FieldMap::Pt off = FieldMap::bodyToField(FieldMap::pt(0, 0), p.th, FieldMap::midFwd(car) * p.kappa, FieldMap::midRight(car) * p.kappa);
    p.P = FieldMap::pt(m.u - off.u, m.v - off.v);
    p.ok = true;
    return p;
}

// C (sensor midpoint) of an axle pose, in H-mm (kappa = local height scale)
inline FieldMap::Pt cOf(const FieldMap::Car& car, FieldMap::Pt P, float th, float kappa) {
    const FieldMap::Pt off = FieldMap::bodyToField(FieldMap::pt(0, 0), th, FieldMap::midFwd(car) * kappa, FieldMap::midRight(car) * kappa);
    return FieldMap::pt(P.u + off.u, P.v + off.v);
}
inline bool toRaw(const FieldMap::Lens& lens, const FieldMap::Homography& H, FieldMap::Pt p, GoalNav::Vec& out) {
    float x, y;
    if (!FieldMap::fieldToRaw(lens, H, p, x, y)) return false;
    out = GoalNav::mk(x, y);
    return true;
}
// raw units per mm around a floor point (mean of the two axes; good to ~15 %, used for distances only)
inline float kAt(const FieldMap::Lens& lens, const FieldMap::Homography& H, FieldMap::Pt p) {
    float x0, y0, x1, y1, x2, y2;
    if (!FieldMap::fieldToRaw(lens, H, p, x0, y0) || !FieldMap::fieldToRaw(lens, H, FieldMap::pt(p.u + 10, p.v), x1, y1) ||
        !FieldMap::fieldToRaw(lens, H, FieldMap::pt(p.u, p.v + 10), x2, y2)) return 1.25f;
    return 0.05f * (hypotf(x1 - x0, y1 - y0) + hypotf(x2 - x0, y2 - y0));
}

// d raw / d field mm at p, column-major [dx/du, dy/du, dx/dv, dy/dv] (only the shape matters for headings)
inline bool jacAt(const FieldMap::Lens& lens, const FieldMap::Homography& H, FieldMap::Pt p, float J[4]) {
    float x0, y0, x1, y1, x2, y2;
    if (!FieldMap::fieldToRaw(lens, H, p, x0, y0) || !FieldMap::fieldToRaw(lens, H, FieldMap::pt(p.u + 10, p.v), x1, y1) ||
        !FieldMap::fieldToRaw(lens, H, FieldMap::pt(p.u, p.v + 10), x2, y2)) return false;
    J[0] = (x1 - x0) / 10; J[1] = (y1 - y0) / 10; J[2] = (x2 - x0) / 10; J[3] = (y2 - y0) / 10;
    return true;
}

struct Plan {
    bool ok = false; const char* why = "";
    GoalNav::HighRoute route;          // what the controller needs
    Pose foot, top, rel;
    FieldMap::Pt preAxle, entryAxle, turnAxle;   // H-mm, for display
};

inline float wrapA(float a) { while (a > GoalNav::PI_F) a -= 2 * GoalNav::PI_F; while (a < -GoalNav::PI_F) a += 2 * GoalNav::PI_F; return a; }

inline Plan make(const FieldMap::Lens& lens, const FieldMap::Homography& H, const FieldMap::Car& car,
                 const GoalNav::HighGoal& hg, const GoalNav::HighCfg& hc) {
    using FieldMap::pt; using FieldMap::Pt;
    Plan pl;
    if (!hg.footOk || !hg.topOk || !hg.relOk) { pl.why = "High goal not taught (foot + top + release pose)"; return pl; }
    pl.foot = poseOf(lens, H, car, hg.footR, hg.footL);
    pl.top = poseOf(lens, H, car, hg.topR, hg.topL);
    pl.rel = poseOf(lens, H, car, hg.relR, hg.relL);
    if (!pl.foot.ok || !pl.top.ok || !pl.rel.ok) { pl.why = "High goal: taught pose does not map through the field H"; return pl; }
    const float thUp = pl.foot.th;
    if (fabsf(wrapA(pl.top.th - thUp)) > 25.0f * GoalNav::D2R) { pl.why = "High goal: top pose not facing up the ramp like the foot pose"; return pl; }
    const Pt A = pl.foot.P;
    const float cu = cosf(thUp), su = sinf(thUp);
    // across the ramp toward the field interior (u = 762 is the field centre line), parallel to the end wall
    // (field u axis: a 2-3 deg error in the taught foot heading would tilt the line ~45 mm over its length)
    if (fabsf(su) < 0.85f) { pl.why = "High goal: foot pose is not facing along the ramp"; return pl; }
    const float sx = A.u < 762.0f ? 1.0f : -1.0f, sy = 0.0f, upv = su > 0 ? 1.0f : -1.0f;
    // pocket line: axle on the foot axle's line across the field, heading toward the ramp side (-s)
    const float thIn = atan2f(-sy, -sx);
    const Pt E = pt(A.u + sx * hc.preFootMm, A.v);
    const Pt pre = pt(E.u, E.v + upv * hc.preUpMm);
    pl.entryAxle = E; pl.preAxle = pre;
    if (!toRaw(lens, H, pre, pl.route.preAxle) || !toRaw(lens, H, cOf(car, E, thIn, 1.0f), pl.route.pocketS) ||
        !toRaw(lens, H, cOf(car, A, thIn, 1.0f), pl.route.footT)) {
        pl.why = "High goal: pocket waypoint outside the H"; return pl;
    }
    pl.route.kFoot = kAt(lens, H, A);
    // plateau: turn point T behind the release axle along the release heading, C facing along the plateau line
    const float thTop = pl.top.th, thRel = pl.rel.th, kap = pl.rel.kappa;
    pl.route.turn = fabsf(wrapA(thRel - thTop)) > hc.turnDeg * GoalNav::D2R;
    if (pl.route.turn) {
        pl.route.relInMm = hc.relInMm;
        if (hg.relTofMm > 0) pl.route.relInMm = GoalNav::clampf(hc.turnClearMm - (hc.tofFwdMm + hg.relTofMm), 30.0f, 150.0f);
        const Pt T = pt(pl.rel.P.u - cosf(thRel) * pl.route.relInMm * kap, pl.rel.P.v - sinf(thRel) * pl.route.relInMm * kap);
        pl.turnAxle = T;
        const float ahead = (T.u - pl.top.P.u) * cosf(thTop) + (T.v - pl.top.P.v) * sinf(thTop);
        // bin right at the crest: one straight line foot C -> turn C (the crest kink is then short, < 10 mm)
        if (ahead < -250.0f * kap) { pl.why = "High goal: turn point far behind the top pose (re-teach the top pose)"; return pl; }
        pl.route.turnOnSlopeLine = ahead < 80.0f * kap;
        if (!toRaw(lens, H, cOf(car, T, thTop, kap), pl.route.turnC)) { pl.why = "High goal: turn point outside the H"; return pl; }
    } else {
        pl.route.turnC = hg.relC;
    }
    pl.route.kTop = kAt(lens, H, pl.rel.P) * kap;   // raw per H-mm at the projected spot x H-mm per real mm (height)
    pl.route.jOk = jacAt(lens, H, A, pl.route.jFoot) && jacAt(lens, H, pl.rel.P, pl.route.jTop);
    pl.ok = true;
    return pl;
}

}  // namespace HighPlan
