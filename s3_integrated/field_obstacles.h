// field_obstacles.h -- [ROUTE 12-08] bridge + high-goal bin stands, measured on the field 2026-12-08 evening.
//
// Each point = the robot NOSE centre (C + 33 mm along the dual-Vive heading) pressed against the corner, in raw
// Vive units of the S3 (base station as of 12-08 evening; goals re-taught the same evening):
//   P1 red/B end, bridge foot, field-side corner   (5867, 3579)
//   P2 red/B end, bridge foot, wall-side corner    (5865, 3031)  nose ~150 mm off the long wall -> wall used instead
//   P3 blue/A end, bridge foot, wall-side corner   (1790, 3209)
//   P4 blue/A end, bridge foot, field-side corner  (1770, 3791)
//   S1 red bin stand, outermost face (nose on it)  (4600, 4097)
//   S2 blue bin stand, outermost face              (2957, 4262)
// Bin stands are ~140 mm wide along the bridge (team, 12-08).
//
// The polygons are built in field mm through the teammate's floor H (only for the local shape: the corners go back
// to raw through the same H, so the H error cancels), then handed to GoalNav::Controller::setObstacles().
#pragma once
// needs field_map.h included first
// needs goal_nav_core.h included first (GoalNav::Obstacle); not included here so the host sims keep one copy

namespace FieldObs {

struct Measured {
    float p1x = 5867, p1y = 3579, p2x = 5865, p2y = 3031, p3x = 1790, p3y = 3209, p4x = 1770, p4y = 3791;
    float s1x = 4600, s1y = 4097, s2x = 2957, s2y = 4262;
    float binWidthMm = 140.0f;
    float bridgeShrinkMm = 100.0f;  // [12-08 night] team: the car stuck out a bit when the corners were measured ->
                                    // field-side face of the bridge moved 100 mm toward the wall
    // [12-08 night] B end of the bridge as the front ToF saw it (run_05 + run_23: 8 stops, hits at u 756..780,
    // v 554..580 field mm, all on the goal-B side of the measured corner). Field mm, 0 = use P1. Not shrunk.
    float bEndUMm = 770.0f, bEndVMm = 560.0f;
    float bridgeMarginMm = 40.0f;   // goal B sits ~0-30 mm from the bridge side: no room for more
    float binMarginMm = 60.0f;
};

// field-mm polygons (convex, CCW not required). n = 3: bridge, bin S1, bin S2.
inline int fieldPolys(const FieldMap::Lens& L, const FieldMap::Homography& H, const Measured& m,
                      FieldMap::Pt poly[3][4], float margin[3]) {
    using FieldMap::Pt; using FieldMap::pt;
    Pt P1, P2, P3, P4, S1, S2;
    if (!FieldMap::rawToField(L, H, m.p1x, m.p1y, P1) || !FieldMap::rawToField(L, H, m.p2x, m.p2y, P2) ||
        !FieldMap::rawToField(L, H, m.p3x, m.p3y, P3) || !FieldMap::rawToField(L, H, m.p4x, m.p4y, P4) ||
        !FieldMap::rawToField(L, H, m.s1x, m.s1y, S1) || !FieldMap::rawToField(L, H, m.s2x, m.s2y, S2)) return 0;
    P1.u -= m.bridgeShrinkMm; P4.u -= m.bridgeShrinkMm;
    if (m.bEndUMm > 0) { P1.u = m.bEndUMm; P1.v = m.bEndVMm; }
    // bridge: field-side foot corners P1, P4; wall side on the long wall (u = 0) at the foot v of P2 / P3
    poly[0][0] = pt(-30.0f, P2.v); poly[0][1] = P1; poly[0][2] = P4; poly[0][3] = pt(-30.0f, P3.v);
    margin[0] = m.bridgeMarginMm;
    // bin stands: from 60 mm inside the bridge side to the measured face, binWidth wide along v
    auto faceU = [&](float v) { return P1.u + (P4.u - P1.u) * (v - P1.v) / (P4.v - P1.v); };
    const Pt S[2] = {S1, S2};
    for (int i = 0; i < 2; ++i) {
        const float h = 0.5f * m.binWidthMm, v0 = S[i].v - h, v1 = S[i].v + h;
        poly[1 + i][0] = pt(faceU(v0) - 60.0f, v0); poly[1 + i][1] = pt(S[i].u, v0);
        poly[1 + i][2] = pt(S[i].u, v1);            poly[1 + i][3] = pt(faceU(v1) - 60.0f, v1);
        margin[1 + i] = m.binMarginMm;
    }
    return 3;
}

// the same polygons in raw Vive units for the controller
inline int rawObstacles(const FieldMap::Lens& L, const FieldMap::Homography& H, const Measured& m, GoalNav::Obstacle out[3]) {
    FieldMap::Pt poly[3][4]; float margin[3];
    const int n = fieldPolys(L, H, m, poly, margin);
    for (int i = 0; i < n; ++i) {
        out[i] = GoalNav::Obstacle(); out[i].n = 4; out[i].marginMm = margin[i];
        for (int k = 0; k < 4; ++k) {
            float x, y;
            if (!FieldMap::fieldToRaw(L, H, poly[i][k], x, y)) return 0;
            out[i].p[k] = GoalNav::mk(x, y);
        }
    }
    return n;
}

// [MM 12-08 night] the same polygons in field mm (low-goal runs work in field mm)
inline int mmObstacles(const FieldMap::Lens& L, const FieldMap::Homography& H, const Measured& m, GoalNav::Obstacle out[3]) {
    FieldMap::Pt poly[3][4]; float margin[3];
    const int n = fieldPolys(L, H, m, poly, margin);
    for (int i = 0; i < n; ++i) {
        out[i] = GoalNav::Obstacle(); out[i].n = 4; out[i].marginMm = margin[i];
        for (int k = 0; k < 4; ++k) out[i].p[k] = GoalNav::mk(poly[i][k].u, poly[i][k].v);
    }
    return n;
}

}  // namespace FieldObs
