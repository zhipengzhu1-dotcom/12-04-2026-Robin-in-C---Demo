/*
 * rv_posetest - headless checks of posing: skeleton evaluation under MMD's rules, IK, morphs,
 * skinning, attachments, the physics seam and the pose-file reader, first on small synthetic
 * rigs whose answers are computed by hand, then on the real models (rest pose exactness, the
 * seven test poses, the IK report, the wings following the body, timing). Links no window or GL.
 *
 *   rv_posetest [--poses DIR]     DIR defaults to ..\robin_oracle\poses (relative to robin_c\)
 *
 * Exit code 0 only if every check passes.
 */
#include <float.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pmx_fs.h"
#include "robin_data.h"
#include "rv_posefile.h"
#include "rv_rig.h"
#include "rv_scene.h"
#include "rv_skel.h"
#include "rv_skin.h"
#include "rv_xform.h"

#define PI_D 3.14159265358979323846
#define DEG (PI_D / 180.0)

static int g_fail, g_pass;

static void check(int ok, const char *fmt, ...) {
    char line[1024];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    printf("%s  %s\n", ok ? "PASS" : "FAIL", line);
    if (ok)
        g_pass++;
    else
        g_fail++;
}

static int near_d(double a, double b, double tol) {
    return fabs(a - b) <= tol;
}

static int near3(const double a[3], double x, double y, double z, double tol) {
    return near_d(a[0], x, tol) && near_d(a[1], y, tol) && near_d(a[2], z, tol);
}

static int nearf3(const float *a, double x, double y, double z, double tol) {
    return near_d(a[0], x, tol) && near_d(a[1], y, tol) && near_d(a[2], z, tol);
}

/* ------------------------------------------------------------------ synthetic rigs */

static PmxBone mk(const char *name, float x, float y, float z, int parent, int layer) {
    PmxBone b;
    memset(&b, 0, sizeof b);
    b.name = name;
    b.name_en = "";
    b.position[0] = x;
    b.position[1] = y;
    b.position[2] = z;
    b.parent = parent;
    b.layer = layer;
    b.flags = PMX_BONE_ROTATABLE | PMX_BONE_MOVABLE | PMX_BONE_VISIBLE | PMX_BONE_OPERABLE;
    b.tail_bone = -1;
    b.inherit_parent = -1;
    return b;
}

static void inherit(PmxBone *b, int src, float w, unsigned flags) {
    b->flags = (uint16_t)(b->flags | flags);
    b->inherit_parent = src;
    b->inherit_weight = w;
}

static PmxModel model_of(const PmxBone *bones, int nb, const PmxVertex *v, int nv, const PmxMorph *mo, int nm) {
    PmxModel m;
    memset(&m, 0, sizeof m);
    m.header.version = 2.0f;
    m.bones = bones;
    m.bone_count = nb;
    m.vertices = v;
    m.vertex_count = nv;
    m.morphs = mo;
    m.morph_count = nm;
    return m;
}

static void rot_about(double q[4], double ax, double ay, double az, double deg) {
    double a[3], l = sqrt(ax * ax + ay * ay + az * az);
    a[0] = ax / l;
    a[1] = ay / l;
    a[2] = az / l;
    rv_q_from_axis_angle(q, a, deg * DEG);
}

static const double kZero3[3] = {0, 0, 0};
static const double kIdQ[4] = {0, 0, 0, 1};

/* angle (degrees) of a rotation that should be about +axis, plus the size of its other part */
static double twist_deg(const double q[4], double ax, double ay, double az, double *swing) {
    double a[3] = {ax, ay, az}, t[4], tc[4], sw[4];
    rv_q_twist(t, q, a);
    rv_q_conj(tc, t);
    rv_q_mul(sw, q, tc);
    if (swing) *swing = 2.0 * acos(fabs(sw[3]) > 1.0 ? 1.0 : fabs(sw[3])) / DEG;
    return rv_q_twist_angle(q, a) / DEG;
}

static void test_inherit_weights(void) {
    const float weights[5] = {1.0f, 0.5f, 0.25f, -1.0f, -0.5f};
    int k;
    for (k = 0; k < 5; k++) {
        PmxBone b[4];
        PmxModel m;
        RvSkel s;
        PmxError err;
        double q[4], c[3], ang = 90.0 * weights[k] * DEG;
        b[0] = mk("root", 0, 0, 0, -1, 0);
        b[1] = mk("A", 0, 1, 0, 0, 0);
        b[2] = mk("B", 2, 1, 0, 0, 0);
        inherit(&b[2], 1, weights[k], PMX_BONE_INHERIT_ROTATION);
        b[3] = mk("C", 3, 1, 0, 2, 0);
        m = model_of(b, 4, NULL, 0, NULL, 0);
        if (rv_skel_init(&s, &m, &err) != 0) {
            check(0, "init: %s", err.message);
            return;
        }
        rot_about(q, 0, 0, 1, 90.0);
        rv_skel_set_bone(&s, 1, kZero3, q);
        rv_skel_evaluate(&s);
        rv_skel_world_position(&s, 3, c);
        check(near3(c, 2.0 + cos(ang), 1.0 + sin(ang), 0.0, 1e-12),
              "inherited rotation, weight %+.2f: A turned 90 deg about Z, B turns %+.1f deg; B's child at (%.6f, %.6f, %.6f), "
              "expected (%.6f, %.6f, 0)",
              weights[k], 90.0 * weights[k], c[0], c[1], c[2], 2.0 + cos(ang), 1.0 + sin(ang));
        rv_skel_free(&s);
    }
}

static void test_inherit_chain_and_translation(void) {
    PmxBone b[6];
    PmxModel m;
    RvSkel s;
    PmxError err;
    double q[4], lq[4], t[3] = {2.0, 0.0, 0.0}, p[3];
    b[0] = mk("root", 0, 0, 0, -1, 0);
    b[1] = mk("A", 0, 1, 0, 0, 0);
    b[2] = mk("B", 1, 1, 0, 0, 0);
    inherit(&b[2], 1, 0.5f, PMX_BONE_INHERIT_ROTATION | PMX_BONE_INHERIT_TRANSLATION);
    b[3] = mk("D", 2, 1, 0, 0, 0);
    inherit(&b[3], 2, 0.5f, PMX_BONE_INHERIT_ROTATION | PMX_BONE_INHERIT_TRANSLATION);
    b[4] = mk("E", 3, 1, 0, 0, 0);
    inherit(&b[4], 1, -1.0f, PMX_BONE_INHERIT_TRANSLATION);
    b[5] = mk("F", 4, 1, 0, 0, 0);
    inherit(&b[5], 2, 1.0f, PMX_BONE_INHERIT_ROTATION); /* source B has own + inherited rotation */
    m = model_of(b, 6, NULL, 0, NULL, 0);
    if (rv_skel_init(&s, &m, &err) != 0) {
        check(0, "init: %s", err.message);
        return;
    }
    rot_about(q, 0, 0, 1, 90.0);
    rv_skel_set_bone(&s, 1, t, q); /* A: 90 deg about Z, moved +2 in X */
    rot_about(q, 0, 0, 1, 30.0);
    rv_skel_set_bone(&s, 2, kZero3, q); /* B: its own 30 deg */
    rv_skel_evaluate(&s);
    rv_skel_local_rotation(&s, 2, lq);
    check(near_d(twist_deg(lq, 0, 0, 1, NULL), 75.0, 1e-9),
          "B: own 30 deg + inherited 0.5 x 90 deg = %.6f deg (expected 75)", twist_deg(lq, 0, 0, 1, NULL));
    rv_skel_local_rotation(&s, 3, lq);
    check(near_d(twist_deg(lq, 0, 0, 1, NULL), 22.5, 1e-9),
          "chain D <- B <- A (0.5, 0.5): D takes B's inherited part only, 0.5 x 45 = %.6f deg (expected 22.5)",
          twist_deg(lq, 0, 0, 1, NULL));
    rv_skel_local_rotation(&s, 5, lq);
    check(near_d(twist_deg(lq, 0, 0, 1, NULL), 45.0, 1e-9),
          "F <- B (weight 1): a source that inherits passes on its inherited part, %.6f deg (expected 45)",
          twist_deg(lq, 0, 0, 1, NULL));
    rv_skel_world_position(&s, 2, p);
    check(near3(p, 2.0, 1.0, 0.0, 1e-12), "inherited translation 0.5 x (2,0,0): B at (%.6f, %.6f, %.6f), expected (2, 1, 0)",
          p[0], p[1], p[2]);
    rv_skel_world_position(&s, 3, p);
    check(near3(p, 2.5, 1.0, 0.0, 1e-12),
          "inherited translation chain D <- B: 0.5 x B's inherited (1,0,0): D at (%.6f, %.6f, %.6f), expected (2.5, 1, 0)", p[0],
          p[1], p[2]);
    rv_skel_world_position(&s, 4, p);
    check(near3(p, 1.0, 1.0, 0.0, 1e-12), "negative inherited translation -1 x (2,0,0): E at (%.6f, %.6f, %.6f), expected (1, 1, 0)",
          p[0], p[1], p[2]);
    rv_skel_free(&s);
}

static void test_parent_frame_translation(void) {
    PmxBone b[3];
    PmxModel m;
    RvSkel s;
    PmxError err;
    double q[4], t[3] = {1.0, 0.0, 0.0}, p[3];
    b[0] = mk("root", 0, 0, 0, -1, 0);
    b[1] = mk("center", 0, 5, 0, 0, 0);
    b[2] = mk("tip", 0, 6, 0, 1, 0);
    m = model_of(b, 3, NULL, 0, NULL, 0);
    rv_skel_init(&s, &m, &err);
    rot_about(q, 0, 1, 0, 90.0);
    rv_skel_set_bone(&s, 0, kZero3, q); /* root turned 90 deg about Y */
    rv_skel_set_bone(&s, 1, t, kIdQ);   /* center moved +1 along its parent's X */
    rv_skel_evaluate(&s);
    rv_skel_world_position(&s, 2, p);
    check(near3(p, 0.0, 6.0, -1.0, 1e-12),
          "a bone's translation is in its parent's axes: root turned 90 deg about Y, centre +X -> world (%.3f, %.3f, %.3f), "
          "expected (0, 6, -1)",
          p[0], p[1], p[2]);
    rv_skel_free(&s);
}

static void test_fixed_axis(void) {
    PmxBone b[3];
    PmxModel m;
    RvSkel s;
    PmxError err;
    double q[4], lq[4], swing, expect;
    b[0] = mk("root", 0, 0, 0, -1, 0);
    b[1] = mk("twist", 0, 0, 0, 0, 0);
    b[1].flags |= PMX_BONE_FIXED_AXIS;
    b[1].fixed_axis[0] = 2.0f; /* not unit on purpose */
    b[2] = mk("tip", 0, 1, 0, 1, 0);
    m = model_of(b, 3, NULL, 0, NULL, 0);
    rv_skel_init(&s, &m, &err);
    rot_about(q, 0.6, 0.8, 0.0, 40.0);
    rv_skel_set_bone(&s, 1, kZero3, q);
    rv_skel_evaluate(&s);
    rv_skel_local_rotation(&s, 1, lq);
    expect = 2.0 * atan2(0.6 * sin(20.0 * DEG), cos(20.0 * DEG)) / DEG;
    check(near_d(twist_deg(lq, 1, 0, 0, &swing), expect, 1e-9) && swing < 1e-9,
          "fixed axis X: a 40 deg turn about (0.6, 0.8, 0) keeps only its twist about X: %.6f deg (expected %.6f), "
          "off-axis part %.2g deg",
          twist_deg(lq, 1, 0, 0, NULL), expect, swing);
    rot_about(q, 1, 0, 0, -33.0);
    rv_skel_set_bone(&s, 1, kZero3, q);
    rv_skel_evaluate(&s);
    rv_skel_local_rotation(&s, 1, lq);
    check(near_d(twist_deg(lq, 1, 0, 0, NULL), -33.0, 1e-9), "fixed axis X: a turn about the axis itself passes unchanged (%.6f deg)",
          twist_deg(lq, 1, 0, 0, NULL));
    rv_skel_free(&s);
}

/* the leg rig used by the IK, layer-order and IK-off tests:
   0 root, 1 hip (0,2,0), 2 knee (0,1,0), 3 ankle (0,0,0),
   4 D in layer 2 (low index), 5 D in layer 0, 6 D in layer 1 before the IK bone,
   7 IK bone (layer 1) on the ankle, 8 D in layer 1 after the IK bone. Every D inherits the knee. */
typedef struct LegRig {
    PmxBone bones[9];
    PmxIkLink links[2];
    PmxModel model;
} LegRig;

static void leg_rig(LegRig *r, float knee_lo) {
    int i;
    r->bones[0] = mk("root", 0, 0, 0, -1, 0);
    r->bones[1] = mk("hip", 0, 2, 0, 0, 0);
    r->bones[2] = mk("knee", 0, 1, 0, 1, 0);
    r->bones[3] = mk("ankle", 0, 0, 0, 2, 0);
    r->bones[4] = mk("D_L2", 0, 1, 0, 0, 2);
    r->bones[5] = mk("D_L0", 0, 1, 0, 0, 0);
    r->bones[6] = mk("D_L1_before", 0, 1, 0, 0, 1);
    r->bones[7] = mk("IK", 0, 0, 0, 0, 1);
    r->bones[8] = mk("D_L1_after", 0, 1, 0, 0, 1);
    for (i = 4; i <= 8; i++)
        if (i != 7) inherit(&r->bones[i], 2, 1.0f, PMX_BONE_INHERIT_ROTATION);
    memset(r->links, 0, sizeof r->links);
    r->links[0].bone = 2;
    r->links[0].has_limits = 1;
    r->links[0].limit_min[0] = knee_lo;
    r->links[0].limit_max[0] = -0.00872665f; /* -0.5 deg, as in Robin's knees */
    r->links[1].bone = 1;
    r->bones[7].flags |= PMX_BONE_IK;
    r->bones[7].ik.target = 3;
    r->bones[7].ik.loop_count = 40;
    r->bones[7].ik.limit_angle = 2.0f;
    r->bones[7].ik.link_count = 2;
    r->bones[7].ik.links = r->links;
    r->model = model_of(r->bones, 9, NULL, 0, NULL, 0);
}

static void test_ik_and_order(void) {
    LegRig r;
    RvSkel s;
    PmxError err;
    double goal[3] = {0.0, 2.0 - sqrt(2.0), 0.0}, lq[4], p[3], sw, knee, hip;
    const RvIkChain *c;
    int i;
    leg_rig(&r, (float)-PI_D);
    if (rv_skel_init(&s, &r.model, &err) != 0) {
        check(0, "init: %s", err.message);
        return;
    }
    c = &s.ik[0];
    check(s.order[0] == 0 && s.rank[5] < s.rank[7] && s.rank[6] < s.rank[7] && s.rank[8] > s.rank[7] && s.rank[4] > s.rank[8],
          "deform order: layer first, then index (layer-2 bone 4 after the layer-1 bones 6, 7, 8; layer-0 bone 5 first)");
    /* at rest the effector is on its goal: nothing moves */
    rv_skel_evaluate(&s);
    rv_skel_local_rotation(&s, 2, lq);
    check(lq[0] == 0.0 && lq[1] == 0.0 && lq[2] == 0.0 && lq[3] == 1.0 && c->iterations == 0,
          "IK on, goal on the effector at rest: the solver leaves the chain at rest (knee rotation exactly identity, %d loops)",
          c->iterations);
    /* reachable goal straight below the hip at distance sqrt(2): knee -90, hip +45 about X */
    rv_skel_set_bone(&s, 7, goal, kIdQ);
    rv_skel_evaluate(&s);
    rv_skel_world_position(&s, 3, p);
    rv_skel_local_rotation(&s, 2, lq);
    knee = twist_deg(lq, 1, 0, 0, &sw);
    rv_skel_local_rotation(&s, 1, lq);
    hip = twist_deg(lq, 1, 0, 0, NULL);
    check(c->distance < 2e-4 && near_d(knee, -90.0, 0.05) && near_d(hip, 45.0, 0.05) && sw < 1e-9,
          "IK reaches a reachable goal: distance %.2g after %d loops; knee %.4f deg about X (expected -90, off-axis %.1g), "
          "hip %.4f deg (expected +45: the knee bends forward, toward -Z)",
          c->distance, c->iterations, knee, sw, hip);
    {
        double q5[4], q6[4], q8[4], q4[4], qk[4];
        rv_skel_local_rotation(&s, 2, qk);
        rv_skel_local_rotation(&s, 4, q4);
        rv_skel_local_rotation(&s, 5, q5);
        rv_skel_local_rotation(&s, 6, q6);
        rv_skel_local_rotation(&s, 8, q8);
        check(q5[3] == 1.0 && q6[3] == 1.0, "layer order: bones visited before the IK bone (layer 0; layer 1 with a lower index) "
                                            "inherit the knee's pre-IK rotation (identity)");
        check(near_d(twist_deg(q8, 1, 0, 0, NULL), knee, 1e-9) && near_d(twist_deg(q4, 1, 0, 0, NULL), knee, 1e-9),
              "layer order: bones visited after the IK bone (layer 1 with a higher index; layer 2 with a lower index) inherit the "
              "solved knee (%.4f, %.4f deg)",
              twist_deg(q8, 1, 0, 0, NULL), twist_deg(q4, 1, 0, 0, NULL));
    }
    /* an off-plane reachable goal */
    goal[0] = 0.3;
    goal[1] = 0.8;
    goal[2] = -0.4;
    rv_skel_set_bone(&s, 7, goal, kIdQ);
    rv_skel_evaluate(&s);
    rv_skel_local_rotation(&s, 2, lq);
    knee = twist_deg(lq, 1, 0, 0, &sw);
    check(c->distance < 2e-4 && knee <= -0.5 + 1e-6 && knee >= -180.0 && sw < 1e-9,
          "IK reaches an off-plane goal (0.3, 0.8, -0.4): distance %.2g after %d loops, knee %.4f deg within [-180, -0.5]",
          c->distance, c->iterations, knee);
    /* IK off: the chain keeps its FK rotations, and D bones read them */
    {
        double qk[4], q8[4];
        rot_about(qk, 1, 0, 0, -30.0);
        rv_skel_set_bone(&s, 2, kZero3, qk);
        rv_skel_set_ik(&s, 7, 0);
        rv_skel_evaluate(&s);
        rv_skel_world_position(&s, 3, p);
        rv_skel_local_rotation(&s, 8, q8);
        check(!c->solved && near3(p, 0.0, 1.0 - cos(30.0 * DEG), 0.5, 1e-12) && near_d(twist_deg(q8, 1, 0, 0, NULL), -30.0, 1e-9),
              "IK switched off: knee keeps its FK -30 deg, ankle at (%.4f, %.4f, %.4f) (expected (0, 0.1340, 0.5)), D bone "
              "inherits -30",
              p[0], p[1], p[2]);
    }
    rv_skel_free(&s);
    /* the knee's limit: a goal that needs -90 deg with the knee limited to [-45, -0.5] */
    leg_rig(&r, (float)(-PI_D / 4.0));
    rv_skel_init(&s, &r.model, &err);
    goal[0] = 0.0;
    goal[1] = 2.0 - sqrt(2.0);
    goal[2] = 0.0;
    rv_skel_set_bone(&s, 7, goal, kIdQ);
    rv_skel_evaluate(&s);
    rv_skel_local_rotation(&s, 2, lq);
    knee = twist_deg(lq, 1, 0, 0, &sw);
    check(near_d(knee, -45.0, 1e-4) && sw < 1e-9 && s.ik[0].distance > 0.1,
          "IK respects a link limit: knee limited to [-45, -0.5] stops at %.6f deg (goal out of reach, distance %.3f)", knee,
          s.ik[0].distance);
    for (i = 0; i < 3; i++) { /* every evaluation lands on the same answer */
        double q2[4];
        rv_skel_evaluate(&s);
        rv_skel_local_rotation(&s, 2, q2);
        if (memcmp(q2, lq, sizeof q2) != 0) knee = 999.0;
    }
    check(knee != 999.0, "IK is deterministic: repeated evaluations give bit-identical rotations");
    rv_skel_free(&s);
}

static void test_euler_limit(void) {
    /* one free-ish link limited on two axes: the result's Euler angles stay inside */
    PmxBone b[4];
    PmxIkLink link;
    PmxModel m;
    RvSkel s;
    PmxError err;
    double goal[3] = {1.0, 1.0, -1.0}, lq[4], e[3];
    b[0] = mk("root", 0, 0, 0, -1, 0);
    b[1] = mk("joint", 0, 1, 0, 0, 0);
    b[2] = mk("end", 0, 0, 0, 1, 0);
    b[3] = mk("IK", 0, 0, 0, 0, 1);
    memset(&link, 0, sizeof link);
    link.bone = 1;
    link.has_limits = 1;
    link.limit_min[0] = (float)(-20.0 * DEG);
    link.limit_max[0] = (float)(20.0 * DEG);
    link.limit_min[2] = (float)(-10.0 * DEG);
    link.limit_max[2] = (float)(10.0 * DEG);
    b[3].flags |= PMX_BONE_IK;
    b[3].ik.target = 2;
    b[3].ik.loop_count = 20;
    b[3].ik.limit_angle = 1.0f;
    b[3].ik.link_count = 1;
    b[3].ik.links = &link;
    m = model_of(b, 4, NULL, 0, NULL, 0);
    rv_skel_init(&s, &m, &err);
    rv_skel_set_bone(&s, 3, goal, kIdQ);
    rv_skel_evaluate(&s);
    rv_skel_local_rotation(&s, 1, lq);
    rv_q_to_euler_xyz(e, lq);
    check(e[0] >= -20.0 * DEG - 1e-9 && e[0] <= 20.0 * DEG + 1e-9 && fabs(e[1]) < 1e-9 && e[2] >= -10.0 * DEG - 1e-9 &&
              e[2] <= 10.0 * DEG + 1e-9 && (fabs(e[0]) > 19.0 * DEG || fabs(e[2]) > 9.0 * DEG),
          "IK with Euler limits X [-20, 20], Y [0, 0], Z [-10, 10]: link ends at X %.3f Y %.3f Z %.3f deg", e[0] / DEG, e[1] / DEG,
          e[2] / DEG);
    rv_skel_free(&s);
}

static PmxVertex vtx(float x, float y, float z, float nx, float ny, float nz, int deform, int b0, int b1, int b2, int b3,
                     float w0, float w1, float w2, float w3) {
    PmxVertex v;
    memset(&v, 0, sizeof v);
    v.position[0] = x;
    v.position[1] = y;
    v.position[2] = z;
    v.normal[0] = nx;
    v.normal[1] = ny;
    v.normal[2] = nz;
    v.deform = (uint8_t)deform;
    v.bone[0] = b0;
    v.bone[1] = b1;
    v.bone[2] = b2;
    v.bone[3] = b3;
    v.weight[0] = w0;
    v.weight[1] = w1;
    v.weight[2] = w2;
    v.weight[3] = w3;
    v.edge_scale = 1.0f;
    return v;
}

static void test_skinning_and_morphs(void) {
    PmxBone b[3];
    PmxVertex v[6];
    PmxVertexMorphOffset o0[2] = {{0, {1.0f, 0.0f, 0.0f}}, {4, {0.0f, 2.0f, 0.0f}}}, o1[1] = {{4, {0.0f, 0.0f, 4.0f}}};
    PmxMorph mo[2];
    PmxModel m;
    RvSkel s;
    RvSkin k;
    PmxError err;
    float pos[18], nrm[18];
    double q[4], t[3] = {0.0, 1.0, 0.0};
    int i, exact = 1;
    b[0] = mk("root", 0, 0, 0, -1, 0);
    b[1] = mk("A", 0, 0, 0, 0, 0);
    b[2] = mk("B", 1, 0, 0, 0, 0);
    v[0] = vtx(2, 0, 0, 0, 1, 0, PMX_DEFORM_BDEF1, 1, 0, 0, 0, 0, 0, 0, 0);
    v[1] = vtx(2, 0, 0, 0, 1, 0, PMX_DEFORM_BDEF1, 2, 0, 0, 0, 0, 0, 0, 0);
    v[2] = vtx(2, 0, 0, 0, 1, 0, PMX_DEFORM_BDEF2, 1, 2, 0, 0, 0.25f, 0, 0, 0);
    v[3] = vtx(2, 0, 0, 0, 1, 0, PMX_DEFORM_BDEF4, 1, 2, 0, 1, 0.1f, 0.2f, 0.3f, 0.4f);
    v[4] = vtx(0, 5, 0, 0, 0, -1, PMX_DEFORM_BDEF1, 0, 0, 0, 0, 0, 0, 0, 0);
    v[5] = vtx(2, 0, 0, 0, 1, 0, PMX_DEFORM_BDEF2, 1, 2, 0, 0, 0.5f, 0, 0, 0);
    memset(mo, 0, sizeof mo);
    mo[0].name = "m0";
    mo[0].type = PMX_MORPH_VERTEX;
    mo[0].offset_count = 2;
    mo[0].vertex_offsets = o0;
    mo[1].name = "m1";
    mo[1].type = PMX_MORPH_VERTEX;
    mo[1].offset_count = 1;
    mo[1].vertex_offsets = o1;
    m = model_of(b, 3, v, 6, mo, 2);
    if (rv_skel_init(&s, &m, &err) != 0 || rv_skin_init(&k, &m, &err) != 0) {
        check(0, "init: %s", err.message);
        return;
    }
    rv_skel_evaluate(&s);
    rv_skin_apply(&k, &s, pos, nrm);
    for (i = 0; i < 6; i++)
        if (memcmp(pos + 3 * i, v[i].position, 12) != 0 || memcmp(nrm + 3 * i, v[i].normal, 12) != 0) exact = 0;
    check(exact, "synthetic rig at rest: every vertex and normal bit-identical to the stored one");
    /* A moved +1 in Y; B turned 90 deg about Z around its origin (1,0,0); vertex (2,0,0) */
    rv_skel_set_bone(&s, 1, t, kIdQ);
    rot_about(q, 0, 0, 1, 90.0);
    rv_skel_set_bone(&s, 2, kZero3, q);
    rv_skel_evaluate(&s);
    rv_skin_apply(&k, &s, pos, nrm);
    check(nearf3(pos, 2, 1, 0, 1e-6), "BDEF1 on A (moved +Y): (%.6f, %.6f, %.6f), expected (2, 1, 0)", pos[0], pos[1], pos[2]);
    check(nearf3(pos + 3, 1, 1, 0, 1e-6) && nearf3(nrm + 3, -1, 0, 0, 1e-6),
          "BDEF1 on B (90 deg about Z at (1,0,0)): (%.6f, %.6f, %.6f), expected (1, 1, 0); normal (%.4f, %.4f, %.4f), expected (-1, 0, 0)",
          pos[3], pos[4], pos[5], nrm[3], nrm[4], nrm[5]);
    check(nearf3(pos + 6, 1.25, 1, 0, 1e-6), "BDEF2 0.25 A + 0.75 B: (%.6f, %.6f, %.6f), expected (1.25, 1, 0)", pos[6], pos[7],
          pos[8]);
    check(nearf3(pos + 9, 1.8, 0.7, 0, 1e-6),
          "BDEF4 0.1 A + 0.2 B + 0.3 root + 0.4 A: (%.6f, %.6f, %.6f), expected (1.8, 0.7, 0)", pos[9], pos[10], pos[11]);
    check(nearf3(nrm + 15, -sqrt(0.5), sqrt(0.5), 0, 1e-6),
          "blended normal (0.5 A + 0.5 B) rescaled to unit length: (%.6f, %.6f, %.6f), expected (-0.707107, 0.707107, 0)", nrm[15],
          nrm[16], nrm[17]);
    rv_skin_set_morph(&k, 0, 0.5f);
    rv_skin_set_morph(&k, 1, 0.25f);
    rv_skel_reset_pose(&s);
    rv_skel_evaluate(&s);
    rv_skin_apply(&k, &s, pos, nrm);
    check(nearf3(pos, 2.5, 0, 0, 1e-7) && nearf3(pos + 12, 0, 6, 1, 1e-7) && nearf3(pos + 3, 2, 0, 0, 0),
          "morphs: 0.5 x (1,0,0) on vertex 0 -> (%.3f, %.3f, %.3f); 0.5 x (0,2,0) + 0.25 x (0,0,4) on vertex 4 -> "
          "(%.3f, %.3f, %.3f); untouched vertex unchanged",
          pos[0], pos[1], pos[2], pos[12], pos[13], pos[14]);
    rv_skin_set_morph(&k, 0, 0.0f);
    rv_skin_set_morph(&k, 1, 0.0f);
    rv_skin_apply(&k, &s, pos, nrm);
    check(memcmp(pos, v[0].position, 12) == 0 && memcmp(pos + 12, v[4].position, 12) == 0,
          "morph weights back to 0: vertices return exactly to rest (no residue between calls)");
    /* morph then skin: morphs are applied in model space before the bones move */
    rv_skin_set_morph(&k, 0, 1.0f);
    rv_skel_set_bone(&s, 1, t, kIdQ);
    rv_skel_evaluate(&s);
    rv_skin_apply(&k, &s, pos, nrm);
    check(nearf3(pos, 3, 1, 0, 1e-6), "morph then skinning: vertex 0 morphed to (3,0,0), then A's +Y: (%.3f, %.3f, %.3f)", pos[0],
          pos[1], pos[2]);
    rv_skin_free(&k);
    rv_skel_free(&s);
}

static void test_attach_and_seam(void) {
    PmxBone pb[3], cb[3], sb[6];
    PmxModel pm, cm, sm;
    RvSkel ps, cs, ss;
    RvXform off, w;
    PmxError err;
    double q[4], t[3] = {1.0, 2.0, 3.0}, p[3], e[3];
    /* attachment: child model's bone 1 (rest (5,1,0)) attached to the parent model's bone 1 (rest (0,1,0)) */
    pb[0] = mk("root", 0, 0, 0, -1, 0);
    pb[1] = mk("hand", 0, 1, 0, 0, 0);
    pb[2] = mk("x", 0, 2, 0, 1, 0);
    cb[0] = mk("root", 0, 0, 0, -1, 0);
    cb[1] = mk("grip", 5, 1, 0, 0, 0);
    cb[2] = mk("tip", 5, 3, 0, 1, 0);
    pm = model_of(pb, 3, NULL, 0, NULL, 0);
    cm = model_of(cb, 3, NULL, 0, NULL, 0);
    rv_skel_init(&ps, &pm, &err);
    rv_skel_init(&cs, &cm, &err);
    rv_skel_attach(&cs, 1, &ps, 1, NULL, &err);
    rv_skel_evaluate(&ps);
    rv_skel_evaluate(&cs);
    rv_skel_world_position(&cs, 2, p);
    check(p[0] == 5.0 && p[1] == 3.0 && p[2] == 0.0, "attachment with the rest-keeping offset: at rest the child stays where its model puts it");
    rot_about(q, 0, 0, 1, 90.0);
    rv_skel_set_bone(&ps, 1, t, q);
    rv_skel_evaluate(&ps);
    rv_skel_evaluate(&cs);
    rv_skel_world_position(&cs, 2, p);
    /* hand at (1,3,3) turned 90 about Z; tip offset from hand (5,2,0) -> (-2,5,0) */
    check(near3(p, -1.0, 8.0, 3.0, 1e-12), "attached bone follows the other model's bone: tip at (%.3f, %.3f, %.3f), expected (-1, 8, 3)",
          p[0], p[1], p[2]);
    rv_xf_identity(&off);
    off.t[0] = 0.5;
    rv_skel_attach(&cs, 1, &ps, 1, &off, &err);
    rv_skel_evaluate(&cs);
    rv_skel_world_position(&cs, 1, p);
    check(near3(p, 1.0, 3.5, 3.0, 1e-12), "attachment with an explicit offset (0.5,0,0) in the hand's axes: grip at (%.3f, %.3f, %.3f)",
          p[0], p[1], p[2]);
    rv_skel_free(&cs);
    rv_skel_free(&ps);
    /* physics seam: root -> A -> B -> C, D sibling of A, E after physics (child of A) */
    sb[0] = mk("root", 0, 0, 0, -1, 0);
    sb[1] = mk("A", 0, 1, 0, 0, 0);
    sb[2] = mk("B", 0, 2, 0, 1, 0);
    sb[3] = mk("C", 0, 3, 0, 2, 0);
    sb[4] = mk("D", 1, 1, 0, 0, 0);
    sb[5] = mk("E", 1, 2, 0, 1, 0);
    sb[5].flags |= PMX_BONE_AFTER_PHYSICS;
    sm = model_of(sb, 6, NULL, 0, NULL, 0);
    rv_skel_init(&ss, &sm, &err);
    rv_skel_begin(&ss);
    w = *rv_skel_world(&ss, 1);
    rot_about(q, 1, 0, 0, 90.0);
    rv_q_to_mat(w.r, q);
    w.t[0] += 0.25;
    rv_skel_override_world(&ss, 1, &w);
    rv_skel_finish(&ss);
    rv_skel_world_position(&ss, 3, p);
    rv_skel_world_position(&ss, 5, e);
    check(near3(p, 0.25, 1.0, 2.0, 1e-12) && near3(e, 1.25, 1.0, 1.0, 1e-12),
          "physics seam: A's world replaced (turned 90 about X, moved +0.25 X); its descendants continue from it: C at "
          "(%.3f, %.3f, %.3f), after-physics E at (%.3f, %.3f, %.3f)",
          p[0], p[1], p[2], e[0], e[1], e[2]);
    rv_skel_world_position(&ss, 4, p);
    check(p[0] == 1.0 && p[1] == 1.0 && p[2] == 0.0 && near_d(ss.skin[1].t[0], 0.25, 1e-12),
          "physics seam: a bone outside the overridden subtree is untouched; the overridden bone's skinning transform uses the "
          "override");
    rv_skel_evaluate(&ss);
    rv_skel_world_position(&ss, 3, p);
    check(p[0] == 0.0 && p[1] == 3.0 && p[2] == 0.0, "physics seam: an override lasts one evaluation");
    rv_skel_free(&ss);
}

static void test_posefile(void) {
    const char *good = "\xEF\xBB\xBF# comment\r\n\r\nbone\tA\t1\t2\t3\t0\t0\t0\t2\r\nmorph\tm\t0.5\nik\tIK\t0\n";
    const char *bad[4] = {"bone\tA\t1\t2\t3\t0\t0\t0\n", "morph\tm\tx\n", "pose\tA\t1\n", "ik\tIK\t2\n"};
    const char *why[4] = {"9 fields", "not a number", "unknown line kind", "0 or 1"};
    RvPoseFile pf;
    PmxError err;
    int i;
    check(rv_posefile_parse(good, strlen(good), &pf, &err) == 0 && pf.count == 3 && pf.entries[0].kind == RV_POSE_BONE &&
              strcmp(pf.entries[0].name, "A") == 0 && pf.entries[0].t[2] == 3.0 && pf.entries[0].q[3] == 2.0 &&
              pf.entries[1].weight == 0.5 && pf.entries[2].on == 0 && pf.entries[2].line == 5,
          "pose file: BOM, comments, empty lines and CRLF accepted; bone, morph and ik lines read");
    rv_posefile_free(&pf);
    for (i = 0; i < 4; i++) {
        int rc = rv_posefile_parse(bad[i], strlen(bad[i]), &pf, &err);
        check(rc != 0 && strstr(err.message, "line 1") && strstr(err.message, why[i]), "pose file refuses a bad line: %s", err.message);
    }
}

/* ------------------------------------------------------------------ the real models */

static const char *g_pose_dir = "../robin_oracle/poses";
static const char *const kPoses[7] = {"p0_rest", "p1_upper_fk", "p2_legs_fk", "p3_legs_ik", "p4_root_move", "p5_morphs", "p6_combo"};

static int load_pose(RvRig *rig, int i, PmxError *err) {
    char path[1024];
    RvPoseFile pf;
    int rc;
    snprintf(path, sizeof path, "%s/%s.pose.txt", g_pose_dir, kPoses[i]);
    rv_rig_reset_pose(rig);
    if (rv_posefile_load(path, &pf, err) != 0) return -1;
    rc = rv_rig_apply_posefile(rig, &pf, -1, NULL, err);
    rv_posefile_free(&pf);
    return rc;
}

static int bone_of(const RvRigModel *rm, const char *name) {
    return rv_skel_find_bone(&rm->skel, name);
}

static double rot_diff_deg(const RvXform *a, const RvXform *b) {
    double qa[4], qb[4], d;
    rv_q_from_mat(qa, a->r);
    rv_q_from_mat(qb, b->r);
    d = fabs(qa[0] * qb[0] + qa[1] * qb[1] + qa[2] * qb[2] + qa[3] * qb[3]);
    if (d > 1.0) d = 1.0;
    return 2.0 * acos(d) / DEG;
}

#define N_LKNEE "\345\267\246\343\201\262\343\201\226"
#define N_RKNEE "\345\217\263\343\201\262\343\201\226"
#define N_UPPER1 "\344\270\212\345\215\212\350\272\253\061"
#define N_LTWIST "\345\267\246\350\205\225\346\215\251"
#define N_LTWIST2 "\345\267\246\350\205\225\346\215\251\062"

static void test_real(void) {
    RvScene scene;
    RvRig rig;
    PmxError err;
    float *pos[RV_MAX_MODELS] = {0}, *nrm[RV_MAX_MODELS] = {0};
    int i, k, body, wings, mic;
    if (rv_scene_init(&scene, &robin_catalog, &err) != 0 || rv_rig_init_scene(&rig, &scene, &err) != 0) {
        check(0, "scene/rig: %s", err.message);
        return;
    }
    body = rig.main_model;
    wings = rv_rig_find_model(&rig, "wings");
    mic = rv_rig_find_model(&rig, "microphone");
    for (i = 0; i < rig.model_count; i++) {
        pos[i] = (float *)malloc(sizeof(float) * 3 * (size_t)rig.models[i].model->vertex_count);
        nrm[i] = (float *)malloc(sizeof(float) * 3 * (size_t)rig.models[i].model->vertex_count);
    }
    printf("\n-- the real models\n");
    for (i = 0; i < rig.model_count; i++) {
        const RvSkel *s = &rig.models[i].skel;
        int zero = 0, v;
        for (v = 0; v < rig.models[i].skin.vertex_count; v++)
            if (rig.models[i].skin.influences[v] == 0) zero++;
        printf("     %s: %d bones (%d before physics), %d IK chains, %d bones whose parent comes later in deform order, "
               "%d attached bones, %d vertices with no weighted bone\n",
               rig.models[i].symbol, s->bone_count, s->order_before, s->ik_count, s->out_of_order, s->attach_count, zero);
    }
    /* shared bones of the wings: do their rest positions agree with the body's? */
    {
        const RvSkel *ws = &rig.models[wings].skel, *bs = &rig.models[body].skel;
        int b, same = 0, differ = 0;
        for (b = 0; b < ws->bone_count; b++) {
            int j;
            if (!ws->attach[b].parent) continue;
            j = ws->attach[b].parent_bone;
            if (memcmp(ws->model->bones[b].position, bs->model->bones[j].position, 12) == 0) {
                same++;
            } else {
                differ++;
                printf("     wings bone %d %s rest (%.5f, %.5f, %.5f) differs from body bone %d (%.5f, %.5f, %.5f) by (%.5f, %.5f, %.5f); "
                       "wings parent %s, body parent %s\n",
                       b, ws->model->bones[b].name, ws->rest[b][0], ws->rest[b][1], ws->rest[b][2], j, bs->rest[j][0], bs->rest[j][1],
                       bs->rest[j][2], ws->rest[b][0] - bs->rest[j][0], ws->rest[b][1] - bs->rest[j][1], ws->rest[b][2] - bs->rest[j][2],
                       ws->model->bones[b].parent >= 0 ? ws->model->bones[ws->model->bones[b].parent].name : "-",
                       bs->model->bones[j].parent >= 0 ? bs->model->bones[bs->model->bones[j].parent].name : "-");
            }
        }
        check(same + differ == 6, "wings follow the body through %d shared bones: %d with the same rest position, %d different "
                                  "(attached with rest-keeping offsets, so they stay on her back either way)",
              same + differ, same, differ);
    }
    /* rest: exact */
    rv_rig_reset_pose(&rig);
    rv_rig_evaluate(&rig, NULL, NULL);
    for (i = 0; i < rig.model_count; i++) {
        const PmxModel *m = rig.models[i].model;
        const RvSkel *s = &rig.models[i].skel;
        double maxd = 0.0, maxn = 0.0;
        int v, b, bad_bits = 0, bone_exact = 1;
        rv_rig_skin(&rig, i, pos[i], nrm[i]);
        for (v = 0; v < m->vertex_count; v++) {
            for (k = 0; k < 3; k++) {
                double d = fabs((double)pos[i][3 * v + k] - m->vertices[v].position[k]);
                double dn = fabs((double)nrm[i][3 * v + k] - m->vertices[v].normal[k]);
                if (d > maxd) maxd = d;
                if (dn > maxn) maxn = dn;
            }
            if (memcmp(pos[i] + 3 * v, m->vertices[v].position, 12) != 0 || memcmp(nrm[i] + 3 * v, m->vertices[v].normal, 12) != 0)
                bad_bits++;
        }
        for (b = 0; b < s->bone_count; b++)
            for (k = 0; k < 3; k++)
                if (s->world[b].t[k] != (double)m->bones[b].position[k]) bone_exact = 0;
        check(bad_bits == 0 && maxd == 0.0 && bone_exact,
              "rest pose, %s: max |vertex - stored| = %g, max |normal - stored| = %g, %d vertices not bit-identical; every bone "
              "at its stored position: %s",
              rig.models[i].symbol, maxd, maxn, bad_bits, bone_exact ? "yes" : "NO");
    }
    /* the seven poses */
    for (i = 0; i < 7; i++) {
        int rc = load_pose(&rig, i, &err);
        check(rc == 0, "pose %s loads and applies%s%s", kPoses[i], rc ? ": " : "", rc ? err.message : "");
    }
    /* IK report */
    printf("\n-- IK report (distance = |effector - IK bone| after solving; knee = its local rotation about X)\n");
    for (i = 0; i < 7; i++) {
        const RvRigModel *bm = &rig.models[body];
        int kn[2], j, ok = 1;
        if (load_pose(&rig, i, &err) != 0) continue;
        rv_rig_evaluate(&rig, NULL, NULL);
        kn[0] = bone_of(bm, N_LKNEE);
        kn[1] = bone_of(bm, N_RKNEE);
        printf("   %s\n", kPoses[i]);
        for (j = 0; j < bm->skel.ik_count; j++) {
            const RvIkChain *c = &bm->skel.ik[j];
            printf("     %-14s -> %-10s %s  loops %2d  distance %.3e\n", bm->model->bones[c->bone].name, bm->model->bones[c->target].name,
                   c->solved ? "on " : "off", c->iterations, c->distance);
        }
        for (j = 0; j < 2; j++) {
            double q[4], sw, a, lo = 0.0, hi = 0.0;
            int c2, l2;
            for (c2 = 0; c2 < bm->skel.ik_count; c2++) /* the knee's limits as its IK link stores them */
                for (l2 = 0; l2 < bm->skel.ik[c2].link_count; l2++)
                    if (bm->skel.ik[c2].links[l2].bone == kn[j]) {
                        lo = bm->skel.ik[c2].links[l2].lo[0] / DEG;
                        hi = bm->skel.ik[c2].links[l2].hi[0] / DEG;
                        if (lo > hi) {
                            double tmp = lo;
                            lo = hi;
                            hi = tmp;
                        }
                    }
            rv_skel_local_rotation(&bm->skel, kn[j], q);
            a = twist_deg(q, 1, 0, 0, &sw);
            printf("     %-14s local rotation %9.4f deg about X, off-axis part %.2g deg, limits [%.1f, %.1f]%s\n",
                   bm->model->bones[kn[j]].name, a, sw, lo, hi,
                   bm->skel.ik_solved[kn[j]] ? "" : " (not moved by IK)");
            if (bm->skel.ik_solved[kn[j]] && (a < lo - 1e-6 || a > hi + 1e-6 || sw > 1e-6)) ok = 0;
        }
        if (i == 3 || i == 6) {
            int c0 = bm->skel.ik[0].distance < 1e-3 && bm->skel.ik[2].distance < 1e-3;
            check(ok && c0, "%s: both leg IK chains reach their goals (%.2e, %.2e) and both knees stay inside their limits, "
                            "turning about X only",
                  kPoses[i], bm->skel.ik[0].distance, bm->skel.ik[2].distance);
        } else if (i == 0 || i == 1 || i == 5) {
            check(bm->skel.ik[0].iterations == 0 && bm->skel.ik[2].iterations == 0 && bm->skel.ik[0].distance == 0.0,
                  "%s: the legs are on their IK goals already, so IK leaves them at rest", kPoses[i]);
        }
    }
    /* structure: D bones equal their sources; twist helpers spread the twist */
    {
        static const char *const pairs[6][2] = {
            {"\345\267\246\350\266\263\104", "\345\267\246\350\266\263"},
            {"\345\267\246\343\201\262\343\201\226\104", "\345\267\246\343\201\262\343\201\226"},
            {"\345\267\246\350\266\263\351\246\226\104", "\345\267\246\350\266\263\351\246\226"},
            {"\345\217\263\350\266\263\104", "\345\217\263\350\266\263"},
            {"\345\217\263\343\201\262\343\201\226\104", "\345\217\263\343\201\262\343\201\226"},
            {"\345\217\263\350\266\263\351\246\226\104", "\345\217\263\350\266\263\351\246\226"}};
        int pi_list[3] = {2, 3, 6}, n;
        for (n = 0; n < 3; n++) {
            const RvRigModel *bm = &rig.models[body];
            double worst = 0.0;
            load_pose(&rig, pi_list[n], &err);
            rv_rig_evaluate(&rig, NULL, NULL);
            for (k = 0; k < 6; k++) {
                int d = bone_of(bm, pairs[k][0]), s = bone_of(bm, pairs[k][1]);
                double r = rot_diff_deg(&bm->skel.world[d], &bm->skel.world[s]);
                if (r > worst) worst = r;
            }
            check(worst < 1e-6, "%s: each leg D bone (inherits its leg bone at weight 1, same parent) has its leg bone's world "
                                "rotation, worst difference %.2g deg",
                  kPoses[pi_list[n]], worst);
        }
        load_pose(&rig, 1, &err);
        rv_rig_evaluate(&rig, NULL, NULL);
        {
            const RvRigModel *bm = &rig.models[body];
            double qa[4], qb[4], fa[3], a, b2;
            int tb = bone_of(bm, N_LTWIST), t2 = bone_of(bm, N_LTWIST2), kk;
            for (kk = 0; kk < 3; kk++) fa[kk] = bm->model->bones[tb].fixed_axis[kk];
            {
                double l = rv_d3_length(fa);
                fa[0] /= l;
                fa[1] /= l;
                fa[2] /= l;
            }
            rv_skel_local_rotation(&bm->skel, tb, qa);
            rv_skel_local_rotation(&bm->skel, t2, qb);
            a = rv_q_twist_angle(qa, fa) / DEG;
            b2 = rv_q_twist_angle(qb, fa) / DEG;
            check(near_d(b2, 0.5 * a, 1e-6), "p1_upper_fk: arm twist %.4f deg about its fixed axis; twist helper 2 (weight 0.5) "
                                            "turns %.4f deg about the same axis",
                  a, b2);
        }
    }
    /* the wings follow; the microphone stands free */
    for (k = 0; k < 4; k++) {
        static const int follow_poses[4] = {1, 3, 4, 6};
        const RvRigModel *wm = &rig.models[wings], *bm = &rig.models[body];
        int u = bone_of(bm, N_UPPER1), v, bad = 0, j;
        double maxd = 0.0;
        i = follow_poses[k];
        load_pose(&rig, i, &err);
        rv_rig_evaluate(&rig, NULL, NULL);
        rv_rig_skin(&rig, wings, pos[wings], nrm[wings]);
        rv_rig_skin(&rig, mic, pos[mic], nrm[mic]);
        for (v = 0; v < wm->model->vertex_count; v++) {
            double p[3], r[3];
            for (j = 0; j < 3; j++) p[j] = wm->model->vertices[v].position[j];
            rv_xf_apply(r, &bm->skel.skin[u], p);
            for (j = 0; j < 3; j++)
                if (fabs(r[j] - pos[wings][3 * v + j]) > maxd) maxd = fabs(r[j] - pos[wings][3 * v + j]);
        }
        for (v = 0; v < rig.models[mic].model->vertex_count; v++)
            if (memcmp(pos[mic] + 3 * v, rig.models[mic].model->vertices[v].position, 12) != 0) bad++;
        check(maxd < 1e-5, "%s: every wing vertex moves rigidly with the body's upper body 1 (max deviation %.2g)", kPoses[i], maxd);
        check(bad == 0, "%s: the microphone stays where it stands (free-standing; %d vertices moved)", kPoses[i], bad);
    }
    /* timing */
    {
        double t0, t_eval = 0.0, t_skin = 0.0, best = DBL_MAX, worst = 0.0;
        int n = 300, it;
        load_pose(&rig, 6, &err);
        for (it = 0; it < 10; it++) { /* warm up */
            rv_rig_evaluate(&rig, NULL, NULL);
            for (i = 0; i < rig.model_count; i++) rv_rig_skin(&rig, i, pos[i], nrm[i]);
        }
        for (it = 0; it < n; it++) {
            double a, b, c;
            for (i = 0; i < rig.model_count; i++) rig.models[i].skel.stage = 0;
            t0 = pmx_fs_seconds();
            rv_rig_evaluate(&rig, NULL, NULL);
            a = pmx_fs_seconds();
            for (i = 0; i < rig.model_count; i++) rv_rig_skin(&rig, i, pos[i], nrm[i]);
            b = pmx_fs_seconds();
            t_eval += a - t0;
            t_skin += b - a;
            c = (b - t0) * 1000.0;
            if (c < best) best = c;
            if (c > worst) worst = c;
        }
        printf("\n-- timing, pose p6_combo (IK on), one thread, %d runs: skeletons (3 models, %d bones) %.3f ms + morphs and skinning "
               "(%d vertices) %.3f ms = %.3f ms per evaluation (best %.3f, worst %.3f)\n",
               n, rig.models[0].skel.bone_count + rig.models[1].skel.bone_count + rig.models[2].skel.bone_count,
               t_eval * 1000.0 / n, rig.models[0].model->vertex_count + rig.models[1].model->vertex_count + rig.models[2].model->vertex_count,
               t_skin * 1000.0 / n, (t_eval + t_skin) * 1000.0 / n, best, worst);
        check((t_eval + t_skin) * 1000.0 / n < 2.0, "a full evaluation plus skinning of all three models takes %.3f ms (< 2 ms)",
              (t_eval + t_skin) * 1000.0 / n);
    }
    for (i = 0; i < rig.model_count; i++) {
        free(pos[i]);
        free(nrm[i]);
    }
    rv_rig_free(&rig);
    rv_scene_free(&scene);
}

static int posetest_main(int argc, char **argv) {
    int i;
    for (i = 1; i + 1 < argc; i++)
        if (strcmp(argv[i], "--poses") == 0) g_pose_dir = argv[++i];
    printf("-- synthetic rigs (answers computed by hand)\n");
    test_inherit_weights();
    test_inherit_chain_and_translation();
    test_parent_frame_translation();
    test_fixed_axis();
    test_ik_and_order();
    test_euler_limit();
    test_skinning_and_morphs();
    test_attach_and_seam();
    test_posefile();
    test_real();
    printf("\nposetest: %d passed, %d failed: %s\n", g_pass, g_fail, g_fail ? "FAILED" : "all passed");
    return g_fail ? 1 : 0;
}

PMX_DEFINE_UTF8_MAIN(posetest_main)
