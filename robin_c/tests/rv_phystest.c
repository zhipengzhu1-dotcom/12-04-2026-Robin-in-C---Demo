/*
 * rv_phystest - headless checks of the physics (core\rv_phys*, rv_physrig, rv_motion). Links no
 * window or GL library.
 *
 *   rv_phystest [--stage a|b] [--motions DIR] [--rig quick|full|none]
 *
 * Stage (a): bodies, joints, solver and bone synchronisation with collision detection switched
 * off: known answers (free fall against the closed form of Bullet's integration and damping,
 * damping 1, additional damping, pendulum period, angular limit hold, free axes from lower > upper,
 * spring rest and oscillation per Bullet's motor-based spring, a heavy root with a very light tip,
 * Euler conventions, inertia, kinematic velocities), then the real rig: reset placements, joint
 * frames at rest, follow-bone tracking, write-back, and whole-rig runs with collisions off.
 * Stage (b): collision detection and contacts: every shape pair with a known depth and normal,
 * resting contact without sinking or jitter, group/mask-forbidden pairs, then the real rig with
 * collisions on (contacts, the filter, skirt penetration into the leg stand-ins while crouching).
 * Both stages run by default; --stage picks one.
 *
 * --rig quick (default): the rig runs are m0..m4 (if --motions is given) and 5 s of rest.
 * --rig full: also the demo for 30 s and the rest pose for 60 s, the in-process determinism
 * check, and the timing summary. --rig none: known answers only.
 * Exit code 0 only if every check passes.
 */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pmx_fs.h"
#include "robin_data.h"
#include "rv_demo.h"
#include "rv_motion.h"
#include "rv_phys.h"
#include "rv_physrig.h"
#include "rv_scene.h"
#include "rv_sim.h"

static int g_fail;
static const double DT = 1.0 / 120.0;
static const double PI = 3.14159265358979323846;

static void check(int ok, const char *fmt, ...) {
    char line[1024];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    printf("%s  %s\n", ok ? "PASS" : "FAIL", line);
    if (!ok) g_fail++;
}

static void note(const char *fmt, ...) {
    char line[1024];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    printf("      %s\n", line);
}

/* ------------------------------------------------------------------ small helpers */

static void xf_at(RvXform *x, double tx, double ty, double tz) {
    rv_xf_identity(x);
    x->t[0] = tx;
    x->t[1] = ty;
    x->t[2] = tz;
}

static void xf_axis_angle(RvXform *x, double ax, double ay, double az, double angle, double tx, double ty, double tz) {
    double q[4], a[3];
    double l = sqrt(ax * ax + ay * ay + az * az);
    a[0] = ax / l;
    a[1] = ay / l;
    a[2] = az / l;
    rv_q_from_axis_angle(q, a, angle);
    rv_q_to_mat(x->r, q);
    x->t[0] = tx;
    x->t[1] = ty;
    x->t[2] = tz;
}

static void params(RvPhysParams *p, double gx, double gy, double gz, int collisions, int additional) {
    rv_phys_params_default(p);
    p->gravity[0] = gx;
    p->gravity[1] = gy;
    p->gravity[2] = gz;
    p->collisions = collisions;
    p->additional_damping = additional;
}

static int add(RvPhysWorld *w, int shape, double a, double b, double c, double mass, double ld, double ad, const RvXform *xf) {
    RvPhysBodyDesc d;
    PmxError err;
    int i;
    memset(&d, 0, sizeof d);
    d.shape = shape;
    d.size[0] = a;
    d.size[1] = b;
    d.size[2] = c;
    d.mass = mass;
    d.linear_damping = ld;
    d.angular_damping = ad;
    d.friction = 0.5;
    d.group = 1;
    d.mask = 0xFFFF;
    d.xf = *xf;
    i = rv_phys_add_body(w, &d, &err);
    if (i < 0) check(0, "rv_phys_add_body: %s", err.message);
    return i;
}

/* a joint whose frame is F (world) for both bodies as they stand now */
static int joint(RvPhysWorld *w, int a, int b, const RvXform *F, const double lin_lo[3], const double lin_hi[3],
                 const double ang_lo[3], const double ang_hi[3], const double stiff[6]) {
    RvPhysJointDesc d;
    RvXform inv;
    PmxError err;
    int k, j;
    memset(&d, 0, sizeof d);
    d.body_a = a;
    d.body_b = b;
    rv_xf_inverse(&inv, &w->bodies[a].xf);
    rv_xf_mul(&d.frame_a, &inv, F);
    rv_xf_inverse(&inv, &w->bodies[b].xf);
    rv_xf_mul(&d.frame_b, &inv, F);
    for (k = 0; k < 3; k++) {
        d.lin_lo[k] = lin_lo[k];
        d.lin_hi[k] = lin_hi[k];
        d.ang_lo[k] = ang_lo[k];
        d.ang_hi[k] = ang_hi[k];
    }
    for (k = 0; k < 6; k++) d.stiffness[k] = stiff ? stiff[k] : 0.0;
    j = rv_phys_add_joint(w, &d, &err);
    if (j < 0) check(0, "rv_phys_add_joint: %s", err.message);
    return j;
}

static const double ZERO3[3] = {0.0, 0.0, 0.0};
static const double FREE_LO[3] = {1.0, 1.0, 1.0}, FREE_HI[3] = {-1.0, -1.0, -1.0};

static double dist3(const double a[3], const double b[3]) {
    double d[3] = {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
    return sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
}

static int finite3(const double v[3]) {
    int k;
    for (k = 0; k < 3; k++)
        if (!(v[k] == v[k]) || fabs(v[k]) > 1e30) return 0;
    return 1;
}

/* ------------------------------------------------------------------ stage (a): known answers */

static void kat_free_fall(void) {
    const double dampings[3] = {0.0, 0.3, 0.9};
    int di, addl;
    for (addl = 0; addl <= 1; addl++)
        for (di = 0; di < 3; di++) {
            RvPhysWorld w;
            RvPhysParams p;
            RvXform x;
            double d = dampings[di], g = -98.0, a = pow(1.0 - d, DT), v, y, worst = 0.0, vr = 0.0, yr = 100.0;
            int n, b, extra = 0;
            params(&p, 0.0, g, 0.0, 0, addl);
            rv_phys_init(&w, &p, NULL);
            xf_at(&x, 0.0, 100.0, 0.0);
            b = add(&w, RV_PHYS_SPHERE, 1.0, 0.0, 0.0, 2.0, d, 0.0, &x);
            for (n = 1; n <= 240; n++) {
                rv_phys_step(&w, DT);
                /* v_n = a (v_{n-1} + g dt): closed form; y_n = y_0 + dt sum v_k */
                if (d == 0.0) {
                    v = n * g * DT;
                    y = 100.0 + g * DT * DT * n * (n + 1) / 2.0;
                } else {
                    double an = pow(a, n);
                    v = g * DT * a * (1.0 - an) / (1.0 - a);
                    y = 100.0 + g * DT * DT * a / (1.0 - a) * (n - a * (1.0 - an) / (1.0 - a));
                }
                /* with additional damping, Bullet's rule on top: |v|^2 < 0.01 (and w = 0): v *= 0.005; then a
                   speed below the damping loses 0.005 (or stops below 0.005) */
                vr = a * (vr + g * DT);
                if (addl) {
                    double sp;
                    if (vr * vr < 0.01) vr *= 0.005;
                    sp = fabs(vr);
                    if (sp < d) {
                        extra = 1;
                        vr = sp > 0.005 ? vr - 0.005 * (vr > 0 ? 1.0 : -1.0) : 0.0;
                    }
                    v = vr;
                    yr += vr * DT;
                    y = yr;
                }
                if (fabs(w.bodies[b].xf.t[1] - y) > worst) worst = fabs(w.bodies[b].xf.t[1] - y);
                if (fabs(w.bodies[b].v[1] - v) > worst) worst = fabs(w.bodies[b].v[1] - v);
            }
            check(worst < 1e-9 && w.bodies[b].xf.t[0] == 0.0 && w.bodies[b].xf.t[2] == 0.0 && w.bodies[b].xf.r[0] == 1.0,
                  "(a) free fall, linear damping %.1f, additional damping %s: 2 s against v_n = (1-d)^dt (v_{n-1} + g dt), "
                  "y_n = y_{n-1} + v_n dt %s; worst |error| %.2e (y after 2 s %.6f)",
                  d, addl ? "on" : "off",
                  extra ? "with the additional damping's -0.005 per step (the speed stays below the damping)"
                        : "in closed form",
                  worst, w.bodies[b].xf.t[1]);
            rv_phys_free(&w);
        }
}

static void kat_damping_one(void) {
    const double dampings[2] = {1.0, 2.0};
    int i;
    for (i = 0; i < 2; i++) {
        RvPhysWorld w;
        RvPhysParams p;
        RvXform x;
        int n, b;
        params(&p, 0.0, -98.0, 0.0, 0, 1);
        rv_phys_init(&w, &p, NULL);
        xf_axis_angle(&x, 0.0, 0.0, 1.0, 0.3, 1.0, 50.0, -2.0);
        b = add(&w, RV_PHYS_BOX, 0.5, 1.0, 0.25, 3.0, dampings[i], dampings[i], &x);
        for (n = 0; n < 120; n++) rv_phys_step(&w, DT);
        {
            double rot = 0.0;
            int k;
            for (k = 0; k < 9; k++)
                if (fabs(w.bodies[b].xf.r[k] - x.r[k]) > rot) rot = fabs(w.bodies[b].xf.r[k] - x.r[k]);
            check(memcmp(w.bodies[b].xf.t, x.t, sizeof x.t) == 0 && rot < 1e-15 && w.bodies[b].v[1] == 0.0,
                  "(a) damping %.0f (clamped to 1 as setDamping does): (1-1)^dt = 0 stops the body every step, so it "
                  "hangs where it was put: after 1 s its position is unchanged to the bit, its rotation to %.1e (the "
                  "matrix -> quaternion -> matrix round trip of each step)", dampings[i], rot);
        }
        rv_phys_free(&w);
    }
}

static void kat_additional_damping(void) {
    RvPhysWorld w;
    RvPhysParams p;
    RvXform x;
    int b;
    double v0 = 0.05, expect;
    params(&p, 0.0, 0.0, 0.0, 0, 1);
    rv_phys_init(&w, &p, NULL);
    xf_at(&x, 0.0, 0.0, 0.0);
    b = add(&w, RV_PHYS_SPHERE, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, &x);
    w.bodies[b].v[0] = v0;
    w.bodies[b].w[2] = 0.02;
    rv_phys_step(&w, DT);
    expect = v0 * 0.005;
    check(fabs(w.bodies[b].v[0] - expect) < 1e-15 && fabs(w.bodies[b].w[2] - 0.02 * 0.005) < 1e-15 &&
              fabs(w.bodies[b].xf.t[0] - expect * DT) < 1e-15,
          "(a) additional damping: |v|^2 and |w|^2 below 0.01 scale both by 0.005 (v %.3g -> %.3g, w 0.02 -> %.3g)", v0,
          w.bodies[b].v[0], w.bodies[b].w[2]);
    rv_phys_free(&w);
    params(&p, 0.0, 0.0, 0.0, 0, 1);
    rv_phys_init(&w, &p, NULL);
    b = add(&w, RV_PHYS_SPHERE, 1.0, 0.0, 0.0, 1.0, 0.6, 0.0, &x);
    w.bodies[b].v[0] = 0.4; /* faster than the 0.1 threshold, slower than the damping 0.6 */
    rv_phys_step(&w, DT);
    expect = 0.4 * pow(0.4, DT) - 0.005;
    check(fabs(w.bodies[b].v[0] - expect) < 1e-15,
          "(a) additional damping: a speed below the linear damping loses a further 0.005 (0.4 -> %.9f, expected %.9f)",
          w.bodies[b].v[0], expect);
    rv_phys_free(&w);
}

/* the bob's angle from straight down, about +z */
static double swing_angle(const RvPhysWorld *w, int b, const double pivot[3]) {
    double dx = w->bodies[b].xf.t[0] - pivot[0], dy = w->bodies[b].xf.t[1] - pivot[1];
    return atan2(dx, -dy);
}

/* A pendulum: body b hangs from a static anchor at the origin by a joint with the linear axes
   locked and the angular axes free, its centre `d` below the pivot, released at th0. Returns the
   measured period (mean of the swings over 20 s) and the worst joint separation. */
static double pendulum(int shape, double sa, double sb, double sc, double d, double th0, double *worst_sep_out,
                       int *swings) {
    RvPhysWorld w;
    RvPhysParams p;
    RvXform x, F;
    double pivot[3] = {0.0, 0.0, 0.0}, prev = 0.0, t_prev_cross = -1.0, sum = 0.0, worst_sep = 0.0;
    int a, b, j, n, crossings = 0;
    params(&p, 0.0, -98.0, 0.0, 0, 0);
    rv_phys_init(&w, &p, NULL);
    xf_at(&x, 0.0, 0.0, 0.0);
    a = add(&w, RV_PHYS_BOX, 0.2, 0.2, 0.2, 0.0, 0.0, 0.0, &x); /* static anchor */
    xf_axis_angle(&x, 0.0, 0.0, 1.0, th0, d * sin(th0), -d * cos(th0), 0.0);
    b = add(&w, shape, sa, sb, sc, 1.0, 0.0, 0.0, &x);
    xf_at(&F, 0.0, 0.0, 0.0);
    j = joint(&w, a, b, &F, ZERO3, ZERO3, FREE_LO, FREE_HI, NULL);
    for (n = 1; n <= 120 * 20; n++) {
        double ang, sep;
        rv_phys_step(&w, DT);
        ang = swing_angle(&w, b, pivot);
        rv_phys_joint_measure(&w, j, NULL, NULL, &sep, NULL);
        if (sep > worst_sep) worst_sep = sep;
        if (prev < 0.0 && ang >= 0.0) {
            double t = (n - 1 + (-prev) / (ang - prev)) * DT;
            if (t_prev_cross >= 0.0) {
                sum += t - t_prev_cross;
                crossings++;
            }
            t_prev_cross = t;
        }
        prev = ang;
    }
    rv_phys_free(&w);
    *worst_sep_out = worst_sep;
    *swings = crossings;
    return crossings ? sum / crossings : 0.0;
}

static void kat_pendulum(void) {
    double th0 = 0.1, sep, T, expected, I;
    int swings;
    /* a rod (box 0.5 x 4 x 0.5) hanging from its top end: I_pivot = m (L^2/3 + w^2/12), d = L/2 */
    I = (16.0 + 0.25) / 12.0 + 4.0;
    expected = 2.0 * PI * sqrt(I / (98.0 * 2.0)) * (1.0 + th0 * th0 / 16.0);
    T = pendulum(RV_PHYS_BOX, 0.25, 2.0, 0.25, 2.0, th0, &sep, &swings);
    check(swings >= 5 && fabs(T - expected) / expected < 0.005,
          "(a) pendulum: a rod (box 0.5 x 4 x 0.5) hanging from its top end on a joint with the linear axes locked and "
          "the angular axes free, released at 0.1 rad: period %.5f s over %d swings, expected %.5f s (2 pi sqrt(I_pivot "
          "/ (m g d)) (1 + th^2/16)); error %.3f%%; joint separation at most %.2e",
          T, swings, expected, 100.0 * fabs(T - expected) / expected, sep);
    /* a small sphere on a long lever: the same algorithm drifts, as sequential impulses do there */
    expected = 2.0 * PI * sqrt((0.4 * 0.25 + 100.0) / (98.0 * 10.0)) * (1.0 + th0 * th0 / 16.0);
    T = pendulum(RV_PHYS_SPHERE, 0.5, 0.0, 0.0, 10.0, th0, &sep, &swings);
    note("for comparison, a sphere r 0.5 whose joint frame is 10 units from its centre: period %.5f s against the "
         "rigid-pendulum %.5f s (%.2f%% longer), joint separation up to %.3f: with the lever 20 x the sphere's radius, "
         "10 Gauss-Seidel passes with ERP 0.5 do not hold the pivot (expected of Bullet's solver; inference)",
         T, expected, 100.0 * (T - expected) / expected, sep);
}

/* a box hanging from a static anchor at the origin, pushed sideways by gravity along +x */
static void hanging_box(RvPhysWorld *w, int *a, int *b, int *j, const double ang_lo[3], const double ang_hi[3],
                        const double lin_lo[3], const double lin_hi[3], double ang_damp) {
    RvPhysParams p;
    RvXform x, F;
    params(&p, 98.0, 0.0, 0.0, 0, 1);
    rv_phys_init(w, &p, NULL);
    xf_at(&x, 0.0, 0.0, 0.0);
    *a = add(w, RV_PHYS_BOX, 0.2, 0.2, 0.2, 0.0, 0.0, 0.0, &x);
    xf_at(&x, 0.0, -2.0, 0.0);
    *b = add(w, RV_PHYS_BOX, 0.5, 2.0, 0.5, 1.0, 0.0, ang_damp, &x);
    xf_at(&F, 0.0, 0.0, 0.0);
    *j = joint(w, *a, *b, &F, lin_lo, lin_hi, ang_lo, ang_hi, NULL);
}

static void kat_angular_limit(void) {
    RvPhysWorld w;
    int a, b, j, n;
    const double lo[3] = {0.0, 0.0, -0.3}, hi[3] = {0.0, 0.0, 0.3};
    double lin[3], ang[3], lex = 0.0, aex = 0.0, worst_after = 0.0, zrot, xyrot;
    hanging_box(&w, &a, &b, &j, lo, hi, ZERO3, ZERO3, 0.5);
    for (n = 1; n <= 360; n++) {
        rv_phys_step(&w, DT);
        rv_phys_joint_measure(&w, j, lin, ang, &lex, &aex);
        if (n > 120 && aex > worst_after) worst_after = aex;
    }
    zrot = atan2(w.bodies[b].xf.r[3], w.bodies[b].xf.r[0]);
    xyrot = fabs(w.bodies[b].xf.r[5]) + fabs(w.bodies[b].xf.r[2]);
    check(fabs(fabs(zrot) - 0.3) < 0.005 && worst_after < 0.005 && lex < 0.01 && xyrot < 1e-6,
          "(a) angular limit hold: z limited to +-0.3 rad, gravity pushing past it: the box rests at %.5f rad "
          "(Bullet's joint angle %.5f), at most %.2e rad past the limit after 1 s, linear separation %.2e, "
          "x/y rotation %.1e", zrot, ang[2], worst_after, lex, xyrot);
    rv_phys_free(&w);
}

static void kat_free_axes(void) {
    RvPhysWorld w;
    RvPhysParams p;
    RvXform x, F;
    int a, b, j, n;
    const double lo[3] = {0.0, 0.0, 1.0}, hi[3] = {0.0, 0.0, -1.0};
    double maxz = 0.0, worst_xy = 0.0, worst = 0.0;
    hanging_box(&w, &a, &b, &j, lo, hi, ZERO3, ZERO3, 0.0);
    for (n = 1; n <= 240; n++) {
        double z;
        rv_phys_step(&w, DT);
        z = atan2(w.bodies[b].xf.r[3], w.bodies[b].xf.r[0]);
        if (fabs(z) > maxz) maxz = fabs(z);
        if (fabs(w.bodies[b].xf.r[5]) + fabs(w.bodies[b].xf.r[2]) > worst_xy)
            worst_xy = fabs(w.bodies[b].xf.r[5]) + fabs(w.bodies[b].xf.r[2]);
    }
    check(maxz > 2.5 && worst_xy < 1e-6,
          "(a) free angular axis (z lower 1 > upper -1, x and y locked): the box swings %.3f rad from hanging (past "
          "any limit), x/y rotation stays %.1e", maxz, worst_xy);
    rv_phys_free(&w);
    /* linear: y free (lower > upper), x and z locked, rotation locked: falls exactly as in free fall */
    params(&p, 0.0, -98.0, 0.0, 0, 0);
    rv_phys_init(&w, &p, NULL);
    xf_at(&x, 0.0, 0.0, 0.0);
    a = add(&w, RV_PHYS_BOX, 0.2, 0.2, 0.2, 0.0, 0.0, 0.0, &x);
    xf_at(&x, 0.0, 5.0, 0.0);
    b = add(&w, RV_PHYS_SPHERE, 0.5, 0.0, 0.0, 1.0, 0.0, 0.0, &x);
    xf_at(&F, 0.0, 5.0, 0.0);
    {
        const double llo[3] = {0.0, 1.0, 0.0}, lhi[3] = {0.0, -1.0, 0.0};
        j = joint(&w, a, b, &F, llo, lhi, ZERO3, ZERO3, NULL);
    }
    for (n = 1; n <= 120; n++) {
        double y = 5.0 - 98.0 * DT * DT * n * (n + 1) / 2.0;
        rv_phys_step(&w, DT);
        if (fabs(w.bodies[b].xf.t[1] - y) > worst) worst = fabs(w.bodies[b].xf.t[1] - y);
    }
    check(worst < 1e-9 && fabs(w.bodies[b].xf.t[0]) < 1e-12 && fabs(w.bodies[b].xf.t[2]) < 1e-12,
          "(a) free linear axis (y lower 1 > upper -1): the body falls along it as in free fall (worst error %.1e, "
          "y after 1 s %.4f), x and z held", worst, w.bodies[b].xf.t[1]);
    rv_phys_free(&w);
}

/* Bullet's spring on one free axis, with A static and the frame at B's centre (no lever arm):
   each step the motor row aims at tv = fps / iterations * k * x with its impulse clamped to
   |k x| / fps, so v_{n+1} = v_n - clamp((tv - rel_vel) m, -|k x| dt, |k x| dt) / m, x_{n+1} = x_n + v_{n+1} dt */
static void kat_springs(void) {
    RvPhysWorld w;
    RvPhysParams p;
    RvXform x, F;
    int a, b, j, n, cross = 0;
    double k = 100.0, m = 1.0, x0 = 0.5, xr = x0, vr = 0.0, worst = 0.0, prev = x0, t_prev = -1.0, sum = 0.0, T;
    double stiff[6] = {0, 0, 0, 0, 0, 0};
    /* rest: a body at the spring's rest point stays there */
    params(&p, 0.0, 0.0, 0.0, 0, 1);
    rv_phys_init(&w, &p, NULL);
    xf_at(&x, 0.0, 0.0, 0.0);
    a = add(&w, RV_PHYS_BOX, 0.2, 0.2, 0.2, 0.0, 0.0, 0.0, &x);
    xf_at(&x, 0.0, 0.0, 0.0);
    b = add(&w, RV_PHYS_SPHERE, 0.5, 0.0, 0.0, 1.0, 0.0, 0.0, &x);
    stiff[0] = k;
    stiff[5] = k;
    {
        const double llo[3] = {1.0, 0.0, 0.0}, lhi[3] = {-1.0, 0.0, 0.0}, alo[3] = {0.0, 0.0, 1.0}, ahi[3] = {0.0, 0.0, -1.0};
        xf_at(&F, 0.0, 0.0, 0.0);
        j = joint(&w, a, b, &F, llo, lhi, alo, ahi, stiff);
    }
    for (n = 0; n < 120; n++) rv_phys_step(&w, DT);
    check(memcmp(&w.bodies[b].xf, &x, sizeof x) == 0 && w.bodies[b].v[0] == 0.0,
          "(a) spring rest: a body at its springs' rest point (linear x and angular z springs, k %.0f) does not move in 1 s",
          k);
    rv_phys_free(&w);
    /* linear oscillation */
    params(&p, 0.0, 0.0, 0.0, 0, 0);
    rv_phys_init(&w, &p, NULL);
    xf_at(&x, 0.0, 0.0, 0.0);
    a = add(&w, RV_PHYS_BOX, 0.2, 0.2, 0.2, 0.0, 0.0, 0.0, &x);
    xf_at(&x, 0.0, 0.0, 0.0);
    b = add(&w, RV_PHYS_SPHERE, 0.5, 0.0, 0.0, m, 0.0, 0.0, &x);
    memset(stiff, 0, sizeof stiff);
    stiff[0] = k;
    {
        const double llo[3] = {1.0, 0.0, 0.0}, lhi[3] = {-1.0, 0.0, 0.0};
        xf_at(&F, 0.0, 0.0, 0.0);
        j = joint(&w, a, b, &F, llo, lhi, ZERO3, ZERO3, stiff);
    }
    w.bodies[b].xf.t[0] = x0;
    for (n = 1; n <= 360; n++) {
        double force = xr * k, tv = (1.0 / DT) / 10.0 * force, maxf = fabs(force) * DT, rel = -vr, imp;
        imp = (tv - rel) * m;
        if (imp > maxf) imp = maxf;
        if (imp < -maxf) imp = -maxf;
        vr -= imp / m;
        xr += vr * DT;
        rv_phys_step(&w, DT);
        if (fabs(w.bodies[b].xf.t[0] - xr) > worst) worst = fabs(w.bodies[b].xf.t[0] - xr);
        if (prev > 0.0 && w.bodies[b].xf.t[0] <= 0.0) {
            double t = (n - 1 + prev / (prev - w.bodies[b].xf.t[0])) * DT;
            if (t_prev >= 0.0) {
                sum += t - t_prev;
                cross++;
            }
            t_prev = t;
        }
        prev = w.bodies[b].xf.t[0];
    }
    T = 2.0 * PI * sqrt(m / k);
    check(worst < 1e-9 && cross >= 3 && fabs(sum / cross - T) / T < 0.005,
          "(a) linear spring k %.0f, mass %.0f, from 0.5: matches Bullet's motor-spring recurrence to %.1e over 3 s; "
          "period %.5f s, Hooke's 2 pi sqrt(m/k) = %.5f s", k, m, worst, cross ? sum / cross : 0.0, T);
    rv_phys_free(&w);
    /* angular oscillation about z */
    {
        double I = 0.4 * 1.0 * 1.0, th = 0.4, wr = 0.0, kk = 50.0, worst_a = 0.0, pa = 0.4, tp = -1.0, sa = 0.0;
        int ca = 0;
        params(&p, 0.0, 0.0, 0.0, 0, 0);
        rv_phys_init(&w, &p, NULL);
        xf_at(&x, 0.0, 0.0, 0.0);
        a = add(&w, RV_PHYS_BOX, 0.2, 0.2, 0.2, 0.0, 0.0, 0.0, &x);
        b = add(&w, RV_PHYS_SPHERE, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, &x);
        memset(stiff, 0, sizeof stiff);
        stiff[5] = kk;
        {
            const double alo[3] = {0.0, 0.0, 1.0}, ahi[3] = {0.0, 0.0, -1.0};
            xf_at(&F, 0.0, 0.0, 0.0);
            j = joint(&w, a, b, &F, ZERO3, ZERO3, alo, ahi, stiff);
        }
        xf_axis_angle(&x, 0.0, 0.0, 1.0, th, 0.0, 0.0, 0.0);
        rv_phys_place(&w, b, &x);
        for (n = 1; n <= 240; n++) {
            /* Bullet's joint angle is A relative to B: -th; force = -angle k; the row drives wA - wB */
            double angle = -th, force = -angle * kk, tv = (1.0 / DT) / 10.0 * force, maxf = fabs(force) * DT;
            double rel = -wr, imp = (tv - rel) * I, zr;
            if (imp > maxf) imp = maxf;
            if (imp < -maxf) imp = -maxf;
            wr -= imp / I;
            th += wr * DT;
            rv_phys_step(&w, DT);
            zr = atan2(w.bodies[b].xf.r[3], w.bodies[b].xf.r[0]);
            if (fabs(zr - th) > worst_a) worst_a = fabs(zr - th);
            if (pa > 0.0 && zr <= 0.0) {
                double t = (n - 1 + pa / (pa - zr)) * DT;
                if (tp >= 0.0) {
                    sa += t - tp;
                    ca++;
                }
                tp = t;
            }
            pa = zr;
        }
        T = 2.0 * PI * sqrt(I / kk);
        check(worst_a < 1e-9 && ca >= 3 && fabs(sa / ca - T) / T < 0.005,
              "(a) angular spring k %.0f on a sphere (I = 2/5 m r^2 = %.2f), from 0.4 rad: matches the recurrence to %.1e; "
              "period %.5f s, expected 2 pi sqrt(I/k) = %.5f s", kk, I, worst_a, ca ? sa / ca : 0.0, T);
        rv_phys_free(&w);
    }
}

static void kat_heavy_light(void) {
    RvPhysWorld w;
    RvPhysParams p;
    RvXform x, F;
    int a, h, t, j1, j2, n, ok = 1;
    double worst1 = 0.0, worst2 = 0.0, s1, s2;
    const double alo[3] = {-0.5, -0.5, -0.5}, ahi[3] = {0.5, 0.5, 0.5};
    params(&p, 0.0, -98.0, 0.0, 0, 1);
    rv_phys_init(&w, &p, NULL);
    xf_at(&x, 0.0, 10.0, 0.0);
    a = add(&w, RV_PHYS_BOX, 0.2, 0.2, 0.2, 0.0, 0.0, 0.0, &x);
    xf_axis_angle(&x, 0.0, 0.0, 1.0, 0.3, 2.0 * sin(0.3), 10.0 - 2.0 * cos(0.3), 0.0);
    h = add(&w, RV_PHYS_BOX, 0.5, 2.0, 0.5, 1.18e5, 0.5, 0.5, &x);
    xf_at(&F, 0.0, 10.0, 0.0);
    j1 = joint(&w, a, h, &F, ZERO3, ZERO3, alo, ahi, NULL);
    {
        double bottom[3] = {0.0, -2.0, 0.0}, wb[3];
        rv_xf_apply(wb, &w.bodies[h].xf, bottom);
        xf_at(&x, wb[0], wb[1] - 0.5, wb[2]);
        t = add(&w, RV_PHYS_SPHERE, 0.1, 0.0, 0.0, 8.76e-11, 0.5, 0.5, &x);
        xf_at(&F, wb[0], wb[1], wb[2]);
        j2 = joint(&w, h, t, &F, ZERO3, ZERO3, FREE_LO, FREE_HI, NULL);
    }
    for (n = 1; n <= 1200; n++) {
        rv_phys_step(&w, DT);
        rv_phys_joint_measure(&w, j1, NULL, NULL, &s1, NULL);
        rv_phys_joint_measure(&w, j2, NULL, NULL, &s2, NULL);
        if (s1 > worst1) worst1 = s1;
        if (s2 > worst2) worst2 = s2;
        if (!finite3(w.bodies[h].xf.t) || !finite3(w.bodies[t].xf.t) || !finite3(w.bodies[t].v)) ok = 0;
    }
    check(ok && worst1 < 0.05 && worst2 < 0.05,
          "(a) heavy root (1.18e5) with a very light tip (8.76e-11, Robin's extremes): 10 s stay finite; worst joint "
          "separation %.2e (root), %.2e (tip); tip speed at the end %.2e", worst1, worst2, sqrt(w.bodies[t].v[0] * w.bodies[t].v[0] + w.bodies[t].v[1] * w.bodies[t].v[1] + w.bodies[t].v[2] * w.bodies[t].v[2]));
    rv_phys_free(&w);
}

static void kat_conventions(void) {
    double e[3] = {0.3, -0.5, 0.7}, r[9], rx[9], ry[9], rz[9], t[9], m[9], xyz[3], worst = 0.0;
    double q[4], ax[3];
    int i, k;
    /* rv_phys_euler_mmd = Ry(y) Rx(x) Rz(z) */
    ax[0] = 1, ax[1] = 0, ax[2] = 0;
    rv_q_from_axis_angle(q, ax, e[0]);
    rv_q_to_mat(rx, q);
    ax[0] = 0, ax[1] = 1, ax[2] = 0;
    rv_q_from_axis_angle(q, ax, e[1]);
    rv_q_to_mat(ry, q);
    ax[0] = 0, ax[1] = 0, ax[2] = 1;
    rv_q_from_axis_angle(q, ax, e[2]);
    rv_q_to_mat(rz, q);
    for (i = 0; i < 3; i++)
        for (k = 0; k < 3; k++)
            t[3 * i + k] = ry[3 * i] * rx[k] + ry[3 * i + 1] * rx[3 + k] + ry[3 * i + 2] * rx[6 + k];
    for (i = 0; i < 3; i++)
        for (k = 0; k < 3; k++)
            m[3 * i + k] = t[3 * i] * rz[k] + t[3 * i + 1] * rz[3 + k] + t[3 * i + 2] * rz[6 + k];
    rv_phys_euler_mmd(r, e);
    for (i = 0; i < 9; i++)
        if (fabs(r[i] - m[i]) > worst) worst = fabs(r[i] - m[i]);
    check(worst < 1e-15, "(a) PMX rotation = Ry(y) Rx(x) Rz(z) (Direct3D yaw-pitch-roll, as MMD): %.1e", worst);
    /* matrixToEulerXYZ reads the matrix transposed (btGetMatrixElem): it returns the angles of
       M^T = Rx Ry Rz */
    for (i = 0; i < 3; i++)
        for (k = 0; k < 3; k++)
            t[3 * i + k] = rx[3 * i] * ry[k] + rx[3 * i + 1] * ry[3 + k] + rx[3 * i + 2] * ry[6 + k];
    for (i = 0; i < 3; i++)
        for (k = 0; k < 3; k++)
            m[3 * k + i] = t[3 * i] * rz[k] + t[3 * i + 1] * rz[3 + k] + t[3 * i + 2] * rz[6 + k]; /* transposed */
    rv_phys_matrix_to_euler_xyz(m, xyz);
    check(fabs(xyz[0] - e[0]) < 1e-12 && fabs(xyz[1] - e[1]) < 1e-12 && fabs(xyz[2] - e[2]) < 1e-12,
          "(a) Bullet's matrixToEulerXYZ(M) gives the angles of M^T = Rx Ry Rz: (%.6f, %.6f, %.6f)", xyz[0], xyz[1], xyz[2]);
}

static void kat_inertia(void) {
    double in[3], size[3] = {1.0, 2.0, 3.0}, s2[3] = {2.0, 0.0, 0.0}, s3[3] = {1.0, 2.0, 0.0};
    double sm = 12.0 * 0.08333333, x2 = 2.08 * 2.08, y2 = 4.08 * 4.08;
    rv_phys_shape_inertia(RV_PHYS_BOX, size, 12.0, in);
    check(fabs(in[0] - 52.0) < 1e-12 && fabs(in[1] - 40.0) < 1e-12 && fabs(in[2] - 20.0) < 1e-12,
          "(a) box inertia m/12 (ly^2 + lz^2) on full lengths: (%.3f, %.3f, %.3f)", in[0], in[1], in[2]);
    rv_phys_shape_inertia(RV_PHYS_SPHERE, s2, 5.0, in);
    check(fabs(in[0] - 8.0) < 1e-12, "(a) sphere inertia 2/5 m r^2: %.3f", in[0]);
    rv_phys_shape_inertia(RV_PHYS_CAPSULE, s3, 12.0, in);
    check(fabs(in[0] - sm * (y2 + x2)) < 1e-12 && fabs(in[1] - sm * (x2 + x2)) < 1e-12,
          "(a) capsule inertia as Bullet 2.75: the box (r, r + h/2, r) grown by the 0.04 margin, 0.08333333 m: (%.5f, %.5f, %.5f)",
          in[0], in[1], in[2]);
    check(fabs(rv_phys_shape_breaking(RV_PHYS_SPHERE, s2) - 0.02 * sqrt(12.0)) < 1e-15 &&
              fabs(rv_phys_shape_breaking(RV_PHYS_BOX, size) - 0.02 * sqrt(14.0)) < 1e-15,
          "(a) contact breaking threshold 0.02 x the shape's bounding-sphere radius (sphere r 2: %.5f, box (1,2,3): %.5f)",
          rv_phys_shape_breaking(RV_PHYS_SPHERE, s2), rv_phys_shape_breaking(RV_PHYS_BOX, size));
}

static void kat_kinematic(void) {
    RvPhysWorld w;
    RvPhysParams p;
    RvPhysBodyDesc d;
    RvXform x;
    int b;
    params(&p, 0.0, -98.0, 0.0, 0, 1);
    rv_phys_init(&w, &p, NULL);
    memset(&d, 0, sizeof d);
    d.shape = RV_PHYS_CAPSULE;
    d.size[0] = 0.5;
    d.size[1] = 1.0;
    d.mass = 1.0;
    d.kinematic = 1;
    d.group = 1;
    d.mask = 0xFFFF;
    xf_at(&d.xf, 0.0, 0.0, 0.0);
    b = rv_phys_add_body(&w, &d, NULL);
    xf_axis_angle(&x, 0.0, 1.0, 0.0, 0.05, 0.1, 0.0, 0.0);
    rv_phys_set_kinematic(&w, b, &x);
    rv_phys_step(&w, DT);
    check(fabs(w.bodies[b].v[0] - 12.0) < 1e-9 && fabs(w.bodies[b].w[1] - 6.0) < 1e-9 &&
              memcmp(&w.bodies[b].xf, &x, sizeof x) == 0 && w.bodies[b].inv_mass == 0.0,
          "(a) kinematic body: velocity from the move (0.1 units and 0.05 rad in 1/120 s: v %.6f, w %.6f), placement "
          "kept exactly, mass ignored", w.bodies[b].v[0], w.bodies[b].w[1]);
    rv_phys_free(&w);
}

/* ------------------------------------------------------------------ stage (b): known answers */

typedef struct PairCase {
    const char *label;
    int sa, sb;
    double za[3], zb[3];
    RvXform xa, xb;
    int count;           /* expected contacts (0: none) */
    double distance;
    double normal[3];
    double point_b[3];   /* of the first contact */
    int any_point;       /* 1: the first contact's point is not checked against point_b, only the others' depth */
} PairCase;

static void pair_case(const PairCase *c) {
    RvPhysWorld w;
    RvPhysParams p;
    RvPhysContactOut out[8];
    int a, b, n, k, ok;
    double worst = 0.0;
    params(&p, 0.0, 0.0, 0.0, 1, 1);
    rv_phys_init(&w, &p, NULL);
    a = add(&w, c->sa, c->za[0], c->za[1], c->za[2], 1.0, 0.0, 0.0, &c->xa);
    b = add(&w, c->sb, c->zb[0], c->zb[1], c->zb[2], 1.0, 0.0, 0.0, &c->xb);
    n = rv_phys_collide(&w, a, b, out, 8);
    ok = n == c->count;
    for (k = 0; k < n && ok; k++) {
        double e = fabs(out[k].distance - c->distance);
        e += dist3(out[k].normal, c->normal);
        if (k == 0 && !c->any_point) e += dist3(out[k].point_b, c->point_b);
        if (e > worst) worst = e;
    }
    if (c->count && n)
        check(ok && worst < 1e-9,
              "(b) %s: %d contact(s) (expected %d), distance %.6f (expected %.6f), normal on b (%.4f, %.4f, %.4f), "
              "point on b (%.4f, %.4f, %.4f); worst error %.1e",
              c->label, n, c->count, out[0].distance, c->distance, out[0].normal[0], out[0].normal[1], out[0].normal[2],
              out[0].point_b[0], out[0].point_b[1], out[0].point_b[2], worst);
    else
        check(ok, "(b) %s: %d contact(s), expected %d", c->label, n, c->count);
    rv_phys_free(&w);
}

static void kat_pairs(void) {
    PairCase c;
    double s2 = sqrt(2.0);
    /* sphere - sphere */
    memset(&c, 0, sizeof c);
    c.label = "sphere r1 / sphere r1, centres 1.5 apart";
    c.sa = c.sb = RV_PHYS_SPHERE;
    c.za[0] = c.zb[0] = 1.0;
    xf_at(&c.xa, 0, 0, 0);
    xf_at(&c.xb, 1.5, 0, 0);
    c.count = 1, c.distance = -0.5, c.normal[0] = -1, c.point_b[0] = 0.5;
    pair_case(&c);
    /* sphere - box and box - sphere */
    memset(&c, 0, sizeof c);
    c.label = "sphere r1 0.2 into the top of a box (2,1,2)";
    c.sa = RV_PHYS_SPHERE, c.sb = RV_PHYS_BOX;
    c.za[0] = 1.0, c.zb[0] = 2, c.zb[1] = 1, c.zb[2] = 2;
    xf_at(&c.xa, 0, 1.8, 0);
    xf_at(&c.xb, 0, 0, 0);
    c.count = 1, c.distance = -0.2, c.normal[1] = 1, c.point_b[1] = 1.0;
    pair_case(&c);
    memset(&c, 0, sizeof c);
    c.label = "box (2,1,2) under a sphere r1 0.2 into it (pair the other way round)";
    c.sa = RV_PHYS_BOX, c.sb = RV_PHYS_SPHERE;
    c.za[0] = 2, c.za[1] = 1, c.za[2] = 2, c.zb[0] = 1.0;
    xf_at(&c.xa, 0, 0, 0);
    xf_at(&c.xb, 0, 1.8, 0);
    c.count = 1, c.distance = -0.2, c.normal[1] = -1, c.point_b[1] = 0.8;
    pair_case(&c);
    /* sphere - capsule */
    memset(&c, 0, sizeof c);
    c.label = "sphere r1 0.3 into the side of an upright capsule (r 0.5, h 4)";
    c.sa = RV_PHYS_SPHERE, c.sb = RV_PHYS_CAPSULE;
    c.za[0] = 1.0, c.zb[0] = 0.5, c.zb[1] = 4.0;
    xf_at(&c.xa, 1.2, 1.0, 0);
    xf_at(&c.xb, 0, 0, 0);
    c.count = 1, c.distance = -0.3, c.normal[0] = 1, c.point_b[0] = 0.5, c.point_b[1] = 1.0;
    pair_case(&c);
    /* capsule - capsule */
    memset(&c, 0, sizeof c);
    c.label = "capsule upright / capsule along x, axes crossing 0.8 apart (r 0.5 each)";
    c.sa = c.sb = RV_PHYS_CAPSULE;
    c.za[0] = c.zb[0] = 0.5, c.za[1] = c.zb[1] = 4.0;
    xf_at(&c.xa, 0, 0, 0);
    xf_axis_angle(&c.xb, 0, 0, 1, PI / 2, 0, 0, 0.8);
    c.count = 1, c.distance = -0.2, c.normal[2] = -1, c.point_b[2] = 0.3;
    pair_case(&c);
    memset(&c, 0, sizeof c);
    c.label = "two parallel upright capsules 0.9 apart, offset 1 along the axis";
    c.sa = c.sb = RV_PHYS_CAPSULE;
    c.za[0] = c.zb[0] = 0.5, c.za[1] = c.zb[1] = 4.0;
    xf_at(&c.xa, 0, 0, 0);
    xf_at(&c.xb, 0.9, 1.0, 0);
    c.count = 1, c.distance = -0.1, c.normal[0] = -1, c.point_b[0] = 0.4;
    pair_case(&c);
    /* box - box */
    memset(&c, 0, sizeof c);
    c.label = "box (1,1,1) 0.1 into the top of a box (2,1,2): face contact, 4 points";
    c.sa = c.sb = RV_PHYS_BOX;
    c.za[0] = c.za[1] = c.za[2] = 1.0, c.zb[0] = 2, c.zb[1] = 1, c.zb[2] = 2;
    xf_at(&c.xa, 0, 1.9, 0);
    xf_at(&c.xb, 0, 0, 0);
    c.count = 4, c.distance = -0.1, c.normal[1] = 1, c.point_b[0] = -1, c.point_b[1] = 1, c.point_b[2] = -1;
    c.any_point = 1;
    pair_case(&c);
    memset(&c, 0, sizeof c);
    c.label = "unit boxes edge on edge (one turned 45 deg about z, the other about x), 0.1 deep";
    c.sa = c.sb = RV_PHYS_BOX;
    c.za[0] = c.za[1] = c.za[2] = 1.0, c.zb[0] = c.zb[1] = c.zb[2] = 1.0;
    xf_axis_angle(&c.xa, 0, 0, 1, PI / 4, 0, 2 * s2 - 0.1, 0);
    xf_axis_angle(&c.xb, 1, 0, 0, PI / 4, 0, 0, 0);
    c.count = 1, c.distance = -0.1, c.normal[1] = 1, c.point_b[1] = s2;
    pair_case(&c);
    /* box - capsule (Bullet: GJK/EPA on the box with 0.04-rounded edges and the exact capsule) */
    memset(&c, 0, sizeof c);
    c.label = "box (1,1,1) under an upright capsule (r 0.5, h 2) 0.01 above it (within the breaking threshold)";
    c.sa = RV_PHYS_BOX, c.sb = RV_PHYS_CAPSULE;
    c.za[0] = c.za[1] = c.za[2] = 1.0, c.zb[0] = 0.5, c.zb[1] = 2.0;
    xf_at(&c.xa, 0, 0, 0);
    xf_at(&c.xb, 0, 2.51, 0);
    c.count = 1, c.distance = 0.01, c.normal[1] = -1, c.point_b[1] = 1.01;
    pair_case(&c);
    memset(&c, 0, sizeof c);
    c.label = "box (1,1,1) under an upright capsule 0.6 deep (segment inside the box's core)";
    c.sa = RV_PHYS_BOX, c.sb = RV_PHYS_CAPSULE;
    c.za[0] = c.za[1] = c.za[2] = 1.0, c.zb[0] = 0.5, c.zb[1] = 2.0;
    xf_at(&c.xa, 0, 0, 0);
    xf_at(&c.xb, 0, 1.9, 0);
    c.count = 1, c.distance = -0.6, c.normal[1] = -1, c.point_b[1] = 0.4;
    pair_case(&c);
    {
        /* over the box's edge (1, 1, z): Bullet's box has that edge rounded by its 0.04 margin */
        double s = 0.54 / s2 - 0.04 + 0.005, d = s2 * (0.04 + s) - 0.54, nn = 1.0 / s2;
        memset(&c, 0, sizeof c);
        c.label = "capsule along z over the box's (1,1) edge: distance to the 0.04-rounded edge (a sharp edge would "
                  "give -0.0095)";
        c.sa = RV_PHYS_CAPSULE, c.sb = RV_PHYS_BOX;
        c.za[0] = 0.5, c.za[1] = 2.0, c.zb[0] = c.zb[1] = c.zb[2] = 1.0;
        xf_axis_angle(&c.xa, 1, 0, 0, PI / 2, 1.0 + s, 1.0 + s, 0);
        xf_at(&c.xb, 0, 0, 0);
        c.count = 1, c.distance = d, c.normal[0] = nn, c.normal[1] = nn;
        c.point_b[0] = 0.96 + 0.04 * nn, c.point_b[1] = 0.96 + 0.04 * nn;
        pair_case(&c);
    }
    memset(&c, 0, sizeof c);
    c.label = "sphere and box 0.5 apart: beyond the breaking threshold, no contact";
    c.sa = RV_PHYS_SPHERE, c.sb = RV_PHYS_BOX;
    c.za[0] = 1.0, c.zb[0] = 2, c.zb[1] = 1, c.zb[2] = 2;
    xf_at(&c.xa, 0, 2.5, 0);
    xf_at(&c.xb, 0, 0, 0);
    c.count = 0;
    pair_case(&c);
}

/* a body resting on a static box (top face y = 0) for 5 s */
static void kat_resting(int shape, double a, double b, double c, const RvXform *x0, double rest_y, const char *label) {
    RvPhysWorld w;
    RvPhysParams p;
    RvXform x;
    int g, body, n;
    double worst_pen = 0.0, ymin = 1e9, ymax = -1e9, vmax = 0.0;
    params(&p, 0.0, -98.0, 0.0, 1, 1);
    rv_phys_init(&w, &p, NULL);
    xf_at(&x, 0.0, -1.0, 0.0);
    g = add(&w, RV_PHYS_BOX, 10.0, 1.0, 10.0, 0.0, 0.0, 0.0, &x);
    body = add(&w, shape, a, b, c, 1.0, 0.0, 0.0, x0);
    (void)g;
    for (n = 1; n <= 600; n++) {
        rv_phys_step(&w, DT);
        if (n > 120) {
            double y = w.bodies[body].xf.t[1], v = sqrt(w.bodies[body].v[0] * w.bodies[body].v[0] + w.bodies[body].v[1] * w.bodies[body].v[1] + w.bodies[body].v[2] * w.bodies[body].v[2]);
            int m, k;
            if (y < ymin) ymin = y;
            if (y > ymax) ymax = y;
            if (v > vmax) vmax = v;
            for (m = 0; m < w.manifold_count; m++)
                for (k = 0; k < w.manifolds[m].count; k++)
                    if (-w.manifolds[m].pts[k].distance > worst_pen) worst_pen = -w.manifolds[m].pts[k].distance;
        }
    }
    check(worst_pen < 0.02 && ymax - ymin < 1e-3 && vmax < 0.05 && fabs(ymin - rest_y) < 0.02,
          "(b) resting contact, %s on a static box: over seconds 1..5 the centre stays at y %.5f..%.5f (resting height "
          "%.3f), deepest penetration %.2e, largest speed %.2e, %d contact points", label, ymin, ymax, rest_y, worst_pen,
          vmax, w.manifold_count ? w.manifolds[0].count : 0);
    rv_phys_free(&w);
}

static void kat_filter(void) {
    struct {
        unsigned ma, mb;
        int expect;
        const char *label;
    } cases[3] = {{0xFFFF & ~(1u << 2), 0xFFFF, 0, "A's mask leaves out B's group"},
                  {0xFFFF, 0xFFFF & ~(1u << 1), 0, "B's mask leaves out A's group"},
                  {0xFFFF, 0xFFFF, 1, "both masks allow the other"}};
    int i;
    for (i = 0; i < 3; i++) {
        RvPhysWorld w;
        RvPhysParams p;
        RvPhysBodyDesc d;
        int a, b;
        params(&p, 0.0, 0.0, 0.0, 1, 1);
        rv_phys_init(&w, &p, NULL);
        memset(&d, 0, sizeof d);
        d.shape = RV_PHYS_SPHERE;
        d.size[0] = 1.0;
        d.mass = 1.0;
        d.group = 1u << 1;
        d.mask = cases[i].ma;
        xf_at(&d.xf, 0, 0, 0);
        a = rv_phys_add_body(&w, &d, NULL);
        d.group = 1u << 2;
        d.mask = cases[i].mb;
        xf_at(&d.xf, 1.5, 0, 0);
        b = rv_phys_add_body(&w, &d, NULL);
        rv_phys_step(&w, DT);
        check((w.stats.contacts > 0) == cases[i].expect && (w.bodies[b].xf.t[0] > 1.5) == cases[i].expect &&
                  w.bodies[a].xf.t[0] <= 0.0,
              "(b) group/mask: overlapping spheres in groups 1 and 2, %s: %d contact(s), %s", cases[i].label,
              w.stats.contacts, cases[i].expect ? "pushed apart" : "left overlapping");
        rv_phys_free(&w);
    }
}

/* ------------------------------------------------------------------ the real rig */

typedef struct Rig {
    RvScene scene;
    RvSim sim;
    RvPhysRig pr;
    RvDemo demo;
    RvMotion motion;
    int have_motion;
    int skirt[512], skirt_count;
    int legs[32], leg_count;
} Rig;

static void motion_drive(RvSim *sim, void *user) {
    rv_motion_apply((const RvMotion *)user, &sim->rig, sim->time);
}

static int rig_open(Rig *r, int collisions, PmxError *err) {
    RvPhysParams p;
    int i;
    memset(r, 0, sizeof *r);
    if (rv_scene_init_models(&r->scene, &robin_catalog, "body", err) != 0) return -1;
    if (rv_sim_init(&r->sim, &r->scene, err) != 0) return -1;
    rv_phys_params_default(&p);
    p.collisions = collisions;
    if (rv_physrig_init(&r->pr, &r->sim.rig, r->sim.rig.main_model, &p, err) != 0) return -1;
    rv_sim_set_physics(&r->sim, &r->pr);
    for (i = 0; i < r->pr.body_count; i++) {
        const PmxRigidBody *rb = &r->pr.pmx->rigid_bodies[i];
        if (rb->group == 6 && rb->shape == PMX_SHAPE_BOX && rb->physics_mode != PMX_PHYSICS_FOLLOW_BONE && r->skirt_count < 512)
            r->skirt[r->skirt_count++] = i;
        /* leg stand-ins: the follow-bone capsules on the legs (names with U+8DB3 "foot/leg" or
           U+3072 U+3056 "knee") */
        if (rb->physics_mode == PMX_PHYSICS_FOLLOW_BONE && rb->shape == PMX_SHAPE_CAPSULE && r->leg_count < 32 &&
            (strstr(rb->name, "\350\266\263") || strstr(rb->name, "\343\201\262\343\201\226")))
            r->legs[r->leg_count++] = i;
    }
    return 0;
}

static void rig_close(Rig *r) {
    if (r->have_motion) rv_motion_free(&r->motion);
    rv_physrig_free(&r->pr);
    rv_sim_free(&r->sim);
    rv_scene_free(&r->scene);
}

/* deepest penetration of a skirt box into a leg stand-in, as they stand */
static double skirt_penetration(const Rig *r, int *which_skirt, int *which_leg) {
    double best = 0.0;
    int i, k;
    for (i = 0; i < r->skirt_count; i++)
        for (k = 0; k < r->leg_count; k++) {
            const RvPhysBody *a = &r->pr.world.bodies[r->skirt[i]], *b = &r->pr.world.bodies[r->legs[k]];
            RvPhysContactOut out[8];
            int n, j, ax;
            for (ax = 0; ax < 3; ax++)
                if (a->aabb_min[ax] > b->aabb_max[ax] + 1.0 || b->aabb_min[ax] > a->aabb_max[ax] + 1.0) break;
            if (ax < 3) continue;
            n = rv_phys_collide(&r->pr.world, r->skirt[i], r->legs[k], out, 8);
            for (j = 0; j < n; j++)
                if (-out[j].distance > best) {
                    best = -out[j].distance;
                    if (which_skirt) *which_skirt = r->skirt[i];
                    if (which_leg) *which_leg = r->legs[k];
                }
        }
    return best;
}

typedef struct RunStats {
    long long steps;
    int finite;
    double max_speed, max_stray;
    double worst_lin, worst_ang, worst_lin_t, worst_ang_t;
    int worst_lin_joint, worst_ang_joint;
    double settle_t;        /* last step time (after `quiet_from`) at which some dynamic body was more than 0.01
                               units from where it was 1 s before */
    double end_speed;
    int end_body;           /* the fastest dynamic body at the end */
    int preloaded;          /* joints outside their limits already at reset (the model's design) */
    double pre_worst, pre_end; /* largest excess of those at reset, and at the end */
    double drift;           /* largest move of a dynamic body over the last `drift_window` seconds */
    double skirt_pen, skirt_pen_t;
    int skirt_body, leg_body;
    double collide_s, solve_s, pose_s, writeback_s;
    int max_contacts, max_pairs, max_rows;
    int filter_ok;          /* every manifold pair passes the group/mask filter and has a dynamic body */
} RunStats;

static void check_manifolds(const RvPhysWorld *w, int *ok) {
    int m;
    for (m = 0; m < w->manifold_count; m++) {
        const RvPhysBody *a = &w->bodies[w->manifolds[m].a], *b = &w->bodies[w->manifolds[m].b];
        if (!((a->group & b->mask) && (b->group & a->mask)) || (a->inv_mass == 0.0 && b->inv_mass == 0.0)) *ok = 0;
    }
}

/* Run the rig from t = 0 to `seconds` with the given driver, physics reset in the frame-0 pose. */
static void rig_run(Rig *r, RvSimDriver drv, void *user, double seconds, double quiet_from, double drift_window,
                    int measure_skirt, RunStats *st) {
    RvSim *sim = &r->sim;
    RvPhysWorld *w = &r->pr.world;
    const RvSkel *s = &sim->rig.models[r->pr.model].skel;
    unsigned char *pre;
    double *ring, *snap = NULL, c0 = w->stats.collide_s, s0 = w->stats.solve_s, p0 = sim->pose_s, t_drift = seconds - drift_window;
    long long target = (long long)floor(seconds / RV_SIM_STEP + 1e-6);
    int i, j;
    memset(st, 0, sizeof *st);
    st->finite = 1;
    st->filter_ok = 1;
    st->settle_t = 0.0;
    snap = (double *)calloc((size_t)r->pr.body_count * 3 + 3, sizeof(double));
    ring = (double *)calloc((size_t)r->pr.body_count * 3 * 120 + 3, sizeof(double));
    sim->driver = drv;
    sim->driver_user = user;
    rv_rig_reset_pose(&sim->rig);
    sim->steps = 0;
    rv_sim_set_time(sim, 0.0);
    rv_sim_reset_physics(sim);
    pre = (unsigned char *)calloc((size_t)w->joint_count + 1, 1);
    for (j = 0; j < w->joint_count; j++) {
        double le, ae;
        rv_phys_joint_measure(w, j, NULL, NULL, &le, &ae);
        if (le > 1e-4 || ae > 1e-4) {
            pre[j] = 1;
            st->preloaded++;
            if (le > st->pre_worst) st->pre_worst = le;
        }
    }
    while (sim->steps < target) {
        double maxv = 0.0;
        int maxb = 0;
        rv_sim_step(sim);
        st->steps++;
        for (i = 0; i < w->body_count; i++) {
            const RvPhysBody *b = &w->bodies[i];
            RvXform rigid;
            double v;
            if (b->inv_mass == 0.0) continue;
            if (!finite3(b->xf.t) || !finite3(b->v) || !finite3(b->w)) st->finite = 0;
            v = sqrt(b->v[0] * b->v[0] + b->v[1] * b->v[1] + b->v[2] * b->v[2]);
            if (v > maxv) {
                maxv = v;
                maxb = i;
            }
            rv_xf_mul(&rigid, &s->world[r->pr.bone[i]], &r->pr.offset[i]);
            if (dist3(rigid.t, b->xf.t) > st->max_stray) st->max_stray = dist3(rigid.t, b->xf.t);
        }
        if (maxv > st->max_speed) st->max_speed = maxv;
        if (ring) {
            double *slot = ring + (size_t)(st->steps % 120) * 3 * (size_t)w->body_count, maxd = 0.0;
            for (i = 0; i < w->body_count; i++) {
                if (w->bodies[i].inv_mass == 0.0) continue;
                if (st->steps > 120 && dist3(slot + 3 * i, w->bodies[i].xf.t) > maxd) maxd = dist3(slot + 3 * i, w->bodies[i].xf.t);
                memcpy(slot + 3 * i, w->bodies[i].xf.t, sizeof(double) * 3);
            }
            if (sim->time > quiet_from + 1e-9 && (st->steps <= 120 || maxd > 0.01)) st->settle_t = sim->time;
        }
        st->end_speed = maxv;
        st->end_body = maxb;
        for (j = 0; j < w->joint_count; j++) {
            double le, ae;
            rv_phys_joint_measure(w, j, NULL, NULL, &le, &ae);
            if (pre[j]) {
                if (sim->steps == target && le > st->pre_end) st->pre_end = le;
                continue;
            }
            if (le > st->worst_lin) {
                st->worst_lin = le;
                st->worst_lin_joint = j;
                st->worst_lin_t = sim->time;
            }
            if (ae > st->worst_ang) {
                st->worst_ang = ae;
                st->worst_ang_joint = j;
                st->worst_ang_t = sim->time;
            }
        }
        if (w->stats.contacts > st->max_contacts) st->max_contacts = w->stats.contacts;
        if (w->stats.pairs > st->max_pairs) st->max_pairs = w->stats.pairs;
        if (w->stats.rows > st->max_rows) st->max_rows = w->stats.rows;
        check_manifolds(w, &st->filter_ok);
        if (snap && fabs(sim->time - t_drift) < 0.5 * RV_SIM_STEP)
            for (i = 0; i < w->body_count; i++) memcpy(snap + 3 * i, w->bodies[i].xf.t, sizeof(double) * 3);
        if (measure_skirt && sim->steps % 4 == 0) {
            int sb = -1, lb = -1;
            double pen = skirt_penetration(r, &sb, &lb);
            if (pen > st->skirt_pen) {
                st->skirt_pen = pen;
                st->skirt_pen_t = sim->time;
                st->skirt_body = sb;
                st->leg_body = lb;
            }
        }
    }
    if (snap && drift_window > 0.0)
        for (i = 0; i < w->body_count; i++)
            if (w->bodies[i].inv_mass != 0.0 && dist3(snap + 3 * i, w->bodies[i].xf.t) > st->drift)
                st->drift = dist3(snap + 3 * i, w->bodies[i].xf.t);
    free(snap);
    free(ring);
    free(pre);
    {
        /* the write-back hook alone (bodies into bones), averaged over 20 evaluations */
        RvSkel *bs = &sim->rig.models[r->pr.model].skel;
        double tw = 0.0;
        int k;
        for (k = 0; k < 20; k++) {
            double t0;
            rv_skel_begin(bs);
            t0 = pmx_fs_seconds();
            rv_physrig_writeback(&sim->rig, &r->pr);
            tw += pmx_fs_seconds() - t0;
            rv_skel_finish(bs);
        }
        st->writeback_s = tw / 20.0;
    }
    st->collide_s = w->stats.collide_s - c0;
    st->solve_s = w->stats.solve_s - s0;
    st->pose_s = sim->pose_s - p0;
}

static void report_run(const Rig *r, const char *stage, const char *label, const RunStats *st, double seconds,
                       double quiet_from, int collisions) {
    const PmxModel *m = r->pr.pmx;
    double per = st->steps ? 1000.0 / (double)st->steps : 0.0;
    int settled = st->settle_t < seconds - 1.0 + 1e-9;
    check(st->finite && st->max_stray < 25.0 && st->max_speed < 2000.0 && st->worst_lin < 2.0 && st->filter_ok,
          "%s %s, %.0f s (%lld steps), collisions %s: all finite; largest dynamic speed %.2f units/s; farthest a body "
          "strays from its bone-rigid placement %.3f; worst joint separation %.4f (joint %d %s at %.2f s); worst "
          "angle past a limit %.4f rad (joint %d %s at %.2f s)",
          stage, label, seconds, st->steps, collisions ? "on" : "off", st->max_speed, st->max_stray, st->worst_lin,
          st->worst_lin_joint, m->joints[st->worst_lin_joint].name, st->worst_lin_t, st->worst_ang, st->worst_ang_joint,
          m->joints[st->worst_ang_joint].name, st->worst_ang_t);
    if (quiet_from >= seconds - 1.0)
        note("the pose keeps moving to the end, so settling is not measured");
    else if (settled)
        note("settled at %.3f s, %.2f s after the pose stopped changing at %.2f s: from then on no dynamic body is "
             "more than 0.01 units from where it was 1 s before",
             st->settle_t, st->settle_t > quiet_from ? st->settle_t - quiet_from : 0.0, quiet_from);
    else
        note("not settled by the end (the pose stopped changing at %.2f s): some dynamic body still moves more than "
             "0.01 units per second at %.2f s", quiet_from, seconds);
    note("largest dynamic speed at the end %.4f units/s (%s)", st->end_speed, m->rigid_bodies[st->end_body].name);
    if (st->preloaded)
        note("%d joints start outside their limits by the model's design (largest excess %.3f at reset, %.4f at the "
             "end); the separation above leaves them out", st->preloaded, st->pre_worst, st->pre_end);
    if (st->drift > 0.0) note("drift: largest move of a dynamic body over the last stretch %.2e units", st->drift);
    if (collisions)
        note("contacts: up to %d points, %d filtered pairs; every manifold passes the group/mask filter: %s",
             st->max_contacts, st->max_pairs, st->filter_ok ? "yes" : "NO");
    if (st->skirt_pen > 0.0 || st->skirt_body)
        note("deepest skirt-into-leg penetration %.4f units (%s into %s at %.2f s)", st->skirt_pen,
             m->rigid_bodies[st->skirt_body].name, m->rigid_bodies[st->leg_body].name, st->skirt_pen_t);
    note("time per step: pose %.3f ms, collision %.3f ms, solve %.3f ms (%d joint rows)", st->pose_s * per,
         st->collide_s * per, st->solve_s * per, st->max_rows);
}

/* stage (a) on the rig: reset, joint frames, follow bodies, write-back */
static void rig_sync_checks(Rig *r) {
    RvSim *sim = &r->sim;
    RvPhysWorld *w = &r->pr.world;
    RvSkel *s = &sim->rig.models[r->pr.model].skel;
    const PmxModel *m = r->pr.pmx;
    double worst_place = 0.0, worst_rot = 0.0, worst_lin = 0.0, worst_ang = 0.0, worst_bone = 0.0;
    int i, j, k, worst_body = 0, follow_bad = 0, write_bad = 0, b;
    RvXform *fk;
    sim->driver = NULL;
    rv_rig_reset_pose(&sim->rig);
    sim->steps = 0;
    rv_sim_set_time(sim, 0.0);
    rv_sim_reset_physics(sim);
    for (i = 0; i < w->body_count; i++) {
        const PmxRigidBody *rb = &m->rigid_bodies[i];
        double e[3], R[9], p[3];
        for (k = 0; k < 3; k++) {
            e[k] = rb->rotation[k];
            p[k] = rb->position[k];
        }
        rv_phys_euler_mmd(R, e);
        if (dist3(p, w->bodies[i].xf.t) > worst_place) {
            worst_place = dist3(p, w->bodies[i].xf.t);
            worst_body = i;
        }
        for (k = 0; k < 9; k++)
            if (fabs(R[k] - w->bodies[i].xf.r[k]) > worst_rot) worst_rot = fabs(R[k] - w->bodies[i].xf.r[k]);
    }
    check(worst_place < 1e-9 && worst_rot < 1e-12,
          "(a) rig reset in the rest pose: all %d bodies at their PMX placements (position %.1e, rotation %.1e; body %d)",
          w->body_count, worst_place, worst_rot, worst_body);
    for (j = 0; j < w->joint_count; j++) {
        double lin[3], ang[3];
        rv_phys_joint_measure(w, j, lin, ang, NULL, NULL);
        for (k = 0; k < 3; k++) {
            if (fabs(lin[k]) > worst_lin) worst_lin = fabs(lin[k]);
            if (fabs(ang[k]) > worst_ang) worst_ang = fabs(ang[k]);
        }
    }
    check(worst_lin < 1e-6 && worst_ang < 1e-6,
          "(a) rig at rest: every one of the %d joints has its two frames together (offset %.1e, angle %.1e)",
          w->joint_count, worst_lin, worst_ang);
    /* write-back at reset gives the plain FK pose */
    fk = (RvXform *)malloc(sizeof(RvXform) * (size_t)s->bone_count);
    rv_skel_evaluate(s);
    memcpy(fk, s->world, sizeof(RvXform) * (size_t)s->bone_count);
    rv_rig_evaluate(&sim->rig, rv_physrig_writeback, &r->pr);
    for (b = 0; b < s->bone_count; b++) {
        if (dist3(fk[b].t, s->world[b].t) > worst_bone) worst_bone = dist3(fk[b].t, s->world[b].t);
        for (k = 0; k < 9; k++)
            if (fabs(fk[b].r[k] - s->world[b].r[k]) > worst_bone) worst_bone = fabs(fk[b].r[k] - s->world[b].r[k]);
    }
    check(worst_bone < 1e-9, "(a) write-back right after reset gives the rest pose again: %d bones (%d written by a "
                             "body) within %.1e of plain FK", s->bone_count, r->pr.writer_count, worst_bone);
    /* a few steps of a moving pose: follow bodies exactly at bone o offset; written bones exactly from bodies */
    {
        RvMotion mo;
        PmxError err;
        static const char text[] = "length\t30\nframe\t0\nbone\t\xe3\x82\xbb\xe3\x83\xb3\xe3\x82\xbf\xe3\x83\xbc\t0\t0\t0\t0\t0\t0\t1\n"
                                   "frame\t30\nbone\t\xe3\x82\xbb\xe3\x83\xb3\xe3\x82\xbf\xe3\x83\xbc\t2\t-1\t0\t0\t0.258819\t0\t0.965926\n";
        if (rv_motion_parse(text, sizeof text - 1, "probe", &mo, &err) != 0 || rv_motion_bind(&mo, &sim->rig, &err) != 0) {
            check(0, "probe motion: %s", err.message);
        } else {
            sim->driver = motion_drive;
            sim->driver_user = &mo;
            rv_rig_reset_pose(&sim->rig);
            sim->steps = 0;
            rv_sim_set_time(sim, 0.0);
            rv_sim_reset_physics(sim);
            for (k = 0; k < 60; k++) {
                rv_sim_step(sim);
                for (i = 0; i < w->body_count; i++)
                    if (r->pr.mode[i] == PMX_PHYSICS_FOLLOW_BONE) {
                        RvXform x;
                        rv_xf_mul(&x, &s->world[r->pr.bone[i]], &r->pr.offset[i]);
                        if (memcmp(&x, &w->bodies[i].xf, sizeof x) != 0) follow_bad++;
                    }
            }
            rv_sim_write_poses(sim);
            for (i = 0; i < w->body_count; i++) {
                RvXform x;
                int bb = r->pr.bone[i], p = m->bones[bb].parent;
                if (!r->pr.writes[i]) continue;
                rv_xf_mul(&x, &w->bodies[i].xf, &r->pr.offset_inv[i]);
                if (r->pr.mode[i] == PMX_PHYSICS_DYNAMIC_BONE_ALIGNED) {
                    double t[3];
                    if (p >= 0)
                        rv_xf_apply(t, &s->world[p], s->loc_t[bb]);
                    else
                        memcpy(t, s->loc_t[bb], sizeof t);
                    if (memcmp(x.r, s->world[bb].r, sizeof x.r) != 0 || dist3(t, s->world[bb].t) > 1e-12) write_bad++;
                } else if (memcmp(&x, &s->world[bb], sizeof x) != 0) {
                    write_bad++;
                }
            }
            check(follow_bad == 0, "(a) follow-bone bodies (%d) sit exactly at bone o offset after each of 60 steps of a "
                                   "moving centre (%d mismatches)", r->pr.follow_count, follow_bad);
            check(write_bad == 0,
                  "(a) write-back: each of the %d written bones is body o offset^-1 (mode 1), or its body's rotation with "
                  "the bone's own offset from its moved parent (mode 2); %d mismatches", r->pr.writer_count, write_bad);
            sim->driver = NULL;
            rv_motion_free(&mo);
        }
    }
    free(fk);
}

/* when the motion stops changing: the frame of the last block that differs from the one before */
static double motion_stops(const RvMotion *mo) {
    int b, k, last = 0;
    for (b = 1; b < mo->block_count; b++)
        for (k = 0; k < mo->track_count; k++) {
            const RvPoseEntry *e0 = mo->value[(size_t)(b - 1) * mo->track_count + k], *e1 = mo->value[(size_t)b * mo->track_count + k];
            if (!e0 || !e1) {
                if (e0 != e1) last = b;
                continue;
            }
            if (memcmp(e0->t, e1->t, sizeof e0->t) != 0 || memcmp(e0->q, e1->q, sizeof e0->q) != 0 ||
                e0->weight != e1->weight || e0->on != e1->on)
                last = b;
        }
    return mo->block_frame[last] / RV_MOTION_FPS;
}

static const char *const kMotions[5] = {"m0_settle", "m1_shift", "m2_turn", "m3_crouch", "m4_headshake"};

static void rig_runs(const char *stage, int collisions, const char *motions_dir, int full, RunStats *crouch_out,
                     RunStats *timing_out) {
    Rig r;
    PmxError err;
    RunStats st;
    int i;
    if (rig_open(&r, collisions, &err) != 0) {
        check(0, "%s rig: %s", stage, err.message);
        return;
    }
    if (!collisions) rig_sync_checks(&r);
    if (motions_dir) {
        for (i = 0; i < 5; i++) {
            char path[1024];
            RvMotion mo;
            double last_key, run_s;
            snprintf(path, sizeof path, "%s/%s.motion.txt", motions_dir, kMotions[i]);
            if (rv_motion_load(path, &mo, &err) != 0 || rv_motion_bind(&mo, &r.sim.rig, &err) != 0) {
                check(0, "%s %s", stage, err.message);
                continue;
            }
            /* the run goes on for a while holding the last pose, to see the rig settle */
            last_key = motion_stops(&mo);
            run_s = mo.length / RV_MOTION_FPS + (full ? 5.0 : 2.0);
            rig_run(&r, motion_drive, &mo, run_s, last_key, 0.0, i == 3, &st);
            report_run(&r, stage, kMotions[i], &st, run_s, last_key, collisions);
            if (i == 3 && crouch_out) *crouch_out = st;
            rv_motion_free(&mo);
        }
    }
    rig_run(&r, NULL, NULL, full ? 60.0 : 5.0, 0.0, full ? 30.0 : 2.0, 0, &st);
    report_run(&r, stage, "rest pose", &st, full ? 60.0 : 5.0, 0.0, collisions);
    if (timing_out && full) *timing_out = st;
    if (full) {
        rv_demo_init(&r.demo, &r.sim.rig);
        rig_run(&r, rv_demo_drive, &r.demo, 30.0, 30.0, 0.0, 0, &st);
        report_run(&r, stage, "demo (--demo)", &st, 30.0, 30.0, collisions);
        if (timing_out) *timing_out = st;
    }
    rig_close(&r);
}

/* two fresh runs of m1 give byte-identical bodies and bones */
static void rig_determinism(const char *motions_dir, int collisions) {
    Rig r1, r2;
    PmxError err;
    RvMotion m1, m2;
    RunStats st;
    char path[1024];
    int same_bodies, same_bones;
    snprintf(path, sizeof path, "%s/m1_shift.motion.txt", motions_dir);
    if (rig_open(&r1, collisions, &err) != 0 || rig_open(&r2, collisions, &err) != 0 || rv_motion_load(path, &m1, &err) != 0 ||
        rv_motion_load(path, &m2, &err) != 0 || rv_motion_bind(&m1, &r1.sim.rig, &err) != 0 ||
        rv_motion_bind(&m2, &r2.sim.rig, &err) != 0) {
        check(0, "determinism: %s", err.message);
        return;
    }
    rig_run(&r1, motion_drive, &m1, 3.0, 0.0, 0.0, 0, &st);
    rig_run(&r2, motion_drive, &m2, 3.0, 0.0, 0.0, 0, &st);
    same_bodies = memcmp(r1.pr.world.bodies, r2.pr.world.bodies, sizeof(RvPhysBody) * (size_t)r1.pr.body_count) == 0;
    same_bones = memcmp(r1.sim.rig.models[0].skel.world, r2.sim.rig.models[0].skel.world,
                        sizeof(RvXform) * (size_t)r1.sim.rig.models[0].skel.bone_count) == 0;
    check(same_bodies && same_bones, "determinism (collisions %s): two separate 3 s runs of m1_shift end with "
                                     "byte-identical bodies (%s) and bones (%s)",
          collisions ? "on" : "off", same_bodies ? "yes" : "no", same_bones ? "yes" : "no");
    rv_motion_free(&m1);
    rv_motion_free(&m2);
    rig_close(&r1);
    rig_close(&r2);
}

static int phystest_main(int argc, char **argv) {
    const char *motions = NULL, *stage = "ab", *rig = "quick";
    int i, full;
    RunStats crouch_off, crouch_on, timing;
    memset(&crouch_off, 0, sizeof crouch_off);
    memset(&crouch_on, 0, sizeof crouch_on);
    memset(&timing, 0, sizeof timing);
    for (i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--motions") == 0 && i + 1 < argc)
            motions = argv[++i];
        else if (strcmp(argv[i], "--stage") == 0 && i + 1 < argc)
            stage = argv[++i];
        else if (strcmp(argv[i], "--rig") == 0 && i + 1 < argc)
            rig = argv[++i];
        else {
            fprintf(stderr, "usage: rv_phystest [--stage a|b] [--motions DIR] [--rig quick|full|none]\n");
            return 2;
        }
    }
    full = strcmp(rig, "full") == 0;
    if (strchr(stage, 'a')) {
        printf("== stage (a): bodies, joints, solver, bone sync; collision detection off\n");
        kat_free_fall();
        kat_damping_one();
        kat_additional_damping();
        kat_pendulum();
        kat_angular_limit();
        kat_free_axes();
        kat_springs();
        kat_heavy_light();
        kat_conventions();
        kat_inertia();
        kat_kinematic();
        if (strcmp(rig, "none") != 0) rig_runs("(a) rig", 0, motions, full, &crouch_off, NULL);
    }
    if (strchr(stage, 'b')) {
        RvXform x;
        printf("== stage (b): collision detection and contacts\n");
        kat_pairs();
        xf_at(&x, 0.0, 0.5, 0.0);
        kat_resting(RV_PHYS_BOX, 0.5, 0.5, 0.5, &x, 0.5, "a box (0.5)");
        xf_at(&x, 0.0, 0.5, 0.0);
        kat_resting(RV_PHYS_SPHERE, 0.5, 0.0, 0.0, &x, 0.5, "a sphere (r 0.5)");
        xf_axis_angle(&x, 0.0, 0.0, 1.0, PI / 2, 0.0, 0.5, 0.0);
        kat_resting(RV_PHYS_CAPSULE, 0.5, 2.0, 0.0, &x, 0.5, "a capsule lying down (r 0.5, h 2)");
        kat_filter();
        if (strcmp(rig, "none") != 0) {
            rig_runs("(b) rig", 1, motions, full, &crouch_on, &timing);
            if (motions && crouch_off.steps)
                check(crouch_on.skirt_pen <= crouch_off.skirt_pen + 1e-9,
                      "(b) crouch: the skirt goes into the leg stand-ins at most %.4f units with collisions, %.4f without",
                      crouch_on.skirt_pen, crouch_off.skirt_pen);
        }
    }
    if (full && motions) {
        rig_determinism(motions, 0);
        rig_determinism(motions, 1);
    }
    if (timing.steps) {
        double per = 1000.0 / (double)timing.steps;
        printf("timing (demo, collisions on, single thread): per 1/120 s step pose %.3f ms + collision %.3f ms + solve "
               "%.3f ms = %.3f ms; per rendered frame at 60 fps (2 steps and one write-back of the bodies into the "
               "bones): %.3f ms = collision %.3f + solve %.3f + posing for the steps %.3f + write-back %.3f "
               "(skinning and drawing not included)\n",
               timing.pose_s * per, timing.collide_s * per, timing.solve_s * per,
               (timing.pose_s + timing.collide_s + timing.solve_s) * per,
               2.0 * (timing.pose_s + timing.collide_s + timing.solve_s) * per + timing.writeback_s * 1000.0,
               2.0 * timing.collide_s * per, 2.0 * timing.solve_s * per, 2.0 * timing.pose_s * per,
               timing.writeback_s * 1000.0);
    }
    printf("%s\n", g_fail ? "phystest: FAILED" : "phystest: all passed");
    return g_fail ? 1 : 0;
}

PMX_DEFINE_UTF8_MAIN(phystest_main)
