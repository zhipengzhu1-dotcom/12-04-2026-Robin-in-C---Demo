/*
 * rv_phys.c - bodies, spring 6DOF joints, the sequential-impulse solver and the step sequence of
 * Bullet 2.75 (see rv_phys.h). Collision detection is in rv_phys_collide.c.
 *
 * Ported closely from Bullet 2.75 (zlib licence, (c) Erwin Coumans), written anew in C:
 *   btRigidBody::integrateVelocities, applyDamping, setDamping, setMassProps, updateInertiaTensor
 *   btTransformUtil::integrateTransform, calculateVelocity, calculateDiffAxisAngle
 *   btMatrix3x3::getRotation / setRotation, btQuaternion product, btPlaneSpace1
 *   btGeneric6DofConstraint: calculateTransforms, matrixToEulerXYZ, calculateAngleInfo,
 *     btAdjustAngleToLimits, testLimitValue (both motors), get_limit_motor_info2, getMotorFactor
 *   btGeneric6DofSpringConstraint::internalUpdateSprings
 *   btSequentialImpulseConstraintSolver: convertJoints, convertContact, addFrictionConstraint,
 *     resolveSingleConstraintRowGeneric / LowerLimit, the iteration order, writeback
 *   btDiscreteDynamicsWorld::stepSimulation / internalSingleStepSimulation order
 *   btBoxShape / btSphereShape / btCapsuleShape::calculateLocalInertia
 */
#include <stdlib.h>
#include <string.h>
#include "pmx_fs.h"
#include "rv_phys_int.h"
#include "rv_util.h"

/* ------------------------------------------------------------------ scratch */

typedef struct RvRow {
    int sa, sb;             /* solver bodies (body index if dynamic), -1 = Bullet's fixed body */
    double n[3];            /* m_contactNormal: linear Jacobian of A (B gets -n) */
    double r1xn[3], r2xn[3];/* angular Jacobians of A and B */
    double ang_a[3], ang_b[3]; /* I^-1 times them */
    double ima, imb;        /* inverse masses */
    double jac;             /* m_jacDiagABInv */
    double rhs, cfm, lo, hi, impulse;
    double friction;        /* friction rows */
    int contact;            /* friction rows: their contact row */
    RvPhysContact *cp;      /* contact rows: the manifold point */
} RvRow;

void *rvp_grow(void **p, int *cap, int need, size_t elem) {
    if (need > *cap) {
        int ncap = *cap ? *cap : 64;
        void *np;
        while (ncap < need) ncap *= 2;
        np = realloc(*p, elem * (size_t)ncap);
        if (!np) return NULL;
        *p = np;
        *cap = ncap;
    }
    return *p;
}

/* ------------------------------------------------------------------ small math */

void rvp_plane_space(const double n[3], double p[3], double q[3]) {
    if (fabs(n[2]) > 0.7071067811865475244) {
        double a = n[1] * n[1] + n[2] * n[2], k = 1.0 / sqrt(a);
        p[0] = 0.0;
        p[1] = -n[2] * k;
        p[2] = n[1] * k;
        q[0] = a * k;
        q[1] = -n[0] * p[2];
        q[2] = n[0] * p[1];
    } else {
        double a = n[0] * n[0] + n[1] * n[1], k = 1.0 / sqrt(a);
        p[0] = -n[1] * k;
        p[1] = n[0] * k;
        p[2] = 0.0;
        q[0] = -n[2] * p[1];
        q[1] = n[2] * p[0];
        q[2] = a * k;
    }
}

static void m3_mul(double o[9], const double a[9], const double b[9]) {
    double t[9];
    int i, j;
    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++) t[3 * i + j] = a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j];
    memcpy(o, t, sizeof t);
}

/* a^T b */
static void m3_tmul(double o[9], const double a[9], const double b[9]) {
    double t[9];
    int i, j;
    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++) t[3 * i + j] = a[i] * b[j] + a[3 + i] * b[3 + j] + a[6 + i] * b[6 + j];
    memcpy(o, t, sizeof t);
}

/* a b^T */
static void m3_mult(double o[9], const double a[9], const double b[9]) {
    double t[9];
    int i, j;
    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++) t[3 * i + j] = a[3 * i] * b[3 * j] + a[3 * i + 1] * b[3 * j + 1] + a[3 * i + 2] * b[3 * j + 2];
    memcpy(o, t, sizeof t);
}

/* btMatrix3x3::getRotation (x, y, z, w) */
static void m3_get_rotation(const double m[9], double q[4]) {
    double trace = m[0] + m[4] + m[8];
    if (trace > 0.0) {
        double s = sqrt(trace + 1.0);
        q[3] = s * 0.5;
        s = 0.5 / s;
        q[0] = (m[7] - m[5]) * s;
        q[1] = (m[2] - m[6]) * s;
        q[2] = (m[3] - m[1]) * s;
    } else {
        int i = m[0] < m[4] ? (m[4] < m[8] ? 2 : 1) : (m[0] < m[8] ? 2 : 0);
        int j = (i + 1) % 3, k = (i + 2) % 3;
        double s = sqrt(m[4 * i] - m[4 * j] - m[4 * k] + 1.0);
        q[i] = s * 0.5;
        s = 0.5 / s;
        q[3] = (m[3 * k + j] - m[3 * j + k]) * s;
        q[j] = (m[3 * j + i] + m[3 * i + j]) * s;
        q[k] = (m[3 * k + i] + m[3 * i + k]) * s;
    }
}

/* btMatrix3x3::setRotation */
static void m3_set_rotation(double m[9], const double q[4]) {
    double d = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3], s = 2.0 / d;
    double xs = q[0] * s, ys = q[1] * s, zs = q[2] * s;
    double wx = q[3] * xs, wy = q[3] * ys, wz = q[3] * zs;
    double xx = q[0] * xs, xy = q[0] * ys, xz = q[0] * zs;
    double yy = q[1] * ys, yz = q[1] * zs, zz = q[2] * zs;
    m[0] = 1.0 - (yy + zz);
    m[1] = xy - wz;
    m[2] = xz + wy;
    m[3] = xy + wz;
    m[4] = 1.0 - (xx + zz);
    m[5] = yz - wx;
    m[6] = xz - wy;
    m[7] = yz + wx;
    m[8] = 1.0 - (xx + yy);
}

/* btQuaternion operator*(a, b) */
static void q_mul_bt(double o[4], const double a[4], const double b[4]) {
    double x = a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1];
    double y = a[3] * b[1] + a[1] * b[3] + a[2] * b[0] - a[0] * b[2];
    double z = a[3] * b[2] + a[2] * b[3] + a[0] * b[1] - a[1] * b[0];
    double w = a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2];
    o[0] = x;
    o[1] = y;
    o[2] = z;
    o[3] = w;
}

/* btTransformUtil::integrateTransform (exponential map) */
static void integrate_transform(const RvXform *cur, const double v[3], const double w[3], double dt, RvXform *out) {
    double axis[3], ang = v3_len(w), dorn[4], orn0[4], orn[4], n;
    const double threshold = 0.5 * RVP_HALF_PI; /* ANGULAR_MOTION_THRESHOLD */
    v3_mad(out->t, cur->t, v, dt);
    if (ang * dt > threshold) ang = threshold / dt;
    if (ang < 0.001)
        v3_scale(axis, w, 0.5 * dt - (dt * dt * dt) * 0.020833333333 * ang * ang);
    else
        v3_scale(axis, w, sin(0.5 * ang * dt) / ang);
    dorn[0] = axis[0];
    dorn[1] = axis[1];
    dorn[2] = axis[2];
    dorn[3] = cos(ang * dt * 0.5);
    m3_get_rotation(cur->r, orn0);
    q_mul_bt(orn, dorn, orn0);
    n = sqrt(orn[0] * orn[0] + orn[1] * orn[1] + orn[2] * orn[2] + orn[3] * orn[3]);
    orn[0] /= n;
    orn[1] /= n;
    orn[2] /= n;
    orn[3] /= n;
    m3_set_rotation(out->r, orn);
}

/* btTransformUtil::calculateVelocity */
static void calculate_velocity(const RvXform *x0, const RvXform *x1, double dt, double v[3], double w[3]) {
    double dmat[9], q[4], n, angle, axis[3], len2, c;
    v3_sub(v, x1->t, x0->t);
    v3_scale(v, v, 1.0 / dt);
    m3_mult(dmat, x1->r, x0->r); /* R1 R0^-1 */
    m3_get_rotation(dmat, q);
    n = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    q[0] /= n;
    q[1] /= n;
    q[2] /= n;
    q[3] /= n;
    c = q[3] < -1.0 ? -1.0 : q[3] > 1.0 ? 1.0 : q[3];
    angle = 2.0 * acos(c);
    v3_set(axis, q[0], q[1], q[2]);
    len2 = v3_len2(axis);
    if (len2 < RVP_EPSILON * RVP_EPSILON)
        v3_set(axis, 1.0, 0.0, 0.0);
    else
        v3_scale(axis, axis, 1.0 / sqrt(len2));
    v3_scale(w, axis, angle / dt);
}

static void update_inertia_world(RvPhysBody *b) {
    double s[9];
    int i, j;
    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++) s[3 * i + j] = b->xf.r[3 * i + j] * b->inv_inertia[j];
    m3_mult(b->inv_inertia_world, s, b->xf.r);
}

/* ------------------------------------------------------------------ public helpers */

void rv_phys_euler_mmd(double r[9], const double e[3]) {
    double cx = cos(e[0]), sx = sin(e[0]), cy = cos(e[1]), sy = sin(e[1]), cz = cos(e[2]), sz = sin(e[2]);
    double ry[9], rx[9], rz[9], t[9];
    ry[0] = cy, ry[1] = 0.0, ry[2] = sy, ry[3] = 0.0, ry[4] = 1.0, ry[5] = 0.0, ry[6] = -sy, ry[7] = 0.0, ry[8] = cy;
    rx[0] = 1.0, rx[1] = 0.0, rx[2] = 0.0, rx[3] = 0.0, rx[4] = cx, rx[5] = -sx, rx[6] = 0.0, rx[7] = sx, rx[8] = cx;
    rz[0] = cz, rz[1] = -sz, rz[2] = 0.0, rz[3] = sz, rz[4] = cz, rz[5] = 0.0, rz[6] = 0.0, rz[7] = 0.0, rz[8] = 1.0;
    m3_mul(t, ry, rx);
    m3_mul(r, t, rz);
}

/* btGetMatrixElem(mat, i) = mat[i % 3][i / 3]: row i % 3, column i / 3 */
#define ELEM(m, i) ((m)[3 * ((i) % 3) + (i) / 3])

void rv_phys_matrix_to_euler_xyz(const double m[9], double xyz[3]) {
    double fi = ELEM(m, 2);
    if (fi < 1.0) {
        if (fi > -1.0) {
            xyz[0] = atan2(-ELEM(m, 5), ELEM(m, 8));
            xyz[1] = asin(ELEM(m, 2));
            xyz[2] = atan2(-ELEM(m, 1), ELEM(m, 0));
        } else {
            xyz[0] = -atan2(ELEM(m, 3), ELEM(m, 4));
            xyz[1] = -RVP_HALF_PI;
            xyz[2] = 0.0;
        }
    } else {
        xyz[0] = atan2(ELEM(m, 3), ELEM(m, 4));
        xyz[1] = RVP_HALF_PI;
        xyz[2] = 0.0;
    }
}

void rv_phys_shape_inertia(int shape, const double size[3], double mass, double inertia[3]) {
    if (shape == RV_PHYS_SPHERE) {
        double e = 0.4 * mass * size[0] * size[0];
        v3_set(inertia, e, e, e);
    } else if (shape == RV_PHYS_BOX) {
        double lx = 2.0 * size[0], ly = 2.0 * size[1], lz = 2.0 * size[2];
        v3_set(inertia, mass / 12.0 * (ly * ly + lz * lz), mass / 12.0 * (lx * lx + lz * lz),
               mass / 12.0 * (lx * lx + ly * ly));
    } else {
        /* the box around the two end spheres, each side grown by the default margin */
        double r = size[0], hx = r, hy = r + 0.5 * size[1], hz = r;
        double lx = 2.0 * (hx + RVP_MARGIN), ly = 2.0 * (hy + RVP_MARGIN), lz = 2.0 * (hz + RVP_MARGIN);
        double x2 = lx * lx, y2 = ly * ly, z2 = lz * lz, sm = mass * 0.08333333;
        v3_set(inertia, sm * (y2 + z2), sm * (x2 + z2), sm * (x2 + y2));
    }
}

double rv_phys_shape_breaking(int shape, const double size[3]) {
    double h[3];
    if (shape == RV_PHYS_SPHERE)
        v3_set(h, size[0], size[0], size[0]);
    else if (shape == RV_PHYS_BOX)
        v3_copy(h, size);
    else
        v3_set(h, size[0] + RVP_MARGIN, size[0] + 0.5 * size[1] + RVP_MARGIN, size[0] + RVP_MARGIN);
    return v3_len(h) * 0.02; /* bounding-sphere radius of the local AABB times gContactThresholdFactor */
}

/* ------------------------------------------------------------------ world */

void rv_phys_params_default(RvPhysParams *p) {
    memset(p, 0, sizeof *p);
    v3_set(p->gravity, 0.0, -98.0, 0.0);
    p->iterations = 10;
    p->erp = 0.2;
    p->limit_erp = 0.5;
    p->warmstart = 0.85;
    p->collisions = 1;
    p->additional_damping = 1;
    p->ground = 0;
}

int rv_phys_init(RvPhysWorld *w, const RvPhysParams *p, PmxError *err) {
    memset(w, 0, sizeof *w);
    if (p)
        w->params = *p;
    else
        rv_phys_params_default(&w->params);
    w->scratch = (struct RvPhysScratch *)calloc(1, sizeof *w->scratch);
    if (!w->scratch) {
        rv_set_error(err, "out of memory");
        return -1;
    }
    return 0;
}

void rv_phys_free(RvPhysWorld *w) {
    if (w->scratch) {
        free(w->scratch->jrows);
        free(w->scratch->crows);
        free(w->scratch->frows);
        free(w->scratch->dv);
        free(w->scratch->order);
        free(w->scratch->pairs);
        free(w->scratch->mbuf);
        free(w->scratch);
    }
    free(w->bodies);
    free(w->joints);
    free(w->manifolds);
    memset(w, 0, sizeof *w);
}

static double clamp01(double v) { return v < 0.0 ? 0.0 : v > 1.0 ? 1.0 : v; }

int rv_phys_add_body(RvPhysWorld *w, const RvPhysBodyDesc *d, PmxError *err) {
    RvPhysBody *b;
    double inertia[3];
    int k;
    if (d->shape < 0 || d->shape > 2) {
        rv_set_error(err, "unknown shape %d", d->shape);
        return -1;
    }
    if (!rvp_grow((void **)&w->bodies, &w->body_cap, w->body_count + 1, sizeof *w->bodies)) {
        rv_set_error(err, "out of memory");
        return -1;
    }
    b = &w->bodies[w->body_count];
    memset(b, 0, sizeof *b);
    b->shape = d->shape;
    v3_copy(b->size, d->size);
    b->kinematic = d->kinematic;
    /* setMassProps: mass 0 (static or kinematic) gives inverse mass 0 and, as the inertia passed
       is then 0, inverse inertia 0 */
    if (d->mass != 0.0 && !d->kinematic) {
        b->inv_mass = 1.0 / d->mass;
        rv_phys_shape_inertia(d->shape, d->size, d->mass, inertia);
        for (k = 0; k < 3; k++) b->inv_inertia[k] = inertia[k] != 0.0 ? 1.0 / inertia[k] : 0.0;
    }
    b->lin_damping = clamp01(d->linear_damping);
    b->ang_damping = clamp01(d->angular_damping);
    b->restitution = d->restitution;
    b->friction = d->friction;
    b->group = d->group;
    b->mask = d->mask;
    b->xf = d->xf;
    b->prev = d->xf;
    b->breaking = rv_phys_shape_breaking(d->shape, d->size);
    update_inertia_world(b);
    rvp_body_aabb(b);
    return w->body_count++;
}

int rv_phys_add_joint(RvPhysWorld *w, const RvPhysJointDesc *d, PmxError *err) {
    RvPhysJoint *j;
    int k;
    if (d->body_a < 0 || d->body_a >= w->body_count || d->body_b < 0 || d->body_b >= w->body_count) {
        rv_set_error(err, "joint between bodies %d and %d of %d", d->body_a, d->body_b, w->body_count);
        return -1;
    }
    if (!rvp_grow((void **)&w->joints, &w->joint_cap, w->joint_count + 1, sizeof *w->joints)) {
        rv_set_error(err, "out of memory");
        return -1;
    }
    j = &w->joints[w->joint_count];
    memset(j, 0, sizeof *j);
    j->d = *d;
    /* enableSpring(i) only where the stiffness is not 0, as MMD tools (saba) do */
    for (k = 0; k < 6; k++) j->spring[k] = d->stiffness[k] != 0.0;
    return w->joint_count++;
}

void rv_phys_set_kinematic(RvPhysWorld *w, int body, const RvXform *xf) { w->bodies[body].xf = *xf; }

void rv_phys_place(RvPhysWorld *w, int body, const RvXform *xf) {
    RvPhysBody *b = &w->bodies[body];
    b->xf = *xf;
    b->prev = *xf;
    v3_set(b->v, 0.0, 0.0, 0.0);
    v3_set(b->w, 0.0, 0.0, 0.0);
    v3_set(b->force, 0.0, 0.0, 0.0);
    update_inertia_world(b);
    rvp_body_aabb(b);
}

void rv_phys_clear_contacts(RvPhysWorld *w) { w->manifold_count = 0; }

/* ------------------------------------------------------------------ joints */

typedef struct Limot {
    double lo, hi, pos, err, tv, maxf;
    int limit, motor;
} Limot;

/* btNormalizeAngle */
static double normalize_angle(double a) {
    a = fmod(a, RVP_2PI);
    if (a < -RVP_PI) return a + RVP_2PI;
    if (a > RVP_PI) return a - RVP_2PI;
    return a;
}

/* btAdjustAngleToLimits */
static double adjust_angle(double a, double lo, double hi) {
    if (lo >= hi) return a;
    if (a < lo) {
        double dlo = fabs(normalize_angle(lo - a)), dhi = fabs(normalize_angle(hi - a));
        return dlo < dhi ? a : a + RVP_2PI;
    }
    if (a > hi) {
        double dhi = fabs(normalize_angle(a - hi)), dlo = fabs(normalize_angle(a - lo));
        return dlo < dhi ? a - RVP_2PI : a;
    }
    return a;
}

/* btTypedConstraint::getMotorFactor */
static double motor_factor(double pos, double lo, double hi, double vel, double time_fact) {
    double lim = 1.0, dmax;
    if (lo > hi) return 1.0;
    if (lo == hi) return 0.0;
    dmax = vel / time_fact;
    if (dmax < 0.0) {
        if (pos >= lo && pos < lo - dmax)
            lim = (lo - pos) / dmax;
        else if (pos < lo)
            lim = 0.0;
        else
            lim = 1.0;
    } else if (dmax > 0.0) {
        if (pos <= hi && pos > hi - dmax)
            lim = (hi - pos) / dmax;
        else if (pos > hi)
            lim = 0.0;
        else
            lim = 1.0;
    } else {
        lim = 0.0;
    }
    return lim;
}

/* calculateTransforms + calculateLinearInfo + calculateAngleInfo */
static void joint_geometry(const RvPhysWorld *w, const RvPhysJoint *j, RvXform *ca, RvXform *cb, double lin[3],
                           double ang[3], double axis[3][3]) {
    double d[3], rel[9], a0[3], a2[3];
    rv_xf_mul(ca, &w->bodies[j->d.body_a].xf, &j->d.frame_a);
    rv_xf_mul(cb, &w->bodies[j->d.body_b].xf, &j->d.frame_b);
    v3_sub(d, cb->t, ca->t);
    m3_tmul_v(lin, ca->r, d);
    m3_tmul(rel, ca->r, cb->r);
    rv_phys_matrix_to_euler_xyz(rel, ang);
    if (axis) {
        m3_col(a0, cb->r, 0);
        m3_col(a2, ca->r, 2);
        v3_cross(axis[1], a2, a0);
        v3_cross(axis[0], axis[1], a2);
        v3_cross(axis[2], a0, axis[1]);
        v3_normalize(axis[0], axis[0]);
        v3_normalize(axis[1], axis[1]);
        v3_normalize(axis[2], axis[2]);
    }
}

/* btTranslationalLimitMotor::testLimitValue */
static void test_linear(Limot *m, double v) {
    m->pos = v;
    m->err = 0.0;
    m->limit = 0;
    if (m->lo > m->hi) return;
    if (v < m->lo) {
        m->limit = 2;
        m->err = v - m->lo;
    } else if (v > m->hi) {
        m->limit = 1;
        m->err = v - m->hi;
    }
}

/* testAngularLimitMotor: btAdjustAngleToLimits, then btRotationalLimitMotor::testLimitValue */
static void test_angular(Limot *m, double angle) {
    double a = adjust_angle(angle, m->lo, m->hi);
    m->pos = a;
    m->err = 0.0;
    m->limit = 0;
    if (m->lo > m->hi) return;
    if (a < m->lo) {
        m->limit = 1;
        m->err = a - m->lo;
    } else if (a > m->hi) {
        m->limit = 2;
        m->err = a - m->hi;
    }
}

static const double zero3[3] = {0.0, 0.0, 0.0};

/* Fill the parts of a row that depend on the bodies (convertJoints / convertContact): I^-1 J,
   the effective-mass inverse and the right-hand side from the velocity error. */
static void row_finish_joint(RvRow *r, const RvPhysBody *A, const RvPhysBody *B, double error) {
    double s, rel_vel, va, vb;
    const double *iwa = A->inv_inertia_world, *iwb = B->inv_inertia_world;
    m3_mul_v(r->ang_a, iwa, r->r1xn);
    m3_mul_v(r->ang_b, iwb, r->r2xn);
    r->ima = A->inv_mass;
    r->imb = B->inv_mass;
    s = r->ima * v3_dot(r->n, r->n);
    s += v3_dot(r->ang_a, r->r1xn);
    s += r->imb * v3_dot(r->n, r->n);
    s += v3_dot(r->ang_b, r->r2xn);
    r->jac = 1.0 / s;
    va = v3_dot(r->n, A->v) + v3_dot(r->r1xn, A->w);
    vb = -v3_dot(r->n, B->v) + v3_dot(r->r2xn, B->w);
    rel_vel = va + vb;
    r->rhs = error * r->jac + (0.0 - rel_vel) * r->jac;
    r->impulse = 0.0;
}

/* get_limit_motor_info2 for one axis; returns 1 if it made a row */
static int limit_motor_row(const RvPhysWorld *w, const RvPhysJoint *j, const Limot *m, const double ax[3], int rot,
                           const double cb_origin[3], double fps, RvRow *r) {
    const RvPhysBody *A = &w->bodies[j->d.body_a], *B = &w->bodies[j->d.body_b];
    int powered = m->motor, limit = m->limit;
    double error = 0.0, c[3];
    if (!powered && !limit) return 0;
    memset(r, 0, sizeof *r);
    r->sa = A->inv_mass != 0.0 ? j->d.body_a : -1;
    r->sb = B->inv_mass != 0.0 ? j->d.body_b : -1;
    r->lo = -3.402823466e+38; /* -FLT_MAX until getInfo2 says otherwise */
    r->hi = 3.402823466e+38;
    if (rot) {
        v3_copy(r->r1xn, ax);
        v3_scale(r->r2xn, ax, -1.0);
    } else {
        v3_copy(r->n, ax);
        v3_sub(c, cb_origin, A->xf.t);
        v3_cross(r->r1xn, c, ax);
        v3_sub(c, cb_origin, B->xf.t);
        v3_cross(r->r2xn, c, ax);
        v3_scale(r->r2xn, r->r2xn, -1.0);
    }
    if (limit && m->lo == m->hi) powered = 0;
    if (powered) {
        r->cfm = 0.0;
        if (!limit) {
            double tag = rot ? m->tv : -m->tv;
            double mf = motor_factor(m->pos, m->lo, m->hi, tag, fps * w->params.erp);
            error += mf * m->tv;
            r->lo = -m->maxf;
            r->hi = m->maxf;
        }
    }
    if (limit) {
        double k = fps * w->params.limit_erp;
        error += rot ? -k * m->err : k * m->err;
        r->cfm = 0.0;
        if (m->lo == m->hi) {
            r->lo = -RVP_INF;
            r->hi = RVP_INF;
        } else if (limit == 1) {
            r->lo = 0.0;
            r->hi = RVP_INF;
        } else {
            r->lo = -RVP_INF;
            r->hi = 0.0;
        }
    }
    row_finish_joint(r, A, B, error);
    return 1;
}

/* getInfo1 + internalUpdateSprings + getInfo2 for one joint; returns the rows written */
static int joint_rows(RvPhysWorld *w, RvPhysJoint *j, double dt, RvRow *rows) {
    RvXform ca, cb;
    double lin[3], ang[3], axis[3][3], fps = 1.0 / dt;
    Limot lm[3], am[3];
    int i, n = 0;
    const RvPhysBody *A = &w->bodies[j->d.body_a], *B = &w->bodies[j->d.body_b];
    if (A->inv_mass == 0.0 && B->inv_mass == 0.0) {
        j->rows = 0;
        return 0; /* two fixed bodies: nothing the solver could move */
    }
    joint_geometry(w, j, &ca, &cb, lin, ang, axis);
    v3_copy(j->lin_diff, lin);
    v3_copy(j->ang_diff, ang);
    for (i = 0; i < 3; i++) {
        memset(&lm[i], 0, sizeof lm[i]);
        lm[i].lo = j->d.lin_lo[i];
        lm[i].hi = j->d.lin_hi[i];
        test_linear(&lm[i], lin[i]);
        lm[i].motor = j->spring[i];
        if (j->spring[i]) {
            double force = (lin[i] - 0.0) * j->d.stiffness[i];
            double vel_factor = fps * 1.0 / (double)w->params.iterations;
            lm[i].tv = vel_factor * force;
            lm[i].maxf = fabs(force) / fps;
        }
        memset(&am[i], 0, sizeof am[i]);
        am[i].lo = j->d.ang_lo[i];
        am[i].hi = j->d.ang_hi[i];
        test_angular(&am[i], ang[i]);
        am[i].motor = j->spring[3 + i];
        if (j->spring[3 + i]) {
            double force = -(ang[i] - 0.0) * j->d.stiffness[3 + i];
            double vel_factor = fps * 1.0 / (double)w->params.iterations;
            am[i].tv = vel_factor * force;
            am[i].maxf = fabs(force) / fps;
        }
    }
    for (i = 0; i < 3; i++) {
        double ax[3];
        m3_col(ax, ca.r, i);
        n += limit_motor_row(w, j, &lm[i], ax, 0, cb.t, fps, &rows[n]);
    }
    for (i = 0; i < 3; i++) n += limit_motor_row(w, j, &am[i], axis[i], 1, cb.t, fps, &rows[n]);
    j->rows = n;
    return n;
}

void rv_phys_joint_measure(const RvPhysWorld *w, int joint, double lin[3], double ang[3], double *lin_excess,
                           double *ang_excess) {
    const RvPhysJoint *j = &w->joints[joint];
    RvXform ca, cb;
    double l[3], a[3], ex[3], amax = 0.0;
    int i;
    joint_geometry(w, j, &ca, &cb, l, a, NULL);
    for (i = 0; i < 3; i++) {
        double lo = j->d.lin_lo[i], hi = j->d.lin_hi[i], e = 0.0;
        if (lo <= hi) e = l[i] < lo ? lo - l[i] : l[i] > hi ? l[i] - hi : 0.0;
        ex[i] = e;
        lo = j->d.ang_lo[i];
        hi = j->d.ang_hi[i];
        if (lo <= hi) {
            double aa = adjust_angle(a[i], lo, hi), e2 = aa < lo ? lo - aa : aa > hi ? aa - hi : 0.0;
            if (e2 > amax) amax = e2;
        }
    }
    if (lin) v3_copy(lin, l);
    if (ang) v3_copy(ang, a);
    if (lin_excess) *lin_excess = v3_len(ex);
    if (ang_excess) *ang_excess = amax;
}

/* ------------------------------------------------------------------ contacts */

static const RvPhysBody *contact_body(const RvPhysWorld *w, int i, RvPhysBody *ground) {
    if (i >= 0) return &w->bodies[i];
    memset(ground, 0, sizeof *ground);
    rv_xf_identity(&ground->xf);
    ground->friction = 0.5; /* btRigidBodyConstructionInfo defaults */
    return ground;
}

/* convertContact for one point: the contact row, then its friction row */
static void contact_rows(RvPhysWorld *w, const RvPhysManifold *m, RvPhysContact *cp, const RvPhysBody *A,
                         const RvPhysBody *B, int sa, int sb, double dt, RvRow *cr, int cindex, RvRow *fr) {
    double rel1[3], rel2[3], t0[3], t1[3], v1[3], v2[3], vel[3], tmp[3], lat[3], q[3];
    double denom0, denom1, rel_vel, restitution, pen, va, vb, lat2;
    double *dva, *dvb;
    struct RvPhysScratch *s = w->scratch;
    const double *n = cp->normal;
    (void)m;
    v3_sub(rel1, cp->world_a, A->xf.t);
    v3_sub(rel2, cp->world_b, B->xf.t);
    memset(cr, 0, sizeof *cr);
    cr->sa = sa;
    cr->sb = sb;
    cr->cp = cp;
    v3_cross(t0, rel1, n);
    m3_mul_v(cr->ang_a, A->inv_inertia_world, t0);
    v3_cross(t1, rel2, n);
    m3_mul_v(cr->ang_b, B->inv_inertia_world, t1);
    v3_scale(cr->ang_b, cr->ang_b, -1.0);
    v3_cross(tmp, cr->ang_a, rel1);
    denom0 = A->inv_mass + v3_dot(n, tmp);
    v3_scale(tmp, cr->ang_b, -1.0);
    v3_cross(tmp, tmp, rel2);
    denom1 = B->inv_mass + v3_dot(n, tmp);
    cr->jac = 1.0 / (denom0 + denom1);
    v3_copy(cr->n, n);
    v3_cross(cr->r1xn, rel1, n);
    v3_scale(tmp, n, -1.0);
    v3_cross(cr->r2xn, rel2, tmp);
    cr->ima = A->inv_mass;
    cr->imb = B->inv_mass;
    v3_cross(v1, A->w, rel1);
    v3_add(v1, v1, A->v);
    v3_cross(v2, B->w, rel2);
    v3_add(v2, v2, B->v);
    v3_sub(vel, v1, v2);
    rel_vel = v3_dot(n, vel);
    pen = cp->distance + 0.0; /* m_linearSlop */
    cr->friction = cp->friction;
    if (cp->lifetime > 2) { /* m_restingContactRestitutionThreshold */
        restitution = 0.0;
    } else {
        restitution = cp->restitution * -rel_vel;
        if (restitution <= 0.0) restitution = 0.0;
    }
    /* warm start */
    cr->impulse = cp->impulse * w->params.warmstart;
    if (sa >= 0) {
        dva = s->dv + 6 * sa;
        v3_mad(dva, dva, n, A->inv_mass * cr->impulse);
        v3_mad(dva + 3, dva + 3, cr->ang_a, cr->impulse);
    }
    if (sb >= 0) {
        dvb = s->dv + 6 * sb;
        v3_mad(dvb, dvb, n, B->inv_mass * -cr->impulse);
        v3_mad(dvb + 3, dvb + 3, cr->ang_b, cr->impulse);
    }
    va = v3_dot(cr->n, A->v) + v3_dot(cr->r1xn, A->w);
    vb = -v3_dot(cr->n, B->v) + v3_dot(cr->r2xn, B->w);
    {
        double rv = va + vb;
        double positional = -pen * w->params.erp / dt;
        double velocity = restitution - rv;
        cr->rhs = positional * cr->jac + velocity * cr->jac;
    }
    cr->cfm = 0.0;
    cr->lo = 0.0;
    cr->hi = 1e10;
    /* one friction direction: along the sliding velocity, else btPlaneSpace1 */
    v3_mad(lat, vel, n, -rel_vel);
    lat2 = v3_len2(lat);
    if (lat2 > RVP_EPSILON)
        v3_scale(lat, lat, 1.0 / sqrt(lat2));
    else
        rvp_plane_space(n, lat, q);
    memset(fr, 0, sizeof *fr);
    fr->sa = sa;
    fr->sb = sb;
    fr->contact = cindex;
    fr->friction = cp->friction;
    v3_copy(fr->n, lat);
    v3_cross(fr->r1xn, rel1, lat);
    m3_mul_v(fr->ang_a, A->inv_inertia_world, fr->r1xn);
    v3_scale(tmp, lat, -1.0);
    v3_cross(fr->r2xn, rel2, tmp);
    m3_mul_v(fr->ang_b, B->inv_inertia_world, fr->r2xn);
    v3_cross(tmp, fr->ang_a, rel1);
    denom0 = A->inv_mass + v3_dot(lat, tmp);
    v3_scale(tmp, fr->ang_b, -1.0);
    v3_cross(tmp, tmp, rel2);
    denom1 = B->inv_mass + v3_dot(lat, tmp);
    fr->jac = 1.0 / (denom0 + denom1);
    fr->ima = A->inv_mass;
    fr->imb = B->inv_mass;
    va = v3_dot(fr->n, A->v) + v3_dot(fr->r1xn, A->w);
    vb = -v3_dot(fr->n, B->v) + v3_dot(fr->r2xn, B->w);
    fr->rhs = -(va + vb) * fr->jac;
    fr->cfm = 0.0;
    fr->lo = 0.0;
    fr->hi = 1e10;
    fr->impulse = 0.0;
}

/* ------------------------------------------------------------------ solver */

static __inline void solve_row(double *dv, RvRow *r, int lower_only) {
    double d = r->rhs - r->impulse * r->cfm, sum;
    double *a = r->sa >= 0 ? dv + 6 * r->sa : NULL, *b = r->sb >= 0 ? dv + 6 * r->sb : NULL;
    double d1 = a ? v3_dot(r->n, a) + v3_dot(r->r1xn, a + 3) : 0.0;
    double d2 = b ? -v3_dot(r->n, b) + v3_dot(r->r2xn, b + 3) : 0.0;
    d -= d1 * r->jac;
    d -= d2 * r->jac;
    sum = r->impulse + d;
    if (sum < r->lo) {
        d = r->lo - r->impulse;
        r->impulse = r->lo;
    } else if (!lower_only && sum > r->hi) {
        d = r->hi - r->impulse;
        r->impulse = r->hi;
    } else {
        r->impulse = sum;
    }
    if (a) {
        v3_mad(a, a, r->n, r->ima * d);
        v3_mad(a + 3, a + 3, r->ang_a, d);
    }
    if (b) {
        v3_mad(b, b, r->n, -r->imb * d);
        v3_mad(b + 3, b + 3, r->ang_b, d);
    }
}

static void solve(RvPhysWorld *w, double dt) {
    struct RvPhysScratch *s = w->scratch;
    int i, k, nj = 0, nc = 0, it;
    RvPhysBody ground;
    /* rows: at most 6 per joint, one contact and one friction row per point */
    if (!rvp_grow((void **)&s->jrows, &s->jcap, 6 * w->joint_count + 1, sizeof(RvRow)) ||
        !rvp_grow((void **)&s->dv, &s->dvcap, 6 * w->body_count + 6, sizeof(double)))
        return;
    memset(s->dv, 0, sizeof(double) * 6 * (size_t)w->body_count);
    for (i = 0; i < w->joint_count; i++) nj += joint_rows(w, &w->joints[i], dt, s->jrows + nj);
    for (i = 0; i < w->manifold_count; i++) nc += w->manifolds[i].count;
    if (!rvp_grow((void **)&s->crows, &s->ccap, nc + 1, sizeof(RvRow)) ||
        !rvp_grow((void **)&s->frows, &s->fcap, nc + 1, sizeof(RvRow)))
        return;
    nc = 0;
    for (i = 0; i < w->manifold_count; i++) {
        RvPhysManifold *m = &w->manifolds[i];
        const RvPhysBody *A = &w->bodies[m->a], *B = contact_body(w, m->b, &ground);
        int sa = A->inv_mass != 0.0 ? m->a : -1, sb = (m->b >= 0 && B->inv_mass != 0.0) ? m->b : -1;
        if (!m->count || (sa < 0 && sb < 0)) continue;
        for (k = 0; k < m->count; k++) {
            contact_rows(w, m, &m->pts[k], A, B, sa, sb, dt, &s->crows[nc], nc, &s->frows[nc]);
            nc++;
        }
    }
    w->stats.rows = nj;
    w->stats.contacts = nc;
    for (it = 0; it < w->params.iterations; it++) {
        for (i = 0; i < nj; i++) solve_row(s->dv, &s->jrows[i], 0);
        for (i = 0; i < nc; i++) solve_row(s->dv, &s->crows[i], 1);
        for (i = 0; i < nc; i++) {
            RvRow *f = &s->frows[i];
            double total = s->crows[f->contact].impulse;
            if (total > 0.0) {
                f->lo = -(f->friction * total);
                f->hi = f->friction * total;
                solve_row(s->dv, f, 0);
            }
        }
    }
    for (i = 0; i < nc; i++) {
        s->crows[i].cp->impulse = s->crows[i].impulse;
        s->crows[i].cp->friction_impulse = s->frows[i].impulse;
    }
    for (i = 0; i < w->body_count; i++) {
        RvPhysBody *b = &w->bodies[i];
        if (b->inv_mass != 0.0) {
            const double *d = s->dv + 6 * i;
            v3_add(b->v, b->v, d);
            v3_add(b->w, b->w, d + 3);
        }
    }
}

/* ------------------------------------------------------------------ step */

/* btRigidBody::applyDamping */
static void apply_damping(const RvPhysParams *p, RvPhysBody *b, double dt) {
    double speed, ang;
    v3_scale(b->v, b->v, pow(1.0 - b->lin_damping, dt));
    v3_scale(b->w, b->w, pow(1.0 - b->ang_damping, dt));
    if (!p->additional_damping) return;
    if (v3_len2(b->w) < 0.01 && v3_len2(b->v) < 0.01) { /* thresholds squared, defaults */
        v3_scale(b->w, b->w, 0.005);
        v3_scale(b->v, b->v, 0.005);
    }
    speed = v3_len(b->v);
    if (speed < b->lin_damping) {
        if (speed > 0.005) {
            double dir[3];
            v3_scale(dir, b->v, 1.0 / speed);
            v3_mad(b->v, b->v, dir, -0.005);
        } else {
            v3_set(b->v, 0.0, 0.0, 0.0);
        }
    }
    ang = v3_len(b->w);
    if (ang < b->ang_damping) {
        if (ang > 0.005) {
            double dir[3];
            v3_scale(dir, b->w, 1.0 / ang);
            v3_mad(b->w, b->w, dir, -0.005);
        } else {
            v3_set(b->w, 0.0, 0.0, 0.0);
        }
    }
}

void rv_phys_step(RvPhysWorld *w, double dt) {
    double t0 = pmx_fs_seconds(), t1, t2, t3;
    int i;
    /* saveKinematicState(fixedTimeStep) and applyGravity */
    for (i = 0; i < w->body_count; i++) {
        RvPhysBody *b = &w->bodies[i];
        if (b->kinematic) {
            calculate_velocity(&b->prev, &b->xf, dt, b->v, b->w);
            b->prev = b->xf;
        } else if (b->inv_mass != 0.0) {
            v3_scale(b->force, w->params.gravity, 1.0 / b->inv_mass);
        }
    }
    /* predictUnconstraintMotion: integrateVelocities, then applyDamping */
    for (i = 0; i < w->body_count; i++) {
        RvPhysBody *b = &w->bodies[i];
        double ang;
        if (b->kinematic || b->inv_mass == 0.0) continue;
        v3_mad(b->v, b->v, b->force, b->inv_mass * dt);
        /* + I^-1 torque dt: no torque is ever applied */
        ang = v3_len(b->w);
        if (ang * dt > RVP_HALF_PI) v3_scale(b->w, b->w, (RVP_HALF_PI / dt) / ang);
        apply_damping(&w->params, b, dt);
    }
    t1 = pmx_fs_seconds();
    if (w->params.collisions || w->params.ground)
        rvp_collide_world(w);
    else
        w->manifold_count = 0;
    t2 = pmx_fs_seconds();
    solve(w, dt);
    /* integrateTransforms, then clearForces */
    for (i = 0; i < w->body_count; i++) {
        RvPhysBody *b = &w->bodies[i];
        if (!b->kinematic && b->inv_mass != 0.0) {
            RvXform nx;
            integrate_transform(&b->xf, b->v, b->w, dt, &nx);
            b->xf = nx;
            b->prev = nx;
            update_inertia_world(b);
        }
        v3_set(b->force, 0.0, 0.0, 0.0);
    }
    t3 = pmx_fs_seconds();
    w->stats.steps++;
    w->stats.collide_s += t2 - t1;
    w->stats.solve_s += (t1 - t0) + (t3 - t2);
}
