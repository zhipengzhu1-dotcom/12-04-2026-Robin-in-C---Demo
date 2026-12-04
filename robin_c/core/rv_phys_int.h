/* rv_phys_int.h - internals shared by rv_phys.c (dynamics, joints, solver) and rv_phys_collide.c
   (shapes, broadphase, narrowphase, manifolds). Not part of the public interface. */
#ifndef RV_PHYS_INT_H
#define RV_PHYS_INT_H

#include <math.h>
#include "rv_phys.h"

/* Bullet constants. SIMD_EPSILON is the float build's (MMD's Bullet is single precision); the
   arithmetic here is double, the thresholds are Bullet's. */
#define RVP_EPSILON 1.1920928955078125e-07     /* FLT_EPSILON */
#define RVP_PI 3.14159265358979323846
#define RVP_HALF_PI (RVP_PI * 0.5)
#define RVP_2PI (RVP_PI * 2.0)
#define RVP_INF 1e300                          /* SIMD_INFINITY */
#define RVP_MARGIN 0.04                        /* CONVEX_DISTANCE_MARGIN */
#define RVP_AABB_GROW 0.02                     /* gContactBreakingThreshold */

static __inline void v3_set(double o[3], double x, double y, double z) {
    o[0] = x;
    o[1] = y;
    o[2] = z;
}
static __inline void v3_copy(double o[3], const double a[3]) {
    o[0] = a[0];
    o[1] = a[1];
    o[2] = a[2];
}
static __inline void v3_add(double o[3], const double a[3], const double b[3]) {
    o[0] = a[0] + b[0];
    o[1] = a[1] + b[1];
    o[2] = a[2] + b[2];
}
static __inline void v3_sub(double o[3], const double a[3], const double b[3]) {
    o[0] = a[0] - b[0];
    o[1] = a[1] - b[1];
    o[2] = a[2] - b[2];
}
static __inline void v3_scale(double o[3], const double a[3], double s) {
    o[0] = a[0] * s;
    o[1] = a[1] * s;
    o[2] = a[2] * s;
}
static __inline void v3_mad(double o[3], const double a[3], const double b[3], double s) {
    o[0] = a[0] + b[0] * s;
    o[1] = a[1] + b[1] * s;
    o[2] = a[2] + b[2] * s;
}
static __inline double v3_dot(const double a[3], const double b[3]) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
static __inline double v3_len2(const double a[3]) { return v3_dot(a, a); }
static __inline double v3_len(const double a[3]) { return sqrt(v3_dot(a, a)); }
static __inline void v3_cross(double o[3], const double a[3], const double b[3]) {
    double x = a[1] * b[2] - a[2] * b[1], y = a[2] * b[0] - a[0] * b[2], z = a[0] * b[1] - a[1] * b[0];
    o[0] = x;
    o[1] = y;
    o[2] = z;
}
/* btVector3::normalize: divide by the length (no guard; callers check) */
static __inline void v3_normalize(double o[3], const double a[3]) { v3_scale(o, a, 1.0 / v3_len(a)); }
/* m (row-major) times v */
static __inline void m3_mul_v(double o[3], const double m[9], const double v[3]) {
    double x = m[0] * v[0] + m[1] * v[1] + m[2] * v[2];
    double y = m[3] * v[0] + m[4] * v[1] + m[5] * v[2];
    double z = m[6] * v[0] + m[7] * v[1] + m[8] * v[2];
    o[0] = x;
    o[1] = y;
    o[2] = z;
}
/* m^T v */
static __inline void m3_tmul_v(double o[3], const double m[9], const double v[3]) {
    double x = m[0] * v[0] + m[3] * v[1] + m[6] * v[2];
    double y = m[1] * v[0] + m[4] * v[1] + m[7] * v[2];
    double z = m[2] * v[0] + m[5] * v[1] + m[8] * v[2];
    o[0] = x;
    o[1] = y;
    o[2] = z;
}
static __inline void m3_col(double o[3], const double m[9], int c) {
    o[0] = m[c];
    o[1] = m[3 + c];
    o[2] = m[6 + c];
}
/* x(p) and x^-1(p) */
static __inline void xf_point(double o[3], const RvXform *x, const double p[3]) {
    double q[3];
    m3_mul_v(q, x->r, p);
    v3_add(o, q, x->t);
}
static __inline void xf_inv_point(double o[3], const RvXform *x, const double p[3]) {
    double d[3];
    v3_sub(d, p, x->t);
    m3_tmul_v(o, x->r, d);
}

/* grow-only work arrays of a world */
struct RvRow; /* a solver row (rv_phys.c) */
struct RvPhysScratch {
    struct RvRow *jrows;    /* joint rows */
    int jcap;
    struct RvRow *crows;    /* contact rows */
    int ccap;
    struct RvRow *frows;    /* friction rows */
    int fcap;
    double *dv;             /* per body: delta v (3), delta w (3) */
    int dvcap;
    int *order;             /* bodies sorted by AABB min x, kept between steps */
    int order_n, ocap;
    long long *pairs;       /* this step's pairs */
    int pcap;
    RvPhysManifold *mbuf;   /* manifold merge buffer */
    int mcap;
};

/* btPlaneSpace1: two unit vectors p, q perpendicular to the unit vector n */
void rvp_plane_space(const double n[3], double p[3], double q[3]);

/* rv_phys_collide.c */
void rvp_body_aabb(RvPhysBody *b);
/* Collision detection for one step: AABBs, pairs, manifolds (refreshed and filled). */
int rvp_collide_world(RvPhysWorld *w);
/* Grow-only scratch arrays (rv_phys.c owns the struct). */
void *rvp_grow(void **p, int *cap, int need, size_t elem);

#endif /* RV_PHYS_INT_H */
