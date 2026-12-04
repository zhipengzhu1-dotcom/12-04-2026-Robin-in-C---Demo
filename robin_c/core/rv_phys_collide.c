/*
 * rv_phys_collide.c - collision detection for rv_phys: AABBs, the broadphase with the group and
 * mask filter, the narrowphase for every pair of shape types, and persistent contact manifolds,
 * with Bullet 2.75's semantics.
 *
 * Ported closely from Bullet 2.75 (zlib licence), written anew in C:
 *   btPersistentManifold (getCacheEntry, addManifoldPoint, sortCachedPoints, replaceContactPoint,
 *     removeContactPoint, refreshContactPoints), btManifoldResult::addContactPoint and its
 *     friction / restitution combination, btCollisionShape::getContactBreakingThreshold,
 *     the shapes' getAabb, btSphereSphereCollisionAlgorithm, capsuleCapsuleDistance and
 *     segmentsClosestPoints (btConvexConvexAlgorithm), btConvexPlaneCollisionAlgorithm's support
 *     point, and btBoxBoxDetector (dBoxBox2, intersectRectQuad2, cullPoints2,
 *     dLineClosestApproach), which Bullet carries from ODE (Russell L. Smith, BSD/zlib).
 * Written from the geometry instead, with the same effective shapes as Bullet:
 *   sphere-capsule and box-capsule, which Bullet 2.75 solves with GJK/EPA on the shapes' cores plus
 *   their 0.04 margins: the capsule is exact and the box has its edges rounded by 0.04. Here the
 *   distance or penetration of exactly those shapes is computed in closed form (segment against
 *   the shrunken box), which is what GJK/EPA converge to.
 *   sphere-box: the exact box. Bullet 2.75's sphere-box special case measures against the box
 *   shrunk by its margin (a quirk of that version); no sphere-box pair of Robin's body can collide.
 * The broadphase is a sweep on the x axis over AABBs grown by 0.02, as updateSingleAabb grows
 * them; any broadphase gives the same pairs. Pairs and manifolds are kept sorted by body index,
 * which fixes the order the solver sees them in (Bullet's order comes from its pair cache).
 */
#include <stdlib.h>
#include <string.h>
#include "rv_phys_int.h"

/* ------------------------------------------------------------------ AABBs */

void rvp_body_aabb(RvPhysBody *b) {
    double h[3], e[3];
    const double *r = b->xf.r;
    int i;
    if (b->shape == RV_PHYS_SPHERE)
        v3_set(h, b->size[0], b->size[0], b->size[0]);
    else if (b->shape == RV_PHYS_BOX)
        v3_copy(h, b->size); /* half extents without margin + margin */
    else
        v3_set(h, b->size[0] + RVP_MARGIN, b->size[0] + 0.5 * b->size[1] + RVP_MARGIN, b->size[0] + RVP_MARGIN);
    if (b->shape == RV_PHYS_SPHERE) {
        v3_copy(e, h);
    } else {
        for (i = 0; i < 3; i++) e[i] = fabs(r[3 * i]) * h[0] + fabs(r[3 * i + 1]) * h[1] + fabs(r[3 * i + 2]) * h[2];
    }
    for (i = 0; i < 3; i++) {
        b->aabb_min[i] = b->xf.t[i] - e[i] - RVP_AABB_GROW;
        b->aabb_max[i] = b->xf.t[i] + e[i] + RVP_AABB_GROW;
    }
}

/* ------------------------------------------------------------------ narrowphase helpers */

/* a contact computed with the bodies the other way round, turned to (a, b) */
static void swap_contact(RvPhysContactOut *c) {
    double pa[3];
    v3_mad(pa, c->point_b, c->normal, c->distance); /* the point on the other body */
    v3_copy(c->point_b, pa);
    v3_scale(c->normal, c->normal, -1.0);
}

static void capsule_segment(const RvPhysBody *c, double p[3], double u[3], double *h) {
    m3_col(u, c->xf.r, 1);
    v3_copy(p, c->xf.t);
    *h = 0.5 * c->size[1];
}

/* sphere a, sphere b (btSphereSphereCollisionAlgorithm): a contact only when touching */
static int sphere_sphere(const RvPhysBody *a, const RvPhysBody *b, RvPhysContactOut *out) {
    double diff[3], len, ra = a->size[0], rb = b->size[0];
    v3_sub(diff, a->xf.t, b->xf.t);
    len = v3_len(diff);
    if (len > ra + rb) return 0;
    out->distance = len - (ra + rb);
    if (len > RVP_EPSILON)
        v3_scale(out->normal, diff, 1.0 / len);
    else
        v3_set(out->normal, 1.0, 0.0, 0.0);
    v3_mad(out->point_b, b->xf.t, out->normal, rb);
    return 1;
}

/* sphere s against box x (exact box), contact as (s, x); reported when dist < SIMD_EPSILON */
static int sphere_box(const RvPhysBody *s, const RvPhysBody *x, RvPhysContactOut *out) {
    double c[3], q[3], d[3], n[3], len, r = s->size[0];
    const double *e = x->size;
    int i, outside = 0;
    xf_inv_point(c, &x->xf, s->xf.t);
    for (i = 0; i < 3; i++) {
        q[i] = c[i] < -e[i] ? -e[i] : c[i] > e[i] ? e[i] : c[i];
        if (q[i] != c[i]) outside = 1;
    }
    if (outside) {
        v3_sub(d, c, q);
        len = v3_len(d);
        out->distance = len - r;
        v3_scale(n, d, 1.0 / len);
    } else {
        int best = 0;
        double bd = e[0] - fabs(c[0]);
        for (i = 1; i < 3; i++)
            if (e[i] - fabs(c[i]) < bd) {
                bd = e[i] - fabs(c[i]);
                best = i;
            }
        v3_set(n, 0.0, 0.0, 0.0);
        n[best] = c[best] < 0.0 ? -1.0 : 1.0;
        v3_copy(q, c);
        q[best] = n[best] * e[best];
        out->distance = -bd - r;
    }
    if (!(out->distance < RVP_EPSILON)) return 0;
    m3_mul_v(out->normal, x->xf.r, n);
    xf_point(out->point_b, &x->xf, q);
    return 1;
}

/* sphere s against capsule c, contact as (s, c) */
static int sphere_capsule(const RvPhysBody *s, const RvPhysBody *c, RvPhysContactOut *out) {
    double p[3], u[3], h, d[3], seg[3], t, len, q[3];
    capsule_segment(c, p, u, &h);
    v3_sub(d, s->xf.t, p);
    t = v3_dot(d, u);
    if (t < -h) t = -h;
    if (t > h) t = h;
    v3_mad(seg, p, u, t);
    v3_sub(d, s->xf.t, seg);
    len = v3_len(d);
    if (len > RVP_EPSILON)
        v3_scale(out->normal, d, 1.0 / len);
    else
        rvp_plane_space(u, out->normal, q);
    out->distance = len - s->size[0] - c->size[0];
    v3_mad(out->point_b, seg, out->normal, c->size[0]);
    return 1;
}

/* segmentsClosestPoints (btConvexConvexAlgorithm.cpp) */
static void segments_closest(double pts[3], double off_a[3], double off_b[3], const double tr[3], const double da[3],
                             double ha, const double db[3], double hb) {
    double ab = v3_dot(da, db), at = v3_dot(da, tr), bt = v3_dot(db, tr), denom = 1.0 - ab * ab, ta, tb;
    if (denom == 0.0) {
        ta = 0.0;
    } else {
        ta = (at - bt * ab) / denom;
        if (ta < -ha)
            ta = -ha;
        else if (ta > ha)
            ta = ha;
    }
    tb = ta * ab - bt;
    if (tb < -hb) {
        tb = -hb;
        ta = tb * ab + at;
        if (ta < -ha)
            ta = -ha;
        else if (ta > ha)
            ta = ha;
    } else if (tb > hb) {
        tb = hb;
        ta = tb * ab + at;
        if (ta < -ha)
            ta = -ha;
        else if (ta > ha)
            ta = ha;
    }
    v3_scale(off_a, da, ta);
    v3_scale(off_b, db, tb);
    v3_sub(pts, tr, off_a);
    v3_add(pts, pts, off_b);
}

/* capsuleCapsuleDistance; a contact when dist < threshold */
static int capsule_capsule(const RvPhysBody *a, const RvPhysBody *b, double threshold, RvPhysContactOut *out) {
    double da[3], db[3], tr[3], pts[3], oa[3], ob[3], dist, len2, q[3];
    m3_col(da, a->xf.r, 1);
    m3_col(db, b->xf.r, 1);
    v3_sub(tr, b->xf.t, a->xf.t);
    segments_closest(pts, oa, ob, tr, da, 0.5 * a->size[1], db, 0.5 * b->size[1]);
    dist = v3_len(pts) - a->size[0] - b->size[0];
    if (dist > threshold) return 0;
    len2 = v3_len2(pts);
    if (len2 <= RVP_EPSILON * RVP_EPSILON)
        rvp_plane_space(da, out->normal, q);
    else
        v3_scale(out->normal, pts, -1.0 / sqrt(len2));
    v3_add(out->point_b, b->xf.t, ob);
    v3_mad(out->point_b, out->point_b, out->normal, b->size[0]);
    out->distance = dist;
    return dist < threshold;
}

/* min over t in [-h, h] of the squared distance from c + t u to the box [-e, e] (exact: the
   function is a convex piecewise quadratic). *tbest: the minimiser (the middle of a flat bottom). */
static double segment_box_dist2(const double c[3], const double u_in[3], const double e[3], double h, double *tbest) {
    double ts[8], best = -1.0, flat_lo = 0.0, flat_hi = 0.0, u[3];
    int n = 0, i, k, have_flat = 0;
    /* a direction within 1e-12 of a box face counts as parallel to it (rotation-matrix rounding) */
    for (i = 0; i < 3; i++) u[i] = fabs(u_in[i]) < 1e-12 ? 0.0 : u_in[i];
    ts[n++] = -h;
    for (i = 0; i < 3; i++)
        if (u[i] != 0.0) {
            double t1 = (e[i] - c[i]) / u[i], t2 = (-e[i] - c[i]) / u[i];
            if (t1 > -h && t1 < h) ts[n++] = t1;
            if (t2 > -h && t2 < h) ts[n++] = t2;
        }
    ts[n++] = h;
    for (i = 1; i < n; i++) { /* insertion sort, at most 8 */
        double v = ts[i];
        k = i - 1;
        while (k >= 0 && ts[k] > v) {
            ts[k + 1] = ts[k];
            k--;
        }
        ts[k + 1] = v;
    }
    *tbest = 0.0;
    for (i = 0; i + 1 < n; i++) {
        double t0 = ts[i], t1 = ts[i + 1], tm = 0.5 * (t0 + t1), qa = 0.0, qb = 0.0, qc = 0.0, t, f;
        if (t1 < t0) continue;
        for (k = 0; k < 3; k++) {
            double v = c[k] + tm * u[k], o;
            if (v > e[k])
                o = c[k] - e[k];
            else if (v < -e[k])
                o = c[k] + e[k];
            else
                continue;
            qa += u[k] * u[k];
            qb += 2.0 * u[k] * o;
            qc += o * o;
        }
        if (qa > 0.0) {
            t = -qb / (2.0 * qa);
            if (t < t0) t = t0;
            if (t > t1) t = t1;
        } else {
            t = tm;
        }
        f = (qa * t + qb) * t + qc;
        if (f < 0.0) f = 0.0;
        if (best < 0.0 || f < best * (1.0 - 1e-12) - 1e-300) {
            best = f;
            *tbest = t;
            have_flat = 0;
        }
        if (qa == 0.0 && f <= best * (1.0 + 1e-12) + 1e-300) { /* flat stretch at the bottom */
            if (!have_flat) {
                flat_lo = t0;
                have_flat = 1;
            }
            flat_hi = t1;
            best = f;
            *tbest = 0.5 * (flat_lo + flat_hi);
        }
    }
    return best < 0.0 ? 0.0 : best;
}

/* box x against capsule c, contact as (x, c): Bullet's effective shapes, a box with edges rounded
   by the 0.04 margin (core = half extents - 0.04) and the exact capsule */
static int box_capsule(const RvPhysBody *x, const RvPhysBody *c, double threshold, RvPhysContactOut *out) {
    double p[3], uw[3], h, cl[3], u[3], e[3], t, d2, rc = c->size[0], R = c->size[0] + RVP_MARGIN;
    double n[3], s[3], q[3], pb[3];
    int i;
    capsule_segment(c, p, uw, &h);
    xf_inv_point(cl, &x->xf, p);
    m3_tmul_v(u, x->xf.r, uw);
    for (i = 0; i < 3; i++) e[i] = x->size[i] - RVP_MARGIN > 0.0 ? x->size[i] - RVP_MARGIN : 0.0;
    d2 = segment_box_dist2(cl, u, e, h, &t);
    if (d2 > 1e-24) {
        double d = sqrt(d2);
        v3_mad(s, cl, u, t);
        for (i = 0; i < 3; i++) q[i] = s[i] < -e[i] ? -e[i] : s[i] > e[i] ? e[i] : s[i];
        v3_sub(n, q, s);
        v3_scale(n, n, 1.0 / d); /* from the capsule towards the box */
        out->distance = d - R;
    } else {
        /* the segment reaches the core box: least penetration over the face normals and the
           segment direction crossed with each box axis */
        double best = 1e300, axes[6][3], an;
        int na = 0;
        for (i = 0; i < 3; i++) {
            v3_set(axes[na], 0.0, 0.0, 0.0);
            axes[na][i] = 1.0;
            na++;
        }
        for (i = 0; i < 3; i++) {
            double ei[3] = {0.0, 0.0, 0.0}, cr[3], l;
            ei[i] = 1.0;
            v3_cross(cr, u, ei);
            l = v3_len(cr);
            if (l > 1e-9) v3_scale(axes[na++], cr, 1.0 / l);
        }
        v3_set(n, 1.0, 0.0, 0.0);
        for (i = 0; i < na; i++) {
            const double *a = axes[i];
            double hb = e[0] * fabs(a[0]) + e[1] * fabs(a[1]) + e[2] * fabs(a[2]);
            double ca = v3_dot(cl, a), ua = h * fabs(v3_dot(u, a));
            double dp = (ca + ua) + hb; /* normal +a: the box lies on the +a side */
            double dm = hb - (ca - ua); /* normal -a */
            if (dp < best) {
                best = dp;
                v3_copy(n, a);
            }
            if (dm < best) {
                best = dm;
                v3_scale(n, a, -1.0);
            }
        }
        out->distance = -(best + R);
        an = v3_dot(u, n);
        if (fabs(an) > 1e-9)
            t = an > 0.0 ? h : -h;
        else {
            t = -v3_dot(cl, u);
            if (t < -h) t = -h;
            if (t > h) t = h;
        }
        v3_mad(s, cl, u, t);
    }
    v3_mad(pb, s, n, rc);
    m3_mul_v(out->normal, x->xf.r, n);
    xf_point(out->point_b, &x->xf, pb);
    /* the normal is on the capsule (b) pointing towards the box (a): as wanted for (x, c) */
    return out->distance < threshold;
}

/* --- box-box: ODE's dBoxBox as Bullet 2.75 carries it (btBoxBoxDetector) */

static void line_closest(const double pa[3], const double ua[3], const double pb[3], const double ub[3], double *alpha,
                         double *beta) {
    double p[3], uaub, q1, q2, d;
    v3_sub(p, pb, pa);
    uaub = v3_dot(ua, ub);
    q1 = v3_dot(ua, p);
    q2 = -v3_dot(ub, p);
    d = 1.0 - uaub * uaub;
    if (d <= 0.0001) {
        *alpha = 0.0;
        *beta = 0.0;
    } else {
        d = 1.0 / d;
        *alpha = (q1 + uaub * q2) * d;
        *beta = (uaub * q1 + q2) * d;
    }
}

static int intersect_rect_quad(const double h[2], double p[8], double ret[16]) {
    int nq = 4, nr = 0, dir, sign, i;
    double buffer[16], *q = p, *r = ret;
    for (dir = 0; dir <= 1; dir++) {
        for (sign = -1; sign <= 1; sign += 2) {
            double *pq = q, *pr = r;
            nr = 0;
            for (i = nq; i > 0; i--) {
                double *nextq;
                if (sign * pq[dir] < h[dir]) {
                    pr[0] = pq[0];
                    pr[1] = pq[1];
                    pr += 2;
                    nr++;
                    if (nr & 8) {
                        q = r;
                        goto done;
                    }
                }
                nextq = (i > 1) ? pq + 2 : q;
                if ((sign * pq[dir] < h[dir]) ^ (sign * nextq[dir] < h[dir])) {
                    pr[1 - dir] = pq[1 - dir] + (nextq[1 - dir] - pq[1 - dir]) / (nextq[dir] - pq[dir]) * (sign * h[dir] - pq[dir]);
                    pr[dir] = sign * h[dir];
                    pr += 2;
                    nr++;
                    if (nr & 8) {
                        q = r;
                        goto done;
                    }
                }
                pq += 2;
            }
            q = r;
            r = (q == ret) ? buffer : ret;
            nq = nr;
        }
    }
done:
    if (q != ret) memcpy(ret, q, (size_t)nr * 2 * sizeof(double));
    return nr;
}

static void cull_points(int n, const double p[], int m, int i0, int iret[]) {
    const double pi = 3.1415927410125732; /* M__PI, 3.14159265f */
    double a, cx, cy, q, A[8];
    int i, j, avail[8];
    if (n == 1) {
        cx = p[0];
        cy = p[1];
    } else if (n == 2) {
        cx = 0.5 * (p[0] + p[2]);
        cy = 0.5 * (p[1] + p[3]);
    } else {
        a = 0.0;
        cx = 0.0;
        cy = 0.0;
        for (i = 0; i < n - 1; i++) {
            q = p[i * 2] * p[i * 2 + 3] - p[i * 2 + 2] * p[i * 2 + 1];
            a += q;
            cx += q * (p[i * 2] + p[i * 2 + 2]);
            cy += q * (p[i * 2 + 1] + p[i * 2 + 3]);
        }
        q = p[n * 2 - 2] * p[1] - p[0] * p[n * 2 - 1];
        if (fabs(a + q) > RVP_EPSILON)
            a = 1.0 / (3.0 * (a + q));
        else
            a = 1e18; /* BT_LARGE_FLOAT */
        cx = a * (cx + q * (p[n * 2 - 2] + p[0]));
        cy = a * (cy + q * (p[n * 2 - 1] + p[1]));
    }
    for (i = 0; i < n; i++) A[i] = atan2(p[i * 2 + 1] - cy, p[i * 2] - cx);
    for (i = 0; i < n; i++) avail[i] = 1;
    avail[i0] = 0;
    iret[0] = i0;
    iret++;
    for (j = 1; j < m; j++) {
        double maxdiff = 1e9, diff;
        a = (double)j * (2.0 * pi / m) + A[i0];
        if (a > pi) a -= 2.0 * pi;
        *iret = i0;
        for (i = 0; i < n; i++) {
            if (avail[i]) {
                diff = fabs(A[i] - a);
                if (diff > pi) diff = 2.0 * pi - diff;
                if (diff < maxdiff) {
                    maxdiff = diff;
                    *iret = i;
                }
            }
        }
        avail[*iret] = 0;
        iret++;
    }
}

static int box_box(const RvPhysBody *b1, const RvPhysBody *b2, RvPhysContactOut *out) {
    const double fudge = 1.05;
    const double *R1 = b1->xf.r, *R2 = b2->xf.r, *p1 = b1->xf.t, *p2 = b2->xf.t;
    double p[3], pp[3], normalC[3] = {0.0, 0.0, 0.0}, normal[3], A[3], B[3], c1v[3][3], c2v[3][3];
    double R11, R12, R13, R21, R22, R23, R31, R32, R33, Q11, Q12, Q13, Q21, Q22, Q23, Q31, Q32, Q33, s, s2, l, depth;
    int i, j, invert_normal, code, normal_r = -1, count = 0;
    for (i = 0; i < 3; i++) {
        m3_col(c1v[i], R1, i);
        m3_col(c2v[i], R2, i);
    }
    v3_sub(p, p2, p1);
    m3_tmul_v(pp, R1, p);
    v3_copy(A, b1->size);
    v3_copy(B, b2->size);
    R11 = v3_dot(c1v[0], c2v[0]); R12 = v3_dot(c1v[0], c2v[1]); R13 = v3_dot(c1v[0], c2v[2]);
    R21 = v3_dot(c1v[1], c2v[0]); R22 = v3_dot(c1v[1], c2v[1]); R23 = v3_dot(c1v[1], c2v[2]);
    R31 = v3_dot(c1v[2], c2v[0]); R32 = v3_dot(c1v[2], c2v[1]); R33 = v3_dot(c1v[2], c2v[2]);
    Q11 = fabs(R11); Q12 = fabs(R12); Q13 = fabs(R13);
    Q21 = fabs(R21); Q22 = fabs(R22); Q23 = fabs(R23);
    Q31 = fabs(R31); Q32 = fabs(R32); Q33 = fabs(R33);
#define TST(expr1, expr2, nr, cc)                                                                                    \
    s2 = fabs(expr1) - (expr2);                                                                                      \
    if (s2 > 0) return 0;                                                                                            \
    if (s2 > s) {                                                                                                    \
        s = s2;                                                                                                      \
        normal_r = (nr);                                                                                             \
        invert_normal = ((expr1) < 0);                                                                               \
        code = (cc);                                                                                                 \
    }
    s = -3.402823466e+38; /* -dInfinity */
    invert_normal = 0;
    code = 0;
    TST(pp[0], (A[0] + B[0] * Q11 + B[1] * Q12 + B[2] * Q13), 0, 1);
    TST(pp[1], (A[1] + B[0] * Q21 + B[1] * Q22 + B[2] * Q23), 1, 2);
    TST(pp[2], (A[2] + B[0] * Q31 + B[1] * Q32 + B[2] * Q33), 2, 3);
    TST(v3_dot(c2v[0], p), (A[0] * Q11 + A[1] * Q21 + A[2] * Q31 + B[0]), 3, 4);
    TST(v3_dot(c2v[1], p), (A[0] * Q12 + A[1] * Q22 + A[2] * Q32 + B[1]), 4, 5);
    TST(v3_dot(c2v[2], p), (A[0] * Q13 + A[1] * Q23 + A[2] * Q33 + B[2]), 5, 6);
#undef TST
#define TST(expr1, expr2, n1, n2, n3, cc)                                                                            \
    s2 = fabs(expr1) - (expr2);                                                                                      \
    if (s2 > 0) return 0;                                                                                            \
    l = sqrt((n1) * (n1) + (n2) * (n2) + (n3) * (n3));                                                               \
    if (l > 0) {                                                                                                     \
        s2 /= l;                                                                                                     \
        if (s2 * fudge > s) {                                                                                        \
            s = s2;                                                                                                  \
            normal_r = -1;                                                                                           \
            normalC[0] = (n1) / l;                                                                                   \
            normalC[1] = (n2) / l;                                                                                   \
            normalC[2] = (n3) / l;                                                                                   \
            invert_normal = ((expr1) < 0);                                                                           \
            code = (cc);                                                                                             \
        }                                                                                                            \
    }
    TST(pp[2] * R21 - pp[1] * R31, (A[1] * Q31 + A[2] * Q21 + B[1] * Q13 + B[2] * Q12), 0, -R31, R21, 7);
    TST(pp[2] * R22 - pp[1] * R32, (A[1] * Q32 + A[2] * Q22 + B[0] * Q13 + B[2] * Q11), 0, -R32, R22, 8);
    TST(pp[2] * R23 - pp[1] * R33, (A[1] * Q33 + A[2] * Q23 + B[0] * Q12 + B[1] * Q11), 0, -R33, R23, 9);
    TST(pp[0] * R31 - pp[2] * R11, (A[0] * Q31 + A[2] * Q11 + B[1] * Q23 + B[2] * Q22), R31, 0, -R11, 10);
    TST(pp[0] * R32 - pp[2] * R12, (A[0] * Q32 + A[2] * Q12 + B[0] * Q23 + B[2] * Q21), R32, 0, -R12, 11);
    TST(pp[0] * R33 - pp[2] * R13, (A[0] * Q33 + A[2] * Q13 + B[0] * Q22 + B[1] * Q21), R33, 0, -R13, 12);
    TST(pp[1] * R11 - pp[0] * R21, (A[0] * Q21 + A[1] * Q11 + B[1] * Q33 + B[2] * Q32), -R21, R11, 0, 13);
    TST(pp[1] * R12 - pp[0] * R22, (A[0] * Q22 + A[1] * Q12 + B[0] * Q33 + B[2] * Q31), -R22, R12, 0, 14);
    TST(pp[1] * R13 - pp[0] * R23, (A[0] * Q23 + A[1] * Q13 + B[0] * Q32 + B[1] * Q31), -R23, R13, 0, 15);
#undef TST
    if (!code) return 0;
    if (normal_r >= 0)
        v3_copy(normal, normal_r < 3 ? c1v[normal_r] : c2v[normal_r - 3]);
    else
        m3_mul_v(normal, R1, normalC);
    if (invert_normal) v3_scale(normal, normal, -1.0);
    depth = -s;
    if (code > 6) { /* edge-edge */
        double pa[3], pb[3], ua[3], ub[3], alpha, beta, sign;
        v3_copy(pa, p1);
        for (j = 0; j < 3; j++) {
            sign = v3_dot(normal, c1v[j]) > 0 ? 1.0 : -1.0;
            v3_mad(pa, pa, c1v[j], sign * A[j]);
        }
        v3_copy(pb, p2);
        for (j = 0; j < 3; j++) {
            sign = v3_dot(normal, c2v[j]) > 0 ? -1.0 : 1.0;
            v3_mad(pb, pb, c2v[j], sign * B[j]);
        }
        v3_copy(ua, c1v[(code - 7) / 3]);
        v3_copy(ub, c2v[(code - 7) % 3]);
        line_closest(pa, ua, pb, ub, &alpha, &beta);
        v3_mad(pa, pa, ua, alpha);
        v3_mad(pb, pb, ub, beta);
        v3_scale(out[0].normal, normal, -1.0);
        v3_copy(out[0].point_b, pb);
        out[0].distance = -depth;
        return 1;
    }
    {
        const double(*Ra)[3], (*Rb)[3], *pa, *pb, *Sa, *Sb;
        double normal2[3], nr[3], anr[3], center[3], quad[8], rect[2], ret[16], point[3 * 8], dep[8];
        double c1, c2, m11, m12, m21, m22, det1;
        int lanr, a1, a2, codeN, code1, code2, n, cnum = 0, maxc = 4;
        if (code <= 3) {
            Ra = (const double(*)[3])c1v;
            Rb = (const double(*)[3])c2v;
            pa = p1;
            pb = p2;
            Sa = A;
            Sb = B;
            v3_copy(normal2, normal);
        } else {
            Ra = (const double(*)[3])c2v;
            Rb = (const double(*)[3])c1v;
            pa = p2;
            pb = p1;
            Sa = B;
            Sb = A;
            v3_scale(normal2, normal, -1.0);
        }
        for (i = 0; i < 3; i++) nr[i] = v3_dot(Rb[i], normal2);
        for (i = 0; i < 3; i++) anr[i] = fabs(nr[i]);
        if (anr[1] > anr[0]) {
            if (anr[1] > anr[2]) {
                a1 = 0; lanr = 1; a2 = 2;
            } else {
                a1 = 0; a2 = 1; lanr = 2;
            }
        } else {
            if (anr[0] > anr[2]) {
                lanr = 0; a1 = 1; a2 = 2;
            } else {
                a1 = 0; a2 = 1; lanr = 2;
            }
        }
        for (i = 0; i < 3; i++)
            center[i] = nr[lanr] < 0 ? pb[i] - pa[i] + Sb[lanr] * Rb[lanr][i] : pb[i] - pa[i] - Sb[lanr] * Rb[lanr][i];
        codeN = code <= 3 ? code - 1 : code - 4;
        if (codeN == 0) {
            code1 = 1; code2 = 2;
        } else if (codeN == 1) {
            code1 = 0; code2 = 2;
        } else {
            code1 = 0; code2 = 1;
        }
        c1 = v3_dot(center, Ra[code1]);
        c2 = v3_dot(center, Ra[code2]);
        m11 = v3_dot(Ra[code1], Rb[a1]);
        m12 = v3_dot(Ra[code1], Rb[a2]);
        m21 = v3_dot(Ra[code2], Rb[a1]);
        m22 = v3_dot(Ra[code2], Rb[a2]);
        {
            double k1 = m11 * Sb[a1], k2 = m21 * Sb[a1], k3 = m12 * Sb[a2], k4 = m22 * Sb[a2];
            quad[0] = c1 - k1 - k3;
            quad[1] = c2 - k2 - k4;
            quad[2] = c1 - k1 + k3;
            quad[3] = c2 - k2 + k4;
            quad[4] = c1 + k1 + k3;
            quad[5] = c2 + k2 + k4;
            quad[6] = c1 + k1 - k3;
            quad[7] = c2 + k2 - k4;
        }
        rect[0] = Sa[code1];
        rect[1] = Sa[code2];
        n = intersect_rect_quad(rect, quad, ret);
        if (n < 1) return 0;
        det1 = 1.0 / (m11 * m22 - m12 * m21);
        m11 *= det1;
        m12 *= det1;
        m21 *= det1;
        m22 *= det1;
        for (j = 0; j < n; j++) {
            double k1 = m22 * (ret[j * 2] - c1) - m12 * (ret[j * 2 + 1] - c2);
            double k2 = -m21 * (ret[j * 2] - c1) + m11 * (ret[j * 2 + 1] - c2);
            for (i = 0; i < 3; i++) point[cnum * 3 + i] = center[i] + k1 * Rb[a1][i] + k2 * Rb[a2][i];
            dep[cnum] = Sa[codeN] - v3_dot(normal2, point + cnum * 3);
            if (dep[cnum] >= 0) {
                ret[cnum * 2] = ret[j * 2];
                ret[cnum * 2 + 1] = ret[j * 2 + 1];
                cnum++;
            }
        }
        if (cnum < 1) return 0;
        if (maxc > cnum) maxc = cnum;
        if (cnum <= maxc) {
            for (j = 0; j < cnum; j++) {
                v3_add(out[count].point_b, point + j * 3, pa);
                v3_scale(out[count].normal, normal, -1.0);
                out[count].distance = -dep[j];
                count++;
            }
        } else {
            int i1 = 0, iret[8];
            double maxdepth = dep[0];
            for (i = 1; i < cnum; i++)
                if (dep[i] > maxdepth) {
                    maxdepth = dep[i];
                    i1 = i;
                }
            cull_points(cnum, ret, maxc, i1, iret);
            for (j = 0; j < maxc; j++) {
                v3_add(out[count].point_b, point + iret[j] * 3, pa);
                v3_scale(out[count].normal, normal, -1.0);
                out[count].distance = -dep[iret[j]];
                count++;
            }
        }
    }
    return count;
}

/* convex a against the ground plane y = 0 (btConvexPlaneCollisionAlgorithm: the support point of
   the shape, margin included, against the plane) */
static int convex_ground(const RvPhysBody *a, double threshold, RvPhysContactOut *out) {
    double v[3];
    int i;
    if (a->shape == RV_PHYS_SPHERE) {
        v3_copy(v, a->xf.t);
        v[1] -= a->size[0];
    } else if (a->shape == RV_PHYS_BOX) {
        v3_copy(v, a->xf.t);
        for (i = 0; i < 3; i++) {
            double ax[3];
            m3_col(ax, a->xf.r, i);
            v3_mad(v, v, ax, (-ax[1] >= 0.0 ? 1.0 : -1.0) * a->size[i]);
        }
    } else {
        double u[3];
        m3_col(u, a->xf.r, 1);
        v3_mad(v, a->xf.t, u, (-u[1] >= 0.0 ? 1.0 : -1.0) * 0.5 * a->size[1]);
        v[1] -= a->size[0];
    }
    out->distance = v[1];
    if (!(out->distance < threshold)) return 0;
    v3_set(out->normal, 0.0, 1.0, 0.0);
    v3_set(out->point_b, v[0], 0.0, v[2]);
    return 1;
}

/* every contact the pair's algorithm would hand to addContactPoint this step, in (a, b) order */
static int narrow(const RvPhysWorld *w, int ia, int ib, double threshold, RvPhysContactOut *out) {
    const RvPhysBody *a = &w->bodies[ia], *b;
    int n = 0, sa = a->shape, sb, i;
    if (ib == RV_PHYS_GROUND) return convex_ground(a, threshold, out);
    b = &w->bodies[ib];
    sb = b->shape;
    if (sa == RV_PHYS_SPHERE && sb == RV_PHYS_SPHERE) {
        n = sphere_sphere(a, b, out);
    } else if (sa == RV_PHYS_SPHERE && sb == RV_PHYS_BOX) {
        n = sphere_box(a, b, out);
    } else if (sa == RV_PHYS_BOX && sb == RV_PHYS_SPHERE) {
        n = sphere_box(b, a, out);
        if (n) swap_contact(out);
    } else if (sa == RV_PHYS_SPHERE && sb == RV_PHYS_CAPSULE) {
        n = sphere_capsule(a, b, out) && out->distance < threshold;
    } else if (sa == RV_PHYS_CAPSULE && sb == RV_PHYS_SPHERE) {
        n = sphere_capsule(b, a, out) && out->distance < threshold;
        if (n) swap_contact(out);
    } else if (sa == RV_PHYS_BOX && sb == RV_PHYS_BOX) {
        n = box_box(a, b, out);
    } else if (sa == RV_PHYS_BOX && sb == RV_PHYS_CAPSULE) {
        n = box_capsule(a, b, threshold, out);
    } else if (sa == RV_PHYS_CAPSULE && sb == RV_PHYS_BOX) {
        n = box_capsule(b, a, threshold, out);
        if (n) swap_contact(out);
    } else {
        n = capsule_capsule(a, b, threshold, out);
    }
    /* btManifoldResult::addContactPoint drops points beyond the breaking threshold */
    for (i = 0; i < n;) {
        if (out[i].distance > threshold) {
            out[i] = out[n - 1];
            n--;
        } else {
            i++;
        }
    }
    return n;
}

static double pair_threshold(const RvPhysWorld *w, int a, int b) {
    double ta = w->bodies[a].breaking;
    if (b == RV_PHYS_GROUND) return ta;
    return ta < w->bodies[b].breaking ? ta : w->bodies[b].breaking;
}

int rv_phys_collide(const RvPhysWorld *w, int a, int b, RvPhysContactOut *out, int max) {
    RvPhysContactOut tmp[8];
    int n, i, lo = a, hi = b;
    if (b != RV_PHYS_GROUND && b < a) {
        lo = b;
        hi = a;
    }
    n = narrow(w, lo, hi, pair_threshold(w, lo, hi), tmp);
    if (lo != a)
        for (i = 0; i < n; i++) swap_contact(&tmp[i]);
    if (n > max) n = max;
    memcpy(out, tmp, sizeof(RvPhysContactOut) * (size_t)n);
    return n;
}

/* ------------------------------------------------------------------ manifolds */

/* sortCachedPoints: which of the 4 points the new one replaces (keep the deepest, maximise area) */
static int sort_cached(const RvPhysManifold *m, const RvPhysContact *pt) {
    int maxi = -1, i, best = -1;
    double maxpen = pt->distance, res[4] = {0.0, 0.0, 0.0, 0.0}, a[3], b[3], c[3], bv = -1e18;
    for (i = 0; i < 4; i++)
        if (m->pts[i].distance < maxpen) {
            maxi = i;
            maxpen = m->pts[i].distance;
        }
    if (maxi != 0) {
        v3_sub(a, pt->local_a, m->pts[1].local_a);
        v3_sub(b, m->pts[3].local_a, m->pts[2].local_a);
        v3_cross(c, a, b);
        res[0] = v3_len2(c);
    }
    if (maxi != 1) {
        v3_sub(a, pt->local_a, m->pts[0].local_a);
        v3_sub(b, m->pts[3].local_a, m->pts[2].local_a);
        v3_cross(c, a, b);
        res[1] = v3_len2(c);
    }
    if (maxi != 2) {
        v3_sub(a, pt->local_a, m->pts[0].local_a);
        v3_sub(b, m->pts[3].local_a, m->pts[1].local_a);
        v3_cross(c, a, b);
        res[2] = v3_len2(c);
    }
    if (maxi != 3) {
        v3_sub(a, pt->local_a, m->pts[0].local_a);
        v3_sub(b, m->pts[2].local_a, m->pts[1].local_a);
        v3_cross(c, a, b);
        res[3] = v3_len2(c);
    }
    for (i = 0; i < 4; i++) /* closestAxis4: largest absolute value, first on ties */
        if (fabs(res[i]) > bv) {
            bv = fabs(res[i]);
            best = i;
        }
    return best < 0 ? 0 : best;
}

static void manifold_add(RvPhysManifold *m, const RvXform *xa, const RvXform *xb, const RvPhysContactOut *c,
                         double friction, double restitution) {
    RvPhysContact np;
    double pa[3], best = m->threshold * m->threshold;
    int idx = -1, i;
    if (c->distance > m->threshold) return;
    memset(&np, 0, sizeof np);
    v3_mad(pa, c->point_b, c->normal, c->distance);
    xf_inv_point(np.local_a, xa, pa);
    xf_inv_point(np.local_b, xb, c->point_b);
    v3_copy(np.world_a, pa);
    v3_copy(np.world_b, c->point_b);
    v3_copy(np.normal, c->normal);
    np.distance = c->distance;
    np.friction = friction;
    np.restitution = restitution;
    for (i = 0; i < m->count; i++) { /* getCacheEntry */
        double d[3], dd;
        v3_sub(d, m->pts[i].local_a, np.local_a);
        dd = v3_dot(d, d);
        if (dd < best) {
            best = dd;
            idx = i;
        }
    }
    if (idx >= 0) { /* replaceContactPoint keeps the impulses and the lifetime */
        np.impulse = m->pts[idx].impulse;
        np.friction_impulse = m->pts[idx].friction_impulse;
        np.lifetime = m->pts[idx].lifetime;
        m->pts[idx] = np;
    } else if (m->count == RV_PHYS_MANIFOLD_POINTS) {
        m->pts[sort_cached(m, &np)] = np;
    } else {
        m->pts[m->count++] = np;
    }
}

static void manifold_remove(RvPhysManifold *m, int i) {
    int last = m->count - 1;
    if (i != last) m->pts[i] = m->pts[last];
    m->count--;
}

static void manifold_refresh(RvPhysManifold *m, const RvXform *xa, const RvXform *xb) {
    int i;
    double t2 = m->threshold * m->threshold;
    for (i = m->count - 1; i >= 0; i--) {
        RvPhysContact *p = &m->pts[i];
        double d[3];
        xf_point(p->world_a, xa, p->local_a);
        xf_point(p->world_b, xb, p->local_b);
        v3_sub(d, p->world_a, p->world_b);
        p->distance = v3_dot(d, p->normal);
        p->lifetime++;
    }
    for (i = m->count - 1; i >= 0; i--) {
        RvPhysContact *p = &m->pts[i];
        if (!(p->distance <= m->threshold)) {
            manifold_remove(m, i);
        } else {
            double proj[3], diff[3];
            v3_mad(proj, p->world_a, p->normal, -p->distance);
            v3_sub(diff, p->world_b, proj);
            if (v3_dot(diff, diff) > t2) manifold_remove(m, i);
        }
    }
}

/* ------------------------------------------------------------------ the step's collision pass */

static int is_fixed(const RvPhysBody *b) { return b->inv_mass == 0.0; }

static int pair_cmp(const void *x, const void *y) {
    long long a = *(const long long *)x, b = *(const long long *)y;
    return a < b ? -1 : a > b ? 1 : 0;
}

int rvp_collide_world(RvPhysWorld *w) {
    struct RvPhysScratch *s = w->scratch;
    int n = w->body_count, i, k, np = 0, nm = 0, oi = 0, active = 0;
    long long stride = (long long)n + 1;
    const RvXform ground_xf = {{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0}, {0.0, 0.0, 0.0}};
    for (i = 0; i < n; i++) rvp_body_aabb(&w->bodies[i]);
    /* sweep on x: keep last step's order and insertion-sort it (ties by index) */
    if (!rvp_grow((void **)&s->order, &s->ocap, n + 1, sizeof(int))) return -1;
    if (s->order_n != n) {
        for (i = 0; i < n; i++) s->order[i] = i;
        s->order_n = n;
    }
    for (i = 1; i < n; i++) {
        int v = s->order[i];
        double key = w->bodies[v].aabb_min[0];
        k = i - 1;
        while (k >= 0 && (w->bodies[s->order[k]].aabb_min[0] > key ||
                          (w->bodies[s->order[k]].aabb_min[0] == key && s->order[k] > v))) {
            s->order[k + 1] = s->order[k];
            k--;
        }
        s->order[k + 1] = v;
    }
    if (w->params.collisions) {
        for (i = 0; i < n; i++) {
            const RvPhysBody *a = &w->bodies[s->order[i]];
            for (k = i + 1; k < n; k++) {
                int ib = s->order[k], ia = s->order[i];
                const RvPhysBody *b = &w->bodies[ib];
                if (b->aabb_min[0] > a->aabb_max[0]) break;
                if (a->aabb_min[1] > b->aabb_max[1] || a->aabb_max[1] < b->aabb_min[1] || a->aabb_min[2] > b->aabb_max[2] ||
                    a->aabb_max[2] < b->aabb_min[2])
                    continue;
                if (!((a->group & b->mask) && (b->group & a->mask))) continue;
                if (is_fixed(a) && is_fixed(b)) continue; /* no response between static/kinematic */
                if (!rvp_grow((void **)&s->pairs, &s->pcap, np + 1, sizeof(long long))) return -1;
                s->pairs[np++] = ia < ib ? (long long)ia * stride + (ib + 1) : (long long)ib * stride + (ia + 1);
            }
        }
    }
    if (w->params.ground)
        for (i = 0; i < n; i++)
            if (!is_fixed(&w->bodies[i])) {
                if (!rvp_grow((void **)&s->pairs, &s->pcap, np + 1, sizeof(long long))) return -1;
                s->pairs[np++] = (long long)i * stride + 0; /* b = RV_PHYS_GROUND sorts first */
            }
    qsort(s->pairs, (size_t)np, sizeof(long long), pair_cmp);
    w->stats.pairs = np;
    /* merge with last step's manifolds: kept pairs keep their points */
    if (!rvp_grow((void **)&s->mbuf, &s->mcap, np + 1, sizeof(RvPhysManifold))) return -1;
    for (i = 0; i < np; i++) {
        long long key = s->pairs[i];
        int a = (int)(key / stride), b = (int)(key % stride) - 1;
        RvPhysManifold *m = &s->mbuf[nm++];
        while (oi < w->manifold_count &&
               ((long long)w->manifolds[oi].a * stride + (w->manifolds[oi].b + 1)) < key)
            oi++;
        if (oi < w->manifold_count && ((long long)w->manifolds[oi].a * stride + (w->manifolds[oi].b + 1)) == key) {
            *m = w->manifolds[oi++];
        } else {
            memset(m, 0, sizeof *m);
            m->a = a;
            m->b = b;
            m->threshold = pair_threshold(w, a, b);
        }
    }
    {
        RvPhysManifold *t = w->manifolds;
        int tc = w->manifold_cap;
        w->manifolds = s->mbuf;
        w->manifold_cap = s->mcap;
        w->manifold_count = nm;
        s->mbuf = t;
        s->mcap = tc;
    }
    /* narrowphase: new points, then refresh (as every Bullet 2.75 algorithm does) */
    for (i = 0; i < nm; i++) {
        RvPhysManifold *m = &w->manifolds[i];
        const RvPhysBody *a = &w->bodies[m->a];
        const RvXform *xb = m->b >= 0 ? &w->bodies[m->b].xf : &ground_xf;
        double fb = m->b >= 0 ? w->bodies[m->b].friction : 0.5, rb = m->b >= 0 ? w->bodies[m->b].restitution : 0.0;
        double friction = a->friction * fb, restitution = a->restitution * rb;
        RvPhysContactOut c[8];
        int nc = narrow(w, m->a, m->b, m->threshold, c);
        if (friction < -10.0) friction = -10.0;
        if (friction > 10.0) friction = 10.0;
        for (k = 0; k < nc; k++) manifold_add(m, &a->xf, xb, &c[k], friction, restitution);
        manifold_refresh(m, &a->xf, xb);
        if (m->count) active++;
    }
    w->stats.manifolds = active;
    return 0;
}
