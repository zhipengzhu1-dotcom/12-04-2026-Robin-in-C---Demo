/*
 * rv_alive_shape.c - her shape, for keeping the hands out of her (layer 3 of Robin alive; see
 * rv_alive.h).
 *
 * Built once from the rest mesh. The trunk and head are star-shaped maps, each riding on one bone:
 * rows of heights along the bone's vertical axis, and in each row the outermost radius of her
 * surface per 10-degree sector. Hips (with the skirt as it hangs at rest), waist, the two chest
 * segments (with the chest piece), neck and head (face and skull, not the hair). The other arm is
 * three capsules (upper arm, forearm, hand) with radii fitted to its skin.
 *
 * A point with a radius is inside a map where it sits closer to the axis than the surface plus the
 * radius; it is pushed straight out from the axis. The maps are a little fuller than she is
 * (every sector takes the largest radius of itself and its neighbours), so a hand they keep out
 * does not touch the mesh unless it is meant to.
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "rv_alive_int.h"

#define PI_D 3.14159265358979323846
#define DY 0.15
/* the widest run of empty sectors in a row that is bridged between its neighbours; a wider one is
   open (at the top of the upper chest only the collar behind her neck is there, and bridging round
   the front made a wall under her chin that held a hand at her cheek off her face) */
#define GAP_MAX 4

static const int map_bones[RV_SHAPE_MAPS] = {RV_AB_LOWER, RV_AB_UPPER, RV_AB_UPPER1, RV_AB_UPPER2, RV_AB_NECK, RV_AB_HEAD};

static int dominant(const PmxVertex *v) {
    switch (v->deform) {
    case 0: return v->bone[0];
    case 1: case 3: return v->weight[0] >= 0.5f ? v->bone[0] : v->bone[1];
    default: {
        int k, best = 0;
        for (k = 1; k < 4; k++)
            if (v->weight[k] > v->weight[best]) best = k;
        return v->bone[best];
    }
    }
}

static double seg_dist(const double p[3], const double a[3], const double b[3], double *u) {
    double ab[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]}, ap[3] = {p[0] - a[0], p[1] - a[1], p[2] - a[2]}, l2, t, d[3];
    l2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
    t = l2 > 1e-12 ? (ap[0] * ab[0] + ap[1] * ab[1] + ap[2] * ab[2]) / l2 : 0.0;
    t = t < 0.0 ? 0.0 : t > 1.0 ? 1.0 : t;
    if (u) *u = t;
    d[0] = ap[0] - t * ab[0];
    d[1] = ap[1] - t * ab[1];
    d[2] = ap[2] - t * ab[2];
    return sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
}

static int cmp_d(const void *a, const void *b) {
    double x = *(const double *)a, y = *(const double *)b;
    return x < y ? -1 : x > y;
}

/* the 90th percentile of vertex distances to the segment a-b (rest), over vertices of bones in set */
static double fit_radius(const PmxModel *pm, const unsigned char *in_set, const double a[3], const double b[3], double umin, double umax,
                         double fallback) {
    double *d = (double *)malloc(sizeof(double) * ((size_t)pm->vertex_count + 1)), r = fallback;
    int i, n = 0;
    if (!d) return fallback;
    for (i = 0; i < pm->vertex_count; i++) {
        int db = dominant(&pm->vertices[i]);
        double p[3], u, dist;
        if (db < 0 || db >= pm->bone_count || !in_set[db]) continue;
        p[0] = pm->vertices[i].position[0];
        p[1] = pm->vertices[i].position[1];
        p[2] = pm->vertices[i].position[2];
        dist = seg_dist(p, a, b, &u);
        if (u < umin || u > umax) continue;
        d[n++] = dist;
    }
    if (n > 8) {
        qsort(d, (size_t)n, sizeof(double), cmp_d);
        r = d[(int)(0.9 * (n - 1))];
    }
    free(d);
    return r;
}

/* a piece hung on a limb segment a-b (the vertices of the bones in set): how far along it runs
   (5th to 95th percentile, unclamped) and its radius about the segment (95th percentile); radius 0
   when there is none */
static void hung_piece(const PmxModel *pm, const unsigned char *in_set, const double a[3], const double b[3], double u_out[2], double *r_out) {
    double *us = (double *)malloc(sizeof(double) * ((size_t)pm->vertex_count + 1)), *ds = (double *)malloc(sizeof(double) * ((size_t)pm->vertex_count + 1));
    double ab[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]}, l2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
    int i, k, n = 0;
    u_out[0] = u_out[1] = 0.0;
    *r_out = 0.0;
    if (!us || !ds || l2 < 1e-9) {
        free(us);
        free(ds);
        return;
    }
    for (i = 0; i < pm->vertex_count; i++) {
        int db = dominant(&pm->vertices[i]);
        double ap[3], u, q[3];
        if (db < 0 || db >= pm->bone_count || !in_set[db]) continue;
        for (k = 0; k < 3; k++) ap[k] = pm->vertices[i].position[k] - a[k];
        u = (ap[0] * ab[0] + ap[1] * ab[1] + ap[2] * ab[2]) / l2;
        for (k = 0; k < 3; k++) q[k] = ap[k] - u * ab[k];
        us[n] = u;
        ds[n++] = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]);
    }
    if (n >= 8) {
        qsort(us, (size_t)n, sizeof(double), cmp_d);
        qsort(ds, (size_t)n, sizeof(double), cmp_d);
        u_out[0] = us[(int)(0.05 * (n - 1))];
        u_out[1] = us[(int)(0.95 * (n - 1))];
        *r_out = ds[(int)(0.95 * (n - 1))];
    }
    free(us);
    free(ds);
}

static void fit_glove(RvAlive *a, const PmxModel *pm, int s, const unsigned char *in_set);


void rv_shape_init(RvAlive *a, const PmxModel *pm) {
    RvShape *sh = &a->shape;
    int *owner = (int *)malloc(sizeof(int) * ((size_t)pm->bone_count + 1));
    unsigned char *moved = (unsigned char *)calloc((size_t)pm->bone_count + 1, 1), *set = (unsigned char *)calloc((size_t)pm->bone_count + 1, 1);
    double lo[RV_SHAPE_MAPS], hi[RV_SHAPE_MAPS], sx[RV_SHAPE_MAPS], sz[RV_SHAPE_MAPS];
    int cnt[RV_SHAPE_MAPS], i, m, b, s, changed, guard = 0;
    memset(sh, 0, sizeof *sh);
    if (!owner || !moved || !set) {
        free(owner);
        free(moved);
        free(set);
        return;
    }
    /* bones the physics moves */
    for (i = 0; i < pm->rigid_body_count; i++)
        if (pm->rigid_bodies[i].physics_mode != 0 && pm->rigid_bodies[i].bone >= 0) moved[pm->rigid_bodies[i].bone] = 1;
    do {
        changed = 0;
        for (b = 0; b < pm->bone_count; b++)
            if (!moved[b] && pm->bones[b].parent >= 0 && moved[pm->bones[b].parent]) {
                moved[b] = 1;
                changed = 1;
            }
    } while (changed && ++guard < 64);
    /* which map each bone's vertices belong to: the nearest map bone above it; none for the arms,
       the legs below the hips, hair and ornaments (the skirt and the chest piece stay) */
    for (b = 0; b < pm->bone_count; b++) {
        const char *name = pm->bones[b].name ? pm->bones[b].name : "";
        int k = b, g = 0, own = -1;
        if (moved[b] && !strstr(name, "Skirt") && !strstr(name, "Chest") && !strstr(name, "Note") && !strstr(name, "BowTie") &&
            !strstr(name, "\350\203\270") && !strstr(name, "\345\260\273")) {
            owner[b] = -1;
            continue;
        }
        if (strstr(name, "Skirt")) { /* the skirt, as it hangs at rest, goes with the hips whatever it hangs from */
            owner[b] = 0;
            continue;
        }
        while (k >= 0 && g++ < 512 && own < 0) {
            if (k == a->bone[RV_AB_ARM_L] || k == a->bone[RV_AB_ARM_R]) break;
            if (k == a->bone[RV_AB_SHOULDER_L] || k == a->bone[RV_AB_SHOULDER_R]) {
                own = 3; /* the shoulder caps go with the chest */
                break;
            }
            if (k == a->bone[RV_AB_KNEE_L] || k == a->bone[RV_AB_KNEE_R]) break;
            for (m = 0; m < RV_SHAPE_MAPS; m++)
                if (k == a->bone[map_bones[m]]) own = m;
            k = pm->bones[k].parent;
        }
        owner[b] = own;
    }
    for (m = 0; m < RV_SHAPE_MAPS; m++) {
        lo[m] = 1e30;
        hi[m] = -1e30;
        sx[m] = sz[m] = 0.0;
        cnt[m] = 0;
    }
    for (i = 0; i < pm->vertex_count; i++) {
        int db = dominant(&pm->vertices[i]);
        const float *p = pm->vertices[i].position;
        if (db < 0 || db >= pm->bone_count || (m = owner[db]) < 0) continue;
        if (m == 0 && p[1] < 7.0f) continue; /* the hips map stops at the skirt's hem */
        if (p[1] < lo[m]) lo[m] = p[1];
        if (p[1] > hi[m]) hi[m] = p[1];
        sx[m] += p[0];
        sz[m] += p[2];
        cnt[m]++;
    }
    for (m = 0; m < RV_SHAPE_MAPS; m++) {
        RvShapeMap *mp = &sh->map[m];
        mp->bone = map_bones[m];
        if (cnt[m] < 16) continue;
        mp->axis[0] = sx[m] / cnt[m];
        mp->axis[1] = sz[m] / cnt[m];
        mp->y0 = lo[m];
        mp->dy = DY;
        mp->ny = (int)((hi[m] - lo[m]) / DY) + 2;
        if (mp->ny > RV_SHAPE_ROWS) {
            mp->dy = (hi[m] - lo[m]) / (RV_SHAPE_ROWS - 2);
            mp->ny = RV_SHAPE_ROWS;
        }
        for (i = 0; i < mp->ny; i++)
            for (s = 0; s < RV_SHAPE_SECTORS; s++) mp->r[i][s] = -1.0f;
    }
    /* her surface, sampled over every face (a face's corners alone leave gaps on big faces), each
       sample raising the radius of its row and sector */
    for (i = 0; i + 2 < pm->index_count; i += 3) {
        const float *c0 = pm->vertices[pm->indices[i]].position, *c1 = pm->vertices[pm->indices[i + 1]].position;
        const float *c2 = pm->vertices[pm->indices[i + 2]].position;
        int own[3], k, n, u, v;
        double e = 0.0, d;
        for (k = 0; k < 3; k++) {
            int db = dominant(&pm->vertices[pm->indices[i + k]]);
            own[k] = db >= 0 && db < pm->bone_count ? owner[db] : -1;
        }
        for (k = 0; k < 3; k++) {
            const float *pa = k == 0 ? c0 : k == 1 ? c1 : c2, *pb = k == 0 ? c1 : k == 1 ? c2 : c0;
            d = sqrt((double)(pa[0] - pb[0]) * (pa[0] - pb[0]) + (double)(pa[1] - pb[1]) * (pa[1] - pb[1]) + (double)(pa[2] - pb[2]) * (pa[2] - pb[2]));
            if (d > e) e = d;
        }
        n = (int)ceil(e / 0.08);
        if (n < 1) n = 1;
        if (n > 40) n = 40;
        for (k = 0; k < 3; k++) {
            RvShapeMap *mp;
            if ((m = own[k]) < 0 || (k > 0 && m == own[0]) || (k > 1 && m == own[1])) continue;
            mp = &sh->map[m];
            if (mp->ny == 0) continue;
            for (u = 0; u <= n; u++)
                for (v = 0; u + v <= n; v++) {
                    double wa = (double)(n - u - v) / n, wb = (double)u / n, wc = (double)v / n, q[3], dx, dz, r, th;
                    int row, sec, j;
                    for (j = 0; j < 3; j++) q[j] = wa * c0[j] + wb * c1[j] + wc * c2[j];
                    if (m == 0 && q[1] < 7.0) continue; /* the hips map stops at the skirt's hem */
                    dx = q[0] - mp->axis[0];
                    dz = q[2] - mp->axis[1];
                    r = sqrt(dx * dx + dz * dz);
                    th = atan2(dx, dz);
                    row = (int)floor((q[1] - mp->y0) / mp->dy + 0.5);
                    sec = (int)floor((th + PI_D) / (2.0 * PI_D) * RV_SHAPE_SECTORS);
                    if (row < 0 || row >= mp->ny) continue;
                    sec = ((sec % RV_SHAPE_SECTORS) + RV_SHAPE_SECTORS) % RV_SHAPE_SECTORS;
                    if (r > mp->r[row][sec]) mp->r[row][sec] = (float)r;
                }
        }
    }
    for (m = 0; m < RV_SHAPE_MAPS; m++) {
        RvShapeMap *mp = &sh->map[m];
        int row;
        for (row = 0; row < mp->ny; row++) {
            float *r = mp->r[row], tmp[RV_SHAPE_SECTORS];
            int any = 0;
            for (s = 0; s < RV_SHAPE_SECTORS; s++)
                if (r[s] >= 0.0f) any = 1;
            if (!any) { /* an empty row takes the one below (or 0 at the bottom) */
                for (s = 0; s < RV_SHAPE_SECTORS; s++) r[s] = row > 0 ? mp->r[row - 1][s] : 0.0f;
                continue;
            }
            for (s = 0; s < RV_SHAPE_SECTORS; s++) { /* empty sectors: between their nearest filled neighbours */
                int lft = 1, rgt = 1;
                if (r[s] >= 0.0f) {
                    tmp[s] = r[s];
                    continue;
                }
                while (r[(s - lft + RV_SHAPE_SECTORS) % RV_SHAPE_SECTORS] < 0.0f) lft++;
                while (r[(s + rgt) % RV_SHAPE_SECTORS] < 0.0f) rgt++;
                if (lft + rgt - 1 > GAP_MAX) { /* a wide gap is open: nothing of hers is there at this height */
                    tmp[s] = 0.0f;
                    continue;
                }
                tmp[s] = (r[(s - lft + RV_SHAPE_SECTORS) % RV_SHAPE_SECTORS] * rgt + r[(s + rgt) % RV_SHAPE_SECTORS] * lft) / (float)(lft + rgt);
            }
            memcpy(r, tmp, sizeof tmp);
        }
    }
    /* the arms' capsules: radii from their skin */
    for (s = 0; s < 2; s++) {
        int arm = a->bone[s ? RV_AB_ARM_R : RV_AB_ARM_L], elb = a->bone[s ? RV_AB_ELBOW_R : RV_AB_ELBOW_L];
        int wr = a->bone[s ? RV_AB_WRIST_R : RV_AB_WRIST_L], fb = s ? RV_AB_FINGERS_R : RV_AB_FINGERS_L;
        const double *pa = a->rest[s ? RV_AB_ARM_R : RV_AB_ARM_L], *pe = a->rest[s ? RV_AB_ELBOW_R : RV_AB_ELBOW_L];
        const double *pw = a->rest[s ? RV_AB_WRIST_R : RV_AB_WRIST_L], *pm6 = a->rest[fb + 6];
        memset(set, 0, (size_t)pm->bone_count);
        for (b = 0; b < pm->bone_count; b++) {
            int k = b, g = 0;
            if (moved[b]) continue;
            while (k >= 0 && g++ < 512 && k != arm && k != elb) k = pm->bones[k].parent;
            if (k == arm && b != elb) set[b] = 1;
        }
        sh->r_upper[s] = fit_radius(pm, set, pa, pe, 0.15, 0.85, 0.45);
        memset(set, 0, (size_t)pm->bone_count);
        for (b = 0; b < pm->bone_count; b++) {
            int k = b, g = 0;
            if (moved[b]) continue;
            while (k >= 0 && g++ < 512 && k != elb && k != wr) k = pm->bones[k].parent;
            if (k == elb && b != wr) set[b] = 1;
        }
        sh->r_fore[s][0] = fit_radius(pm, set, pe, pw, 0.1, 0.4, 0.33);
        sh->r_fore[s][1] = fit_radius(pm, set, pe, pw, 0.65, 0.95, 0.25);
        memset(set, 0, (size_t)pm->bone_count);
        for (b = 0; b < pm->bone_count; b++) {
            int k = b, g = 0;
            if (moved[b]) continue;
            while (k >= 0 && g++ < 512 && k != wr) k = pm->bones[k].parent;
            if (k == wr) set[b] = 1;
        }
        sh->r_hand[s] = fit_radius(pm, set, pw, pm6, 0.2, 0.9, 0.2);
        fit_glove(a, pm, s, set);
        /* the puffed sleeve: physics bones under the upper arm, not under the elbow */
        memset(set, 0, (size_t)pm->bone_count);
        for (b = 0; b < pm->bone_count; b++) {
            int k = b, g = 0;
            if (!moved[b]) continue;
            while (k >= 0 && g++ < 512 && k != arm && k != elb) k = pm->bones[k].parent;
            if (k == arm) set[b] = 1;
        }
        hung_piece(pm, set, pa, pe, sh->sleeve_u[s], &sh->r_sleeve[s]);
        /* a bracelet: physics bones under the wrist, measured along the forearm */
        memset(set, 0, (size_t)pm->bone_count);
        for (b = 0; b < pm->bone_count; b++) {
            int k = b, g = 0;
            if (!moved[b]) continue;
            while (k >= 0 && g++ < 512 && k != wr) k = pm->bones[k].parent;
            if (k == wr) set[b] = 1;
        }
        hung_piece(pm, set, pe, pw, sh->brace_u[s], &sh->r_brace[s]);
    }
    sh->ok = 1;
    free(owner);
    free(moved);
    free(set);
}

/* balls along arm s's forearm and hand as it stands: centre, radius, and for the forearm how far
   along from the elbow (lev >= 0; -1 for the hand) */
static int arm_balls_at(const RvAlive *a, int s, const double (*wt)[3], const double *rw, double p[RV_SHAPE_BALLS][3], double rad[RV_SHAPE_BALLS],
                        double lev[RV_SHAPE_BALLS]) {
    const double *e = wt[s ? RV_AB_ELBOW_R : RV_AB_ELBOW_L], *w = wt[s ? RV_AB_WRIST_R : RV_AB_WRIST_L];
    int fb = s ? RV_AB_FINGERS_R : RV_AB_FINGERS_L, n = 0, j, k, h0;
    static const double us[4] = {0.0, 0.3, 0.55, 0.8};
    double pn[3];
    const double *n0 = a->palm_n0[s];
    for (j = 0; j < 4; j++) {
        for (k = 0; k < 3; k++) p[n][k] = e[k] + us[j] * (w[k] - e[k]);
        rad[n] = a->shape.r_fore[s][0] + (a->shape.r_fore[s][1] - a->shape.r_fore[s][0]) * us[j];
        lev[n++] = us[j];
    }
    for (k = 0; k < 3; k++) pn[k] = rw[3 * k] * n0[0] + rw[3 * k + 1] * n0[1] + rw[3 * k + 2] * n0[2]; /* the palm's normal now */
    h0 = n;
    for (k = 0; k < 3; k++) p[n][k] = w[k] + 0.07 * pn[k];
    rad[n] = 0.25;
    lev[n++] = -1.0;
    for (j = 0; j < 2; j++) { /* the palm, near the wrist and in the middle */
        for (k = 0; k < 3; k++) p[n][k] = w[k] + (j ? 0.6 : 0.25) * (wt[fb + 6][k] - w[k]) + (j ? RV_SHAPE_PALM_OFF : 0.08) * pn[k];
        rad[n] = j ? RV_SHAPE_PALM_R : 0.15;
        lev[n++] = -1.0;
    }
    for (j = 1; j < 5; j++) { /* knuckles */
        for (k = 0; k < 3; k++) p[n][k] = wt[fb + 3 * j][k] + 0.05 * pn[k];
        rad[n] = 0.12;
        lev[n++] = -1.0;
    }
    for (j = 0; j < 5; j++) { /* finger tips: past the last joint by most of the last segment */
        const double *l2 = wt[fb + 3 * j + 2], *l1 = wt[fb + 3 * j + 1];
        for (k = 0; k < 3; k++) p[n][k] = l2[k] + 0.7 * (l2[k] - l1[k]) + 0.03 * pn[k];
        rad[n] = 0.08;
        lev[n++] = -1.0;
    }
    for (j = 0; j < 5; j++) { /* the middle of each finger */
        for (k = 0; k < 3; k++) p[n][k] = 0.5 * (wt[fb + 3 * j + 1][k] + wt[fb + 3 * j + 2][k]) + 0.03 * pn[k];
        rad[n] = 0.09;
        lev[n++] = -1.0;
    }
    for (j = 0; j < 2; j++) { /* the thumb's root and middle (the root is the ball of the thumb) */
        for (k = 0; k < 3; k++) p[n][k] = 0.5 * (wt[fb + j][k] + wt[fb + j + 1][k]);
        rad[n] = j ? 0.09 : 0.13;
        lev[n++] = -1.0;
    }
    for (j = 1; j < 5; j++) { /* the first bone of each finger, between the knuckle and the middle */
        for (k = 0; k < 3; k++) p[n][k] = 0.5 * (wt[fb + 3 * j][k] + wt[fb + 3 * j + 1][k]) + 0.04 * pn[k];
        rad[n] = 0.10;
        lev[n++] = -1.0;
    }
    (void)h0;
    return n;
}

int rv_shape_arm_balls(const RvAlive *a, int s, double p[RV_SHAPE_BALLS][3], double rad[RV_SHAPE_BALLS], double lev[RV_SHAPE_BALLS]) {
    return arm_balls_at(a, s, (const double (*)[3])a->world_t, a->world_r[s ? RV_AB_WRIST_R : RV_AB_WRIST_L], p, rad, lev);
}

/* a point in world space into a table bone's rest space */
static void to_rest(const RvAlive *a, int ab, const double p[3], double l[3]) {
    const double *r = a->world_r[ab], *t = a->world_t[ab];
    double d[3] = {p[0] - t[0], p[1] - t[1], p[2] - t[2]};
    l[0] = r[0] * d[0] + r[3] * d[1] + r[6] * d[2] + a->rest[ab][0];
    l[1] = r[1] * d[0] + r[4] * d[1] + r[7] * d[2] + a->rest[ab][1];
    l[2] = r[2] * d[0] + r[5] * d[1] + r[8] * d[2] + a->rest[ab][2];
}

double rv_shape_map_radius(const RvShapeMap *mp, double y, double th) {
    double fr = (y - mp->y0) / mp->dy, fs = (th + PI_D) / (2.0 * PI_D) * RV_SHAPE_SECTORS - 0.5, w, v;
    int r0, s0, s1;
    if (mp->ny < 2 || fr < 0.0 || fr > mp->ny - 1) return -1.0;
    r0 = (int)floor(fr);
    if (r0 >= mp->ny - 1) r0 = mp->ny - 2;
    w = fr - r0;
    s0 = (int)floor(fs);
    v = fs - s0;
    s0 = ((s0 % RV_SHAPE_SECTORS) + RV_SHAPE_SECTORS) % RV_SHAPE_SECTORS;
    s1 = (s0 + 1) % RV_SHAPE_SECTORS;
    return (1.0 - w) * ((1.0 - v) * mp->r[r0][s0] + v * mp->r[r0][s1]) + w * ((1.0 - v) * mp->r[r0 + 1][s0] + v * mp->r[r0 + 1][s1]);
}

static double capsule_push(const double p[3], double rad, const double a[3], const double b[3], double ra, double rb, double push[3]) {
    double u, d = seg_dist(p, a, b, &u), rr = ra + (rb - ra) * u + rad, q[3], k;
    int i;
    if (d >= rr) return 0.0;
    for (i = 0; i < 3; i++) q[i] = a[i] + u * (b[i] - a[i]);
    k = d > 1e-9 ? (rr - d) / d : 0.0;
    for (i = 0; i < 3; i++) push[i] = d > 1e-9 ? (p[i] - q[i]) * k : 0.0;
    if (d <= 1e-9) push[2] = -(rr - d);
    return rr - d;
}

double rv_shape_push(const RvAlive *a, int side, const double p[3], double rad, double push[3]) {
    return rv_shape_push_of(a, side, p, rad, push, RV_SHAPE_BODY | RV_SHAPE_ARM);
}

double rv_shape_push_of(const RvAlive *a, int side, const double p[3], double rad, double push[3], int what) {
    const RvShape *sh = &a->shape;
    double best = 0.0, tmp[3];
    int m, o = 1 - side, k;
    push[0] = push[1] = push[2] = 0.0;
    if (!sh->ok) return 0.0;
    for (m = 0; m < RV_SHAPE_MAPS && (what & RV_SHAPE_BODY); m++) {
        const RvShapeMap *mp = &sh->map[m];
        double l[3], dx, dz, r, th, R, depth, dir[3];
        if (mp->ny < 2) continue;
        to_rest(a, mp->bone, p, l);
        dx = l[0] - mp->axis[0];
        dz = l[2] - mp->axis[1];
        r = sqrt(dx * dx + dz * dz);
        th = atan2(dx, dz);
        R = rv_shape_map_radius(mp, l[1], th);
        if (R < 0.0) continue;
        depth = R + rad - r;
        if (depth <= best) continue;
        best = depth;
        if (r > 1e-6) {
            dx /= r;
            dz /= r;
        } else {
            dx = 0.0;
            dz = -1.0;
        }
        {
            const double *rr = a->world_r[mp->bone];
            dir[0] = rr[0] * dx + rr[2] * dz;
            dir[1] = rr[3] * dx + rr[5] * dz;
            dir[2] = rr[6] * dx + rr[8] * dz;
        }
        for (k = 0; k < 3; k++) push[k] = dir[k] * depth;
    }
    if (what & RV_SHAPE_LIMB) { /* the other arm */
        int ia = o ? RV_AB_ARM_R : RV_AB_ARM_L, ie = o ? RV_AB_ELBOW_R : RV_AB_ELBOW_L, iw = o ? RV_AB_WRIST_R : RV_AB_WRIST_L;
        int fb = o ? RV_AB_FINGERS_R : RV_AB_FINGERS_L;
        double d;
        d = capsule_push(p, rad, a->world_t[ia], a->world_t[ie], sh->r_upper[o], sh->r_upper[o], tmp);
        if (d > best) {
            best = d;
            memcpy(push, tmp, sizeof tmp);
        }
        d = capsule_push(p, rad, a->world_t[ie], a->world_t[iw], sh->r_fore[o][0], sh->r_fore[o][1], tmp);
        if (d > best) {
            best = d;
            memcpy(push, tmp, sizeof tmp);
        }
        if (sh->r_sleeve[o] > 0.0) { /* its puffed sleeve */
            double s0[3], s1[3];
            for (k = 0; k < 3; k++) {
                s0[k] = a->world_t[ia][k] + sh->sleeve_u[o][0] * (a->world_t[ie][k] - a->world_t[ia][k]);
                s1[k] = a->world_t[ia][k] + sh->sleeve_u[o][1] * (a->world_t[ie][k] - a->world_t[ia][k]);
            }
            d = capsule_push(p, rad, s0, s1, sh->r_sleeve[o], sh->r_sleeve[o], tmp);
            if (d > best) {
                best = d;
                memcpy(push, tmp, sizeof tmp);
            }
        }
        if (sh->r_brace[o] > 0.0) { /* its bracelet */
            double s0[3], s1[3];
            for (k = 0; k < 3; k++) {
                s0[k] = a->world_t[ie][k] + sh->brace_u[o][0] * (a->world_t[iw][k] - a->world_t[ie][k]);
                s1[k] = a->world_t[ie][k] + sh->brace_u[o][1] * (a->world_t[iw][k] - a->world_t[ie][k]);
            }
            d = capsule_push(p, rad, s0, s1, sh->r_brace[o], sh->r_brace[o], tmp);
            if (d > best) {
                best = d;
                memcpy(push, tmp, sizeof tmp);
            }
        }
        (void)fb;
    }
    if (what & RV_SHAPE_HAND) {
        { /* the other hand, ball by ball */
            double bp[RV_SHAPE_BALLS][3], br[RV_SHAPE_BALLS], bl[RV_SHAPE_BALLS];
            int nb = rv_shape_arm_balls(a, o, bp, br, bl), j;
            for (j = 0; j < nb; j++) {
                double dd[3] = {p[0] - bp[j][0], p[1] - bp[j][1], p[2] - bp[j][2]}, l = sqrt(dd[0] * dd[0] + dd[1] * dd[1] + dd[2] * dd[2]);
                double rr = br[j] + rad;
                if (bl[j] >= 0.0 || l >= rr || rr - l <= best) continue;
                best = rr - l;
                for (k = 0; k < 3; k++) push[k] = l > 1e-9 ? dd[k] / l * best : (k == 1 ? best : 0.0);
            }
        }
    }
    return best;
}

int rv_shape_glove(const RvAlive *a, int s, double p[RV_SHAPE_GLOVE][3], double n[RV_SHAPE_GLOVE][3]) {
    const RvShape *sh = &a->shape;
    int i, k;
    for (i = 0; i < sh->glove_n[s]; i++) {
        const double *r = a->world_r[sh->glove_ab[s][i]], *t = a->world_t[sh->glove_ab[s][i]];
        const float *o = sh->glove_off[s][i], *m = sh->glove_nrm[s][i];
        for (k = 0; k < 3; k++) {
            p[i][k] = t[k] + r[3 * k] * o[0] + r[3 * k + 1] * o[1] + r[3 * k + 2] * o[2];
            n[i][k] = r[3 * k] * m[0] + r[3 * k + 1] * m[1] + r[3 * k + 2] * m[2];
        }
    }
    return sh->glove_n[s];
}

double rv_shape_glove_push(const RvAlive *a, int s, double sink, double push[3]) {
    double p[RV_SHAPE_GLOVE][3], n[RV_SHAPE_GLOVE][3], q[RV_SHAPE_GLOVE][3], m[RV_SHAPE_GLOVE][3], v[3], sum[3] = {0.0, 0.0, 0.0}, best = 0.0, l;
    const double *w0 = a->world_t[s ? RV_AB_WRIST_R : RV_AB_WRIST_L], *w1 = a->world_t[s ? RV_AB_WRIST_L : RV_AB_WRIST_R];
    int np = rv_shape_glove(a, s, p, n), nq = 0, i, j, k;
    double reach = 2.0 * a->shape.glove_h + 0.05;
    push[0] = push[1] = push[2] = 0.0;
    if (np == 0) return 0.0;
    if ((w0[0] - w1[0]) * (w0[0] - w1[0]) + (w0[1] - w1[1]) * (w0[1] - w1[1]) + (w0[2] - w1[2]) * (w0[2] - w1[2]) < 2.6 * 2.6)
        nq = rv_shape_glove(a, 1 - s, q, m);
    for (i = 0; i < np; i++) {
        double d = rv_shape_push_of(a, s, p[i], 0.0, v, RV_SHAPE_BODY) - sink;
        if (d > 0.0) {
            l = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
            if (l > 1e-12)
                for (k = 0; k < 3; k++) sum[k] += v[k] / l * d;
            if (d > best) best = d;
        }
        d = rv_shape_push_of(a, s, p[i], 0.0, v, RV_SHAPE_LIMB);
        if (d > 0.0) {
            for (k = 0; k < 3; k++) sum[k] += v[k];
            if (d > best) best = d;
        }
    }
    if (nq) {
        /* the other glove, both ways round: a point of this glove inside that one (behind that
           one's nearest point) and a point of that glove inside this one. Each overlap parts the
           two hands along that one's surface there, this one taking half one way and that one half
           the other, so that the pair comes apart instead of drifting off together. */
        int way;
        double dmax = 0.0, hh[3] = {0.0, 0.0, 0.0};
        for (way = 0; way < 2; way++) {
            double (*a0)[3] = way ? q : p, (*b0)[3] = way ? p : q, (*bn)[3] = way ? n : m, sg = way ? -1.0 : 1.0;
            int na = way ? nq : np, nb = way ? np : nq;
            for (i = 0; i < na; i++) {
                double bd = reach * reach, dd, d;
                int bj = -1;
                for (j = 0; j < nb; j++) {
                    dd = (a0[i][0] - b0[j][0]) * (a0[i][0] - b0[j][0]) + (a0[i][1] - b0[j][1]) * (a0[i][1] - b0[j][1]) +
                         (a0[i][2] - b0[j][2]) * (a0[i][2] - b0[j][2]);
                    if (dd < bd) {
                        bd = dd;
                        bj = j;
                    }
                }
                if (bj < 0) continue;
                d = -((a0[i][0] - b0[bj][0]) * bn[bj][0] + (a0[i][1] - b0[bj][1]) * bn[bj][1] + (a0[i][2] - b0[bj][2]) * bn[bj][2]);
                if (d <= 0.0) continue;
                for (k = 0; k < 3; k++) hh[k] += sg * 0.5 * d * bn[bj][k];
                if (d > dmax) dmax = d;
            }
        }
        if (dmax > 0.0) {
            for (k = 0; k < 3; k++) sum[k] += hh[k];
            if (0.5 * dmax > best) best = 0.5 * dmax;
        }
    }
    l = sqrt(sum[0] * sum[0] + sum[1] * sum[1] + sum[2] * sum[2]);
    if (best <= 0.0 || l < 1e-12) return 0.0;
    for (k = 0; k < 3; k++) push[k] = sum[k] / l * best;
    return best;
}

/* the glove's points: its vertices (under the wrist, not hung on by the physics) spread so that no
   two are nearer than h, h the least of 0.06, 0.07, ... that leaves at most RV_SHAPE_GLOVE */
static void fit_glove(RvAlive *a, const PmxModel *pm, int s, const unsigned char *in_set) {
    RvShape *sh = &a->shape;
    int fb = s ? RV_AB_FINGERS_R : RV_AB_FINGERS_L, wr = s ? RV_AB_WRIST_R : RV_AB_WRIST_L, i, j, k, n = 0, *pick, np = 0;
    short *ab = (short *)malloc(sizeof(short) * ((size_t)pm->vertex_count + 1));
    double h;
    sh->glove_n[s] = 0;
    pick = (int *)malloc(sizeof(int) * ((size_t)pm->vertex_count + 1));
    if (!ab || !pick) {
        free(ab);
        free(pick);
        return;
    }
    for (i = 0; i < pm->vertex_count; i++) { /* the table bone carrying each glove vertex */
        int db = dominant(&pm->vertices[i]), b = db, g = 0;
        ab[i] = -1;
        if (db < 0 || db >= pm->bone_count || !in_set[db]) continue;
        while (b >= 0 && g++ < 512 && ab[i] < 0) {
            if (b == a->bone[wr]) ab[i] = (short)wr;
            for (k = 0; k < 15; k++)
                if (b == a->bone[fb + k]) ab[i] = (short)(fb + k);
            b = pm->bones[b].parent;
        }
        if (ab[i] >= 0) n++;
    }
    for (h = 0.06; h < 0.4; h += 0.01) {
        np = 0;
        for (i = 0; i < pm->vertex_count && np <= RV_SHAPE_GLOVE; i++) {
            const float *v = pm->vertices[i].position;
            int near = 0;
            if (ab[i] < 0) continue;
            for (j = 0; j < np && !near; j++) {
                const float *u = pm->vertices[pick[j]].position;
                double dx = v[0] - u[0], dy = v[1] - u[1], dz = v[2] - u[2];
                if (dx * dx + dy * dy + dz * dz < h * h) near = 1;
            }
            if (!near) pick[np++] = i;
        }
        if (np <= RV_SHAPE_GLOVE) break;
    }
    if (np > RV_SHAPE_GLOVE) np = RV_SHAPE_GLOVE;
    sh->glove_h = h;
    for (j = 0; j < np; j++) {
        const PmxVertex *v = &pm->vertices[pick[j]];
        int b = ab[pick[j]];
        double nl = sqrt((double)v->normal[0] * v->normal[0] + (double)v->normal[1] * v->normal[1] + (double)v->normal[2] * v->normal[2]);
        sh->glove_ab[s][j] = (short)b;
        for (k = 0; k < 3; k++) {
            sh->glove_off[s][j][k] = (float)(v->position[k] - a->rest[b][k]); /* rest frames are world-aligned */
            sh->glove_nrm[s][j][k] = (float)(nl > 1e-9 ? v->normal[k] / nl : 0.0);
        }
    }
    sh->glove_n[s] = np;
    (void)n;
    free(ab);
    free(pick);
}

double rv_shape_ray(const RvAlive *a, int side, const double p[3], const double n[3], double rad, double max_t, int what) {
    double t, push[3], q[3];
    int k;
    for (t = 0.0; t <= max_t; t += 0.02) {
        for (k = 0; k < 3; k++) q[k] = p[k] + n[k] * t;
        if (rv_shape_push_of(a, side, q, rad, push, what) > 0.0) {
            double lo = t - 0.02 > 0.0 ? t - 0.02 : 0.0, hi = t;
            int it;
            if (t == 0.0) return 0.0;
            for (it = 0; it < 8; it++) {
                double mid = 0.5 * (lo + hi);
                for (k = 0; k < 3; k++) q[k] = p[k] + n[k] * mid;
                if (rv_shape_push_of(a, side, q, rad, push, what) > 0.0)
                    hi = mid;
                else
                    lo = mid;
            }
            return lo;
        }
    }
    return -1.0;
}
