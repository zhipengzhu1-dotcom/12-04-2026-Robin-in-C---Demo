/* rv_cross.c - forearms and hands crossing the rest of her, counted on the skinned mesh as
   robin_oracle/judge_hands.py counts them. See rv_cross.h. */
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rv_cross.h"

#define CELL 0.15        /* grid cell (units) */
#define GRID_MAX (1 << 18)

/* the bones of a forearm and hand, after the side's prefix (judge_hands.py's LOWER): the elbow, the
   forearm twist and its three parts, the elbow helper, the wrist, the wrist helper, the hand tip,
   then the thumb (0-2) and the index, middle, ring and little fingers (1-3 each) */
static const char *const lower_names[] = {
    "\343\201\262\343\201\230", "\346\211\213\346\215\251", "\346\211\213\346\215\251" "1", "\346\211\213\346\215\251" "2",
    "\346\211\213\346\215\251" "3", "\343\201\262\343\201\230\350\243\234\345\212\251", "\346\211\213\351\246\226",
    "\346\211\213\351\246\226\350\243\234\345\212\251", "\346\211\213\345\205\210", "\350\246\252\346\214\207\357\274\220",
    "\350\246\252\346\214\207\357\274\221", "\350\246\252\346\214\207\357\274\222", "\344\272\272\346\214\207\357\274\221",
    "\344\272\272\346\214\207\357\274\222", "\344\272\272\346\214\207\357\274\223", "\344\270\255\346\214\207\357\274\221",
    "\344\270\255\346\214\207\357\274\222", "\344\270\255\346\214\207\357\274\223", "\350\226\254\346\214\207\357\274\221",
    "\350\226\254\346\214\207\357\274\222", "\350\226\254\346\214\207\357\274\223", "\345\260\217\346\214\207\357\274\221",
    "\345\260\217\346\214\207\357\274\222", "\345\260\217\346\214\207\357\274\223"};
static const char *const side_prefix[2] = {"\345\267\246", "\345\217\263"}; /* left, right */
static const char *const shoulder_name = "\350\202\251";                   /* shoulder */
/* materials: the hair (and the hair layer drawn over it), and her face's skin with the layers on it
   (brows, lashes, eyelids, eyes and their highlights, the mouth's inside, tongue, teeth, the mouth
   line, the face mark, the eye shadow) */
static const char *const hair_mats[] = {"\345\217\221", "\345\217\221+"};
static const char *const face_mats[] = {"\351\242\234", "\347\234\211", "\347\235\253", "\344\272\214\351\207\215", "\347\233\256",
                                        "\347\233\256\345\205\211", "\347\233\256\345\205\211" "2", "\347\233\256\345\205\211\347\231\275",
                                        "\347\233\256\345\205\211\346\230\237", "\347\233\256\347\231\275", "\345\217\243", "\350\210\214",
                                        "\351\275\277", "\345\217\243\347\272\277", "\351\235\242\351\245\260", "\347\233\256\345\275\261"};

static int bone_find(const PmxModel *pm, const char *a, const char *b) {
    char name[96];
    int i;
    snprintf(name, sizeof name, "%s%s", a, b);
    for (i = 0; i < pm->bone_count; i++)
        if (pm->bones[i].name && strcmp(pm->bones[i].name, name) == 0) return i;
    return -1;
}

static int in_list(const char *s, const char *const *list, size_t n) {
    size_t i;
    for (i = 0; i < n; i++)
        if (s && strcmp(s, list[i]) == 0) return 1;
    return 0;
}

/* the share of a vertex's skin on the bones marked in set (as judge_hands.py reads the weights) */
static double weight_on(const PmxVertex *v, const unsigned char *set, int nb) {
    int k, n;
    double w[4];
    switch (v->deform) {
    case PMX_DEFORM_BDEF1:
        n = 1;
        w[0] = 1.0;
        break;
    case PMX_DEFORM_BDEF4:
        n = 4;
        for (k = 0; k < 4; k++) w[k] = v->weight[k];
        break;
    default: /* BDEF2, SDEF */
        n = 2;
        w[0] = v->weight[0];
        w[1] = 1.0 - (double)v->weight[0];
        break;
    }
    {
        double s = 0.0;
        for (k = 0; k < n; k++)
            if (v->bone[k] >= 0 && v->bone[k] < nb && set[v->bone[k]]) s += w[k];
        return s;
    }
}

void rv_cross_free(RvCross *x) {
    int s;
    if (!x) return;
    free(x->fkind);
    for (s = 0; s < 2; s++) {
        free(x->farm[s]);
        free(x->ffree[s]);
        free(x->arm[s]);
        free(x->aedge[s]);
    }
    free(x->cand);
    free(x->edge);
    free(x->head);
    free(x->next);
    free(x->ent);
    free(x->stamp);
    memset(x, 0, sizeof *x);
}

static int cmp_pair(const void *p, const void *q) {
    const int *a = (const int *)p, *b = (const int *)q;
    if (a[0] != b[0]) return a[0] < b[0] ? -1 : 1;
    if (a[1] != b[1]) return a[1] < b[1] ? -1 : 1;
    return 0;
}

static int cmp_triple(const void *p, const void *q) {
    const int *a = (const int *)p, *b = (const int *)q;
    if (a[0] != b[0]) return a[0] < b[0] ? -1 : 1;
    if (a[1] != b[1]) return a[1] < b[1] ? -1 : 1;
    return a[2] < b[2] ? -1 : a[2] > b[2];
}

int rv_cross_init(RvCross *x, const PmxModel *pm, PmxError *err) {
    unsigned char *lower = NULL, *shoulder = NULL;
    double *wl = NULL, *wa = NULL;
    int s, i, k, b, f, mat = -1, mat_end = 0, kind = RV_CROSS_BODY, bad = 0;
    memset(x, 0, sizeof *x);
    x->pm = pm;
    x->nf = pm->index_count / 3;
    x->fkind = (unsigned char *)calloc((size_t)x->nf + 1, 1);
    lower = (unsigned char *)calloc((size_t)pm->bone_count + 1, 1);
    shoulder = (unsigned char *)calloc((size_t)pm->bone_count + 1, 1);
    wl = (double *)malloc(sizeof(double) * ((size_t)pm->vertex_count + 1));
    wa = (double *)malloc(sizeof(double) * ((size_t)pm->vertex_count + 1));
    if (!x->fkind || !lower || !shoulder || !wl || !wa) bad = 1;
    for (f = 0; f < x->nf && !bad; f++) {
        while (3 * f >= mat_end && mat + 1 < pm->material_count) {
            mat++;
            mat_end += pm->materials[mat].index_count;
            kind = in_list(pm->materials[mat].name, hair_mats, sizeof hair_mats / sizeof hair_mats[0])   ? RV_CROSS_HAIR
                   : in_list(pm->materials[mat].name, face_mats, sizeof face_mats / sizeof face_mats[0]) ? RV_CROSS_FACE
                                                                                                         : RV_CROSS_BODY;
        }
        x->fkind[f] = (unsigned char)kind;
    }
    for (s = 0; s < 2 && !bad; s++) {
        int root = bone_find(pm, side_prefix[s], shoulder_name), changed, guard = 0, na = 0;
        x->farm[s] = (unsigned char *)calloc((size_t)x->nf + 1, 1);
        x->ffree[s] = (unsigned char *)calloc((size_t)x->nf + 1, 1);
        x->arm[s] = (int *)malloc(sizeof(int) * ((size_t)x->nf + 1));
        if (!x->farm[s] || !x->ffree[s] || !x->arm[s] || root < 0) {
            bad = 1;
            break;
        }
        memset(lower, 0, (size_t)pm->bone_count);
        for (k = 0; k < (int)(sizeof lower_names / sizeof lower_names[0]); k++) {
            b = bone_find(pm, side_prefix[s], lower_names[k]);
            if (b < 0) {
                bad = 1;
                break;
            }
            lower[b] = 1;
        }
        /* the shoulder and everything under it */
        memset(shoulder, 0, (size_t)pm->bone_count);
        shoulder[root] = 1;
        do {
            changed = 0;
            for (b = 0; b < pm->bone_count; b++)
                if (!shoulder[b] && pm->bones[b].parent >= 0 && pm->bones[b].parent < pm->bone_count && shoulder[pm->bones[b].parent]) {
                    shoulder[b] = 1;
                    changed = 1;
                }
        } while (changed && ++guard < 512);
        for (i = 0; i < pm->vertex_count; i++) {
            wl[i] = weight_on(&pm->vertices[i], lower, pm->bone_count);
            wa[i] = weight_on(&pm->vertices[i], shoulder, pm->bone_count);
        }
        for (f = 0; f < x->nf; f++) {
            const int32_t *t = pm->indices + 3 * f;
            x->farm[s][f] = wl[t[0]] >= 0.5 && wl[t[1]] >= 0.5 && wl[t[2]] >= 0.5;
            x->ffree[s][f] = wa[t[0]] <= 0.0 && wa[t[1]] <= 0.0 && wa[t[2]] <= 0.0;
            if (x->farm[s][f]) x->arm[s][na++] = f;
        }
        x->arm_n[s] = na;
        /* the arm surface's edges, each once */
        x->aedge[s] = (int *)malloc(sizeof(int) * 2 * (3 * (size_t)na + 1));
        if (!x->aedge[s]) {
            bad = 1;
            break;
        }
        for (i = 0; i < na; i++)
            for (k = 0; k < 3; k++) {
                const int32_t *t = pm->indices + 3 * x->arm[s][i];
                int a = t[k], c = t[(k + 1) % 3];
                x->aedge[s][2 * (3 * i + k)] = a < c ? a : c;
                x->aedge[s][2 * (3 * i + k) + 1] = a < c ? c : a;
            }
        qsort(x->aedge[s], (size_t)(3 * na), 2 * sizeof(int), cmp_pair);
        for (i = 0, k = 0; i < 3 * na; i++)
            if (k == 0 || x->aedge[s][2 * i] != x->aedge[s][2 * (k - 1)] || x->aedge[s][2 * i + 1] != x->aedge[s][2 * (k - 1) + 1]) {
                x->aedge[s][2 * k] = x->aedge[s][2 * i];
                x->aedge[s][2 * k + 1] = x->aedge[s][2 * i + 1];
                k++;
            }
        x->aedge_n[s] = k;
    }
    free(lower);
    free(shoulder);
    free(wl);
    free(wa);
    if (bad) {
        rv_cross_free(x);
        snprintf(err->message, sizeof err->message, "cross: out of memory, or the model has no arm, hand or shoulder bones");
        return -1;
    }
    return 0;
}

static int grow(int **p, int *cap, size_t need) {
    int *q;
    size_t nc = *cap ? (size_t)*cap : 4096;
    if (need <= (size_t)*cap) return 0;
    while (nc < need) nc *= 2;
    q = (int *)realloc(*p, sizeof(int) * nc);
    if (!q) return -1;
    *p = q;
    *cap = (int)nc;
    return 0;
}

static void load(double o[3], const float *pos, int v) {
    o[0] = pos[3 * v];
    o[1] = pos[3 * v + 1];
    o[2] = pos[3 * v + 2];
}

/* does the segment p0-p1 pass through the triangle t0 t1 t2? (judge_hands.py's test, ends and
   edges included) */
static int seg_tri(const double p0[3], const double p1[3], const double t0[3], const double t1[3], const double t2[3]) {
    double e1[3], e2[3], d[3], h[3], sv[3], q[3], a, f, u, v, t;
    int k;
    for (k = 0; k < 3; k++) {
        e1[k] = t1[k] - t0[k];
        e2[k] = t2[k] - t0[k];
        d[k] = p1[k] - p0[k];
        sv[k] = p0[k] - t0[k];
    }
    h[0] = d[1] * e2[2] - d[2] * e2[1];
    h[1] = d[2] * e2[0] - d[0] * e2[2];
    h[2] = d[0] * e2[1] - d[1] * e2[0];
    a = e1[0] * h[0] + e1[1] * h[1] + e1[2] * h[2];
    if (!(fabs(a) > 1e-14)) return 0;
    f = 1.0 / a;
    u = f * (sv[0] * h[0] + sv[1] * h[1] + sv[2] * h[2]);
    if (u < 0.0) return 0;
    q[0] = sv[1] * e1[2] - sv[2] * e1[1];
    q[1] = sv[2] * e1[0] - sv[0] * e1[2];
    q[2] = sv[0] * e1[1] - sv[1] * e1[0];
    v = f * (d[0] * q[0] + d[1] * q[1] + d[2] * q[2]);
    if (v < 0.0 || u + v > 1.0) return 0;
    t = f * (e2[0] * q[0] + e2[1] * q[1] + e2[2] * q[2]);
    return t >= 0.0 && t <= 1.0;
}

typedef struct Grid {
    double org[3], cs[3];
    int n[3];
} Grid;

static void cell_range(const Grid *g, const double mn[3], const double mx[3], int a0[3], int a1[3]) {
    int k;
    for (k = 0; k < 3; k++) {
        a0[k] = (int)floor((mn[k] - g->org[k]) / g->cs[k]);
        a1[k] = (int)floor((mx[k] - g->org[k]) / g->cs[k]);
        if (a0[k] < 0) a0[k] = 0;
        if (a1[k] >= g->n[k]) a1[k] = g->n[k] - 1;
    }
}

/* put faces fl[0..n) into the grid's cells; -1 on running out of memory */
static int grid_fill(RvCross *x, const Grid *g, const float *pos, const int *fl, int n) {
    const int32_t *ix = x->pm->indices;
    int cells = g->n[0] * g->n[1] * g->n[2], i, k, used = 0;
    if (grow(&x->head, &x->head_cap, (size_t)cells) || grow(&x->stamp, &x->stamp_cap, (size_t)n + 1)) return -1;
    for (i = 0; i < cells; i++) x->head[i] = -1;
    for (i = 0; i < n; i++) {
        const int32_t *t = ix + 3 * fl[i];
        double mn[3], mx[3];
        int a0[3], a1[3], cx, cy, cz;
        for (k = 0; k < 3; k++) {
            double p = pos[3 * t[0] + k], q = pos[3 * t[1] + k], r = pos[3 * t[2] + k];
            mn[k] = p < q ? (p < r ? p : r) : (q < r ? q : r);
            mx[k] = p > q ? (p > r ? p : r) : (q > r ? q : r);
        }
        x->stamp[i] = -1;
        cell_range(g, mn, mx, a0, a1);
        for (cx = a0[0]; cx <= a1[0]; cx++)
            for (cy = a0[1]; cy <= a1[1]; cy++)
                for (cz = a0[2]; cz <= a1[2]; cz++) {
                    int c = (cx * g->n[1] + cy) * g->n[2] + cz;
                    if (grow(&x->next, &x->next_cap, (size_t)used + 1) || grow(&x->ent, &x->ent_cap, (size_t)used + 1)) return -1;
                    x->ent[used] = i;
                    x->next[used] = x->head[c];
                    x->head[c] = used++;
                }
    }
    return 0;
}

/* each edge e (vertex pairs in edges, stride `stride`) against the faces in the grid: calls hit()
   once per face it passes through */
static void grid_edges(RvCross *x, const Grid *g, const float *pos, const int *fl, const int *edges, int ne, int stride, int *query,
                       void (*hit)(void *u, int e, int face), void *u) {
    const int32_t *ix = x->pm->indices;
    int e, k;
    for (e = 0; e < ne; e++) {
        double p0[3], p1[3], mn[3], mx[3];
        int a0[3], a1[3], cx, cy, cz, q = ++*query;
        load(p0, pos, edges[stride * e]);
        load(p1, pos, edges[stride * e + 1]);
        for (k = 0; k < 3; k++) {
            mn[k] = p0[k] < p1[k] ? p0[k] : p1[k];
            mx[k] = p0[k] > p1[k] ? p0[k] : p1[k];
            if (mx[k] < g->org[k] || mn[k] > g->org[k] + g->cs[k] * g->n[k]) break;
        }
        if (k < 3) continue;
        cell_range(g, mn, mx, a0, a1);
        for (cx = a0[0]; cx <= a1[0]; cx++)
            for (cy = a0[1]; cy <= a1[1]; cy++)
                for (cz = a0[2]; cz <= a1[2]; cz++) {
                    int c;
                    for (c = x->head[(cx * g->n[1] + cy) * g->n[2] + cz]; c >= 0; c = x->next[c]) {
                        int i = x->ent[c];
                        const int32_t *t;
                        double t0[3], t1[3], t2[3];
                        if (x->stamp[i] == q) continue;
                        x->stamp[i] = q;
                        t = ix + 3 * fl[i];
                        load(t0, pos, t[0]);
                        load(t1, pos, t[1]);
                        load(t2, pos, t[2]);
                        if (seg_tri(p0, p1, t0, t1, t2)) hit(u, e, fl[i]);
                    }
                }
    }
}

typedef struct Tally {
    const RvCross *x;
    int side;
    const int *edge; /* obstacle edges (a, b, owner face), for the second pass */
    int *n;
} Tally;

static int kind_of(const RvCross *x, int side, int face) {
    return x->farm[1 - side][face] ? RV_CROSS_HAND : x->fkind[face];
}

static void hit_obstacle(void *u, int e, int face) { /* an arm edge through obstacle face */
    Tally *t = (Tally *)u;
    (void)e;
    t->n[kind_of(t->x, t->side, face)]++;
}

static void hit_arm(void *u, int e, int face) { /* an obstacle edge through an arm face */
    Tally *t = (Tally *)u;
    (void)face;
    t->n[kind_of(t->x, t->side, t->edge[3 * e + 2])]++;
}

void rv_cross_measure(RvCross *x, const float *pos, RvCrossFrame *fr) {
    const int32_t *ix = x->pm->indices;
    int s, i, k, query = 0;
    memset(fr, 0, sizeof *fr);
    for (s = 0; s < 2; s++) {
        double lo[3] = {DBL_MAX, DBL_MAX, DBL_MAX}, hi[3] = {-DBL_MAX, -DBL_MAX, -DBL_MAX};
        int nc = 0, ne = 0, f;
        Grid g;
        Tally t;
        if (x->arm_n[s] == 0) continue;
        for (i = 0; i < x->arm_n[s]; i++)
            for (k = 0; k < 3; k++) {
                const float *p = pos + 3 * ix[3 * x->arm[s][i] + k];
                int j;
                for (j = 0; j < 3; j++) {
                    if (p[j] < lo[j]) lo[j] = p[j];
                    if (p[j] > hi[j]) hi[j] = p[j];
                }
            }
        /* the obstacles whose boxes meet the arm's box */
        if (grow(&x->cand, &x->cand_cap, (size_t)x->nf + 1)) return;
        for (f = 0; f < x->nf; f++) {
            const int32_t *tr = ix + 3 * f;
            int j, out = 0;
            if (!x->ffree[s][f]) continue;
            for (j = 0; j < 3 && !out; j++) {
                double p = pos[3 * tr[0] + j], q = pos[3 * tr[1] + j], r = pos[3 * tr[2] + j];
                double mn = p < q ? (p < r ? p : r) : (q < r ? q : r), mx = p > q ? (p > r ? p : r) : (q > r ? q : r);
                if (mx < lo[j] || mn > hi[j]) out = 1;
            }
            if (!out) x->cand[nc++] = f;
        }
        if (nc == 0) continue;
        /* the grid over the arm's box */
        for (k = 0; k < 3; k++) {
            g.org[k] = lo[k];
            g.n[k] = (int)((hi[k] - lo[k]) / CELL) + 1;
        }
        while ((double)g.n[0] * g.n[1] * g.n[2] > GRID_MAX)
            for (k = 0; k < 3; k++) g.n[k] = (g.n[k] + 1) / 2;
        for (k = 0; k < 3; k++) g.cs[k] = (hi[k] - lo[k]) / g.n[k] > 1e-9 ? (hi[k] - lo[k]) / g.n[k] : 1e-9;
        t.x = x;
        t.side = s;
        t.n = fr->n[s];
        /* arm edges through obstacle faces */
        if (grid_fill(x, &g, pos, x->cand, nc)) return;
        t.edge = NULL;
        grid_edges(x, &g, pos, x->cand, x->aedge[s], x->aedge_n[s], 2, &query, hit_obstacle, &t);
        /* obstacle edges, each once (owned by the first face that has it), through arm faces */
        if (grow(&x->edge, &x->edge_cap, 9 * (size_t)nc + 3)) return;
        for (i = 0; i < nc; i++)
            for (k = 0; k < 3; k++) {
                const int32_t *tr = ix + 3 * x->cand[i];
                int a = tr[k], c = tr[(k + 1) % 3];
                x->edge[3 * (3 * i + k)] = a < c ? a : c;
                x->edge[3 * (3 * i + k) + 1] = a < c ? c : a;
                x->edge[3 * (3 * i + k) + 2] = x->cand[i];
            }
        qsort(x->edge, (size_t)(3 * nc), 3 * sizeof(int), cmp_triple);
        for (i = 0; i < 3 * nc; i++)
            if (ne == 0 || x->edge[3 * i] != x->edge[3 * (ne - 1)] || x->edge[3 * i + 1] != x->edge[3 * (ne - 1) + 1]) {
                x->edge[3 * ne] = x->edge[3 * i];
                x->edge[3 * ne + 1] = x->edge[3 * i + 1];
                x->edge[3 * ne + 2] = x->edge[3 * i + 2];
                ne++;
            }
        if (grid_fill(x, &g, pos, x->arm[s], x->arm_n[s])) return;
        query = 0;
        t.edge = x->edge;
        grid_edges(x, &g, pos, x->arm[s], x->edge, ne, 3, &query, hit_arm, &t);
    }
}
