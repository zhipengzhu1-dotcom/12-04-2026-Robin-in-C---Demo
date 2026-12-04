/* rv_contact.c - hands against the rest of her on the skinned mesh. See rv_contact.h. */
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rv_contact.h"

#define CELL 0.2
#define GRID_MAX (1 << 18)
#define SOFT_STEP 0.08   /* spacing of the points spread over a soft face */
#define SOFT_REACH 0.35  /* deeper inside a hand or forearm than this there is nothing */

/* a uniform grid over a list of faces, for nearest-face queries */
typedef struct RvContactGrid {
    int nx, ny, nz;
    double org[3], cs[3], cmin;
    int *head, cell_cap;   /* per cell: first entry, -1 none */
    int *next, next_cap;   /* per entry */
    int *ent, ent_cap;     /* per entry: candidate index */
    int n;
    int *cand, cand_cap;   /* candidate faces */
    int nc;
    double *sph;           /* per candidate: bounding sphere centre and radius */
    int sph_cap;
    int *stamp, stamp_cap; /* per candidate: the last query that looked at it */
    int qid;
} RvContactGrid;

#define TRUNK_Z (-0.1) /* her vertical centre line at rest, x = 0 */

/* open rims: an edge of a face list that no other face of the list shares (vertices welded by
   position, so a texture seam is no rim; a face doubled for two-sided drawing does not close it) */
static const float *weld_pos;
static int cmp_weld(const void *x, const void *y) {
    const float *a = weld_pos + 3 * *(const int *)x, *b = weld_pos + 3 * *(const int *)y;
    int k;
    for (k = 0; k < 3; k++) {
        long qa = (long)floor(a[k] * 1e4 + 0.5), qb = (long)floor(b[k] * 1e4 + 0.5);
        if (qa != qb) return qa < qb ? -1 : 1;
    }
    return 0;
}

typedef struct RimEdge {
    unsigned long long key; /* the welded ends, low and high */
    int opp, face, k;       /* the welded vertex across the face; the face's slot in the list; which edge */
} RimEdge;

static int cmp_rim(const void *x, const void *y) {
    const RimEdge *a = (const RimEdge *)x, *b = (const RimEdge *)y;
    if (a->key != b->key) return a->key < b->key ? -1 : 1;
    if (a->opp != b->opp) return a->opp < b->opp ? -1 : 1;
    return a->face < b->face ? -1 : a->face > b->face;
}

static int mark_rims(const PmxModel *pm, const int *weld, const int *fl, int n, unsigned char *rim) {
    RimEdge *e = (RimEdge *)malloc(sizeof(RimEdge) * (size_t)(3 * n + 1));
    int i, k, j;
    if (!e) return -1;
    for (i = 0; i < n; i++)
        for (k = 0; k < 3; k++) {
            const int32_t *t = pm->indices + 3 * fl[i];
            unsigned long long a = (unsigned long long)weld[t[k]], b = (unsigned long long)weld[t[(k + 1) % 3]];
            e[3 * i + k].key = a < b ? (a << 32) | b : (b << 32) | a;
            e[3 * i + k].opp = weld[t[(k + 2) % 3]];
            e[3 * i + k].face = i;
            e[3 * i + k].k = k;
        }
    qsort(e, (size_t)(3 * n), sizeof(RimEdge), cmp_rim);
    for (i = 0; i < 3 * n; i = j) {
        int distinct = 1;
        for (j = i + 1; j < 3 * n && e[j].key == e[i].key; j++)
            if (e[j].opp != e[j - 1].opp) distinct++;
        if (distinct == 1)
            for (k = i; k < j; k++) rim[fl[e[k].face]] |= (unsigned char)(1 << e[k].k);
    }
    free(e);
    return 0;
}

static void v3set(double v[3], double x, double y, double z) {
    v[0] = x;
    v[1] = y;
    v[2] = z;
}

static int bone_find(const PmxModel *pm, const char *name) {
    int i;
    for (i = 0; i < pm->bone_count; i++)
        if (pm->bones[i].name && strcmp(pm->bones[i].name, name) == 0) return i;
    return -1;
}

static int descends(const PmxModel *pm, int b, int anc) {
    int guard = 0;
    while (b >= 0 && guard++ < 512) {
        if (b == anc) return 1;
        b = pm->bones[b].parent;
    }
    return 0;
}

static int dominant_bone(const PmxVertex *v) {
    switch (v->deform) {
    case 0: return v->bone[0];
    case 1: case 3: return v->weight[0] >= 0.5f ? v->bone[0] : v->bone[1]; /* BDEF2, SDEF */
    default: {
        int k, best = 0;
        for (k = 1; k < 4; k++)
            if (v->weight[k] > v->weight[best]) best = k;
        return v->bone[best];
    }
    }
}

void rv_contact_free(RvContact *c) {
    int s;
    if (!c) return;
    free(c->vkind);
    free(c->varm);
    free(c->fflip);
    free(c->vbone);
    for (s = 0; s < 2; s++) {
        free(c->rim_solid[s]);
        free(c->rim_hand[s]);
        free(c->hand_v[s]);
        free(c->handf[s]);
        free(c->solid[s]);
        free(c->soft[s]);
    }
    if (c->grid) {
        free(c->grid->head);
        free(c->grid->next);
        free(c->grid->ent);
        free(c->grid->cand);
        free(c->grid->sph);
        free(c->grid->stamp);
        free(c->grid);
    }
    memset(c, 0, sizeof *c);
}

int rv_contact_init(RvContact *c, const PmxModel *pm, PmxError *err) {
    /* 左腕 右腕 左ひじ 右ひじ */
    static const char *const upper[2] = {"\345\267\246\350\205\225", "\345\217\263\350\205\225"};
    static const char *const elbow[2] = {"\345\267\246\343\201\262\343\201\230", "\345\217\263\343\201\262\343\201\230"};
    /* 頭 左足 右足 上半身 下半身 */
    static const char *const head_name = "\351\240\255";
    static const char *const leg_name[2] = {"\345\267\246\350\266\263", "\345\217\263\350\266\263"};
    static const char *const body_name[2] = {"\344\270\212\345\215\212\350\272\253", "\344\270\213\345\215\212\350\272\253"};
    /* the face's detail layers, which lie on or just under the skin of her face: brows, lashes,
       eyelids, eyes and their highlights, the mouth's inside, tongue, teeth, the mouth line, the
       face mark and the eye shadow. They are open scraps with no inside of their own; the face's
       skin stands for them. */
    static const char *const detail[] = {"\347\234\211", "\347\235\253", "\344\272\214\351\207\215", "\347\233\256", "\347\233\256\345\205\211", "\347\233\256\345\205\211" "2", "\347\233\256\345\205\211\347\231\275", "\347\233\256\345\205\211\346\230\237", "\347\233\256\347\231\275", "\345\217\243", "\350\210\214", "\351\275\277", "\345\217\243\347\272\277", "\351\235\242\351\245\260", "\347\233\256\345\275\261"};
    unsigned char *sim = NULL, *moved = NULL, *trunk = NULL, *inhand[2] = {NULL, NULL};
    int i, s, b, up[2], el[2], leg[2], body[2], head, changed, guard = 0, bad = 0, mat = -1, mat_end = 0, mat_detail = 0;
    memset(c, 0, sizeof *c);
    c->pm = pm;
    c->nv = pm->vertex_count;
    c->nf = pm->index_count / 3;
    for (s = 0; s < 2; s++) {
        up[s] = bone_find(pm, upper[s]);
        el[s] = bone_find(pm, elbow[s]);
        if (up[s] < 0 || el[s] < 0) {
            snprintf(err->message, sizeof err->message, "contact: the model has no arm bones");
            return -1;
        }
    }
    c->vkind = (unsigned char *)calloc((size_t)c->nv + 1, 1);
    c->varm = (signed char *)calloc((size_t)c->nv + 1, 1);
    c->vbone = (int *)calloc((size_t)c->nv + 1, sizeof(int));
    c->fflip = (unsigned char *)calloc((size_t)c->nf + 1, 1);
    c->grid = (RvContactGrid *)calloc(1, sizeof *c->grid);
    sim = (unsigned char *)calloc((size_t)pm->bone_count + 1, 1);
    moved = (unsigned char *)calloc((size_t)pm->bone_count + 1, 1);
    trunk = (unsigned char *)calloc((size_t)pm->bone_count + 1, 1);
    head = bone_find(pm, head_name);
    for (s = 0; s < 2; s++) {
        leg[s] = bone_find(pm, leg_name[s]);
        body[s] = bone_find(pm, body_name[s]);
    }
    if (!c->vkind || !c->varm || !c->vbone || !c->fflip || !c->grid || !sim || !moved || !trunk) bad = 1;
    for (s = 0; s < 2 && !bad; s++) {
        c->hand_v[s] = (int *)malloc(sizeof(int) * ((size_t)c->nv + 1));
        c->handf[s] = (int *)malloc(sizeof(int) * ((size_t)c->nf + 1));
        c->solid[s] = (int *)malloc(sizeof(int) * ((size_t)c->nf + 1));
        c->soft[s] = (int *)malloc(sizeof(int) * ((size_t)c->nf + 1));
        inhand[s] = (unsigned char *)calloc((size_t)c->nv + 1, 1);
        if (!c->hand_v[s] || !c->handf[s] || !c->solid[s] || !c->soft[s] || !inhand[s]) bad = 1;
    }
    if (bad) {
        free(sim);
        free(moved);
        free(trunk);
        free(inhand[0]);
        free(inhand[1]);
        rv_contact_free(c);
        snprintf(err->message, sizeof err->message, "contact: out of memory");
        return -1;
    }
    /* bones the physics moves: those with a simulated body, and everything under them */
    for (i = 0; i < pm->rigid_body_count; i++)
        if (pm->rigid_bodies[i].physics_mode != 0 && pm->rigid_bodies[i].bone >= 0) sim[pm->rigid_bodies[i].bone] = 1;
    memcpy(moved, sim, (size_t)pm->bone_count);
    do {
        changed = 0;
        for (b = 0; b < pm->bone_count; b++)
            if (!moved[b] && pm->bones[b].parent >= 0 && moved[pm->bones[b].parent]) {
                moved[b] = 1;
                changed = 1;
            }
    } while (changed && ++guard < 64);
    /* bones on her trunk: under 上半身 or 下半身 before any arm, leg or the head */
    for (b = 0; b < pm->bone_count; b++) {
        int k = b, g = 0;
        trunk[b] = 0;
        while (k >= 0 && g++ < 512) {
            if (k == up[0] || k == up[1] || k == head || k == leg[0] || k == leg[1]) break;
            if (k == body[0] || k == body[1]) {
                trunk[b] = 1;
                break;
            }
            k = pm->bones[k].parent;
        }
    }
    for (i = 0; i < c->nv; i++) {
        int db = dominant_bone(&pm->vertices[i]);
        const char *name = db >= 0 && db < pm->bone_count && pm->bones[db].name ? pm->bones[db].name : "";
        c->vbone[i] = db;
        c->varm[i] = -1;
        if (db < 0 || db >= pm->bone_count) {
            c->vkind[i] = 2;
            continue;
        }
        /* jiggle bones (胸 chest, 尻 hips, 足 thigh) are part of the solid body */
        if (moved[db] && !strstr(name, "\350\203\270") && !strstr(name, "\345\260\273") && !strstr(name, "\350\266\263") &&
            !strstr(name, "Chest") && !strstr(name, "Note")) /* nor are the stiff chest piece of the dress and the metal note at her waist */
            c->vkind[i] = RV_CONTACT_SOFT;
        else
            c->vkind[i] = RV_CONTACT_SOLID;
        for (s = 0; s < 2; s++)
            if (descends(pm, db, up[s])) c->varm[i] = (signed char)s;
        for (s = 0; s < 2; s++)
            if (c->vkind[i] == RV_CONTACT_SOLID && descends(pm, db, el[s])) {
                c->hand_v[s][c->hand_n[s]++] = i;
                inhand[s][i] = 1;
            }
    }
    for (i = 0; i < c->nf; i++) {
        const int32_t *ix = pm->indices + 3 * i;
        const float *a = pm->vertices[ix[0]].position, *bb = pm->vertices[ix[1]].position, *cc = pm->vertices[ix[2]].position;
        double e1[3], e2[3], n[3], vn = 0.0;
        int k, soft = 0, arm[2] = {0, 0}, ign = 0;
        while (3 * i >= mat_end && mat + 1 < pm->material_count) {
            size_t d;
            mat++;
            mat_end += pm->materials[mat].index_count;
            mat_detail = 0;
            for (d = 0; d < sizeof detail / sizeof detail[0]; d++)
                if (strcmp(pm->materials[mat].name, detail[d]) == 0) mat_detail = 1;
        }
        for (k = 0; k < 3; k++) {
            e1[k] = bb[k] - a[k];
            e2[k] = cc[k] - a[k];
        }
        n[0] = e1[1] * e2[2] - e1[2] * e2[1];
        n[1] = e1[2] * e2[0] - e1[0] * e2[2];
        n[2] = e1[0] * e2[1] - e1[1] * e2[0];
        for (k = 0; k < 3; k++) {
            const float *nn = pm->vertices[ix[k]].normal;
            vn += n[0] * nn[0] + n[1] * nn[1] + n[2] * nn[2];
            if (c->vkind[ix[k]] == RV_CONTACT_SOFT) soft = 1;
            if (c->vkind[ix[k]] == 2) ign = 1;
            if (c->varm[ix[k]] >= 0) arm[c->varm[ix[k]]] = 1;
        }
        c->fflip[i] = vn < 0.0;
        {
            /* The model's own normals are not to be trusted on cloth (some point inward), so the
               outside is taken as the side away from what the face is wrapped round: for her trunk
               and everything hung on it (dress, skirt, ornaments) her vertical centre line, for a
               limb or the head the bone the face rides on (its head to its tail). */
            int db = c->vbone[ix[0]];
            if (db >= 0 && db < pm->bone_count && head >= 0 && descends(pm, db, head)) db = head; /* the face's little bones say nothing of its outside */
            if (db >= 0 && db < pm->bone_count) {
                const PmxBone *bn = &pm->bones[db];
                double h[3], tl[3], cen[3], ab[3], ac[3], u, l2, out[3], ol;
                for (k = 0; k < 3; k++) {
                    h[k] = bn->position[k];
                    cen[k] = (a[k] + bb[k] + cc[k]) / 3.0;
                }
                if (trunk[db]) {
                    v3set(h, 0.0, cen[1] - 1.0, TRUNK_Z);
                    v3set(tl, 0.0, cen[1] + 1.0, TRUNK_Z);
                } else if ((bn->flags & PMX_BONE_TAIL_IS_BONE) && bn->tail_bone >= 0 && bn->tail_bone < pm->bone_count)
                    for (k = 0; k < 3; k++) tl[k] = pm->bones[bn->tail_bone].position[k];
                else
                    for (k = 0; k < 3; k++) tl[k] = h[k] + bn->tail_offset[k];
                for (k = 0; k < 3; k++) {
                    ab[k] = tl[k] - h[k];
                    ac[k] = cen[k] - h[k];
                }
                l2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
                u = l2 > 1e-12 ? (ac[0] * ab[0] + ac[1] * ab[1] + ac[2] * ab[2]) / l2 : 0.0;
                u = u < 0.0 ? 0.0 : u > 1.0 ? 1.0 : u;
                for (k = 0; k < 3; k++) out[k] = ac[k] - u * ab[k];
                ol = sqrt(out[0] * out[0] + out[1] * out[1] + out[2] * out[2]);
                if (ol > 0.05) c->fflip[i] = (n[0] * out[0] + n[1] * out[1] + n[2] * out[2]) < 0.0;
            }
        }
        if (ign || mat_detail) continue;
        for (s = 0; s < 2; s++) {
            if (inhand[s][ix[0]] && inhand[s][ix[1]] && inhand[s][ix[2]]) c->handf[s][c->handf_n[s]++] = i;
            if (arm[s]) continue;
            if (soft)
                c->soft[s][c->soft_n[s]++] = i;
            else
                c->solid[s][c->solid_n[s]++] = i;
        }
    }
    {
        int *order = (int *)malloc(sizeof(int) * (size_t)(c->nv + 1)), *weld = (int *)malloc(sizeof(int) * (size_t)(c->nv + 1)), j;
        float *wp = (float *)malloc(sizeof(float) * 3 * (size_t)(c->nv + 1));
        bad = !order || !weld || !wp;
        for (s = 0; s < 2 && !bad; s++) {
            c->rim_solid[s] = (unsigned char *)calloc((size_t)c->nf + 1, 1);
            c->rim_hand[s] = (unsigned char *)calloc((size_t)c->nf + 1, 1);
            if (!c->rim_solid[s] || !c->rim_hand[s]) bad = 1;
        }
        if (!bad) {
            for (i = 0; i < c->nv; i++) {
                order[i] = i;
                memcpy(wp + 3 * i, pm->vertices[i].position, sizeof(float) * 3);
            }
            weld_pos = wp;
            qsort(order, (size_t)c->nv, sizeof(int), cmp_weld);
            for (i = 0; i < c->nv; i = j) {
                for (j = i; j < c->nv && cmp_weld(&order[i], &order[j]) == 0; j++) weld[order[j]] = order[i];
            }
            weld_pos = NULL;
            for (s = 0; s < 2 && !bad; s++)
                if (mark_rims(pm, weld, c->solid[s], c->solid_n[s], c->rim_solid[s]) ||
                    mark_rims(pm, weld, c->handf[s], c->handf_n[s], c->rim_hand[s]))
                    bad = 1;
        }
        free(order);
        free(weld);
        free(wp);
    }
    free(sim);
    free(moved);
    free(trunk);
    free(inhand[0]);
    free(inhand[1]);
    if (bad) {
        rv_contact_free(c);
        snprintf(err->message, sizeof err->message, "contact: out of memory");
        return -1;
    }
    return 0;
}

/* closest point on triangle abc to p (Ericson, Real-Time Collision Detection 5.1.5) */
static void closest_on_tri(double q[3], const double p[3], const double a[3], const double b[3], const double c[3]) {
    double ab[3], ac[3], ap[3], bp[3], cp[3], d1, d2, d3, d4, d5, d6, va, vb, vc, v, w, den;
    int k;
    for (k = 0; k < 3; k++) {
        ab[k] = b[k] - a[k];
        ac[k] = c[k] - a[k];
        ap[k] = p[k] - a[k];
    }
    d1 = ab[0] * ap[0] + ab[1] * ap[1] + ab[2] * ap[2];
    d2 = ac[0] * ap[0] + ac[1] * ap[1] + ac[2] * ap[2];
    if (d1 <= 0.0 && d2 <= 0.0) {
        memcpy(q, a, sizeof(double) * 3);
        return;
    }
    for (k = 0; k < 3; k++) bp[k] = p[k] - b[k];
    d3 = ab[0] * bp[0] + ab[1] * bp[1] + ab[2] * bp[2];
    d4 = ac[0] * bp[0] + ac[1] * bp[1] + ac[2] * bp[2];
    if (d3 >= 0.0 && d4 <= d3) {
        memcpy(q, b, sizeof(double) * 3);
        return;
    }
    vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        v = d1 / (d1 - d3);
        for (k = 0; k < 3; k++) q[k] = a[k] + v * ab[k];
        return;
    }
    for (k = 0; k < 3; k++) cp[k] = p[k] - c[k];
    d5 = ab[0] * cp[0] + ab[1] * cp[1] + ab[2] * cp[2];
    d6 = ac[0] * cp[0] + ac[1] * cp[1] + ac[2] * cp[2];
    if (d6 >= 0.0 && d5 <= d6) {
        memcpy(q, c, sizeof(double) * 3);
        return;
    }
    vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        w = d2 / (d2 - d6);
        for (k = 0; k < 3; k++) q[k] = a[k] + w * ac[k];
        return;
    }
    va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
        w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        for (k = 0; k < 3; k++) q[k] = b[k] + w * (c[k] - b[k]);
        return;
    }
    den = 1.0 / (va + vb + vc);
    v = vb * den;
    w = vc * den;
    for (k = 0; k < 3; k++) q[k] = a[k] + ab[k] * v + ac[k] * w;
}

static int grow(int **p, int *cap, int need) {
    int *q;
    int nc = *cap ? *cap : 1024;
    if (need <= *cap) return 0;
    while (nc < need) nc *= 2;
    q = (int *)realloc(*p, sizeof(int) * (size_t)nc);
    if (!q) return -1;
    *p = q;
    *cap = nc;
    return 0;
}

static void load(double o[3], const float *pos, int v) {
    o[0] = pos[3 * v];
    o[1] = pos[3 * v + 1];
    o[2] = pos[3 * v + 2];
}

static void tri_box(const float *pos, const int32_t *t, double mn[3], double mx[3]) {
    int k;
    for (k = 0; k < 3; k++) {
        double a = pos[3 * t[0] + k], b = pos[3 * t[1] + k], d = pos[3 * t[2] + k];
        mn[k] = a < b ? (a < d ? a : d) : (b < d ? b : d);
        mx[k] = a > b ? (a > d ? a : d) : (b > d ? b : d);
    }
}

static int box_overlap(const double mn[3], const double mx[3], const double lo[3], const double hi[3]) {
    return !(mx[0] < lo[0] || mn[0] > hi[0] || mx[1] < lo[1] || mn[1] > hi[1] || mx[2] < lo[2] || mn[2] > hi[2]);
}

/* the grid over the faces of fl that reach into [lo, hi] */
static int grid_build(RvContactGrid *g, const PmxModel *pm, const float *pos, const int *fl, int n, const double lo[3],
                      const double hi[3]) {
    const int32_t *ix = pm->indices;
    int i, k, ncell[3], cells;
    g->nc = 0;
    if (grow(&g->cand, &g->cand_cap, n + 1)) return -1;
    for (i = 0; i < n; i++) {
        double mn[3], mx[3];
        tri_box(pos, ix + 3 * fl[i], mn, mx);
        if (box_overlap(mn, mx, lo, hi)) g->cand[g->nc++] = fl[i];
    }
    if (g->nc * 4 + 4 > g->sph_cap) {
        double *q = (double *)realloc(g->sph, sizeof(double) * 4 * (size_t)(g->nc + 1024));
        if (!q) return -1;
        g->sph = q;
        g->sph_cap = 4 * (g->nc + 1024);
    }
    if (grow(&g->stamp, &g->stamp_cap, g->nc + 1)) return -1;
    for (i = 0; i < g->nc; i++) {
        const int32_t *t = ix + 3 * g->cand[i];
        double *o = g->sph + 4 * i, r2 = 0.0;
        int v;
        g->stamp[i] = -1;
        for (k = 0; k < 3; k++) o[k] = (pos[3 * t[0] + k] + pos[3 * t[1] + k] + pos[3 * t[2] + k]) / 3.0;
        for (v = 0; v < 3; v++) {
            double d0 = pos[3 * t[v]] - o[0], d1 = pos[3 * t[v] + 1] - o[1], d2 = pos[3 * t[v] + 2] - o[2], q = d0 * d0 + d1 * d1 + d2 * d2;
            if (q > r2) r2 = q;
        }
        o[3] = sqrt(r2);
    }
    g->qid = 0;
    for (k = 0; k < 3; k++) {
        g->org[k] = lo[k];
        ncell[k] = (int)((hi[k] - lo[k]) / CELL) + 1;
    }
    while ((double)ncell[0] * ncell[1] * ncell[2] > GRID_MAX) /* a huge box (arms flung wide): coarser is fine */
        for (k = 0; k < 3; k++) ncell[k] = (ncell[k] + 1) / 2;
    g->nx = ncell[0];
    g->ny = ncell[1];
    g->nz = ncell[2];
    for (k = 0; k < 3; k++) g->cs[k] = (hi[k] - lo[k]) / ncell[k];
    g->cmin = g->cs[0] < g->cs[1] ? (g->cs[0] < g->cs[2] ? g->cs[0] : g->cs[2]) : (g->cs[1] < g->cs[2] ? g->cs[1] : g->cs[2]);
    cells = g->nx * g->ny * g->nz;
    if (grow(&g->head, &g->cell_cap, cells)) return -1;
    for (i = 0; i < cells; i++) g->head[i] = -1;
    g->n = 0;
    for (i = 0; i < g->nc; i++) {
        double mn[3], mx[3];
        int a0[3], a1[3], x, y, z;
        tri_box(pos, ix + 3 * g->cand[i], mn, mx);
        for (k = 0; k < 3; k++) {
            a0[k] = (int)floor((mn[k] - g->org[k]) / g->cs[k]);
            a1[k] = (int)floor((mx[k] - g->org[k]) / g->cs[k]);
            if (a0[k] < 0) a0[k] = 0;
            if (a1[k] >= ncell[k]) a1[k] = ncell[k] - 1;
        }
        for (x = a0[0]; x <= a1[0]; x++)
            for (y = a0[1]; y <= a1[1]; y++)
                for (z = a0[2]; z <= a1[2]; z++) {
                    int cell = (x * g->ny + y) * g->nz + z;
                    if (grow(&g->next, &g->next_cap, g->n + 1) || grow(&g->ent, &g->ent_cap, g->n + 1)) return -1;
                    g->ent[g->n] = i;
                    g->next[g->n] = g->head[cell];
                    g->head[cell] = g->n++;
                }
    }
    return 0;
}

/* The nearest grid face to p within reach: its index (or -1), the distance and the signed
   distance (the distance, negative when p is inside). Searched outward ring by ring. When the
   nearest point is on an edge or a corner that several faces share, the face that faces p most
   squarely decides the side (its plane is the one the corner's outside is nearest to); slivers
   with no direction of their own are passed over. */
static int on_rim(const double q[3], const double a[3], const double b[3], const double c[3], unsigned rim) {
    const double *v[3];
    int k, j;
    v[0] = a;
    v[1] = b;
    v[2] = c;
    for (k = 0; k < 3; k++) {
        const double *u = v[k], *w = v[(k + 1) % 3];
        double d[3], e[3], t, l2 = 0.0, dd = 0.0;
        if (!(rim & (1u << k))) continue;
        for (j = 0; j < 3; j++) {
            e[j] = w[j] - u[j];
            l2 += e[j] * e[j];
        }
        t = 0.0;
        for (j = 0; j < 3; j++) t += (q[j] - u[j]) * e[j];
        t = l2 > 1e-18 ? t / l2 : 0.0;
        t = t < 0.0 ? 0.0 : t > 1.0 ? 1.0 : t;
        for (j = 0; j < 3; j++) {
            d[j] = u[j] + t * e[j] - q[j];
            dd += d[j] * d[j];
        }
        if (dd < 1e-12) return 1;
    }
    return 0;
}

static int grid_nearest(RvContactGrid *g, const RvContact *c, const unsigned char *rim, const float *pos, const double p[3], double reach,
                        double *dist, double *sdist) {
    const int32_t *ix = c->pm->indices;
    double best = reach, best_sd = 0.0, best_cos = 0.0;
    int ci[3], ring, k, best_f = -1, best_rim = 0, maxring = (int)(reach / g->cmin) + 1, q = ++g->qid;
    for (k = 0; k < 3; k++) ci[k] = (int)floor((p[k] - g->org[k]) / g->cs[k]);
    for (ring = 0; ring <= maxring; ring++) {
        int x, y, z;
        for (x = ci[0] - ring; x <= ci[0] + ring; x++) {
            if (x < 0 || x >= g->nx) continue;
            for (y = ci[1] - ring; y <= ci[1] + ring; y++) {
                if (y < 0 || y >= g->ny) continue;
                for (z = ci[2] - ring; z <= ci[2] + ring; z++) {
                    int e;
                    if (z < 0 || z >= g->nz) continue;
                    if (ring > 0 && abs(x - ci[0]) != ring && abs(y - ci[1]) != ring && abs(z - ci[2]) != ring) continue;
                    for (e = g->head[(x * g->ny + y) * g->nz + z]; e >= 0; e = g->next[e]) {
                        int cand = g->ent[e], fi;
                        const double *o = g->sph + 4 * cand;
                        const int32_t *t;
                        double a[3], b[3], d[3], qq[3], dd, n[3], e1[3], e2[3], nl, sd, cs, l1, l2;
                        if (g->stamp[cand] == q) continue;
                        g->stamp[cand] = q;
                        dd = sqrt((p[0] - o[0]) * (p[0] - o[0]) + (p[1] - o[1]) * (p[1] - o[1]) + (p[2] - o[2]) * (p[2] - o[2]));
                        if (dd - o[3] >= best) continue;
                        fi = g->cand[cand];
                        t = ix + 3 * fi;
                        load(a, pos, t[0]);
                        load(b, pos, t[1]);
                        load(d, pos, t[2]);
                        closest_on_tri(qq, p, a, b, d);
                        dd = sqrt((p[0] - qq[0]) * (p[0] - qq[0]) + (p[1] - qq[1]) * (p[1] - qq[1]) + (p[2] - qq[2]) * (p[2] - qq[2]));
                        if (dd > best + 1e-7) continue;
                        for (k = 0; k < 3; k++) {
                            e1[k] = b[k] - a[k];
                            e2[k] = d[k] - a[k];
                        }
                        n[0] = e1[1] * e2[2] - e1[2] * e2[1];
                        n[1] = e1[2] * e2[0] - e1[0] * e2[2];
                        n[2] = e1[0] * e2[1] - e1[1] * e2[0];
                        nl = sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
                        l1 = sqrt(e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2]);
                        l2 = sqrt(e2[0] * e2[0] + e2[1] * e2[1] + e2[2] * e2[2]);
                        if (nl < 1e-12 || nl < 1e-3 * l1 * l2) continue; /* a sliver */
                        if (c->fflip[fi]) nl = -nl;
                        sd = ((p[0] - qq[0]) * n[0] + (p[1] - qq[1]) * n[1] + (p[2] - qq[2]) * n[2]) / nl;
                        cs = dd > 1e-12 ? fabs(sd) / dd : 1.0;
                        if (best_f < 0 || dd < best - 1e-7) { /* nearer */
                            best = dd;
                            best_sd = sd < 0.0 ? -dd : dd;
                            best_cos = cs;
                            best_f = fi;
                            best_rim = rim && on_rim(qq, a, b, d, rim[fi]);
                        } else { /* a tie at a shared edge or corner */
                            if (rim && on_rim(qq, a, b, d, rim[fi])) best_rim = 1;
                            if (cs > best_cos) {
                                best_sd = sd < 0.0 ? -dd : dd;
                                best_cos = cs;
                                best_f = fi;
                            }
                            if (dd < best) best = dd;
                        }
                    }
                }
            }
        }
        if (best_f >= 0 && best <= ring * g->cmin) break; /* nothing farther out can be nearer */
    }
    *dist = best;
    *sdist = best_rim ? best : best_sd;
    return best_f;
}

void rv_contact_measure(RvContact *c, const float *pos, RvContactFrame *f) {
    RvContactGrid *g = c->grid;
    const int32_t *ix = c->pm->indices;
    int s, i, k;
    memset(f, 0, sizeof *f);
    for (s = 0; s < 2; s++) {
        double lo[3] = {DBL_MAX, DBL_MAX, DBL_MAX}, hi[3] = {-DBL_MAX, -DBL_MAX, -DBL_MAX}, glo[3], ghi[3];
        f->bone[s][0] = f->bone[s][1] = -1;
        f->nearest[s] = RV_CONTACT_REACH;
        if (c->hand_n[s] == 0) continue;
        for (i = 0; i < c->hand_n[s]; i++)
            for (k = 0; k < 3; k++) {
                double x = pos[3 * c->hand_v[s][i] + k];
                if (x < lo[k]) lo[k] = x;
                if (x > hi[k]) hi[k] = x;
            }
        /* solid: each hand vertex against its nearest solid face */
        for (k = 0; k < 3; k++) {
            glo[k] = lo[k] - RV_CONTACT_REACH;
            ghi[k] = hi[k] + RV_CONTACT_REACH;
        }
        if (grid_build(g, c->pm, pos, c->solid[s], c->solid_n[s], glo, ghi) != 0) return;
        for (i = 0; i < c->hand_n[s]; i++) {
            double p[3], dd, sd, depth;
            int fi;
            load(p, pos, c->hand_v[s][i]);
            fi = grid_nearest(g, c, c->rim_solid[s], pos, p, RV_CONTACT_REACH, &dd, &sd);
            if (fi < 0) continue;
            depth = sd < 0.0 ? -sd : 0.0;
            if (depth > f->depth[s][RV_CONTACT_SOLID]) {
                f->depth[s][RV_CONTACT_SOLID] = depth;
                f->bone[s][RV_CONTACT_SOLID] = c->vbone[ix[3 * fi]];
            }
            if (depth > RV_CONTACT_COUNT_DEPTH) f->count[s][RV_CONTACT_SOLID]++;
            if ((sd < 0.0 ? sd : dd) < f->nearest[s]) f->nearest[s] = sd < 0.0 ? sd : dd;
        }
        /* soft: points over each soft face near the hand against the hand's own surface */
        for (k = 0; k < 3; k++) {
            glo[k] = lo[k] - 0.05;
            ghi[k] = hi[k] + 0.05;
        }
        if (grid_build(g, c->pm, pos, c->handf[s], c->handf_n[s], glo, ghi) != 0) return;
        if (g->nc == 0) continue;
        for (i = 0; i < c->soft_n[s]; i++) {
            const int32_t *t = ix + 3 * c->soft[s][i];
            double a[3], b[3], d[3], mn[3], mx[3], len = 0.0;
            int m, u, v;
            tri_box(pos, t, mn, mx);
            if (!box_overlap(mn, mx, lo, hi)) continue;
            load(a, pos, t[0]);
            load(b, pos, t[1]);
            load(d, pos, t[2]);
            for (k = 0; k < 3; k++) {
                double e0 = b[k] - a[k], e1 = d[k] - a[k], e2 = d[k] - b[k];
                len = fabs(e0) > len ? fabs(e0) : len;
                len = fabs(e1) > len ? fabs(e1) : len;
                len = fabs(e2) > len ? fabs(e2) : len;
            }
            m = (int)ceil(len * 1.7320508 / SOFT_STEP);
            if (m < 1) m = 1;
            if (m > 16) m = 16;
            for (u = 0; u <= m; u++)
                for (v = 0; v + u <= m; v++) {
                    double p[3], dd, sd, w1 = (double)u / m, w2 = (double)v / m;
                    for (k = 0; k < 3; k++) p[k] = a[k] + w1 * (b[k] - a[k]) + w2 * (d[k] - a[k]);
                    if (p[0] < lo[0] || p[0] > hi[0] || p[1] < lo[1] || p[1] > hi[1] || p[2] < lo[2] || p[2] > hi[2]) continue;
                    if (grid_nearest(g, c, c->rim_hand[s], pos, p, SOFT_REACH, &dd, &sd) < 0 || sd >= 0.0) continue;
                    if (-sd > f->depth[s][RV_CONTACT_SOFT]) {
                        f->depth[s][RV_CONTACT_SOFT] = -sd;
                        f->bone[s][RV_CONTACT_SOFT] = c->vbone[t[0]];
                    }
                    if (-sd > RV_CONTACT_COUNT_DEPTH) f->count[s][RV_CONTACT_SOFT]++;
                }
        }
    }
}
