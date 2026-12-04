/* rv_skin.c - vertex morphs and linear-blend skinning. See rv_skin.h. */
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "rv_skin.h"
#include "rv_util.h"

#define ALLOC(p, n) ((p) = calloc((size_t)((n) > 0 ? (n) : 1), sizeof *(p)))

void rv_skin_free(RvSkin *k) {
    free(k->morph_weight);
    free(k->influences);
    free(k->bones);
    free(k->weights);
    free(k->delta);
    free(k->bone_delta);
    memset(k, 0, sizeof *k);
}

int rv_skin_init(RvSkin *k, const PmxModel *m, PmxError *err) {
    int v, i, n = m->vertex_count;
    memset(k, 0, sizeof *k);
    k->model = m;
    k->vertex_count = n;
    k->bone_count = m->bone_count;
    k->morph_count = m->morph_count;
    if (!ALLOC(k->morph_weight, m->morph_count) || !ALLOC(k->influences, n) || !ALLOC(k->bones, 4 * (size_t)n) ||
        !ALLOC(k->weights, 4 * (size_t)n) || !ALLOC(k->delta, 3 * (size_t)n) ||
        !ALLOC(k->bone_delta, 12 * (size_t)m->bone_count)) {
        rv_skin_free(k);
        rv_set_error(err, "out of memory for %d vertices", n);
        return -1;
    }
    for (v = 0; v < n; v++) {
        const PmxVertex *pv = &m->vertices[v];
        int32_t b[4];
        double w[4];
        int count, c = 0;
        switch (pv->deform) {
        case PMX_DEFORM_BDEF1:
            count = 1;
            b[0] = pv->bone[0];
            w[0] = 1.0;
            break;
        case PMX_DEFORM_BDEF2:
            count = 2;
            b[0] = pv->bone[0];
            b[1] = pv->bone[1];
            w[0] = pv->weight[0];
            w[1] = 1.0 - (double)pv->weight[0];
            break;
        case PMX_DEFORM_BDEF4:
            count = 4;
            for (i = 0; i < 4; i++) {
                b[i] = pv->bone[i];
                w[i] = pv->weight[i];
            }
            break;
        default:
            rv_set_error(err, "vertex %d: deform type %d is not supported (BDEF1/2/4 only)", v, pv->deform);
            rv_skin_free(k);
            return -1;
        }
        for (i = 0; i < count; i++) {
            if (w[i] == 0.0) continue;
            if (b[i] < 0 || b[i] >= m->bone_count) {
                rv_set_error(err, "vertex %d: bone %ld with weight %g is not a bone", v, (long)b[i], w[i]);
                rv_skin_free(k);
                return -1;
            }
            k->bones[4 * (size_t)v + c] = b[i];
            k->weights[4 * (size_t)v + c] = w[i];
            c++;
        }
        k->influences[v] = (unsigned char)c;
    }
    for (i = 0; i < m->morph_count; i++) {
        const PmxMorph *mo = &m->morphs[i];
        int j;
        if (mo->type != PMX_MORPH_VERTEX) continue; /* the reader accepts only vertex morphs */
        for (j = 0; j < mo->offset_count; j++)
            if (mo->vertex_offsets[j].vertex < 0 || mo->vertex_offsets[j].vertex >= n) {
                rv_set_error(err, "morph %d (%s): vertex %ld out of range", i, mo->name, (long)mo->vertex_offsets[j].vertex);
                rv_skin_free(k);
                return -1;
            }
    }
    return 0;
}

int rv_skin_find_morph(const RvSkin *k, const char *name) {
    int i;
    for (i = 0; i < k->morph_count; i++)
        if (k->model->morphs[i].name && strcmp(k->model->morphs[i].name, name) == 0) return i;
    return -1;
}

void rv_skin_set_morph(RvSkin *k, int morph, float weight) {
    if (morph >= 0 && morph < k->morph_count) k->morph_weight[morph] = weight;
}

void rv_skin_reset_morphs(RvSkin *k) {
    if (k->morph_count > 0) memset(k->morph_weight, 0, sizeof(float) * (size_t)k->morph_count);
}

static void add_morphs(RvSkin *k, double sign_clear) {
    int i, j;
    for (i = 0; i < k->morph_count; i++) {
        const PmxMorph *mo = &k->model->morphs[i];
        double w = k->morph_weight[i];
        if (w == 0.0 || mo->type != PMX_MORPH_VERTEX) continue;
        for (j = 0; j < mo->offset_count; j++) {
            const PmxVertexMorphOffset *o = &mo->vertex_offsets[j];
            double *d = k->delta + 3 * (size_t)o->vertex;
            if (sign_clear == 0.0) {
                d[0] = d[1] = d[2] = 0.0;
            } else {
                d[0] += w * o->offset[0];
                d[1] += w * o->offset[1];
                d[2] += w * o->offset[2];
            }
        }
    }
}

void rv_skin_apply(RvSkin *k, const RvSkel *skel, float *positions, float *normals) {
    const PmxVertex *verts = k->model->vertices;
    int b, v, n = k->vertex_count;
    for (b = 0; b < k->bone_count && b < skel->bone_count; b++) {
        const RvXform *s = &skel->skin[b];
        double *d = k->bone_delta + 12 * (size_t)b;
        memcpy(d, s->r, 9 * sizeof(double));
        d[0] -= 1.0;
        d[4] -= 1.0;
        d[8] -= 1.0;
        d[9] = s->t[0];
        d[10] = s->t[1];
        d[11] = s->t[2];
    }
    add_morphs(k, 1.0);
    for (v = 0; v < n; v++) {
        const PmxVertex *pv = &verts[v];
        const int32_t *vb = k->bones + 4 * (size_t)v;
        const double *vw = k->weights + 4 * (size_t)v;
        const double *dl = k->delta + 3 * (size_t)v;
        int c = k->influences[v], i, j;
        double p[3], nn[3], m[12], dp[3], dn[3], l0, l2;
        /* ADD0: adding an exact zero keeps the value as it is, including a stored -0.0 */
#define ADD0(a, b) ((b) == 0.0 ? (a) : (a) + (b))
        p[0] = ADD0((double)pv->position[0], dl[0]);
        p[1] = ADD0((double)pv->position[1], dl[1]);
        p[2] = ADD0((double)pv->position[2], dl[2]);
        nn[0] = pv->normal[0];
        nn[1] = pv->normal[1];
        nn[2] = pv->normal[2];
        if (c == 1 && vw[0] == 1.0) {
            memcpy(m, k->bone_delta + 12 * (size_t)vb[0], sizeof m);
        } else {
            memset(m, 0, sizeof m);
            for (i = 0; i < c; i++) {
                const double *d = k->bone_delta + 12 * (size_t)vb[i];
                double w = vw[i];
                for (j = 0; j < 12; j++) m[j] += w * d[j];
            }
        }
        dp[0] = m[0] * p[0] + m[1] * p[1] + m[2] * p[2] + m[9];
        dp[1] = m[3] * p[0] + m[4] * p[1] + m[5] * p[2] + m[10];
        dp[2] = m[6] * p[0] + m[7] * p[1] + m[8] * p[2] + m[11];
        dn[0] = m[0] * nn[0] + m[1] * nn[1] + m[2] * nn[2];
        dn[1] = m[3] * nn[0] + m[4] * nn[1] + m[5] * nn[2];
        dn[2] = m[6] * nn[0] + m[7] * nn[1] + m[8] * nn[2];
        positions[3 * (size_t)v] = (float)ADD0(p[0], dp[0]);
        positions[3 * (size_t)v + 1] = (float)ADD0(p[1], dp[1]);
        positions[3 * (size_t)v + 2] = (float)ADD0(p[2], dp[2]);
        l0 = nn[0] * nn[0] + nn[1] * nn[1] + nn[2] * nn[2];
        nn[0] = ADD0(nn[0], dn[0]);
        nn[1] = ADD0(nn[1], dn[1]);
        nn[2] = ADD0(nn[2], dn[2]);
#undef ADD0
        l2 = nn[0] * nn[0] + nn[1] * nn[1] + nn[2] * nn[2];
        if (l2 != l0 && l2 > 0.0) {
            double s = sqrt(l0 / l2);
            nn[0] *= s;
            nn[1] *= s;
            nn[2] *= s;
        }
        normals[3 * (size_t)v] = (float)nn[0];
        normals[3 * (size_t)v + 1] = (float)nn[1];
        normals[3 * (size_t)v + 2] = (float)nn[2];
    }
    add_morphs(k, 0.0); /* zero the offsets again for the next call */
}
