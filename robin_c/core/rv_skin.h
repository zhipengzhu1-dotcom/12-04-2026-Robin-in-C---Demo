/*
 * rv_skin.h - vertex morphs and CPU linear-blend skinning (BDEF1/2/4) of one model (headless).
 *
 * Per frame: the model's rest positions plus every vertex morph's offsets times its weight
 * (morphs are applied in model space, before skinning), then each vertex is moved by its bones'
 * skinning transforms (RvSkel.skin, world o rest^-1) blended by its weights:
 *     p' = p + sum_i w_i (S_i p - p)        n' = n + sum_i w_i (R_i n - n), rescaled to |n|
 * BDEF1: one bone, weight 1. BDEF2: weight w for bone 0 and 1 - w for bone 1. BDEF4: the four
 * stored weights, used as they are (they are not renormalised; in Robin they sum to 1 within
 * 4.5e-8). The form "p + sum w_i (S_i p - p)" is the usual sum w_i S_i p when the weights sum to 1;
 * written this way, a vertex whose bones are all at rest comes out bit-identical to the stored
 * vertex, for positions and normals. Arithmetic is double; the output is float.
 *
 * Blending rotated normals shortens them where bones disagree; the result is rescaled to the
 * stored normal's length (the stored normals are unit length to float precision), so outlines,
 * which push vertices along the normal, keep their width at bent joints.
 */
#ifndef RV_SKIN_H
#define RV_SKIN_H

#include "pmx.h"
#include "rv_skel.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RvSkin {
    const PmxModel *model;
    int vertex_count;
    int bone_count;
    int morph_count;
    float *morph_weight;    /* per morph, default 0 */
    unsigned char *influences; /* per vertex: number of bones with a nonzero weight (0..4) */
    int32_t *bones;         /* 4 per vertex */
    double *weights;        /* 4 per vertex */
    double *delta;          /* 3 per vertex: morph offsets, zero between calls */
    double *bone_delta;     /* 12 per bone: skinning transform minus identity (scratch) */
} RvSkin;

int rv_skin_init(RvSkin *k, const PmxModel *model, PmxError *err);
void rv_skin_free(RvSkin *k);

int rv_skin_find_morph(const RvSkin *k, const char *utf8_name);
void rv_skin_set_morph(RvSkin *k, int morph, float weight);
void rv_skin_reset_morphs(RvSkin *k);

/* Morphs + skinning with the skeleton's current skinning transforms (call rv_skel_finish
   first). positions and normals: 3 floats per vertex. */
void rv_skin_apply(RvSkin *k, const RvSkel *skel, float *positions, float *normals);

#ifdef __cplusplus
}
#endif

#endif /* RV_SKIN_H */
