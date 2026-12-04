/*
 * rv_cross - where the surface of each forearm and hand crosses the rest of her, counted on the
 * skinned mesh the way robin_oracle/judge_hands.py counts it (layer 4 of Robin alive; see
 * rv_alive.h). Headless, no GL.
 *
 *   arm surface s: the triangles whose three vertices are each skinned at least half to that
 *                  side's elbow, forearm twist, wrist, hand and finger bones;
 *   obstacles:     every triangle with no vertex skinned at all to that side's shoulder or to
 *                  anything under it (so the arm's own upper arm, sleeve and bracelet are left out).
 *
 * A crossing is an edge of one surface passing through a triangle of the other, counted both ways
 * round. An arm edge counts once per obstacle triangle it passes through; an obstacle edge that
 * several obstacle triangles share counts once, for the first of them. Contact counts: a hand
 * pressed onto cloth crosses it, so a hand that rests on her has to rest on the surface, not in it.
 * Crossings are sorted by what is crossed: hair, her face (its skin and the layers on it), the other
 * hand, and the rest (clothes, ornaments, skin).
 */
#ifndef RV_CROSS_H
#define RV_CROSS_H

#include "pmx.h"

#ifdef __cplusplus
extern "C" {
#endif

enum { RV_CROSS_HAIR, RV_CROSS_FACE, RV_CROSS_BODY, RV_CROSS_HAND, RV_CROSS_KINDS };

typedef struct RvCrossFrame {
    int n[2][RV_CROSS_KINDS]; /* per arm (0 left, 1 right) and kind of obstacle */
} RvCrossFrame;

typedef struct RvCross {
    const PmxModel *pm;
    int nf;
    unsigned char *fkind;      /* per face: RV_CROSS_HAIR, _FACE or _BODY by its material */
    unsigned char *farm[2];    /* per face: 1 if it is on arm s's surface */
    unsigned char *ffree[2];   /* per face: 1 if it is an obstacle for arm s */
    int arm_n[2], *arm[2];     /* arm-surface faces */
    int aedge_n[2], *aedge[2]; /* arm-surface edges: vertex pairs, low first */
    /* scratch, grown as needed */
    int *cand, cand_cap;
    int *edge, edge_cap;       /* obstacle edges: (a, b, face) triples */
    int *head, head_cap, *next, next_cap, *ent, ent_cap, *stamp, stamp_cap;
} RvCross;

int rv_cross_init(RvCross *x, const PmxModel *pm, PmxError *err);
void rv_cross_free(RvCross *x);
/* pos: the model's skinned vertex positions, xyz per vertex in PMX order */
void rv_cross_measure(RvCross *x, const float *pos, RvCrossFrame *f);

#ifdef __cplusplus
}
#endif

#endif /* RV_CROSS_H */
