/*
 * rv_contact - how far her hands and forearms sink into the rest of her, measured on the skinned
 * mesh (layer 4 of Robin alive; see rv_alive.h). Headless, no GL.
 *
 * Vertices are sorted once by the bone that carries most of their weight:
 *   - hand s (0 left, 1 right): the forearm, wrist, hand and fingers of that arm (the elbow bone
 *     and everything under it), leaving out what the physics moves (the puffed sleeve, the
 *     bracelet);
 *   - solid: her body and the stiff parts of the outfit: everything the physics does not move,
 *     plus the bones it moves only to jiggle them (chest, hips, thighs);
 *   - soft: what the physics moves as cloth or hair (hair, skirt, tape, sleeves, ornaments).
 * The obstacles for hand s are the solid and the soft faces, minus that arm's own upper arm and
 * everything under it (so the other arm and the other hand count).
 *
 * Solid: a closed body. A hand vertex is inside by its distance to its nearest solid face within
 * RV_CONTACT_REACH when it lies behind that face (the face's outside is the side away from what it
 * is wrapped round: her centre line for the trunk, the bone for a limb or the head). Where the
 * nearest point is on an edge or corner, the face that faces the vertex most squarely decides;
 * where it is on an open rim of the solid faces (the dress's hem where the simulated skirt goes on,
 * a sleeve's cuff), the vertex is outside, as nothing closes the body there. The face's detail
 * layers (lashes, brows, eyes, the mouth's inside) are left out: the skin of the face stands for
 * them.
 * Soft: thin sheets (a lock of hair, a layer of skirt) that have no inside, so the test turns
 * round: points spread over each soft face near the hand (no farther apart than 0.08) are tested
 * against the hand's own closed surface, and the depth is how deep the sheet runs inside the hand
 * or forearm. A hand behind a lock of hair is not inside it; a lock that cuts through the fingers
 * is.
 */
#ifndef RV_CONTACT_H
#define RV_CONTACT_H

#include "pmx.h"
#include "rv_rig.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RV_CONTACT_REACH 0.8        /* units (1 unit = 8 cm) */
#define RV_CONTACT_COUNT_DEPTH 0.05 /* points deeper than this are counted */

enum { RV_CONTACT_SOLID, RV_CONTACT_SOFT, RV_CONTACT_KINDS };

typedef struct RvContactFrame {
    double depth[2][RV_CONTACT_KINDS]; /* per hand: deepest hand vertex inside a solid; deepest soft point inside the hand (units, >= 0) */
    int count[2][RV_CONTACT_KINDS];    /* points deeper than RV_CONTACT_COUNT_DEPTH */
    int bone[2][RV_CONTACT_KINDS];     /* the bone that carries the obstacle face of the deepest point (-1 none) */
    double nearest[2];                 /* signed distance of the hand's closest vertex to a solid face (< 0 inside; RV_CONTACT_REACH if none) */
} RvContactFrame;

struct RvContactGrid;

typedef struct RvContact {
    const PmxModel *pm;
    int nv, nf;
    unsigned char *vkind;     /* per vertex: RV_CONTACT_SOLID, _SOFT, or 2 (ignored) */
    signed char *varm;        /* per vertex: 0 / 1 if it rides on that arm (upper arm down), else -1 */
    int *vbone;               /* per vertex: the bone with most weight */
    unsigned char *fflip;     /* per face: 1 if the winding's normal points inward */
    unsigned char *rim_solid[2], *rim_hand[2]; /* per face: bit k if its edge k is an open rim of the solid / hand-s faces */
    int hand_n[2], *hand_v[2];   /* hand-s vertices */
    int handf_n[2], *handf[2];   /* hand-s faces */
    int solid_n[2], *solid[2];   /* per hand: solid obstacle faces */
    int soft_n[2], *soft[2];     /* per hand: soft obstacle faces */
    struct RvContactGrid *grid;
} RvContact;

int rv_contact_init(RvContact *c, const PmxModel *pm, PmxError *err);
void rv_contact_free(RvContact *c);
/* pos: the model's skinned vertex positions, xyz per vertex in PMX order */
void rv_contact_measure(RvContact *c, const float *pos, RvContactFrame *f);

#ifdef __cplusplus
}
#endif

#endif /* RV_CONTACT_H */
