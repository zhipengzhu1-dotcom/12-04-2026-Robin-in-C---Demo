/*
 * rv_skel.h - one model's skeleton posed under MMD's rules (headless, no window, no GL).
 *
 * Input: per bone a translation and a rotation exactly as in a VMD bone keyframe (translation
 * added to the rest offset from the parent, in the parent's axes; rotation in the bone's own axes,
 * which at rest are the model's axes), and an on/off switch per IK bone.
 * Output: per bone a world transform and a skinning transform (world o rest^-1), in MMD units.
 *
 * Evaluation (rv_skel_begin) visits the bones in MMD's deform order: bones without the
 * after-physics flag first, then those with it; within each group by deform layer, then by bone
 * index. Each bone, when visited:
 *   1. own rotation: its pose rotation (reduced to its twist about the fixed axis if it has one),
 *      or the result of an IK solve that already ran in this evaluation if it is an IK link;
 *   2. inherited ("append") rotation, if flagged: the source bone's rotation scaled by the weight
 *      along the shortest arc (slerp from identity; negative and fractional weights allowed).
 *      The source's rotation is: its full local rotation if this bone has the local-inherit flag;
 *      else its IK result if it is an IK link solved in this evaluation; else its own inherited
 *      rotation if the source inherits rotation itself; else its pose rotation.
 *      Inherited translation works the same way with translations, scaled by the weight;
 *   3. local transform: translation (rest offset + pose + inherited) then rotation
 *      (own * inherited, so the inherited part is applied in the bone's axes first);
 *   4. world = parent world o local (or, if attached, the other model's bone o offset o pose);
 *   5. if it is an IK bone and switched on: the CCD solve (see rv_skel.c), which rewrites the own
 *      rotation of its links and updates the world transforms of the links' descendants that
 *      were already visited. Bones visited later read the solved rotations.
 *
 * The physics seam: rv_skel_begin evaluates every bone without the after-physics flag and stops.
 * Between begin and rv_skel_finish, a caller (physics, later) may read world transforms and
 * replace the world transform of chosen bones with rv_skel_override_world. rv_skel_finish then
 * recomputes every non-overridden descendant of an overridden bone from its parent's (possibly
 * overridden) transform and its local transform, re-resolves attachments, evaluates the
 * after-physics bones, and builds the skinning transforms. rv_skel_evaluate is begin + finish.
 * IK is not re-solved after an override.
 *
 * Attachments: a bone may take, instead of its parent, a bone of another skeleton, with an offset:
 * world = other_world o offset o (pose translation + inherited, own * inherited rotation).
 * The other skeleton must be evaluated (begun / finished) before this one. rv_skel_rest_offset
 * gives the offset that keeps the bone where its own model puts it while both are at rest.
 */
#ifndef RV_SKEL_H
#define RV_SKEL_H

#include "pmx.h"
#include "rv_xform.h"

#ifdef __cplusplus
extern "C" {
#endif

enum RvIkLinkMode {
    RV_IK_LINK_FREE = 0,  /* no angle limits */
    RV_IK_LINK_AXIS = 1,  /* limits allow one axis only: solved as a hinge about that axis */
    RV_IK_LINK_EULER = 2  /* limits on several axes: Euler angles (rv_q_to_euler_xyz) clamped */
};

typedef struct RvIkLink {
    int bone;
    int mode;              /* enum RvIkLinkMode */
    int axis;              /* RV_IK_LINK_AXIS: 0 = X, 1 = Y, 2 = Z */
    double lo[3], hi[3];   /* radians, as stored in the PMX */
} RvIkLink;

typedef struct RvIkChain {
    int bone;              /* the IK bone (its world position is the goal) */
    int target;            /* the effector bone brought to the goal */
    int loops;
    double limit_angle;    /* largest rotation of one link in one step, radians */
    int link_count;
    RvIkLink *links;
    int path_count;        /* bones from the outermost link down to the target */
    int *path;
    int update_count;      /* links' descendants visited before the IK bone, in deform order */
    int *update;
    /* result of the last solve */
    int solved;            /* 1 if the solver ran in the last evaluation */
    int iterations;        /* loop iterations run */
    double distance;       /* |target - goal| after the solve (or with IK off: FK distance) */
    /* solver work memory (internal) */
    double (*save_q)[4];
    double *ang, *save_ang;
    int *link_path_pos;    /* index of each link in path, or -1 */
} RvIkChain;

typedef struct RvSkelAttach {
    const struct RvSkel *parent; /* NULL: not attached */
    int parent_bone;
    RvXform offset;
} RvSkelAttach;

typedef struct RvSkel {
    const PmxModel *model;
    int bone_count;
    int *order;            /* deform order */
    int order_before;      /* bones evaluated before physics (the first order_before of order) */
    int *rank;             /* bone -> position in order */
    int out_of_order;      /* bones whose parent comes later in the deform order (0 in Robin) */
    double (*rest)[3];     /* rest positions */
    double (*rest_offset)[3]; /* rest position minus the parent's (absolute for roots) */
    /* pose (inputs) */
    double (*pose_t)[3];
    double (*pose_q)[4];
    unsigned char *ik_on;  /* per bone; used for IK bones */
    RvSkelAttach *attach;  /* per bone */
    int attach_count;
    /* IK */
    int ik_count;
    RvIkChain *ik;
    int *ik_index;         /* bone -> index into ik, or -1 */
    /* evaluation state */
    double (*own_q)[4];
    double (*inh_q)[4];
    double (*inh_t)[3];
    double (*loc_q)[4];
    double (*loc_t)[3];
    unsigned char *ik_solved; /* own_q holds an IK result in this evaluation */
    unsigned char *overridden;
    unsigned char *dirty;
    RvXform *world;
    RvXform *skin;         /* world o rest^-1, valid after rv_skel_finish */
    int stage;             /* 0 idle, 1 begun, 2 finished */
} RvSkel;

int rv_skel_init(RvSkel *s, const PmxModel *model, PmxError *err);
void rv_skel_free(RvSkel *s);

int rv_skel_find_bone(const RvSkel *s, const char *utf8_name);

/* Pose input. Translations in MMD units, rotations as unit quaternions x, y, z, w (normalised
   on input). Bones not set stay at rest. */
void rv_skel_reset_pose(RvSkel *s);   /* every bone at rest, every IK bone on */
void rv_skel_set_bone(RvSkel *s, int bone, const double t[3], const double q[4]);
void rv_skel_set_ik(RvSkel *s, int ik_bone, int on);
/* By name: return the bone index, or -1 if the model has no such bone (or, for set_ik, no such
   IK bone). */
int rv_skel_set_bone_by_name(RvSkel *s, const char *utf8_name, const double t[3], const double q[4]);
int rv_skel_set_ik_by_name(RvSkel *s, const char *utf8_name, int on);

/* Attachments (see the top of this file). Returns 0, or -1 with *err for a bad index. */
int rv_skel_attach(RvSkel *s, int bone, const RvSkel *parent, int parent_bone, const RvXform *offset, PmxError *err);
void rv_skel_detach(RvSkel *s, int bone);
void rv_skel_rest_offset(const RvSkel *s, int bone, const RvSkel *parent, int parent_bone, RvXform *offset);

/* Evaluation. */
void rv_skel_begin(RvSkel *s);
void rv_skel_override_world(RvSkel *s, int bone, const RvXform *world);
/* Between begin and finish: recompute one bone's world transform from its parent's current world
   transform (or its attachment) and its local transform, as step 4 above does. For a caller that
   overrides bones in deform order and needs the bones in between up to date (the physics write-back). */
void rv_skel_refresh_world(RvSkel *s, int bone);
void rv_skel_finish(RvSkel *s);
void rv_skel_evaluate(RvSkel *s);

/* Results (valid after rv_skel_finish; world transforms also after rv_skel_begin). */
const RvXform *rv_skel_world(const RvSkel *s, int bone);
void rv_skel_world_position(const RvSkel *s, int bone, double out[3]);
/* The bone's local rotation after evaluation (own * inherited). */
void rv_skel_local_rotation(const RvSkel *s, int bone, double q[4]);
/* Write the bone dump of robin_oracle\POSE_FORMAT.md: one line per bone in PMX order,
   "index<TAB>name<TAB>x<TAB>y<TAB>z" (world position of the bone's origin, %.9g), LF. Makes the
   parent folders. 0, or -1 with *err. */
int rv_skel_write_bones(const RvSkel *s, const char *path, PmxError *err);

#ifdef __cplusplus
}
#endif

#endif /* RV_SKEL_H */
