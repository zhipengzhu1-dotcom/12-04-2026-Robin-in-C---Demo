/*
 * rv_rig.h - several posable models that move together (headless): each model's skeleton
 * (rv_skel) and skin (rv_skin), bones of one model attached to bones of another, pose input by
 * name, pose files, and one evaluation of everything with a seam for physics.
 *
 * The scene rig (rv_rig_init_scene) holds the scene's models in scene order. The body is the main
 * model. The wings follow the body through the bones they share by name: each wings bone whose
 * name the body also has (all of the parents, the centre, groove, waist, upper body 1) is
 * attached to that body bone with the offset that keeps the two models' rest positions as they
 * are, so the wings move rigidly with those body bones whatever their rest positions. The
 * microphone is free-standing (not attached, at rest unless posed). rv_rig_attach attaches any
 * bone of one model to a bone of another with any offset.
 *
 * Pose input by name (rv_rig_set_bone and friends, and rv_rig_apply_posefile with model -1) goes
 * to the main model if it has that name, otherwise to the first other model that has it; a bone
 * that is attached to another model never takes pose input by name (it follows its attachment).
 *
 * rv_rig_evaluate: every skeleton's rv_skel_begin (attachment parents first), then the physics
 * hook if any (it may call rv_skel_override_world on any model's bones), then every skeleton's
 * rv_skel_finish in the same order. rv_rig_skin then writes one model's vertex arrays.
 */
#ifndef RV_RIG_H
#define RV_RIG_H

#include "pmx.h"
#include "rv_posefile.h"
#include "rv_scene.h"
#include "rv_skel.h"
#include "rv_skin.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RV_RIG_MAX_MODELS RV_MAX_MODELS

typedef struct RvRigModel {
    const PmxModel *model;
    const char *symbol;   /* e.g. "robin_body" */
    RvSkel skel;
    RvSkin skin;
} RvRigModel;

typedef struct RvRig {
    int model_count;
    RvRigModel models[RV_RIG_MAX_MODELS];
    int main_model;
    unsigned char depends[RV_RIG_MAX_MODELS][RV_RIG_MAX_MODELS]; /* [child][parent]: has an attachment */
    int eval_order[RV_RIG_MAX_MODELS];
} RvRig;

typedef void (*RvRigPhysicsHook)(RvRig *rig, void *user);

int rv_rig_init(RvRig *rig, int count, const PmxModel *const *models, const char *const *symbols, int main_model,
                PmxError *err);
/* The scene's models in scene order, the body as the main model, *_wings following it. */
int rv_rig_init_scene(RvRig *rig, const RvScene *scene, PmxError *err);
void rv_rig_free(RvRig *rig);

/* Model index by symbol ("robin_wings") or by symbol without "robin_" ("wings"); -1 if none. */
int rv_rig_find_model(const RvRig *rig, const char *name);

/* Attach every bone of child whose name parent also has, with rest-keeping offsets. Returns the
   number of bones attached, or -1 with *err. */
int rv_rig_follow(RvRig *rig, int child, int parent, PmxError *err);
/* Attach one bone. offset NULL: the rest-keeping offset. Refuses attachments that would make two
   models depend on each other. */
int rv_rig_attach(RvRig *rig, int child, int child_bone, int parent, int parent_bone, const RvXform *offset,
                  PmxError *err);
/* "CHILD:BONE=PARENT:BONE" (models by name as in rv_rig_find_model, bones by PMX name), with the
   rest-keeping offset. */
int rv_rig_attach_spec(RvRig *rig, const char *spec, PmxError *err);

/* Where pose input by name goes (the same rule as rv_rig_set_bone and friends): returns the model
   and sets the bone (or morph) index, or returns -1 with the index -1. */
int rv_rig_resolve_bone(const RvRig *rig, const char *name, int *bone);
int rv_rig_resolve_ik(const RvRig *rig, const char *name, int *bone);
int rv_rig_resolve_morph(const RvRig *rig, const char *name, int *morph);

/* Pose input. */
void rv_rig_reset_pose(RvRig *rig); /* all bones at rest, IK on, morphs 0 */
int rv_rig_set_bone(RvRig *rig, const char *name, const double t[3], const double q[4]); /* model or -1 */
int rv_rig_set_morph(RvRig *rig, const char *name, float weight);
int rv_rig_set_ik(RvRig *rig, const char *name, int on);
/* only_model < 0: every line by name as above; a name no model has is an error.
   only_model >= 0: only that model, as if the file were its own motion; names it lacks are
   counted in *unmatched (may be NULL) and skipped, and attachments do not block input. */
int rv_rig_apply_posefile(RvRig *rig, const RvPoseFile *pf, int only_model, int *unmatched, PmxError *err);

void rv_rig_evaluate(RvRig *rig, RvRigPhysicsHook hook, void *user);
void rv_rig_skin(RvRig *rig, int model, float *positions, float *normals);

#ifdef __cplusplus
}
#endif

#endif /* RV_RIG_H */
