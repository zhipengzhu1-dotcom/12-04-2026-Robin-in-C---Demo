/*
 * rv_physrig.h - one model's rigid bodies and joints as an rv_phys world, kept in step with that
 * model's skeleton the way MikuMikuDance does it (headless).
 *
 * Built from the PMX (rv_physrig_init):
 *   - every rigid body, in file order: its shape and size, mass, dampings, restitution, friction,
 *     collision group (Bullet group 1 << n) and the PMX 16-bit mask word used as Bullet's mask
 *     unchanged (bit n set: collides with group n; see README.md for why it is not inverted);
 *     placement: the PMX position, rotation R = Ry(y) Rx(x) Rz(z) (rv_phys_euler_mmd);
 *     physics mode 0 (follow bone): kinematic, placed from its bone before every step; modes 1
 *     (dynamic) and 2 (dynamic, bone-aligned): simulated;
 *   - every joint, in file order: a spring 6DOF joint between bodies A and B whose frame is the
 *     PMX joint placement expressed in each body's rest frame, with the PMX limits (lower > upper:
 *     free; equal: locked) and a spring on every axis whose stiffness is not 0.
 *   Each body keeps its rest placement relative to its bone (bone rest frame^-1 o body rest; MMD
 *   bones have no rest rotation, so the bone's rest frame is a translation). A body without a bone
 *   (bone -1) is placed relative to bone 0 and writes nothing back.
 *
 * Synchronisation, each fixed step (rv_physrig_step), after the skeleton has been posed for that
 * step's time (rv_skel_begin): follow-bone bodies are put at bone world o offset (their velocity
 * comes from the move), then the world steps.
 *
 * Write-back (rv_physrig_writeback, an RvRigPhysicsHook: between rv_skel_begin and rv_skel_finish),
 * bones in deform order:
 *   - a bone with a simulated body (mode 1 or 2) takes body o offset^-1; for mode 2 the
 *     translation is instead the bone's own local translation from its parent's current world
 *     transform (MMD's "bone position alignment": the body only turns the bone);
 *     where several simulated bodies name one bone, the last in file order is used;
 *   - a bone without one, whose parent moved, is recomputed from its parent (rv_skel_refresh_world)
 *     so that later mode-2 children read an up-to-date parent.
 *   rv_skel_finish then propagates to the remaining descendants and builds the skinning transforms.
 *
 * Reset (rv_physrig_reset), after the skeleton has been posed (rv_skel_begin): every body at bone
 * world o offset with zero velocity, every contact forgotten.
 */
#ifndef RV_PHYSRIG_H
#define RV_PHYSRIG_H

#include "pmx.h"
#include "rv_phys.h"
#include "rv_rig.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RvPhysRig {
    RvPhysWorld world;
    int model;              /* the rig model these bodies belong to */
    const PmxModel *pmx;
    int body_count;         /* = pmx->rigid_body_count = world.body_count */
    int *bone;              /* per body: the bone it is placed by (0 for bone -1) */
    unsigned char *mode;    /* per body: PMX physics mode */
    unsigned char *writes;  /* per body: 1 if it is the body that writes its bone back */
    RvXform *offset;        /* per body: placement in its bone's frame */
    RvXform *offset_inv;
    int *writer;            /* per bone: the body that writes it back, or -1 */
    unsigned char *dirty;   /* per bone: write-back scratch */
    int follow_count, dynamic_count, aligned_count, writer_count;
    long long steps;        /* rv_physrig_step calls since the last reset */
} RvPhysRig;

/* Build the world for rig model `model` with params (NULL: rv_phys_params_default). */
int rv_physrig_init(RvPhysRig *pr, const RvRig *rig, int model, const RvPhysParams *params, PmxError *err);
void rv_physrig_free(RvPhysRig *pr);

/* Every body at its rest placement relative to its bone as the skeleton stands now, zero velocity,
   no contacts. Call after rv_skel_begin on the model. */
void rv_physrig_reset(RvPhysRig *pr, const RvRig *rig);
/* One fixed step of dt: follow-bone bodies from the skeleton as it stands now (call after
   rv_skel_begin at the step's time), then rv_phys_step. */
void rv_physrig_step(RvPhysRig *pr, const RvRig *rig, double dt);
/* RvRigPhysicsHook; user is the RvPhysRig. */
void rv_physrig_writeback(RvRig *rig, void *user);

/* Rigid body index by PMX name, or -1. */
int rv_physrig_find_body(const RvPhysRig *pr, const char *utf8_name);

#ifdef __cplusplus
}
#endif

#endif /* RV_PHYSRIG_H */
