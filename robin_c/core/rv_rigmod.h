/*
 * rv_rigmod.h - named changes to the model's authored physics rig, made only for the live scenes
 * (robin_view --alive and rv_alivedump; both have --authored-rig to leave the rig exactly as the
 * model has it). rv_motiondump, rv_posedump and the physics tests always use the authored rig.
 *
 * RV_RIGMOD_ARMS: her arms push hair and cloth aside. In the authored rig the arm and hand bodies
 *   (groups 13 and 14) collide only with the back hair strands whose masks name those groups; the
 *   skirt (group 6), the front and side hair (group 5), the remaining back hair (group 7) and the
 *   ribbon (group 9) let an arm pass straight through. Their masks gain groups 13 and 14. Each
 *   hand's body, authored as a capsule over the wrist and palm that the fingers stick out of,
 *   becomes a box from the wrist to past the middle finger's last joint, as wide as the fingers
 *   spread, so a hand that sweeps past the ribbon pushes it aside instead of passing through it
 *   with its fingers.
 *
 * RV_RIGMOD_TAPE: the ribbon (飘带) at the back of her waist hangs and moves like cloth. As
 *   authored, its two chains (Ctr_Tape_03_*, 24 bodies, and Ctr_Tape_10_*, 16) have damping 1 (the
 *   solver zeroes their velocity every step, so they never fall), every joint locked, and masses
 *   falling by 3.5 times per link (285 down to 1e-10): a rigid rod held out behind her. The
 *   override gives the links small masses falling evenly along each chain (1.5 at the waist to
 *   0.15 at the end: equal masses let the chain stretch out in a twirl), damping (strong enough
 *   that a ribbon flung round her in a turn falls back behind her within a few seconds instead
 *   of staying wrapped round her skirt or across her arms), joints that bend and twist within
 *   limits, and the floor (RvPhysParams.ground) to rest on.
 */
#ifndef RV_RIGMOD_H
#define RV_RIGMOD_H

#include "pmx.h"
#include "rv_phys.h"
#include "rv_physrig.h"

#ifdef __cplusplus
extern "C" {
#endif

enum { RV_RIGMOD_ARMS = 1, RV_RIGMOD_TAPE = 2, RV_RIGMOD_ALL = 3 };

/* before rv_physrig_init: world parameters the changes need (the floor, for the ribbon) */
void rv_rigmod_params(RvPhysParams *p, int mods);
/* after rv_physrig_init: change the bodies and joints. Returns how many bodies were changed. */
int rv_rigmod_apply(RvPhysRig *pr, int mods);

#ifdef __cplusplus
}
#endif

#endif /* RV_RIGMOD_H */
