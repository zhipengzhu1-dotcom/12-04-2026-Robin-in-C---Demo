/*
 * rv_demo.h - a small moving test pose generated in code (headless). It is a test driver for the
 * per-frame path, not the motion system.
 *
 * At time t (seconds) it sets, on the main model: the centre swaying side to side and dipping
 * (both leg IK bones stay at rest, so the feet stay planted and the knees bend), the upper body
 * leaning against the sway, the head turning and nodding, the arms lowered from the A pose, and
 * a blink every 3.2 s. Other bones and morphs keep whatever they were set to (e.g. a pose file).
 */
#ifndef RV_DEMO_H
#define RV_DEMO_H

#include "rv_rig.h"
#include "rv_sim.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RvDemo {
    int model;  /* rig model driven (the main model) */
    int center, upper, neck, head, left_arm, right_arm; /* bone indices, -1 if missing */
    int blink;  /* morph index, -1 if missing */
} RvDemo;

void rv_demo_init(RvDemo *d, const RvRig *rig);
void rv_demo_apply(const RvDemo *d, RvRig *rig, double t);
/* RvSimDriver: user is an RvDemo; poses the rig at sim->time. */
void rv_demo_drive(RvSim *sim, void *user);

#ifdef __cplusplus
}
#endif

#endif /* RV_DEMO_H */
