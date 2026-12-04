/*
 * rv_sim.h - the per-frame vertex arrays the renderer draws, and the fixed-timestep simulation
 * that produces them (headless).
 *
 * Each frame, rv_sim_write_poses() fills one RvPose (positions and normals, CPU float arrays in
 * MMD world space) per scene model, and the renderer uploads those arrays. It runs the driver (if
 * any: something that sets this frame's bone transforms and morph weights from sim->time, such as
 * the built-in test motion in rv_demo.h or a motion file), evaluates the rig (skeletons under
 * MMD's rules, with the physics hook between "pose applied" and "final skinning transforms"), then
 * applies morphs and skins every model into its RvPose. With nothing posed and no physics, the
 * arrays equal the stored rest pose bit for bit.
 *
 * rv_sim_advance() runs rv_sim_step() a whole number of times at a fixed RV_SIM_STEP, carrying
 * the remainder to the next frame.
 *
 * Without physics (sim->phys NULL) rv_sim_step() only advances the clock (time += RV_SIM_STEP).
 * With physics (rv_sim_set_physics): each step sets the time to time_origin + (steps since the
 * origin) * RV_SIM_STEP, runs the driver at that time, poses the physics model's skeleton
 * (rv_skel_begin), and steps the physics rig (rv_physrig_step); rv_sim_write_poses() then writes
 * the simulated bodies back into the skeleton through the physics hook (rv_physrig_writeback).
 * rv_sim_set_time() moves the origin; rv_sim_reset_physics() puts every body at rest relative to
 * its bone in the pose at the current time.
 */
#ifndef RV_SIM_H
#define RV_SIM_H

#include "pmx.h"
#include "rv_physrig.h"
#include "rv_rig.h"
#include "rv_scene.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RV_SIM_STEP (1.0 / 120.0) /* seconds per fixed step */
#define RV_SIM_MAX_STEPS 8        /* per frame; beyond this the simulation falls behind real time */

typedef struct RvPose {
    int vertex_count;
    float *positions; /* 3 floats per vertex */
    float *normals;   /* 3 floats per vertex, unit length */
} RvPose;

int rv_pose_init(RvPose *pose, int vertex_count, PmxError *err);
void rv_pose_free(RvPose *pose);
/* Copy the model's rest-pose positions and normals into the pose. */
void rv_pose_set_rest(RvPose *pose, const PmxModel *model);

struct RvSim;
typedef void (*RvSimDriver)(struct RvSim *sim, void *user);

typedef struct RvSim {
    const RvScene *scene;
    double time;                 /* simulated seconds */
    double accumulator;          /* real time not yet simulated */
    long long steps;             /* fixed steps run so far */
    long long frames;            /* rv_sim_write_poses calls */
    RvPose poses[RV_MAX_MODELS]; /* one per scene model, in scene order */
    RvRig rig;                   /* the posable models, in scene order (rv_rig_init_scene) */
    RvSimDriver driver;          /* optional: sets the pose at the start of rv_sim_write_poses */
    void *driver_user;
    RvRigPhysicsHook physics;    /* optional: the physics seam (see rv_rig_evaluate) */
    void *physics_user;
    RvPhysRig *phys;             /* optional: stepped physics (rv_sim_set_physics) */
    double time_origin;          /* with physics: time = time_origin + (steps - steps_origin) * RV_SIM_STEP */
    long long steps_origin;
    double pose_s;               /* with physics: wall-clock seconds spent posing the skeleton for steps */
} RvSim;

int rv_sim_init(RvSim *sim, const RvScene *scene, PmxError *err);
void rv_sim_free(RvSim *sim);
/* Feed real elapsed seconds; runs the fixed steps that fit. Returns how many ran. */
int rv_sim_advance(RvSim *sim, double elapsed);
/* One fixed step of RV_SIM_STEP seconds (see the top of this file). */
void rv_sim_step(RvSim *sim);
/* Physics for the rig model phys->model (NULL: none). Sets the physics hook. */
void rv_sim_set_physics(RvSim *sim, RvPhysRig *phys);
/* Set the clock to t (the origin for the step times) and drop the carried remainder. */
void rv_sim_set_time(RvSim *sim, double t);
/* With physics: driver at sim->time, skeleton posed, every body reset in that pose. */
void rv_sim_reset_physics(RvSim *sim);
/* Run fixed steps until the clock reaches t, i.e. floor((t - time_origin) / RV_SIM_STEP + 1e-6)
   steps after the origin (none if already there). Returns how many ran. */
long long rv_sim_run_until(RvSim *sim, double t);
/* Produce this frame's vertex arrays in sim->poses: driver, rig evaluation, morphs, skinning. */
void rv_sim_write_poses(RvSim *sim);

#ifdef __cplusplus
}
#endif

#endif /* RV_SIM_H */
