/* rv_sim.c - per-frame vertex arrays (posed and skinned) and the fixed-timestep hook. */
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "pmx_fs.h"
#include "rv_sim.h"
#include "rv_util.h"

int rv_pose_init(RvPose *p, int vertex_count, PmxError *err) {
    size_t n = (size_t)(vertex_count > 0 ? vertex_count : 1) * 3;
    memset(p, 0, sizeof *p);
    p->positions = (float *)calloc(n, sizeof(float));
    p->normals = (float *)calloc(n, sizeof(float));
    if (!p->positions || !p->normals) {
        rv_pose_free(p);
        rv_set_error(err, "out of memory for %d vertices", vertex_count);
        return -1;
    }
    p->vertex_count = vertex_count;
    return 0;
}

void rv_pose_free(RvPose *p) {
    free(p->positions);
    free(p->normals);
    memset(p, 0, sizeof *p);
}

void rv_pose_set_rest(RvPose *p, const PmxModel *m) {
    int i, n = m->vertex_count < p->vertex_count ? m->vertex_count : p->vertex_count;
    for (i = 0; i < n; i++) {
        const PmxVertex *v = &m->vertices[i];
        memcpy(p->positions + (size_t)i * 3, v->position, sizeof v->position);
        memcpy(p->normals + (size_t)i * 3, v->normal, sizeof v->normal);
    }
}

int rv_sim_init(RvSim *sim, const RvScene *scene, PmxError *err) {
    int i;
    memset(sim, 0, sizeof *sim);
    sim->scene = scene;
    if (rv_rig_init_scene(&sim->rig, scene, err) != 0) return -1;
    for (i = 0; i < scene->model_count; i++) {
        if (rv_pose_init(&sim->poses[i], scene->models[i].model->vertex_count, err) != 0) {
            rv_sim_free(sim);
            return -1;
        }
    }
    return 0;
}

void rv_sim_free(RvSim *sim) {
    int i;
    for (i = 0; i < RV_MAX_MODELS; i++) rv_pose_free(&sim->poses[i]);
    rv_rig_free(&sim->rig);
}

int rv_sim_advance(RvSim *sim, double elapsed) {
    int n = 0;
    if (elapsed < 0.0) elapsed = 0.0;
    sim->accumulator += elapsed;
    while (sim->accumulator >= RV_SIM_STEP && n < RV_SIM_MAX_STEPS) {
        rv_sim_step(sim);
        sim->accumulator -= RV_SIM_STEP;
        n++;
    }
    if (n == RV_SIM_MAX_STEPS && sim->accumulator >= RV_SIM_STEP) sim->accumulator = 0.0; /* drop the backlog */
    return n;
}

/* the driver at sim->time, then the physics model's skeleton up to the physics seam */
static void pose_for_physics(RvSim *sim) {
    double t0 = pmx_fs_seconds();
    if (sim->driver) sim->driver(sim, sim->driver_user);
    rv_skel_begin(&sim->rig.models[sim->phys->model].skel);
    sim->pose_s += pmx_fs_seconds() - t0;
}

void rv_sim_step(RvSim *sim) {
    if (!sim->phys) {
        sim->time += RV_SIM_STEP;
        sim->steps++;
        return;
    }
    sim->steps++;
    sim->time = sim->time_origin + (double)(sim->steps - sim->steps_origin) * RV_SIM_STEP;
    pose_for_physics(sim);
    rv_physrig_step(sim->phys, &sim->rig, RV_SIM_STEP);
}

void rv_sim_set_physics(RvSim *sim, RvPhysRig *phys) {
    sim->phys = phys;
    sim->physics = phys ? rv_physrig_writeback : NULL;
    sim->physics_user = phys;
}

void rv_sim_set_time(RvSim *sim, double t) {
    sim->time = t;
    sim->time_origin = t;
    sim->steps_origin = sim->steps;
    sim->accumulator = 0.0;
}

void rv_sim_reset_physics(RvSim *sim) {
    if (!sim->phys) return;
    pose_for_physics(sim);
    rv_physrig_reset(sim->phys, &sim->rig);
}

long long rv_sim_run_until(RvSim *sim, double t) {
    long long target = (long long)floor((t - sim->time_origin) / RV_SIM_STEP + 1e-6), n = 0;
    while (sim->steps - sim->steps_origin < target) {
        rv_sim_step(sim);
        n++;
    }
    return n;
}

void rv_sim_write_poses(RvSim *sim) {
    int i;
    if (sim->driver) sim->driver(sim, sim->driver_user);
    rv_rig_evaluate(&sim->rig, sim->physics, sim->physics_user);
    for (i = 0; i < sim->scene->model_count && i < sim->rig.model_count; i++)
        rv_rig_skin(&sim->rig, i, sim->poses[i].positions, sim->poses[i].normals);
    sim->frames++;
}
