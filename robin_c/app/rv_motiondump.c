/*
 * rv_motiondump - run a motion file (robin_oracle\MOTION_FORMAT.md) with physics on the
 * compiled-in Robin body and dump the bones at every sample frame (headless: no window, no GL).
 *
 *   rv_motiondump --motion FILE --out-dir DIR [--model body|wings|microphone] [--no-physics]
 *                 [--quiet]
 *
 * Writes DIR\<motion name>.f<frame, 4 digits>.bones.txt for every "sample" line: one line per bone
 * of the chosen model in PMX order, "index<TAB>name<TAB>x<TAB>y<TAB>z", the world position of the
 * bone's origin at time frame / 30 (%.9g, LF), the format of rv_posedump --bones.
 *
 * The scene is the body, plus the chosen model when it is wings or microphone (wings follow the
 * body through their shared bones; the microphone stands free). Physics is the body's rigid bodies
 * and joints only (rv_physrig.h): at frame 0 every body is reset where the model stores it
 * relative to its bone in the frame-0 pose, with zero velocity; then the simulation runs forward
 * in fixed steps of 1/120 s (4 per motion frame; 10 solver iterations; see README.md), the motion
 * posing the skeleton at each step's time, and the simulated bodies are written back into the
 * bones before each dump. The motion is evaluated at any time, not only at whole frames.
 *
 * --no-physics: the same dumps with no simulation; physics bones follow their parents rigidly.
 *
 * Exit code 0 on success, 1 on any error, 2 on bad arguments.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pmx_fs.h"
#include "robin_data.h"
#include "rv_motion.h"
#include "rv_physrig.h"
#include "rv_scene.h"
#include "rv_sim.h"

static void usage(FILE *f) {
    fprintf(f, "usage: rv_motiondump --motion FILE --out-dir DIR [--model body|wings|microphone] [--no-physics]\n"
               "                     [--quiet]\n");
}

static int cmp_int(const void *a, const void *b) {
    int x = *(const int *)a, y = *(const int *)b;
    return x < y ? -1 : x > y;
}

static int motiondump_main(int argc, char **argv) {
    const char *motion_path = NULL, *out_dir = NULL, *model_name = "body";
    int physics = 1, quiet = 0, i, mi, n_samples = 0, *samples = NULL, rc = 1;
    char names[64];
    RvScene scene;
    RvSim sim;
    RvMotion mo;
    RvPhysRig pr;
    RvPhysParams params;
    PmxError err;
    double t0;
    memset(&scene, 0, sizeof scene);
    memset(&sim, 0, sizeof sim);
    memset(&mo, 0, sizeof mo);
    memset(&pr, 0, sizeof pr);
    for (i = 1; i < argc; i++) {
        const char *a = argv[i], *v = i + 1 < argc ? argv[i + 1] : NULL;
        if (strcmp(a, "--help") == 0 || strcmp(a, "-h") == 0) {
            usage(stdout);
            return 0;
        } else if (strcmp(a, "--no-physics") == 0) {
            physics = 0;
        } else if (strcmp(a, "--quiet") == 0) {
            quiet = 1;
        } else if (!v) {
            fprintf(stderr, "rv_motiondump: %s needs a value\n", a);
            usage(stderr);
            return 2;
        } else if (strcmp(a, "--motion") == 0) {
            motion_path = v;
            i++;
        } else if (strcmp(a, "--out-dir") == 0) {
            out_dir = v;
            i++;
        } else if (strcmp(a, "--model") == 0) {
            model_name = v;
            i++;
        } else {
            fprintf(stderr, "rv_motiondump: unknown option \"%s\"\n", a);
            usage(stderr);
            return 2;
        }
    }
    if (!motion_path || !out_dir) {
        fprintf(stderr, "rv_motiondump: --motion and --out-dir are required\n");
        usage(stderr);
        return 2;
    }
    if (strcmp(model_name, "body") == 0 || strcmp(model_name, "robin_body") == 0)
        snprintf(names, sizeof names, "body");
    else if (strcmp(model_name, "wings") == 0 || strcmp(model_name, "robin_wings") == 0)
        snprintf(names, sizeof names, "body,wings");
    else if (strcmp(model_name, "microphone") == 0 || strcmp(model_name, "robin_microphone") == 0)
        snprintf(names, sizeof names, "body,microphone");
    else {
        fprintf(stderr, "rv_motiondump: no model \"%s\" (body, wings, microphone)\n", model_name);
        return 2;
    }
    t0 = pmx_fs_seconds();
    if (rv_scene_init_models(&scene, &robin_catalog, names, &err) != 0 || rv_sim_init(&sim, &scene, &err) != 0) {
        fprintf(stderr, "rv_motiondump: %s\n", err.message);
        goto done;
    }
    if (rv_motion_load(motion_path, &mo, &err) != 0 || rv_motion_bind(&mo, &sim.rig, &err) != 0) {
        fprintf(stderr, "rv_motiondump: %s\n", err.message);
        goto done;
    }
    if (mo.sample_count == 0) {
        fprintf(stderr, "rv_motiondump: %s has no sample line\n", motion_path);
        goto done;
    }
    mi = rv_rig_find_model(&sim.rig, model_name);
    if (mi < 0) {
        fprintf(stderr, "rv_motiondump: no model \"%s\" in the scene\n", model_name);
        goto done;
    }
    /* the sample frames in increasing order, each once (the simulation only runs forward) */
    samples = (int *)malloc(sizeof(int) * (size_t)mo.sample_count);
    if (!samples) {
        fprintf(stderr, "rv_motiondump: out of memory\n");
        goto done;
    }
    memcpy(samples, mo.samples, sizeof(int) * (size_t)mo.sample_count);
    qsort(samples, (size_t)mo.sample_count, sizeof(int), cmp_int);
    for (i = 0; i < mo.sample_count; i++)
        if (i == 0 || samples[i] != samples[n_samples - 1]) samples[n_samples++] = samples[i];
    if (physics) {
        rv_phys_params_default(&params);
        if (rv_physrig_init(&pr, &sim.rig, sim.rig.main_model, &params, &err) != 0) {
            fprintf(stderr, "rv_motiondump: %s\n", err.message);
            goto done;
        }
        rv_sim_set_physics(&sim, &pr);
    }
    sim.driver = rv_motion_drive;
    sim.driver_user = &mo;
    rv_sim_set_time(&sim, 0.0);
    rv_sim_reset_physics(&sim);
    for (i = 0; i < n_samples; i++) {
        char path[1200];
        double t = samples[i] / RV_MOTION_FPS;
        if (physics)
            rv_sim_run_until(&sim, t); /* 4 steps per frame: the clock lands on frame / 30 */
        else
            sim.time = t;
        rv_motion_apply(&mo, &sim.rig, sim.time);
        rv_rig_evaluate(&sim.rig, sim.physics, sim.physics_user);
        snprintf(path, sizeof path, "%s/%s.f%04d.bones.txt", out_dir, mo.name, samples[i]);
        if (rv_skel_write_bones(&sim.rig.models[mi].skel, path, &err) != 0) {
            fprintf(stderr, "rv_motiondump: %s\n", err.message);
            goto done;
        }
    }
    if (!quiet) {
        printf("rv_motiondump: %s, %s (%d bones), %d sample frames (%d to %d) into %s in %.0f ms\n", mo.name,
               sim.rig.models[mi].symbol, sim.rig.models[mi].model->bone_count, n_samples, samples[0],
               samples[n_samples - 1], out_dir, (pmx_fs_seconds() - t0) * 1000.0);
        if (physics)
            printf("  physics: body only, %d rigid bodies, %d joints; %lld steps of 1/120 s; per step %.3f ms "
                   "(collision %.3f, solve %.3f, posing %.3f)\n",
                   pr.body_count, pr.world.joint_count, (long long)pr.steps,
                   pr.steps ? (pr.world.stats.collide_s + pr.world.stats.solve_s + sim.pose_s) * 1000.0 / (double)pr.steps : 0.0,
                   pr.steps ? pr.world.stats.collide_s * 1000.0 / (double)pr.steps : 0.0,
                   pr.steps ? pr.world.stats.solve_s * 1000.0 / (double)pr.steps : 0.0,
                   pr.steps ? sim.pose_s * 1000.0 / (double)pr.steps : 0.0);
        else
            printf("  no physics: physics bones follow their parents rigidly\n");
    }
    rc = 0;
done:
    free(samples);
    rv_motion_free(&mo);
    if (physics) rv_physrig_free(&pr);
    rv_sim_free(&sim);
    rv_scene_free(&scene);
    return rc;
}

PMX_DEFINE_UTF8_MAIN(motiondump_main)
