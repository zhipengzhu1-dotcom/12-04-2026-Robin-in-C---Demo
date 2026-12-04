/*
 * rv_posedump - evaluate a pose file on the compiled-in Robin models and dump the result
 * (headless: no window, no GL).
 *
 *   rv_posedump --model body|wings|microphone --pose FILE [--verts OUT.bin] [--bones OUT.txt]
 *               [--standalone] [--attach CHILD:BONE=PARENT:BONE]... [--no-physics] [--seconds T]
 *               [--quiet]
 *
 * Dump formats (robin_oracle\POSE_FORMAT.md):
 *   --verts: the model's deformed vertex positions after morphs and skinning, vertex order,
 *            3 little-endian float32 per vertex, no header.
 *   --bones: one line per bone, "index<TAB>name<TAB>x<TAB>y<TAB>z", world position of the bone's
 *            origin, %.9g, LF.
 *
 * By default the pose is evaluated on the scene as the viewer shows it: the pose file poses the
 * body (rv_rig.h: lines go to the body, or to the first model that has the name), the wings follow
 * the body through their shared bones, and the microphone stands free at rest (unless --attach
 * attaches one of its bones, e.g. --attach microphone:<bone>=body:<bone>). The chosen model is then
 * dumped. --standalone instead loads only the chosen model and applies the pose file to it alone,
 * by name, as if it were that model's own motion (names it lacks are skipped and counted).
 *
 * Physics (the body's rigid bodies and joints, rv_physrig.h) is on whenever the rig's main model
 * is the body (the scene, or --standalone --model body): every body is reset where the model
 * stores it relative to its bone in the posed skeleton, with zero velocity; with --seconds T the
 * simulation then runs T seconds (fixed 1/120 s steps) holding the pose; the simulated bodies are
 * written back into the bones before the dump. Right after the reset (T = 0) that gives the plain
 * pose again, up to rounding in the last bits. --no-physics evaluates the pose alone, exactly as
 * before physics existed.
 *
 * Exit code 0 on success, 1 on any error, 2 on bad arguments.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pmx_fs.h"
#include "robin_data.h"
#include "rv_physrig.h"
#include "rv_posefile.h"
#include "rv_rig.h"
#include "rv_scene.h"
#include "rv_sim.h"

static void usage(FILE *f) {
    fprintf(f, "usage: rv_posedump --model body|wings|microphone --pose FILE [--verts OUT.bin] [--bones OUT.txt]\n"
               "                   [--standalone] [--attach CHILD:BONE=PARENT:BONE]... [--no-physics] [--seconds T]\n"
               "                   [--quiet]\n");
}

static void put_f32le(unsigned char *p, float f) {
    unsigned int u;
    memcpy(&u, &f, 4);
    p[0] = (unsigned char)(u & 0xFF);
    p[1] = (unsigned char)((u >> 8) & 0xFF);
    p[2] = (unsigned char)((u >> 16) & 0xFF);
    p[3] = (unsigned char)((u >> 24) & 0xFF);
}

static int write_verts(const char *path, const float *pos, int n, PmxError *err) {
    size_t bytes = (size_t)n * 12, i;
    unsigned char *buf = (unsigned char *)malloc(bytes ? bytes : 1);
    int rc;
    if (!buf) {
        snprintf(err->message, sizeof err->message, "out of memory");
        return -1;
    }
    for (i = 0; i < (size_t)n * 3; i++) put_f32le(buf + 4 * i, pos[i]);
    rc = pmx_fs_make_parent_dirs(path, err);
    if (rc == 0) rc = pmx_fs_write_file(path, buf, bytes, err);
    free(buf);
    return rc;
}

static void report_ik(const RvRigModel *rm) {
    int i;
    for (i = 0; i < rm->skel.ik_count; i++) {
        const RvIkChain *c = &rm->skel.ik[i];
        printf("  IK %-14s %s: target %s, %s, distance target-goal %.3g\n", rm->model->bones[c->bone].name,
               rm->symbol, rm->model->bones[c->target].name, c->solved ? "solved" : "off", c->distance);
    }
}

static int dump_main(int argc, char **argv) {
    const char *model_name = NULL, *pose_path = NULL, *verts_path = NULL, *bones_path = NULL, *attach[16];
    int attach_count = 0, standalone = 0, quiet = 0, physics = 1, i, mi, unmatched = 0, body = -1;
    RvScene scene;
    RvRig rig;
    RvPoseFile pf;
    RvPhysRig pr;
    PmxError err;
    float *pos = NULL, *nrm = NULL;
    RvRigModel *rm;
    double t0, seconds = 0.0;
    long long steps = 0;
    memset(&pr, 0, sizeof pr);
    for (i = 1; i < argc; i++) {
        const char *a = argv[i], *v = i + 1 < argc ? argv[i + 1] : NULL;
        if (strcmp(a, "--help") == 0 || strcmp(a, "-h") == 0) {
            usage(stdout);
            return 0;
        } else if (strcmp(a, "--standalone") == 0) {
            standalone = 1;
        } else if (strcmp(a, "--quiet") == 0) {
            quiet = 1;
        } else if (strcmp(a, "--no-physics") == 0) {
            physics = 0;
        } else if (!v) {
            fprintf(stderr, "rv_posedump: %s needs a value\n", a);
            usage(stderr);
            return 2;
        } else if (strcmp(a, "--model") == 0) {
            model_name = v;
            i++;
        } else if (strcmp(a, "--pose") == 0) {
            pose_path = v;
            i++;
        } else if (strcmp(a, "--verts") == 0) {
            verts_path = v;
            i++;
        } else if (strcmp(a, "--bones") == 0) {
            bones_path = v;
            i++;
        } else if (strcmp(a, "--seconds") == 0) {
            char *end;
            seconds = strtod(v, &end);
            if (end == v || *end != '\0' || !(seconds >= 0.0 && seconds <= 3600.0)) {
                fprintf(stderr, "rv_posedump: --seconds wants 0..3600, got \"%s\"\n", v);
                return 2;
            }
            i++;
        } else if (strcmp(a, "--attach") == 0) {
            if (attach_count == 16) {
                fprintf(stderr, "rv_posedump: too many --attach\n");
                return 2;
            }
            attach[attach_count++] = v;
            i++;
        } else {
            fprintf(stderr, "rv_posedump: unknown option \"%s\"\n", a);
            usage(stderr);
            return 2;
        }
    }
    if (!model_name || !pose_path) {
        fprintf(stderr, "rv_posedump: --model and --pose are required\n");
        usage(stderr);
        return 2;
    }
    if (standalone && attach_count) {
        fprintf(stderr, "rv_posedump: --attach needs the scene (not --standalone)\n");
        return 2;
    }
    if (!physics && seconds > 0.0) {
        fprintf(stderr, "rv_posedump: --seconds needs physics (not --no-physics)\n");
        return 2;
    }
    t0 = pmx_fs_seconds();
    if (rv_scene_init(&scene, &robin_catalog, &err) != 0) {
        fprintf(stderr, "rv_posedump: %s\n", err.message);
        return 1;
    }
    if (standalone) {
        int k = -1;
        const PmxModel *one;
        for (i = 0; i < scene.model_count; i++) {
            const char *s = scene.models[i].symbol;
            if (strcmp(s, model_name) == 0 || (strncmp(s, "robin_", 6) == 0 && strcmp(s + 6, model_name) == 0)) k = i;
        }
        if (k < 0) {
            fprintf(stderr, "rv_posedump: no model \"%s\" (body, wings, microphone)\n", model_name);
            rv_scene_free(&scene);
            return 2;
        }
        one = scene.models[k].model;
        if (rv_rig_init(&rig, 1, &one, &scene.models[k].symbol, 0, &err) != 0) {
            fprintf(stderr, "rv_posedump: %s\n", err.message);
            rv_scene_free(&scene);
            return 1;
        }
        mi = 0;
        if (k == scene.body) body = 0;
    } else {
        if (rv_rig_init_scene(&rig, &scene, &err) != 0) {
            fprintf(stderr, "rv_posedump: %s\n", err.message);
            rv_scene_free(&scene);
            return 1;
        }
        mi = rv_rig_find_model(&rig, model_name);
        if (mi < 0) {
            fprintf(stderr, "rv_posedump: no model \"%s\" (body, wings, microphone)\n", model_name);
            rv_rig_free(&rig);
            rv_scene_free(&scene);
            return 2;
        }
        for (i = 0; i < attach_count; i++)
            if (rv_rig_attach_spec(&rig, attach[i], &err) != 0) {
                fprintf(stderr, "rv_posedump: %s\n", err.message);
                rv_rig_free(&rig);
                rv_scene_free(&scene);
                return 2;
            }
        body = rig.main_model;
    }
    if (body < 0) physics = 0; /* a standalone accessory: its own rigid bodies are not simulated */
    if (rv_posefile_load(pose_path, &pf, &err) != 0 ||
        rv_rig_apply_posefile(&rig, &pf, standalone ? 0 : -1, &unmatched, &err) != 0) {
        fprintf(stderr, "rv_posedump: %s: %s\n", pose_path, err.message);
        rv_posefile_free(&pf);
        rv_rig_free(&rig);
        rv_scene_free(&scene);
        return 1;
    }
    if (!physics) {
        rv_rig_evaluate(&rig, NULL, NULL);
    } else {
        RvPhysParams params;
        RvSkel *bs = &rig.models[body].skel;
        rv_phys_params_default(&params);
        if (rv_physrig_init(&pr, &rig, body, &params, &err) != 0) {
            fprintf(stderr, "rv_posedump: %s\n", err.message);
            rv_posefile_free(&pf);
            rv_rig_free(&rig);
            rv_scene_free(&scene);
            return 1;
        }
        /* reset in the posed skeleton, then hold the pose for --seconds, as rv_sim's steps do */
        rv_skel_begin(bs);
        rv_physrig_reset(&pr, &rig);
        steps = (long long)(seconds / RV_SIM_STEP + 1e-6);
        while (pr.steps < steps) {
            rv_skel_begin(bs);
            rv_physrig_step(&pr, &rig, RV_SIM_STEP);
        }
        rv_rig_evaluate(&rig, rv_physrig_writeback, &pr);
    }
    rm = &rig.models[mi];
    pos = (float *)malloc(sizeof(float) * 3 * (size_t)(rm->model->vertex_count + 1));
    nrm = (float *)malloc(sizeof(float) * 3 * (size_t)(rm->model->vertex_count + 1));
    if (!pos || !nrm) {
        fprintf(stderr, "rv_posedump: out of memory\n");
        free(pos);
        free(nrm);
        rv_posefile_free(&pf);
        rv_physrig_free(&pr);
        rv_rig_free(&rig);
        rv_scene_free(&scene);
        return 1;
    }
    rv_rig_skin(&rig, mi, pos, nrm);
    if ((verts_path && write_verts(verts_path, pos, rm->model->vertex_count, &err) != 0) ||
        (bones_path && rv_skel_write_bones(&rm->skel, bones_path, &err) != 0)) {
        fprintf(stderr, "rv_posedump: %s\n", err.message);
        free(pos);
        free(nrm);
        rv_posefile_free(&pf);
        rv_physrig_free(&pr);
        rv_rig_free(&rig);
        rv_scene_free(&scene);
        return 1;
    }
    if (!quiet) {
        printf("rv_posedump: %s (%s), %d vertices, %d bones, pose %s (%d entries) in %.1f ms\n", rm->symbol,
               standalone ? "standalone" : "scene", rm->model->vertex_count, rm->model->bone_count, pose_path, pf.count,
               (pmx_fs_seconds() - t0) * 1000.0);
        if (standalone && unmatched) printf("  %d pose entries name bones or morphs this model does not have (skipped)\n", unmatched);
        if (!standalone && mi != rig.main_model && rm->skel.attach_count)
            printf("  %d bones follow %s\n", rm->skel.attach_count, rig.models[rig.main_model].symbol);
        report_ik(rm);
        if (!standalone && mi != rig.main_model && rm->skel.attach_count) report_ik(&rig.models[rig.main_model]);
        if (physics)
            printf("  physics: %d rigid bodies, %d joints of %s, reset in the pose, then %lld steps of 1/120 s\n",
                   pr.body_count, pr.world.joint_count, rig.models[body].symbol, steps);
        if (verts_path) printf("  wrote %s\n", verts_path);
        if (bones_path) printf("  wrote %s\n", bones_path);
    }
    free(pos);
    free(nrm);
    rv_posefile_free(&pf);
    rv_physrig_free(&pr);
    rv_rig_free(&rig);
    rv_scene_free(&scene);
    return 0;
}

PMX_DEFINE_UTF8_MAIN(dump_main)
