/*
 * rv_alivedump - run Robin alive (rv_alive.h) headless on the compiled-in body with physics and
 * write one CSV row per fixed step (1/120 s) of measurements (rv_alive_measure.h); print the
 * run's statistics.
 *
 *   rv_alivedump --seconds T --seed S --out FILE.csv [--look X,Y,Z]
 *                [--act NAME@T]... [--director 0|1] [--no-physics] [--quiet]
 *                [--contact-every S] [--verts-dir DIR --verts-every S]
 *
 * --look: the point she looks at (default 0,10.393,-44.867: the eye of the viewer's front camera,
 * where the window starts). --act schedules an action (repeatable) and turns the director off
 * unless --director 1; without --act the director picks actions every few seconds, as in the
 * window. The run starts as the viewer's does: hair and skirt settle for a few seconds of
 * simulated time while she eases from the stored pose into her stance (rv_alive_preroll), then the
 * clock starts at 0. The same seed and options give a byte-identical file.
 *
 * --contact-every: how often (s, default 0.05; 0 off) to skin the mesh and measure how far her
 * hands sink into the rest of her (rv_contact.h); the figures per action are printed at the end.
 * --verts-dir with --verts-every: also write the skinned body vertices every S seconds, one file
 * per sample, DIR/v<time in ms, 6 digits>.verts.bin, float32 little-endian xyz per vertex in PMX
 * vertex order (the format of rv_posedump --verts). Neither changes the CSV.
 *
 * Exit code 0 on success, 1 on any error, 2 on bad arguments.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pmx_fs.h"
#include "robin_data.h"
#include "rv_alive.h"
#include "rv_alive_measure.h"
#include "rv_physrig.h"
#include "rv_rigmod.h"
#include "rv_scene.h"
#include "rv_sim.h"

static void usage(FILE *f) {
    fprintf(f, "usage: rv_alivedump --seconds T --seed S --out FILE.csv [--look X,Y,Z]\n"
               "                    [--act NAME@T]... [--director 0|1] [--no-physics] [--quiet]\n"
               "                    [--contact-every S] [--verts-dir DIR --verts-every S] [--hold-hands L[,R]]\n"
               "                    [--authored-rig] [--keep-out 0|1] [--contact-log FILE.csv]\n"
               "  --authored-rig: the physics rig exactly as the model has it (default: the arms push hair and\n"
               "  cloth aside and the ribbon hangs as cloth; see rv_rigmod.h)\n"
               "actions: %s\n",
            rv_alive_act_list());
}

static int parse3(const char *s, double out[3]) {
    char *end;
    int i;
    for (i = 0; i < 3; i++) {
        out[i] = strtod(s, &end);
        if (end == s) return -1;
        s = end;
        if (i < 2) {
            if (*s != ',') return -1;
            s++;
        }
    }
    return *s ? -1 : 0;
}

static void put_f32le(unsigned char *p, float f) {
    unsigned int u;
    memcpy(&u, &f, 4);
    p[0] = (unsigned char)(u & 0xFF);
    p[1] = (unsigned char)((u >> 8) & 0xFF);
    p[2] = (unsigned char)((u >> 16) & 0xFF);
    p[3] = (unsigned char)((u >> 24) & 0xFF);
}

static int write_verts(const char *dir, long long ms, const float *pos, int n, PmxError *err) {
    char path[1024];
    size_t bytes = (size_t)n * 12, i;
    unsigned char *buf = (unsigned char *)malloc(bytes ? bytes : 1);
    int rc;
    if (!buf) {
        snprintf(err->message, sizeof err->message, "out of memory");
        return -1;
    }
    snprintf(path, sizeof path, "%s/v%06lld.verts.bin", dir, ms);
    for (i = 0; i < (size_t)n * 3; i++) put_f32le(buf + 4 * i, pos[i]);
    rc = pmx_fs_make_parent_dirs(path, err);
    if (rc == 0) rc = pmx_fs_write_file(path, buf, bytes, err);
    free(buf);
    return rc;
}

/* "LEFT,RIGHT" or "BOTH" hand-pose names -> rv_alive_hold_hands; 0, or -1 if a name is unknown */
static int hold_hands_spec(RvAlive *a, const char *spec) {
    char l[64], r[64];
    const char *comma = strchr(spec, ',');
    size_t n = comma ? (size_t)(comma - spec) : strlen(spec);
    int li, ri;
    if (n >= sizeof l || (comma && strlen(comma + 1) >= sizeof r)) return -1;
    memcpy(l, spec, n);
    l[n] = '\0';
    strcpy(r, comma ? comma + 1 : l);
    li = rv_alive_hand_pose_find(l);
    ri = rv_alive_hand_pose_find(r);
    if (li < 0 || ri < 0) return -1;
    rv_alive_hold_hands(a, li, ri);
    return 0;
}

static int alivedump_main(int argc, char **argv) {
    const char *out_path = NULL, *acts[64], *verts_dir = NULL, *hold = NULL, *contact_log = NULL;
    FILE *clog = NULL;
    double seconds = -1.0, look[3] = {0.0, 10.393, -44.867}, t0, t_run, contact_every = 0.05, verts_every = 0.0;
    long long contact_k = 0, verts_k = 0;
    RvContact contact;
    int have_contact = 0, keep_out = -1, rigmods = RV_RIGMOD_ALL;
    unsigned long long seed = 0;
    int have_seed = 0, physics = 1, quiet = 0, director = -1, n_acts = 0, i, rc = 1;
    long long k, n;
    RvScene scene;
    RvSim sim;
    RvPhysRig pr;
    RvPhysParams params;
    PmxError err;
    RvAlive *a = NULL;
    RvAliveMeasure *m = NULL;
    RvAliveFrame fr;
    RvAliveStats st;
    char *csv = NULL, line[RV_ALIVE_CSV_MAX];
    size_t csv_n = 0, csv_cap = 0;
    int len;
    memset(&scene, 0, sizeof scene);
    memset(&sim, 0, sizeof sim);
    memset(&pr, 0, sizeof pr);
    memset(&err, 0, sizeof err);
    for (i = 1; i < argc; i++) {
        const char *o = argv[i], *v = i + 1 < argc ? argv[i + 1] : NULL;
        char *end;
        if (strcmp(o, "--help") == 0 || strcmp(o, "-h") == 0) {
            usage(stdout);
            return 0;
        } else if (strcmp(o, "--no-physics") == 0) {
            physics = 0;
        } else if (strcmp(o, "--authored-rig") == 0) {
            rigmods = 0;
        } else if (strcmp(o, "--quiet") == 0) {
            quiet = 1;
        } else if (!v) {
            fprintf(stderr, "rv_alivedump: %s needs a value\n", o);
            usage(stderr);
            return 2;
        } else if (strcmp(o, "--seconds") == 0) {
            seconds = strtod(v, &end);
            if (end == v || *end || seconds <= 0.0) {
                fprintf(stderr, "rv_alivedump: --seconds wants a positive number, got \"%s\"\n", v);
                return 2;
            }
            i++;
        } else if (strcmp(o, "--seed") == 0) {
            seed = strtoull(v, &end, 10);
            if (end == v || *end) {
                fprintf(stderr, "rv_alivedump: --seed wants a whole number, got \"%s\"\n", v);
                return 2;
            }
            have_seed = 1;
            i++;
        } else if (strcmp(o, "--out") == 0) {
            out_path = v;
            i++;
        } else if (strcmp(o, "--look") == 0) {
            if (parse3(v, look) != 0) {
                fprintf(stderr, "rv_alivedump: --look wants X,Y,Z, got \"%s\"\n", v);
                return 2;
            }
            i++;
        } else if (strcmp(o, "--act") == 0) {
            if (n_acts >= 64) {
                fprintf(stderr, "rv_alivedump: too many --act options\n");
                return 2;
            }
            acts[n_acts++] = v;
            i++;
        } else if (strcmp(o, "--contact-every") == 0 || strcmp(o, "--verts-every") == 0) {
            double e = strtod(v, &end);
            if (end == v || *end || e < 0.0) {
                fprintf(stderr, "rv_alivedump: %s wants seconds >= 0, got \"%s\"\n", o, v);
                return 2;
            }
            if (o[2] == 'c')
                contact_every = e;
            else
                verts_every = e;
            i++;
        } else if (strcmp(o, "--keep-out") == 0) {
            keep_out = atoi(v) ? 1 : 0;
            i++;
        } else if (strcmp(o, "--hold-hands") == 0) {
            hold = v;
            i++;
        } else if (strcmp(o, "--verts-dir") == 0) {
            verts_dir = v;
            i++;
        } else if (strcmp(o, "--contact-log") == 0) {
            contact_log = v;
            i++;
        } else if (strcmp(o, "--director") == 0) {
            director = atoi(v) ? 1 : 0;
            i++;
        } else {
            fprintf(stderr, "rv_alivedump: unknown option \"%s\"\n", o);
            usage(stderr);
            return 2;
        }
    }
    if ((verts_dir != NULL) != (verts_every > 0.0)) {
        fprintf(stderr, "rv_alivedump: --verts-dir and --verts-every go together\n");
        return 2;
    }
    if (seconds <= 0.0 || !have_seed || !out_path) {
        fprintf(stderr, "rv_alivedump: --seconds, --seed and --out are required\n");
        usage(stderr);
        return 2;
    }
    t0 = pmx_fs_seconds();
    a = (RvAlive *)calloc(1, sizeof *a);
    m = (RvAliveMeasure *)calloc(1, sizeof *m);
    if (!a || !m) {
        fprintf(stderr, "rv_alivedump: out of memory\n");
        goto done;
    }
    if (rv_scene_init_models(&scene, &robin_catalog, "body", &err) != 0 || rv_sim_init(&sim, &scene, &err) != 0 ||
        rv_alive_init(a, &sim.rig, NULL, (uint64_t)seed, &err) != 0 || rv_alive_measure_init(m, &sim.rig, &err) != 0) {
        fprintf(stderr, "rv_alivedump: %s\n", err.message);
        goto done;
    }
    for (i = 0; i < n_acts; i++)
        if (rv_alive_schedule_spec(a, acts[i], &err) != 0) {
            fprintf(stderr, "rv_alivedump: %s\n", err.message);
            goto done;
        }
    if (contact_log) {
        clog = fopen(contact_log, "wb");
        if (!clog) {
            fprintf(stderr, "rv_alivedump: cannot write %s\n", contact_log);
            goto done;
        }
        fprintf(clog, "time,action,L_solid,L_solid_bone,L_soft,L_soft_bone,L_nearest,L_pose,R_solid,R_solid_bone,R_soft,R_soft_bone,R_nearest,R_pose\n");
    }
    if (contact_every > 0.0) {
        if (rv_contact_init(&contact, sim.rig.models[sim.rig.main_model].model, &err) != 0) {
            fprintf(stderr, "rv_alivedump: %s\n", err.message);
            goto done;
        }
        have_contact = 1;
        contact_k = (long long)(contact_every / RV_SIM_STEP + 0.5);
        if (contact_k < 1) contact_k = 1;
    }
    if (verts_every > 0.0) {
        verts_k = (long long)(verts_every / RV_SIM_STEP + 0.5);
        if (verts_k < 1) verts_k = 1;
    }
    rv_alive_set_director(a, director >= 0 ? director : n_acts == 0);
    if (keep_out >= 0) a->p.hands_keep_out = keep_out;
    if (hold && hold_hands_spec(a, hold) != 0) {
        fprintf(stderr, "rv_alivedump: --hold-hands: unknown hand pose in \"%s\"\n", hold);
        goto done;
    }
    rv_alive_set_look(a, look);
    sim.driver = rv_alive_drive;
    sim.driver_user = a;
    if (physics) {
        rv_phys_params_default(&params);
        rv_rigmod_params(&params, rigmods);
        if (rv_physrig_init(&pr, &sim.rig, sim.rig.main_model, &params, &err) != 0) {
            fprintf(stderr, "rv_alivedump: %s\n", err.message);
            goto done;
        }
        rv_rigmod_apply(&pr, rigmods);
        rv_sim_set_physics(&sim, &pr);
    }
    rv_alive_preroll(a, &sim, 0.0);
    n = (long long)(seconds / RV_SIM_STEP + 1e-6);
    csv_cap = (size_t)(n + 2) * 900;
    csv = (char *)malloc(csv_cap);
    if (!csv) {
        fprintf(stderr, "rv_alivedump: out of memory\n");
        goto done;
    }
    len = rv_alive_csv_header(line, (int)sizeof line);
    memcpy(csv, line, (size_t)len);
    csv_n = (size_t)len;
    rv_alive_stats_init(&st, RV_SIM_STEP);
    a->step_s = 0.0;
    a->steps_timed = 0;
    t_run = pmx_fs_seconds();
    for (k = 0; k <= n; k++) {
        if (k > 0) rv_sim_step(&sim);
        if (!physics || k == 0) { /* pose the skeleton at this step's time (rv_sim_step does it with physics) */
            rv_alive_drive(&sim, a);
            rv_skel_begin(&sim.rig.models[sim.rig.main_model].skel);
        }
        rv_alive_measure_frame(m, a, &sim.rig, physics ? &pr : NULL, &fr);
        len = rv_alive_csv_row(line, (int)sizeof line, &fr);
        if (len < 0) {
            fprintf(stderr, "rv_alivedump: CSV row too long\n");
            goto done;
        }
        if (csv_n + (size_t)len > csv_cap) {
            char *g = (char *)realloc(csv, csv_cap * 2);
            if (!g) {
                fprintf(stderr, "rv_alivedump: out of memory\n");
                goto done;
            }
            csv = g;
            csv_cap *= 2;
        }
        memcpy(csv + csv_n, line, (size_t)len);
        csv_n += (size_t)len;
        rv_alive_stats_add(&st, &fr);
        if ((contact_k && k % contact_k == 0) || (verts_k && k % verts_k == 0)) {
            /* the posed, simulated, skinned mesh at this step (the physics state is not touched) */
            const float *pos = sim.poses[sim.rig.main_model].positions;
            rv_sim_write_poses(&sim);
            if (contact_k && k % contact_k == 0) {
                RvContactFrame cf;
                rv_contact_measure(&contact, pos, &cf);
                rv_alive_stats_contact(&st, fr.action, fr.t, &cf);
                if (clog) {
                    const PmxModel *pmc = sim.rig.models[sim.rig.main_model].model;
                    int hs;
                    fprintf(clog, "%.3f,%s", fr.t, rv_alive_act_name(fr.action));
                    for (hs = 0; hs < 2; hs++)
                        fprintf(clog, ",%.4f,%s,%.4f,%s,%.4f,%s", cf.depth[hs][0], cf.bone[hs][0] >= 0 ? pmc->bones[cf.bone[hs][0]].name : "-",
                                cf.depth[hs][1], cf.bone[hs][1] >= 0 ? pmc->bones[cf.bone[hs][1]].name : "-", cf.nearest[hs],
                                rv_alive_hand_pose_name(a->ctl.arm[hs].pose));
                    fprintf(clog, "\n");
                }
            }
            if (verts_k && k % verts_k == 0 &&
                write_verts(verts_dir, (long long)(fr.t * 1000.0 + 0.5), pos, sim.rig.models[sim.rig.main_model].model->vertex_count,
                            &err) != 0) {
                fprintf(stderr, "rv_alivedump: %s\n", err.message);
                goto done;
            }
        }
    }
    t_run = pmx_fs_seconds() - t_run;
    if (pmx_fs_write_file(out_path, csv, csv_n, &err) != 0) {
        fprintf(stderr, "rv_alivedump: %s\n", err.message);
        goto done;
    }
    if (!quiet) {
        printf("rv_alivedump: seed %llu, %lld rows (%.3f s at 1/120 s) into %s in %.2f s; look %.3f,%.3f,%.3f; director %s\n", seed,
               n + 1, (double)n * RV_SIM_STEP, out_path, pmx_fs_seconds() - t0, look[0], look[1], look[2],
               a->act.director ? "on" : "off");
        rv_alive_stats_print(&st, stdout);
        rv_alive_stats_print_contact(&st, sim.rig.models[sim.rig.main_model].model, stdout);
        printf("time per step: motion %.4f ms", a->steps_timed ? a->step_s * 1000.0 / (double)a->steps_timed : 0.0);
        if (physics && pr.steps)
            printf(", physics %.3f ms (collision %.3f, solve %.3f), whole loop incl. measuring and CSV %.3f ms",
                   (pr.world.stats.collide_s + pr.world.stats.solve_s) * 1000.0 / (double)pr.steps,
                   pr.world.stats.collide_s * 1000.0 / (double)pr.steps, pr.world.stats.solve_s * 1000.0 / (double)pr.steps,
                   t_run * 1000.0 / (double)(n + 1));
        printf("\n");
    }
    rc = 0;
done:
    if (clog) fclose(clog);
    free(csv);
    if (have_contact) rv_contact_free(&contact);
    if (physics) rv_physrig_free(&pr);
    rv_sim_free(&sim);
    rv_scene_free(&scene);
    free(a);
    free(m);
    return rc;
}

PMX_DEFINE_UTF8_MAIN(alivedump_main)
