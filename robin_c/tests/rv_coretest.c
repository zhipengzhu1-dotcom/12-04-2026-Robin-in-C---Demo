/*
 * rv_coretest - headless checks of the core library: math conventions, the scene built from the
 * catalog, camera presets, and the per-frame pose path with its fixed-timestep hook. Links no
 * window or GL library. Also prints facts about the data that matter for drawing.
 *
 *   rv_coretest            run the checks (exit 0 only if all pass)
 *   rv_coretest --facts    also print material and additional-UV statistics
 */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pmx_fs.h"
#include "robin_data.h"
#include "rv_camera.h"
#include "rv_math.h"
#include "rv_scene.h"
#include "rv_sim.h"

static int g_fail;

static void check(int ok, const char *fmt, ...) {
    char line[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    printf("%s  %s\n", ok ? "PASS" : "FAIL", line);
    if (!ok) g_fail++;
}

static int near_f(float a, float b, float tol) {
    return fabsf(a - b) <= tol;
}

static void test_math(void) {
    float view[16], proj[16], vp[16], p[4], q[3];
    const float eye[3] = {0.0f, 10.0f, -40.0f}, target[3] = {0.0f, 10.0f, 0.0f}, up[3] = {0.0f, 1.0f, 0.0f};
    const float right_pt[3] = {5.0f, 10.0f, 0.0f}, near_pt[3] = {0.0f, 10.0f, -39.0f}, far_pt[3] = {0.0f, 10.0f, 60.0f};
    rv_m4_look_at_lh(view, eye, target, up);
    rv_m4_transform_point(q, view, target);
    check(near_f(q[0], 0, 1e-5f) && near_f(q[1], 0, 1e-5f) && near_f(q[2], 40, 1e-4f),
          "look_at_lh: the target is straight ahead at +z (view %.3f %.3f %.3f)", q[0], q[1], q[2]);
    rv_m4_transform_point(q, view, right_pt);
    check(q[0] > 4.99f, "look_at_lh: a camera on the -Z side sees +X on the right (x = %.3f)", q[0]);
    rv_m4_perspective_lh(proj, (float)(30.0 * RV_PI / 180.0), 0.75f, 1.0f, 100.0f);
    rv_m4_mul(vp, proj, view);
    rv_m4_transform4(p, vp, near_pt, 1.0f);
    check(near_f(p[2] / p[3], -1.0f, 1e-4f), "perspective_lh: the near plane maps to NDC z -1 (%.5f)", p[2] / p[3]);
    rv_m4_transform4(p, vp, far_pt, 1.0f);
    check(near_f(p[2] / p[3], 1.0f, 1e-4f), "perspective_lh: the far plane maps to NDC z +1 (%.5f)", p[2] / p[3]);
    {
        /* winding: an MMD front face (clockwise as seen by a camera in front of it) must be
           clockwise in NDC too, which is what glFrontFace(GL_CW) expects */
        const float a[3] = {0, 0, 0}, b[3] = {0, 1, 0}, c[3] = {1, 0, 0}; /* clockwise seen from -Z */
        float pa[4], pb[4], pc[4], area;
        const float e2[3] = {0.0f, 0.5f, -10.0f}, t2[3] = {0.0f, 0.5f, 0.0f};
        rv_m4_look_at_lh(view, e2, t2, up);
        rv_m4_mul(vp, proj, view);
        rv_m4_transform4(pa, vp, a, 1.0f);
        rv_m4_transform4(pb, vp, b, 1.0f);
        rv_m4_transform4(pc, vp, c, 1.0f);
        area = (pb[0] / pb[3] - pa[0] / pa[3]) * (pc[1] / pc[3] - pa[1] / pa[3]) -
               (pc[0] / pc[3] - pa[0] / pa[3]) * (pb[1] / pb[3] - pa[1] / pa[3]);
        check(area < 0.0f, "a triangle clockwise as seen from the front is clockwise in NDC (signed area %.4f)", area);
    }
}

static void test_scene(const RvScene *s) {
    int i, body = s->body;
    const RvSceneModel *b = &s->models[body];
    check(s->model_count == 3, "scene holds 3 standalone models (got %d); the patch variant is skipped", s->model_count);
    check(strcmp(b->symbol, "robin_body") == 0 && body == s->model_count - 1,
          "the body (%s) is drawn last, after the accessories", b->symbol);
    for (i = 0; i < s->model_count; i++) {
        const RvSceneModel *m = &s->models[i];
        int t, ok = 1;
        for (t = 0; t < m->model->texture_count; t++)
            if (m->texture_ref[t] < 0) ok = 0;
        check(ok, "%s: all %ld texture slots resolve to compiled-in files; bounds x %.2f..%.2f y %.2f..%.2f z %.2f..%.2f",
              m->symbol, (long)m->model->texture_count, m->bbox_min[0], m->bbox_max[0], m->bbox_min[1], m->bbox_max[1],
              m->bbox_min[2], m->bbox_max[2]);
    }
    check(near_f(b->bbox_min[1], -0.1f, 0.2f) && near_f(b->bbox_max[1], 20.9f, 0.2f) && b->bbox_max[0] < 7.0f &&
              b->bbox_min[0] > -7.0f,
          "body is ~20.9 units tall with x within +-6.9");
    {
        int w = rv_scene_find_model(s, "robin_wings"), m = rv_scene_find_model(s, "robin_microphone");
        check(w >= 0 && s->models[w].bbox_max[0] > 14.0f && s->models[w].bbox_min[0] < -14.0f,
              "wings span x +-14.8");
        check(m >= 0 && s->models[m].bbox_min[0] < -8.0f && s->models[m].bbox_max[0] < -3.5f,
              "microphone stands at her right (-X) side");
    }
    check(s->have_head && s->have_eyes, "head and eye bones found: head at y %.2f, eyes at y %.2f", s->head[1], s->eyes[1]);
    {
        /* MMD convention: "left" bones are at +X for a model facing -Z */
        const PmxModel *m = b->model;
        int le = rv_find_bone(m, "\345\267\246\347\233\256"), re = rv_find_bone(m, "\345\217\263\347\233\256");
        check(le >= 0 && re >= 0 && m->bones[le].position[0] > 0.0f && m->bones[re].position[0] < 0.0f,
              "left-eye bone at +X (%.3f), right-eye bone at -X (%.3f): she faces -Z", le >= 0 ? m->bones[le].position[0] : 0.0f,
              re >= 0 ? m->bones[re].position[0] : 0.0f);
    }
}

static void test_cameras(const RvScene *s) {
    const char *names[] = {"front", "back", "side", "side_right", "three_quarter", "face", "front_wide", "back_wide"};
    int i;
    for (i = 0; i < 8; i++) {
        RvCamera cam;
        PmxError err;
        int rc = rv_camera_preset(s, names[i], 0.75f, &cam, &err);
        check(rc == 0, "preset %-13s eye %7.2f %7.2f %7.2f  target %6.2f %6.2f %6.2f", names[i], cam.eye[0], cam.eye[1],
              cam.eye[2], cam.target[0], cam.target[1], cam.target[2]);
    }
    {
        RvCamera f, b, sd;
        PmxError err;
        rv_camera_preset(s, "front", 0.75f, &f, &err);
        rv_camera_preset(s, "back", 0.75f, &b, &err);
        rv_camera_preset(s, "side", 0.75f, &sd, &err);
        check(f.eye[2] < -20.0f && b.eye[2] > 20.0f && sd.eye[0] > 20.0f,
              "front camera on the -Z side (she faces it), back on +Z, side on her left (+X)");
        check(rv_camera_preset(s, "nonsense", 1.0f, &f, &err) != 0 && strstr(err.message, "unknown camera preset"),
              "unknown preset refused: %s", err.message);
    }
    {
        RvOrbit o;
        RvCamera c, c2;
        PmxError err;
        rv_camera_preset(s, "three_quarter", 0.75f, &c, &err);
        rv_orbit_from_camera(&o, &c);
        rv_orbit_to_camera(&o, &c2);
        check(near_f(c.eye[0], c2.eye[0], 1e-3f) && near_f(c.eye[1], c2.eye[1], 1e-3f) && near_f(c.eye[2], c2.eye[2], 1e-3f),
              "orbit <-> camera round trip (yaw %.2f pitch %.2f distance %.2f)", o.yaw_deg, o.pitch_deg, o.distance);
    }
}

static void test_sim(const RvScene *s) {
    RvSim sim;
    PmxError err;
    int i, steps, ok = 1;
    if (rv_sim_init(&sim, s, &err) != 0) {
        check(0, "rv_sim_init: %s", err.message);
        return;
    }
    steps = rv_sim_advance(&sim, 0.05); /* 6 steps of 1/120 s, remainder carried */
    check(steps == 6 && sim.steps == 6, "rv_sim_advance(0.05 s) ran %d fixed steps of 1/120 s", steps);
    steps = rv_sim_advance(&sim, 10.0);
    check(steps == RV_SIM_MAX_STEPS, "a long stall runs at most %d steps (ran %d)", RV_SIM_MAX_STEPS, steps);
    rv_sim_write_poses(&sim);
    for (i = 0; i < s->model_count; i++) {
        const PmxModel *m = s->models[i].model;
        int v;
        for (v = 0; v < m->vertex_count; v++)
            if (memcmp(sim.poses[i].positions + 3 * (size_t)v, m->vertices[v].position, 12) != 0 ||
                memcmp(sim.poses[i].normals + 3 * (size_t)v, m->vertices[v].normal, 12) != 0)
                ok = 0;
    }
    check(ok, "rv_sim_write_poses fills every model's CPU arrays with the rest pose");
    rv_sim_free(&sim);
}

/* Facts about the data that bear on drawing. */
static void print_facts(const RvScene *s) {
    const PmxModel *m = s->models[s->body].model;
    int i, k;
    for (k = 0; k < s->model_count; k++) {
        const PmxModel *mk = s->models[k].model;
        int first = 0;
        printf("\n%s materials (index range, texture/sphere/toon slots, toon \"s\" = MMD's shared toonNN.bmp, flags):\n",
               s->models[k].symbol);
        for (i = 0; i < mk->material_count; i++) {
            const PmxMaterial *mat = &mk->materials[i];
            printf("  %2d %-14s first %6d count %6ld tex %2ld sphere %2ld mode %d toon %s%2ld flags 0x%02x alpha %.3f edge %.2f\n",
                   i, mat->name, first, (long)mat->index_count, (long)mat->texture, (long)mat->sphere_texture,
                   mat->sphere_mode, mat->toon_shared ? "s" : " ", (long)mat->toon, mat->flags, mat->diffuse[3],
                   mat->edge_size);
            first += mat->index_count;
        }
    }
    /* do overlay materials reuse their base material's vertices? */
    {
        const int pairs[3][2] = {{3, 4}, {26, 27}, {2, 22}};
        for (k = 0; k < 3; k++) {
            int a = pairs[k][0], b = pairs[k][1], fa = 0, fb = 0, j, same_idx = 1, same_pos = 1;
            for (j = 0; j < a; j++) fa += m->materials[j].index_count;
            for (j = 0; j < b; j++) fb += m->materials[j].index_count;
            if (m->materials[a].index_count != m->materials[b].index_count) {
                printf("  materials %d and %d draw different index counts\n", a, b);
                continue;
            }
            for (j = 0; j < m->materials[a].index_count; j++) {
                int ia = m->indices[fa + j], ib = m->indices[fb + j];
                if (ia != ib) same_idx = 0;
                if (memcmp(m->vertices[ia].position, m->vertices[ib].position, 12) != 0) same_pos = 0;
            }
            printf("  materials %d and %d: %s indices, %s positions\n", a, b, same_idx ? "identical" : "different",
                   same_pos ? "identical" : "different");
        }
    }
    /* additional UV sets */
    for (k = 0; k < s->model_count; k++) {
        const PmxModel *mm = s->models[k].model;
        int set;
        for (set = 0; set < mm->header.additional_uv_count; set++) {
            float lo[4] = {1e30f, 1e30f, 1e30f, 1e30f}, hi[4] = {-1e30f, -1e30f, -1e30f, -1e30f};
            int v, c, uv_equal = 0;
            for (v = 0; v < mm->vertex_count; v++) {
                const float *a = mm->vertices[v].additional_uv[set];
                for (c = 0; c < 4; c++) {
                    if (a[c] < lo[c]) lo[c] = a[c];
                    if (a[c] > hi[c]) hi[c] = a[c];
                }
                if (a[0] == mm->vertices[v].uv[0] && a[1] == mm->vertices[v].uv[1]) uv_equal++;
            }
            printf("  %s additional UV %d: x %.4g..%.4g y %.4g..%.4g z %.4g..%.4g w %.4g..%.4g; xy equals the main UV on %d of %d vertices\n",
                   s->models[k].symbol, set + 1, lo[0], hi[0], lo[1], hi[1], lo[2], hi[2], lo[3], hi[3], uv_equal,
                   mm->vertex_count);
        }
    }
}

static int coretest_main(int argc, char **argv) {
    RvScene scene;
    PmxError err;
    test_math();
    if (rv_scene_init(&scene, &robin_catalog, &err) != 0) {
        check(0, "rv_scene_init: %s", err.message);
        return 1;
    }
    test_scene(&scene);
    test_cameras(&scene);
    test_sim(&scene);
    if (argc > 1 && strcmp(argv[1], "--facts") == 0) print_facts(&scene);
    rv_scene_free(&scene);
    printf("%s\n", g_fail ? "coretest: FAILED" : "coretest: all passed");
    return g_fail ? 1 : 0;
}

PMX_DEFINE_UTF8_MAIN(coretest_main)
