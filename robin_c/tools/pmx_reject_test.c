/*
 * pmx_reject_test - tests for what the four real model files cannot exercise.
 *
 *   pmx_reject_test [--folders DIR]
 *
 * 1. Round trip of a small synthetic model that uses features absent from the real files:
 *    index sizes 1, 2 and 4, 0 and 4 additional UV sets, a shared toon, bones with an external
 *    parent, inherited translation and a fixed axis, an IK link with limits, a display frame
 *    with a morph item. write -> read -> write must give the same bytes and the same fields.
 * 2. Refusals: the reader is given bytes and the writer structs with one unsupported or
 *    malformed feature each (PMX 2.1, UTF-8 text, SDEF, QDEF, bone morph, joint type 1,
 *    soft-body bytes after the joints, truncation, lone surrogate, out-of-range index, ...).
 *    Each must fail with a message naming the problem.
 * 3. With --folders DIR: writes small model folders that pmxgen must refuse (a NaN float, an
 *    infinite float, an SDEF vertex, a file that is neither PMX nor PNG/BMP). build.bat runs
 *    pmxgen on each and checks that it fails.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pmx.h"
#include "pmx_fs.h"

static int g_pass, g_fail;

static void report(int ok, const char *name, const char *detail) {
    printf("%s  %-44s %s\n", ok ? "PASS" : "FAIL", name, detail);
    if (ok) g_pass++;
    else g_fail++;
}

/* ---------------------------------------------------------------- the synthetic model */

static PmxVertex g_vertices[3];
static int32_t g_indices[3] = {0, 1, 2};
static const char *g_textures[2] = {"tex/a.png", "tex/toon.bmp"};
static PmxMaterial g_materials[2];
static PmxIkLink g_links[2];
static PmxBone g_bones[3];
static PmxVertexMorphOffset g_offsets[2];
static PmxMorph g_morphs[1];
static PmxDisplayItem g_items[2];
static PmxDisplayFrame g_frames[1];
static PmxRigidBody g_rigid[2];
static PmxJoint g_joints[1];

static void fill_floats(float *f, int n, float base) {
    int i;
    for (i = 0; i < n; i++) f[i] = base + 0.125f * (float)i;
}

static PmxModel make_model(int index_size, int add_uv) {
    PmxModel m;
    int i;
    memset(&m, 0, sizeof m);
    m.header.version = 2.0f;
    m.header.text_encoding = PMX_TEXT_UTF16LE;
    m.header.additional_uv_count = (uint8_t)add_uv;
    m.header.vertex_index_size = (uint8_t)index_size;
    m.header.texture_index_size = (uint8_t)index_size;
    m.header.material_index_size = (uint8_t)index_size;
    m.header.bone_index_size = (uint8_t)index_size;
    m.header.morph_index_size = (uint8_t)index_size;
    m.header.rigid_body_index_size = (uint8_t)index_size;
    m.header.name = "n";
    m.header.name_en = "n";
    m.header.comment = "c";
    m.header.comment_en = "c";

    memset(g_vertices, 0, sizeof g_vertices);
    for (i = 0; i < 3; i++) {
        PmxVertex *v = &g_vertices[i];
        int k;
        fill_floats(v->position, 3, (float)i);
        fill_floats(v->normal, 3, -1.0f);
        fill_floats(v->uv, 2, 0.25f);
        for (k = 0; k < add_uv; k++) fill_floats(v->additional_uv[k], 4, 2.0f + (float)(i + k));
        v->edge_scale = 1.0f;
    }
    g_vertices[0].deform = PMX_DEFORM_BDEF1;
    g_vertices[0].bone[0] = 2;
    g_vertices[0].position[1] = -0.0f; /* negative zero must survive */
    g_vertices[1].deform = PMX_DEFORM_BDEF2;
    g_vertices[1].bone[0] = 0;
    g_vertices[1].bone[1] = 1;
    g_vertices[1].weight[0] = 0.75f;
    g_vertices[2].deform = PMX_DEFORM_BDEF4;
    for (i = 0; i < 4; i++) {
        g_vertices[2].bone[i] = i % 3;
        g_vertices[2].weight[i] = 0.25f;
    }

    memset(g_materials, 0, sizeof g_materials);
    for (i = 0; i < 2; i++) {
        PmxMaterial *mt = &g_materials[i];
        mt->name = i ? "m1" : "m0";
        mt->name_en = "material";
        fill_floats(mt->diffuse, 4, 0.5f);
        fill_floats(mt->specular, 3, 0.1f);
        mt->specular_strength = 5.0f;
        fill_floats(mt->ambient, 3, 0.2f);
        mt->flags = PMX_MATERIAL_DOUBLE_SIDED | PMX_MATERIAL_EDGE;
        fill_floats(mt->edge_color, 4, 0.0f);
        mt->edge_size = 1.0f;
        mt->texture = 0;
        mt->sphere_texture = -1;
        mt->sphere_mode = PMX_SPHERE_ADD;
        mt->memo = "memo\r\nline 2";
        mt->index_count = i ? 0 : 3;
    }
    g_materials[0].toon_shared = 1; /* shared toon number: not used by the real files */
    g_materials[0].toon = 3;
    g_materials[1].toon_shared = 0; /* toon texture index */
    g_materials[1].toon = 1;

    memset(g_links, 0, sizeof g_links);
    g_links[0].bone = 1;
    g_links[0].has_limits = 1;
    fill_floats(g_links[0].limit_min, 3, -3.0f);
    fill_floats(g_links[0].limit_max, 3, 0.5f);
    g_links[1].bone = 0;

    memset(g_bones, 0, sizeof g_bones);
    g_bones[0].name = "root";
    g_bones[0].name_en = "root";
    g_bones[0].parent = -1;
    g_bones[0].flags = PMX_BONE_ROTATABLE | PMX_BONE_MOVABLE | PMX_BONE_VISIBLE;
    fill_floats(g_bones[0].tail_offset, 3, 0.0f);
    g_bones[1].name = "child";
    g_bones[1].name_en = "child";
    g_bones[1].parent = 0;
    g_bones[1].layer = 2;
    g_bones[1].flags = PMX_BONE_TAIL_IS_BONE | PMX_BONE_INHERIT_TRANSLATION | PMX_BONE_FIXED_AXIS |
                       PMX_BONE_LOCAL_AXES | PMX_BONE_EXTERNAL_PARENT | PMX_BONE_AFTER_PHYSICS;
    g_bones[1].tail_bone = 2;
    g_bones[1].inherit_parent = 0;
    g_bones[1].inherit_weight = 0.5f;
    fill_floats(g_bones[1].fixed_axis, 3, 1.0f);
    fill_floats(g_bones[1].local_x, 3, 0.3f);
    fill_floats(g_bones[1].local_z, 3, 0.6f);
    g_bones[1].external_parent = 7;
    g_bones[2].name = "ik";
    g_bones[2].name_en = "ik";
    g_bones[2].parent = 0;
    g_bones[2].flags = PMX_BONE_IK | PMX_BONE_INHERIT_ROTATION | PMX_BONE_INHERIT_LOCAL;
    g_bones[2].inherit_parent = 1;
    g_bones[2].inherit_weight = -1.0f;
    g_bones[2].ik.target = 1;
    g_bones[2].ik.loop_count = 40;
    g_bones[2].ik.limit_angle = 2.0f;
    g_bones[2].ik.link_count = 2;
    g_bones[2].ik.links = g_links;

    g_offsets[0].vertex = 2;
    fill_floats(g_offsets[0].offset, 3, 0.01f);
    g_offsets[1].vertex = 0;
    fill_floats(g_offsets[1].offset, 3, -0.01f);
    memset(g_morphs, 0, sizeof g_morphs);
    g_morphs[0].name = "mo";
    g_morphs[0].name_en = "mo";
    g_morphs[0].panel = PMX_PANEL_MOUTH;
    g_morphs[0].type = PMX_MORPH_VERTEX;
    g_morphs[0].offset_count = 2;
    g_morphs[0].vertex_offsets = g_offsets;

    g_items[0].kind = PMX_DISPLAY_BONE;
    g_items[0].index = 2;
    g_items[1].kind = PMX_DISPLAY_MORPH;
    g_items[1].index = 0;
    memset(g_frames, 0, sizeof g_frames);
    g_frames[0].name = "fr";
    g_frames[0].name_en = "fr";
    g_frames[0].special = 1;
    g_frames[0].item_count = 2;
    g_frames[0].items = g_items;

    memset(g_rigid, 0, sizeof g_rigid);
    for (i = 0; i < 2; i++) {
        PmxRigidBody *r = &g_rigid[i];
        r->name = "rb";
        r->name_en = "rb";
        r->bone = i ? -1 : 1;
        r->group = 15;
        r->no_collision_mask = 0x8001;
        r->shape = PMX_SHAPE_CAPSULE;
        fill_floats(r->size, 3, 0.5f);
        fill_floats(r->position, 3, 1.5f);
        fill_floats(r->rotation, 3, -0.5f);
        r->mass = 1.0f;
        r->linear_damping = 0.5f;
        r->angular_damping = 0.5f;
        r->restitution = 0.0f;
        r->friction = 0.5f;
        r->physics_mode = PMX_PHYSICS_DYNAMIC_BONE_ALIGNED;
    }

    memset(g_joints, 0, sizeof g_joints);
    g_joints[0].name = "jo";
    g_joints[0].name_en = "jo";
    g_joints[0].type = PMX_JOINT_SPRING_6DOF;
    g_joints[0].rigid_body_a = 0;
    g_joints[0].rigid_body_b = 1;
    fill_floats(g_joints[0].position, 3, 1.0f);
    fill_floats(g_joints[0].rotation_max, 3, 0.1f);
    fill_floats(g_joints[0].spring_rotation, 3, 100.0f);

    m.vertex_count = 3;
    m.vertices = g_vertices;
    m.index_count = 3;
    m.indices = g_indices;
    m.texture_count = 2;
    m.textures = g_textures;
    m.material_count = 2;
    m.materials = g_materials;
    m.bone_count = 3;
    m.bones = g_bones;
    m.morph_count = 1;
    m.morphs = g_morphs;
    m.display_frame_count = 1;
    m.display_frames = g_frames;
    m.rigid_body_count = 2;
    m.rigid_bodies = g_rigid;
    m.joint_count = 1;
    m.joints = g_joints;
    return m;
}

static int write_model(const PmxModel *m, unsigned char **bytes, size_t *size) {
    PmxError err;
    if (pmx_write(m, bytes, size, &err) != 0) {
        printf("      unexpected writer failure: %s\n", err.message);
        return -1;
    }
    return 0;
}

/* ---------------------------------------------------------------- 1. round trips */

static int float_bits_equal(const float *a, const float *b, int n) {
    return memcmp(a, b, (size_t)n * sizeof(float)) == 0;
}

static void test_round_trip(int index_size, int add_uv) {
    char name[64], why[600];
    PmxModel m = make_model(index_size, add_uv), back;
    PmxError err;
    unsigned char *b1 = NULL, *b2 = NULL;
    size_t n1 = 0, n2 = 0;
    int ok = 0;
    snprintf(name, sizeof name, "round trip, index size %d, %d extra UV", index_size, add_uv);
    snprintf(why, sizeof why, "write -> read -> write gives identical bytes and fields");
    if (write_model(&m, &b1, &n1) != 0) goto done;
    if (pmx_read(b1, n1, &back, &err) != 0) {
        snprintf(why, sizeof why, "reader failed: %s", err.message);
        goto done;
    }
    if (pmx_write(&back, &b2, &n2, &err) != 0) {
        snprintf(why, sizeof why, "second write failed: %s", err.message);
        pmx_model_free(&back);
        goto done;
    }
    ok = n1 == n2 && memcmp(b1, b2, n1) == 0 && back.bones[1].external_parent == 7 &&
         back.bones[1].inherit_weight == 0.5f && back.bones[2].inherit_parent == 1 &&
         back.bones[2].ik.links[0].has_limits == 1 &&
         float_bits_equal(back.bones[2].ik.links[0].limit_min, g_links[0].limit_min, 3) &&
         back.materials[0].toon_shared == 1 && back.materials[0].toon == 3 && back.materials[1].toon == 1 &&
         strcmp(back.materials[0].memo, "memo\r\nline 2") == 0 && back.rigid_bodies[1].bone == -1 &&
         back.vertices[2].bone[3] == 0 && back.vertices[1].weight[0] == 0.75f &&
         float_bits_equal(back.vertices[0].position, g_vertices[0].position, 3) &&
         memcmp(back.vertices[2].additional_uv, g_vertices[2].additional_uv, sizeof(float) * 4 * (size_t)add_uv) == 0 &&
         back.display_frames[0].items[1].kind == PMX_DISPLAY_MORPH && back.morphs[0].vertex_offsets[0].vertex == 2;
    if (!ok) snprintf(why, sizeof why, "bytes or fields changed (%lu vs %lu bytes)", (unsigned long)n1, (unsigned long)n2);
    pmx_model_free(&back);
done:
    report(ok, name, why);
    free(b1);
    free(b2);
}

/* ---------------------------------------------------------------- 2. refusals */

/* The reader must fail on these bytes, with `expect` in its message. */
static void reader_refuses(const char *name, const unsigned char *bytes, size_t size, const char *expect) {
    PmxModel m;
    PmxError err;
    char why[700];
    memset(&err, 0, sizeof err);
    if (pmx_read(bytes, size, &m, &err) == 0) {
        pmx_model_free(&m);
        report(0, name, "the reader accepted it");
        return;
    }
    snprintf(why, sizeof why, "-> %s", err.message);
    report(strstr(err.message, expect) != NULL, name, why);
}

/* The writer must fail on this model, with `expect` in its message. */
static void writer_refuses(const char *name, const PmxModel *m, const char *expect) {
    PmxError err;
    unsigned char *bytes;
    size_t size;
    char why[700];
    memset(&err, 0, sizeof err);
    if (pmx_write(m, &bytes, &size, &err) == 0) {
        free(bytes);
        report(0, name, "the writer accepted it");
        return;
    }
    snprintf(why, sizeof why, "-> %s", err.message);
    report(strstr(err.message, expect) != NULL, name, why);
}

static void put_le32(unsigned char *p, uint32_t v) {
    p[0] = (unsigned char)(v & 0xFF);
    p[1] = (unsigned char)((v >> 8) & 0xFF);
    p[2] = (unsigned char)((v >> 16) & 0xFF);
    p[3] = (unsigned char)((v >> 24) & 0xFF);
}

static size_t written_size(const PmxModel *m) {
    unsigned char *b;
    size_t n = 0;
    if (write_model(m, &b, &n) == 0) free(b);
    return n;
}

static void test_reader_refusals(void) {
    PmxModel m = make_model(2, 0);
    unsigned char *base, *buf;
    size_t n, morph_type_at, joint_type_at;
    float f21 = 2.1f;
    uint32_t bits;
    /* Layout of this model's start, with 1-character ASCII header strings:
       "PMX "(4) version(4) count(1) globals(8) 4 texts of 4+2 bytes -> vertex count at 41,
       first vertex at 45, its deform byte at 45 + 32 (no additional UV). */
    const size_t version_at = 4, nglobals_at = 8, encoding_at = 9, name_unit_at = 21, deform_at = 77;
    PmxModel cut;
    if (write_model(&m, &base, &n) != 0) return;
    /* the morph section starts where a model without morphs and later sections ends, less
       the four zero counts; the type byte follows the count, two texts of 4+4 bytes, panel */
    cut = m;
    cut.morph_count = cut.display_frame_count = cut.rigid_body_count = cut.joint_count = 0;
    morph_type_at = written_size(&cut) - 16 + 4 + 8 + 8 + 1;
    cut = m;
    cut.joint_count = 0;
    joint_type_at = written_size(&cut) - 4 + 4 + 8 + 8;
    buf = (unsigned char *)malloc(n + 4);
    if (!buf) return;

#define MUTATE(stmt, name, expect) \
    do {                            \
        memcpy(buf, base, n);       \
        stmt;                       \
        reader_refuses(name, buf, n, expect); \
    } while (0)

    MUTATE(buf[0] = 'X', "reader: not a PMX file", "not a PMX file");
    memcpy(&bits, &f21, 4);
    MUTATE(put_le32(buf + version_at, bits), "reader: PMX 2.1", "version 2.1 is not supported");
    MUTATE(buf[nglobals_at] = 9, "reader: 9 globals", "exactly 8");
    MUTATE(buf[encoding_at] = 1, "reader: UTF-8 encoded text", "UTF-8 encoded PMX text is not supported");
    MUTATE(buf[name_unit_at] = 0x00; buf[name_unit_at + 1] = 0xDC, "reader: lone UTF-16 surrogate in a name",
           "unpaired low surrogate");
    MUTATE(buf[deform_at] = PMX_DEFORM_SDEF, "reader: SDEF vertex", "SDEF deform is not supported");
    MUTATE(buf[deform_at] = PMX_DEFORM_QDEF, "reader: QDEF vertex", "QDEF deform is not supported");
    MUTATE(buf[deform_at] = 9, "reader: unknown deform type", "unknown deform type 9");
    MUTATE(buf[morph_type_at] = PMX_MORPH_BONE, "reader: bone morph", "only vertex morphs");
    MUTATE(buf[morph_type_at] = PMX_MORPH_MATERIAL, "reader: material morph", "only vertex morphs");
    MUTATE(buf[joint_type_at] = 1, "reader: joint type 1 (PMX 2.1)", "joint type 1 is not supported");
#undef MUTATE
    memcpy(buf, base, n);
    memset(buf + n, 0, 4); /* a PMX 2.1 soft-body count after the joints */
    reader_refuses("reader: soft-body section after the joints", buf, n + 4, "follow the joint section");
    reader_refuses("reader: file cut short by one byte", base, n - 1, "unexpected end of file");
    free(buf);
    free(base);
}

static void test_writer_refusals(void) {
    PmxModel m;
    PmxVertex v[3];
    PmxMorph mo[1];
    PmxJoint jo[1];
    int32_t idx[3];

    m = make_model(2, 0);
    m.header.version = 2.1f;
    writer_refuses("writer: PMX 2.1 header", &m, "version 2.1 is not supported");
    m = make_model(2, 0);
    m.header.text_encoding = PMX_TEXT_UTF8;
    writer_refuses("writer: UTF-8 encoded text", &m, "UTF-8 encoded PMX text is not supported");
    m = make_model(2, 0);
    m.header.bone_index_size = 3;
    writer_refuses("writer: index size 3", &m, "is not 1, 2 or 4");
    m = make_model(2, 0);
    m.header.additional_uv_count = 5;
    writer_refuses("writer: 5 additional UV sets", &m, "more than 4");

    m = make_model(2, 0);
    memcpy(v, g_vertices, sizeof v);
    v[1].deform = PMX_DEFORM_SDEF;
    m.vertices = v;
    writer_refuses("writer: SDEF vertex", &m, "SDEF deform is not supported");

    m = make_model(2, 0);
    memcpy(v, g_vertices, sizeof v);
    v[0].bone[0] = 40000;
    m.vertices = v;
    writer_refuses("writer: bone index 40000 in 2 bytes", &m, "does not fit a 2-byte signed index");

    m = make_model(1, 0);
    memcpy(idx, g_indices, sizeof idx);
    idx[1] = 256;
    m.indices = idx;
    writer_refuses("writer: vertex index 256 in 1 byte", &m, "does not fit a 1-byte vertex index");

    m = make_model(2, 0);
    m.header.name = "\377bad";
    writer_refuses("writer: invalid UTF-8 in the model name", &m, "invalid UTF-8");

    m = make_model(2, 0);
    m.header.comment = "\355\240\200"; /* a UTF-16 surrogate encoded in UTF-8 */
    writer_refuses("writer: surrogate code point in UTF-8", &m, "invalid UTF-8 code point");

    m = make_model(2, 0);
    memcpy(mo, g_morphs, sizeof mo);
    mo[0].type = PMX_MORPH_BONE;
    m.morphs = mo;
    writer_refuses("writer: bone morph", &m, "only vertex morphs");

    m = make_model(2, 0);
    memcpy(jo, g_joints, sizeof jo);
    jo[0].type = 1;
    m.joints = jo;
    writer_refuses("writer: joint type 1", &m, "joint type 1 is not supported");
}

/* ---------------------------------------------------------------- 3. folders pmxgen must refuse */

static void write_folder_model(const char *root, const char *sub, const char *file, const PmxModel *m) {
    PmxError err;
    unsigned char *bytes = NULL;
    size_t size = 0;
    char *dir = pmx_fs_join(root, sub), *path = dir ? pmx_fs_join(dir, file) : NULL;
    int ok = path && write_model(m, &bytes, &size) == 0;
    if (ok) {
        ok = pmx_fs_make_dirs(dir, &err) == 0 && pmx_fs_write_file(path, bytes, size, &err) == 0;
        free(bytes);
    }
    report(ok, "folder for pmxgen written", path ? path : sub);
    free(dir);
    free(path);
}

static void write_generator_folders(const char *root) {
    PmxModel m;
    PmxVertex v[3];
    PmxError err;
    unsigned char *bytes = NULL;
    size_t size = 0;
    float nan_value, inf_value;
    uint32_t nan_bits = 0x7FC00001u, inf_bits = 0x7F800000u;
    memcpy(&nan_value, &nan_bits, 4);
    memcpy(&inf_value, &inf_bits, 4);

    m = make_model(2, 1);
    memcpy(v, g_vertices, sizeof v);
    v[1].normal[2] = nan_value;
    m.vertices = v;
    write_folder_model(root, "nan", "nan.pmx", &m);

    m = make_model(2, 1);
    memcpy(v, g_vertices, sizeof v);
    v[2].position[0] = inf_value;
    m.vertices = v;
    write_folder_model(root, "inf", "inf.pmx", &m);

    /* an SDEF vertex: the writer refuses it, so patch the deform byte in written bytes */
    m = make_model(2, 0);
    if (write_model(&m, &bytes, &size) == 0) {
        char *dir = pmx_fs_join(root, "sdef"), *path = dir ? pmx_fs_join(dir, "sdef.pmx") : NULL;
        int ok;
        bytes[77] = PMX_DEFORM_SDEF; /* first vertex's deform byte, see test_reader_refusals */
        ok = path && pmx_fs_make_dirs(dir, &err) == 0 && pmx_fs_write_file(path, bytes, size, &err) == 0;
        report(ok, "folder for pmxgen written", path ? path : "sdef");
        free(bytes);
        free(dir);
        free(path);
    }

    m = make_model(2, 0);
    write_folder_model(root, "other_file", "ok.pmx", &m);
    {
        char *path = pmx_fs_join(root, "other_file/notes.txt");
        int ok = path && pmx_fs_write_file(path, "not a model\n", 12, &err) == 0;
        report(ok, "folder for pmxgen written", path ? path : "notes.txt");
        free(path);
    }
}

static int tool_main(int argc, char **argv) {
    const char *folders = NULL;
    int sizes[3] = {1, 2, 4}, i;
    if (argc == 3 && strcmp(argv[1], "--folders") == 0) folders = argv[2];
    else if (argc != 1) {
        fprintf(stderr, "usage: pmx_reject_test [--folders DIR]\n");
        return 2;
    }
    for (i = 0; i < 3; i++) test_round_trip(sizes[i], i == 1 ? 0 : 4);
    test_round_trip(2, 2);
    test_reader_refusals();
    test_writer_refusals();
    if (folders) write_generator_folders(folders);
    printf("pmx_reject_test: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}

PMX_DEFINE_UTF8_MAIN(tool_main)
