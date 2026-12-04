/* pmx_read.c - parse PMX 2.0 bytes into a PmxModel. Every read is bounds-checked; anything
   outside the supported subset (see pmx.h) stops the parse with a message naming the record. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pmx_internal.h"

typedef struct Rd {
    const unsigned char *p;
    size_t size;
    size_t pos;
    PmxArena *arena;
    PmxError *err;
    int failed;
    const char *section; /* for error messages */
    long record;
} Rd;

static void rd_fail(Rd *r, const char *fmt, ...) {
    char msg[400];
    va_list ap;
    if (r->failed) return;
    r->failed = 1;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof msg, fmt, ap);
    va_end(ap);
    if (r->record >= 0)
        pmx_set_error(r->err, "%s[%ld] (parsed up to byte %lu): %s", r->section, r->record, (unsigned long)r->pos, msg);
    else
        pmx_set_error(r->err, "%s (parsed up to byte %lu): %s", r->section, (unsigned long)r->pos, msg);
}

static int need(Rd *r, size_t n) {
    if (r->failed) return 0;
    if (n > r->size - r->pos) {
        rd_fail(r, "unexpected end of file (need %lu more bytes, %lu left)", (unsigned long)n,
                (unsigned long)(r->size - r->pos));
        return 0;
    }
    return 1;
}

static unsigned get_u8(Rd *r) {
    if (!need(r, 1)) return 0;
    return r->p[r->pos++];
}

static unsigned get_u16(Rd *r) {
    unsigned v;
    if (!need(r, 2)) return 0;
    v = (unsigned)r->p[r->pos] | ((unsigned)r->p[r->pos + 1] << 8);
    r->pos += 2;
    return v;
}

static uint32_t get_u32(Rd *r) {
    uint32_t v;
    if (!need(r, 4)) return 0;
    v = (uint32_t)r->p[r->pos] | ((uint32_t)r->p[r->pos + 1] << 8) | ((uint32_t)r->p[r->pos + 2] << 16) |
        ((uint32_t)r->p[r->pos + 3] << 24);
    r->pos += 4;
    return v;
}

static int32_t get_i32(Rd *r) {
    uint32_t u = get_u32(r);
    /* two's complement without relying on implementation-defined conversion */
    return (u <= 0x7FFFFFFFu) ? (int32_t)u : (int32_t)(-(int32_t)(~u) - 1);
}

static float get_f32(Rd *r) {
    uint32_t u = get_u32(r);
    float f;
    memcpy(&f, &u, 4);
    return f;
}

static void get_f32n(Rd *r, float *f, int n) {
    int i;
    for (i = 0; i < n; i++) f[i] = get_f32(r);
}

/* Vertex indices of width 1 and 2 are unsigned; all other indices are signed. */
static int32_t get_index(Rd *r, int size, int is_vertex) {
    int32_t v;
    switch (size) {
    case 1:
        v = (int32_t)get_u8(r);
        return (is_vertex || v < 128) ? v : v - 256;
    case 2:
        v = (int32_t)get_u16(r);
        return (is_vertex || v < 32768) ? v : v - 65536;
    default:
        return get_i32(r);
    }
}

static const char *get_text(Rd *r, const char *field) {
    int32_t n = get_i32(r);
    char *utf8;
    const char *kept;
    PmxBuf back = {0};
    if (r->failed) return "";
    if (n < 0) {
        rd_fail(r, "%s: negative text length %ld", field, (long)n);
        return "";
    }
    if (!need(r, (size_t)n)) return "";
    utf8 = pmx_utf16le_to_utf8(r->p + r->pos, (size_t)n, r->err);
    if (!utf8) {
        char why[sizeof r->err->message];
        memcpy(why, r->err->message, sizeof why);
        rd_fail(r, "%s: %s", field, why);
        return "";
    }
    /* The UTF-8 form must convert back to exactly the bytes in the file. */
    if (pmx_utf8_to_utf16le(utf8, &back, r->err) != 0 || back.size != (size_t)n ||
        (n > 0 && memcmp(back.data, r->p + r->pos, (size_t)n) != 0)) {
        rd_fail(r, "%s: text does not survive UTF-16LE -> UTF-8 -> UTF-16LE unchanged", field);
        pmx_buf_free(&back);
        free(utf8);
        return "";
    }
    pmx_buf_free(&back);
    kept = pmx_arena_strdup(r->arena, utf8);
    free(utf8);
    if (!kept) {
        rd_fail(r, "out of memory");
        return "";
    }
    r->pos += (size_t)n;
    return kept;
}

/* Read a record count and allocate its array. min_bytes is the smallest a record can be, so a
   corrupt count cannot ask for more memory than the rest of the file could describe. */
static void *get_array(Rd *r, int32_t *count, size_t elem_size, size_t min_bytes, const char *what) {
    int32_t n = get_i32(r);
    void *p;
    *count = 0;
    if (r->failed) return NULL;
    if (n < 0) {
        rd_fail(r, "negative %s count %ld", what, (long)n);
        return NULL;
    }
    if ((size_t)n > (r->size - r->pos) / min_bytes) {
        rd_fail(r, "%s count %ld is impossible with %lu bytes left", what, (long)n,
                (unsigned long)(r->size - r->pos));
        return NULL;
    }
    if (n == 0) return NULL;
    if ((size_t)n > ((size_t)-1) / elem_size) {
        rd_fail(r, "%s count %ld overflows", what, (long)n);
        return NULL;
    }
    p = pmx_arena_alloc(r->arena, (size_t)n * elem_size);
    if (!p) {
        rd_fail(r, "out of memory");
        return NULL;
    }
    *count = n;
    return p;
}

/* ---------------------------------------------------------------- sections */

static void read_header(Rd *r, PmxHeader *h) {
    unsigned nglobals;
    r->section = "header";
    r->record = -1;
    if (!need(r, 4)) return;
    if (memcmp(r->p, "PMX ", 4) != 0) {
        rd_fail(r, "not a PMX file (magic is not \"PMX \")");
        return;
    }
    r->pos = 4;
    h->version = get_f32(r);
    nglobals = get_u8(r);
    if (r->failed) return;
    if (h->version != 2.0f) {
        rd_fail(r, "PMX version %g is not supported (only 2.0)", (double)h->version);
        return;
    }
    if (nglobals != 8) {
        rd_fail(r, "%u globals; PMX 2.0 has exactly 8", nglobals);
        return;
    }
    h->text_encoding = (uint8_t)get_u8(r);
    h->additional_uv_count = (uint8_t)get_u8(r);
    h->vertex_index_size = (uint8_t)get_u8(r);
    h->texture_index_size = (uint8_t)get_u8(r);
    h->material_index_size = (uint8_t)get_u8(r);
    h->bone_index_size = (uint8_t)get_u8(r);
    h->morph_index_size = (uint8_t)get_u8(r);
    h->rigid_body_index_size = (uint8_t)get_u8(r);
    if (r->failed) return;
    if (pmx_check_globals(h, r->err) != 0) {
        char why[sizeof r->err->message];
        memcpy(why, r->err->message, sizeof why);
        rd_fail(r, "%s", why);
        return;
    }
    h->name = get_text(r, "name");
    h->name_en = get_text(r, "name_en");
    h->comment = get_text(r, "comment");
    h->comment_en = get_text(r, "comment_en");
}

static void read_vertex(Rd *r, const PmxHeader *h, PmxVertex *v) {
    int i, nb = 0;
    int bs = h->bone_index_size;
    get_f32n(r, v->position, 3);
    get_f32n(r, v->normal, 3);
    get_f32n(r, v->uv, 2);
    for (i = 0; i < h->additional_uv_count; i++) get_f32n(r, v->additional_uv[i], 4);
    v->deform = (uint8_t)get_u8(r);
    if (r->failed) return;
    switch (v->deform) {
    case PMX_DEFORM_BDEF1: nb = 1; break;
    case PMX_DEFORM_BDEF2: nb = 2; break;
    case PMX_DEFORM_BDEF4: nb = 4; break;
    case PMX_DEFORM_SDEF: rd_fail(r, "SDEF deform is not supported"); return;
    case PMX_DEFORM_QDEF: rd_fail(r, "QDEF deform is not supported (PMX 2.1)"); return;
    default: rd_fail(r, "unknown deform type %u", (unsigned)v->deform); return;
    }
    for (i = 0; i < nb; i++) v->bone[i] = get_index(r, bs, 0);
    if (v->deform == PMX_DEFORM_BDEF2) v->weight[0] = get_f32(r);
    if (v->deform == PMX_DEFORM_BDEF4) get_f32n(r, v->weight, 4);
    v->edge_scale = get_f32(r);
}

static void read_material(Rd *r, const PmxHeader *h, PmxMaterial *m) {
    int ts = h->texture_index_size;
    m->name = get_text(r, "name");
    m->name_en = get_text(r, "name_en");
    get_f32n(r, m->diffuse, 4);
    get_f32n(r, m->specular, 3);
    m->specular_strength = get_f32(r);
    get_f32n(r, m->ambient, 3);
    m->flags = (uint8_t)get_u8(r);
    get_f32n(r, m->edge_color, 4);
    m->edge_size = get_f32(r);
    m->texture = get_index(r, ts, 0);
    m->sphere_texture = get_index(r, ts, 0);
    m->sphere_mode = (uint8_t)get_u8(r);
    m->toon_shared = (uint8_t)get_u8(r);
    if (r->failed) return;
    if (m->toon_shared == 0) m->toon = get_index(r, ts, 0);
    else if (m->toon_shared == 1) m->toon = (int32_t)get_u8(r);
    else {
        rd_fail(r, "toon flag %u is not 0 or 1", (unsigned)m->toon_shared);
        return;
    }
    m->memo = get_text(r, "memo");
    m->index_count = get_i32(r);
}

static void read_bone(Rd *r, const PmxHeader *h, PmxBone *b) {
    int bs = h->bone_index_size;
    unsigned f;
    b->name = get_text(r, "name");
    b->name_en = get_text(r, "name_en");
    get_f32n(r, b->position, 3);
    b->parent = get_index(r, bs, 0);
    b->layer = get_i32(r);
    f = get_u16(r);
    b->flags = (uint16_t)f;
    if (f & PMX_BONE_TAIL_IS_BONE) b->tail_bone = get_index(r, bs, 0);
    else get_f32n(r, b->tail_offset, 3);
    if (f & (PMX_BONE_INHERIT_ROTATION | PMX_BONE_INHERIT_TRANSLATION)) {
        b->inherit_parent = get_index(r, bs, 0);
        b->inherit_weight = get_f32(r);
    }
    if (f & PMX_BONE_FIXED_AXIS) get_f32n(r, b->fixed_axis, 3);
    if (f & PMX_BONE_LOCAL_AXES) {
        get_f32n(r, b->local_x, 3);
        get_f32n(r, b->local_z, 3);
    }
    if (f & PMX_BONE_EXTERNAL_PARENT) b->external_parent = get_i32(r);
    if (f & PMX_BONE_IK) {
        PmxIkLink *links;
        int32_t i;
        b->ik.target = get_index(r, bs, 0);
        b->ik.loop_count = get_i32(r);
        b->ik.limit_angle = get_f32(r);
        links = (PmxIkLink *)get_array(r, &b->ik.link_count, sizeof(PmxIkLink), (size_t)bs + 1, "IK link");
        for (i = 0; i < b->ik.link_count && !r->failed; i++) {
            links[i].bone = get_index(r, bs, 0);
            links[i].has_limits = (uint8_t)get_u8(r);
            if (links[i].has_limits) {
                get_f32n(r, links[i].limit_min, 3);
                get_f32n(r, links[i].limit_max, 3);
            }
        }
        b->ik.links = links;
    }
}

static void read_morph(Rd *r, const PmxHeader *h, PmxMorph *m) {
    static const char *const type_names[11] = {"group", "vertex", "bone", "UV", "additional UV1",
                                               "additional UV2", "additional UV3", "additional UV4",
                                               "material", "flip", "impulse"};
    PmxVertexMorphOffset *offs;
    int32_t i;
    m->name = get_text(r, "name");
    m->name_en = get_text(r, "name_en");
    m->panel = (uint8_t)get_u8(r);
    m->type = (uint8_t)get_u8(r);
    if (r->failed) return;
    if (m->type != PMX_MORPH_VERTEX) {
        rd_fail(r, "morph \"%s\" has type %u (%s); only vertex morphs (type 1) are supported", m->name,
                (unsigned)m->type, m->type <= 10 ? type_names[m->type] : "unknown");
        return;
    }
    offs = (PmxVertexMorphOffset *)get_array(r, &m->offset_count, sizeof(PmxVertexMorphOffset),
                                             (size_t)h->vertex_index_size + 12, "vertex morph offset");
    for (i = 0; i < m->offset_count && !r->failed; i++) {
        offs[i].vertex = get_index(r, h->vertex_index_size, 1);
        get_f32n(r, offs[i].offset, 3);
    }
    m->vertex_offsets = offs;
}

static void read_display_frame(Rd *r, const PmxHeader *h, PmxDisplayFrame *f) {
    PmxDisplayItem *items;
    int32_t i;
    size_t min_item = 1 + (h->bone_index_size < h->morph_index_size ? h->bone_index_size : h->morph_index_size);
    f->name = get_text(r, "name");
    f->name_en = get_text(r, "name_en");
    f->special = (uint8_t)get_u8(r);
    items = (PmxDisplayItem *)get_array(r, &f->item_count, sizeof(PmxDisplayItem), min_item, "display item");
    for (i = 0; i < f->item_count && !r->failed; i++) {
        items[i].kind = (uint8_t)get_u8(r);
        if (items[i].kind == PMX_DISPLAY_BONE) items[i].index = get_index(r, h->bone_index_size, 0);
        else if (items[i].kind == PMX_DISPLAY_MORPH) items[i].index = get_index(r, h->morph_index_size, 0);
        else rd_fail(r, "display item %ld has unknown kind %u", (long)i, (unsigned)items[i].kind);
    }
    f->items = items;
}

static void read_rigid_body(Rd *r, const PmxHeader *h, PmxRigidBody *b) {
    b->name = get_text(r, "name");
    b->name_en = get_text(r, "name_en");
    b->bone = get_index(r, h->bone_index_size, 0);
    b->group = (uint8_t)get_u8(r);
    b->no_collision_mask = (uint16_t)get_u16(r);
    b->shape = (uint8_t)get_u8(r);
    get_f32n(r, b->size, 3);
    get_f32n(r, b->position, 3);
    get_f32n(r, b->rotation, 3);
    b->mass = get_f32(r);
    b->linear_damping = get_f32(r);
    b->angular_damping = get_f32(r);
    b->restitution = get_f32(r);
    b->friction = get_f32(r);
    b->physics_mode = (uint8_t)get_u8(r);
}

static void read_joint(Rd *r, const PmxHeader *h, PmxJoint *j) {
    j->name = get_text(r, "name");
    j->name_en = get_text(r, "name_en");
    j->type = (uint8_t)get_u8(r);
    if (r->failed) return;
    if (j->type != PMX_JOINT_SPRING_6DOF) {
        rd_fail(r, "joint type %u is not supported (only type 0, spring 6DOF)", (unsigned)j->type);
        return;
    }
    j->rigid_body_a = get_index(r, h->rigid_body_index_size, 0);
    j->rigid_body_b = get_index(r, h->rigid_body_index_size, 0);
    get_f32n(r, j->position, 3);
    get_f32n(r, j->rotation, 3);
    get_f32n(r, j->position_min, 3);
    get_f32n(r, j->position_max, 3);
    get_f32n(r, j->rotation_min, 3);
    get_f32n(r, j->rotation_max, 3);
    get_f32n(r, j->spring_position, 3);
    get_f32n(r, j->spring_rotation, 3);
}

/* ---------------------------------------------------------------- model */

#define READ_SECTION(label, T, count_field, array_field, min_bytes, reader)                  \
    do {                                                                                     \
        T *arr_;                                                                             \
        int32_t i_;                                                                          \
        r.section = (label);                                                                 \
        r.record = -1;                                                                       \
        arr_ = (T *)get_array(&r, &m->count_field, sizeof(T), (min_bytes), (label));         \
        for (i_ = 0; i_ < m->count_field && !r.failed; i_++) {                               \
            r.record = (long)i_;                                                             \
            reader;                                                                          \
        }                                                                                    \
        m->array_field = arr_;                                                               \
        if (r.failed) goto fail;                                                             \
    } while (0)

int pmx_read(const unsigned char *bytes, size_t size, PmxModel *out, PmxError *err) {
    Rd r;
    PmxModel *m = out;
    const PmxHeader *h = &m->header;
    size_t vsz;
    memset(out, 0, sizeof *out);
    memset(&r, 0, sizeof r);
    r.p = bytes;
    r.size = size;
    r.err = err;
    r.arena = pmx_arena_new();
    if (!r.arena) {
        pmx_set_error(err, "out of memory");
        return -1;
    }
    m->storage = r.arena;

    read_header(&r, &m->header);
    if (r.failed) goto fail;

    vsz = 32 + 16 * (size_t)h->additional_uv_count + 1 + h->bone_index_size + 4;
    READ_SECTION("vertices", PmxVertex, vertex_count, vertices, vsz, read_vertex(&r, h, &arr_[i_]));
    READ_SECTION("indices", int32_t, index_count, indices, h->vertex_index_size,
                 arr_[i_] = get_index(&r, h->vertex_index_size, 1));
    READ_SECTION("textures", const char *, texture_count, textures, 4, arr_[i_] = get_text(&r, "path"));
    READ_SECTION("materials", PmxMaterial, material_count, materials, 64, read_material(&r, h, &arr_[i_]));
    READ_SECTION("bones", PmxBone, bone_count, bones, 28, read_bone(&r, h, &arr_[i_]));
    READ_SECTION("morphs", PmxMorph, morph_count, morphs, 14, read_morph(&r, h, &arr_[i_]));
    READ_SECTION("display frames", PmxDisplayFrame, display_frame_count, display_frames, 13,
                 read_display_frame(&r, h, &arr_[i_]));
    READ_SECTION("rigid bodies", PmxRigidBody, rigid_body_count, rigid_bodies, 70,
                 read_rigid_body(&r, h, &arr_[i_]));
    READ_SECTION("joints", PmxJoint, joint_count, joints, 107, read_joint(&r, h, &arr_[i_]));

    if (r.pos != r.size) {
        pmx_set_error(err, "%lu bytes follow the joint section; PMX 2.1 soft bodies or unknown trailing "
                           "data are not supported", (unsigned long)(r.size - r.pos));
        goto fail;
    }
    return 0;
fail:
    pmx_model_free(m);
    return -1;
}
