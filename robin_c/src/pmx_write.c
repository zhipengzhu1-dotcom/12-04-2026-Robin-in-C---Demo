/* pmx_write.c - serialise a PmxModel to PMX 2.0 bytes, field by field, little-endian.
   Never writes whole structs: every value goes out through put_u8/put_u16/put_i32/put_f32. */
#include <stdlib.h>
#include <string.h>
#include "pmx_internal.h"

/* ---------------------------------------------------------------- primitives */

static void put_u8(PmxBuf *b, unsigned v) {
    unsigned char c = (unsigned char)(v & 0xFF);
    pmx_buf_put(b, &c, 1);
}

static void put_u16(PmxBuf *b, unsigned v) {
    unsigned char c[2];
    c[0] = (unsigned char)(v & 0xFF);
    c[1] = (unsigned char)((v >> 8) & 0xFF);
    pmx_buf_put(b, c, 2);
}

static void put_u32(PmxBuf *b, uint32_t u) {
    unsigned char c[4];
    c[0] = (unsigned char)(u & 0xFF);
    c[1] = (unsigned char)((u >> 8) & 0xFF);
    c[2] = (unsigned char)((u >> 16) & 0xFF);
    c[3] = (unsigned char)((u >> 24) & 0xFF);
    pmx_buf_put(b, c, 4);
}

static void put_i32(PmxBuf *b, int32_t v) {
    put_u32(b, (uint32_t)v);
}

static void put_f32(PmxBuf *b, float f) {
    uint32_t u;
    memcpy(&u, &f, 4); /* the IEEE-754 bit pattern, sign of zero included */
    put_u32(b, u);
}

static void put_f32n(PmxBuf *b, const float *f, int n) {
    int i;
    for (i = 0; i < n; i++) put_f32(b, f[i]);
}

/* Write an index of the given width. Vertex indices of width 1 and 2 are unsigned in PMX;
   every other index is signed. Values that do not fit are an error, not a truncation. */
static int put_index(PmxBuf *b, int size, int32_t v, int is_vertex, const char *what, PmxError *err) {
    int32_t lo, hi;
    switch (size) {
    case 1: lo = is_vertex ? 0 : -128; hi = is_vertex ? 255 : 127; break;
    case 2: lo = is_vertex ? 0 : -32768; hi = is_vertex ? 65535 : 32767; break;
    case 4: put_i32(b, v); return 0;
    default:
        pmx_set_error(err, "%s: index size %d is not 1, 2 or 4", what, size);
        return -1;
    }
    if (v < lo || v > hi) {
        pmx_set_error(err, "%s: value %ld does not fit a %d-byte %s index", what, (long)v, size,
                      is_vertex ? "vertex" : "signed");
        return -1;
    }
    if (size == 1) put_u8(b, (unsigned)(v & 0xFF));
    else put_u16(b, (unsigned)(v & 0xFFFF));
    return 0;
}

int pmx_put_text(PmxBuf *b, const char *s, PmxError *err) {
    size_t at, len;
    if (!s) {
        pmx_set_error(err, "text field is NULL");
        return -1;
    }
    at = b->size;
    put_u32(b, 0); /* length placeholder */
    if (pmx_utf8_to_utf16le(s, b, err) != 0) return -1;
    if (b->out_of_memory) {
        pmx_set_error(err, "out of memory");
        return -1;
    }
    len = b->size - at - 4;
    if (len > 0x7FFFFFFF) {
        pmx_set_error(err, "text too long");
        return -1;
    }
    b->data[at + 0] = (unsigned char)(len & 0xFF);
    b->data[at + 1] = (unsigned char)((len >> 8) & 0xFF);
    b->data[at + 2] = (unsigned char)((len >> 16) & 0xFF);
    b->data[at + 3] = (unsigned char)((len >> 24) & 0xFF);
    return 0;
}

static int put_names(PmxBuf *b, const char *name, const char *name_en, PmxError *err) {
    if (pmx_put_text(b, name, err) != 0) { pmx_error_prefix(err, "name"); return -1; }
    if (pmx_put_text(b, name_en, err) != 0) { pmx_error_prefix(err, "name_en"); return -1; }
    return 0;
}

/* ---------------------------------------------------------------- header */

int pmx_check_globals(const PmxHeader *h, PmxError *err) {
    if (h->version != 2.0f) {
        pmx_set_error(err, "PMX version %g is not supported (only 2.0; 2.1 adds soft bodies and "
                           "extra deform/morph/joint types)", (double)h->version);
        return -1;
    }
    if (h->text_encoding == PMX_TEXT_UTF8) {
        pmx_set_error(err, "UTF-8 encoded PMX text is not supported (only UTF-16LE)");
        return -1;
    }
    if (h->text_encoding != PMX_TEXT_UTF16LE) {
        pmx_set_error(err, "unknown text encoding %u", (unsigned)h->text_encoding);
        return -1;
    }
    if (h->additional_uv_count > 4) {
        pmx_set_error(err, "additional UV count %u is more than 4", (unsigned)h->additional_uv_count);
        return -1;
    }
    {
        const uint8_t sizes[6] = {h->vertex_index_size, h->texture_index_size, h->material_index_size,
                                  h->bone_index_size, h->morph_index_size, h->rigid_body_index_size};
        static const char *const names[6] = {"vertex", "texture", "material", "bone", "morph", "rigid body"};
        int i;
        for (i = 0; i < 6; i++) {
            if (sizes[i] != 1 && sizes[i] != 2 && sizes[i] != 4) {
                pmx_set_error(err, "%s index size %u is not 1, 2 or 4", names[i], (unsigned)sizes[i]);
                return -1;
            }
        }
    }
    return 0;
}

int pmx_put_header(PmxBuf *b, const PmxHeader *h, PmxError *err) {
    if (pmx_check_globals(h, err) != 0) return -1;
    pmx_buf_put(b, "PMX ", 4);
    put_f32(b, h->version);
    put_u8(b, 8); /* PMX 2.0 has 8 globals */
    put_u8(b, h->text_encoding);
    put_u8(b, h->additional_uv_count);
    put_u8(b, h->vertex_index_size);
    put_u8(b, h->texture_index_size);
    put_u8(b, h->material_index_size);
    put_u8(b, h->bone_index_size);
    put_u8(b, h->morph_index_size);
    put_u8(b, h->rigid_body_index_size);
    if (put_names(b, h->name, h->name_en, err) != 0) return -1;
    if (pmx_put_text(b, h->comment, err) != 0) { pmx_error_prefix(err, "comment"); return -1; }
    if (pmx_put_text(b, h->comment_en, err) != 0) { pmx_error_prefix(err, "comment_en"); return -1; }
    return 0;
}

/* ---------------------------------------------------------------- records */

int pmx_put_vertex(PmxBuf *b, const PmxHeader *h, const PmxVertex *v, PmxError *err) {
    int i, nb;
    put_f32n(b, v->position, 3);
    put_f32n(b, v->normal, 3);
    put_f32n(b, v->uv, 2);
    for (i = 0; i < h->additional_uv_count; i++) put_f32n(b, v->additional_uv[i], 4);
    switch (v->deform) {
    case PMX_DEFORM_BDEF1: nb = 1; break;
    case PMX_DEFORM_BDEF2: nb = 2; break;
    case PMX_DEFORM_BDEF4: nb = 4; break;
    case PMX_DEFORM_SDEF:
        pmx_set_error(err, "SDEF deform is not supported");
        return -1;
    case PMX_DEFORM_QDEF:
        pmx_set_error(err, "QDEF deform is not supported");
        return -1;
    default:
        pmx_set_error(err, "unknown deform type %u", (unsigned)v->deform);
        return -1;
    }
    put_u8(b, v->deform);
    for (i = 0; i < nb; i++)
        if (put_index(b, h->bone_index_size, v->bone[i], 0, "bone", err) != 0) return -1;
    if (v->deform == PMX_DEFORM_BDEF2) put_f32(b, v->weight[0]);
    if (v->deform == PMX_DEFORM_BDEF4) put_f32n(b, v->weight, 4);
    put_f32(b, v->edge_scale);
    return 0;
}

int pmx_put_vertex_index(PmxBuf *b, const PmxHeader *h, int32_t index, PmxError *err) {
    return put_index(b, h->vertex_index_size, index, 1, "vertex index", err);
}

int pmx_put_material(PmxBuf *b, const PmxHeader *h, const PmxMaterial *m, PmxError *err) {
    if (put_names(b, m->name, m->name_en, err) != 0) return -1;
    put_f32n(b, m->diffuse, 4);
    put_f32n(b, m->specular, 3);
    put_f32(b, m->specular_strength);
    put_f32n(b, m->ambient, 3);
    put_u8(b, m->flags);
    put_f32n(b, m->edge_color, 4);
    put_f32(b, m->edge_size);
    if (put_index(b, h->texture_index_size, m->texture, 0, "texture", err) != 0) return -1;
    if (put_index(b, h->texture_index_size, m->sphere_texture, 0, "sphere texture", err) != 0) return -1;
    put_u8(b, m->sphere_mode);
    put_u8(b, m->toon_shared);
    if (m->toon_shared == 0) {
        if (put_index(b, h->texture_index_size, m->toon, 0, "toon texture", err) != 0) return -1;
    } else if (m->toon_shared == 1) {
        if (m->toon < 0 || m->toon > 255) {
            pmx_set_error(err, "shared toon number %ld is not 0..255", (long)m->toon);
            return -1;
        }
        put_u8(b, (unsigned)m->toon);
    } else {
        pmx_set_error(err, "toon_shared is %u, not 0 or 1", (unsigned)m->toon_shared);
        return -1;
    }
    if (pmx_put_text(b, m->memo, err) != 0) { pmx_error_prefix(err, "memo"); return -1; }
    put_i32(b, m->index_count);
    return 0;
}

int pmx_put_bone(PmxBuf *b, const PmxHeader *h, const PmxBone *bone, PmxError *err) {
    int bs = h->bone_index_size;
    unsigned f = bone->flags;
    int32_t i;
    if (put_names(b, bone->name, bone->name_en, err) != 0) return -1;
    put_f32n(b, bone->position, 3);
    if (put_index(b, bs, bone->parent, 0, "parent", err) != 0) return -1;
    put_i32(b, bone->layer);
    put_u16(b, f);
    if (f & PMX_BONE_TAIL_IS_BONE) {
        if (put_index(b, bs, bone->tail_bone, 0, "tail bone", err) != 0) return -1;
    } else {
        put_f32n(b, bone->tail_offset, 3);
    }
    if (f & (PMX_BONE_INHERIT_ROTATION | PMX_BONE_INHERIT_TRANSLATION)) {
        if (put_index(b, bs, bone->inherit_parent, 0, "inherit parent", err) != 0) return -1;
        put_f32(b, bone->inherit_weight);
    }
    if (f & PMX_BONE_FIXED_AXIS) put_f32n(b, bone->fixed_axis, 3);
    if (f & PMX_BONE_LOCAL_AXES) {
        put_f32n(b, bone->local_x, 3);
        put_f32n(b, bone->local_z, 3);
    }
    if (f & PMX_BONE_EXTERNAL_PARENT) put_i32(b, bone->external_parent);
    if (f & PMX_BONE_IK) {
        const PmxIk *ik = &bone->ik;
        if (ik->link_count < 0 || (ik->link_count > 0 && !ik->links)) {
            pmx_set_error(err, "IK link count %ld without links", (long)ik->link_count);
            return -1;
        }
        if (put_index(b, bs, ik->target, 0, "IK target", err) != 0) return -1;
        put_i32(b, ik->loop_count);
        put_f32(b, ik->limit_angle);
        put_i32(b, ik->link_count);
        for (i = 0; i < ik->link_count; i++) {
            const PmxIkLink *l = &ik->links[i];
            if (put_index(b, bs, l->bone, 0, "IK link bone", err) != 0) return -1;
            put_u8(b, l->has_limits);
            if (l->has_limits) {
                put_f32n(b, l->limit_min, 3);
                put_f32n(b, l->limit_max, 3);
            }
        }
    }
    return 0;
}

int pmx_put_morph(PmxBuf *b, const PmxHeader *h, const PmxMorph *m, PmxError *err) {
    int32_t i;
    if (put_names(b, m->name, m->name_en, err) != 0) return -1;
    if (m->type != PMX_MORPH_VERTEX) {
        pmx_set_error(err, "morph type %u is not supported (only vertex morphs, type 1)", (unsigned)m->type);
        return -1;
    }
    if (m->offset_count < 0 || (m->offset_count > 0 && !m->vertex_offsets)) {
        pmx_set_error(err, "offset count %ld without offsets", (long)m->offset_count);
        return -1;
    }
    put_u8(b, m->panel);
    put_u8(b, m->type);
    put_i32(b, m->offset_count);
    for (i = 0; i < m->offset_count; i++) {
        if (put_index(b, h->vertex_index_size, m->vertex_offsets[i].vertex, 1, "morph vertex", err) != 0)
            return -1;
        put_f32n(b, m->vertex_offsets[i].offset, 3);
    }
    return 0;
}

int pmx_put_display_frame(PmxBuf *b, const PmxHeader *h, const PmxDisplayFrame *f, PmxError *err) {
    int32_t i;
    if (put_names(b, f->name, f->name_en, err) != 0) return -1;
    if (f->item_count < 0 || (f->item_count > 0 && !f->items)) {
        pmx_set_error(err, "item count %ld without items", (long)f->item_count);
        return -1;
    }
    put_u8(b, f->special);
    put_i32(b, f->item_count);
    for (i = 0; i < f->item_count; i++) {
        const PmxDisplayItem *it = &f->items[i];
        put_u8(b, it->kind);
        if (it->kind == PMX_DISPLAY_BONE) {
            if (put_index(b, h->bone_index_size, it->index, 0, "display bone", err) != 0) return -1;
        } else if (it->kind == PMX_DISPLAY_MORPH) {
            if (put_index(b, h->morph_index_size, it->index, 0, "display morph", err) != 0) return -1;
        } else {
            pmx_set_error(err, "display item %ld has unknown kind %u", (long)i, (unsigned)it->kind);
            return -1;
        }
    }
    return 0;
}

int pmx_put_rigid_body(PmxBuf *b, const PmxHeader *h, const PmxRigidBody *r, PmxError *err) {
    if (put_names(b, r->name, r->name_en, err) != 0) return -1;
    if (put_index(b, h->bone_index_size, r->bone, 0, "bone", err) != 0) return -1;
    put_u8(b, r->group);
    put_u16(b, r->no_collision_mask);
    put_u8(b, r->shape);
    put_f32n(b, r->size, 3);
    put_f32n(b, r->position, 3);
    put_f32n(b, r->rotation, 3);
    put_f32(b, r->mass);
    put_f32(b, r->linear_damping);
    put_f32(b, r->angular_damping);
    put_f32(b, r->restitution);
    put_f32(b, r->friction);
    put_u8(b, r->physics_mode);
    return 0;
}

int pmx_put_joint(PmxBuf *b, const PmxHeader *h, const PmxJoint *j, PmxError *err) {
    if (put_names(b, j->name, j->name_en, err) != 0) return -1;
    if (j->type != PMX_JOINT_SPRING_6DOF) {
        pmx_set_error(err, "joint type %u is not supported (only type 0, spring 6DOF)", (unsigned)j->type);
        return -1;
    }
    put_u8(b, j->type);
    if (put_index(b, h->rigid_body_index_size, j->rigid_body_a, 0, "rigid body A", err) != 0) return -1;
    if (put_index(b, h->rigid_body_index_size, j->rigid_body_b, 0, "rigid body B", err) != 0) return -1;
    put_f32n(b, j->position, 3);
    put_f32n(b, j->rotation, 3);
    put_f32n(b, j->position_min, 3);
    put_f32n(b, j->position_max, 3);
    put_f32n(b, j->rotation_min, 3);
    put_f32n(b, j->rotation_max, 3);
    put_f32n(b, j->spring_position, 3);
    put_f32n(b, j->spring_rotation, 3);
    return 0;
}

/* ---------------------------------------------------------------- whole model */

static int check_array(int32_t count, const void *p, const char *what, PmxError *err) {
    if (count < 0 || (count > 0 && !p)) {
        pmx_set_error(err, "%s: count %ld with %s array", what, (long)count, p ? "an" : "no");
        return -1;
    }
    return 0;
}

#define WRITE_SECTION(label, count, array, putter)                                        \
    do {                                                                                  \
        int32_t i_;                                                                       \
        if (check_array((count), (array), (label), err) != 0) goto fail;                  \
        put_i32(&b, (count));                                                             \
        for (i_ = 0; i_ < (count); i_++) {                                                \
            if (putter != 0) {                                                            \
                pmx_error_prefix(err, "%s[%ld]", (label), (long)i_);                      \
                goto fail;                                                                \
            }                                                                             \
        }                                                                                 \
    } while (0)

int pmx_write(const PmxModel *m, unsigned char **out_bytes, size_t *out_size, PmxError *err) {
    PmxBuf b = {0};
    const PmxHeader *h = &m->header;
    *out_bytes = NULL;
    *out_size = 0;
    if (pmx_put_header(&b, h, err) != 0) {
        pmx_error_prefix(err, "header");
        goto fail;
    }
    WRITE_SECTION("vertices", m->vertex_count, m->vertices, pmx_put_vertex(&b, h, &m->vertices[i_], err));
    WRITE_SECTION("indices", m->index_count, m->indices, pmx_put_vertex_index(&b, h, m->indices[i_], err));
    WRITE_SECTION("textures", m->texture_count, m->textures, pmx_put_text(&b, m->textures[i_], err));
    WRITE_SECTION("materials", m->material_count, m->materials, pmx_put_material(&b, h, &m->materials[i_], err));
    WRITE_SECTION("bones", m->bone_count, m->bones, pmx_put_bone(&b, h, &m->bones[i_], err));
    WRITE_SECTION("morphs", m->morph_count, m->morphs, pmx_put_morph(&b, h, &m->morphs[i_], err));
    WRITE_SECTION("display frames", m->display_frame_count, m->display_frames,
                  pmx_put_display_frame(&b, h, &m->display_frames[i_], err));
    WRITE_SECTION("rigid bodies", m->rigid_body_count, m->rigid_bodies,
                  pmx_put_rigid_body(&b, h, &m->rigid_bodies[i_], err));
    WRITE_SECTION("joints", m->joint_count, m->joints, pmx_put_joint(&b, h, &m->joints[i_], err));
    if (b.out_of_memory) {
        pmx_set_error(err, "out of memory");
        goto fail;
    }
    *out_bytes = b.data;
    *out_size = b.size;
    return 0;
fail:
    pmx_buf_free(&b);
    return -1;
}
