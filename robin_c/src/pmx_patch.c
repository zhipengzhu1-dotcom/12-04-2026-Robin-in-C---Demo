/* pmx_patch.c - express a model as another model plus replacement records, and rebuild it.
   Two records count as equal when they serialise to the same bytes, which is exactly the
   question "would the files differ here". */
#include <stdlib.h>
#include <string.h>
#include "pmx_internal.h"

static int32_t section_count(const PmxModel *m, int s) {
    switch (s) {
    case PMX_SECTION_VERTICES: return m->vertex_count;
    case PMX_SECTION_INDICES: return m->index_count;
    case PMX_SECTION_TEXTURES: return m->texture_count;
    case PMX_SECTION_MATERIALS: return m->material_count;
    case PMX_SECTION_BONES: return m->bone_count;
    case PMX_SECTION_MORPHS: return m->morph_count;
    case PMX_SECTION_DISPLAY_FRAMES: return m->display_frame_count;
    case PMX_SECTION_RIGID_BODIES: return m->rigid_body_count;
    case PMX_SECTION_JOINTS: return m->joint_count;
    default: return -1;
    }
}

static int put_record(PmxBuf *b, const PmxModel *m, int s, int32_t i, PmxError *err) {
    const PmxHeader *h = &m->header;
    switch (s) {
    case PMX_SECTION_VERTICES: return pmx_put_vertex(b, h, &m->vertices[i], err);
    case PMX_SECTION_INDICES: return pmx_put_vertex_index(b, h, m->indices[i], err);
    case PMX_SECTION_TEXTURES: return pmx_put_text(b, m->textures[i], err);
    case PMX_SECTION_MATERIALS: return pmx_put_material(b, h, &m->materials[i], err);
    case PMX_SECTION_BONES: return pmx_put_bone(b, h, &m->bones[i], err);
    case PMX_SECTION_MORPHS: return pmx_put_morph(b, h, &m->morphs[i], err);
    case PMX_SECTION_DISPLAY_FRAMES: return pmx_put_display_frame(b, h, &m->display_frames[i], err);
    case PMX_SECTION_RIGID_BODIES: return pmx_put_rigid_body(b, h, &m->rigid_bodies[i], err);
    case PMX_SECTION_JOINTS: return pmx_put_joint(b, h, &m->joints[i], err);
    default:
        pmx_set_error(err, "bad section %d", s);
        return -1;
    }
}

static void fill_patch(PmxRecordPatch *p, const PmxModel *m, int s, int32_t i) {
    memset(p, 0, sizeof *p);
    p->section = (uint8_t)s;
    p->element = i;
    switch (s) {
    case PMX_SECTION_VERTICES: p->value.vertex = m->vertices[i]; break;
    case PMX_SECTION_INDICES: p->value.vertex_index = m->indices[i]; break;
    case PMX_SECTION_TEXTURES: p->value.texture = m->textures[i]; break;
    case PMX_SECTION_MATERIALS: p->value.material = m->materials[i]; break;
    case PMX_SECTION_BONES: p->value.bone = m->bones[i]; break;
    case PMX_SECTION_MORPHS: p->value.morph = m->morphs[i]; break;
    case PMX_SECTION_DISPLAY_FRAMES: p->value.display_frame = m->display_frames[i]; break;
    case PMX_SECTION_RIGID_BODIES: p->value.rigid_body = m->rigid_bodies[i]; break;
    case PMX_SECTION_JOINTS: p->value.joint = m->joints[i]; break;
    default: break;
    }
}

static int same_text(const char *a, const char *b) {
    return strcmp(a ? a : "", b ? b : "") == 0;
}

int pmx_patch_diff(const PmxModel *base, const PmxModel *variant, PmxRecordPatch **out_patches,
                   int32_t *out_count, int *out_header_differs, PmxError *err) {
    const PmxHeader *a = &base->header, *b = &variant->header;
    PmxBuf ba = {0}, bb = {0};
    PmxRecordPatch *patches = NULL;
    int32_t n = 0, cap = 0;
    int s;
    *out_patches = NULL;
    *out_count = 0;
    *out_header_differs = 0;
    if (a->version != b->version || a->text_encoding != b->text_encoding ||
        a->additional_uv_count != b->additional_uv_count || a->vertex_index_size != b->vertex_index_size ||
        a->texture_index_size != b->texture_index_size || a->material_index_size != b->material_index_size ||
        a->bone_index_size != b->bone_index_size || a->morph_index_size != b->morph_index_size ||
        a->rigid_body_index_size != b->rigid_body_index_size) {
        pmx_set_error(err, "header globals (version, encoding, UV count or index sizes) differ");
        return 1;
    }
    for (s = 0; s < PMX_SECTION_COUNT; s++) {
        if (section_count(base, s) != section_count(variant, s)) {
            pmx_set_error(err, "%s count differs (%ld vs %ld)", pmx_section_name(s), (long)section_count(base, s),
                          (long)section_count(variant, s));
            return 1;
        }
    }
    *out_header_differs = !(same_text(a->name, b->name) && same_text(a->name_en, b->name_en) &&
                            same_text(a->comment, b->comment) && same_text(a->comment_en, b->comment_en));
    for (s = 0; s < PMX_SECTION_COUNT; s++) {
        int32_t i, count = section_count(base, s);
        for (i = 0; i < count; i++) {
            ba.size = 0;
            bb.size = 0;
            if (put_record(&ba, base, s, i, err) != 0 || put_record(&bb, variant, s, i, err) != 0) {
                pmx_error_prefix(err, "%s[%ld]", pmx_section_name(s), (long)i);
                goto fail;
            }
            if (ba.out_of_memory || bb.out_of_memory) {
                pmx_set_error(err, "out of memory");
                goto fail;
            }
            if (ba.size == bb.size && memcmp(ba.data, bb.data, ba.size) == 0) continue;
            if (n == cap) {
                int32_t ncap = cap ? cap * 2 : 16;
                PmxRecordPatch *np = (PmxRecordPatch *)realloc(patches, (size_t)ncap * sizeof *np);
                if (!np) {
                    pmx_set_error(err, "out of memory");
                    goto fail;
                }
                patches = np;
                cap = ncap;
            }
            fill_patch(&patches[n++], variant, s, i);
        }
    }
    pmx_buf_free(&ba);
    pmx_buf_free(&bb);
    *out_patches = patches;
    *out_count = n;
    return 0;
fail:
    pmx_buf_free(&ba);
    pmx_buf_free(&bb);
    free(patches);
    return -1;
}

int pmx_patch_apply(const PmxModelPatch *patch, PmxModel *out, PmxError *err) {
    const PmxModel *base = patch->base;
    void *copies[PMX_SECTION_COUNT] = {0};
    PmxArena *arena;
    int32_t k;
    memset(out, 0, sizeof *out);
    if (!base) {
        pmx_set_error(err, "patch has no base model");
        return -1;
    }
    if (patch->patch_count < 0 || (patch->patch_count > 0 && !patch->patches)) {
        pmx_set_error(err, "patch count %ld without patches", (long)patch->patch_count);
        return -1;
    }
    arena = pmx_arena_new();
    if (!arena) {
        pmx_set_error(err, "out of memory");
        return -1;
    }
    *out = *base;
    out->storage = arena;
    if (patch->header) out->header = *patch->header;

    for (k = 0; k < patch->patch_count; k++) {
        const PmxRecordPatch *p = &patch->patches[k];
        int s = p->section;
        int32_t count = section_count(base, s);
        size_t elem;
        const void *src;
        if (count < 0) {
            pmx_set_error(err, "patch %ld: unknown section %d", (long)k, s);
            goto fail;
        }
        if (p->element < 0 || p->element >= count) {
            pmx_set_error(err, "patch %ld: %s element %ld is out of range (count %ld)", (long)k,
                          pmx_section_name(s), (long)p->element, (long)count);
            goto fail;
        }
        switch (s) {
        case PMX_SECTION_VERTICES: elem = sizeof(PmxVertex); src = base->vertices; break;
        case PMX_SECTION_INDICES: elem = sizeof(int32_t); src = base->indices; break;
        case PMX_SECTION_TEXTURES: elem = sizeof(const char *); src = base->textures; break;
        case PMX_SECTION_MATERIALS: elem = sizeof(PmxMaterial); src = base->materials; break;
        case PMX_SECTION_BONES: elem = sizeof(PmxBone); src = base->bones; break;
        case PMX_SECTION_MORPHS: elem = sizeof(PmxMorph); src = base->morphs; break;
        case PMX_SECTION_DISPLAY_FRAMES: elem = sizeof(PmxDisplayFrame); src = base->display_frames; break;
        case PMX_SECTION_RIGID_BODIES: elem = sizeof(PmxRigidBody); src = base->rigid_bodies; break;
        default: elem = sizeof(PmxJoint); src = base->joints; break;
        }
        if (!copies[s]) {
            /* first patch in this section: copy the base's array, then point the model at it */
            copies[s] = pmx_arena_alloc(arena, (size_t)count * elem);
            if (!copies[s]) {
                pmx_set_error(err, "out of memory");
                goto fail;
            }
            memcpy(copies[s], src, (size_t)count * elem);
            switch (s) {
            case PMX_SECTION_VERTICES: out->vertices = (const PmxVertex *)copies[s]; break;
            case PMX_SECTION_INDICES: out->indices = (const int32_t *)copies[s]; break;
            case PMX_SECTION_TEXTURES: out->textures = (const char *const *)copies[s]; break;
            case PMX_SECTION_MATERIALS: out->materials = (const PmxMaterial *)copies[s]; break;
            case PMX_SECTION_BONES: out->bones = (const PmxBone *)copies[s]; break;
            case PMX_SECTION_MORPHS: out->morphs = (const PmxMorph *)copies[s]; break;
            case PMX_SECTION_DISPLAY_FRAMES: out->display_frames = (const PmxDisplayFrame *)copies[s]; break;
            case PMX_SECTION_RIGID_BODIES: out->rigid_bodies = (const PmxRigidBody *)copies[s]; break;
            default: out->joints = (const PmxJoint *)copies[s]; break;
            }
        }
        switch (s) {
        case PMX_SECTION_VERTICES: ((PmxVertex *)copies[s])[p->element] = p->value.vertex; break;
        case PMX_SECTION_INDICES: ((int32_t *)copies[s])[p->element] = p->value.vertex_index; break;
        case PMX_SECTION_TEXTURES: ((const char **)copies[s])[p->element] = p->value.texture; break;
        case PMX_SECTION_MATERIALS: ((PmxMaterial *)copies[s])[p->element] = p->value.material; break;
        case PMX_SECTION_BONES: ((PmxBone *)copies[s])[p->element] = p->value.bone; break;
        case PMX_SECTION_MORPHS: ((PmxMorph *)copies[s])[p->element] = p->value.morph; break;
        case PMX_SECTION_DISPLAY_FRAMES: ((PmxDisplayFrame *)copies[s])[p->element] = p->value.display_frame; break;
        case PMX_SECTION_RIGID_BODIES: ((PmxRigidBody *)copies[s])[p->element] = p->value.rigid_body; break;
        default: ((PmxJoint *)copies[s])[p->element] = p->value.joint; break;
        }
    }
    return 0;
fail:
    pmx_model_free(out);
    return -1;
}
