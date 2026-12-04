/*
 * pmxgen - turn a model folder (PMX models + PNG/BMP textures) into C source.
 *
 *   pmxgen [--input DIR] [--output DIR] [--name NAME]
 *
 * For every .pmx file: parse it with pmx_read, prove that pmx_write reproduces the file
 * byte for byte, then emit it as typed const data (PmxModel and friends). A model that differs
 * from an earlier one in a few records is emitted as a PmxModelPatch of it instead.
 * For every other file: it must be a PNG or BMP; its bytes are emitted verbatim with a typed
 * PmxTextureFile record. Anything else stops the generator.
 *
 * Output is deterministic: files are processed in bytewise path order, and nothing depends on
 * time or on the absolute location of the input. All output is built in memory first and only
 * written once everything has succeeded. The generated sources are pure ASCII.
 */
#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "default_paths.h"
#include "pmx.h"
#include "pmx_assets.h"
#include "pmx_fs.h"

#define COUNT_OF(a) (sizeof(a) / sizeof((a)[0]))

/* ---------------------------------------------------------------- errors */

static void die(const char *fmt, ...) {
    va_list ap;
    fflush(stdout);
    fprintf(stderr, "pmxgen: error: ");
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    fprintf(stderr, "\n");
    exit(1);
}

static void *xmalloc(size_t n) {
    void *p = calloc(1, n ? n : 1);
    if (!p) die("out of memory");
    return p;
}

static char *xstrdup(const char *s) {
    size_t n = strlen(s) + 1;
    char *p = (char *)xmalloc(n);
    memcpy(p, s, n);
    return p;
}

/* ---------------------------------------------------------------- string builder */

typedef struct Sb {
    char *data;
    size_t len;
    size_t cap;
} Sb;

static void sb_grow(Sb *s, size_t extra) {
    size_t need = s->len + extra + 1;
    if (need <= s->cap) return;
    {
        size_t cap = s->cap ? s->cap : 65536;
        char *p;
        while (cap < need) cap *= 2;
        p = (char *)realloc(s->data, cap);
        if (!p) die("out of memory");
        s->data = p;
        s->cap = cap;
    }
}

static void sb_putn(Sb *s, const char *p, size_t n) {
    sb_grow(s, n);
    memcpy(s->data + s->len, p, n);
    s->len += n;
    s->data[s->len] = '\0';
}

static void sb_puts(Sb *s, const char *p) {
    sb_putn(s, p, strlen(p));
}

static void sb_putc(Sb *s, char c) {
    sb_putn(s, &c, 1);
}

static void sb_printf(Sb *s, const char *fmt, ...) {
    va_list ap, ap2;
    int n;
    va_start(ap, fmt);
    va_copy(ap2, ap);
    n = vsnprintf(NULL, 0, fmt, ap);
    va_end(ap);
    if (n < 0) die("formatting failed");
    sb_grow(s, (size_t)n);
    vsnprintf(s->data + s->len, (size_t)n + 1, fmt, ap2);
    va_end(ap2);
    s->len += (size_t)n;
}

/* ---------------------------------------------------------------- output files */

typedef struct OutFile {
    char name[160];
    Sb sb;
} OutFile;

#define MAX_OUT 512
static OutFile g_out[MAX_OUT];
static int g_nout;

static Sb *out_file(const char *name) {
    int i;
    for (i = 0; i < g_nout; i++)
        if (strcmp(g_out[i].name, name) == 0) die("internal: output file %s emitted twice", name);
    if (g_nout == MAX_OUT) die("too many output files");
    if (strlen(name) >= sizeof g_out[0].name) die("output file name too long: %s", name);
    strcpy(g_out[g_nout].name, name);
    return &g_out[g_nout++].sb;
}

/* ---------------------------------------------------------------- floats */

static char g_ctx[256];     /* which record is being emitted, for error messages */
static long g_negative_zeros;

static int same_bits(float a, float b) {
    uint32_t x, y;
    memcpy(&x, &a, 4);
    memcpy(&y, &b, 4);
    return x == y;
}

/* A literal is accepted only if it gives the same bits whether a compiler parses it straight
   to float or to double first and then rounds to float. */
static int literal_ok(const char *s, float v) {
    float direct = strtof(s, NULL);
    float via_double = (float)strtod(s, NULL);
    return same_bits(direct, v) && same_bits(via_double, v);
}

/* Shortest decimal that reproduces the float's exact bit pattern, as a C float literal. */
static void fmt_f32(char out[64], float v) {
    uint32_t bits;
    char tmp[64];
    int lo = 1, hi = 9;
    char *e;
    memcpy(&bits, &v, 4);
    if ((bits & 0x7F800000u) == 0x7F800000u)
        die("%s: float bits 0x%08lX are %s; no decimal C literal can express that, so this "
            "generator refuses to emit it", g_ctx, (unsigned long)bits, (bits & 0x007FFFFFu) ? "NaN" : "infinity");
    if ((bits & 0x7FFFFFFFu) == 0) {
        if (bits) g_negative_zeros++;
        strcpy(out, bits ? "-0.0f" : "0.0f"); /* keep the sign of zero */
        return;
    }
    /* 9 significant digits always round-trip binary32; find the fewest that do */
    while (lo < hi) {
        int mid = (lo + hi) / 2;
        snprintf(tmp, sizeof tmp, "%.*g", mid, (double)v);
        if (literal_ok(tmp, v)) hi = mid;
        else lo = mid + 1;
    }
    snprintf(tmp, sizeof tmp, "%.*g", lo, (double)v);
    e = strchr(tmp, 'e');
    if (e && atoi(e + 1) >= 0 && atoi(e + 1) < 9) {
        /* write 100 as "100", not "1e+02" */
        snprintf(tmp, sizeof tmp, "%.*g", atoi(e + 1) + 1, (double)v);
    }
    if (!literal_ok(tmp, v)) die("%s: no exact decimal found for float bits 0x%08lX", g_ctx, (unsigned long)bits);
    if (!strpbrk(tmp, ".e")) strcat(tmp, ".0");
    strcat(tmp, "f");
    strcpy(out, tmp);
}

static void put_f(Sb *s, float v) {
    char b[64];
    fmt_f32(b, v);
    sb_puts(s, b);
}

static void put_fv(Sb *s, const float *v, int n) {
    int i;
    sb_putc(s, '{');
    for (i = 0; i < n; i++) {
        if (i) sb_puts(s, ", ");
        put_f(s, v[i]);
    }
    sb_putc(s, '}');
}

/* ---------------------------------------------------------------- strings */

/* Emit UTF-8 text as an ASCII C string literal. Non-ASCII bytes become 3-digit octal escapes
   (an octal escape stops after 3 digits, so a following digit cannot join it, unlike \x).
   '?' is escaped so no trigraph can form. wrap_indent: continue on a new line after each \n.
   escape_star: also escape '*', for text placed inside a comment. */
static void put_str(Sb *s, const char *utf8, const char *wrap_indent, int escape_star) {
    const unsigned char *p = (const unsigned char *)utf8;
    size_t total = strlen(utf8), piece = 0;
    if (total > 60000)
        die("%s: a string of %lu bytes is too long for a portable C string literal", g_ctx, (unsigned long)total);
    sb_putc(s, '"');
    for (; *p; p++) {
        unsigned c = *p;
        if (piece >= 2000) { /* keep each literal piece far below MSVC's 16 KB limit */
            sb_puts(s, "\" \"");
            piece = 0;
        }
        piece++;
        switch (c) {
        case '\\': sb_puts(s, "\\\\"); break;
        case '"': sb_puts(s, "\\\""); break;
        case '?': sb_puts(s, "\\?"); break;
        case '\r': sb_puts(s, "\\r"); break;
        case '\t': sb_puts(s, "\\t"); break;
        case '\n':
            sb_puts(s, "\\n");
            if (wrap_indent && p[1]) {
                sb_puts(s, "\"\n");
                sb_puts(s, wrap_indent);
                sb_putc(s, '"');
                piece = 0;
            }
            break;
        default:
            if (c == '*' && escape_star) {
                sb_puts(s, "\\052");
            } else if (c >= 0x20 && c < 0x7F) {
                sb_putc(s, (char)c);
                continue;
            } else {
                sb_printf(s, "\\%03o", c);
            }
            /* The escape already ends after 3 digits, but MSVC still warns (C4125) when a digit
               follows it, so split the literal there: "\267" "2". */
            if (p[1] >= '0' && p[1] <= '9') sb_puts(s, "\" \"");
        }
    }
    sb_putc(s, '"');
}

/* ---------------------------------------------------------------- enums and flags */

static const char *const kDeform[] = {"PMX_DEFORM_BDEF1", "PMX_DEFORM_BDEF2", "PMX_DEFORM_BDEF4",
                                      "PMX_DEFORM_SDEF", "PMX_DEFORM_QDEF"};
static const char *const kTextEncoding[] = {"PMX_TEXT_UTF16LE", "PMX_TEXT_UTF8"};
static const char *const kSphere[] = {"PMX_SPHERE_NONE", "PMX_SPHERE_MULTIPLY", "PMX_SPHERE_ADD",
                                      "PMX_SPHERE_SUBTEXTURE"};
static const char *const kPanel[] = {"PMX_PANEL_SYSTEM", "PMX_PANEL_EYEBROW", "PMX_PANEL_EYE",
                                     "PMX_PANEL_MOUTH", "PMX_PANEL_OTHER"};
static const char *const kMorphType[] = {"PMX_MORPH_GROUP", "PMX_MORPH_VERTEX", "PMX_MORPH_BONE",
                                         "PMX_MORPH_UV", "PMX_MORPH_UV1", "PMX_MORPH_UV2", "PMX_MORPH_UV3",
                                         "PMX_MORPH_UV4", "PMX_MORPH_MATERIAL", "PMX_MORPH_FLIP",
                                         "PMX_MORPH_IMPULSE"};
static const char *const kDisplayKind[] = {"PMX_DISPLAY_BONE", "PMX_DISPLAY_MORPH"};
static const char *const kShape[] = {"PMX_SHAPE_SPHERE", "PMX_SHAPE_BOX", "PMX_SHAPE_CAPSULE"};
static const char *const kPhysics[] = {"PMX_PHYSICS_FOLLOW_BONE", "PMX_PHYSICS_DYNAMIC",
                                       "PMX_PHYSICS_DYNAMIC_BONE_ALIGNED"};
static const char *const kJointType[] = {"PMX_JOINT_SPRING_6DOF"};
static const char *const kSection[] = {"PMX_SECTION_VERTICES", "PMX_SECTION_INDICES", "PMX_SECTION_TEXTURES",
                                       "PMX_SECTION_MATERIALS", "PMX_SECTION_BONES", "PMX_SECTION_MORPHS",
                                       "PMX_SECTION_DISPLAY_FRAMES", "PMX_SECTION_RIGID_BODIES",
                                       "PMX_SECTION_JOINTS"};
static const char *const kImageFormat[] = {"PMX_IMAGE_UNKNOWN", "PMX_IMAGE_PNG", "PMX_IMAGE_BMP"};

static void put_enum(Sb *s, unsigned v, const char *const *names, size_t n) {
    if (v < n) sb_puts(s, names[v]);
    else sb_printf(s, "%u", v);
}

typedef struct FlagName {
    unsigned bit;
    const char *name;
} FlagName;

static const FlagName kBoneFlags[] = {
    {PMX_BONE_TAIL_IS_BONE, "PMX_BONE_TAIL_IS_BONE"},
    {PMX_BONE_ROTATABLE, "PMX_BONE_ROTATABLE"},
    {PMX_BONE_MOVABLE, "PMX_BONE_MOVABLE"},
    {PMX_BONE_VISIBLE, "PMX_BONE_VISIBLE"},
    {PMX_BONE_OPERABLE, "PMX_BONE_OPERABLE"},
    {PMX_BONE_IK, "PMX_BONE_IK"},
    {PMX_BONE_INHERIT_LOCAL, "PMX_BONE_INHERIT_LOCAL"},
    {PMX_BONE_INHERIT_ROTATION, "PMX_BONE_INHERIT_ROTATION"},
    {PMX_BONE_INHERIT_TRANSLATION, "PMX_BONE_INHERIT_TRANSLATION"},
    {PMX_BONE_FIXED_AXIS, "PMX_BONE_FIXED_AXIS"},
    {PMX_BONE_LOCAL_AXES, "PMX_BONE_LOCAL_AXES"},
    {PMX_BONE_AFTER_PHYSICS, "PMX_BONE_AFTER_PHYSICS"},
    {PMX_BONE_EXTERNAL_PARENT, "PMX_BONE_EXTERNAL_PARENT"},
};

static const FlagName kMaterialFlags[] = {
    {PMX_MATERIAL_DOUBLE_SIDED, "PMX_MATERIAL_DOUBLE_SIDED"},
    {PMX_MATERIAL_GROUND_SHADOW, "PMX_MATERIAL_GROUND_SHADOW"},
    {PMX_MATERIAL_SELF_SHADOW_MAP, "PMX_MATERIAL_SELF_SHADOW_MAP"},
    {PMX_MATERIAL_SELF_SHADOW, "PMX_MATERIAL_SELF_SHADOW"},
    {PMX_MATERIAL_EDGE, "PMX_MATERIAL_EDGE"},
};

/* Named bits OR'd together; bits without a name are kept as a hex remainder. */
static void put_flags(Sb *s, unsigned v, const FlagName *names, size_t n) {
    unsigned rest = v;
    int first = 1;
    size_t i;
    if (v == 0) {
        sb_puts(s, "0");
        return;
    }
    for (i = 0; i < n; i++) {
        if (v & names[i].bit) {
            if (!first) sb_puts(s, " | ");
            sb_puts(s, names[i].name);
            rest &= ~names[i].bit;
            first = 0;
        }
    }
    if (rest) {
        if (!first) sb_puts(s, " | ");
        sb_printf(s, "0x%04X", rest);
    }
}

/* ---------------------------------------------------------------- field helpers */

static void fld(Sb *s, const char *ind, const char *name) {
    sb_puts(s, ind);
    sb_putc(s, '.');
    sb_puts(s, name);
    sb_puts(s, " = ");
}

static void fld_str(Sb *s, const char *ind, const char *name, const char *v) {
    fld(s, ind, name);
    put_str(s, v, NULL, 0);
    sb_puts(s, ",\n");
}

static void fld_int(Sb *s, const char *ind, const char *name, long v) {
    fld(s, ind, name);
    sb_printf(s, "%ld,\n", v);
}

static void fld_f(Sb *s, const char *ind, const char *name, float v) {
    fld(s, ind, name);
    put_f(s, v);
    sb_puts(s, ",\n");
}

static void fld_fv(Sb *s, const char *ind, const char *name, const float *v, int n) {
    fld(s, ind, name);
    put_fv(s, v, n);
    sb_puts(s, ",\n");
}

static void fld_enum(Sb *s, const char *ind, const char *name, unsigned v, const char *const *names, size_t n) {
    fld(s, ind, name);
    put_enum(s, v, names, n);
    sb_puts(s, ",\n");
}

static void fld_ptr(Sb *s, const char *ind, const char *name, const char *sym) {
    fld(s, ind, name);
    sb_puts(s, sym ? sym : "NULL");
    sb_puts(s, ",\n");
}

/* ---------------------------------------------------------------- records */

static void put_header_fields(Sb *s, const char *ind, const PmxHeader *h) {
    char wrap[64];
    snprintf(wrap, sizeof wrap, "%s    ", ind);
    fld_f(s, ind, "version", h->version);
    fld_enum(s, ind, "text_encoding", h->text_encoding, kTextEncoding, COUNT_OF(kTextEncoding));
    fld_int(s, ind, "additional_uv_count", h->additional_uv_count);
    fld_int(s, ind, "vertex_index_size", h->vertex_index_size);
    fld_int(s, ind, "texture_index_size", h->texture_index_size);
    fld_int(s, ind, "material_index_size", h->material_index_size);
    fld_int(s, ind, "bone_index_size", h->bone_index_size);
    fld_int(s, ind, "morph_index_size", h->morph_index_size);
    fld_int(s, ind, "rigid_body_index_size", h->rigid_body_index_size);
    fld_str(s, ind, "name", h->name);
    fld_str(s, ind, "name_en", h->name_en);
    sb_puts(s, ind);
    sb_puts(s, ".comment =\n");
    sb_puts(s, wrap);
    put_str(s, h->comment, wrap, 0);
    sb_puts(s, ",\n");
    fld_str(s, ind, "comment_en", h->comment_en);
}

static int bone_slots(const PmxVertex *v) {
    return v->deform == PMX_DEFORM_BDEF1 ? 1 : v->deform == PMX_DEFORM_BDEF2 ? 2 : 4;
}

/* One vertex on one line. Only the bone/weight slots the deform type stores are written. */
static void put_vertex_inline(Sb *s, const PmxHeader *h, const PmxVertex *v) {
    int i, nb = bone_slots(v);
    sb_puts(s, ".position = ");
    put_fv(s, v->position, 3);
    sb_puts(s, ", .normal = ");
    put_fv(s, v->normal, 3);
    sb_puts(s, ", .uv = ");
    put_fv(s, v->uv, 2);
    if (h->additional_uv_count) {
        sb_puts(s, ", .additional_uv = {");
        for (i = 0; i < h->additional_uv_count; i++) {
            if (i) sb_puts(s, ", ");
            put_fv(s, v->additional_uv[i], 4);
        }
        sb_putc(s, '}');
    }
    sb_puts(s, ", .deform = ");
    put_enum(s, v->deform, kDeform, COUNT_OF(kDeform));
    sb_puts(s, ", .bone = {");
    for (i = 0; i < nb; i++) sb_printf(s, i ? ", %ld" : "%ld", (long)v->bone[i]);
    sb_putc(s, '}');
    if (v->deform == PMX_DEFORM_BDEF2) {
        sb_puts(s, ", .weight = {");
        put_f(s, v->weight[0]);
        sb_putc(s, '}');
    } else if (v->deform == PMX_DEFORM_BDEF4) {
        sb_puts(s, ", .weight = ");
        put_fv(s, v->weight, 4);
    }
    sb_puts(s, ", .edge_scale = ");
    put_f(s, v->edge_scale);
}

static void put_material_fields(Sb *s, const char *ind, const PmxMaterial *m) {
    fld_str(s, ind, "name", m->name);
    fld_str(s, ind, "name_en", m->name_en);
    fld_fv(s, ind, "diffuse", m->diffuse, 4);
    fld_fv(s, ind, "specular", m->specular, 3);
    fld_f(s, ind, "specular_strength", m->specular_strength);
    fld_fv(s, ind, "ambient", m->ambient, 3);
    fld(s, ind, "flags");
    put_flags(s, m->flags, kMaterialFlags, COUNT_OF(kMaterialFlags));
    sb_puts(s, ",\n");
    fld_fv(s, ind, "edge_color", m->edge_color, 4);
    fld_f(s, ind, "edge_size", m->edge_size);
    fld_int(s, ind, "texture", m->texture);
    fld_int(s, ind, "sphere_texture", m->sphere_texture);
    fld_enum(s, ind, "sphere_mode", m->sphere_mode, kSphere, COUNT_OF(kSphere));
    fld_int(s, ind, "toon_shared", m->toon_shared);
    fld_int(s, ind, "toon", m->toon);
    fld_str(s, ind, "memo", m->memo);
    fld_int(s, ind, "index_count", m->index_count);
}

static void put_ik_links_array(Sb *s, const char *sym, const PmxBone *b) {
    int32_t i;
    sb_printf(s, "static const PmxIkLink %s[%ld] = {\n", sym, (long)b->ik.link_count);
    for (i = 0; i < b->ik.link_count; i++) {
        const PmxIkLink *l = &b->ik.links[i];
        sb_printf(s, "    {.bone = %ld, .has_limits = %u", (long)l->bone, (unsigned)l->has_limits);
        if (l->has_limits) {
            sb_puts(s, ", .limit_min = ");
            put_fv(s, l->limit_min, 3);
            sb_puts(s, ", .limit_max = ");
            put_fv(s, l->limit_max, 3);
        }
        sb_puts(s, "},\n");
    }
    sb_puts(s, "};\n\n");
}

/* Only the optional fields the flags say are in the file are written. */
static void put_bone_fields(Sb *s, const char *ind, const PmxBone *b, const char *links_sym) {
    unsigned f = b->flags;
    fld_str(s, ind, "name", b->name);
    fld_str(s, ind, "name_en", b->name_en);
    fld_fv(s, ind, "position", b->position, 3);
    fld_int(s, ind, "parent", b->parent);
    fld_int(s, ind, "layer", b->layer);
    fld(s, ind, "flags");
    put_flags(s, f, kBoneFlags, COUNT_OF(kBoneFlags));
    sb_puts(s, ",\n");
    if (f & PMX_BONE_TAIL_IS_BONE) fld_int(s, ind, "tail_bone", b->tail_bone);
    else fld_fv(s, ind, "tail_offset", b->tail_offset, 3);
    if (f & (PMX_BONE_INHERIT_ROTATION | PMX_BONE_INHERIT_TRANSLATION)) {
        fld_int(s, ind, "inherit_parent", b->inherit_parent);
        fld_f(s, ind, "inherit_weight", b->inherit_weight);
    }
    if (f & PMX_BONE_FIXED_AXIS) fld_fv(s, ind, "fixed_axis", b->fixed_axis, 3);
    if (f & PMX_BONE_LOCAL_AXES) {
        fld_fv(s, ind, "local_x", b->local_x, 3);
        fld_fv(s, ind, "local_z", b->local_z, 3);
    }
    if (f & PMX_BONE_EXTERNAL_PARENT) fld_int(s, ind, "external_parent", b->external_parent);
    if (f & PMX_BONE_IK) {
        fld(s, ind, "ik");
        sb_printf(s, "{.target = %ld, .loop_count = %ld, .limit_angle = ", (long)b->ik.target, (long)b->ik.loop_count);
        put_f(s, b->ik.limit_angle);
        sb_printf(s, ", .link_count = %ld, .links = %s},\n", (long)b->ik.link_count, links_sym ? links_sym : "NULL");
    }
}

static void put_morph_offsets_array(Sb *s, const char *sym, const PmxMorph *m) {
    int32_t i;
    sb_printf(s, "static const PmxVertexMorphOffset %s[%ld] = {\n", sym, (long)m->offset_count);
    for (i = 0; i < m->offset_count; i++) {
        sb_printf(s, "    {.vertex = %ld, .offset = ", (long)m->vertex_offsets[i].vertex);
        put_fv(s, m->vertex_offsets[i].offset, 3);
        sb_puts(s, "},\n");
    }
    sb_puts(s, "};\n\n");
}

static void put_morph_fields(Sb *s, const char *ind, const PmxMorph *m, const char *offsets_sym) {
    fld_str(s, ind, "name", m->name);
    fld_str(s, ind, "name_en", m->name_en);
    fld_enum(s, ind, "panel", m->panel, kPanel, COUNT_OF(kPanel));
    fld_enum(s, ind, "type", m->type, kMorphType, COUNT_OF(kMorphType));
    fld_int(s, ind, "offset_count", m->offset_count);
    fld_ptr(s, ind, "vertex_offsets", offsets_sym);
}

static void put_frame_items_array(Sb *s, const char *sym, const PmxDisplayFrame *f) {
    int32_t i;
    sb_printf(s, "static const PmxDisplayItem %s[%ld] = {\n", sym, (long)f->item_count);
    for (i = 0; i < f->item_count; i++) {
        sb_puts(s, "    {.kind = ");
        put_enum(s, f->items[i].kind, kDisplayKind, COUNT_OF(kDisplayKind));
        sb_printf(s, ", .index = %ld},\n", (long)f->items[i].index);
    }
    sb_puts(s, "};\n\n");
}

static void put_frame_fields(Sb *s, const char *ind, const PmxDisplayFrame *f, const char *items_sym) {
    fld_str(s, ind, "name", f->name);
    fld_str(s, ind, "name_en", f->name_en);
    fld_int(s, ind, "special", f->special);
    fld_int(s, ind, "item_count", f->item_count);
    fld_ptr(s, ind, "items", items_sym);
}

static void put_rigid_fields(Sb *s, const char *ind, const PmxRigidBody *r) {
    fld_str(s, ind, "name", r->name);
    fld_str(s, ind, "name_en", r->name_en);
    fld_int(s, ind, "bone", r->bone);
    fld_int(s, ind, "group", r->group);
    fld(s, ind, "no_collision_mask");
    sb_printf(s, "0x%04X,\n", (unsigned)r->no_collision_mask);
    fld_enum(s, ind, "shape", r->shape, kShape, COUNT_OF(kShape));
    fld_fv(s, ind, "size", r->size, 3);
    fld_fv(s, ind, "position", r->position, 3);
    fld_fv(s, ind, "rotation", r->rotation, 3);
    fld_f(s, ind, "mass", r->mass);
    fld_f(s, ind, "linear_damping", r->linear_damping);
    fld_f(s, ind, "angular_damping", r->angular_damping);
    fld_f(s, ind, "restitution", r->restitution);
    fld_f(s, ind, "friction", r->friction);
    fld_enum(s, ind, "physics_mode", r->physics_mode, kPhysics, COUNT_OF(kPhysics));
}

static void put_joint_fields(Sb *s, const char *ind, const PmxJoint *j) {
    fld_str(s, ind, "name", j->name);
    fld_str(s, ind, "name_en", j->name_en);
    fld_enum(s, ind, "type", j->type, kJointType, COUNT_OF(kJointType));
    fld_int(s, ind, "rigid_body_a", j->rigid_body_a);
    fld_int(s, ind, "rigid_body_b", j->rigid_body_b);
    fld_fv(s, ind, "position", j->position, 3);
    fld_fv(s, ind, "rotation", j->rotation, 3);
    fld_fv(s, ind, "position_min", j->position_min, 3);
    fld_fv(s, ind, "position_max", j->position_max, 3);
    fld_fv(s, ind, "rotation_min", j->rotation_min, 3);
    fld_fv(s, ind, "rotation_max", j->rotation_max, 3);
    fld_fv(s, ind, "spring_position", j->spring_position, 3);
    fld_fv(s, ind, "spring_rotation", j->spring_rotation, 3);
}

/* ---------------------------------------------------------------- folder items */

typedef struct Item {
    char *path;              /* relative to the input folder, '/' separators, UTF-8 */
    char symbol[128];
    int is_model;
    unsigned char *bytes;
    size_t size;
    /* models */
    PmxModel model;
    int patch_of;            /* index of the base model's Item, or -1 */
    PmxRecordPatch *patches;
    int32_t patch_count;
    int header_differs;
    /* textures */
    PmxImageInfo image;
} Item;

typedef struct Gen {
    const char *input;
    const char *output;
    const char *name;
    Item *items;
    int count;
} Gen;

/* ASCII names for the files of this model folder (the originals are Chinese). Files not
   listed get a name derived from the ASCII characters of their path. */
static const struct {
    const char *path; /* UTF-8, octal-escaped */
    const char *slug;
} kKnownNames[] = {
    {"\347\237\245\346\233\264\351\270\237.pmx", "body"}, /* "Robin" */
    {"\347\237\245\346\233\264\351\270\237\350\203\270\351\203\250\344\270\216\346\211\213\351\203\250"
     "\346\227\240\347\242\260\346\222\236.pmx", "body_nocollide"}, /* "Robin, chest and hands without collision" */
    {"\347\237\245\346\233\264\351\270\237_\347\277\205\350\206\200.pmx", "wings"},
    {"\347\237\245\346\233\264\351\270\237_\351\272\246\345\205\213\351\243\216.pmx", "microphone"},
    {"tex/\344\275\223.png", "tex_body_png"},
    {"tex/\344\275\223" "2.png", "tex_body2_png"},
    {"tex/\345\217\221+.bmp", "tex_hair_plus_bmp"},
    {"tex/\345\217\221+.png", "tex_hair_plus_png"},
    {"tex/\346\255\246\345\231\250.png", "tex_weapon_png"},
    {"tex/\347\277\205\350\206\200.png", "tex_wings_png"},
    {"tex/\350\202\214+.png", "tex_skin_plus_png"},
    {"tex/\351\207\221\345\261\236+.bmp", "tex_metal_plus_bmp"},
    {"tex/\351\242\234.png", "tex_face_png"},
};

static int ends_with_ci(const char *s, const char *suffix) {
    size_t n = strlen(s), m = strlen(suffix), i;
    if (m > n) return 0;
    for (i = 0; i < m; i++) {
        char a = s[n - m + i], b = suffix[i];
        if (a >= 'A' && a <= 'Z') a = (char)(a - 'A' + 'a');
        if (a != b) return 0;
    }
    return 1;
}

static void make_slug(const Item *it, int index, char *out, size_t cap) {
    size_t i, o = 0, n;
    char tmp[256];
    for (i = 0; i < COUNT_OF(kKnownNames); i++) {
        if (strcmp(kKnownNames[i].path, it->path) == 0) {
            snprintf(out, cap, "%s", kKnownNames[i].slug);
            return;
        }
    }
    n = strlen(it->path);
    if (it->is_model) n -= 4; /* drop ".pmx" */
    for (i = 0; i < n && o + 1 < sizeof tmp; i++) {
        unsigned char c = (unsigned char)it->path[i];
        if (c >= 0x80) continue; /* non-ASCII: no ASCII spelling to borrow */
        if (c >= 'A' && c <= 'Z') c = (unsigned char)(c - 'A' + 'a');
        if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')) tmp[o++] = (char)c;
        else if (o > 0 && tmp[o - 1] != '_') tmp[o++] = '_';
    }
    while (o > 0 && tmp[o - 1] == '_') o--;
    tmp[o] = '\0';
    if (o == 0) snprintf(out, cap, "%s%d", it->is_model ? "model" : "file", index);
    else snprintf(out, cap, "%s", tmp);
}

static void assign_symbols(Gen *g) {
    int i, j;
    for (i = 0; i < g->count; i++) {
        char slug[128], sym[128];
        int suffix = 1;
        make_slug(&g->items[i], i, slug, sizeof slug);
        snprintf(sym, sizeof sym, "%s_%s", g->name, slug);
        for (;;) {
            int clash = 0;
            for (j = 0; j < i; j++)
                if (strcmp(g->items[j].symbol, sym) == 0) clash = 1;
            if (!clash) break;
            snprintf(sym, sizeof sym, "%s_%s_%d", g->name, slug, ++suffix);
        }
        strcpy(g->items[i].symbol, sym);
    }
}

/* ---------------------------------------------------------------- reading the folder */

static void report_mismatch(const char *what, const unsigned char *a, size_t na, const unsigned char *b, size_t nb) {
    size_t i, n = na < nb ? na : nb;
    for (i = 0; i < n && a[i] == b[i]; i++) {
    }
    die("%s: rewritten bytes differ from the original (sizes %lu vs %lu, first difference at byte %lu); "
        "refusing to generate data that would not round-trip", what, (unsigned long)na, (unsigned long)nb,
        (unsigned long)i);
}

static void load_model(Item *it, const char *full_path) {
    PmxError err;
    unsigned char *back;
    size_t back_size;
    int32_t i, deform[3] = {0, 0, 0}, ik = 0;
    long offsets = 0;
    if (pmx_read(it->bytes, it->size, &it->model, &err) != 0) die("%s: %s", full_path, err.message);
    if (pmx_write(&it->model, &back, &back_size, &err) != 0) die("%s: writer failed: %s", full_path, err.message);
    if (back_size != it->size || memcmp(back, it->bytes, it->size) != 0)
        report_mismatch(full_path, back, back_size, it->bytes, it->size);
    free(back);
    for (i = 0; i < it->model.vertex_count; i++) deform[it->model.vertices[i].deform]++;
    for (i = 0; i < it->model.bone_count; i++) ik += (it->model.bones[i].flags & PMX_BONE_IK) != 0;
    for (i = 0; i < it->model.morph_count; i++) offsets += it->model.morphs[i].offset_count;
    printf("  model    %-34s %ld vertices (BDEF1 %ld, BDEF2 %ld, BDEF4 %ld), %u additional UV, %ld indices, "
           "%ld textures, %ld materials, %ld bones (%ld IK), %ld morphs (%ld offsets), %ld display frames, "
           "%ld rigid bodies, %ld joints; read+write reproduces all %lu bytes\n",
           it->path, (long)it->model.vertex_count, (long)deform[0], (long)deform[1], (long)deform[2],
           (unsigned)it->model.header.additional_uv_count, (long)it->model.index_count,
           (long)it->model.texture_count, (long)it->model.material_count, (long)it->model.bone_count, (long)ik,
           (long)it->model.morph_count, offsets, (long)it->model.display_frame_count,
           (long)it->model.rigid_body_count, (long)it->model.joint_count, (unsigned long)it->size);
}

static void load_folder(Gen *g) {
    char **paths;
    int n, i;
    PmxError err;
    if (pmx_fs_list_files(g->input, &paths, &n, &err) != 0) die("%s", err.message);
    if (n == 0) die("no files in \"%s\"", g->input);
    g->items = (Item *)xmalloc((size_t)n * sizeof(Item));
    g->count = n;
    printf("pmxgen: %d files in %s\n", n, g->input);
    for (i = 0; i < n; i++) {
        Item *it = &g->items[i];
        char *full = pmx_fs_join(g->input, paths[i]);
        if (!full) die("out of memory");
        it->path = xstrdup(paths[i]);
        it->patch_of = -1;
        if (pmx_fs_read_file(full, &it->bytes, &it->size, &err) != 0) die("%s", err.message);
        if (ends_with_ci(it->path, ".pmx")) {
            it->is_model = 1;
            load_model(it, full);
        } else {
            if (pmx_image_probe(it->bytes, it->size, &it->image, &err) != 0)
                die("%s: unsupported file (%s); only .pmx models and PNG/BMP textures are handled", full,
                    err.message);
            if (it->size > 0xFFFFFFFFu) die("%s: texture larger than 4 GB", full);
            printf("  texture  %-34s %s %lux%lu %u bpp, %lu bytes kept verbatim\n", it->path,
                   pmx_image_format_name(it->image.format), (unsigned long)it->image.width,
                   (unsigned long)it->image.height, (unsigned)it->image.bits_per_pixel, (unsigned long)it->size);
        }
        free(full);
    }
    pmx_fs_free_list(paths, n);
}

static long total_records(const PmxModel *m) {
    return (long)m->vertex_count + m->index_count + m->texture_count + m->material_count + m->bone_count +
           m->morph_count + m->display_frame_count + m->rigid_body_count + m->joint_count;
}

static const char *patch_record_name(const PmxRecordPatch *p) {
    switch (p->section) {
    case PMX_SECTION_TEXTURES: return p->value.texture;
    case PMX_SECTION_MATERIALS: return p->value.material.name;
    case PMX_SECTION_BONES: return p->value.bone.name;
    case PMX_SECTION_MORPHS: return p->value.morph.name;
    case PMX_SECTION_DISPLAY_FRAMES: return p->value.display_frame.name;
    case PMX_SECTION_RIGID_BODIES: return p->value.rigid_body.name;
    case PMX_SECTION_JOINTS: return p->value.joint.name;
    default: return "";
    }
}

/* A model whose record counts and globals match an earlier standalone model, and which differs
   from it in at most 10% of its records, is stored as a patch of the closest such model. */
static void find_variants(Gen *g) {
    int i, j;
    for (i = 0; i < g->count; i++) {
        Item *it = &g->items[i];
        PmxRecordPatch *best = NULL;
        int32_t best_count = 0;
        int best_base = -1, best_hdr = 0;
        if (!it->is_model) continue;
        for (j = 0; j < i; j++) {
            Item *base = &g->items[j];
            PmxRecordPatch *patches;
            int32_t count;
            int hdr, rc;
            PmxError err;
            if (!base->is_model || base->patch_of >= 0) continue;
            rc = pmx_patch_diff(&base->model, &it->model, &patches, &count, &hdr, &err);
            if (rc < 0) die("%s vs %s: %s", it->path, base->path, err.message);
            if (rc > 0) continue; /* not comparable: counts or globals differ */
            if (best_base < 0 || count < best_count) {
                free(best);
                best = patches;
                best_count = count;
                best_base = j;
                best_hdr = hdr;
            } else {
                free(patches);
            }
        }
        if (best_base >= 0 && (long)best_count * 10 <= total_records(&it->model)) {
            Item *base = &g->items[best_base];
            PmxModelPatch mp;
            PmxModel rebuilt;
            PmxError err;
            unsigned char *bytes;
            size_t size;
            int32_t k;
            it->patch_of = best_base;
            it->patches = best;
            it->patch_count = best_count;
            it->header_differs = best_hdr;
            /* prove the patch rebuilds the file exactly before relying on it */
            mp.base = &base->model;
            mp.header = best_hdr ? &it->model.header : NULL;
            mp.patch_count = best_count;
            mp.patches = best;
            if (pmx_patch_apply(&mp, &rebuilt, &err) != 0) die("%s: %s", it->path, err.message);
            if (pmx_write(&rebuilt, &bytes, &size, &err) != 0) die("%s: %s", it->path, err.message);
            if (size != it->size || memcmp(bytes, it->bytes, size) != 0)
                report_mismatch(it->path, bytes, size, it->bytes, it->size);
            free(bytes);
            pmx_model_free(&rebuilt);
            printf("  variant  %s = %s with %ld of %ld records replaced%s:\n", it->path, base->path,
                   (long)best_count, total_records(&it->model), best_hdr ? " and its own header" : "");
            for (k = 0; k < best_count; k++)
                printf("             %s[%ld] %s\n", pmx_section_name(best[k].section), (long)best[k].element,
                       patch_record_name(&best[k]));
        } else {
            free(best);
        }
    }
}

/* Every texture path a model names should be a file of the folder (informational). */
static void check_texture_references(const Gen *g) {
    int i, j, k, unreferenced = 0, missing = 0;
    for (i = 0; i < g->count; i++) {
        const Item *it = &g->items[i];
        if (!it->is_model) continue;
        for (k = 0; k < it->model.texture_count; k++) {
            char path[512];
            char *q;
            int found = 0;
            snprintf(path, sizeof path, "%s", it->model.textures[k]);
            for (q = path; *q; q++)
                if (*q == '\\') *q = '/';
            for (j = 0; j < g->count; j++)
                if (!g->items[j].is_model && strcmp(g->items[j].path, path) == 0) found = 1;
            if (!found) {
                printf("  note: %s names texture %s, which is not in the folder\n", it->path, path);
                missing++;
            }
        }
    }
    for (j = 0; j < g->count; j++) {
        int used = 0;
        if (g->items[j].is_model) continue;
        for (i = 0; i < g->count && !used; i++) {
            const Item *it = &g->items[i];
            if (!it->is_model) continue;
            for (k = 0; k < it->model.texture_count; k++) {
                char path[512];
                char *q;
                snprintf(path, sizeof path, "%s", it->model.textures[k]);
                for (q = path; *q; q++)
                    if (*q == '\\') *q = '/';
                if (strcmp(path, g->items[j].path) == 0) used = 1;
            }
        }
        if (!used) {
            printf("  note: texture %s is not referenced by any model\n", g->items[j].path);
            unreferenced++;
        }
    }
    if (!missing && !unreferenced) printf("  every texture a model names is in the folder, and every texture is used\n");
}

/* ---------------------------------------------------------------- emitting */

static void put_banner(Sb *s, const Item *it, const char *contents) {
    sb_puts(s, "/* Generated by pmxgen (tools/pmxgen.c). Do not edit: run build.bat to regenerate.\n");
    if (it) {
        sb_puts(s, " * Source file (UTF-8, escaped): ");
        put_str(s, it->path, NULL, 1);
        sb_puts(s, "\n");
    }
    sb_printf(s, " * Contents: %s\n", contents);
    sb_puts(s, " * Licence: the model's terms forbid redistribution, commercial use and any use for AI\n"
               " * training or generative-AI datasets. This file carries the same terms; see README.md.\n"
               " */\n\n");
}

static void emit_include(Sb *s, const Gen *g) {
    sb_printf(s, "#include \"%s_data.h\"\n\n", g->name);
}

static void emit_vertices_file(const Gen *g, const Item *it) {
    const PmxModel *m = &it->model;
    char fname[200], what[200];
    long negz;
    Sb *s;
    int32_t i;
    if (m->vertex_count == 0) return;
    snprintf(fname, sizeof fname, "%s_vertices.c", it->symbol);
    snprintf(what, sizeof what, "the %ld vertices of %s", (long)m->vertex_count, it->symbol);
    s = out_file(fname);
    put_banner(s, it, what);
    emit_include(s, g);
    sb_printf(s, "const PmxVertex %s_vertices[%ld] = {\n", it->symbol, (long)m->vertex_count);
    negz = g_negative_zeros;
    for (i = 0; i < m->vertex_count; i++) {
        snprintf(g_ctx, sizeof g_ctx, "%s vertices[%ld]", it->symbol, (long)i);
        sb_printf(s, "    /* %ld */ {", (long)i);
        put_vertex_inline(s, &m->header, &m->vertices[i]);
        sb_puts(s, "},\n");
    }
    sb_puts(s, "};\n");
    printf("  emit     %-34s %ld negative zeros kept in the vertex data\n", fname, g_negative_zeros - negz);
}

static void emit_model_file(const Gen *g, const Item *it) {
    const PmxModel *m = &it->model;
    const char *sym = it->symbol;
    char fname[200], what[300], arr[200];
    Sb *s;
    int32_t i;
    snprintf(fname, sizeof fname, "%s.c", sym);
    snprintf(what, sizeof what, "model %s: header, indices, textures, materials, bones, morphs, display frames, "
                                "rigid bodies and joints (vertices are in %s_vertices.c)", sym, sym);
    s = out_file(fname);
    put_banner(s, it, what);
    emit_include(s, g);

    /* indices */
    if (m->index_count > 0) {
        snprintf(g_ctx, sizeof g_ctx, "%s indices", sym);
        sb_printf(s, "/* ---- indices: %ld (%ld triangles), 3 per triangle */\n", (long)m->index_count,
                  (long)(m->index_count / 3));
        sb_printf(s, "static const int32_t %s_indices[%ld] = {\n", sym, (long)m->index_count);
        for (i = 0; i < m->index_count; i++) {
            if (i % 24 == 0) sb_puts(s, "    ");
            sb_printf(s, "%ld,", (long)m->indices[i]);
            sb_puts(s, (i % 24 == 23 || i + 1 == m->index_count) ? "\n" : (i % 3 == 2) ? "  " : " ");
        }
        sb_puts(s, "};\n\n");
    }

    /* textures */
    if (m->texture_count > 0) {
        sb_printf(s, "/* ---- texture paths, relative to the .pmx */\n");
        sb_printf(s, "static const char *const %s_textures[%ld] = {\n", sym, (long)m->texture_count);
        for (i = 0; i < m->texture_count; i++) {
            snprintf(g_ctx, sizeof g_ctx, "%s textures[%ld]", sym, (long)i);
            sb_puts(s, "    ");
            put_str(s, m->textures[i], NULL, 0);
            sb_printf(s, ", /* %ld */\n", (long)i);
        }
        sb_puts(s, "};\n\n");
    }

    /* materials */
    if (m->material_count > 0) {
        sb_printf(s, "/* ---- materials */\n");
        sb_printf(s, "static const PmxMaterial %s_materials[%ld] = {\n", sym, (long)m->material_count);
        for (i = 0; i < m->material_count; i++) {
            snprintf(g_ctx, sizeof g_ctx, "%s materials[%ld]", sym, (long)i);
            sb_printf(s, "    { /* material %ld */\n", (long)i);
            put_material_fields(s, "        ", &m->materials[i]);
            sb_puts(s, "    },\n");
        }
        sb_puts(s, "};\n\n");
    }

    /* bones (IK link arrays first) */
    if (m->bone_count > 0) {
        sb_printf(s, "/* ---- bones */\n");
        for (i = 0; i < m->bone_count; i++) {
            const PmxBone *b = &m->bones[i];
            if ((b->flags & PMX_BONE_IK) && b->ik.link_count > 0) {
                snprintf(g_ctx, sizeof g_ctx, "%s bones[%ld] IK links", sym, (long)i);
                snprintf(arr, sizeof arr, "%s_bone%ld_ik_links", sym, (long)i);
                put_ik_links_array(s, arr, b);
            }
        }
        sb_printf(s, "static const PmxBone %s_bones[%ld] = {\n", sym, (long)m->bone_count);
        for (i = 0; i < m->bone_count; i++) {
            const PmxBone *b = &m->bones[i];
            int has_links = (b->flags & PMX_BONE_IK) && b->ik.link_count > 0;
            snprintf(g_ctx, sizeof g_ctx, "%s bones[%ld]", sym, (long)i);
            snprintf(arr, sizeof arr, "%s_bone%ld_ik_links", sym, (long)i);
            sb_printf(s, "    { /* bone %ld */\n", (long)i);
            put_bone_fields(s, "        ", b, has_links ? arr : NULL);
            sb_puts(s, "    },\n");
        }
        sb_puts(s, "};\n\n");
    }

    /* morphs (offset arrays first) */
    if (m->morph_count > 0) {
        sb_printf(s, "/* ---- morphs */\n");
        for (i = 0; i < m->morph_count; i++) {
            if (m->morphs[i].offset_count > 0) {
                snprintf(g_ctx, sizeof g_ctx, "%s morphs[%ld] offsets", sym, (long)i);
                snprintf(arr, sizeof arr, "%s_morph%ld_offsets", sym, (long)i);
                put_morph_offsets_array(s, arr, &m->morphs[i]);
            }
        }
        sb_printf(s, "static const PmxMorph %s_morphs[%ld] = {\n", sym, (long)m->morph_count);
        for (i = 0; i < m->morph_count; i++) {
            snprintf(g_ctx, sizeof g_ctx, "%s morphs[%ld]", sym, (long)i);
            snprintf(arr, sizeof arr, "%s_morph%ld_offsets", sym, (long)i);
            sb_printf(s, "    { /* morph %ld */\n", (long)i);
            put_morph_fields(s, "        ", &m->morphs[i], m->morphs[i].offset_count > 0 ? arr : NULL);
            sb_puts(s, "    },\n");
        }
        sb_puts(s, "};\n\n");
    }

    /* display frames (item arrays first) */
    if (m->display_frame_count > 0) {
        sb_printf(s, "/* ---- display frames */\n");
        for (i = 0; i < m->display_frame_count; i++) {
            if (m->display_frames[i].item_count > 0) {
                snprintf(arr, sizeof arr, "%s_frame%ld_items", sym, (long)i);
                put_frame_items_array(s, arr, &m->display_frames[i]);
            }
        }
        sb_printf(s, "static const PmxDisplayFrame %s_display_frames[%ld] = {\n", sym, (long)m->display_frame_count);
        for (i = 0; i < m->display_frame_count; i++) {
            snprintf(g_ctx, sizeof g_ctx, "%s display_frames[%ld]", sym, (long)i);
            snprintf(arr, sizeof arr, "%s_frame%ld_items", sym, (long)i);
            sb_printf(s, "    { /* display frame %ld */\n", (long)i);
            put_frame_fields(s, "        ", &m->display_frames[i], m->display_frames[i].item_count > 0 ? arr : NULL);
            sb_puts(s, "    },\n");
        }
        sb_puts(s, "};\n\n");
    }

    /* rigid bodies */
    if (m->rigid_body_count > 0) {
        sb_printf(s, "/* ---- rigid bodies */\n");
        sb_printf(s, "static const PmxRigidBody %s_rigid_bodies[%ld] = {\n", sym, (long)m->rigid_body_count);
        for (i = 0; i < m->rigid_body_count; i++) {
            snprintf(g_ctx, sizeof g_ctx, "%s rigid_bodies[%ld]", sym, (long)i);
            sb_printf(s, "    { /* rigid body %ld */\n", (long)i);
            put_rigid_fields(s, "        ", &m->rigid_bodies[i]);
            sb_puts(s, "    },\n");
        }
        sb_puts(s, "};\n\n");
    }

    /* joints */
    if (m->joint_count > 0) {
        sb_printf(s, "/* ---- joints */\n");
        sb_printf(s, "static const PmxJoint %s_joints[%ld] = {\n", sym, (long)m->joint_count);
        for (i = 0; i < m->joint_count; i++) {
            snprintf(g_ctx, sizeof g_ctx, "%s joints[%ld]", sym, (long)i);
            sb_printf(s, "    { /* joint %ld */\n", (long)i);
            put_joint_fields(s, "        ", &m->joints[i]);
            sb_puts(s, "    },\n");
        }
        sb_puts(s, "};\n\n");
    }

    /* the model */
    snprintf(g_ctx, sizeof g_ctx, "%s header", sym);
    sb_printf(s, "/* ---- the model */\n");
    sb_printf(s, "const PmxModel %s = {\n", sym);
    sb_puts(s, "    .header = {\n");
    put_header_fields(s, "        ", &m->header);
    sb_puts(s, "    },\n");
#define COUNT_AND_ARRAY(count_name, count, array_name, suffix)                                          \
    do {                                                                                                \
        sb_printf(s, "    .%s = %ld,\n", count_name, (long)(count));                                    \
        if ((count) > 0) sb_printf(s, "    .%s = %s_%s,\n", array_name, sym, suffix);                    \
        else sb_printf(s, "    .%s = NULL,\n", array_name);                                               \
    } while (0)
    COUNT_AND_ARRAY("vertex_count", m->vertex_count, "vertices", "vertices");
    COUNT_AND_ARRAY("index_count", m->index_count, "indices", "indices");
    COUNT_AND_ARRAY("texture_count", m->texture_count, "textures", "textures");
    COUNT_AND_ARRAY("material_count", m->material_count, "materials", "materials");
    COUNT_AND_ARRAY("bone_count", m->bone_count, "bones", "bones");
    COUNT_AND_ARRAY("morph_count", m->morph_count, "morphs", "morphs");
    COUNT_AND_ARRAY("display_frame_count", m->display_frame_count, "display_frames", "display_frames");
    COUNT_AND_ARRAY("rigid_body_count", m->rigid_body_count, "rigid_bodies", "rigid_bodies");
    COUNT_AND_ARRAY("joint_count", m->joint_count, "joints", "joints");
#undef COUNT_AND_ARRAY
    sb_puts(s, "    .storage = NULL,\n};\n");
}

static void emit_patch_file(const Gen *g, const Item *it) {
    const Item *base = &g->items[it->patch_of];
    const char *sym = it->symbol;
    char fname[200], what[300], arr[200];
    Sb *s;
    int32_t k;
    snprintf(fname, sizeof fname, "%s.c", sym);
    snprintf(what, sizeof what, "model %s, stored as %s plus the %ld records in which the files differ", sym,
             base->symbol, (long)it->patch_count);
    s = out_file(fname);
    put_banner(s, it, what);
    emit_include(s, g);
    sb_printf(s, "/* %s is byte-for-byte identical to %s except for the records below (found by\n"
                 "   comparing every record's serialised bytes). pmx_patch_apply() rebuilds the full model:\n"
                 "   unpatched arrays, vertices included, are shared with %s, not copied. */\n\n",
              sym, base->symbol, base->symbol);

    /* nested arrays of the replacement records */
    for (k = 0; k < it->patch_count; k++) {
        const PmxRecordPatch *p = &it->patches[k];
        snprintf(g_ctx, sizeof g_ctx, "%s patch %ld", sym, (long)k);
        if (p->section == PMX_SECTION_BONES && (p->value.bone.flags & PMX_BONE_IK) && p->value.bone.ik.link_count > 0) {
            snprintf(arr, sizeof arr, "%s_patch%ld_ik_links", sym, (long)k);
            put_ik_links_array(s, arr, &p->value.bone);
        } else if (p->section == PMX_SECTION_MORPHS && p->value.morph.offset_count > 0) {
            snprintf(arr, sizeof arr, "%s_patch%ld_offsets", sym, (long)k);
            put_morph_offsets_array(s, arr, &p->value.morph);
        } else if (p->section == PMX_SECTION_DISPLAY_FRAMES && p->value.display_frame.item_count > 0) {
            snprintf(arr, sizeof arr, "%s_patch%ld_items", sym, (long)k);
            put_frame_items_array(s, arr, &p->value.display_frame);
        }
    }

    if (it->header_differs) {
        snprintf(g_ctx, sizeof g_ctx, "%s header", sym);
        sb_printf(s, "static const PmxHeader %s_header = {\n", sym);
        put_header_fields(s, "    ", &it->model.header);
        sb_puts(s, "};\n\n");
    }

    if (it->patch_count > 0) {
        sb_printf(s, "static const PmxRecordPatch %s_patches[%ld] = {\n", sym, (long)it->patch_count);
        for (k = 0; k < it->patch_count; k++) {
            const PmxRecordPatch *p = &it->patches[k];
            const char *ind = "            ";
            snprintf(g_ctx, sizeof g_ctx, "%s patch %ld", sym, (long)k);
            sb_printf(s, "    { /* %s[%ld] */\n", pmx_section_name(p->section), (long)p->element);
            sb_puts(s, "        .section = ");
            put_enum(s, p->section, kSection, COUNT_OF(kSection));
            sb_printf(s, ",\n        .element = %ld,\n", (long)p->element);
            switch (p->section) {
            case PMX_SECTION_VERTICES:
                sb_puts(s, "        .value.vertex = {");
                put_vertex_inline(s, &it->model.header, &p->value.vertex);
                sb_puts(s, "},\n");
                break;
            case PMX_SECTION_INDICES:
                sb_printf(s, "        .value.vertex_index = %ld,\n", (long)p->value.vertex_index);
                break;
            case PMX_SECTION_TEXTURES:
                sb_puts(s, "        .value.texture = ");
                put_str(s, p->value.texture, NULL, 0);
                sb_puts(s, ",\n");
                break;
            case PMX_SECTION_MATERIALS:
                sb_puts(s, "        .value.material = {\n");
                put_material_fields(s, ind, &p->value.material);
                sb_puts(s, "        },\n");
                break;
            case PMX_SECTION_BONES:
                snprintf(arr, sizeof arr, "%s_patch%ld_ik_links", sym, (long)k);
                sb_puts(s, "        .value.bone = {\n");
                put_bone_fields(s, ind, &p->value.bone,
                                ((p->value.bone.flags & PMX_BONE_IK) && p->value.bone.ik.link_count > 0) ? arr : NULL);
                sb_puts(s, "        },\n");
                break;
            case PMX_SECTION_MORPHS:
                snprintf(arr, sizeof arr, "%s_patch%ld_offsets", sym, (long)k);
                sb_puts(s, "        .value.morph = {\n");
                put_morph_fields(s, ind, &p->value.morph, p->value.morph.offset_count > 0 ? arr : NULL);
                sb_puts(s, "        },\n");
                break;
            case PMX_SECTION_DISPLAY_FRAMES:
                snprintf(arr, sizeof arr, "%s_patch%ld_items", sym, (long)k);
                sb_puts(s, "        .value.display_frame = {\n");
                put_frame_fields(s, ind, &p->value.display_frame, p->value.display_frame.item_count > 0 ? arr : NULL);
                sb_puts(s, "        },\n");
                break;
            case PMX_SECTION_RIGID_BODIES:
                sb_puts(s, "        .value.rigid_body = {\n");
                put_rigid_fields(s, ind, &p->value.rigid_body);
                sb_puts(s, "        },\n");
                break;
            case PMX_SECTION_JOINTS:
                sb_puts(s, "        .value.joint = {\n");
                put_joint_fields(s, ind, &p->value.joint);
                sb_puts(s, "        },\n");
                break;
            default:
                die("internal: bad patch section %u", (unsigned)p->section);
            }
            sb_puts(s, "    },\n");
        }
        sb_puts(s, "};\n\n");
    }

    sb_printf(s, "const PmxModelPatch %s = {\n", sym);
    sb_printf(s, "    .base = &%s,\n", base->symbol);
    if (it->header_differs) sb_printf(s, "    .header = &%s_header,\n", sym);
    else sb_puts(s, "    .header = NULL, /* same header as the base */\n");
    sb_printf(s, "    .patch_count = %ld,\n", (long)it->patch_count);
    if (it->patch_count > 0) sb_printf(s, "    .patches = %s_patches,\n", sym);
    else sb_puts(s, "    .patches = NULL,\n");
    sb_puts(s, "};\n");
}

static void emit_texture_file(const Gen *g, const Item *it) {
    static char dec[256][4];
    static unsigned char declen[256];
    char fname[200], what[300];
    Sb *s;
    size_t i;
    if (!declen[0]) {
        for (i = 0; i < 256; i++) declen[i] = (unsigned char)snprintf(dec[i], sizeof dec[i], "%u", (unsigned)i);
    }
    snprintf(fname, sizeof fname, "%s.c", it->symbol);
    snprintf(what, sizeof what, "texture %s: the encoded %s file, byte for byte, and its typed record", it->symbol,
             pmx_image_format_name(it->image.format));
    s = out_file(fname);
    put_banner(s, it, what);
    emit_include(s, g);
    snprintf(g_ctx, sizeof g_ctx, "%s", it->symbol);
    sb_printf(s, "const unsigned char %s_bytes[%lu] = {\n", it->symbol, (unsigned long)it->size);
    sb_grow(s, it->size * 4 + it->size / 10);
    for (i = 0; i < it->size; i++) {
        unsigned b = it->bytes[i];
        sb_putn(s, dec[b], declen[b]);
        sb_putc(s, ',');
        if (i % 40 == 39 || i + 1 == it->size) sb_putc(s, '\n');
    }
    sb_puts(s, "};\n\n");
    sb_printf(s, "const PmxTextureFile %s = {\n", it->symbol);
    fld_str(s, "    ", "path", it->path);
    sb_printf(s, "    .byte_length = %lu,\n", (unsigned long)it->size);
    fld_enum(s, "    ", "format", it->image.format, kImageFormat, COUNT_OF(kImageFormat));
    sb_printf(s, "    .width = %lu,\n", (unsigned long)it->image.width);
    sb_printf(s, "    .height = %lu,\n", (unsigned long)it->image.height);
    sb_printf(s, "    .bits_per_pixel = %u,\n", (unsigned)it->image.bits_per_pixel);
    sb_printf(s, "    .bytes = %s_bytes,\n", it->symbol);
    sb_puts(s, "};\n");
}

static void emit_data_header(const Gen *g) {
    char fname[200], guard[200];
    Sb *s;
    int i;
    size_t k;
    snprintf(fname, sizeof fname, "%s_data.h", g->name);
    snprintf(guard, sizeof guard, "%s_DATA_H", g->name);
    for (k = 0; guard[k]; k++)
        if (guard[k] >= 'a' && guard[k] <= 'z') guard[k] = (char)(guard[k] - 'a' + 'A');
    s = out_file(fname);
    put_banner(s, NULL, "declarations of every generated model, patch, texture and the catalog");
    sb_printf(s, "#ifndef %s\n#define %s\n\n#include \"pmx.h\"\n#include \"pmx_assets.h\"\n\n", guard, guard);
    sb_puts(s, "/* ---- models */\n");
    for (i = 0; i < g->count; i++) {
        const Item *it = &g->items[i];
        if (!it->is_model) continue;
        sb_puts(s, "/* ");
        put_str(s, it->path, NULL, 1);
        sb_puts(s, " */\n");
        if (it->patch_of >= 0) {
            sb_printf(s, "extern const PmxModelPatch %s;\n", it->symbol);
        } else {
            if (it->model.vertex_count > 0)
                sb_printf(s, "extern const PmxVertex %s_vertices[%ld];\n", it->symbol, (long)it->model.vertex_count);
            sb_printf(s, "extern const PmxModel %s;\n", it->symbol);
        }
    }
    sb_puts(s, "\n/* ---- textures */\n");
    for (i = 0; i < g->count; i++) {
        const Item *it = &g->items[i];
        if (it->is_model) continue;
        sb_puts(s, "/* ");
        put_str(s, it->path, NULL, 1);
        sb_puts(s, " */\n");
        sb_printf(s, "extern const unsigned char %s_bytes[%lu];\n", it->symbol, (unsigned long)it->size);
        sb_printf(s, "extern const PmxTextureFile %s;\n", it->symbol);
    }
    sb_printf(s, "\n/* ---- every file of the folder */\nextern const PmxAssetCatalog %s_catalog;\n\n#endif\n", g->name);
}

static void emit_catalog(const Gen *g) {
    char fname[200];
    Sb *s;
    int i, nm = 0, nt = 0;
    snprintf(fname, sizeof fname, "%s_catalog.c", g->name);
    s = out_file(fname);
    put_banner(s, NULL, "the catalog: every file of the model folder and the C object that holds it");
    emit_include(s, g);
    for (i = 0; i < g->count; i++) {
        if (g->items[i].is_model) nm++;
        else nt++;
    }
    if (nm > 0) {
        sb_printf(s, "static const PmxModelFile %s_models[%d] = {\n", g->name, nm);
        for (i = 0; i < g->count; i++) {
            const Item *it = &g->items[i];
            if (!it->is_model) continue;
            sb_puts(s, "    {.path = ");
            put_str(s, it->path, NULL, 0);
            sb_printf(s, ", .symbol = \"%s\", ", it->symbol);
            if (it->patch_of >= 0) sb_printf(s, ".model = NULL, .patch = &%s},\n", it->symbol);
            else sb_printf(s, ".model = &%s, .patch = NULL},\n", it->symbol);
        }
        sb_puts(s, "};\n\n");
    }
    if (nt > 0) {
        sb_printf(s, "static const PmxTextureEntry %s_textures[%d] = {\n", g->name, nt);
        for (i = 0; i < g->count; i++)
            if (!g->items[i].is_model)
                sb_printf(s, "    {.symbol = \"%s\", .texture = &%s},\n", g->items[i].symbol, g->items[i].symbol);
        sb_puts(s, "};\n\n");
    }
    sb_printf(s, "const PmxAssetCatalog %s_catalog = {\n", g->name);
    sb_printf(s, "    .name = \"%s\",\n", g->name);
    sb_printf(s, "    .model_count = %d,\n", nm);
    sb_printf(s, nm ? "    .models = %s_models,\n" : "    .models = NULL,\n", g->name);
    sb_printf(s, "    .texture_count = %d,\n", nt);
    sb_printf(s, nt ? "    .textures = %s_textures,\n" : "    .textures = NULL,\n", g->name);
    sb_puts(s, "};\n\n");
    sb_printf(s, "/* the catalog under a fixed name, for tools that do not know the catalog's name */\n"
                 "const PmxAssetCatalog *const pmx_generated_catalog = &%s_catalog;\n", g->name);
}

static void emit_sources_list(const Gen *g) {
    char fname[200];
    Sb *s;
    int i, n = g_nout;
    snprintf(fname, sizeof fname, "%s_sources.rsp", g->name);
    s = out_file(fname);
    for (i = 0; i < n; i++) {
        size_t len = strlen(g_out[i].name);
        if (len > 2 && strcmp(g_out[i].name + len - 2, ".c") == 0) sb_printf(s, "\"%s/%s\"\n", g->output, g_out[i].name);
    }
}

/* ---------------------------------------------------------------- writing */

static int is_generated_kind(const char *name) {
    size_t n = strlen(name);
    return (n > 2 && (strcmp(name + n - 2, ".c") == 0 || strcmp(name + n - 2, ".h") == 0)) ||
           (n > 4 && strcmp(name + n - 4, ".rsp") == 0);
}

static void write_outputs(const Gen *g) {
    PmxError err;
    char **existing;
    int n, i, j;
    double total = 0;
    if (pmx_fs_make_dirs(g->output, &err) != 0) die("%s", err.message);
    for (i = 0; i < g_nout; i++) {
        char *path = pmx_fs_join(g->output, g_out[i].name);
        if (!path) die("out of memory");
        if (pmx_fs_write_file(path, g_out[i].sb.data, g_out[i].sb.len, &err) != 0) die("%s", err.message);
        total += (double)g_out[i].sb.len;
        free(path);
    }
    /* remove generated-looking files a previous run left behind */
    if (pmx_fs_list_files(g->output, &existing, &n, &err) != 0) die("%s", err.message);
    for (i = 0; i < n; i++) {
        int keep = 0;
        if (strchr(existing[i], '/') || !is_generated_kind(existing[i])) continue;
        for (j = 0; j < g_nout; j++)
            if (strcmp(existing[i], g_out[j].name) == 0) keep = 1;
        if (!keep) {
            char *path = pmx_fs_join(g->output, existing[i]);
            if (path && pmx_fs_remove_file(path) == 0) printf("  removed stale %s\n", path);
            free(path);
        }
    }
    pmx_fs_free_list(existing, n);
    printf("pmxgen: wrote %d files, %.1f MB of C, to %s\n", g_nout, total / 1e6, g->output);
}

/* ---------------------------------------------------------------- main */

static int valid_identifier(const char *s) {
    if (!*s || (*s >= '0' && *s <= '9')) return 0;
    for (; *s; s++)
        if (!((*s >= 'a' && *s <= 'z') || (*s >= '0' && *s <= '9') || *s == '_')) return 0;
    return 1;
}

static int tool_main(int argc, char **argv) {
    Gen g;
    int i;
    double t0 = pmx_fs_seconds();
    memset(&g, 0, sizeof g);
    g.input = PMX_DEFAULT_INPUT_DIR;
    g.output = PMX_DEFAULT_GENERATED_DIR;
    g.name = PMX_DEFAULT_CATALOG_NAME;
    for (i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--input") == 0 && i + 1 < argc) g.input = argv[++i];
        else if (strcmp(argv[i], "--output") == 0 && i + 1 < argc) g.output = argv[++i];
        else if (strcmp(argv[i], "--name") == 0 && i + 1 < argc) g.name = argv[++i];
        else {
            fprintf(stderr, "usage: pmxgen [--input DIR] [--output DIR] [--name NAME]\n"
                            "  defaults: --input %s --output %s --name %s\n",
                    PMX_DEFAULT_INPUT_DIR, PMX_DEFAULT_GENERATED_DIR, PMX_DEFAULT_CATALOG_NAME);
            return 2;
        }
    }
    if (!valid_identifier(g.name)) die("--name must be a lower-case C identifier");

    load_folder(&g);
    assign_symbols(&g);
    find_variants(&g);
    check_texture_references(&g);

    for (i = 0; i < g.count; i++) {
        const Item *it = &g.items[i];
        if (!it->is_model) continue;
        if (it->patch_of >= 0) {
            emit_patch_file(&g, it);
        } else {
            emit_vertices_file(&g, it);
            emit_model_file(&g, it);
        }
    }
    for (i = 0; i < g.count; i++)
        if (!g.items[i].is_model) emit_texture_file(&g, &g.items[i]);
    emit_data_header(&g);
    emit_catalog(&g);
    emit_sources_list(&g);
    write_outputs(&g);
    printf("pmxgen: done in %.2f s\n", pmx_fs_seconds() - t0);
    return 0;
}

PMX_DEFINE_UTF8_MAIN(tool_main)
