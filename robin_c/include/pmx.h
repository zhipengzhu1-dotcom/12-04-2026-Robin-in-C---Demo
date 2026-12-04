/*
 * pmx.h - typed C schema for a PMX 2.0 model (MikuMikuDance / PMX Editor format),
 * plus the reader, writer and variant-patch API that work on it.
 *
 * Conventions
 *   - Every string is a NUL-terminated UTF-8 C string. In the file it is UTF-16LE with a
 *     byte-length prefix; the reader converts on load and the writer converts back.
 *   - Every index (bone, texture, material, morph, rigid body, vertex) is an int32_t here,
 *     whatever its width in the file. The header's *_index_size fields say how wide the
 *     writer must make it (1, 2 or 4 bytes). -1 means "none" where PMX allows it.
 *   - Optional fields exist in the file only when a flag or type says so. In the structs they
 *     are always present; fields the file does not carry are zero and the writer ignores them.
 *   - Arrays are (count, const pointer) pairs, so the same structs describe a model that was
 *     loaded at run time (pmx_read) and one compiled in as const data (the generated sources).
 *
 * Supported subset (anything else makes the reader and writer fail with a message):
 *   PMX version 2.0, UTF-16LE text, 0-4 additional UV sets, index sizes 1/2/4,
 *   vertex deforms BDEF1/BDEF2/BDEF4, vertex morphs, joint type 0, no data after the joints.
 *   Not supported: SDEF, QDEF, group/bone/UV/material/flip/impulse morphs, PMX 2.1
 *   (soft bodies, extra joint types), UTF-8 encoded PMX files.
 */
#ifndef PMX_H
#define PMX_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------- header / globals */

enum PmxTextEncoding {
    PMX_TEXT_UTF16LE = 0,
    PMX_TEXT_UTF8 = 1 /* not supported */
};

typedef struct PmxHeader {
    float version;               /* 2.0f */
    /* the 8 "globals" bytes */
    uint8_t text_encoding;       /* PMX_TEXT_UTF16LE */
    uint8_t additional_uv_count; /* 0..4: how many of PmxVertex.additional_uv[] are stored */
    uint8_t vertex_index_size;   /* 1, 2 or 4 bytes */
    uint8_t texture_index_size;
    uint8_t material_index_size;
    uint8_t bone_index_size;
    uint8_t morph_index_size;
    uint8_t rigid_body_index_size;
    /* model information */
    const char *name;            /* local (Japanese/Chinese) name */
    const char *name_en;         /* universal (English) name */
    const char *comment;
    const char *comment_en;
} PmxHeader;

/* ---------------------------------------------------------------- vertices */

enum PmxDeformType {
    PMX_DEFORM_BDEF1 = 0, /* 1 bone, weight 1.0 implied (no weight stored) */
    PMX_DEFORM_BDEF2 = 1, /* 2 bones, weight[0] stored for bone[0]; bone[1] gets 1 - weight[0] */
    PMX_DEFORM_BDEF4 = 2, /* 4 bones, 4 weights stored */
    PMX_DEFORM_SDEF = 3,  /* not supported */
    PMX_DEFORM_QDEF = 4   /* not supported (PMX 2.1) */
};

typedef struct PmxVertex {
    float position[3];
    float normal[3];
    float uv[2];
    float additional_uv[4][4]; /* first header.additional_uv_count entries are stored */
    uint8_t deform;            /* enum PmxDeformType */
    int32_t bone[4];           /* BDEF1: bone[0]; BDEF2: bone[0..1]; BDEF4: bone[0..3] */
    float weight[4];           /* BDEF1: none; BDEF2: weight[0]; BDEF4: weight[0..3] */
    float edge_scale;
} PmxVertex;

/* ---------------------------------------------------------------- materials */

enum PmxMaterialFlag {
    PMX_MATERIAL_DOUBLE_SIDED = 0x01,
    PMX_MATERIAL_GROUND_SHADOW = 0x02,
    PMX_MATERIAL_SELF_SHADOW_MAP = 0x04, /* casts onto the self-shadow map */
    PMX_MATERIAL_SELF_SHADOW = 0x08,     /* receives self shadow */
    PMX_MATERIAL_EDGE = 0x10             /* draws the outline edge */
};

enum PmxSphereMode {
    PMX_SPHERE_NONE = 0,
    PMX_SPHERE_MULTIPLY = 1,
    PMX_SPHERE_ADD = 2,
    PMX_SPHERE_SUBTEXTURE = 3
};

typedef struct PmxMaterial {
    const char *name;
    const char *name_en;
    float diffuse[4];          /* RGBA */
    float specular[3];
    float specular_strength;
    float ambient[3];
    uint8_t flags;             /* enum PmxMaterialFlag */
    float edge_color[4];
    float edge_size;
    int32_t texture;           /* texture index, -1 = none */
    int32_t sphere_texture;    /* texture index, -1 = none */
    uint8_t sphere_mode;       /* enum PmxSphereMode */
    uint8_t toon_shared;       /* 0: toon is a texture index; 1: toon is a shared toon 0..9 */
    int32_t toon;
    const char *memo;
    int32_t index_count;       /* how many entries of the index buffer this material draws */
} PmxMaterial;

/* ---------------------------------------------------------------- bones */

enum PmxBoneFlag {
    PMX_BONE_TAIL_IS_BONE = 0x0001,       /* tail_bone is stored, else tail_offset */
    PMX_BONE_ROTATABLE = 0x0002,
    PMX_BONE_MOVABLE = 0x0004,
    PMX_BONE_VISIBLE = 0x0008,
    PMX_BONE_OPERABLE = 0x0010,
    PMX_BONE_IK = 0x0020,                 /* ik is stored */
    PMX_BONE_INHERIT_LOCAL = 0x0080,
    PMX_BONE_INHERIT_ROTATION = 0x0100,   /* inherit_parent/inherit_weight are stored */
    PMX_BONE_INHERIT_TRANSLATION = 0x0200,/* inherit_parent/inherit_weight are stored */
    PMX_BONE_FIXED_AXIS = 0x0400,         /* fixed_axis is stored */
    PMX_BONE_LOCAL_AXES = 0x0800,         /* local_x/local_z are stored */
    PMX_BONE_AFTER_PHYSICS = 0x1000,
    PMX_BONE_EXTERNAL_PARENT = 0x2000     /* external_parent is stored */
};

typedef struct PmxIkLink {
    int32_t bone;
    uint8_t has_limits;        /* nonzero: limit_min/limit_max are stored */
    float limit_min[3];        /* radians */
    float limit_max[3];
} PmxIkLink;

typedef struct PmxIk {
    int32_t target;            /* bone the chain tries to bring to the IK bone */
    int32_t loop_count;
    float limit_angle;         /* radians per iteration */
    int32_t link_count;
    const PmxIkLink *links;
} PmxIk;

typedef struct PmxBone {
    const char *name;
    const char *name_en;
    float position[3];
    int32_t parent;            /* bone index, -1 = root */
    int32_t layer;             /* deform layer */
    uint16_t flags;            /* enum PmxBoneFlag */
    int32_t tail_bone;         /* if PMX_BONE_TAIL_IS_BONE */
    float tail_offset[3];      /* otherwise */
    int32_t inherit_parent;    /* if PMX_BONE_INHERIT_ROTATION or _TRANSLATION */
    float inherit_weight;
    float fixed_axis[3];       /* if PMX_BONE_FIXED_AXIS */
    float local_x[3];          /* if PMX_BONE_LOCAL_AXES */
    float local_z[3];
    int32_t external_parent;   /* if PMX_BONE_EXTERNAL_PARENT */
    PmxIk ik;                  /* if PMX_BONE_IK */
} PmxBone;

/* ---------------------------------------------------------------- morphs */

enum PmxMorphPanel {
    PMX_PANEL_SYSTEM = 0,
    PMX_PANEL_EYEBROW = 1,
    PMX_PANEL_EYE = 2,
    PMX_PANEL_MOUTH = 3,
    PMX_PANEL_OTHER = 4
};

enum PmxMorphType {
    PMX_MORPH_GROUP = 0,       /* not supported */
    PMX_MORPH_VERTEX = 1,
    PMX_MORPH_BONE = 2,        /* not supported */
    PMX_MORPH_UV = 3,          /* not supported */
    PMX_MORPH_UV1 = 4,         /* not supported */
    PMX_MORPH_UV2 = 5,         /* not supported */
    PMX_MORPH_UV3 = 6,         /* not supported */
    PMX_MORPH_UV4 = 7,         /* not supported */
    PMX_MORPH_MATERIAL = 8,    /* not supported */
    PMX_MORPH_FLIP = 9,        /* not supported (PMX 2.1) */
    PMX_MORPH_IMPULSE = 10     /* not supported (PMX 2.1) */
};

typedef struct PmxVertexMorphOffset {
    int32_t vertex;
    float offset[3];
} PmxVertexMorphOffset;

typedef struct PmxMorph {
    const char *name;
    const char *name_en;
    uint8_t panel;             /* enum PmxMorphPanel */
    uint8_t type;              /* enum PmxMorphType: only PMX_MORPH_VERTEX */
    int32_t offset_count;
    const PmxVertexMorphOffset *vertex_offsets;
} PmxMorph;

/* ---------------------------------------------------------------- display frames */

enum PmxDisplayItemKind {
    PMX_DISPLAY_BONE = 0,
    PMX_DISPLAY_MORPH = 1
};

typedef struct PmxDisplayItem {
    uint8_t kind;              /* enum PmxDisplayItemKind */
    int32_t index;             /* bone or morph index */
} PmxDisplayItem;

typedef struct PmxDisplayFrame {
    const char *name;
    const char *name_en;
    uint8_t special;           /* 1 for the built-in "Root" and expression frames */
    int32_t item_count;
    const PmxDisplayItem *items;
} PmxDisplayFrame;

/* ---------------------------------------------------------------- rigid bodies */

enum PmxRigidShape {
    PMX_SHAPE_SPHERE = 0,
    PMX_SHAPE_BOX = 1,
    PMX_SHAPE_CAPSULE = 2
};

enum PmxPhysicsMode {
    PMX_PHYSICS_FOLLOW_BONE = 0,
    PMX_PHYSICS_DYNAMIC = 1,
    PMX_PHYSICS_DYNAMIC_BONE_ALIGNED = 2
};

typedef struct PmxRigidBody {
    const char *name;
    const char *name_en;
    int32_t bone;              /* bone index, -1 = none */
    uint8_t group;             /* collision group 0..15 */
    uint16_t no_collision_mask;/* the stored word, which MMD gives Bullet as the mask: bit n set =
                                  collides with group n (despite the name; README.md, Physics) */
    uint8_t shape;             /* enum PmxRigidShape */
    float size[3];
    float position[3];
    float rotation[3];         /* radians */
    float mass;
    float linear_damping;
    float angular_damping;
    float restitution;
    float friction;
    uint8_t physics_mode;      /* enum PmxPhysicsMode */
} PmxRigidBody;

/* ---------------------------------------------------------------- joints */

enum PmxJointType {
    PMX_JOINT_SPRING_6DOF = 0  /* the only type in PMX 2.0 */
};

typedef struct PmxJoint {
    const char *name;
    const char *name_en;
    uint8_t type;              /* enum PmxJointType */
    int32_t rigid_body_a;
    int32_t rigid_body_b;
    float position[3];
    float rotation[3];
    float position_min[3];
    float position_max[3];
    float rotation_min[3];
    float rotation_max[3];
    float spring_position[3];
    float spring_rotation[3];
} PmxJoint;

/* ---------------------------------------------------------------- model */

typedef struct PmxModel {
    PmxHeader header;
    int32_t vertex_count;
    const PmxVertex *vertices;
    int32_t index_count;       /* 3 per triangle */
    const int32_t *indices;
    int32_t texture_count;
    const char *const *textures; /* texture paths relative to the .pmx, UTF-8 */
    int32_t material_count;
    const PmxMaterial *materials;
    int32_t bone_count;
    const PmxBone *bones;
    int32_t morph_count;
    const PmxMorph *morphs;
    int32_t display_frame_count;
    const PmxDisplayFrame *display_frames;
    int32_t rigid_body_count;
    const PmxRigidBody *rigid_bodies;
    int32_t joint_count;
    const PmxJoint *joints;
    /* Not PMX data: owner of the memory behind a model built by pmx_read() or
       pmx_patch_apply(); release it with pmx_model_free(). NULL for static data. */
    void *storage;
} PmxModel;

/* ---------------------------------------------------------------- variants as patches */

/* A model that differs from another model in a few records is stored as that base model
   plus replacement records. Record counts and the header's globals must match the base. */

enum PmxSection {
    PMX_SECTION_VERTICES = 0,
    PMX_SECTION_INDICES = 1,
    PMX_SECTION_TEXTURES = 2,
    PMX_SECTION_MATERIALS = 3,
    PMX_SECTION_BONES = 4,
    PMX_SECTION_MORPHS = 5,
    PMX_SECTION_DISPLAY_FRAMES = 6,
    PMX_SECTION_RIGID_BODIES = 7,
    PMX_SECTION_JOINTS = 8,
    PMX_SECTION_COUNT = 9
};

typedef struct PmxRecordPatch {
    uint8_t section;           /* enum PmxSection */
    int32_t element;           /* position of the replaced record within its section */
    union {
        PmxVertex vertex;
        int32_t vertex_index;  /* PMX_SECTION_INDICES */
        const char *texture;   /* PMX_SECTION_TEXTURES */
        PmxMaterial material;
        PmxBone bone;
        PmxMorph morph;
        PmxDisplayFrame display_frame;
        PmxRigidBody rigid_body;
        PmxJoint joint;
    } value;
} PmxRecordPatch;

typedef struct PmxModelPatch {
    const PmxModel *base;
    const PmxHeader *header;   /* replacement header, or NULL to keep the base's */
    int32_t patch_count;
    const PmxRecordPatch *patches;
} PmxModelPatch;

/* ---------------------------------------------------------------- API */

typedef struct PmxError {
    char message[512];
} PmxError;

/* Parse a PMX file image. On success fills *out (free with pmx_model_free) and returns 0.
   On failure returns -1 and describes the problem in *err. */
int pmx_read(const unsigned char *bytes, size_t size, PmxModel *out, PmxError *err);

/* Serialise a model to PMX bytes, field by field, little-endian. On success *out_bytes is a
   malloc'd buffer of *out_size bytes (release with free) and 0 is returned. */
int pmx_write(const PmxModel *model, unsigned char **out_bytes, size_t *out_size, PmxError *err);

/* Build the full model a patch describes: arrays without patches are shared with the base,
   patched arrays are copied and updated. Free the result with pmx_model_free. */
int pmx_patch_apply(const PmxModelPatch *patch, PmxModel *out, PmxError *err);

/* Compare two models record by record (by their serialised bytes). If the variant can be
   expressed as a patch of base, returns 0 and sets *out_patches (malloc'd; the records point
   into variant's data) and *out_count, and *out_header_differs. Returns 1 with a reason in
   *err if the record counts or globals differ, -1 on error. */
int pmx_patch_diff(const PmxModel *base, const PmxModel *variant, PmxRecordPatch **out_patches,
                   int32_t *out_count, int *out_header_differs, PmxError *err);

/* Release memory owned by a model from pmx_read or pmx_patch_apply and zero *model.
   Does nothing when storage is NULL (static data, or a model already freed). */
void pmx_model_free(PmxModel *model);

const char *pmx_section_name(int section);

#ifdef __cplusplus
}
#endif

#endif /* PMX_H */
