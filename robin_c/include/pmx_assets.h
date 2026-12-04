/*
 * pmx_assets.h - records for the files that make up a model folder: PMX models (typed, see
 * pmx.h) and the texture image files they reference (kept as their encoded bytes).
 */
#ifndef PMX_ASSETS_H
#define PMX_ASSETS_H

#include "pmx.h"

#ifdef __cplusplus
extern "C" {
#endif

enum PmxImageFormat {
    PMX_IMAGE_UNKNOWN = 0,
    PMX_IMAGE_PNG = 1,
    PMX_IMAGE_BMP = 2
};

/* What the image file's header says. Only the header is parsed; pixels stay encoded. */
typedef struct PmxImageInfo {
    uint8_t format;            /* enum PmxImageFormat */
    uint32_t width;
    uint32_t height;           /* absolute value (BMP stores top-down images as negative) */
    uint16_t bits_per_pixel;   /* PNG: bit depth x channels; BMP: biBitCount */
} PmxImageInfo;

/* A texture file, stored verbatim: bytes[] is the encoded PNG/BMP file exactly as it was. */
typedef struct PmxTextureFile {
    const char *path;          /* relative to the model folder, '/' separators, UTF-8 */
    uint32_t byte_length;
    uint8_t format;            /* enum PmxImageFormat */
    uint32_t width;
    uint32_t height;
    uint16_t bits_per_pixel;
    const unsigned char *bytes;
} PmxTextureFile;

/* A PMX file of the folder: either a standalone typed model or a patch of another one. */
typedef struct PmxModelFile {
    const char *path;          /* relative to the model folder, UTF-8 */
    const char *symbol;        /* C symbol of the model or patch */
    const PmxModel *model;     /* standalone model, or NULL */
    const PmxModelPatch *patch;/* model stored as a patch of another model, or NULL */
} PmxModelFile;

/* A texture file of the folder. */
typedef struct PmxTextureEntry {
    const char *symbol;        /* C symbol of the PmxTextureFile */
    const PmxTextureFile *texture;
} PmxTextureEntry;

typedef struct PmxAssetCatalog {
    const char *name;
    int32_t model_count;
    const PmxModelFile *models;
    int32_t texture_count;
    const PmxTextureEntry *textures;
} PmxAssetCatalog;

/* Defined by the generated catalog source: the catalog under a fixed name, so tools such as
   pmx_verify can link against whichever catalog was generated. */
extern const PmxAssetCatalog *const pmx_generated_catalog;

/* Read the format, size and bit depth from a PNG or BMP file header.
   Returns 0 on success, -1 (with *err) if the bytes are not a PNG or BMP this understands. */
int pmx_image_probe(const unsigned char *bytes, size_t size, PmxImageInfo *info, PmxError *err);

const char *pmx_image_format_name(int format);

#ifdef __cplusplus
}
#endif

#endif /* PMX_ASSETS_H */
