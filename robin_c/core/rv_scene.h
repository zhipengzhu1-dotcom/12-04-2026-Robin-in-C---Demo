/*
 * rv_scene.h - the models and textures to draw, taken from a generated asset catalog (headless).
 *
 * A scene holds the standalone models of the catalog (all of them, or a chosen list that includes
 * the body; patch variants such as robin_body_nocollide are skipped: they differ only in bones
 * and rigid bodies), each model's
 * texture slots resolved to the catalog's compiled-in texture files, rest-pose bounds, and a few
 * landmarks (head and eye bones) for camera framing.
 *
 * Draw order: the accessory models first, in catalog order, then the main body (the model with
 * the most vertices) last, so the body's translucent layers blend over the opaque accessories.
 * Within a model, materials are drawn in file order, as MMD does.
 */
#ifndef RV_SCENE_H
#define RV_SCENE_H

#include "pmx.h"
#include "pmx_assets.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RV_MAX_MODELS 8
#define RV_MAX_TEXTURES 64

typedef struct RvSceneModel {
    const PmxModel *model;
    const char *symbol;    /* catalog symbol, e.g. "robin_body" */
    int *texture_ref;      /* per model texture slot: index into RvScene.textures (malloc'd) */
    float bbox_min[3];     /* rest pose */
    float bbox_max[3];
} RvSceneModel;

typedef struct RvScene {
    int model_count;
    RvSceneModel models[RV_MAX_MODELS]; /* in draw order */
    int body;                           /* index of the main body in models[] */
    int texture_count;
    const PmxTextureFile *textures[RV_MAX_TEXTURES]; /* catalog order */
    const char *texture_symbols[RV_MAX_TEXTURES];
    float bbox_min[3];                  /* all models, rest pose */
    float bbox_max[3];
    int have_head;                      /* bone "head" (U+982D) found in the body */
    float head[3];
    int have_eyes;                      /* bones "left eye" and "right eye" found */
    float eyes[3];                      /* their midpoint */
} RvScene;

/* Build the scene with every standalone model. Fails if a material's texture slot names a file
   the catalog does not hold. */
int rv_scene_init(RvScene *scene, const PmxAssetCatalog *catalog, PmxError *err);
/* The same with only some models: names is a comma-separated list of catalog symbols, or symbols
   without "robin_" (e.g. "body" or "body,wings,microphone"); NULL or "all": every model. The body
   must be in the list; an unknown name is refused. The texture list stays the whole catalog's. */
int rv_scene_init_models(RvScene *scene, const PmxAssetCatalog *catalog, const char *names, PmxError *err);
void rv_scene_free(RvScene *scene);

/* Index of the bone with this exact UTF-8 name, or -1. */
int rv_find_bone(const PmxModel *model, const char *utf8_name);
/* Index of the model with this catalog symbol in scene->models, or -1. */
int rv_scene_find_model(const RvScene *scene, const char *symbol);

#ifdef __cplusplus
}
#endif

#endif /* RV_SCENE_H */
