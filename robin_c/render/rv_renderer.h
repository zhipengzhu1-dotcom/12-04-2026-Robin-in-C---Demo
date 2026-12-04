/*
 * rv_renderer.h - draws a scene with OpenGL 3.3 core in MMD's style.
 *
 * Every frame is drawn into the renderer's own framebuffer at ssaa x the output size, then each
 * ssaa x ssaa block is averaged into the output framebuffer. Capture reads that back
 * (rv_renderer_read_rgb); the interactive window copies it to the screen (rv_renderer_present).
 * Both modes therefore produce the same pixels for the same settings.
 *
 * Antialiasing is supersampling rather than MSAA because on the development machine (RTX 5090,
 * driver 610.88) MSAA with 4 or more samples gave slightly different pixels on every run, while
 * single-sample rendering is bit-identical run to run. --msaa remains available for the window.
 *
 * Vertex positions and normals are streamed from CPU arrays every frame
 * (rv_renderer_upload_poses); UVs, edge scales and indices are uploaded once.
 *
 * Shading per material (see rv_renderer.c for the details and the departures from MMD):
 *   base = saturate(diffuse.rgb * light + ambient), alpha = diffuse.a      (MMD/MME full.fx)
 *   * diffuse texture; sphere map multiply / add / sub-texture; * toon(0, 0.5 - 0.5 N.L);
 *   + specular; alpha blending in material order with depth writes; culling off for
 *   double-sided materials; outlines (back faces pushed out along the normal) for edge-flagged
 *   materials; MMD's planar ground shadow; a floor grid.
 */
#ifndef RV_RENDERER_H
#define RV_RENDERER_H

#include "pmx.h"
#include "rv_camera.h"
#include "rv_image.h"
#include "rv_scene.h"
#include "rv_sim.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RvDrawOptions {
    float background[3];
    float light_dir[3];   /* MMD light direction: from the light toward the scene (normalised on use) */
    float light_color[3]; /* MMD default 154/255 */
    int edges;            /* outlines for materials with the edge flag */
    float edge_scale;     /* multiplies every outline width */
    int floor;            /* floor grid */
    int ground_shadow;    /* planar ground shadow for materials with the ground-shadow flag */
    uint64_t hidden[RV_MAX_MODELS]; /* per scene model, bit i set: material i is not drawn (debugging) */
} RvDrawOptions;

void rv_draw_options_default(RvDrawOptions *o);

typedef struct RvRenderer RvRenderer;

#define RV_MAX_SSAA 4

/* Create GPU resources for the scene. images[i] is scene->textures[i] decoded, or empty (rgba
   NULL) for a texture no scene model uses, which gets a 1x1 white placeholder. A GL context
   must be current. msaa: samples per pixel (clamped to what the driver allows; 1 = none, the
   deterministic choice). ssaa: supersampling factor per axis, 1..RV_MAX_SSAA. */
int rv_renderer_create(RvRenderer **out, const RvScene *scene, const RvImage *images, int msaa, int ssaa,
                       PmxError *err);
void rv_renderer_destroy(RvRenderer *r);

/* This frame's vertex positions and normals, one pose per scene model (rv_sim's output). */
void rv_renderer_upload_poses(RvRenderer *r, const RvPose *poses);

/* Draw the scene at width x height. */
int rv_renderer_render(RvRenderer *r, const RvCamera *cam, int width, int height, const RvDrawOptions *o,
                       PmxError *err);
/* Read the last frame: width * height * 3 bytes, RGB, rows top to bottom. */
int rv_renderer_read_rgb(RvRenderer *r, unsigned char *rgb, PmxError *err);
/* Copy the last frame to the window's back buffer. */
void rv_renderer_present(RvRenderer *r);

int rv_renderer_msaa(const RvRenderer *r);
int rv_renderer_ssaa(const RvRenderer *r);
/* Change the supersampling factor (clamped to 1..RV_MAX_SSAA); the next render rebuilds the
   framebuffers at the new size. */
void rv_renderer_set_ssaa(RvRenderer *r, int ssaa);
/* GPU time of the most recent frame whose timer query has completed, in milliseconds. */
double rv_renderer_gpu_ms(const RvRenderer *r);

#ifdef __cplusplus
}
#endif

#endif /* RV_RENDERER_H */
