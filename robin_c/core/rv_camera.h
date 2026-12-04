/*
 * rv_camera.h - cameras, named presets and orbit control (headless).
 *
 * All positions are in MMD world space (left-handed, Y up, the character faces -Z, about 21
 * units tall). The field of view is vertical, in degrees; 30 is MMD's default.
 *
 * Orbit angles: yaw 0 puts the camera in front of her (on the -Z side), yaw +90 on her left
 * (+X side), yaw 180 behind her. Pitch is positive above the target.
 */
#ifndef RV_CAMERA_H
#define RV_CAMERA_H

#include "pmx.h"
#include "rv_scene.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RvCamera {
    float eye[3];
    float target[3];
    float up[3];
    float fov_y_deg;
} RvCamera;

typedef struct RvOrbit {
    float target[3];
    float yaw_deg;
    float pitch_deg;
    float distance;
    float fov_y_deg;
} RvOrbit;

/* Names accepted by rv_camera_preset, comma-separated, for help text. */
const char *rv_camera_preset_list(void);

/* Fill *cam with a named preset framed for the given image aspect (width / height).
   front, back, side (from her left), side_right, three_quarter, face: frame the body alone (other
   models in the scene may be cropped); front_wide, back_wide: frame every model in the scene. */
int rv_camera_preset(const RvScene *scene, const char *name, float aspect, RvCamera *cam, PmxError *err);

/* Near and far planes that enclose the scene's bounds for this camera. */
void rv_camera_clip(const RvCamera *cam, const RvScene *scene, float *near_z, float *far_z);

/* View (MMD world -> left-handed view space) and projection (-> OpenGL clip space) matrices. */
void rv_camera_matrices(const RvCamera *cam, float aspect, float near_z, float far_z, float view[16],
                        float proj[16]);

void rv_orbit_to_camera(const RvOrbit *o, RvCamera *cam);
void rv_orbit_from_camera(RvOrbit *o, const RvCamera *cam);
void rv_orbit_rotate(RvOrbit *o, float dyaw_deg, float dpitch_deg);
/* Move the target in the view plane by a drag of (dx, dy) pixels in a viewport this tall. */
void rv_orbit_pan(RvOrbit *o, float dx_px, float dy_px, int viewport_height);
void rv_orbit_zoom(RvOrbit *o, float factor); /* distance *= factor */

#ifdef __cplusplus
}
#endif

#endif /* RV_CAMERA_H */
