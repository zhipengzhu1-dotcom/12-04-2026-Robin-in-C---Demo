/* rv_camera.c - camera presets, clip planes, matrices and orbit control. */
#include <math.h>
#include <string.h>
#include "rv_camera.h"
#include "rv_math.h"
#include "rv_util.h"

#define DEG2RAD(d) ((float)((d) * RV_PI / 180.0))
#define RAD2DEG(r) ((float)((r) * 180.0 / RV_PI))

const char *rv_camera_preset_list(void) {
    return "front, back, side, side_right, three_quarter, face, front_wide, back_wide";
}

/* Camera basis for an orbit direction: right, up, forward (forward points at the target). */
static void orbit_basis(float yaw_deg, float pitch_deg, float right[3], float up[3], float fwd[3]) {
    float y = DEG2RAD(yaw_deg), p = DEG2RAD(pitch_deg);
    float back[3]; /* from target to eye */
    const float world_up[3] = {0.0f, 1.0f, 0.0f};
    rv_v3_set(back, sinf(y) * cosf(p), sinf(p), -cosf(y) * cosf(p));
    rv_v3_scale(fwd, back, -1.0f);
    rv_v3_cross(right, world_up, fwd);
    rv_v3_normalize(right, right);
    rv_v3_cross(up, fwd, right);
}

/* Distance at which every corner of the box [lo, hi] fits the frustum, looking at target. */
static float fit_distance(const float lo[3], const float hi[3], const float target[3], float yaw, float pitch,
                          float fov_y_deg, float aspect, float margin) {
    float r[3], u[3], f[3], d = 0.0f;
    float tan_v = tanf(DEG2RAD(fov_y_deg) * 0.5f) * margin, tan_h = tan_v * aspect;
    int i;
    orbit_basis(yaw, pitch, r, u, f);
    for (i = 0; i < 8; i++) {
        float c[3], rel[3], x, y, z, need;
        rv_v3_set(c, (i & 1) ? hi[0] : lo[0], (i & 2) ? hi[1] : lo[1], (i & 4) ? hi[2] : lo[2]);
        rv_v3_sub(rel, c, target);
        x = rv_v3_dot(rel, r);
        y = rv_v3_dot(rel, u);
        z = rv_v3_dot(rel, f);
        need = fabsf(x) / tan_h - z;
        if (need > d) d = need;
        need = fabsf(y) / tan_v - z;
        if (need > d) d = need;
    }
    return d;
}

static void orbit_set(RvCamera *cam, const float target[3], float yaw, float pitch, float distance, float fov) {
    RvOrbit o;
    rv_v3_copy(o.target, target);
    o.yaw_deg = yaw;
    o.pitch_deg = pitch;
    o.distance = distance;
    o.fov_y_deg = fov;
    rv_orbit_to_camera(&o, cam);
}

int rv_camera_preset(const RvScene *s, const char *name, float aspect, RvCamera *cam, PmxError *err) {
    const float fov = 30.0f, margin = 0.94f;
    float lo[3], hi[3], target[3], yaw = 0.0f, pitch = 0.0f;
    int i, wide = 0;
    memset(cam, 0, sizeof *cam);
    if (strcmp(name, "face") == 0) {
        /* the face: centred a little above the eye bones, about 5.4 units of height in view */
        float c[3], half_h = 2.7f, half_w = 2.0f, d;
        float tan_v = tanf(DEG2RAD(fov) * 0.5f);
        if (s->have_eyes)
            rv_v3_copy(c, s->eyes);
        else if (s->have_head)
            rv_v3_set(c, s->head[0], s->head[1] + 0.7f, s->head[2]);
        else
            rv_v3_set(c, 0.5f * (s->bbox_min[0] + s->bbox_max[0]), s->bbox_max[1] - 3.0f, 0.0f);
        c[1] += 0.25f;
        d = half_h / tan_v;
        if (half_w / (tan_v * aspect) > d) d = half_w / (tan_v * aspect);
        orbit_set(cam, c, 0.0f, 0.0f, d, fov);
        return 0;
    }
    if (strcmp(name, "front") == 0) {
        yaw = 0.0f;
    } else if (strcmp(name, "back") == 0) {
        yaw = 180.0f;
    } else if (strcmp(name, "side") == 0) {
        yaw = 90.0f;
    } else if (strcmp(name, "side_right") == 0) {
        yaw = -90.0f;
    } else if (strcmp(name, "three_quarter") == 0) {
        yaw = 40.0f;
        pitch = 6.0f;
    } else if (strcmp(name, "front_wide") == 0) {
        wide = 1;
    } else if (strcmp(name, "back_wide") == 0) {
        yaw = 180.0f;
        wide = 1;
    } else {
        rv_set_error(err, "unknown camera preset \"%s\" (presets: %s)", name, rv_camera_preset_list());
        return -1;
    }
    /* the box to frame: the body alone, or (wide) every model in the scene */
    rv_v3_copy(lo, s->models[s->body].bbox_min);
    rv_v3_copy(hi, s->models[s->body].bbox_max);
    for (i = 0; i < s->model_count; i++) {
        if (i == s->body) continue;
        if (wide) {
            rv_v3_min(lo, lo, s->models[i].bbox_min);
            rv_v3_max(hi, hi, s->models[i].bbox_max);
        }
    }
    rv_v3_add(target, lo, hi);
    rv_v3_scale(target, target, 0.5f);
    orbit_set(cam, target, yaw, pitch, fit_distance(lo, hi, target, yaw, pitch, fov, aspect, margin), fov);
    return 0;
}

void rv_camera_clip(const RvCamera *cam, const RvScene *s, float *near_z, float *far_z) {
    float f[3], t[3], lo = 1e30f, hi = -1e30f;
    int i;
    rv_v3_sub(t, cam->target, cam->eye);
    rv_v3_normalize(f, t);
    for (i = 0; i < 8; i++) {
        float c[3], rel[3], z;
        rv_v3_set(c, (i & 1) ? s->bbox_max[0] : s->bbox_min[0], (i & 2) ? s->bbox_max[1] : s->bbox_min[1],
                  (i & 4) ? s->bbox_max[2] : s->bbox_min[2]);
        rv_v3_sub(rel, c, cam->eye);
        z = rv_v3_dot(rel, f);
        if (z < lo) lo = z;
        if (z > hi) hi = z;
    }
    lo *= 0.9f;
    if (lo < 0.1f) lo = 0.1f;
    hi = hi * 1.1f + 1.0f;
    if (hi < lo * 2.0f) hi = lo * 2.0f;
    *near_z = lo;
    *far_z = hi;
}

void rv_camera_matrices(const RvCamera *cam, float aspect, float near_z, float far_z, float view[16],
                        float proj[16]) {
    rv_m4_look_at_lh(view, cam->eye, cam->target, cam->up);
    rv_m4_perspective_lh(proj, DEG2RAD(cam->fov_y_deg), aspect, near_z, far_z);
}

void rv_orbit_to_camera(const RvOrbit *o, RvCamera *cam) {
    float r[3], u[3], f[3];
    orbit_basis(o->yaw_deg, o->pitch_deg, r, u, f);
    rv_v3_copy(cam->target, o->target);
    rv_v3_mad(cam->eye, o->target, f, -o->distance);
    rv_v3_set(cam->up, 0.0f, 1.0f, 0.0f);
    cam->fov_y_deg = o->fov_y_deg;
}

void rv_orbit_from_camera(RvOrbit *o, const RvCamera *cam) {
    float back[3], len;
    rv_v3_sub(back, cam->eye, cam->target);
    len = rv_v3_length(back);
    rv_v3_copy(o->target, cam->target);
    o->distance = len > 1e-6f ? len : 1.0f;
    o->fov_y_deg = cam->fov_y_deg;
    if (len > 1e-6f) {
        o->pitch_deg = RAD2DEG(asinf(back[1] / len));
        o->yaw_deg = RAD2DEG(atan2f(back[0], -back[2]));
    } else {
        o->pitch_deg = 0.0f;
        o->yaw_deg = 0.0f;
    }
}

void rv_orbit_rotate(RvOrbit *o, float dyaw_deg, float dpitch_deg) {
    o->yaw_deg += dyaw_deg;
    while (o->yaw_deg > 180.0f) o->yaw_deg -= 360.0f;
    while (o->yaw_deg < -180.0f) o->yaw_deg += 360.0f;
    o->pitch_deg += dpitch_deg;
    if (o->pitch_deg > 89.0f) o->pitch_deg = 89.0f;
    if (o->pitch_deg < -89.0f) o->pitch_deg = -89.0f;
}

void rv_orbit_pan(RvOrbit *o, float dx_px, float dy_px, int viewport_height) {
    float r[3], u[3], f[3];
    float units_per_px = 2.0f * o->distance * tanf(DEG2RAD(o->fov_y_deg) * 0.5f) /
                         (float)(viewport_height > 0 ? viewport_height : 1);
    orbit_basis(o->yaw_deg, o->pitch_deg, r, u, f);
    /* dragging right moves the scene right, i.e. the target left */
    rv_v3_mad(o->target, o->target, r, -dx_px * units_per_px);
    rv_v3_mad(o->target, o->target, u, dy_px * units_per_px);
}

void rv_orbit_zoom(RvOrbit *o, float factor) {
    o->distance *= factor;
    if (o->distance < 0.5f) o->distance = 0.5f;
    if (o->distance > 500.0f) o->distance = 500.0f;
}
