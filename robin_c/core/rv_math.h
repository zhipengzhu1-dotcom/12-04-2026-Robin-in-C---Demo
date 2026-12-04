/*
 * rv_math.h - small vector and matrix helpers (headless).
 *
 * Vectors are float[3]. Matrices are float[16], column-major (m[col * 4 + row]), the layout
 * glUniformMatrix4fv takes with transpose = GL_FALSE. Points are column vectors: p' = M * p.
 *
 * World space is MMD's own: left-handed, Y up, the character faces -Z, front faces clockwise.
 * rv_m4_look_at_lh builds a view space that is also left-handed (x right, y up, z forward into
 * the screen), so the rendered image equals MMD's and front faces stay clockwise on screen.
 * rv_m4_perspective_lh maps view z in [near, far] to OpenGL clip depth [-1, 1].
 */
#ifndef RV_MATH_H
#define RV_MATH_H

#ifdef __cplusplus
extern "C" {
#endif

#define RV_PI 3.14159265358979323846

void rv_v3_set(float r[3], float x, float y, float z);
void rv_v3_copy(float r[3], const float a[3]);
void rv_v3_add(float r[3], const float a[3], const float b[3]);
void rv_v3_sub(float r[3], const float a[3], const float b[3]);
void rv_v3_scale(float r[3], const float a[3], float s);
void rv_v3_mad(float r[3], const float a[3], const float b[3], float s); /* r = a + b * s */
float rv_v3_dot(const float a[3], const float b[3]);
void rv_v3_cross(float r[3], const float a[3], const float b[3]);
float rv_v3_length(const float a[3]);
void rv_v3_normalize(float r[3], const float a[3]); /* leaves a zero vector as zero */
void rv_v3_min(float r[3], const float a[3], const float b[3]);
void rv_v3_max(float r[3], const float a[3], const float b[3]);

void rv_m4_identity(float m[16]);
void rv_m4_mul(float r[16], const float a[16], const float b[16]); /* r = a * b; r may alias */
void rv_m4_transform_point(float r[3], const float m[16], const float p[3]);   /* w = 1, no divide */
void rv_m4_transform_dir(float r[3], const float m[16], const float d[3]);     /* w = 0 */
/* Full 4-component product: r = m * (p, w). */
void rv_m4_transform4(float r[4], const float m[16], const float p[3], float w);
void rv_m4_look_at_lh(float m[16], const float eye[3], const float target[3], const float up[3]);
void rv_m4_perspective_lh(float m[16], float fov_y_radians, float aspect, float near_z, float far_z);

#ifdef __cplusplus
}
#endif

#endif /* RV_MATH_H */
