/* rv_math.c - vector and matrix helpers. See rv_math.h for the conventions. */
#include <math.h>
#include <string.h>
#include "rv_math.h"

void rv_v3_set(float r[3], float x, float y, float z) {
    r[0] = x;
    r[1] = y;
    r[2] = z;
}

void rv_v3_copy(float r[3], const float a[3]) {
    r[0] = a[0];
    r[1] = a[1];
    r[2] = a[2];
}

void rv_v3_add(float r[3], const float a[3], const float b[3]) {
    r[0] = a[0] + b[0];
    r[1] = a[1] + b[1];
    r[2] = a[2] + b[2];
}

void rv_v3_sub(float r[3], const float a[3], const float b[3]) {
    r[0] = a[0] - b[0];
    r[1] = a[1] - b[1];
    r[2] = a[2] - b[2];
}

void rv_v3_scale(float r[3], const float a[3], float s) {
    r[0] = a[0] * s;
    r[1] = a[1] * s;
    r[2] = a[2] * s;
}

void rv_v3_mad(float r[3], const float a[3], const float b[3], float s) {
    r[0] = a[0] + b[0] * s;
    r[1] = a[1] + b[1] * s;
    r[2] = a[2] + b[2] * s;
}

float rv_v3_dot(const float a[3], const float b[3]) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

void rv_v3_cross(float r[3], const float a[3], const float b[3]) {
    float x = a[1] * b[2] - a[2] * b[1];
    float y = a[2] * b[0] - a[0] * b[2];
    float z = a[0] * b[1] - a[1] * b[0];
    r[0] = x;
    r[1] = y;
    r[2] = z;
}

float rv_v3_length(const float a[3]) {
    return sqrtf(rv_v3_dot(a, a));
}

void rv_v3_normalize(float r[3], const float a[3]) {
    float len = rv_v3_length(a);
    if (len > 0.0f)
        rv_v3_scale(r, a, 1.0f / len);
    else
        rv_v3_set(r, 0.0f, 0.0f, 0.0f);
}

void rv_v3_min(float r[3], const float a[3], const float b[3]) {
    r[0] = a[0] < b[0] ? a[0] : b[0];
    r[1] = a[1] < b[1] ? a[1] : b[1];
    r[2] = a[2] < b[2] ? a[2] : b[2];
}

void rv_v3_max(float r[3], const float a[3], const float b[3]) {
    r[0] = a[0] > b[0] ? a[0] : b[0];
    r[1] = a[1] > b[1] ? a[1] : b[1];
    r[2] = a[2] > b[2] ? a[2] : b[2];
}

void rv_m4_identity(float m[16]) {
    memset(m, 0, 16 * sizeof(float));
    m[0] = m[5] = m[10] = m[15] = 1.0f;
}

void rv_m4_mul(float r[16], const float a[16], const float b[16]) {
    float t[16];
    int c, row, k;
    for (c = 0; c < 4; c++)
        for (row = 0; row < 4; row++) {
            float s = 0.0f;
            for (k = 0; k < 4; k++) s += a[k * 4 + row] * b[c * 4 + k];
            t[c * 4 + row] = s;
        }
    memcpy(r, t, sizeof t);
}

void rv_m4_transform4(float r[4], const float m[16], const float p[3], float w) {
    float t[4];
    int row;
    for (row = 0; row < 4; row++) t[row] = m[row] * p[0] + m[4 + row] * p[1] + m[8 + row] * p[2] + m[12 + row] * w;
    memcpy(r, t, sizeof t);
}

void rv_m4_transform_point(float r[3], const float m[16], const float p[3]) {
    float t[4];
    rv_m4_transform4(t, m, p, 1.0f);
    rv_v3_copy(r, t);
}

void rv_m4_transform_dir(float r[3], const float m[16], const float d[3]) {
    float t[4];
    rv_m4_transform4(t, m, d, 0.0f);
    rv_v3_copy(r, t);
}

void rv_m4_look_at_lh(float m[16], const float eye[3], const float target[3], const float up[3]) {
    float f[3], s[3], u[3], t[3];
    rv_v3_sub(t, target, eye);
    rv_v3_normalize(f, t);
    rv_v3_cross(t, up, f); /* left-handed: right = up x forward */
    rv_v3_normalize(s, t);
    rv_v3_cross(u, f, s);
    rv_m4_identity(m);
    m[0] = s[0];
    m[4] = s[1];
    m[8] = s[2];
    m[1] = u[0];
    m[5] = u[1];
    m[9] = u[2];
    m[2] = f[0];
    m[6] = f[1];
    m[10] = f[2];
    m[12] = -rv_v3_dot(s, eye);
    m[13] = -rv_v3_dot(u, eye);
    m[14] = -rv_v3_dot(f, eye);
}

void rv_m4_perspective_lh(float m[16], float fov_y_radians, float aspect, float near_z, float far_z) {
    float f = 1.0f / tanf(fov_y_radians * 0.5f);
    memset(m, 0, 16 * sizeof(float));
    m[0] = f / aspect;
    m[5] = f;
    m[10] = (far_z + near_z) / (far_z - near_z);
    m[14] = -2.0f * far_z * near_z / (far_z - near_z);
    m[11] = 1.0f; /* w = view z */
}
