/* rv_xform.c - double-precision quaternions and rigid transforms. See rv_xform.h. */
#include <math.h>
#include <string.h>
#include "rv_xform.h"

#define PI_D 3.14159265358979323846

void rv_q_identity(double q[4]) {
    q[0] = q[1] = q[2] = 0.0;
    q[3] = 1.0;
}

void rv_q_copy(double out[4], const double q[4]) {
    memcpy(out, q, 4 * sizeof(double));
}

void rv_q_mul(double out[4], const double a[4], const double b[4]) {
    double x = a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1];
    double y = a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0];
    double z = a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3];
    double w = a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2];
    out[0] = x;
    out[1] = y;
    out[2] = z;
    out[3] = w;
}

void rv_q_conj(double out[4], const double q[4]) {
    out[0] = -q[0];
    out[1] = -q[1];
    out[2] = -q[2];
    out[3] = q[3];
}

void rv_q_normalize(double out[4], const double q[4]) {
    double n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3], inv;
    if (n2 == 1.0) {
        if (out != q) rv_q_copy(out, q);
        return;
    }
    if (!(n2 > 0.0)) {
        rv_q_identity(out);
        return;
    }
    inv = 1.0 / sqrt(n2);
    out[0] = q[0] * inv;
    out[1] = q[1] * inv;
    out[2] = q[2] * inv;
    out[3] = q[3] * inv;
}

void rv_q_from_axis_angle(double out[4], const double axis[3], double angle) {
    double s = sin(0.5 * angle);
    out[0] = axis[0] * s;
    out[1] = axis[1] * s;
    out[2] = axis[2] * s;
    out[3] = cos(0.5 * angle);
}

void rv_q_to_mat(double r[9], const double q[4]) {
    double x = q[0], y = q[1], z = q[2], w = q[3];
    r[0] = 1.0 - 2.0 * (y * y + z * z);
    r[1] = 2.0 * (x * y - z * w);
    r[2] = 2.0 * (x * z + y * w);
    r[3] = 2.0 * (x * y + z * w);
    r[4] = 1.0 - 2.0 * (x * x + z * z);
    r[5] = 2.0 * (y * z - x * w);
    r[6] = 2.0 * (x * z - y * w);
    r[7] = 2.0 * (y * z + x * w);
    r[8] = 1.0 - 2.0 * (x * x + y * y);
}

void rv_q_from_mat(double q[4], const double r[9]) {
    double tr = r[0] + r[4] + r[8], s;
    if (tr > 0.0) {
        s = sqrt(tr + 1.0) * 2.0;
        q[3] = 0.25 * s;
        q[0] = (r[7] - r[5]) / s;
        q[1] = (r[2] - r[6]) / s;
        q[2] = (r[3] - r[1]) / s;
    } else if (r[0] > r[4] && r[0] > r[8]) {
        s = sqrt(1.0 + r[0] - r[4] - r[8]) * 2.0;
        q[3] = (r[7] - r[5]) / s;
        q[0] = 0.25 * s;
        q[1] = (r[1] + r[3]) / s;
        q[2] = (r[2] + r[6]) / s;
    } else if (r[4] > r[8]) {
        s = sqrt(1.0 + r[4] - r[0] - r[8]) * 2.0;
        q[3] = (r[2] - r[6]) / s;
        q[0] = (r[1] + r[3]) / s;
        q[1] = 0.25 * s;
        q[2] = (r[5] + r[7]) / s;
    } else {
        s = sqrt(1.0 + r[8] - r[0] - r[4]) * 2.0;
        q[3] = (r[3] - r[1]) / s;
        q[0] = (r[2] + r[6]) / s;
        q[1] = (r[5] + r[7]) / s;
        q[2] = 0.25 * s;
    }
    rv_q_normalize(q, q);
}

void rv_q_rotate(double out[3], const double q[4], const double v[3]) {
    double r[9], x, y, z;
    rv_q_to_mat(r, q);
    x = r[0] * v[0] + r[1] * v[1] + r[2] * v[2];
    y = r[3] * v[0] + r[4] * v[1] + r[5] * v[2];
    z = r[6] * v[0] + r[7] * v[1] + r[8] * v[2];
    out[0] = x;
    out[1] = y;
    out[2] = z;
}

void rv_q_pow(double out[4], const double q[4], double w) {
    double v[3], s, c, half, a, k;
    if (w == 1.0) {
        rv_q_copy(out, q);
        return;
    }
    if (w == -1.0) {
        rv_q_conj(out, q);
        return;
    }
    /* shortest arc: q and -q are the same rotation; take the one with w >= 0 */
    if (q[3] < 0.0) {
        v[0] = -q[0];
        v[1] = -q[1];
        v[2] = -q[2];
        c = -q[3];
    } else {
        v[0] = q[0];
        v[1] = q[1];
        v[2] = q[2];
        c = q[3];
    }
    s = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (w == 0.0 || s == 0.0) {
        rv_q_identity(out);
        return;
    }
    half = atan2(s, c); /* half the rotation angle, in [0, pi/2] */
    a = half * w;
    k = sin(a) / s;
    out[0] = v[0] * k;
    out[1] = v[1] * k;
    out[2] = v[2] * k;
    out[3] = cos(a);
}

void rv_q_twist(double out[4], const double q[4], const double axis[3]) {
    double p = q[0] * axis[0] + q[1] * axis[1] + q[2] * axis[2], t[4];
    t[0] = axis[0] * p;
    t[1] = axis[1] * p;
    t[2] = axis[2] * p;
    t[3] = q[3];
    rv_q_normalize(out, t); /* zero (a half turn perpendicular to the axis) gives the identity */
}

double rv_q_twist_angle(const double q[4], const double axis[3]) {
    double p = q[0] * axis[0] + q[1] * axis[1] + q[2] * axis[2];
    double a = 2.0 * atan2(p, q[3]);
    if (a > PI_D) a -= 2.0 * PI_D;
    if (a <= -PI_D) a += 2.0 * PI_D;
    return a;
}

void rv_q_to_euler_xyz(double e[3], const double q[4]) {
    double r[9], sy;
    rv_q_to_mat(r, q);
    sy = -r[6];
    if (sy > 1.0) sy = 1.0;
    if (sy < -1.0) sy = -1.0;
    e[1] = asin(sy);
    if (fabs(sy) < 1.0 - 1e-12) {
        e[0] = atan2(r[7], r[8]);
        e[2] = atan2(r[3], r[0]);
    } else { /* gimbal lock: put everything into Z */
        e[0] = 0.0;
        e[2] = atan2(-r[1], r[4]);
    }
}

void rv_q_from_euler_xyz(double q[4], const double e[3]) {
    static const double ax[3] = {1, 0, 0}, ay[3] = {0, 1, 0}, az[3] = {0, 0, 1};
    double qx[4], qy[4], qz[4], t[4];
    rv_q_from_axis_angle(qx, ax, e[0]);
    rv_q_from_axis_angle(qy, ay, e[1]);
    rv_q_from_axis_angle(qz, az, e[2]);
    rv_q_mul(t, qy, qx);
    rv_q_mul(q, qz, t);
}

void rv_xf_identity(RvXform *x) {
    memset(x, 0, sizeof *x);
    x->r[0] = x->r[4] = x->r[8] = 1.0;
}

void rv_xf_mul(RvXform *out, const RvXform *a, const RvXform *b) {
    RvXform t;
    int i, j;
    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++)
            t.r[3 * i + j] = a->r[3 * i] * b->r[j] + a->r[3 * i + 1] * b->r[3 + j] + a->r[3 * i + 2] * b->r[6 + j];
        t.t[i] = a->r[3 * i] * b->t[0] + a->r[3 * i + 1] * b->t[1] + a->r[3 * i + 2] * b->t[2] + a->t[i];
    }
    *out = t;
}

void rv_xf_from_tq(RvXform *x, const double t[3], const double q[4]) {
    rv_q_to_mat(x->r, q);
    x->t[0] = t[0];
    x->t[1] = t[1];
    x->t[2] = t[2];
}

void rv_xf_inverse(RvXform *out, const RvXform *x) {
    RvXform t;
    int i, j;
    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++) t.r[3 * i + j] = x->r[3 * j + i];
    for (i = 0; i < 3; i++) t.t[i] = -(t.r[3 * i] * x->t[0] + t.r[3 * i + 1] * x->t[1] + t.r[3 * i + 2] * x->t[2]);
    *out = t;
}

void rv_xf_apply(double out[3], const RvXform *x, const double p[3]) {
    double a = x->r[0] * p[0] + x->r[1] * p[1] + x->r[2] * p[2] + x->t[0];
    double b = x->r[3] * p[0] + x->r[4] * p[1] + x->r[5] * p[2] + x->t[1];
    double c = x->r[6] * p[0] + x->r[7] * p[1] + x->r[8] * p[2] + x->t[2];
    out[0] = a;
    out[1] = b;
    out[2] = c;
}

void rv_xf_apply_dir(double out[3], const RvXform *x, const double d[3]) {
    double a = x->r[0] * d[0] + x->r[1] * d[1] + x->r[2] * d[2];
    double b = x->r[3] * d[0] + x->r[4] * d[1] + x->r[5] * d[2];
    double c = x->r[6] * d[0] + x->r[7] * d[1] + x->r[8] * d[2];
    out[0] = a;
    out[1] = b;
    out[2] = c;
}

void rv_xf_apply_dir_inv(double out[3], const RvXform *x, const double v[3]) {
    double a = x->r[0] * v[0] + x->r[3] * v[1] + x->r[6] * v[2];
    double b = x->r[1] * v[0] + x->r[4] * v[1] + x->r[7] * v[2];
    double c = x->r[2] * v[0] + x->r[5] * v[1] + x->r[8] * v[2];
    out[0] = a;
    out[1] = b;
    out[2] = c;
}

double rv_d3_dot(const double a[3], const double b[3]) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

void rv_d3_cross(double out[3], const double a[3], const double b[3]) {
    double x = a[1] * b[2] - a[2] * b[1];
    double y = a[2] * b[0] - a[0] * b[2];
    double z = a[0] * b[1] - a[1] * b[0];
    out[0] = x;
    out[1] = y;
    out[2] = z;
}

double rv_d3_length(const double a[3]) {
    return sqrt(rv_d3_dot(a, a));
}

double rv_d3_dist(const double a[3], const double b[3]) {
    double d[3];
    d[0] = a[0] - b[0];
    d[1] = a[1] - b[1];
    d[2] = a[2] - b[2];
    return rv_d3_length(d);
}
