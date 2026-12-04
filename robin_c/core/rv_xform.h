/*
 * rv_xform.h - double-precision quaternions and rigid transforms for posing (headless).
 *
 * Coordinates are MMD's own numbers (left-handed, Y up, the character faces -Z). Nothing is
 * converted: a quaternion q = (x, y, z, w) rotates a vector v as v' = q v q*, with the usual
 * matrix formula. That is the same arithmetic as MMD's Direct3D row-vector matrices, so pose
 * quaternions and PMX positions are used exactly as stored.
 *
 * Quaternions are double[4] in the order x, y, z, w. q_mul(a, b) applies b first, then a.
 * RvXform is a rotation (3x3, row-major: r[3 * row + col]) plus a translation; it maps a point
 * p to r * p + t. Composition rv_xf_mul(a, b) applies b first, then a.
 */
#ifndef RV_XFORM_H
#define RV_XFORM_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RvXform {
    double r[9]; /* row-major rotation */
    double t[3];
} RvXform;

void rv_q_identity(double q[4]);
void rv_q_copy(double out[4], const double q[4]);
/* out = a * b (apply b, then a). out may alias a or b. */
void rv_q_mul(double out[4], const double a[4], const double b[4]);
void rv_q_conj(double out[4], const double q[4]);
/* Normalise; a zero quaternion becomes the identity. A unit quaternion is returned unchanged
   bit for bit when its squared length is exactly 1 (so the identity stays exact). */
void rv_q_normalize(double out[4], const double q[4]);
/* Rotation by angle (radians) about a unit axis. */
void rv_q_from_axis_angle(double out[4], const double axis[3], double angle);
void rv_q_to_mat(double r[9], const double q[4]);
void rv_q_from_mat(double q[4], const double r[9]);
void rv_q_rotate(double out[3], const double q[4], const double v[3]);
/* The rotation q scaled by a weight, along the shortest arc: slerp(identity, q, w).
   w = 1 gives q, w = 0 the identity, w = -1 the inverse, fractions a part of the angle about the
   same axis, w outside [-1, 1] extrapolates. */
void rv_q_pow(double out[4], const double q[4], double w);
/* The twist of q about a unit axis (swing-twist decomposition): the rotation about that axis
   closest to q. A rotation that is already about the axis is returned unchanged up to rounding. */
void rv_q_twist(double out[4], const double q[4], const double axis[3]);
/* Signed angle of the twist of q about a unit axis, in (-pi, pi]. */
double rv_q_twist_angle(const double q[4], const double axis[3]);
/* Euler angles for IK limits: q = Rz(e[2]) * Ry(e[1]) * Rx(e[0]), i.e. X is applied first. */
void rv_q_to_euler_xyz(double e[3], const double q[4]);
void rv_q_from_euler_xyz(double q[4], const double e[3]);

void rv_xf_identity(RvXform *x);
/* out = a o b (apply b, then a). out may alias a or b. */
void rv_xf_mul(RvXform *out, const RvXform *a, const RvXform *b);
/* x = translation t, then rotation q: maps p to t + R(q) p */
void rv_xf_from_tq(RvXform *x, const double t[3], const double q[4]);
void rv_xf_inverse(RvXform *out, const RvXform *x);
void rv_xf_apply(double out[3], const RvXform *x, const double p[3]);
void rv_xf_apply_dir(double out[3], const RvXform *x, const double d[3]);
/* out = R^T v: a world direction expressed in the transform's own axes */
void rv_xf_apply_dir_inv(double out[3], const RvXform *x, const double v[3]);

double rv_d3_dot(const double a[3], const double b[3]);
void rv_d3_cross(double out[3], const double a[3], const double b[3]);
double rv_d3_length(const double a[3]);
double rv_d3_dist(const double a[3], const double b[3]);

#ifdef __cplusplus
}
#endif

#endif /* RV_XFORM_H */
