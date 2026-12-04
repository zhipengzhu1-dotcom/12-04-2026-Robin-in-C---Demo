/*
 * rv_alive_body.c - layer 3 of Robin alive: the body that follows layer 2's targets, the jump
 * machine, the driver and the start-up (see rv_alive.h).
 *
 * Each step: the behaviour signals (layer 1) and the targets (layer 2) advance; springs carry the
 * centre, pelvis, spine, shoulders and head offsets toward their targets (hips lead, chest and head
 * follow through their own lag); the jump machine owns the centre height while a jump runs and the
 * centre of mass in flight; the legs reach planted feet (or flying ones) by analytic two-bone IK
 * with the heel lifting when the leg would otherwise be too short; the head turns toward where the
 * gaze puts it, the eyes aim at the fixation point from the head as it actually stands; the arms
 * reach their palm targets by analytic two-bone IK with the hand turned by the forearm twist and the
 * wrist; the fingers take their shape; the face morphs follow the expression.
 *
 * The driver's own forward kinematics runs over the table of bones it poses (bone frames are the
 * model axes at rest, so a pose rotation is in model axes); bones between table bones are at rest.
 * The model's leg IK is switched off while this drives the rig (the legs are solved here).
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "pmx_fs.h"
#include "rv_alive_int.h"
#include "rv_xform.h"

#define PI_D 3.14159265358979323846
#define D2R (PI_D / 180.0)
#define R2D (180.0 / PI_D)
#define SIDE9(base, s) ((base) + 9 * (s))
#define FING(s, k) (RV_AB_FINGERS_L + 15 * (s) + (k))

static const char *const bone_names[RV_AB_COUNT] = {
    "\345\205\250\343\201\246\343\201\256\350\246\252", /* 全ての親 */
    "\343\202\273\343\203\263\343\202\277\343\203\274", /* センター */
    "\343\202\260\343\203\253\343\203\274\343\203\226", /* グルーブ */
    "\350\205\260", /* 腰 */
    "\344\270\213\345\215\212\350\272\253", /* 下半身 */
    "\344\270\212\345\215\212\350\272\253", /* 上半身 */
    "\344\270\212\345\215\212\350\272\253" "1", /* 上半身1 */
    "\344\270\212\345\215\212\350\272\253" "2", /* 上半身2 */
    "\351\246\226", /* 首 */
    "\351\240\255", /* 頭 */
    "\344\270\241\347\233\256", /* 両目 */
    "\345\267\246\347\233\256", /* 左目 */
    "\345\217\263\347\233\256", /* 右目 */
    "\345\267\246\350\202\251P", /* 左肩P */
    "\345\267\246\350\202\251", /* 左肩 */
    "\345\267\246\350\202\251C", /* 左肩C */
    "\345\267\246\350\205\225", /* 左腕 */
    "\345\267\246\350\205\225\346\215\251", /* 左腕捩 */
    "\345\267\246\343\201\262\343\201\230", /* 左ひじ */
    "\345\267\246\346\211\213\346\215\251", /* 左手捩 */
    "\345\267\246\346\211\213\351\246\226", /* 左手首 */
    "\345\267\246\346\211\213\345\205\210", /* 左手先 */
    "\345\217\263\350\202\251P", /* 右肩P */
    "\345\217\263\350\202\251", /* 右肩 */
    "\345\217\263\350\202\251C", /* 右肩C */
    "\345\217\263\350\205\225", /* 右腕 */
    "\345\217\263\350\205\225\346\215\251", /* 右腕捩 */
    "\345\217\263\343\201\262\343\201\230", /* 右ひじ */
    "\345\217\263\346\211\213\346\215\251", /* 右手捩 */
    "\345\217\263\346\211\213\351\246\226", /* 右手首 */
    "\345\217\263\346\211\213\345\205\210", /* 右手先 */
    "\345\267\246\350\266\263IK\350\246\252", /* 左足IK親 */
    "\345\267\246\350\266\263\357\274\251\357\274\253", /* 左足ＩＫ */
    "\345\267\246\343\201\244\343\201\276\345\205\210\357\274\251\357\274\253", /* 左つま先ＩＫ */
    "\350\205\260\343\202\255\343\203\243\343\203\263\343\202\273\343\203\253\345\267\246", /* 腰キャンセル左 */
    "\345\267\246\350\266\263", /* 左足 */
    "\345\267\246\343\201\262\343\201\226", /* 左ひざ */
    "\345\267\246\350\266\263\351\246\226", /* 左足首 */
    "\345\267\246\343\201\244\343\201\276\345\205\210", /* 左つま先 */
    "\345\267\246\350\266\263\345\205\210EX", /* 左足先EX */
    "\345\217\263\350\266\263IK\350\246\252", /* 右足IK親 */
    "\345\217\263\350\266\263\357\274\251\357\274\253", /* 右足ＩＫ */
    "\345\217\263\343\201\244\343\201\276\345\205\210\357\274\251\357\274\253", /* 右つま先ＩＫ */
    "\350\205\260\343\202\255\343\203\243\343\203\263\343\202\273\343\203\253\345\217\263", /* 腰キャンセル右 */
    "\345\217\263\350\266\263", /* 右足 */
    "\345\217\263\343\201\262\343\201\226", /* 右ひざ */
    "\345\217\263\350\266\263\351\246\226", /* 右足首 */
    "\345\217\263\343\201\244\343\201\276\345\205\210", /* 右つま先 */
    "\345\217\263\350\266\263\345\205\210EX", /* 右足先EX */
    "\345\267\246\350\246\252\346\214\207\357\274\220", /* 左親指０ */
    "\345\267\246\350\246\252\346\214\207\357\274\221", /* 左親指１ */
    "\345\267\246\350\246\252\346\214\207\357\274\222", /* 左親指２ */
    "\345\267\246\344\272\272\346\214\207\357\274\221", /* 左人指１ */
    "\345\267\246\344\272\272\346\214\207\357\274\222", /* 左人指２ */
    "\345\267\246\344\272\272\346\214\207\357\274\223", /* 左人指３ */
    "\345\267\246\344\270\255\346\214\207\357\274\221", /* 左中指１ */
    "\345\267\246\344\270\255\346\214\207\357\274\222", /* 左中指２ */
    "\345\267\246\344\270\255\346\214\207\357\274\223", /* 左中指３ */
    "\345\267\246\350\226\254\346\214\207\357\274\221", /* 左薬指１ */
    "\345\267\246\350\226\254\346\214\207\357\274\222", /* 左薬指２ */
    "\345\267\246\350\226\254\346\214\207\357\274\223", /* 左薬指３ */
    "\345\267\246\345\260\217\346\214\207\357\274\221", /* 左小指１ */
    "\345\267\246\345\260\217\346\214\207\357\274\222", /* 左小指２ */
    "\345\267\246\345\260\217\346\214\207\357\274\223", /* 左小指３ */
    "\345\217\263\350\246\252\346\214\207\357\274\220", /* 右親指０ */
    "\345\217\263\350\246\252\346\214\207\357\274\221", /* 右親指１ */
    "\345\217\263\350\246\252\346\214\207\357\274\222", /* 右親指２ */
    "\345\217\263\344\272\272\346\214\207\357\274\221", /* 右人指１ */
    "\345\217\263\344\272\272\346\214\207\357\274\222", /* 右人指２ */
    "\345\217\263\344\272\272\346\214\207\357\274\223", /* 右人指３ */
    "\345\217\263\344\270\255\346\214\207\357\274\221", /* 右中指１ */
    "\345\217\263\344\270\255\346\214\207\357\274\222", /* 右中指２ */
    "\345\217\263\344\270\255\346\214\207\357\274\223", /* 右中指３ */
    "\345\217\263\350\226\254\346\214\207\357\274\221", /* 右薬指１ */
    "\345\217\263\350\226\254\346\214\207\357\274\222", /* 右薬指２ */
    "\345\217\263\350\226\254\346\214\207\357\274\223", /* 右薬指３ */
    "\345\217\263\345\260\217\346\214\207\357\274\221", /* 右小指１ */
    "\345\217\263\345\260\217\346\214\207\357\274\222", /* 右小指２ */
    "\345\217\263\345\260\217\346\214\207\357\274\223", /* 右小指３ */
};
static const char *const morph_names[RV_AM_COUNT] = {
    "\343\201\276\343\201\260\343\201\237\343\201\215", /* まばたき */
    "\347\254\221\343\201\204", /* 笑い */
    "\343\201\263\343\201\243\343\201\217\343\202\212", /* びっくり */
    "\343\202\246\343\202\243\343\203\263\343\202\257", /* ウィンク */
    "\343\202\246\343\202\243\343\203\263\343\202\257\345\217\263", /* ウィンク右 */
    "\343\202\246\343\202\243\343\203\263\343\202\257\357\274\222", /* ウィンク２ */
    "\357\275\263\357\275\250\357\276\235\357\275\270\357\274\222\345\217\263", /* ｳｨﾝｸ２右 */
    "\343\201\230\343\201\250\347\233\256", /* じと目 */
    "\346\202\262\343\201\227\343\202\200", /* 悲しむ */
    "\344\270\213\347\234\274\344\270\212", /* 下眼上 */
    "\343\201\202", /* あ */
    "\343\201\204", /* い */
    "\343\201\206", /* う */
    "\343\201\212", /* お */
    "\343\203\257", /* ワ */
    "\345\217\243\350\247\222\344\270\212\343\201\222", /* 口角上げ */
    "\345\217\243\350\247\222\344\270\213\343\201\222", /* 口角下げ */
    "\345\217\243\346\250\252\345\272\203\343\201\222", /* 口横広げ */
    "\345\217\243\346\250\252\347\213\255\343\202\201", /* 口横狭め */
    "\344\270\212", /* 上 */
    "\344\270\212\345\267\246", /* 上左 */
    "\344\270\212\345\217\263", /* 上右 */
    "\343\201\253\343\201\223\343\202\212", /* にこり */
    "\346\202\262\343\201\227", /* 悲し */
    "\346\200\222\343\202\212", /* 怒り */
};

/* ------------------------------------------------------------------ small vector and matrix helpers */

static void v3(double o[3], double x, double y, double z) {
    o[0] = x;
    o[1] = y;
    o[2] = z;
}
static void vsub(double o[3], const double a[3], const double b[3]) {
    o[0] = a[0] - b[0];
    o[1] = a[1] - b[1];
    o[2] = a[2] - b[2];
}
static void vadd(double o[3], const double a[3], const double b[3]) {
    o[0] = a[0] + b[0];
    o[1] = a[1] + b[1];
    o[2] = a[2] + b[2];
}
static void vmad(double o[3], const double a[3], const double b[3], double s) {
    o[0] = a[0] + b[0] * s;
    o[1] = a[1] + b[1] * s;
    o[2] = a[2] + b[2] * s;
}
static double vdot(const double a[3], const double b[3]) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
static void vcross(double o[3], const double a[3], const double b[3]) {
    double t[3];
    t[0] = a[1] * b[2] - a[2] * b[1];
    t[1] = a[2] * b[0] - a[0] * b[2];
    t[2] = a[0] * b[1] - a[1] * b[0];
    memcpy(o, t, sizeof t);
}
static double vlen(const double a[3]) {
    return sqrt(vdot(a, a));
}
static double vnorm(double v[3]) {
    double n = vlen(v);
    if (n > 1e-12) {
        v[0] /= n;
        v[1] /= n;
        v[2] /= n;
    }
    return n;
}
static void vlerp(double o[3], const double a[3], const double b[3], double u) {
    o[0] = a[0] + (b[0] - a[0]) * u;
    o[1] = a[1] + (b[1] - a[1]) * u;
    o[2] = a[2] + (b[2] - a[2]) * u;
}
/* the part of v across the unit axis n, normalised */
static void vperp(double o[3], const double v[3], const double n[3]) {
    vmad(o, v, n, -vdot(v, n));
    vnorm(o);
}
static void mmul(double o[9], const double a[9], const double b[9]) {
    double t[9];
    int i, j;
    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++) t[3 * i + j] = a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j];
    memcpy(o, t, sizeof t);
}
static void mtmul(double o[9], const double a[9], const double b[9]) { /* a^T b */
    double t[9];
    int i, j;
    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++) t[3 * i + j] = a[i] * b[j] + a[3 + i] * b[3 + j] + a[6 + i] * b[6 + j];
    memcpy(o, t, sizeof t);
}
static void mvec(double o[3], const double m[9], const double v[3]) {
    double t[3];
    t[0] = m[0] * v[0] + m[1] * v[1] + m[2] * v[2];
    t[1] = m[3] * v[0] + m[4] * v[1] + m[5] * v[2];
    t[2] = m[6] * v[0] + m[7] * v[1] + m[8] * v[2];
    memcpy(o, t, sizeof t);
}
static void mtvec(double o[3], const double m[9], const double v[3]) {
    double t[3];
    t[0] = m[0] * v[0] + m[3] * v[1] + m[6] * v[2];
    t[1] = m[1] * v[0] + m[4] * v[1] + m[7] * v[2];
    t[2] = m[2] * v[0] + m[5] * v[1] + m[8] * v[2];
    memcpy(o, t, sizeof t);
}
static void mident(double m[9]) {
    memset(m, 0, sizeof(double) * 9);
    m[0] = m[4] = m[8] = 1.0;
}
/* Ry(yaw) Rx(pitch) Rz(roll), degrees */
static void m_yxz(double m[9], double y, double x, double z) {
    double cy = cos(y * D2R), sy = sin(y * D2R), cx = cos(x * D2R), sx = sin(x * D2R), cz = cos(z * D2R), sz = sin(z * D2R);
    m[0] = cy * cz + sy * sx * sz;
    m[1] = -cy * sz + sy * sx * cz;
    m[2] = sy * cx;
    m[3] = cx * sz;
    m[4] = cx * cz;
    m[5] = -sx;
    m[6] = -sy * cz + cy * sx * sz;
    m[7] = sy * sz + cy * sx * cz;
    m[8] = cy * cx;
}
static void yxz_of(const double m[9], double *y, double *x, double *z) {
    *x = asin(rv_clamp(-m[5], -1.0, 1.0)) * R2D;
    *y = atan2(m[2], m[8]) * R2D;
    *z = atan2(m[3], m[4]) * R2D;
}
static void m_of(double m[9], const double q[4]) {
    rv_q_to_mat(m, q);
}
static void q_of(double q[4], const double m[9]) {
    double t[4];
    rv_q_from_mat(t, m);
    rv_q_normalize(q, t);
}
static void m_axis(double m[9], const double axis[3], double rad) {
    double q[4];
    rv_q_from_axis_angle(q, axis, rad);
    m_of(m, q);
}
/* orthonormal frame with columns x, y (made perpendicular to x), x cross y */
static void m_frame(double f[9], const double x[3], const double y[3]) {
    double a[3], b[3], c[3];
    memcpy(a, x, sizeof a);
    vnorm(a);
    vperp(b, y, a);
    vcross(c, a, b);
    f[0] = a[0], f[3] = a[1], f[6] = a[2];
    f[1] = b[0], f[4] = b[1], f[7] = b[2];
    f[2] = c[0], f[5] = c[1], f[8] = c[2];
}
/* the rotation taking frame F0 to F1: F1 F0^T */
static void m_between(double o[9], const double f1[9], const double f0[9]) {
    double t[9];
    int i, j;
    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++) t[3 * i + j] = f1[3 * i] * f0[3 * j] + f1[3 * i + 1] * f0[3 * j + 1] + f1[3 * i + 2] * f0[3 * j + 2];
    memcpy(o, t, sizeof t);
}
static double wrap180(double d) {
    while (d > 180.0) d -= 360.0;
    while (d <= -180.0) d += 360.0;
    return d;
}
/* rotate (x, z) of v about the vertical by yaw degrees (the same as m_yxz(yaw, 0, 0) v) */
static void rot_y(double o[3], const double v[3], double yaw) {
    double c = cos(yaw * D2R), s = sin(yaw * D2R), x = v[0], z = v[2];
    o[0] = c * x + s * z;
    o[1] = v[1];
    o[2] = -s * x + c * z;
}
static double spring1(RvSpring *s, double target, double omega, double zeta, double dt) {
    return rv_spring_step(s, target, omega, zeta, dt);
}

/* ------------------------------------------------------------------ hull */

static double cross2(const double *o, const double *a, const double *b) {
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
}

int rv_alive_hull(const double *pts, int n, double *out) {
    /* monotone chain on (x, z); sorts a copy by insertion (n is small or the caller accepts n^2) */
    double tmp[2 * 512];
    int i, j, k = 0, t;
    if (n > 512) n = 512;
    memcpy(tmp, pts, sizeof(double) * 2 * (size_t)n);
    for (i = 1; i < n; i++) {
        double x = tmp[2 * i], z = tmp[2 * i + 1];
        for (j = i - 1; j >= 0 && (tmp[2 * j] > x || (tmp[2 * j] == x && tmp[2 * j + 1] > z)); j--) {
            tmp[2 * j + 2] = tmp[2 * j];
            tmp[2 * j + 3] = tmp[2 * j + 1];
        }
        tmp[2 * j + 2] = x;
        tmp[2 * j + 3] = z;
    }
    if (n < 3) {
        memcpy(out, tmp, sizeof(double) * 2 * (size_t)n);
        return n;
    }
    for (i = 0; i < n; i++) {
        while (k >= 2 && cross2(out + 2 * (k - 2), out + 2 * (k - 1), tmp + 2 * i) <= 0.0) k--;
        out[2 * k] = tmp[2 * i];
        out[2 * k + 1] = tmp[2 * i + 1];
        k++;
    }
    for (i = n - 2, t = k + 1; i >= 0; i--) {
        while (k >= t && cross2(out + 2 * (k - 2), out + 2 * (k - 1), tmp + 2 * i) <= 0.0) k--;
        out[2 * k] = tmp[2 * i];
        out[2 * k + 1] = tmp[2 * i + 1];
        k++;
    }
    return k - 1;
}

/* In (x, z) with x right and z up the chain runs counter-clockwise; MMD's ground has x to her left
   and z behind her, which only mirrors the sense, so "inside" is taken from the sign of the area. */
double rv_alive_hull_dist(const double *h, int n, double x, double z) {
    double area = 0.0, sgn, dmin = 1e30, dout = 1e30;
    int i, inside = 1;
    if (n < 3) return -1e30;
    for (i = 0; i < n; i++) {
        const double *p = h + 2 * i, *q = h + 2 * ((i + 1) % n);
        area += p[0] * q[1] - q[0] * p[1];
    }
    sgn = area >= 0.0 ? 1.0 : -1.0;
    for (i = 0; i < n; i++) {
        const double *p = h + 2 * i, *q = h + 2 * ((i + 1) % n);
        double ex = q[0] - p[0], ez = q[1] - p[1], len = sqrt(ex * ex + ez * ez), d, u, px, pz;
        if (len < 1e-12) continue;
        d = sgn * (ex * (z - p[1]) - ez * (x - p[0])) / len; /* positive inside */
        if (d < 0.0) inside = 0;
        if (d < dmin) dmin = d;
        u = rv_clamp(((x - p[0]) * ex + (z - p[1]) * ez) / (len * len), 0.0, 1.0);
        px = p[0] + u * ex - x;
        pz = p[1] + u * ez - z;
        d = sqrt(px * px + pz * pz);
        if (d < dout) dout = d;
    }
    return inside ? dmin : -dout;
}

/* ------------------------------------------------------------------ forward kinematics, centre of mass */

static void fk(RvAlive *a) {
    int i;
    for (i = 0; i < RV_AB_COUNT; i++) {
        double r[9], off[3], t[3];
        int p = a->parent[i];
        m_of(r, a->pose_q[i]);
        vadd(off, a->rest_off[i], a->pose_t[i]);
        if (p < 0) {
            memcpy(a->world_r[i], r, sizeof r);
            memcpy(a->world_t[i], off, sizeof off);
        } else {
            mmul(a->world_r[i], a->world_r[p], r);
            mvec(t, a->world_r[p], off);
            vadd(a->world_t[i], a->world_t[p], t);
        }
    }
}

static void seg_point(const RvAlive *a, const double (*wr)[9], const double (*wt)[3], int b, double x, double y, double z,
                      double out[3]) {
    double d[3];
    d[0] = x - a->rest[b][0];
    d[1] = y - a->rest[b][1];
    d[2] = z - a->rest[b][2];
    mvec(out, wr[b], d);
    vadd(out, out, wt[b]);
}

/* de Leva's female segment masses (percent of the body); trunk segments as points riding on the
   spine bones, limb segments along the bones at their centre-of-mass fractions */
void rv_alive_com(const RvAlive *a, const double (*wr)[9], const double (*wt)[3], double com[3]) {
    double p[3], sum = 0.0, acc[3] = {0.0, 0.0, 0.0};
    int s;
#define ADD(m)                                                                                                         \
    do {                                                                                                               \
        vmad(acc, acc, p, (m));                                                                                        \
        sum += (m);                                                                                                    \
    } while (0)
    seg_point(a, wr, wt, RV_AB_HEAD, 0.0, 17.6, -0.1, p);
    ADD(6.68);
    seg_point(a, wr, wt, RV_AB_UPPER2, 0.0, 14.6, -0.1, p);
    ADD(15.45);
    seg_point(a, wr, wt, RV_AB_UPPER1, 0.0, 12.9, -0.25, p);
    ADD(14.65);
    seg_point(a, wr, wt, RV_AB_LOWER, 0.0, 11.0, 0.0, p);
    ADD(12.47);
    for (s = 0; s < 2; s++) {
        vlerp(p, wt[SIDE9(RV_AB_ARM_L, s)], wt[SIDE9(RV_AB_ELBOW_L, s)], 0.436);
        ADD(2.55);
        vlerp(p, wt[SIDE9(RV_AB_ELBOW_L, s)], wt[SIDE9(RV_AB_WRIST_L, s)], 0.43);
        ADD(1.38);
        vlerp(p, wt[SIDE9(RV_AB_WRIST_L, s)], wt[SIDE9(RV_AB_HAND_TIP_L, s)], 0.75);
        ADD(0.56);
        vlerp(p, wt[SIDE9(RV_AB_LEG_L, s)], wt[SIDE9(RV_AB_KNEE_L, s)], 0.40);
        ADD(14.78);
        vlerp(p, wt[SIDE9(RV_AB_KNEE_L, s)], wt[SIDE9(RV_AB_ANKLE_L, s)], 0.44);
        ADD(4.81);
        vlerp(p, wt[SIDE9(RV_AB_ANKLE_L, s)], wt[SIDE9(RV_AB_TOE_EX_L, s)], 0.5);
        ADD(1.29);
    }
#undef ADD
    com[0] = acc[0] / sum;
    com[1] = acc[1] / sum;
    com[2] = acc[2] / sum;
}

/* ------------------------------------------------------------------ init */

static int table_index(const RvAlive *a, int bone) {
    int i;
    for (i = 0; i < RV_AB_COUNT; i++)
        if (a->bone[i] == bone) return i;
    return -1;
}

void rv_alive_new_stance(RvAlive *a, double out[2][3]) {
    const RvAliveParams *p = &a->p;
    RvRng *r = &a->body_rng;
    double w = p->stance_width * rv_rng_range(r, 0.9, 1.15), fwd = p->stance_fwd * rv_rng_range(r, 0.4, 1.3);
    int front = rv_rng_chance(r, 0.5) ? 0 : 1, s;
    for (s = 0; s < 2; s++) {
        double m = s ? -1.0 : 1.0;
        out[s][0] = m * w;
        out[s][1] = -0.97 + (s == front ? -0.5 * fwd : 0.5 * fwd);
        out[s][2] = m * p->toe_in_deg * rv_rng_range(r, 0.5, 1.5); /* toes in: left foot yaws toward -X */
    }
}

static void plant_from_stance(RvAlive *a) {
    int s;
    for (s = 0; s < 2; s++) {
        double off[3], w[3];
        v3(off, a->stance.foot[s][0], 0.0, a->stance.foot[s][1]);
        rot_y(w, off, a->stance.yaw);
        a->foot[s].planted = 1;
        a->foot[s].ball[0] = a->stance.origin[0] + w[0];
        a->foot[s].ball[1] = 0.0;
        a->foot[s].ball[2] = a->stance.origin[1] + w[2];
        a->foot[s].yaw = a->stance.yaw + a->stance.foot[s][2];
    }
}

int rv_alive_init(RvAlive *a, const RvRig *rig, const RvAliveParams *params, uint64_t seed, PmxError *err) {
    const RvRigModel *rm;
    const PmxModel *pm;
    const RvSkel *sk;
    int i, s, k;
    memset(a, 0, sizeof *a);
    if (params)
        a->p = *params;
    else
        rv_alive_params_default(&a->p);
    a->seed = seed;
    a->model = rig->main_model;
    rm = &rig->models[a->model];
    pm = rm->model;
    sk = &rm->skel;
    for (i = 0; i < RV_AB_COUNT; i++) {
        int b;
        a->bone[i] = -1;
        for (b = 0; b < pm->bone_count; b++)
            if (strcmp(pm->bones[b].name, bone_names[i]) == 0) {
                a->bone[i] = b;
                break;
            }
        if (a->bone[i] < 0) {
            snprintf(err->message, sizeof err->message, "alive: the body has no bone \"%s\"", bone_names[i]);
            return -1;
        }
    }
    for (i = 0; i < RV_AM_COUNT; i++) {
        a->morph[i] = rv_skin_find_morph(&rm->skin, morph_names[i]);
        if (a->morph[i] < 0) a->missing++;
    }
    for (i = 0; i < RV_AB_COUNT; i++) {
        int b = pm->bones[a->bone[i]].parent;
        memcpy(a->rest[i], sk->rest[a->bone[i]], sizeof a->rest[i]);
        a->parent[i] = -1;
        while (b >= 0 && a->parent[i] < 0) {
            a->parent[i] = table_index(a, b);
            b = pm->bones[b].parent;
        }
    }
    /* the toe-EX bone hangs on the D-bone chain, which turns exactly with the leg chain it copies */
    a->parent[RV_AB_TOE_EX_L] = RV_AB_ANKLE_L;
    a->parent[RV_AB_TOE_EX_R] = RV_AB_ANKLE_R;
    for (i = 0; i < RV_AB_COUNT; i++) {
        if (a->parent[i] < 0)
            memcpy(a->rest_off[i], a->rest[i], sizeof a->rest_off[i]);
        else
            vsub(a->rest_off[i], a->rest[i], a->rest[a->parent[i]]);
        rv_q_identity(a->pose_q[i]);
    }
    for (s = 0; s < 2; s++) {
        double fwd[3] = {0.0, 0.0, -1.0}, xax[3] = {1.0, 0.0, 0.0}, d[3], lat[3], fd[3], tn[3];
        int leg = SIDE9(RV_AB_LEG_L, s), knee = SIDE9(RV_AB_KNEE_L, s), ank = SIDE9(RV_AB_ANKLE_L, s);
        int arm = SIDE9(RV_AB_ARM_L, s), elb = SIDE9(RV_AB_ELBOW_L, s), wr = SIDE9(RV_AB_WRIST_L, s);
        double m = s ? -1.0 : 1.0;
        vsub(d, a->rest[knee], a->rest[leg]);
        a->thigh_len[s] = vlen(d);
        memcpy(a->thigh_t0[s], d, sizeof d);
        vnorm(a->thigh_t0[s]);
        vperp(a->knee_h0[s], xax, a->thigh_t0[s]);
        vsub(d, a->rest[ank], a->rest[knee]);
        a->shin_len[s] = vlen(d);
        memcpy(a->shin_s0[s], d, sizeof d);
        vnorm(a->shin_s0[s]);
        vsub(d, a->rest[elb], a->rest[arm]);
        a->upper_len[s] = vlen(d);
        memcpy(a->arm_d0[s], d, sizeof d);
        vnorm(a->arm_d0[s]);
        vcross(a->elbow_h0[s], a->arm_d0[s], fwd);
        vnorm(a->elbow_h0[s]);
        vsub(d, a->rest[wr], a->rest[elb]);
        a->fore_len[s] = vlen(d);
        memcpy(a->fore_f0[s], d, sizeof d);
        vnorm(a->fore_f0[s]);
        for (k = 0; k < 3; k++) a->ax_wrist_twist[s][k] = pm->bones[a->bone[SIDE9(RV_AB_WRIST_TWIST_L, s)]].fixed_axis[k];
        vnorm(a->ax_wrist_twist[s]);
        /* hand: finger direction, palm normal (the side the fingers curl to), palm centre */
        vsub(fd, a->rest[FING(s, 6)], a->rest[wr]);
        vsub(lat, a->rest[FING(s, 12)], a->rest[FING(s, 3)]);
        memcpy(a->hand_d0[s], fd, sizeof fd);
        vnorm(a->hand_d0[s]);
        if (s == 0)
            vcross(a->palm_n0[s], fd, lat);
        else
            vcross(a->palm_n0[s], lat, fd);
        vperp(a->palm_n0[s], a->palm_n0[s], a->hand_d0[s]);
        for (k = 0; k < 3; k++) a->palm_rel[s][k] = 0.5 * fd[k] + 0.15 * a->palm_n0[s][k];
        {
            double nl[3];
            memcpy(nl, lat, sizeof nl);
            nl[0] = -nl[0];
            nl[1] = -nl[1];
            nl[2] = -nl[2];
            vcross(a->ax_spread[s], a->hand_d0[s], nl);
            vnorm(a->ax_spread[s]);
        }
        /* finger curl axes: each segment toward the palm normal (the thumb across the palm) */
        memcpy(tn, lat, sizeof tn);
        vnorm(tn);
        vmad(tn, a->palm_n0[s], tn, 1.0);
        vnorm(tn);
        for (k = 0; k < 15; k++) {
            int last = (k % 3) == 2, b0 = FING(s, k), b1 = last ? FING(s, k) : FING(s, k + 1), bp = last ? FING(s, k - 1) : b0;
            double seg[3];
            if (last)
                vsub(seg, a->rest[b0], a->rest[bp]);
            else
                vsub(seg, a->rest[b1], a->rest[b0]);
            vnorm(seg);
            vcross(a->ax_finger[s][k], seg, k < 3 ? tn : a->palm_n0[s]);
            vnorm(a->ax_finger[s][k]);
        }
        /* feet */
        vsub(a->ball_rel[s], a->rest[SIDE9(RV_AB_TOE_EX_L, s)], a->rest[ank]);
        {
            static const double corner[4][2] = {{0.25, 0.30}, {-0.25, 0.30}, {-0.48, -1.75}, {0.32, -1.75}}; /* (out, z) */
            for (k = 0; k < 4; k++) v3(a->sole[s][k], m * corner[k][0], -a->rest[ank][1], corner[k][1]);
        }
    }
    rv_shape_init(a, pm);
    /* layer 1 */
    rv_breath_init(&a->breath, &a->p, seed);
    rv_balance_init(&a->balance, &a->p, seed);
    rv_posture_init(&a->posture, &a->p, seed);
    rv_gaze_init(&a->gaze, &a->p, seed);
    rv_blink_init(&a->blink, &a->p, seed);
    rv_hand_init(&a->hand[0], &a->p, seed, 0);
    rv_hand_init(&a->hand[1], &a->p, seed, 1);
    rv_rng_seed(&a->face_rng, seed, RV_STREAM_FACE);
    rv_noise_init(&a->face_n[0], &a->face_rng, a->p.face_drift, 3.0, 2.0);
    rv_noise_init(&a->face_n[1], &a->face_rng, a->p.face_drift, 4.0, 2.0);
    rv_noise_init(&a->face_n[2], &a->face_rng, 0.5 * a->p.face_drift, 2.5, 2.0);
    rv_noise_init(&a->face_n[3], &a->face_rng, 0.02, 6.0, 1.5);
    rv_rng_seed(&a->body_rng, seed, RV_STREAM_BODY);
    rv_noise_init(&a->bounce_rate, &a->body_rng, 0.06, 10.0, 1.0);
    a->bounce_phase = rv_rng_uniform(&a->body_rng);
    /* stance */
    rv_alive_new_stance(a, a->stance.foot);
    plant_from_stance(a);
    /* layer 2 */
    rv_alive_act_init(a);
    a->blend = 1.0;
    a->eye_mid[0] = 0.0;
    a->eye_mid[1] = a->rest[RV_AB_EYE_L][1];
    a->eye_mid[2] = a->rest[RV_AB_EYE_L][2];
    fk(a);
    return 0;
}

void rv_alive_set_look(RvAlive *a, const double p[3]) {
    if (p) {
        memcpy(a->look, p, sizeof a->look);
        a->have_look = 1;
    } else {
        a->have_look = 0;
    }
}

/* ------------------------------------------------------------------ jumps */

static double centre_ballistic(const RvJump *j, double t) {
    return j->v_to * t - 0.5 * RV_ALIVE_GRAVITY * t * t;
}

int rv_alive_jump(RvAlive *a, const RvJumpReq *req) {
    RvJump *j = &a->jump;
    if (j->phase != RV_JUMP_NONE && j->phase != RV_JUMP_RECOVER) return -1;
    j->req = *req;
    j->phase = RV_JUMP_CROUCH;
    j->t = 0.0;
    j->y0 = j->cy;
    j->v0 = j->cvy;
    j->jumps++;
    return 0;
}

/* the centre height (offset from rest) this step, given the standing height the springs want */
static void jump_height(RvAlive *a, double y_stand, double dt) {
    RvJump *j = &a->jump;
    double prev = j->cy;
    j->t += dt;
    switch (j->phase) {
    case RV_JUMP_CROUCH: {
        double u = j->t / (j->req.t_crouch > 0.02 ? j->req.t_crouch : 0.02), yc = y_stand - j->req.crouch;
        j->cy = j->y0 + (yc - j->y0) * rv_minjerk(u);
        if (u >= 1.0) {
            double delta;
            j->phase = RV_JUMP_PUSH;
            j->t = 0.0;
            j->y0 = j->cy;
            j->v_to = sqrt(2.0 * RV_ALIVE_GRAVITY * (j->req.apex > 0.05 ? j->req.apex : 0.05));
            j->y_to = 0.12;
            delta = j->y_to - j->y0;
            j->t_push = j->req.t_push;
            if (j->v_to * j->t_push > 2.8 * delta) j->t_push = 2.8 * delta / j->v_to; /* no dip at the start */
            j->t_air_exp = 2.0 * j->v_to / RV_ALIVE_GRAVITY;
            j->yaw0 = a->body_yaw;
            j->yaw1 = a->stance.yaw + j->req.yaw;
            j->yaw_total = j->yaw1 - j->yaw0;
            j->yaw_t = 0.0;
            j->yaw_T = j->t_push + j->t_air_exp + (j->req.turn_tail > 0.0 ? j->req.turn_tail : 0.06);
            j->has_turn = fabs(j->yaw_total) > 0.01;
            j->yaw_active = j->has_turn;
        }
        break;
    }
    case RV_JUMP_PUSH: {
        double T = j->t_push, u = rv_clamp(j->t / T, 0.0, 1.0), u2 = u * u, u3 = u2 * u;
        /* cubic Hermite: from rest at the crouch to take-off height with the take-off speed */
        double h01 = -2.0 * u3 + 3.0 * u2, h11 = u3 - u2;
        j->cy = j->y0 + (j->y_to - j->y0) * h01 + j->v_to * T * h11;
        if (j->t >= T) {
            j->phase = RV_JUMP_AIR;
            j->t = 0.0;
            j->air_init = 1;
            j->cy = j->y_to;
        }
        break;
    }
    case RV_JUMP_AIR:
        j->cy = j->y_to + centre_ballistic(j, j->t); /* corrected after the pose so the centre of mass flies */
        break;
    case RV_JUMP_LAND: {
        double T = j->t_land, u = rv_clamp(j->t / T, 0.0, 1.0), u2 = u * u, u3 = u2 * u;
        double h00 = 2.0 * u3 - 3.0 * u2 + 1.0, h10 = u3 - 2.0 * u2 + u, h01 = -2.0 * u3 + 3.0 * u2;
        j->cy = h00 * j->y0 + h10 * j->v0 * T + h01 * j->y_abs;
        if (j->t >= T) {
            j->phase = RV_JUMP_RECOVER;
            j->t = 0.0;
            j->rec_off = j->y_abs - y_stand;
            j->rec_v = 0.0;
            j->landings++;
        }
        break;
    }
    case RV_JUMP_RECOVER: {
        RvSpring sp;
        sp.y = j->rec_off;
        sp.v = j->rec_v;
        rv_spring_step(&sp, 0.0, 11.0, 0.42, dt);
        j->rec_off = sp.y;
        j->rec_v = sp.v;
        j->cy = y_stand + j->rec_off;
        if ((fabs(j->rec_off) < 0.004 && fabs(j->rec_v) < 0.05) || j->t > 1.5) j->phase = RV_JUMP_NONE;
        break;
    }
    default:
        j->cy = y_stand;
        break;
    }
    j->cvy = (j->cy - prev) / dt;
    if (j->yaw_active && (j->phase == RV_JUMP_PUSH || j->phase == RV_JUMP_AIR || j->phase == RV_JUMP_LAND ||
                          j->phase == RV_JUMP_RECOVER))
        j->yaw_t += dt;
}

static double turn_profile(const RvJump *j, double u) {
    return j->req.turn_ease ? rv_smoothstep(u) : rv_minjerk(u);
}

static double jump_yaw(const RvJump *j) {
    return j->yaw0 + j->yaw_total * turn_profile(j, j->yaw_t / j->yaw_T);
}

/* ------------------------------------------------------------------ turns on the ground */

int rv_alive_turn(RvAlive *a, const RvTurnReq *req) {
    RvTurn *u = &a->turn;
    if (u->phase != RV_TURN_NONE || (a->jump.phase != RV_JUMP_NONE && a->jump.phase != RV_JUMP_RECOVER) || !a->foot[0].planted ||
        !a->foot[1].planted)
        return -1;
    u->req = *req;
    if (u->req.steps == 1) u->req.steps = 2;
    if (u->req.t_turn < 0.2) u->req.t_turn = 0.2;
    if (u->req.foot != 1) u->req.foot = 0;
    u->phase = u->req.t_wind > 0.0 ? RV_TURN_WIND : RV_TURN_TURN;
    u->t = 0.0;
    u->x = 0.0;
    u->swing = -1;
    u->step = -1;
    u->peak = 0.0;
    return 0;
}

/* the turn's progress at u (0..1): the speed eases in over the first quarter and out over the
   last and is even between, which keeps its peak at 4/3 of the mean (minimum jerk: 15/8) */
static double turn_x(double u) {
    const double e = 0.25, vm = 1.0 / (1.0 - e);
    u = rv_clamp(u, 0.0, 1.0);
    if (u > 0.5) return 1.0 - turn_x(1.0 - u);
    if (u < e) return vm * (0.5 * u - e / (2.0 * PI_D) * sin(PI_D * u / e));
    return vm * (0.5 * e + (u - e));
}

/* when the turn's progress reaches x */
static double turn_x_inv(double x) {
    double lo = 0.0, hi = 1.0;
    int i;
    for (i = 0; i < 40; i++) {
        double m = 0.5 * (lo + hi);
        if (turn_x(m) < x) lo = m;
        else hi = m;
    }
    return 0.5 * (lo + hi);
}

/* the standing foot's heel raise the turn wants now (deg) */
static double turn_rise(const RvAlive *a, int s) {
    const RvTurn *u = &a->turn;
    const RvTurnReq *q = &u->req;
    if (u->phase == RV_TURN_NONE) return 0.0;
    if (q->steps) return u->swing == 1 - s ? q->rise : 0.0;
    if (s != q->foot) return 0.0;
    if (u->phase == RV_TURN_WIND) return q->rise * rv_smoothstep(u->t / q->t_wind);
    if (u->phase == RV_TURN_SETTLE) return q->rise * (1.0 - rv_smoothstep(u->t / (q->t_settle > 0.05 ? q->t_settle : 0.05)));
    return q->rise;
}

/* a planted foot turned by d on the ball of the foot: about its toe joint as posed (the point the
   foot is measured by, a few hundredths off the ball target), so that the point stays put */
static void turn_foot_on_ball(RvAlive *a, int s, double d) {
    const double *toe = a->world_t[SIDE9(RV_AB_TOE_EX_L, s)];
    double o[3], ro[3];
    v3(o, a->foot[s].ball[0] - toe[0], 0.0, a->foot[s].ball[2] - toe[2]);
    rot_y(ro, o, d);
    a->foot[s].ball[0] = toe[0] + ro[0];
    a->foot[s].ball[2] = toe[2] + ro[2];
    a->foot[s].yaw += d;
}

static void turn_land(RvAlive *a) {
    RvTurn *u = &a->turn;
    int s = u->swing;
    double b[3];
    if (s < 0) return;
    if (!u->req.steps) {
        rot_y(b, u->sw_b1, a->stance.yaw);
        vadd(a->foot[s].ball, a->foot[u->req.foot].ball, b);
        a->foot[s].yaw = a->stance.yaw + u->sw_y1;
    } else {
        memcpy(a->foot[s].ball, u->sw_b1, sizeof u->sw_b1);
        a->foot[s].yaw = u->sw_y1;
    }
    a->foot[s].ball[1] = 0.0;
    a->foot[s].planted = 1;
    u->swing = -1;
}

/* The turn this step, before the heading is taken from the stance: its phases, the stance turned
   with her, the swings started and ended, the centre kept over a single standing foot. Returns
   the share of the weight on the left leg the turn wants, or -1 to leave it to balance. */
static double turn_step(RvAlive *a, double dt) {
    RvTurn *u = &a->turn;
    const RvTurnReq *q = &u->req;
    int sp = q->foot, k;
    double wt = -1.0;
    if (u->phase == RV_TURN_NONE) {
        for (k = 0; k < 2; k++) u->off[k] *= exp(-dt / 0.3);
        return -1.0;
    }
    u->t += dt;
    if (u->phase == RV_TURN_WIND && u->t >= q->t_wind) {
        u->phase = RV_TURN_TURN;
        u->t = 0.0;
    }
    if (u->phase == RV_TURN_TURN) {
        double x0 = u->x, d, rate;
        u->x = turn_x(u->t / q->t_turn);
        d = q->yaw * (u->x - x0);
        rate = fabs(d) / dt;
        if (rate > u->peak) u->peak = rate;
        /* the stance turns with her about the ball she stands on, which turns on the floor: the
           twirl's one foot; in steps, the foot standing while the other swings (between swings,
           the one that landed last, which stands next), so each foot stays where the stance has
           it and the last step closes the stance */
        {
            int pv = !q->steps ? sp : u->swing >= 0 ? 1 - u->swing : u->step >= 0 ? (q->foot + u->step) % 2 : 1 - q->foot;
            double o[3], ro[3];
            v3(o, a->stance.origin[0] - a->foot[pv].ball[0], 0.0, a->stance.origin[1] - a->foot[pv].ball[2]);
            rot_y(ro, o, d);
            a->stance.origin[0] = a->foot[pv].ball[0] + ro[0];
            a->stance.origin[1] = a->foot[pv].ball[2] + ro[2];
            turn_foot_on_ball(a, pv, d);
        }
        a->stance.yaw += d;
        /* swings */
        if (u->swing >= 0 && u->t >= u->sw_t0 + u->sw_T) turn_land(a);
        if (!q->steps) {
            int sf = 1 - sp;
            if (u->swing < 0 && u->step < 0 && u->t >= 0.06) { /* the free foot pushes off, then draws up */
                double b[3];
                vsub(b, a->foot[sf].ball, a->foot[sp].ball);
                b[1] = 0.0;
                rot_y(u->sw_b0, b, -a->stance.yaw);
                memcpy(u->sw_b1, u->sw_b0, sizeof u->sw_b0);
                u->sw_y0 = u->sw_y1 = a->foot[sf].yaw - a->stance.yaw;
                u->sw_t0 = u->t;
                u->sw_T = q->t_turn - u->t - 0.03;
                a->foot[sf].planted = 0;
                u->swing = sf;
                u->step = 0;
            }
            wt = sp == 0 ? 1.0 : 0.0;
        } else {
            /* step n lands when the turn is (n + 1) / steps through, so each foot carries her
               round the same angle and the steps bring her back to where she began */
            int n = u->step + 1;
            double gap = 0.05 * q->t_turn / q->steps, start = n == 0 ? gap : q->t_turn * turn_x_inv((double)n / q->steps) + gap;
            if (u->swing < 0 && n < q->steps && u->t >= start) {
                int s = (q->foot + n) % 2;
                double xe = (double)(n + 1) / q->steps, ye, f[3], fw[3], o[3], ro[3], og[2];
                u->sw_t0 = u->t;
                u->sw_T = q->t_turn * turn_x_inv(xe) - u->t;
                if (u->sw_T < 0.08) u->sw_T = 0.08;
                ye = a->stance.yaw + q->yaw * (xe - u->x);
                /* where the stance will be when the foot lands: turned on the other ball */
                v3(o, a->stance.origin[0] - a->foot[1 - s].ball[0], 0.0, a->stance.origin[1] - a->foot[1 - s].ball[2]);
                rot_y(ro, o, ye - a->stance.yaw);
                og[0] = a->foot[1 - s].ball[0] + ro[0];
                og[1] = a->foot[1 - s].ball[2] + ro[2];
                v3(f, a->stance.foot[s][0], 0.0, a->stance.foot[s][1]);
                rot_y(fw, f, ye);
                v3(u->sw_b1, og[0] + fw[0], 0.0, og[1] + fw[2]);
                u->sw_y1 = ye + a->stance.foot[s][2];
                memcpy(u->sw_b0, a->foot[s].ball, sizeof u->sw_b0);
                u->sw_y0 = a->foot[s].yaw;
                a->foot[s].planted = 0;
                u->swing = s;
                u->step = n;
            }
            wt = u->swing < 0 ? 0.5 : (u->swing == 1 ? 1.0 : 0.0);
        }
        if (u->t >= q->t_turn) {
            turn_land(a);
            u->x = 1.0;
            u->phase = RV_TURN_SETTLE;
            u->t = 0.0;
        }
    } else if (u->phase == RV_TURN_WIND) {
        wt = q->steps ? (q->foot == 0 ? 0.35 : 0.65) : (sp == 0 ? 1.0 : 0.0);
    } else if (u->phase == RV_TURN_SETTLE && u->t >= q->t_settle) {
        u->phase = RV_TURN_NONE;
        u->turns++;
    }
    /* standing on one foot: the centre of mass over its ball (held in stance axes, so it turns
       with her instead of lagging) */
    if (!q->steps && (u->phase == RV_TURN_WIND || u->phase == RV_TURN_TURN)) {
        double e[3], es[3];
        v3(e, a->foot[sp].ball[0] - a->com[0], 0.0, a->foot[sp].ball[2] - a->com[2]);
        rot_y(es, e, -a->stance.yaw);
        u->off[0] = rv_clamp(u->off[0] + 7.0 * dt * es[0], -1.5, 1.5);
        u->off[1] = rv_clamp(u->off[1] + 7.0 * dt * es[2], -1.5, 1.5);
    } else {
        for (k = 0; k < 2; k++) u->off[k] *= exp(-dt / 0.3);
    }
    return wt;
}

/* the swinging foot's ankle and orientation this step */
static void turn_swing_ankle(RvAlive *a, double ankle[3], double rf[9]) {
    RvTurn *u = &a->turn;
    int s = u->swing;
    double v = rv_clamp((u->t - u->sw_t0) / u->sw_T, 0.0, 1.0), su = rv_smoothstep(v), ball[3], yaw, pitch, br[3];
    if (!u->req.steps) {
        /* drawn up behind the standing calf, toes pointed, and down again into the stance */
        double up = rv_smoothstep(v / 0.22) * rv_smoothstep((1.0 - v) / 0.3), rel[3], b[3];
        vlerp(rel, u->sw_b0, u->sw_b1, su);
        rel[0] -= 0.55 * u->sw_b0[0] * up;
        rel[1] += u->req.lift * up;
        rel[2] += 0.5 * u->req.lift * up;
        rot_y(b, rel, a->stance.yaw);
        vadd(ball, a->foot[u->req.foot].ball, b);
        yaw = a->stance.yaw + u->sw_y0 + (u->sw_y1 - u->sw_y0) * su;
        pitch = -55.0 * up;
    } else {
        double up = sin(PI_D * v);
        vlerp(ball, u->sw_b0, u->sw_b1, su);
        ball[1] += u->req.lift * up;
        yaw = u->sw_y0 + (u->sw_y1 - u->sw_y0) * su;
        pitch = -18.0 * up;
    }
    m_yxz(rf, yaw, pitch, 0.0);
    mvec(br, rf, a->ball_rel[s]);
    vsub(ankle, ball, br);
    a->foot[s].yaw = yaw;
    a->foot[s].pitch = pitch;
    a->foot[s].heel = -pitch;
    memcpy(a->foot[s].ankle, ankle, sizeof a->foot[s].ankle);
}

/* ------------------------------------------------------------------ limbs */

/* the planted foot's ankle for a heel raise, and the raise the leg needs to reach it */
static void foot_ankle(const RvAlive *a, int s, double heel, double ankle[3], double rf[9]) {
    double br[3];
    m_yxz(rf, a->foot[s].yaw, -heel, 0.0);
    mvec(br, rf, a->ball_rel[s]);
    vsub(ankle, a->foot[s].ball, br);
}

static double plant_foot(RvAlive *a, int s, double heel_min, double heel_max) {
    RvFoot *f = &a->foot[s];
    const double *hip = a->world_t[SIDE9(RV_AB_LEG_L, s)];
    double lmax = (a->thigh_len[s] + a->shin_len[s]) * 0.996, ankle[3], rf[9], d[3], lo = heel_min, hi = heel_max, need;
    int it;
    foot_ankle(a, s, heel_min, ankle, rf);
    vsub(d, ankle, hip);
    if (vlen(d) > lmax) {
        foot_ankle(a, s, heel_max, ankle, rf);
        vsub(d, ankle, hip);
        if (vlen(d) > lmax) {
            lo = heel_max;
        } else {
            for (it = 0; it < 24; it++) {
                double mid = 0.5 * (lo + hi);
                foot_ankle(a, s, mid, ankle, rf);
                vsub(d, ankle, hip);
                if (vlen(d) > lmax)
                    lo = mid;
                else
                    hi = mid;
            }
            lo = hi;
        }
    }
    f->heel = lo;
    f->pitch = -lo;
    foot_ankle(a, s, lo, f->ankle, rf);
    vsub(d, f->ankle, hip);
    need = vlen(d) - lmax;
    return need > 0.0 ? need : 0.0;
}

static void leg_ik(RvAlive *a, int s, const double ankle[3], const double rf[9], double knee_in) {
    int il = SIDE9(RV_AB_LEG_L, s), ik = SIDE9(RV_AB_KNEE_L, s), ia = SIDE9(RV_AB_ANKLE_L, s), ic = SIDE9(RV_AB_CANCEL_L, s);
    const double *hip = a->world_t[il];
    double lt = a->thigh_len[s], ls = a->shin_len[s], w[3], dd, dc, ca, sa, pole[3], pp[3], u[3], kpos[3], h1[3], f0[9], f1[9];
    double rth[9], rloc[9], sh[3], lsd[3], s0p[3], lsp[3], cr[3], beta, rk[9], rsh[9], fl[9], ey, ex, ez, fwd[3] = {0.0, 0.0, -1.0};
    vsub(w, ankle, hip);
    dd = vnorm(w);
    dc = rv_clamp(dd, fabs(lt - ls) + 1e-3, (lt + ls) * 0.9995);
    ca = rv_clamp((lt * lt + dc * dc - ls * ls) / (2.0 * lt * dc), -1.0, 1.0);
    sa = sqrt(1.0 - ca * ca);
    /* the knee points along the foot, turned in */
    mvec(pole, rf, fwd);
    pole[1] = 0.0;
    vnorm(pole);
    rot_y(pole, pole, (s ? -1.0 : 1.0) * knee_in);
    vmad(pp, pole, w, -vdot(pole, w));
    if (vnorm(pp) < 1e-6) v3(pp, 0.0, 0.0, -1.0);
    v3(u, ca * w[0] + sa * pp[0], ca * w[1] + sa * pp[1], ca * w[2] + sa * pp[2]);
    vmad(kpos, hip, u, lt);
    vcross(h1, w, pp);
    vnorm(h1);
    m_frame(f0, a->thigh_t0[s], a->knee_h0[s]);
    m_frame(f1, u, h1);
    m_between(rth, f1, f0);
    mtmul(rloc, a->world_r[ic], rth);
    q_of(a->pose_q[il], rloc);
    /* knee: a hinge about its rest axis */
    vmad(sh, hip, w, dc);
    vsub(sh, sh, kpos);
    vnorm(sh);
    mtvec(lsd, rth, sh);
    vperp(s0p, a->shin_s0[s], a->knee_h0[s]);
    vperp(lsp, lsd, a->knee_h0[s]);
    vcross(cr, s0p, lsp);
    beta = atan2(vdot(cr, a->knee_h0[s]), vdot(s0p, lsp));
    beta = rv_clamp(beta, -155.0 * D2R, 0.0);
    m_axis(rk, a->knee_h0[s], beta);
    q_of(a->pose_q[ik], rk);
    /* ankle: whatever turns the shin's frame into the foot's, within the joint's range */
    mmul(rsh, rth, rk);
    mtmul(fl, rsh, rf);
    yxz_of(fl, &ey, &ex, &ez);
    /* (dorsiflexion up to 45: a weight-bearing deep knee bend, as in a landing) */
    m_yxz(fl, rv_clamp(ey, -35.0, 35.0), rv_clamp(ex, -60.0, 45.0), rv_clamp(ez, -25.0, 25.0));
    q_of(a->pose_q[ia], fl);
}

/* desired hand orientation from finger direction and palm normal */
static void hand_rot(const RvAlive *a, int s, const double fdir[3], const double palm[3], double r[9]) {
    double f0[9], f1[9];
    m_frame(f0, a->hand_d0[s], a->palm_n0[s]);
    m_frame(f1, fdir, palm);
    m_between(r, f1, f0);
}

static void arm_ik(RvAlive *a, int s, const double wrist[3], const double pole_in[3], const double rhand[9]) {
    int iarm = SIDE9(RV_AB_ARM_L, s), isc = SIDE9(RV_AB_SHOULDER_C_L, s), itw = SIDE9(RV_AB_ARM_TWIST_L, s);
    int iel = SIDE9(RV_AB_ELBOW_L, s), iwt = SIDE9(RV_AB_WRIST_TWIST_L, s), iwr = SIDE9(RV_AB_WRIST_L, s);
    const double *sh = a->world_t[iarm];
    double lu = a->upper_len[s], lf = a->fore_len[s], w[3], dd, dc, ca, sa, pp[3], x1[3], epos[3], h1[3], f0[9], f1[9], rup[9];
    double rloc[9], fo[3], lfd[3], f0p[3], lfp[3], cr[3], beta, rel[9], rfo[9], qq[9], q4[4], tq[4], tc[4], sq[4], tau, ang;
    vsub(w, wrist, sh);
    dd = vnorm(w);
    /* reach: the elbow folds at most 148 deg, so the wrist comes no nearer the shoulder than a
       triangle with a 32 deg elbow allows, and the arm is never pulled quite straight. Near either
       end the triangle's angles change without bound as the distance changes (a target passing by
       the shoulder threw the upper arm 70 deg in one step), so the distance is limited softly. */
    dc = rv_soft_clamp(dd, sqrt(lu * lu + lf * lf - 2.0 * lu * lf * cos(32.0 * D2R)), 0.995 * (lu + lf), 0.06 * (lu + lf));
    ca = rv_clamp((lu * lu + dc * dc - lf * lf) / (2.0 * lu * dc), -1.0, 1.0);
    sa = sqrt(1.0 - ca * ca);
    {
        /* the elbow's side of the shoulder-wrist line: toward the pole, but turning about that line
           at a bounded rate, and the slower the more nearly the pole lies along it (there the side
           the pole gives flips over, and threw the upper arm 90 deg in one step) */
        const double *chest = a->world_r[RV_AB_UPPER2];
        double m, prev[3], c2[3], th, lim, rot[9];
        vmad(pp, pole_in, w, -vdot(pole_in, w));
        m = vnorm(pp);
        if (m < 1e-6) {
            double dn[3] = {0.0, -1.0, 0.0};
            vmad(pp, dn, w, -vdot(dn, w));
            if (vnorm(pp) < 1e-6) v3(pp, 0.0, 0.0, 1.0);
        }
        if (a->started) {
            mvec(prev, chest, a->elbow_pp[s]);
            vmad(prev, prev, w, -vdot(prev, w));
            if (vnorm(prev) > 1e-6) {
                vcross(c2, prev, pp);
                th = atan2(vdot(c2, w), vdot(prev, pp));
                lim = 900.0 * D2R * RV_ALIVE_DT * rv_smoothstep(rv_clamp(m / 0.4, 0.0, 1.0));
                m_axis(rot, w, rv_clamp(th, -lim, lim));
                mvec(pp, rot, prev);
                vnorm(pp);
            }
        }
        mtvec(a->elbow_pp[s], chest, pp);
    }
    v3(x1, ca * w[0] + sa * pp[0], ca * w[1] + sa * pp[1], ca * w[2] + sa * pp[2]);
    vmad(epos, sh, x1, lu);
    vcross(h1, pp, w);
    vnorm(h1);
    m_frame(f0, a->arm_d0[s], a->elbow_h0[s]);
    m_frame(f1, x1, h1);
    m_between(rup, f1, f0);
    mtmul(rloc, a->world_r[isc], rup);
    q_of(a->pose_q[iarm], rloc);
    rv_q_identity(a->pose_q[itw]);
    /* elbow: a hinge about its rest axis */
    vmad(fo, sh, w, dc);
    vsub(fo, fo, epos);
    vnorm(fo);
    mtvec(lfd, rup, fo);
    vperp(f0p, a->fore_f0[s], a->elbow_h0[s]);
    vperp(lfp, lfd, a->elbow_h0[s]);
    vcross(cr, f0p, lfp);
    beta = atan2(vdot(cr, a->elbow_h0[s]), vdot(f0p, lfp));
    beta = rv_clamp(beta, 0.0, 150.0 * D2R);
    m_axis(rel, a->elbow_h0[s], beta);
    q_of(a->pose_q[iel], rel);
    /* the hand: forearm twist about the twist bone's axis, the rest at the wrist */
    mmul(rfo, rup, rel);
    mtmul(qq, rfo, rhand);
    q_of(q4, qq);
    /* the twist the hand asks for, followed continuously (not wrapped at +-180) so a hand turning
       past the limit stays at the limit; only well past it (220) does it count as the other way
       round, and then the forearm rolls over through its range at a hand's speed, never in a jump */
    tau = rv_q_twist_angle(q4, a->ax_wrist_twist[s]);
    while (tau - a->twist_u[s] > PI_D) tau -= 2.0 * PI_D;
    while (tau - a->twist_u[s] < -PI_D) tau += 2.0 * PI_D;
    if (fabs(tau) > 220.0 * D2R) tau -= (tau > 0.0 ? 2.0 : -2.0) * PI_D;
    a->twist_u[s] = tau;
    tau = rv_clamp(tau, -100.0 * D2R, 100.0 * D2R);
    if (a->started) {
        double lim = 1100.0 * D2R * RV_ALIVE_DT;
        tau = a->twist_a[s] + rv_clamp(tau - a->twist_a[s], -lim, lim);
    }
    a->twist_a[s] = tau;
    rv_q_from_axis_angle(tq, a->ax_wrist_twist[s], tau);
    rv_q_conj(tc, tq);
    rv_q_mul(sq, tc, q4);
    if (sq[3] < 0.0) {
        sq[0] = -sq[0], sq[1] = -sq[1], sq[2] = -sq[2], sq[3] = -sq[3];
    }
    ang = 2.0 * acos(rv_clamp(sq[3], -1.0, 1.0));
    if (ang > 80.0 * D2R) rv_q_pow(sq, sq, 80.0 * D2R / ang);
    memcpy(a->pose_q[iwt], tq, sizeof tq);
    memcpy(a->pose_q[iwr], sq, sizeof sq);
}

/* finger shapes: curl of each joint (thumb, index, middle, ring, little; base to tip) and spread */
static const double finger_shape[RV_FING_COUNT][5][4] = {
    /* relaxed */ {{8, 10, 10, 0}, {12, 18, 10, 2}, {16, 24, 14, 0}, {20, 28, 16, -2}, {24, 32, 18, -4}},
    /* soft */ {{4, 6, 6, 0}, {5, 10, 6, 3}, {8, 12, 8, 0}, {11, 15, 10, -3}, {14, 18, 12, -5}},
    /* open */ {{0, 0, 0, 0}, {0, 2, 2, 6}, {0, 2, 2, 0}, {2, 2, 2, -6}, {3, 3, 3, -10}},
    /* fist */ {{25, 35, 40, 0}, {80, 95, 55, 0}, {85, 100, 55, 0}, {85, 100, 55, 0}, {85, 100, 55, 0}},
    /* peace */ {{25, 35, 40, 0}, {0, 4, 4, 9}, {0, 4, 4, -9}, {85, 100, 55, 0}, {85, 100, 55, 0}},
    /* point */ {{25, 35, 40, 0}, {0, 4, 4, 2}, {85, 100, 55, 0}, {85, 100, 55, 0}, {85, 100, 55, 0}},
    /* cup: soft fingers, the thumb laid alongside the index (a hand on a cheek or over the other) */
    {{-22, 2, 6, 0}, {5, 10, 6, 2}, {8, 12, 8, 0}, {11, 15, 10, -2}, {14, 18, 12, -4}},
    /* flat: fingers straight and closed, the thumb drawn back alongside them (palm to palm) */ {{-30, 0, 0, 0}, {0, 2, 2, 1}, {0, 2, 2, 0}, {0, 2, 2, -1}, {0, 2, 2, -2}},
    /* tuck: relaxed fingers, the thumb laid alongside the index (fingertips on her cheek: a hanging thumb
       would go into her collar when her head bows) */
    {{-22, 2, 6, 0}, {12, 18, 10, 2}, {16, 24, 14, 0}, {20, 28, 16, -2}, {24, 32, 18, -4}},
    /* lay: soft fingers, the thumb folded in under the palm (a hand laid on her chest: an open thumb
       reached into the dip below it) */
    {{15, 30, 30, 0}, {5, 10, 6, 2}, {8, 12, 8, 0}, {11, 15, 10, -2}, {14, 18, 12, -4}},
};

static void fingers_step(RvAlive *a, int s, int shape, double extra_curl, double dt) {
    int f, j;
    if (shape < 0 || shape >= RV_FING_COUNT) shape = RV_FING_RELAXED;
    for (f = 0; f < 5; f++)
        for (j = 0; j < 3; j++) {
            int k = 3 * f + j;
            double target = finger_shape[shape][f][j] + (f > 0 ? extra_curl : 0.0), acc, r1[9], r2[9], r3[9];
            acc = 400.0 * (target - a->finger_s[s][k]) - 2.0 * 0.85 * 20.0 * a->finger_v[s][k];
            a->finger_v[s][k] += acc * dt;
            a->finger_s[s][k] += a->finger_v[s][k] * dt;
            m_axis(r1, a->ax_finger[s][k], a->finger_s[s][k] * D2R);
            if (j == 0 && f > 0) {
                m_axis(r2, a->ax_spread[s], finger_shape[shape][f][3] * D2R);
                mmul(r3, r2, r1);
                q_of(a->pose_q[FING(s, k)], r3);
            } else {
                q_of(a->pose_q[FING(s, k)], r1);
            }
        }
}

/* move everything under the centre bone by d (the world transforms and the centre's own offset) */
static void shift_body(RvAlive *a, const double d[3]) {
    int i;
    for (i = 0; i < RV_AB_COUNT; i++)
        if (i != RV_AB_ROOT && i != RV_AB_LEG_IK_PARENT_L && i != RV_AB_LEG_IK_L && i != RV_AB_TOE_IK_L && i != RV_AB_LEG_IK_PARENT_R &&
            i != RV_AB_LEG_IK_R && i != RV_AB_TOE_IK_R)
            vadd(a->world_t[i], a->world_t[i], d);
    vadd(a->pose_t[RV_AB_CENTER], a->pose_t[RV_AB_CENTER], d);
}

/* quaternion follower: angular spring toward the target */
static void qspring(double q[4], double w[3], const double qt[4], double omega, double zeta, double dt) {
    double qc[4], qe[4], v[3], n, ang, acc[3], dq[4], qn[4];
    int i;
    rv_q_conj(qc, q);
    rv_q_mul(qe, qt, qc);
    if (qe[3] < 0.0)
        for (i = 0; i < 4; i++) qe[i] = -qe[i];
    v3(v, qe[0], qe[1], qe[2]);
    n = vnorm(v);
    ang = n > 1e-12 ? 2.0 * atan2(n, qe[3]) : 0.0;
    for (i = 0; i < 3; i++) {
        acc[i] = omega * omega * v[i] * ang - 2.0 * zeta * omega * w[i];
        w[i] += acc[i] * dt;
    }
    n = vlen(w);
    if (n * dt > 1e-12) {
        double ax[3];
        v3(ax, w[0] / n, w[1] / n, w[2] / n);
        rv_q_from_axis_angle(dq, ax, n * dt);
        rv_q_mul(qn, dq, q);
        rv_q_normalize(q, qn);
    }
}

/* direction follower: a unit vector turning toward the target along the great circle, a damped
   spring on the angle between them; w is its angular velocity */
/* whether the wrist swinging round the shoulder (chest axes: shoulder shc, reach r) from direction
   u0 to u1 on the great circle would pass through her body */
static int swing_blocked(const RvAlive *a, int s, const double shc[3], const double u0[3], const double u1[3], double r, const double ct[3],
                         const double cr[9]) {
    double c = rv_clamp(vdot(u0, u1), -1.0, 1.0), th = acos(c), sn = sin(th), f, u[3], pc[3], pw[3], push[3];
    int k;
    if (th < 25.0 * D2R || sn < 1e-3) return 0;
    for (f = 0.25; f < 0.8; f += 0.25) {
        double w0 = sin((1.0 - f) * th) / sn, w1 = sin(f * th) / sn;
        for (k = 0; k < 3; k++) u[k] = w0 * u0[k] + w1 * u1[k];
        vmad(pc, shc, u, r);
        mvec(pw, cr, pc);
        vadd(pw, pw, ct);
        if (rv_shape_push_of(a, s, pw, 0.35, push, RV_SHAPE_BODY) > 0.0) return 1;
    }
    return 0;
}

static void dir_spring(double u[3], double w[3], const double ut[3], double omega, double zeta, double dt) {
    double cr[3], e[3] = {0.0, 0.0, 0.0}, s, c, n, rot[9], nu[3];
    int i;
    vcross(cr, u, ut);
    s = vlen(cr);
    c = vdot(u, ut);
    if (s > 1e-9) {
        double ang = atan2(s, c);
        for (i = 0; i < 3; i++) e[i] = cr[i] * ang / s;
    } else if (c < 0.0) { /* exactly opposite: any way round */
        double up[3] = {0.0, 1.0, 0.0};
        vperp(e, up, u);
        if (vnorm(e) < 1e-6) v3(e, 1.0, 0.0, 0.0);
        for (i = 0; i < 3; i++) e[i] *= PI_D;
    }
    for (i = 0; i < 3; i++) w[i] += (omega * omega * e[i] - 2.0 * zeta * omega * w[i]) * dt;
    vmad(w, w, u, -vdot(w, u)); /* a turn about the direction itself moves nothing */
    n = vlen(w);
    if (n * dt > 1e-12) {
        double ax[3];
        v3(ax, w[0] / n, w[1] / n, w[2] / n);
        m_axis(rot, ax, n * dt);
        mvec(nu, rot, u);
        memcpy(u, nu, sizeof nu);
        vnorm(u);
    }
}

/* ------------------------------------------------------------------ the step */

static void anchor_xf(const RvAlive *a, int anchor, const double p_rest[3], double out[3], const double v_rest[3], double vout[3],
                      int n_dirs) {
    int b = anchor == RV_ANCHOR_HEAD ? RV_AB_HEAD : anchor == RV_ANCHOR_CHEST ? RV_AB_UPPER2 : RV_AB_LOWER, i;
    double d[3];
    vsub(d, p_rest, a->rest[b]);
    mvec(out, a->world_r[b], d);
    vadd(out, out, a->world_t[b]);
    for (i = 0; i < n_dirs; i++) mvec(vout + 3 * i, a->world_r[b], v_rest + 3 * i);
}

/* ---- the hands kept out of her */

#define TOUCH_R RV_SHAPE_PALM_R
#define TOUCH_SINK 0.03  /* how far into her shape a resting hand settles (the shape is a little fuller than she is) */

#define KO_STEP_MAX 0.2          /* the most the wrist is moved in one step (units) */
#define KO_TURN_MAX (12.0 * D2R) /* and the elbow turned */

/* After the arms are posed: a ball of the hand inside her moves the wrist out; a ball of the
   forearm turns the elbow about the shoulder-wrist line, away from her, so the hand stays; the
   upper arm inside her turns the elbow and moves the hand as well. A few rounds; the arm's IK
   state is put back before each re-solve so a step is solved once. A step moves the wrist and
   turns the elbow by a bounded amount: what is left is done over the next steps (the result is
   fed back into the hand's state), so a hand deep in her eases out instead of jumping. The first
   step, which places the hands where they start, is not bounded. */
static void keep_hands_out(RvAlive *a, double wr[2][3], double pole[2][3], double rh[2][9], double pp[2][3], double tw[2][2]) {
    int it, s, k;
    double wr0[2][3], turned[2] = {0.0, 0.0}, step_max = a->started ? KO_STEP_MAX : 1e9, turn_max = a->started ? KO_TURN_MAX : PI_D;
    if (!a->shape.ok) return;
    memcpy(wr0, wr, sizeof wr0);
    for (it = 0; it < 8; it++) {
        int moved = 0;
        for (s = 0; s < 2; s++) {
            double p[RV_SHAPE_BALLS][3], rad[RV_SHAPE_BALLS], lev[RV_SHAPE_BALLS], push[3], hb = 0.0, fbst = 0.0, hpush[3] = {0.0, 0.0, 0.0}, fpush[3] = {0.0, 0.0, 0.0}, flev = 0.0;
            int n = rv_shape_arm_balls(a, s, p, rad, lev), fi = -1, act = 0;
            {
                /* the upper arm's middle: what it needs, the elbow needs twice over (u = 0 below) */
                double um[3], d;
                vlerp(um, a->world_t[SIDE9(RV_AB_ARM_L, s)], a->world_t[SIDE9(RV_AB_ELBOW_L, s)], 0.5);
                d = rv_shape_push(a, s, um, 0.9 * a->shape.r_upper[s], push);
                if (d > 0.0) {
                    fbst = 2.0 * d;
                    vmad(fpush, fpush, push, 2.0);
                    flev = 0.0;
                    fi = 0;
                }
            }
            /* the hand, point by point over its glove: into her body it may settle by TOUCH_SINK
               (her shape is a little fuller than she is) */
            hb = rv_shape_glove_push(a, s, TOUCH_SINK, hpush);
            for (k = 0; k < n; k++) {
                double d;
                if (lev[k] < 0.0) continue;
                d = rv_shape_push(a, s, p[k], lev[k] == 0.0 ? a->shape.r_fore[s][0] : rad[k], push);
                if (d > fbst) {
                    fbst = d;
                    memcpy(fpush, push, sizeof push);
                    flev = lev[k];
                    fi = k;
                }
            }
            if (hb > 0.005) {
                vadd(wr[s], wr[s], hpush);
                act = 1;
            }
            if (fbst > 0.003 && fi >= 0) {
                /* a ball part way along the forearm (u from the elbow) moves with the elbow and the
                   wrist in proportion: the least move of the two that carries it out. The wrist
                   takes its share directly; the elbow's share turns the elbow about the
                   shoulder-wrist line. */
                const double *sh = a->world_t[SIDE9(RV_AB_ARM_L, s)], *el = a->world_t[SIDE9(RV_AB_ELBOW_L, s)];
                double w[3], c[3], ed[3], re, tg[3], phi, rot[9], np[3], u = flev, den = u * u + (1.0 - u) * (1.0 - u);
                vmad(wr[s], wr[s], fpush, fi == 0 ? 0.5 : u / den);
                vsub(w, wr[s], sh);
                vnorm(w);
                vsub(ed, el, sh);
                vmad(c, ed, w, -vdot(ed, w));
                re = vnorm(c);
                if (re > 0.05) {
                    vcross(tg, w, c);
                    phi = vdot(fpush, tg) * (1.0 - u) / den / re;
                    phi = rv_clamp(phi, -turn_max - turned[s], turn_max - turned[s]);
                    turned[s] += phi;
                    m_axis(rot, w, phi);
                    mvec(np, rot, c);
                    memcpy(pole[s], np, sizeof np);
                }
                act = 1;
            }
            if (act) {
                double dw[3], dl;
                vsub(dw, wr[s], wr0[s]);
                dl = vlen(dw);
                if (dl > step_max) vmad(wr[s], wr0[s], dw, step_max / dl);
                memcpy(a->hand_tgt[s], wr[s], sizeof(double) * 3);
                memcpy(a->elbow_pp[s], pp[s], sizeof(double) * 3);
                a->twist_u[s] = tw[s][0];
                a->twist_a[s] = tw[s][1];
                arm_ik(a, s, wr[s], pole[s], rh[s]);
                moved = 1;
            }
        }
        if (!moved) break;
        fk(a);
    }
}

/* What keeping the hands out did, fed back into the hand's own state: the wrist's direction and
   reach from the shoulder become where the arm now holds it (within its reach), its velocity
   loses the part that carried it into her, and the elbow's swing stays. The next step then starts outside her and the hand slides
   along her instead of going on through and being pushed out of whichever side is nearer. */
static void hands_feed_back(RvAlive *a, const double before[2][3], const double after[2][3], const double pole_after[2][3]) {
    const double *cr = a->world_r[RV_AB_UPPER2], *ct = a->world_t[RV_AB_UPPER2];
    int s, k;
    for (s = 0; s < 2; s++) {
        double dw[3], dn[3], wc[3], shc[3], tmp[3], d[3], v[3], wu[3], r, vn, plc[3];
        vsub(dw, after[s], before[s]);
        if (vlen(dw) < 1e-4) continue;
        mtvec(dn, cr, dw);
        vnorm(dn);
        vsub(tmp, a->world_t[SIDE9(RV_AB_ARM_L, s)], ct);
        mtvec(shc, cr, tmp);
        vsub(tmp, a->world_t[SIDE9(RV_AB_WRIST_L, s)], ct);
        mtvec(wc, cr, tmp);
        vsub(d, wc, shc);
        r = vnorm(d);
        if (r < 1e-3) continue;
        if (r > a->upper_len[s] + a->fore_len[s]) r = a->upper_len[s] + a->fore_len[s];
        /* the velocity the state had, less its part into her */
        vcross(wu, a->wrist_w[s], a->wrist_u[s]);
        v3(v, wu[0] * a->wrist_r[s], wu[1] * a->wrist_r[s], wu[2] * a->wrist_r[s]);
        vmad(v, v, a->wrist_u[s], a->wrist_rv[s]);
        vn = vdot(v, dn);
        if (vn < 0.0) vmad(v, v, dn, -vn);
        memcpy(a->wrist_u[s], d, sizeof d);
        a->wrist_r[s] = r;
        a->wrist_rv[s] = vdot(v, d);
        vmad(v, v, d, -a->wrist_rv[s]);
        vcross(a->wrist_w[s], d, v);
        for (k = 0; k < 3; k++) a->wrist_w[s][k] /= r;
        mtvec(plc, cr, pole_after[s]);
        if (vnorm(plc) > 1e-6) memcpy(a->pole_s[s], plc, sizeof plc);
    }
}

static void support_points(const RvAlive *a, double *pts, int *n) {
    int s, k;
    *n = 0;
    for (s = 0; s < 2; s++) {
        const double *at = a->world_t[SIDE9(RV_AB_ANKLE_L, s)], *ar = a->world_r[SIDE9(RV_AB_ANKLE_L, s)];
        double c[6][3], p[3];
        if (!a->foot[s].planted) continue;
        memcpy(c, a->sole[s], sizeof(double) * 12);
        /* the ball line, used when the heel is up */
        v3(c[4], a->sole[s][2][0], a->ball_rel[s][1], a->ball_rel[s][2]);
        v3(c[5], a->sole[s][3][0], a->ball_rel[s][1], a->ball_rel[s][2]);
        for (k = 0; k < 6; k++) {
            mvec(p, ar, c[k]);
            vadd(p, p, at);
            if (p[1] < 0.15) {
                pts[2 * *n] = p[0];
                pts[2 * *n + 1] = p[2];
                (*n)++;
            }
        }
    }
}

void rv_alive_step(RvAlive *a) {
    const RvAliveParams *p = &a->p;
    RvCtl *c = &a->ctl;
    RvJump *j = &a->jump;
    double dt = RV_ALIVE_DT, t0 = pmx_fs_seconds(), wt, u_w, lat_shift, drop, y_stand, cen[3], off[3], tmp[3], r[9];
    double om, ze, psi, need, bounce_y, sway, chest_roll, head_y, head_p, head_r, look_h[3] = {0.0, 0.0, 0.0}, eye_new[3], fix[3], gd[3];
    double ex_t[RV_AM_COUNT], closed;
    double ik_wrist[2][3], ik_pole[2][3], ik_rh[2][9], ik_pp[2][3], ik_tw[2][2];
    int s, k, standing;
    RvAliveParams pg;
    a->t = (double)a->step * dt; /* step k computes the state at k dt */
    a->step++;

    /* ---- layer 1 */
    if (!a->still) {
        rv_breath_step(&a->breath, p, dt);
        rv_balance_step(&a->balance, p, a->t, dt);
        rv_posture_step(&a->posture, p, a->t, dt);
        rv_hand_step(&a->hand[0], p, a->t, dt);
        rv_hand_step(&a->hand[1], p, a->t, dt);
        for (k = 0; k < 4; k++) rv_noise_step(&a->face_n[k], &a->face_rng, dt);
        rv_noise_step(&a->bounce_rate, &a->body_rng, dt);
    }
    /* ---- layer 2 */
    if (!a->still) rv_alive_act_step(a, dt);
    else if (!a->started) rv_alive_act_step(a, dt);
    if (a->still) {
        c->bounce = 0.0;
        c->expr = RV_EX_SOFT;
    }

    /* ---- followers */
    om = c->body_omega > 0.0 ? c->body_omega : p->body_omega_idle;
    ze = c->body_zeta > 0.0 ? c->body_zeta : p->body_zeta_idle;
    if (!a->started) {
        for (k = 0; k < 3; k++) {
            rv_spring_set(&a->pel[k], c->pel[k]);
            rv_spring_set(&a->pel_rot[k], c->pel_rot[k]);
            rv_spring_set(&a->lean[k], c->lean[k]);
            rv_spring_set(&a->head_off[k], c->head[k]);
        }
        for (s = 0; s < 2; s++) {
            rv_spring_set(&a->shoulder[s], c->shoulder[s]);
            rv_spring_set(&a->knee_in[s], c->knee_in[s]);
            rv_spring_set(&a->heel[s], c->heel[s]);
        }
        rv_spring_set(&a->yaw_off, c->yaw);
        rv_spring_set(&a->bounce_amt, c->bounce);
        rv_spring_set(&a->weight, rv_move_pos(&a->balance.weight));
        j->cy = c->pel[1];
        a->body_yaw = a->stance.yaw;
    }
    for (k = 0; k < 3; k++) {
        spring1(&a->pel[k], c->pel[k], om, ze, dt);
        spring1(&a->pel_rot[k], c->pel_rot[k], om, ze, dt);
        spring1(&a->lean[k], c->lean[k], 0.85 * om, ze, dt); /* the chest follows the hips */
        spring1(&a->head_off[k], c->head[k], p->head_omega, p->head_zeta, dt);
    }
    for (s = 0; s < 2; s++) {
        spring1(&a->shoulder[s], c->shoulder[s], om, ze, dt);
        spring1(&a->knee_in[s], c->knee_in[s], 8.0, 0.9, dt);
        spring1(&a->heel[s], c->heel[s], 10.0, 0.8, dt);
    }
    spring1(&a->yaw_off, c->yaw, om, ze, dt);
    spring1(&a->bounce_amt, c->bounce, 3.0, 1.0, dt);
    wt = c->weight >= 0.0 ? c->weight : rv_move_pos(&a->balance.weight);
    if (j->phase != RV_JUMP_NONE) wt = 0.5;
    {
        double tw = turn_step(a, dt);
        if (tw >= 0.0) wt = tw;
    }
    spring1(&a->weight, wt, 6.0, 0.9, dt);
    u_w = rv_clamp((a->weight.y - 0.5) / (p->shift_load - 0.5), -1.0, 1.0); /* + weight on the left */

    /* ---- centre and pelvis */
    a->bounce_phase += dt * p->bounce_bpm / 60.0 * exp(a->bounce_rate.y);
    if (a->bounce_phase > 1000.0) a->bounce_phase -= 1000.0;
    {
        double sp = sin(PI_D * a->bounce_phase), amt = rv_clamp(a->bounce_amt.y, 0.0, 1.2);
        bounce_y = p->bounce_amp * amt * (fabs(sp) - 0.64);
        sway = p->sway_deg * amt * sp;
    }
    lat_shift = p->shift_lateral * u_w;
    drop = p->shift_drop * fabs(u_w);
    y_stand = a->pel[1].y + bounce_y - drop;
    jump_height(a, y_stand, dt);
    standing = j->phase == RV_JUMP_NONE || j->phase == RV_JUMP_CROUCH || j->phase == RV_JUMP_PUSH ||
               j->phase == RV_JUMP_LAND || j->phase == RV_JUMP_RECOVER;
    if (j->yaw_active) {
        psi = jump_yaw(j);
        if (j->yaw_t >= j->yaw_T) {
            j->yaw_active = 0;
            psi = j->yaw1;
            rv_spring_set(&a->yaw_off, psi - a->stance.yaw);
        }
    } else {
        psi = a->stance.yaw + a->yaw_off.y;
    }
    a->body_yaw = psi;
    v3(off, a->pel[0].y + lat_shift + a->balance.sway_x.y + a->turn.off[0], 0.0, a->pel[2].y + a->balance.sway_z.y + a->turn.off[1]);
    rot_y(tmp, off, a->stance.yaw);
    if (j->phase == RV_JUMP_AIR && !j->air_init) {
        /* flight: horizontal centre from last step (the centre of mass rule moves it below) */
        cen[0] = a->world_t[RV_AB_CENTER][0];
        cen[2] = a->world_t[RV_AB_CENTER][2];
    } else {
        cen[0] = a->stance.origin[0] + tmp[0] + a->bal[0];
        cen[2] = a->stance.origin[1] + tmp[2] + a->bal[1];
    }
    cen[1] = a->rest[RV_AB_CENTER][1] + j->cy;
    vsub(a->pose_t[RV_AB_CENTER], cen, a->rest[RV_AB_CENTER]);
    m_yxz(r, psi, 0.0, 0.0);
    q_of(a->pose_q[RV_AB_CENTER], r);
    /* pelvis: the loaded hip up, the free hip forward, the bounce's rock */
    m_yxz(r, a->pel_rot[0].y - p->shift_yaw_deg * u_w, a->pel_rot[1].y, a->pel_rot[2].y + p->shift_roll_deg * u_w + sway);
    q_of(a->pose_q[RV_AB_LOWER], r);
    /* spine: lean shared out, the chest tilting against the pelvis, breathing */
    {
        double pr = p->shift_roll_deg * u_w + sway, br = a->still ? 0.0 : a->breath.value;
        double ly = a->lean[0].y, lp = a->lean[1].y + (a->still ? 0.0 : a->posture.spine_n.y), lr = a->lean[2].y;
        chest_roll = p->counter_roll * pr + lr;
        m_yxz(r, 0.4 * ly, 0.4 * lp, 0.5 * pr + 0.4 * lr);
        q_of(a->pose_q[RV_AB_UPPER], r);
        m_yxz(r, 0.3 * ly, 0.3 * lp + p->breath_upper1_deg * br, 0.3 * lr);
        q_of(a->pose_q[RV_AB_UPPER1], r);
        m_yxz(r, 0.3 * ly, 0.3 * lp + p->breath_chest_deg * br, p->counter_roll * pr - 0.5 * pr + 0.3 * lr);
        q_of(a->pose_q[RV_AB_UPPER2], r);
        for (s = 0; s < 2; s++) {
            double raise = a->shoulder[s].y + p->breath_shoulder_deg * br + (a->still ? 0.0 : rv_move_pos(&a->posture.shoulder[s]));
            m_yxz(r, 0.0, 0.0, (s ? -1.0 : 1.0) * raise);
            q_of(a->pose_q[SIDE9(RV_AB_SHOULDER_L, s)], r);
        }
    }
    fk(a);

    /* ---- legs */
    a->sig.reach_guard = 0.0;
    if (standing) {
        double hmax = j->phase == RV_JUMP_PUSH ? 45.0 : 32.0, nl, nr, heel_auto[2];
        int sw = a->turn.phase == RV_TURN_TURN ? a->turn.swing : -1;
        for (s = 0; s < 2; s++) {
            double free_u = s == 0 ? -u_w : u_w, rise = turn_rise(a, s); /* > 0: this leg is the free one */
            heel_auto[s] = a->heel[s].y + 9.0 * rv_clamp(free_u, 0.0, 1.0) * (j->phase == RV_JUMP_NONE && a->turn.phase == RV_TURN_NONE ? 1.0 : 0.0);
            if (heel_auto[s] < rise) heel_auto[s] = rise;
            a->foot[s].knee_in = a->knee_in[s].y + 6.0 * rv_clamp(free_u, 0.0, 1.0);
        }
        if (sw >= 0 && hmax < a->turn.req.rise + 10.0) hmax = a->turn.req.rise + 10.0;
        nl = sw == 0 ? 0.0 : plant_foot(a, 0, heel_auto[0], hmax);
        nr = sw == 1 ? 0.0 : plant_foot(a, 1, heel_auto[1], hmax);
        need = nl > nr ? nl : nr;
        if (need > 0.0) { /* the legs cannot reach: lower the centre */
            a->pose_t[RV_AB_CENTER][1] -= need * 1.05;
            a->sig.reach_guard = need * 1.05;
            fk(a);
            if (sw != 0) plant_foot(a, 0, heel_auto[0], hmax);
            if (sw != 1) plant_foot(a, 1, heel_auto[1], hmax);
        }
        for (s = 0; s < 2; s++) {
            double rf[9];
            if (s == sw) { /* a foot in the air in a turn on the ground */
                double ankle[3];
                turn_swing_ankle(a, ankle, rf);
                leg_ik(a, s, ankle, rf, a->foot[s].knee_in);
                rv_q_identity(a->pose_q[SIDE9(RV_AB_TOE_EX_L, s)]);
                continue;
            }
            m_yxz(rf, a->foot[s].yaw, a->foot[s].pitch, 0.0);
            leg_ik(a, s, a->foot[s].ankle, rf, a->foot[s].knee_in);
            m_yxz(r, 0.0, a->foot[s].heel, 0.0); /* toes stay on the floor */
            q_of(a->pose_q[SIDE9(RV_AB_TOE_EX_L, s)], r);
        }
    } else { /* flight: the feet ride with the centre, tucking and pointing */
        double ua = rv_clamp(j->t / j->t_air_exp, 0.0, 1.0), su = rv_smoothstep(ua), bump = sin(PI_D * ua);
        bump *= bump;
        if (j->air_init) {
            double cw[3];
            memcpy(cw, a->world_t[RV_AB_CENTER], sizeof cw);
            for (s = 0; s < 2; s++) {
                double rel[3], st[3], fo[3], rfo[9], brr[3], endyaw = j->yaw1;
                vsub(rel, a->foot[s].ankle, cw);
                rot_y(j->rel0[s], rel, -psi);
                j->fyaw0[s] = wrap180(a->foot[s].yaw - psi);
                j->pitch0[s] = a->foot[s].pitch;
                /* where it lands: the (new) stance about the centre, in the heading at landing */
                if (j->req.new_stance && s == 0) rv_alive_new_stance(a, a->stance.foot);
                v3(st, a->stance.foot[s][0], 0.0, a->stance.foot[s][1]);
                v3(fo, a->pel[0].y, 0.0, a->pel[2].y);
                vsub(st, st, fo);
                m_yxz(rfo, a->stance.foot[s][2], j->pitch0[s], 0.0);
                mvec(brr, rfo, a->ball_rel[s]);
                vsub(st, st, brr);
                st[1] = j->rel0[s][1];
                /* the heading at the expected landing differs from the final one by the rest of the turn */
                {
                    double ul = (j->t_push + j->t_air_exp) / j->yaw_T, land_yaw;
                    land_yaw = j->yaw_active ? j->yaw0 + j->yaw_total * turn_profile(j, ul) : psi;
                    rot_y(j->rel1[s], st, endyaw - land_yaw);
                    if (!j->yaw_active) rot_y(j->rel1[s], st, a->stance.yaw - psi);
                    j->fyaw1[s] = a->stance.foot[s][2] + wrap180((j->yaw_active ? endyaw : a->stance.yaw) - land_yaw);
                }
                a->foot[s].planted = 0;
            }
        }
        for (s = 0; s < 2; s++) {
            double rel[3], w[3], rf[9], tuck = (j->req.kick >> s) & 1 ? 1.0 : 0.25;
            vlerp(rel, j->rel0[s], j->rel1[s], su);
            rel[1] += j->req.tuck_up * tuck * bump;
            rel[2] += j->req.tuck_back * tuck * bump;
            rot_y(w, rel, psi);
            vadd(a->foot[s].ankle, a->world_t[RV_AB_CENTER], w);
            a->foot[s].yaw = psi + j->fyaw0[s] + (j->fyaw1[s] - j->fyaw0[s]) * su;
            a->foot[s].pitch = j->pitch0[s] - j->req.point_deg * bump;
            a->foot[s].heel = -a->foot[s].pitch;
            m_yxz(rf, a->foot[s].yaw, a->foot[s].pitch, 0.0);
            leg_ik(a, s, a->foot[s].ankle, rf, a->knee_in[s].y + 4.0);
            rv_q_identity(a->pose_q[SIDE9(RV_AB_TOE_EX_L, s)]);
        }
    }
    fk(a);

    /* ---- gaze, head, eyes */
    {
        double d[3], dl[3], vy, vp, dist;
        pg = *p;
        pg.viewer_reach_deg = c->reach > 0.0 ? c->reach : p->viewer_reach_deg;
        if (pg.viewer_reach_deg > 150.0) pg.head_yaw_max_deg = 78.0;
        { /* the head turns on top of the chest: a twisted torso (looking back) adds its twist */
            double cy, cx, cz;
            yxz_of(a->world_r[RV_AB_UPPER2], &cy, &cx, &cz);
            pg.head_yaw_max_deg += fabs(wrap180(cy - psi));
        }
        if (c->gaze_lock && a->gaze.next_glance < a->t + 0.8) a->gaze.next_glance = a->t + 0.8;
        if (a->have_look) {
            vsub(d, a->look, a->eye_mid);
            rot_y(dl, d, -psi);
            dist = vnorm(dl);
            rv_gaze_angles(dl, &vy, &vp);
            rv_gaze_dir(vy + c->gaze_off[0], vp + c->gaze_off[1], dl);
            vmad(look_h, a->eye_mid, dl, dist);
        }
        if (!a->still) {
            rv_gaze_step(&a->gaze, &pg, a->t, dt, a->have_look ? look_h : NULL, a->eye_mid);
            rv_blink_step(&a->blink, p, a->t, dt, &a->gaze, &a->breath);
        }
    }
    head_y = spring1(&a->head_yaw, a->gaze.head_yaw, p->head_omega, p->head_zeta, dt);
    head_p = spring1(&a->head_pitch, a->gaze.head_pitch, p->head_omega, p->head_zeta, dt);
    head_r = 0.0;
    {
        double yv = (head_y - a->prev_head_yaw) / dt, hy, hp, hr, ly, lx, lz, sh = p->neck_share, nk[9], hd[9], loc[9], bob;
        a->prev_head_yaw = head_y;
        bob = 1.5 * rv_clamp(a->bounce_amt.y, 0.0, 1.2) * (fabs(sin(PI_D * a->bounce_phase)) - 0.64);
        hy = head_y + a->head_off[0].y;
        hp = head_p + a->head_off[1].y - p->head_arc_dip * fabs(yv) + bob + (a->still ? 0.0 : a->posture.chin_n.y);
        hr = head_r + a->head_off[2].y + (1.0 - p->head_righting) * chest_roll + (a->still ? 0.0 : a->posture.tilt_n.y);
        m_yxz(r, psi + hy, hp, hr);
        mtmul(loc, a->world_r[RV_AB_UPPER2], r);
        yxz_of(loc, &ly, &lx, &lz);
        ly = rv_clamp(ly, -80.0, 80.0);
        lx = rv_clamp(lx, -40.0, 45.0);
        lz = rv_clamp(lz, -40.0, 40.0);
        m_yxz(nk, sh * ly, sh * lx, sh * lz);
        m_yxz(loc, ly, lx, lz);
        mtmul(hd, nk, loc);
        q_of(a->pose_q[RV_AB_NECK], nk);
        q_of(a->pose_q[RV_AB_HEAD], hd);
        a->sig.head_target_deg[0] = hy;
        a->sig.head_target_deg[1] = hp;
    }
    fk(a);
    rot_y(gd, a->gaze.dir, psi);
    vmad(fix, a->eye_mid, gd, a->gaze.dist);
    for (s = 0; s < 2; s++) {
        int ie = s ? RV_AB_EYE_R : RV_AB_EYE_L;
        double d[3], l[3], ey, ep;
        vsub(d, fix, a->world_t[ie]);
        mtvec(l, a->world_r[RV_AB_HEAD], d);
        ey = atan2(-l[0], -l[2]) * R2D;
        ep = atan2(l[1], sqrt(l[0] * l[0] + l[2] * l[2])) * R2D;
        ey = rv_clamp(p->eye_gain * ey, -p->eye_yaw_max_deg, p->eye_yaw_max_deg);
        ep = rv_clamp(p->eye_gain * ep, -p->eye_pitch_down_deg, p->eye_pitch_up_deg);
        m_yxz(r, ey, ep, 0.0);
        q_of(a->pose_q[ie], r);
        a->sig.eye_yaw_deg[s] = ey;
        a->sig.eye_pitch_deg[s] = ep;
    }
    fk(a);
    vlerp(eye_new, a->world_t[RV_AB_EYE_L], a->world_t[RV_AB_EYE_R], 0.5);
    memcpy(a->eye_mid, eye_new, sizeof eye_new);
    memcpy(a->sig.fix, fix, sizeof fix);
    memcpy(a->sig.gaze_dir, gd, sizeof gd);

    /* ---- arms and hands */
    for (s = 0; s < 2; s++) {
        const RvArmCtl *ac = &c->arm[s];
        double pw[3], dirs[9], dw[9], pc[3], fc[3], pcn[3], plc[3], rd[9], qd[4], rh[9], rhw[9], polew[3], wrist[3], pr[3];
        double wtc[3], shc[3], ut[3], rt, wc[3];
        int via;
        double hom = c->hand_omega[s] > 0.0 ? c->hand_omega[s] : p->hand_omega_idle;
        double hze = c->hand_zeta[s] > 0.0 ? c->hand_zeta[s] : p->hand_zeta_idle;
        const double *cr = a->world_r[RV_AB_UPPER2], *ct = a->world_t[RV_AB_UPPER2];
        memcpy(dirs, ac->fdir, sizeof(double) * 3);
        memcpy(dirs + 3, ac->palm, sizeof(double) * 3);
        memcpy(dirs + 6, ac->pole, sizeof(double) * 3);
        {
            double pos[3];
            memcpy(pos, ac->pos, sizeof pos);
            if (!a->still) { /* a little life in the hand (hands holding each other share the left's) */
                int hs = ac->joined && c->arm[1 - s].joined ? 0 : s;
                pos[0] += (s ? -1.0 : 1.0) * 0.012 * a->hand[hs].out_down;
                pos[1] += 0.012 * a->hand[hs].out_fwd;
                pos[2] -= 0.01 * a->hand[hs].out_elbow;
            }
            anchor_xf(a, ac->anchor, pos, pw, dirs, dw, 3);
        }
        if (ac->contact != RV_TOUCH_NONE && a->shape.ok && p->hands_keep_out) {
            /* a resting hand: slide the palm (or the back of the hand) along its normal until it
               touches her, coming from wherever the pose put it */
            double n[3], tt, q[3], c0[3], push[3];
            memcpy(n, dw + 3, sizeof n);
            vnorm(n);
            /* a ball inside the hand whose surface is the palm's skin (or the back's: the hand is
               about twice the palm's half thickness through, so one ball serves both) */
            vmad(c0, pw, n, RV_SHAPE_PALM_OFF - RV_SHAPE_PALM_PT);
            if (ac->contact == RV_TOUCH_BACK) {
                n[0] = -n[0];
                n[1] = -n[1];
                n[2] = -n[2];
            }
            /* a hand settles a little into her (her shape is a touch fuller than she is), onto
               the other hand only just */
            int body_in = rv_shape_push_of(a, s, c0, TOUCH_R, push, RV_SHAPE_BODY) > 0.0;
            if (body_in || rv_shape_push_of(a, s, c0, TOUCH_R, push, RV_SHAPE_ARM) > 0.0) { /* inside: back out along the normal */
                for (tt = 0.02; tt <= 1.2; tt += 0.02) {
                    vmad(q, c0, n, -tt);
                    if (rv_shape_push(a, s, q, TOUCH_R, push) <= 0.0) break;
                }
                vmad(pw, pw, n, -tt + (body_in ? TOUCH_SINK : 0.0));
            } else {
                double tb = rv_shape_ray(a, s, c0, n, TOUCH_R, 1.2, RV_SHAPE_BODY), ta = rv_shape_ray(a, s, c0, n, TOUCH_R, 1.2, RV_SHAPE_ARM);
                if (ta > 0.0 && (tb <= 0.0 || ta < tb))
                    vmad(pw, pw, n, ta);
                else if (tb > 0.0)
                    vmad(pw, pw, n, tb + TOUCH_SINK);
            }
        }
        /* into chest axes, follow there, and back */
        vsub(tmp, pw, ct);
        mtvec(pc, cr, tmp);
        mtvec(fc, cr, dw);
        mtvec(pcn, cr, dw + 3);
        mtvec(plc, cr, dw + 6);
        hand_rot(a, s, fc, pcn, rd);
        q_of(qd, rd);
        /* the wrist the pose asks for, as a direction and a distance from the shoulder (chest axes).
           The wrist follows in those terms, so a hand moving between two places swings round the
           shoulder as an arm does, instead of on a straight line that can pass through the shoulder. */
        mvec(pr, rd, a->palm_rel[s]);
        vsub(wtc, pc, pr);
        vsub(tmp, a->world_t[SIDE9(RV_AB_ARM_L, s)], ct);
        mtvec(shc, cr, tmp);
        vsub(ut, wtc, shc);
        rt = vnorm(ut);
        if (!a->started) {
            memcpy(a->wrist_u[s], ut, sizeof ut);
            memset(a->wrist_w[s], 0, sizeof a->wrist_w[s]);
            a->wrist_r[s] = rt;
            a->wrist_rv[s] = 0.0;
            memcpy(a->hand_q[s], qd, sizeof qd);
            memset(a->hand_w[s], 0, sizeof a->hand_w[s]);
            memcpy(a->pole_s[s], plc, sizeof plc);
            vnorm(a->pole_s[s]);
        }
        {
            /* a swing that would take the hand through her (behind the back to in front, say) goes
               round by her side instead: down and out first, the arm long, then on to the place.
               One that would raise the arm up behind her head or past it at the side, through the
               hair hanging there (from behind the back to overhead), goes forward and up instead
               (by her side first if forward would cross her). */
            double side[3] = {s ? -0.55 : 0.55, -0.835, 0.0}, front[3] = {s ? -0.55 : 0.55, 0.1, -0.83}, mid[3];
            const double *goal = ut;
            via = 0;
            if (p->hands_keep_out && a->started) {
                vadd(mid, a->wrist_u[s], ut);
                vnorm(mid);
                if (vdot(a->wrist_u[s], ut) < cos(40.0 * D2R) && ((mid[1] > 0.2 && mid[2] > 0.15) || (ut[1] > 0.5 && a->wrist_u[s][2] > 0.1)) &&
                    vdot(a->wrist_u[s], front) < cos(20.0 * D2R))
                    goal = front, via = 2;
                if (vdot(a->wrist_u[s], side) < cos(20.0 * D2R) && swing_blocked(a, s, shc, a->wrist_u[s], goal, a->wrist_r[s], ct, cr))
                    goal = side, via = 1;
            }
            dir_spring(a->wrist_u[s], a->wrist_w[s], goal, hom, hze, dt);
        }
        {
            /* on the way between two places the elbow stays bent and the hand comes in near the
               body, the more the farther it still has to swing; the reach never overshoots */
            double cang = rv_clamp(vdot(a->wrist_u[s], ut), -1.0, 1.0), sw = rv_smoothstep(rv_clamp((acos(cang) - 20.0 * D2R) / (50.0 * D2R), 0.0, 1.0));
            double rmin = 0.42 * (a->upper_len[s] + a->fore_len[s]), rz = p->hands_keep_out && hze < 0.9 ? 0.9 : hze;
            double rc = rt - (p->hands_keep_out ? sw * 0.2 * (a->upper_len[s] + a->fore_len[s]) : 0.0);
            if (rc < rmin) rc = rt < rmin ? rt : rmin;
            if (via == 1 && rc < 0.92 * (a->upper_len[s] + a->fore_len[s])) rc = 0.92 * (a->upper_len[s] + a->fore_len[s]);
            a->wrist_rv[s] += (hom * hom * (rc - a->wrist_r[s]) - 2.0 * rz * hom * a->wrist_rv[s]) * dt;
        }
        a->wrist_r[s] += a->wrist_rv[s] * dt;
        if (qd[0] * a->hand_q[s][0] + qd[1] * a->hand_q[s][1] + qd[2] * a->hand_q[s][2] + qd[3] * a->hand_q[s][3] < 0.0)
            for (k = 0; k < 4; k++) qd[k] = -qd[k];
        qspring(a->hand_q[s], a->hand_w[s], qd, hom, hze < 0.7 ? 0.7 : hze, dt);
        vnorm(plc);
        vlerp(a->pole_s[s], a->pole_s[s], plc, 1.0 - exp(-dt * hom));
        vnorm(a->pole_s[s]);
        vmad(wc, shc, a->wrist_u[s], a->wrist_r[s]);
        mvec(wrist, cr, wc);
        vadd(wrist, wrist, ct);
        m_of(rh, a->hand_q[s]);
        mmul(rhw, cr, rh);
        mvec(polew, cr, a->pole_s[s]);
        memcpy(ik_wrist[s], wrist, sizeof wrist);
        memcpy(ik_pole[s], polew, sizeof polew);
        memcpy(ik_rh[s], rhw, sizeof rhw);
        memcpy(ik_pp[s], a->elbow_pp[s], sizeof ik_pp[s]);
        ik_tw[s][0] = a->twist_u[s];
        ik_tw[s][1] = a->twist_a[s];
        arm_ik(a, s, wrist, polew, rhw);
        fingers_step(a, s, ac->fingers, a->still ? 0.0 : 0.5 * a->hand[s].out_curl, dt);
        memcpy(a->hand_tgt[s], wrist, sizeof wrist);
    }
    fk(a);
    if (p->hands_keep_out) {
        double before[2][3];
        memcpy(before, ik_wrist, sizeof before);
        keep_hands_out(a, ik_wrist, ik_pole, ik_rh, ik_pp, ik_tw);
        hands_feed_back(a, (const double(*)[3])before, (const double(*)[3])ik_wrist, (const double(*)[3])ik_pole);
    }
    for (s = 0; s < 2; s++) a->sig.hand_err[s] = rv_d3_dist(a->world_t[SIDE9(RV_AB_WRIST_L, s)], a->hand_tgt[s]);

    /* ---- centre of mass: ballistic in flight, over the feet when standing */
    rv_alive_com(a, (const double(*)[9])a->world_r, (const double(*)[3])a->world_t, a->com);
    if (j->phase == RV_JUMP_AIR) {
        double target[3], delta[3], minb = 1e30, ball[2][3];
        if (j->air_init) {
            memcpy(j->com0, a->com, sizeof j->com0);
            j->air_init = 0;
        }
        v3(target, j->com0[0], j->com0[1] + centre_ballistic(j, j->t), j->com0[2]);
        vsub(delta, target, a->com);
        shift_body(a, delta);
        for (s = 0; s < 2; s++) vadd(a->foot[s].ankle, a->foot[s].ankle, delta);
        vadd(a->com, a->com, delta);
        j->cy += delta[1];
        for (s = 0; s < 2; s++) {
            mvec(ball[s], a->world_r[SIDE9(RV_AB_ANKLE_L, s)], a->ball_rel[s]);
            vadd(ball[s], ball[s], a->world_t[SIDE9(RV_AB_ANKLE_L, s)]);
            if (ball[s][1] < minb) minb = ball[s][1];
        }
        if ((j->t > 0.5 * j->t_air_exp && minb <= 0.0) || j->t > 2.0 * j->t_air_exp + 0.3) {
            /* touch-down: plant both feet where they are, the legs take the centre's speed */
            double cvy = j->v_to - RV_ALIVE_GRAVITY * j->t;
            for (s = 0; s < 2; s++) {
                a->foot[s].planted = 1;
                v3(a->foot[s].ball, ball[s][0], 0.0, ball[s][2]);
            }
            j->phase = RV_JUMP_LAND;
            j->t = 0.0;
            j->y0 = j->cy;
            j->v0 = cvy < -0.5 ? cvy : -0.5;
            j->y_abs = a->pel[1].y - j->req.absorb;
            j->t_land = rv_clamp(2.2 * fabs(j->y_abs - j->y0) / fabs(j->v0), 0.08, 0.35);
            /* the new stance: heading, and the origin from where the feet came down */
            if (j->has_turn) {
                a->stance.yaw = j->yaw1;
                if (!j->yaw_active) rv_spring_set(&a->yaw_off, a->body_yaw - a->stance.yaw);
            }
            {
                double o[2] = {0.0, 0.0};
                for (s = 0; s < 2; s++) {
                    double so[3], sw[3];
                    v3(so, a->stance.foot[s][0], 0.0, a->stance.foot[s][1]);
                    rot_y(sw, so, a->stance.yaw);
                    o[0] += 0.5 * (a->foot[s].ball[0] - sw[0]);
                    o[1] += 0.5 * (a->foot[s].ball[2] - sw[2]);
                }
                a->stance.origin[0] = o[0];
                a->stance.origin[1] = o[1];
            }
            a->bal[0] = a->world_t[RV_AB_CENTER][0] - a->stance.origin[0];
            a->bal[1] = a->world_t[RV_AB_CENTER][2] - a->stance.origin[1];
            {
                double so[3], sw[3];
                v3(so, a->pel[0].y + lat_shift + a->balance.sway_x.y, 0.0, a->pel[2].y + a->balance.sway_z.y);
                rot_y(sw, so, a->stance.yaw);
                a->bal[0] -= sw[0];
                a->bal[1] -= sw[2];
            }
            {
                /* a leg that cannot reach its spot even on the toes: the body comes down that much
                   at once (it is falling faster than that anyway), so the foot lands where it is */
                double short_by = 0.0, down[3];
                for (s = 0; s < 2; s++) {
                    double n2 = plant_foot(a, s, 0.0, 45.0);
                    if (n2 > short_by) short_by = n2;
                }
                if (short_by > 0.0) {
                    v3(down, 0.0, -short_by, 0.0);
                    shift_body(a, down);
                    j->cy -= short_by;
                    j->y0 -= short_by;
                }
            }
            for (s = 0; s < 2; s++) {
                double rf[9];
                plant_foot(a, s, 0.0, 45.0);
                m_yxz(rf, a->foot[s].yaw, a->foot[s].pitch, 0.0);
                leg_ik(a, s, a->foot[s].ankle, rf, a->knee_in[s].y);
            }
            fk(a);
            rv_alive_com(a, (const double(*)[9])a->world_r, (const double(*)[3])a->world_t, a->com);
        }
    } else if (a->foot[0].planted && a->foot[1].planted) {
        double pts[24], hull[24], dist, margin = 0.12;
        int n, nh;
        support_points(a, pts, &n);
        nh = rv_alive_hull(pts, n, hull);
        dist = rv_alive_hull_dist(hull, nh, a->com[0], a->com[2]);
        if (nh >= 3 && dist < margin) {
            /* push the centre toward the middle of the support until the margin is back */
            double cx = 0.0, cz = 0.0, dx, dz, len;
            for (k = 0; k < nh; k++) {
                cx += hull[2 * k] / nh;
                cz += hull[2 * k + 1] / nh;
            }
            dx = cx - a->com[0];
            dz = cz - a->com[2];
            len = sqrt(dx * dx + dz * dz);
            if (len > 1e-9) {
                double gain = (margin - dist) / 0.85 * dt / 0.06;
                a->bal[0] += gain * dx / len;
                a->bal[1] += gain * dz / len;
            }
        } else if (j->phase == RV_JUMP_NONE) {
            a->bal[0] *= exp(-dt / 1.5);
            a->bal[1] *= exp(-dt / 1.5);
        }
    }
    memcpy(a->com_prev, a->com, sizeof a->com_prev);

    /* ---- face */
    rv_alive_expr_targets(c->expr, c->expr_amt, ex_t);
    if (!a->still) {
        ex_t[RV_AM_CORNER_UP] += a->face_n[0].y;
        ex_t[RV_AM_BROW_SMILE] += a->face_n[1].y;
        ex_t[RV_AM_A] += rv_clamp(a->face_n[2].y, 0.0, 0.08);
    }
    for (k = 0; k < RV_AM_COUNT; k++) {
        double om2 = p->expr_omega, acc;
        if (!a->started) {
            a->expr_w[k] = ex_t[k];
            a->expr_v[k] = 0.0;
        }
        acc = om2 * om2 * (ex_t[k] - a->expr_w[k]) - 2.0 * om2 * a->expr_v[k];
        a->expr_v[k] += acc * dt;
        a->expr_w[k] += a->expr_v[k] * dt;
        a->morph_w[k] = rv_clamp(a->expr_w[k], 0.0, 1.0);
    }
    closed = a->morph_w[RV_AM_SMILE_EYES];
    if (a->morph_w[RV_AM_WINK2_L] > closed) closed = a->morph_w[RV_AM_WINK2_L];
    if (a->morph_w[RV_AM_WINK2_R] > closed) closed = a->morph_w[RV_AM_WINK2_R];
    {
        double pitch = 0.5 * (a->sig.eye_pitch_deg[0] + a->sig.eye_pitch_deg[1]);
        double lid = (pitch < 0.0 ? -p->lid_follow_down * pitch : -p->lid_follow_up * pitch) + (a->still ? 0.0 : a->face_n[3].y);
        a->morph_w[RV_AM_BLINK] = rv_clamp(a->morph_w[RV_AM_BLINK] + (a->blink.value + lid) * (1.0 - closed), 0.0, 1.0);
    }

    /* ---- normalise headings after a full turn */
    if (j->phase == RV_JUMP_NONE && a->turn.phase == RV_TURN_NONE && fabs(a->stance.yaw) > 180.0) {
        double sh = a->stance.yaw > 0.0 ? -360.0 : 360.0;
        a->stance.yaw += sh;
        for (s = 0; s < 2; s++) a->foot[s].yaw += sh;
        a->body_yaw += sh;
    }

    /* ---- signals */
    a->sig.breath = a->breath.value;
    a->sig.breath_phase = a->breath.phase;
    a->sig.sigh = a->breath.sigh;
    a->sig.weight = a->weight.y;
    a->sig.blink = a->blink.value;
    a->sig.gaze_mode = a->gaze.mode;
    a->sig.saccade = a->gaze.sacc;
    memcpy(a->sig.look, a->look, sizeof a->look);
    a->sig.action = a->act.id;
    a->sig.phase = a->act.phase;
    a->sig.jump_phase = j->phase;
    a->sig.air = !a->foot[0].planted && !a->foot[1].planted;
    for (s = 0; s < 2; s++) a->sig.planted[s] = a->foot[s].planted;
    a->sig.expr = c->expr;
    a->sig.body_yaw = a->body_yaw;
    memcpy(a->sig.centre, a->world_t[RV_AB_CENTER], sizeof a->sig.centre);
    memcpy(a->sig.com, a->com, sizeof a->sig.com);
    a->started = 1;
    a->step_s += pmx_fs_seconds() - t0;
    a->steps_timed++;
}

/* ------------------------------------------------------------------ driving the rig */

void rv_alive_advance_to(RvAlive *a, double t) {
    long long target = (long long)floor(t / RV_ALIVE_DT + 1e-6);
    while (a->step <= target) rv_alive_step(a); /* the last state computed is at (step - 1) dt */
}

void rv_alive_apply(const RvAlive *a, RvRig *rig) {
    static const int driven[] = {RV_AB_CENTER, RV_AB_LOWER, RV_AB_UPPER, RV_AB_UPPER1, RV_AB_UPPER2, RV_AB_NECK, RV_AB_HEAD,
                                 RV_AB_EYE_L, RV_AB_EYE_R};
    RvRigModel *rm = &rig->models[a->model];
    double q[4], t[3], b = rv_clamp(a->blend, 0.0, 1.0);
    int i, s, k, list[RV_AB_COUNT], n = 0;
    for (i = 0; i < (int)(sizeof driven / sizeof driven[0]); i++) list[n++] = driven[i];
    for (s = 0; s < 2; s++) {
        list[n++] = SIDE9(RV_AB_SHOULDER_L, s);
        list[n++] = SIDE9(RV_AB_ARM_L, s);
        list[n++] = SIDE9(RV_AB_ARM_TWIST_L, s);
        list[n++] = SIDE9(RV_AB_ELBOW_L, s);
        list[n++] = SIDE9(RV_AB_WRIST_TWIST_L, s);
        list[n++] = SIDE9(RV_AB_WRIST_L, s);
        list[n++] = SIDE9(RV_AB_LEG_L, s);
        list[n++] = SIDE9(RV_AB_KNEE_L, s);
        list[n++] = SIDE9(RV_AB_ANKLE_L, s);
        list[n++] = SIDE9(RV_AB_TOE_EX_L, s);
        for (k = 0; k < 15; k++) list[n++] = FING(s, k);
    }
    for (i = 0; i < n; i++) {
        int e = list[i];
        double qe[4];
        memcpy(qe, a->pose_q[e], sizeof qe);
        if (qe[3] < 0.0) qe[0] = -qe[0], qe[1] = -qe[1], qe[2] = -qe[2], qe[3] = -qe[3];
        if (b >= 1.0)
            memcpy(q, qe, sizeof q);
        else
            rv_q_pow(q, qe, b);
        t[0] = a->pose_t[e][0] * b;
        t[1] = a->pose_t[e][1] * b;
        t[2] = a->pose_t[e][2] * b;
        rv_skel_set_bone(&rm->skel, a->bone[e], t, q);
    }
    rv_skel_set_ik(&rm->skel, a->bone[RV_AB_LEG_IK_L], 0);
    rv_skel_set_ik(&rm->skel, a->bone[RV_AB_LEG_IK_R], 0);
    rv_skel_set_ik(&rm->skel, a->bone[RV_AB_TOE_IK_L], 0);
    rv_skel_set_ik(&rm->skel, a->bone[RV_AB_TOE_IK_R], 0);
    for (k = 0; k < RV_AM_COUNT; k++)
        if (a->morph[k] >= 0) rv_skin_set_morph(&rm->skin, a->morph[k], (float)(a->morph_w[k] * b));
}

void rv_alive_drive(RvSim *sim, void *user) {
    RvAlive *a = (RvAlive *)user;
    if (!a->hold) rv_alive_advance_to(a, sim->time);
    rv_alive_apply(a, &sim->rig);
}

void rv_alive_preroll(RvAlive *a, RvSim *sim, double start_time) {
    double ramp = a->p.preroll_ramp_s, total = ramp + a->p.preroll_hold_s;
    long long n = (long long)(total / RV_SIM_STEP + 0.5), k;
    rv_alive_advance_to(a, start_time);
    a->hold = 1;
    a->blend = 0.0;
    rv_sim_set_time(sim, start_time);
    rv_sim_reset_physics(sim);
    for (k = 0; k < n; k++) {
        a->blend = rv_minjerk((double)(k + 1) * RV_SIM_STEP / (ramp > 1e-6 ? ramp : 1e-6));
        rv_sim_step(sim);
    }
    a->blend = 1.0;
    a->hold = 0;
    rv_sim_set_time(sim, start_time);
}
