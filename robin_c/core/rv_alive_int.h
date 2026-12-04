/*
 * rv_alive_int.h - the layer-1 behaviour generators of Robin alive, one by one, so the tests
 * can run and measure each alone (rv_alive.h has the whole). None of them touches the rig: they
 * take time and a few inputs and produce signals.
 *
 * Gaze angles (yaw, pitch, in degrees) are relative to the world frame she stands in (facing -Z):
 * yaw positive toward her right (-X), pitch positive up.
 */
#ifndef RV_ALIVE_INT_H
#define RV_ALIVE_INT_H

#include "rv_alive.h"

#ifdef __cplusplus
extern "C" {
#endif

/* random stream numbers, one per behaviour */
enum { RV_STREAM_BREATH = 1, RV_STREAM_BALANCE, RV_STREAM_POSTURE, RV_STREAM_GAZE, RV_STREAM_BLINK, RV_STREAM_FACE,
       RV_STREAM_HAND_L, RV_STREAM_HAND_R, RV_STREAM_ACT, RV_STREAM_IDLE, RV_STREAM_BODY };

void rv_breath_init(RvBreath *b, const RvAliveParams *p, uint64_t seed);
void rv_breath_step(RvBreath *b, const RvAliveParams *p, double dt);

void rv_balance_init(RvBalance *b, const RvAliveParams *p, uint64_t seed);
void rv_balance_step(RvBalance *b, const RvAliveParams *p, double t, double dt);

void rv_posture_init(RvPosture *s, const RvAliveParams *p, uint64_t seed);
void rv_posture_step(RvPosture *s, const RvAliveParams *p, double t, double dt);

/* look: point of interest or NULL; eye: the point between her eyes (world). */
void rv_gaze_init(RvGaze *g, const RvAliveParams *p, uint64_t seed);
void rv_gaze_step(RvGaze *g, const RvAliveParams *p, double t, double dt, const double *look, const double eye[3]);
/* direction helpers */
void rv_gaze_angles(const double dir[3], double *yaw_deg, double *pitch_deg);
void rv_gaze_dir(double yaw_deg, double pitch_deg, double out[3]);
double rv_angle_deg(const double a[3], const double b[3]);

void rv_blink_init(RvBlink *k, const RvAliveParams *p, uint64_t seed);
void rv_blink_step(RvBlink *k, const RvAliveParams *p, double t, double dt, const RvGaze *g, const RvBreath *b);

/* layer 2 helpers */
void rv_alive_expr_targets(int expr, double amt, double out[RV_AM_COUNT]);

/* layer 3 helpers shared with the measurements: convex hull of 2-D points (x, z pairs; returns the
   count, hull in counter-clockwise order in out) and signed distance of a point to it (positive
   inside). */
int rv_alive_hull(const double *pts, int n, double *out);
double rv_alive_hull_dist(const double *hull, int n, double x, double z);

/* her shape (rv_alive_shape.c): built from the rest mesh once the bone table is filled */
void rv_shape_init(RvAlive *a, const PmxModel *pm);
/* how far a ball at p (radius rad) is inside her, as the bones stand (world_r, world_t), leaving
   out arm `side` (the one the ball belongs to); push gets the move that takes it out */
double rv_shape_push(const RvAlive *a, int side, const double p[3], double rad, double push[3]);
/* the same against only some of her: her body, her other arm's capsules (upper arm, forearm,
   sleeve, bracelet), her other hand's balls */
enum { RV_SHAPE_BODY = 1, RV_SHAPE_LIMB = 2, RV_SHAPE_HAND = 4, RV_SHAPE_ARM = 6 };
double rv_shape_push_of(const RvAlive *a, int side, const double p[3], double rad, double push[3], int what);
/* how far the ball can move from p along unit n before it touches her (-1: not within max_t) */
/* hand s's glove points as it stands (world), with their outward normals; the count */
int rv_shape_glove(const RvAlive *a, int s, double p[RV_SHAPE_GLOVE][3], double n[RV_SHAPE_GLOVE][3]);
/* How deep hand s's glove is in her: into her body past `sink`, into her other arm, and into her
   other hand's glove (of which it takes half, as that hand takes the other half). Returns the
   deepest and the push that takes it out (along the sum of every point's push). */
double rv_shape_glove_push(const RvAlive *a, int s, double sink, double push[3]);
double rv_shape_ray(const RvAlive *a, int side, const double p[3], const double n[3], double rad, double max_t, int what);
double rv_shape_map_radius(const RvShapeMap *mp, double y, double th);
#define RV_SHAPE_BALLS 29
/* The hand's bones run near the back of the hand: the palm's skin is about 0.3 in front of the
   wrist-knuckle line and the back about 0.1 behind it. Its balls sit forward of the line by
   RV_SHAPE_PALM_OFF; the palm point the poses give (palm_rel) is RV_SHAPE_PALM_PT forward. */
#define RV_SHAPE_PALM_R 0.17
#define RV_SHAPE_PALM_OFF 0.10
#define RV_SHAPE_PALM_PT 0.15
int rv_shape_arm_balls(const RvAlive *a, int s, double p[RV_SHAPE_BALLS][3], double rad[RV_SHAPE_BALLS], double lev[RV_SHAPE_BALLS]);

void rv_hand_init(RvHand *h, const RvAliveParams *p, uint64_t seed, int side);
void rv_hand_step(RvHand *h, const RvAliveParams *p, double t, double dt);

#ifdef __cplusplus
}
#endif

#endif /* RV_ALIVE_INT_H */
