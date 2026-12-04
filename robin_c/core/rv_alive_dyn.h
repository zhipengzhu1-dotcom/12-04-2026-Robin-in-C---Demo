/*
 * rv_alive_dyn.h - layer 0 of the living idle (rv_alive.h): the small deterministic building
 * blocks every other layer is made of (headless, no rig knowledge).
 *
 *   RvRng         xoshiro256** seeded through splitmix64: uniform, Gaussian, log-normal draws.
 *                 Each behaviour owns its own stream, so changing one behaviour's draws does not
 *                 reshuffle the others.
 *   RvNoise       smooth random drift: an Ornstein-Uhlenbeck process (stationary standard
 *                 deviation sigma, correlation time tau) fed through a critically damped
 *                 second-order filter, so the result has continuous velocity and acceleration and
 *                 never repeats.
 *   RvSpring      a second-order follower y'' = w^2 (x - y) - 2 zeta w y' (semi-implicit Euler):
 *                 the way a joint with tone follows a moving target, with lag, ease-in and, below
 *                 zeta = 1, a little overshoot.
 *   RvMove        a minimum-jerk (quintic) move from the current position, velocity and
 *                 acceleration to a target at rest in T seconds; restarting it mid-way keeps the
 *                 motion C2-continuous. Deliberate moves (weight shifts, posture changes, hand
 *                 adjustments) use it.
 *
 * Everything is double precision and uses no global state: the same inputs give the same bits.
 */
#ifndef RV_ALIVE_DYN_H
#define RV_ALIVE_DYN_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RvRng {
    uint64_t s[4];
    int have_spare;
    double spare;
} RvRng;

/* Seed a stream from a seed and a stream number (any values; equal pairs give equal streams). */
void rv_rng_seed(RvRng *r, uint64_t seed, uint64_t stream);
uint64_t rv_rng_u64(RvRng *r);
double rv_rng_uniform(RvRng *r);                    /* [0, 1) */
double rv_rng_range(RvRng *r, double lo, double hi); /* [lo, hi) */
double rv_rng_gauss(RvRng *r);                      /* standard normal */
/* Log-normal with the given median and log standard deviation, clamped to [lo, hi]. */
double rv_rng_lognormal(RvRng *r, double median, double sigma_log, double lo, double hi);
int rv_rng_chance(RvRng *r, double p);              /* 1 with probability p */

typedef struct RvNoise {
    double sigma, tau;   /* OU: stationary standard deviation, correlation time (s) */
    double omega;        /* smoothing filter natural frequency (rad/s) */
    double ou;           /* raw OU state */
    double y, v;         /* smoothed output and its velocity */
} RvNoise;

/* Start at a random point of the stationary distribution. */
void rv_noise_init(RvNoise *n, RvRng *r, double sigma, double tau, double smooth_omega);
double rv_noise_step(RvNoise *n, RvRng *r, double dt); /* returns the smoothed value */

typedef struct RvSpring {
    double y, v;
} RvSpring;

void rv_spring_set(RvSpring *s, double y);
double rv_spring_step(RvSpring *s, double target, double omega, double zeta, double dt);

typedef struct RvMove {
    double c[6];     /* p(t) = sum c[k] t^k for t in [0, T] */
    double t, T;     /* time since the start, duration */
    double target;
} RvMove;

void rv_move_set(RvMove *m, double p);                 /* at rest at p */
/* A new move from the current state (or rest at the current position) to target in T s. */
void rv_move_to(RvMove *m, double target, double T);
void rv_move_step(RvMove *m, double dt);
double rv_move_pos(const RvMove *m);
double rv_move_vel(const RvMove *m);
double rv_move_acc(const RvMove *m);
int rv_move_busy(const RvMove *m);

/* Shapes on u in [0, 1]. */
double rv_smoothstep(double u);   /* 3u^2 - 2u^3 */
double rv_minjerk(double u);      /* 10u^3 - 15u^4 + 6u^5 */
double rv_clamp(double v, double lo, double hi);
/* Soft clamp: identity in the middle, approaching the limits smoothly (tanh knee of width k). */
double rv_soft_clamp(double v, double lo, double hi, double k);

#ifdef __cplusplus
}
#endif

#endif /* RV_ALIVE_DYN_H */
