/* rv_alive_dyn.c - deterministic random streams, smooth noise, springs, minimum-jerk moves.
   See rv_alive_dyn.h. */
#include <math.h>
#include "rv_alive_dyn.h"

#define TWO_PI 6.28318530717958647692

static uint64_t splitmix64(uint64_t *x) {
    uint64_t z = (*x += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
}

void rv_rng_seed(RvRng *r, uint64_t seed, uint64_t stream) {
    uint64_t x = seed * 0xD1B54A32D192ED03ull ^ (stream + 1) * 0xABC98388FB8FAC03ull;
    int i;
    for (i = 0; i < 4; i++) r->s[i] = splitmix64(&x);
    if ((r->s[0] | r->s[1] | r->s[2] | r->s[3]) == 0) r->s[0] = 1;
    r->have_spare = 0;
    r->spare = 0.0;
}

static uint64_t rotl(uint64_t x, int k) {
    return (x << k) | (x >> (64 - k));
}

uint64_t rv_rng_u64(RvRng *r) {
    uint64_t *s = r->s, result = rotl(s[1] * 5, 7) * 9, t = s[1] << 17;
    s[2] ^= s[0];
    s[3] ^= s[1];
    s[1] ^= s[2];
    s[0] ^= s[3];
    s[2] ^= t;
    s[3] = rotl(s[3], 45);
    return result;
}

double rv_rng_uniform(RvRng *r) {
    return (double)(rv_rng_u64(r) >> 11) * (1.0 / 9007199254740992.0);
}

double rv_rng_range(RvRng *r, double lo, double hi) {
    return lo + (hi - lo) * rv_rng_uniform(r);
}

double rv_rng_gauss(RvRng *r) {
    double u1, u2, m;
    if (r->have_spare) {
        r->have_spare = 0;
        return r->spare;
    }
    do u1 = rv_rng_uniform(r);
    while (u1 <= 1e-300);
    u2 = rv_rng_uniform(r);
    m = sqrt(-2.0 * log(u1));
    r->spare = m * sin(TWO_PI * u2);
    r->have_spare = 1;
    return m * cos(TWO_PI * u2);
}

double rv_rng_lognormal(RvRng *r, double median, double sigma_log, double lo, double hi) {
    return rv_clamp(median * exp(sigma_log * rv_rng_gauss(r)), lo, hi);
}

int rv_rng_chance(RvRng *r, double p) {
    return rv_rng_uniform(r) < p;
}

void rv_noise_init(RvNoise *n, RvRng *r, double sigma, double tau, double smooth_omega) {
    n->sigma = sigma;
    n->tau = tau > 1e-6 ? tau : 1e-6;
    n->omega = smooth_omega;
    n->ou = sigma * rv_rng_gauss(r);
    n->y = n->ou;
    n->v = 0.0;
}

double rv_noise_step(RvNoise *n, RvRng *r, double dt) {
    double a = exp(-dt / n->tau), acc;
    n->ou = n->ou * a + n->sigma * sqrt(1.0 - a * a) * rv_rng_gauss(r);
    acc = n->omega * n->omega * (n->ou - n->y) - 2.0 * n->omega * n->v;
    n->v += acc * dt;
    n->y += n->v * dt;
    return n->y;
}

void rv_spring_set(RvSpring *s, double y) {
    s->y = y;
    s->v = 0.0;
}

double rv_spring_step(RvSpring *s, double target, double omega, double zeta, double dt) {
    double acc = omega * omega * (target - s->y) - 2.0 * zeta * omega * s->v;
    s->v += acc * dt;
    s->y += s->v * dt;
    return s->y;
}

void rv_move_set(RvMove *m, double p) {
    int k;
    for (k = 0; k < 6; k++) m->c[k] = 0.0;
    m->c[0] = p;
    m->t = 0.0;
    m->T = 0.0;
    m->target = p;
}

double rv_move_pos(const RvMove *m) {
    double t = m->t < m->T ? m->t : m->T;
    return m->c[0] + t * (m->c[1] + t * (m->c[2] + t * (m->c[3] + t * (m->c[4] + t * m->c[5]))));
}

double rv_move_vel(const RvMove *m) {
    double t = m->t;
    if (t >= m->T) return 0.0;
    return m->c[1] + t * (2.0 * m->c[2] + t * (3.0 * m->c[3] + t * (4.0 * m->c[4] + t * 5.0 * m->c[5])));
}

double rv_move_acc(const RvMove *m) {
    double t = m->t;
    if (t >= m->T) return 0.0;
    return 2.0 * m->c[2] + t * (6.0 * m->c[3] + t * (12.0 * m->c[4] + t * 20.0 * m->c[5]));
}

void rv_move_to(RvMove *m, double target, double T) {
    double p0 = rv_move_pos(m), v0 = rv_move_vel(m), a0 = rv_move_acc(m), d = target - p0, T2, T3;
    if (T < 1e-3) T = 1e-3;
    T2 = T * T;
    T3 = T2 * T;
    m->c[0] = p0;
    m->c[1] = v0;
    m->c[2] = 0.5 * a0;
    m->c[3] = (20.0 * d - 12.0 * v0 * T - 3.0 * a0 * T2) / (2.0 * T3);
    m->c[4] = (-30.0 * d + 16.0 * v0 * T + 3.0 * a0 * T2) / (2.0 * T3 * T);
    m->c[5] = (12.0 * d - 6.0 * v0 * T - a0 * T2) / (2.0 * T3 * T2);
    m->t = 0.0;
    m->T = T;
    m->target = target;
}

void rv_move_step(RvMove *m, double dt) {
    if (m->t < m->T) m->t += dt;
}

int rv_move_busy(const RvMove *m) {
    return m->t < m->T;
}

double rv_smoothstep(double u) {
    u = rv_clamp(u, 0.0, 1.0);
    return u * u * (3.0 - 2.0 * u);
}

double rv_minjerk(double u) {
    u = rv_clamp(u, 0.0, 1.0);
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
}

double rv_clamp(double v, double lo, double hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

double rv_soft_clamp(double v, double lo, double hi, double k) {
    double a = lo + k, b = hi - k;
    if (k <= 0.0 || a >= b) return rv_clamp(v, lo, hi);
    if (v > b) return b + k * tanh((v - b) / k);
    if (v < a) return a - k * tanh((a - v) / k);
    return v;
}
