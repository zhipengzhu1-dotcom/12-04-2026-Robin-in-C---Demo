/*
 * rv_alive_mind.c - layer 1 of Robin alive: behaviour generators that produce signals and know
 * nothing of the rig (see rv_alive.h, rv_alive_int.h).
 *
 *   breathing   one breath at a time: period, inhale share, pause and depth drawn per breath
 *               around a slowly drifting rate; the inhale is a smooth rise, the exhale a passive
 *               fall that is fastest early, then a pause; now and then a sigh.
 *   balance     the share of weight on the left leg, moved by minimum-jerk shifts at irregular
 *               intervals (mostly from one leg to the other, sometimes to both), plus smooth
 *               random sway of the pelvis.
 *   posture     slow drift of chest lift, head tilt, chin and shoulders, with occasional small
 *               resettling moves to new values.
 *   gaze        fixations and saccades: on the viewer most of the time (smooth pursuit when the
 *               viewer moves, catch-up saccades, micro-saccades), glances away at irregular
 *               intervals (down-aside, aside, up), back to the viewer; the head target is set at
 *               gaze shifts larger than a dead zone and whenever the eyes would run out of range.
 *   blinks      log-normal intervals, a fast close, a short hold and a slower opening; double and
 *               incomplete blinks; blinks carried by large gaze shifts and by a sigh.
 *   hands       per hand, slow drift of hang, elbow, twist, wrist and finger curl, and small
 *               adjustments to new values now and then.
 */
#include <math.h>
#include <string.h>
#include "rv_alive_int.h"

#define PI_D 3.14159265358979323846
#define D2R (PI_D / 180.0)
#define R2D (180.0 / PI_D)

/* ------------------------------------------------------------------ breathing */

static void breath_new(RvBreath *b, const RvAliveParams *p) {
    double period, fi, fp;
    period = p->breath_period_s * exp(b->rate.y) * exp(p->breath_period_cv * rv_rng_gauss(&b->rng));
    period = rv_clamp(period, 2.6, 7.5);
    fi = rv_clamp(p->breath_inhale_frac + 0.03 * rv_rng_gauss(&b->rng), 0.28, 0.48);
    fp = rv_clamp(p->breath_pause_frac * rv_rng_range(&b->rng, 0.5, 1.5), 0.0, 0.3);
    b->ti = period * fi;
    b->tp = period * fp;
    b->te = period - b->ti - b->tp;
    b->amp = rv_clamp(exp(p->breath_amp_cv * rv_rng_gauss(&b->rng)), 0.6, 1.6);
    b->sigh = p->sigh_interval_s > 0.0 && b->count > 2 && rv_rng_chance(&b->rng, period / p->sigh_interval_s);
    if (b->sigh) {
        b->amp = p->sigh_depth * rv_rng_range(&b->rng, 0.9, 1.1);
        b->ti *= 1.7;
        b->te *= 1.5;
        b->tp *= 1.3;
    }
    b->phase = 0;
    b->count++;
}

void rv_breath_init(RvBreath *b, const RvAliveParams *p, uint64_t seed) {
    memset(b, 0, sizeof *b);
    rv_rng_seed(&b->rng, seed, RV_STREAM_BREATH);
    rv_noise_init(&b->rate, &b->rng, p->breath_drift_cv, p->breath_drift_tau_s, 1.0);
    breath_new(b, p);
    /* start somewhere inside the first breath */
    b->tau = rv_rng_range(&b->rng, 0.0, b->ti);
    b->value = b->amp * 0.5 * (1.0 - cos(PI_D * b->tau / b->ti));
}

void rv_breath_step(RvBreath *b, const RvAliveParams *p, double dt) {
    double prev = b->value, u;
    rv_noise_step(&b->rate, &b->rng, dt);
    b->sigh_exhale_edge = 0;
    b->tau += dt;
    if (b->phase == 0 && b->tau >= b->ti) {
        b->tau -= b->ti;
        b->phase = 1;
        if (b->sigh) b->sigh_exhale_edge = 1;
    }
    if (b->phase == 1 && b->tau >= b->te) {
        b->tau -= b->te;
        b->phase = 2;
    }
    if (b->phase == 2 && b->tau >= b->tp) {
        b->tau -= b->tp;
        breath_new(b, p);
    }
    switch (b->phase) {
    case 0:
        b->value = b->amp * 0.5 * (1.0 - cos(PI_D * b->tau / b->ti));
        break;
    case 1:
        u = b->tau / b->te;
        b->value = b->amp * (1.0 - u) * (1.0 - u) * (1.0 - u) * (1.0 + 3.0 * u);
        break;
    default:
        b->value = 0.0;
        break;
    }
    b->rate_v = (b->value - prev) / dt;
}

/* ------------------------------------------------------------------ balance */

void rv_balance_init(RvBalance *b, const RvAliveParams *p, uint64_t seed) {
    double side;
    memset(b, 0, sizeof *b);
    rv_rng_seed(&b->rng, seed, RV_STREAM_BALANCE);
    side = rv_rng_chance(&b->rng, 0.5) ? 1.0 : -1.0;
    rv_move_set(&b->weight, 0.5 + side * (p->shift_load - 0.5) * rv_rng_range(&b->rng, 0.6, 1.0));
    b->next_shift = rv_rng_lognormal(&b->rng, 0.6 * p->shift_interval_s, 0.5, 3.0, 40.0);
    rv_noise_init(&b->sway_x, &b->rng, p->sway_ml, p->sway_tau_s, 2.5);
    rv_noise_init(&b->sway_z, &b->rng, p->sway_ap, p->sway_tau_s * 1.2, 2.5);
}

void rv_balance_step(RvBalance *b, const RvAliveParams *p, double t, double dt) {
    rv_move_step(&b->weight, dt);
    rv_noise_step(&b->sway_x, &b->rng, dt);
    rv_noise_step(&b->sway_z, &b->rng, dt);
    if (t >= b->next_shift && !rv_move_busy(&b->weight)) {
        double cur = rv_move_pos(&b->weight), full = p->shift_load - 0.5, target, T, r = rv_rng_uniform(&b->rng);
        double loaded = full * rv_rng_range(&b->rng, 0.65, 1.0);
        if (cur > 0.6)
            target = r < 0.72 ? 0.5 - loaded : 0.5 + rv_rng_range(&b->rng, -0.06, 0.06);
        else if (cur < 0.4)
            target = r < 0.72 ? 0.5 + loaded : 0.5 + rv_rng_range(&b->rng, -0.06, 0.06);
        else
            target = r < 0.5 ? 0.5 + loaded : 0.5 - loaded;
        T = p->shift_time_s * sqrt(fabs(target - cur) / (2.0 * full > 1e-6 ? 2.0 * full : 1e-6)) * rv_rng_range(&b->rng, 0.85, 1.2);
        T = rv_clamp(T, 0.8, 3.0);
        rv_move_to(&b->weight, target, T);
        b->next_shift = t + T + rv_rng_lognormal(&b->rng, p->shift_interval_s, 0.5, 5.0, 60.0);
        b->shifts++;
    }
}

/* ------------------------------------------------------------------ posture */

void rv_posture_init(RvPosture *s, const RvAliveParams *p, uint64_t seed) {
    memset(s, 0, sizeof *s);
    rv_rng_seed(&s->rng, seed, RV_STREAM_POSTURE);
    s->tilt_side = rv_rng_chance(&s->rng, 0.5) ? 1 : -1;
    rv_move_set(&s->spine, p->posture_spine_deg * rv_rng_range(&s->rng, -0.5, 0.5));
    rv_move_set(&s->tilt, s->tilt_side * p->head_tilt_deg * rv_rng_range(&s->rng, 0.6, 1.2));
    rv_move_set(&s->chin, p->posture_chin_deg * rv_rng_range(&s->rng, -0.4, 0.4));
    rv_move_set(&s->shoulder[0], p->posture_shoulder_deg * rv_rng_range(&s->rng, -0.5, 0.5));
    rv_move_set(&s->shoulder[1], p->posture_shoulder_deg * rv_rng_range(&s->rng, -0.5, 0.5));
    rv_noise_init(&s->spine_n, &s->rng, 0.4, 6.0, 1.5);
    rv_noise_init(&s->tilt_n, &s->rng, 0.8, 5.0, 1.5);
    rv_noise_init(&s->chin_n, &s->rng, 0.8, 4.0, 1.5);
    s->next = rv_rng_lognormal(&s->rng, 0.5 * p->posture_interval_s, 0.5, 2.0, 30.0);
}

void rv_posture_step(RvPosture *s, const RvAliveParams *p, double t, double dt) {
    int k;
    rv_move_step(&s->spine, dt);
    rv_move_step(&s->tilt, dt);
    rv_move_step(&s->chin, dt);
    for (k = 0; k < 2; k++) rv_move_step(&s->shoulder[k], dt);
    rv_noise_step(&s->spine_n, &s->rng, dt);
    rv_noise_step(&s->tilt_n, &s->rng, dt);
    rv_noise_step(&s->chin_n, &s->rng, dt);
    if (t >= s->next) {
        double r = rv_rng_uniform(&s->rng), T = rv_rng_range(&s->rng, 0.9, 1.8);
        if (r < 0.3) {
            rv_move_to(&s->spine, p->posture_spine_deg * rv_rng_range(&s->rng, -1.0, 1.0), T);
        } else if (r < 0.6) {
            if (rv_rng_chance(&s->rng, 0.15)) s->tilt_side = -s->tilt_side;
            rv_move_to(&s->tilt, s->tilt_side * p->head_tilt_deg + p->posture_tilt_deg * rv_rng_range(&s->rng, -0.6, 0.6), T * 1.2);
        } else if (r < 0.8) {
            rv_move_to(&s->chin, p->posture_chin_deg * rv_rng_range(&s->rng, -1.0, 1.0), T);
        } else {
            rv_move_to(&s->shoulder[0], p->posture_shoulder_deg * rv_rng_range(&s->rng, -1.0, 1.0), T);
            rv_move_to(&s->shoulder[1], p->posture_shoulder_deg * rv_rng_range(&s->rng, -1.0, 1.0), T * rv_rng_range(&s->rng, 0.8, 1.25));
        }
        s->next = t + rv_rng_lognormal(&s->rng, p->posture_interval_s, 0.5, 4.0, 50.0);
    }
}

/* ------------------------------------------------------------------ gaze */

void rv_gaze_angles(const double d[3], double *yaw, double *pitch) {
    *yaw = atan2(-d[0], -d[2]) * R2D;
    *pitch = atan2(d[1], sqrt(d[0] * d[0] + d[2] * d[2])) * R2D;
}

void rv_gaze_dir(double yaw, double pitch, double out[3]) {
    double y = yaw * D2R, p = pitch * D2R;
    out[0] = -cos(p) * sin(y);
    out[1] = sin(p);
    out[2] = -cos(p) * cos(y);
}

double rv_angle_deg(const double a[3], const double b[3]) {
    double c[3], s, d;
    c[0] = a[1] * b[2] - a[2] * b[1];
    c[1] = a[2] * b[0] - a[0] * b[2];
    c[2] = a[0] * b[1] - a[1] * b[0];
    s = sqrt(c[0] * c[0] + c[1] * c[1] + c[2] * c[2]);
    d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    return atan2(s, d) * R2D;
}

static void normalize3(double v[3]) {
    double n = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (n > 0.0) {
        v[0] /= n;
        v[1] /= n;
        v[2] /= n;
    }
}

/* unit-vector slerp */
static void slerp_dir(double out[3], const double a[3], const double b[3], double u) {
    double th = rv_angle_deg(a, b) * D2R, s = sin(th), k0, k1;
    int i;
    if (th < 1e-6) {
        for (i = 0; i < 3; i++) out[i] = a[i] + (b[i] - a[i]) * u;
    } else {
        k0 = sin((1.0 - u) * th) / s;
        k1 = sin(u * th) / s;
        for (i = 0; i < 3; i++) out[i] = k0 * a[i] + k1 * b[i];
    }
    normalize3(out);
}

static void gaze_sacc(RvGaze *g, const double to[3], double dist) {
    memcpy(g->s_from, g->dir, sizeof g->s_from);
    memcpy(g->s_to, to, sizeof g->s_to);
    g->s_amp_deg = rv_angle_deg(g->dir, to);
    g->s_dur = rv_clamp(0.021 + 0.0022 * g->s_amp_deg, 0.02, 0.16);
    g->s_t = 0.0;
    g->s_dist0 = g->dist;
    g->s_dist1 = dist;
    g->sacc = 1;
    g->s_ret = 0;
    g->sacc_start = 1;
    g->saccades++;
}

void rv_gaze_init(RvGaze *g, const RvAliveParams *p, uint64_t seed) {
    memset(g, 0, sizeof *g);
    rv_rng_seed(&g->rng, seed, RV_STREAM_GAZE);
    rv_gaze_dir(0.0, -4.0, g->dir);
    g->dist = 40.0;
    g->mode = RV_GAZE_AWAY;
    g->next_micro = rv_rng_lognormal(&g->rng, p->micro_interval_s, 0.5, 0.3, 4.0);
    g->next_glance = rv_rng_lognormal(&g->rng, p->glance_interval_s, 0.6, 1.5, 25.0);
    g->hold_until = 0.0;
}

/* a glance target around the viewer direction (or ahead) */
static void glance_target(RvGaze *g, const RvAliveParams *p, double base_yaw, double base_pitch, double out[3]) {
    double r = rv_rng_uniform(&g->rng), side = rv_rng_chance(&g->rng, 0.5) ? 1.0 : -1.0, yaw, pitch;
    (void)p;
    if (r < 0.45) {
        yaw = base_yaw + side * rv_rng_range(&g->rng, 6.0, 14.0);
        pitch = base_pitch - rv_rng_range(&g->rng, 4.0, 12.0);
    } else if (r < 0.8) {
        yaw = base_yaw + side * rv_rng_range(&g->rng, 15.0, 32.0);
        pitch = base_pitch + rv_rng_range(&g->rng, -8.0, 3.0);
    } else {
        yaw = base_yaw + side * rv_rng_range(&g->rng, 5.0, 18.0);
        pitch = base_pitch + rv_rng_range(&g->rng, 8.0, 15.0);
    }
    yaw = rv_clamp(yaw, -60.0, 60.0);
    pitch = rv_clamp(pitch, -30.0, 22.0);
    rv_gaze_dir(yaw, pitch, out);
}

void rv_gaze_step(RvGaze *g, const RvAliveParams *p, double t, double dt, const double *look, const double eye[3]) {
    double vdir[3], vdist = 40.0, target[3], fyaw, fpitch, share, want_yaw, want_pitch, range_yaw, range_pitch_up,
        range_pitch_down;
    int viewer_ok = 0, i;
    g->returned = 0;
    g->sacc_start = 0;
    if (look) {
        for (i = 0; i < 3; i++) vdir[i] = look[i] - eye[i];
        vdist = sqrt(vdir[0] * vdir[0] + vdir[1] * vdir[1] + vdir[2] * vdir[2]);
        if (vdist > 1e-6) {
            normalize3(vdir);
            rv_gaze_angles(vdir, &g->viewer_yaw, &g->viewer_pitch);
            viewer_ok = fabs(g->viewer_yaw) < p->viewer_reach_deg && fabs(g->viewer_pitch) < 60.0 && vdist > 2.0;
        }
    }
    if (!viewer_ok) {
        g->viewer_yaw = 0.0;
        g->viewer_pitch = -4.0;
        rv_gaze_dir(g->viewer_yaw, g->viewer_pitch, vdir);
        vdist = 40.0;
    }
    /* the mode follows whether the viewer can be seen */
    if (!viewer_ok && g->mode == RV_GAZE_VIEWER) {
        g->mode = RV_GAZE_AWAY;
        g->hold_until = t + rv_rng_range(&g->rng, 0.3, 1.0);
    } else if (viewer_ok && g->mode == RV_GAZE_AWAY && !g->sacc) {
        g->mode = RV_GAZE_VIEWER;
        g->micro[0] = g->micro[1] = 0.0;
        rv_gaze_dir(g->viewer_yaw, g->viewer_pitch, target);
        gaze_sacc(g, target, vdist);
        g->s_ret = 1;
    }
    if (g->sacc) {
        double u;
        g->s_t += dt;
        u = g->s_t / g->s_dur;
        if (g->mode == RV_GAZE_VIEWER) { /* the viewer may move during the saccade */
            rv_gaze_dir(g->viewer_yaw + g->micro[0], g->viewer_pitch + g->micro[1], g->s_to);
            g->s_dist1 = vdist;
        }
        if (u >= 1.0) {
            memcpy(g->dir, g->s_to, sizeof g->dir);
            g->dist = g->s_dist1;
            g->sacc = 0;
            if (g->s_ret) g->returned = 1;
            g->s_ret = 0;
        } else {
            double m = rv_minjerk(u);
            slerp_dir(g->dir, g->s_from, g->s_to, m);
            g->dist = g->s_dist0 + (g->s_dist1 - g->s_dist0) * m;
        }
    } else if (g->mode == RV_GAZE_VIEWER) {
        double err, stepd;
        rv_gaze_dir(g->viewer_yaw + g->micro[0], g->viewer_pitch + g->micro[1], target);
        err = rv_angle_deg(g->dir, target);
        g->dist = vdist;
        if (t >= g->next_glance) {
            double gl[3];
            glance_target(g, p, g->viewer_yaw, g->viewer_pitch, gl);
            memcpy(g->glance_dir, gl, sizeof gl);
            gaze_sacc(g, gl, rv_rng_range(&g->rng, 15.0, 60.0));
            g->mode = RV_GAZE_GLANCE;
            g->hold_until = t + g->s_dur + rv_rng_lognormal(&g->rng, p->glance_hold_s, 0.5, 0.4, 4.0);
        } else if (t >= g->next_micro) {
            g->micro[0] = rv_clamp(0.5 * p->micro_deg * rv_rng_gauss(&g->rng), -p->micro_deg, p->micro_deg);
            g->micro[1] = rv_clamp(0.4 * p->micro_deg * rv_rng_gauss(&g->rng), -p->micro_deg, p->micro_deg);
            rv_gaze_dir(g->viewer_yaw + g->micro[0], g->viewer_pitch + g->micro[1], target);
            gaze_sacc(g, target, vdist);
            g->next_micro = t + rv_rng_lognormal(&g->rng, p->micro_interval_s, 0.5, 0.3, 4.0);
        } else if (err > p->catchup_deg) {
            gaze_sacc(g, target, vdist);
        } else if (err > 1e-9) {
            stepd = p->pursuit_deg_s * dt;
            slerp_dir(g->dir, g->dir, target, stepd >= err ? 1.0 : stepd / err);
        }
    } else if (t >= g->hold_until) {
        if (g->mode == RV_GAZE_GLANCE) {
            g->mode = RV_GAZE_VIEWER;
            g->micro[0] = g->micro[1] = 0.0;
            rv_gaze_dir(g->viewer_yaw, g->viewer_pitch, target);
            gaze_sacc(g, target, vdist);
            g->s_ret = 1;
            g->next_glance = t + rv_rng_lognormal(&g->rng, p->glance_interval_s, 0.6, 1.5, 25.0);
        } else { /* away: wander around ahead */
            double gl[3];
            if (rv_rng_chance(&g->rng, 0.6))
                rv_gaze_dir(rv_rng_range(&g->rng, -8.0, 8.0), rv_rng_range(&g->rng, -10.0, -2.0), gl);
            else
                glance_target(g, p, 0.0, -4.0, gl);
            gaze_sacc(g, gl, rv_rng_range(&g->rng, 20.0, 60.0));
            g->hold_until = t + g->s_dur + rv_rng_lognormal(&g->rng, 1.6, 0.5, 0.5, 5.0);
        }
    }
    /* head target: from where the gaze is going */
    rv_gaze_angles(g->sacc ? g->s_to : g->dir, &fyaw, &fpitch);
    share = g->mode == RV_GAZE_VIEWER ? p->head_share_attend : p->head_share_glance;
    want_yaw = share * fyaw;
    want_pitch = share * fpitch;
    if (fabs(want_yaw - g->head_yaw) > p->head_deadzone_deg || fabs(want_pitch - g->head_pitch) > 0.7 * p->head_deadzone_deg) {
        g->head_yaw = want_yaw;
        g->head_pitch = want_pitch;
    }
    /* keep the eyes inside their range */
    range_yaw = 0.85 * p->eye_yaw_max_deg / p->eye_gain;
    range_pitch_up = 0.85 * p->eye_pitch_up_deg / p->eye_gain;
    range_pitch_down = 0.85 * p->eye_pitch_down_deg / p->eye_gain;
    if (fyaw - g->head_yaw > range_yaw) g->head_yaw = fyaw - range_yaw;
    if (fyaw - g->head_yaw < -range_yaw) g->head_yaw = fyaw + range_yaw;
    if (fpitch - g->head_pitch > range_pitch_up) g->head_pitch = fpitch - range_pitch_up;
    if (fpitch - g->head_pitch < -range_pitch_down) g->head_pitch = fpitch + range_pitch_down;
    g->head_yaw = rv_clamp(g->head_yaw, -p->head_yaw_max_deg, p->head_yaw_max_deg);
    g->head_pitch = rv_clamp(g->head_pitch, -p->head_pitch_max_deg, p->head_pitch_max_deg);
}

/* ------------------------------------------------------------------ blinks */

static void blink_start(RvBlink *k, const RvAliveParams *p, double t, int slow) {
    k->active = 1;
    k->t = 0.0;
    k->tc = p->blink_close_s * rv_rng_range(&k->rng, 0.85, 1.25);
    k->th = p->blink_closed_s * rv_rng_range(&k->rng, 0.6, 1.6);
    k->to = p->blink_open_s * rv_rng_range(&k->rng, 0.8, 1.35);
    k->amp = rv_rng_chance(&k->rng, p->blink_partial_p) ? rv_rng_range(&k->rng, 0.6, 0.9) : 1.0;
    if (slow) {
        k->th = rv_rng_range(&k->rng, 0.12, 0.22);
        k->to *= 1.6;
        k->amp = 1.0;
    }
    k->pending_double = !slow && rv_rng_chance(&k->rng, p->blink_double_p) ? 1 : 0;
    k->last_start = t;
    k->count++;
    k->next = t + rv_rng_lognormal(&k->rng, p->blink_median_s, p->blink_sigma_log, p->blink_min_s, 15.0);
}

void rv_blink_init(RvBlink *k, const RvAliveParams *p, uint64_t seed) {
    memset(k, 0, sizeof *k);
    rv_rng_seed(&k->rng, seed, RV_STREAM_BLINK);
    k->next = rv_rng_lognormal(&k->rng, p->blink_median_s, p->blink_sigma_log, p->blink_min_s, 15.0) * rv_rng_range(&k->rng, 0.3, 1.0);
    k->last_start = -10.0;
}

void rv_blink_step(RvBlink *k, const RvAliveParams *p, double t, double dt, const RvGaze *g, const RvBreath *b) {
    if (k->active) {
        double u;
        k->t += dt;
        if (k->t < k->tc) {
            k->value = k->amp * rv_smoothstep(k->t / k->tc);
        } else if (k->t < k->tc + k->th) {
            k->value = k->amp;
        } else if (k->t < k->tc + k->th + k->to) {
            u = (k->t - k->tc - k->th) / k->to;
            k->value = k->amp * (1.0 - u) * (1.0 - u);
        } else {
            k->value = 0.0;
            k->active = 0;
            if (k->pending_double == 1) { /* the second blink of a double follows at once */
                k->pending_double = 2;
                k->next = t + rv_rng_range(&k->rng, 0.04, 0.12);
            }
        }
        return;
    }
    k->value = 0.0;
    if (g && g->sacc_start && g->s_amp_deg > p->blink_gaze_deg && t - k->last_start > 0.5 &&
        rv_rng_chance(&k->rng, rv_clamp(0.25 + (g->s_amp_deg - p->blink_gaze_deg) / 25.0, 0.0, 0.85))) {
        blink_start(k, p, t, 0);
    } else if (b && b->sigh_exhale_edge && t - k->last_start > 0.5 && rv_rng_chance(&k->rng, 0.6)) {
        blink_start(k, p, t, 1);
    } else if (t >= k->next) {
        int second = k->pending_double == 2;
        blink_start(k, p, t, 0);
        if (second) k->pending_double = 0;
    }
}

/* ------------------------------------------------------------------ hands */

void rv_hand_init(RvHand *h, const RvAliveParams *p, uint64_t seed, int side) {
    memset(h, 0, sizeof *h);
    rv_rng_seed(&h->rng, seed, side ? RV_STREAM_HAND_R : RV_STREAM_HAND_L);
    rv_noise_init(&h->down, &h->rng, p->arm_drift_deg, 7.0, 1.2);
    rv_noise_init(&h->fwd, &h->rng, p->arm_drift_deg, 6.0, 1.2);
    rv_noise_init(&h->elbow, &h->rng, p->elbow_drift_deg, 6.0, 1.5);
    rv_noise_init(&h->twist, &h->rng, p->twist_drift_deg, 5.0, 1.5);
    rv_noise_init(&h->curl, &h->rng, p->finger_drift_deg, 5.0, 1.5);
    rv_noise_init(&h->wrist, &h->rng, 0.75 * p->finger_drift_deg, 5.0, 1.5);
    rv_move_set(&h->adj_curl, 0.0);
    rv_move_set(&h->adj_elbow, 0.0);
    rv_move_set(&h->adj_twist, 0.0);
    rv_move_set(&h->adj_wrist, 0.0);
    h->next = rv_rng_lognormal(&h->rng, 0.5 * p->hand_interval_s, 0.5, 2.0, 40.0);
}

void rv_hand_step(RvHand *h, const RvAliveParams *p, double t, double dt) {
    rv_noise_step(&h->down, &h->rng, dt);
    rv_noise_step(&h->fwd, &h->rng, dt);
    rv_noise_step(&h->elbow, &h->rng, dt);
    rv_noise_step(&h->twist, &h->rng, dt);
    rv_noise_step(&h->curl, &h->rng, dt);
    rv_noise_step(&h->wrist, &h->rng, dt);
    rv_move_step(&h->adj_curl, dt);
    rv_move_step(&h->adj_elbow, dt);
    rv_move_step(&h->adj_twist, dt);
    rv_move_step(&h->adj_wrist, dt);
    if (t >= h->next) {
        double T = rv_rng_range(&h->rng, 0.6, 1.3);
        if (rv_rng_chance(&h->rng, 0.7)) rv_move_to(&h->adj_curl, rv_rng_range(&h->rng, -6.0, 10.0), T);
        if (rv_rng_chance(&h->rng, 0.5)) rv_move_to(&h->adj_elbow, rv_rng_range(&h->rng, -4.0, 8.0), T * 1.1);
        if (rv_rng_chance(&h->rng, 0.5)) rv_move_to(&h->adj_twist, rv_rng_range(&h->rng, -8.0, 8.0), T);
        if (rv_rng_chance(&h->rng, 0.5)) rv_move_to(&h->adj_wrist, rv_rng_range(&h->rng, -6.0, 6.0), T * 0.9);
        h->next = t + rv_rng_lognormal(&h->rng, p->hand_interval_s, 0.5, 5.0, 60.0);
    }
    h->out_down = h->down.y;
    h->out_fwd = h->fwd.y;
    h->out_elbow = h->elbow.y + rv_move_pos(&h->adj_elbow);
    h->out_twist = h->twist.y + rv_move_pos(&h->adj_twist);
    h->out_curl = h->curl.y + rv_move_pos(&h->adj_curl);
    h->out_wrist = h->wrist.y + rv_move_pos(&h->adj_wrist);
}
