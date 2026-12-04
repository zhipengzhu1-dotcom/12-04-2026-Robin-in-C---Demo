/*
 * rv_alivetest - tests of Robin alive (rv_alive.h), headless.
 *
 *   rv_alivetest [NAME...] [--seconds T] [--phys-seconds T] [--phys-seeds N] [--ribbon-seconds T] [--ribbon-seeds N]
 *   rv_alivetest --list
 *
 * The tests have names (the table `tests` at the end of this file; --list prints it). With no
 * NAME every test runs, in the table's order: that is what build_view.bat runs. With names only
 * those run, still in the table's order; an unknown name runs nothing and exits 1.
 *
 * Layer 0 (random streams, springs, moves, easing), the support-polygon helpers, the expression
 * tables and action names, then the whole rig without physics: every action performed and
 * finished, planted feet that do not slide, the centre of mass inside the support while both feet
 * are down, joint ranges, finite poses, blinks and breaths at plausible rates, determinism (the
 * same seed gives the same poses bit for bit, two seeds differ), and the time per step. Then the
 * whole rig with the live physics rig: hands inside her and chain stretch per action.
 *
 * Exit code 0 when everything that ran passes, 1 otherwise.
 */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pmx_fs.h"
#include "robin_data.h"
#include "rv_alive.h"
#include "rv_alive_int.h"
#include "rv_alive_measure.h"
#include "rv_contact.h"
#include "rv_cross.h"
#include "rv_physrig.h"
#include "rv_rigmod.h"
#include "rv_scene.h"
#include "rv_sim.h"

static int g_fail;

/* the command line's options, passed to every test */
typedef struct Opts {
    double seconds;      /* --seconds: length of the director run (60) */
    double phys_seconds; /* --phys-seconds: length of each physics run (120) */
    int phys_seeds;      /* --phys-seeds: number of physics runs (3; 0 skips them) */
    double ribbon_seconds; /* --ribbon-seconds: length of each ribbon run (120) */
    int ribbon_seeds;    /* --ribbon-seeds: number of ribbon runs (3) */
} Opts;

static void check(int ok, const char *fmt, ...) {
    char line[1024];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    printf("%s  %s\n", ok ? "PASS" : "FAIL", line);
    if (!ok) g_fail++;
}

/* ------------------------------------------------------------------ layer 0 */

static void test_layer0(const Opts *o) {
    RvRng a, b, c;
    RvSpring s;
    RvMove m;
    RvNoise nz;
    double sum = 0.0, sq = 0.0, lo = 1.0, hi = 0.0, peak = 0.0, x;
    int i, same = 1, differ = 0, in_range = 1, mono = 1;
    (void)o;
    rv_rng_seed(&a, 7, 1);
    rv_rng_seed(&b, 7, 1);
    rv_rng_seed(&c, 7, 2);
    for (i = 0; i < 1000; i++) {
        uint64_t u = rv_rng_u64(&a), v = rv_rng_u64(&b), w = rv_rng_u64(&c);
        if (u != v) same = 0;
        if (u != w) differ = 1;
    }
    check(same && differ, "random streams: the same seed and stream repeat, another stream differs");
    for (i = 0; i < 20000; i++) {
        double u = rv_rng_uniform(&a), g = rv_rng_gauss(&a), l = rv_rng_lognormal(&a, 2.0, 0.5, 0.5, 9.0);
        if (u < lo) lo = u;
        if (u > hi) hi = u;
        sum += g;
        sq += g * g;
        if (!(u >= 0.0 && u < 1.0) || l < 0.5 || l > 9.0) in_range = 0;
    }
    sum /= 20000.0;
    sq = sqrt(sq / 20000.0 - sum * sum);
    check(in_range && lo < 0.001 && hi > 0.999, "uniform in [0, 1) (seen %.5f..%.5f), lognormal inside its clamps", lo, hi);
    check(fabs(sum) < 0.03 && fabs(sq - 1.0) < 0.03, "gauss: mean %.4f, sd %.4f over 20000 draws", sum, sq);
    rv_spring_set(&s, 0.0);
    for (i = 0; i < 240; i++) {
        x = rv_spring_step(&s, 1.0, 10.0, 1.0, RV_ALIVE_DT);
        if (x > peak) peak = x;
    }
    check(fabs(s.y - 1.0) < 1e-3 && peak <= 1.0 + 1e-9, "critically damped spring: reaches the target (%.6f after 2 s), never past it", s.y);
    rv_spring_set(&s, 0.0);
    peak = 0.0;
    for (i = 0; i < 240; i++) {
        x = rv_spring_step(&s, 1.0, 10.0, 0.4, RV_ALIVE_DT);
        if (x > peak) peak = x;
    }
    check(peak > 1.1 && fabs(s.y - 1.0) < 0.01, "underdamped spring (zeta 0.4): overshoots to %.3f and settles (%.4f)", peak, s.y);
    for (i = 1; i <= 100; i++)
        if (rv_minjerk(i / 100.0) < rv_minjerk((i - 1) / 100.0) || rv_smoothstep(i / 100.0) < rv_smoothstep((i - 1) / 100.0)) mono = 0;
    check(mono && rv_minjerk(0.0) == 0.0 && rv_minjerk(1.0) == 1.0 && fabs(rv_minjerk(0.5) - 0.5) < 1e-12 && rv_smoothstep(1.0) == 1.0,
          "minimum-jerk and smoothstep easing: 0 to 1, monotone, symmetric");
    rv_move_set(&m, 0.0);
    rv_move_to(&m, 2.0, 0.5);
    for (i = 0; i < 120; i++) rv_move_step(&m, RV_ALIVE_DT);
    check(fabs(rv_move_pos(&m) - 2.0) < 1e-9 && !rv_move_busy(&m), "minimum-jerk move: ends exactly at its target (%.9f)", rv_move_pos(&m));
    rv_rng_seed(&a, 3, 9);
    rv_noise_init(&nz, &a, 1.0, 1.0, 4.0);
    sum = sq = 0.0;
    for (i = 0; i < 120 * 600; i++) {
        x = rv_noise_step(&nz, &a, RV_ALIVE_DT);
        sum += x;
        sq += x * x;
    }
    sum /= 120.0 * 600.0;
    sq = sqrt(sq / (120.0 * 600.0) - sum * sum);
    check(fabs(sum) < 0.25 && sq > 0.6 && sq < 1.2, "smooth noise (sigma 1, tau 1 s) over 600 s: mean %.3f, sd %.3f", sum, sq);
}

/* ------------------------------------------------------------------ hull, tables, names */

static void test_tables(const Opts *o) {
    double pts[] = {0, 0, 2, 0, 2, 2, 0, 2, 1, 1, 0.5, 1.5}, hull[16], e[RV_AM_COUNT];
    int n = rv_alive_hull(pts, 6, hull), i, k, ok = 1;
    PmxError err;
    RvAlive *scratch = (RvAlive *)calloc(1, sizeof *scratch);
    (void)o;
    if (!scratch) {
        check(0, "tables: out of memory");
        return;
    }
    check(n == 4 && fabs(rv_alive_hull_dist(hull, n, 1.0, 1.0) - 1.0) < 1e-12 && fabs(rv_alive_hull_dist(hull, n, 3.0, 1.0) + 1.0) < 1e-12,
          "support hull: a square of 4 corners from 6 points, centre 1 inside, a point 1 outside at -1");
    for (i = 0; i < RV_EX_COUNT; i++) {
        rv_alive_expr_targets(i, 1.0, e);
        for (k = 0; k < RV_AM_COUNT; k++)
            if (!(e[k] >= 0.0 && e[k] <= 1.0)) ok = 0;
    }
    check(ok, "expressions: %d named sets, every morph weight in [0, 1]", RV_EX_COUNT);
    ok = 1;
    for (i = 1; i < RV_ACT_COUNT; i++)
        if (rv_alive_act_find(rv_alive_act_name(i)) != i || !strstr(rv_alive_act_list(), rv_alive_act_name(i))) ok = 0;
    check(ok, "actions: every name found and listed (%s)", rv_alive_act_list());
    memset(&err, 0, sizeof err);
    check(rv_alive_schedule_spec(scratch, "nosuch@1", &err) != 0 && rv_alive_schedule_spec(scratch, "hop", &err) != 0 &&
              rv_alive_schedule_spec(scratch, "hop@x", &err) != 0 && rv_alive_schedule_spec(scratch, "hop@-1", &err) != 0,
          "--act refuses an unknown name, a missing time, a bad time and a negative time");
    free(scratch);
}

/* ------------------------------------------------------------------ the whole rig */

typedef struct Run {
    RvScene scene;
    RvSim sim;
    RvAlive *a;
    RvAliveMeasure *m;
} Run;

static int run_init(Run *r, uint64_t seed, PmxError *err) {
    double look[3] = {0.0, 10.393, -44.867};
    memset(&r->scene, 0, sizeof r->scene);
    memset(&r->sim, 0, sizeof r->sim);
    r->a = (RvAlive *)calloc(1, sizeof *r->a);
    r->m = (RvAliveMeasure *)calloc(1, sizeof *r->m);
    if (!r->a || !r->m) {
        snprintf(err->message, sizeof err->message, "out of memory");
        return -1;
    }
    if (rv_scene_init_models(&r->scene, &robin_catalog, "body", err) != 0 || rv_sim_init(&r->sim, &r->scene, err) != 0 ||
        rv_alive_init(r->a, &r->sim.rig, NULL, seed, err) != 0 || rv_alive_measure_init(r->m, &r->sim.rig, err) != 0)
        return -1;
    rv_alive_set_look(r->a, look);
    r->sim.driver = rv_alive_drive;
    r->sim.driver_user = r->a;
    return 0;
}

static void run_free(Run *r) {
    rv_sim_free(&r->sim);
    rv_scene_free(&r->scene);
    free(r->a);
    free(r->m);
}

/* the rig at step k: driver, then the skeleton evaluated */
static void run_step(Run *r, long long k) {
    r->sim.time = (double)k * RV_ALIVE_DT;
    rv_alive_drive(&r->sim, r->a);
    rv_skel_begin(&r->sim.rig.models[r->sim.rig.main_model].skel);
}

static unsigned long long hash_pose(const RvAlive *a, unsigned long long h) {
    const unsigned char *p = (const unsigned char *)a->pose_q;
    size_t i, n = sizeof a->pose_q;
    for (i = 0; i < n; i++) h = (h ^ p[i]) * 1099511628211ULL;
    p = (const unsigned char *)a->pose_t;
    for (i = 0; i < sizeof a->pose_t; i++) h = (h ^ p[i]) * 1099511628211ULL;
    p = (const unsigned char *)a->morph_w;
    for (i = 0; i < sizeof a->morph_w; i++) h = (h ^ p[i]) * 1099511628211ULL;
    return h;
}

/* every action in turn on the whole rig, without physics */
static void test_actions(const Opts *o) {
    static const int act_order[] = {RV_ACT_HOP, RV_ACT_JUMP, RV_ACT_TWIRL, RV_ACT_LOOKBACK, RV_ACT_WAVE,
                                    RV_ACT_PEACE, RV_ACT_CHEEKS, RV_ACT_ARMUP, RV_ACT_LEAN, RV_ACT_TURN};
    Run r;
    PmxError err;
    RvAliveFrame f;
    RvAliveStats st;
    long long k, n;
    int i, s, seen[RV_ACT_COUNT], finite = 1, morph_ok = 1, nact = (int)(sizeof act_order / sizeof act_order[0]), all_seen = 1;
    double knee_max = 0.0, elbow_max = 0.0, yaw_end;
    (void)o;
    memset(&err, 0, sizeof err);
    memset(seen, 0, sizeof seen);
    /* every action in turn, the director off */
    if (run_init(&r, 1, &err) != 0) {
        check(0, "whole rig: %s", err.message);
        return;
    }
    rv_alive_set_director(r.a, 0);
    for (i = 0; i < nact; i++) rv_alive_schedule(r.a, act_order[i], 1.0 + 5.0 * i);
    n = (long long)((1.0 + 5.0 * nact + 1.0) / RV_ALIVE_DT);
    rv_alive_stats_init(&st, RV_ALIVE_DT);
    for (k = 0; k <= n; k++) {
        run_step(&r, k);
        rv_alive_measure_frame(r.m, r.a, &r.sim.rig, NULL, &f);
        rv_alive_stats_add(&st, &f);
        seen[r.a->act.id] = 1;
        for (i = 0; i < RV_AB_COUNT && finite; i++)
            for (s = 0; s < 4; s++)
                if (!isfinite(r.a->pose_q[i][s]) || (s < 3 && !isfinite(r.a->pose_t[i][s]))) finite = 0;
        for (i = 0; i < RV_AM_COUNT; i++)
            if (!(r.a->morph_w[i] >= 0.0 && r.a->morph_w[i] <= 1.0)) morph_ok = 0;
        for (s = 0; s < 2; s++) {
            if (f.joint[s][7] > knee_max) knee_max = f.joint[s][7];
            if (f.joint[s][2] > elbow_max) elbow_max = f.joint[s][2];
        }
    }
    for (i = 0; i < nact; i++)
        if (!seen[act_order[i]] || r.a->act.count[act_order[i]] != 1) all_seen = 0;
    check(all_seen && r.a->act.id == RV_ACT_NONE, "each of the %d actions performed once and finished (scheduled 5 s apart)", nact);
    check(r.a->jump.landings >= 5, "the hops, the jump and the look-back (out and back) land: %d landings", r.a->jump.landings);
    yaw_end = fmod(fabs(r.a->body_yaw), 360.0);
    check(yaw_end < 20.0 || yaw_end > 340.0, "after the hop, the twirl and the look-back she faces the viewer again (heading %.3f deg)",
          r.a->body_yaw);
    check(finite && morph_ok, "every pose finite, every morph weight in [0, 1]");
    check(st.drift[0] < 0.005 && st.drift[1] < 0.005, "planted feet do not slide: largest move of a planted ball L %.5f, R %.5f units",
          st.drift[0], st.drift[1]);
    check(st.margin_n > 0 && st.margin_min > 0.0, "centre of mass inside the support whenever both feet are down: min margin %.4f units",
          st.margin_min);
    check(knee_max < 156.0 && elbow_max < 152.0, "joint ranges: knee flexion at most %.1f deg, elbow at most %.1f deg", knee_max, elbow_max);
    check(st.max_height > 1.0 && st.max_height < 8.0, "flight: highest sole %.3f units above the floor", st.max_height);
    {
        /* a hand target passing by the shoulder once threw the upper arm 70 deg in one step (8000 deg/s) */
        double el = 0.0, eb = 0.0, wr = 0.0;
        for (s = 0; s < 2; s++) {
            if (st.jspeed_max[s][0] > el) el = st.jspeed_max[s][0];
            if (st.jspeed_max[s][2] > eb) eb = st.jspeed_max[s][2];
            if (st.jspeed_max[s][3] > wr) wr = st.jspeed_max[s][3];
        }
        check(el < 4000.0 && eb < 1500.0 && wr < 3000.0,
              "arms never snap: peak speeds upper-arm elevation %.0f, elbow %.0f, wrist %.0f deg/s (limits 4000, 1500, 3000)", el, eb, wr);
    }
    run_free(&r);
}

/* the director, the measurements over a longer run, timing */
static void test_director(const Opts *o) {
    Run r;
    PmxError err;
    RvAliveFrame f;
    RvAliveStats st;
    long long k, n;
    int i;
    double t0, seconds = o->seconds;
    memset(&err, 0, sizeof err);
    if (run_init(&r, 2, &err) != 0) {
        check(0, "whole rig: %s", err.message);
        return;
    }
    rv_alive_set_director(r.a, 1);
    n = (long long)(seconds / RV_ALIVE_DT);
    rv_alive_stats_init(&st, RV_ALIVE_DT);
    t0 = pmx_fs_seconds();
    for (k = 0; k <= n; k++) {
        run_step(&r, k);
        rv_alive_measure_frame(r.m, r.a, &r.sim.rig, NULL, &f);
        rv_alive_stats_add(&st, &f);
    }
    t0 = pmx_fs_seconds() - t0;
    {
        int acts = 0;
        for (i = 1; i < RV_ACT_COUNT; i++) acts += (int)st.actions[i];
        check(acts >= (int)(seconds / 12.0), "director: %d actions in %.0f s", acts, seconds);
    }
    check(st.drift[0] < 0.005 && st.drift[1] < 0.005 && st.margin_min > 0.0,
          "director run: planted balls move at most %.5f / %.5f units; centre of mass min margin %.4f", st.drift[0], st.drift[1],
          st.margin_min);
    {
        double per_min = (double)st.blinks * 60.0 / seconds, bp = st.breath_iv_n ? st.breath_iv_sum / (double)st.breath_iv_n : 0.0;
        check(per_min > 8.0 && per_min < 40.0, "blinks: %.1f per minute", per_min);
        check(bp > 2.4 && bp < 5.0, "breaths: mean period %.2f s", bp);
    }
    check(r.a->steps_timed > 0 && r.a->step_s / (double)r.a->steps_timed < 0.0005,
          "time per step: motion %.4f ms (whole loop with the skeleton and measuring %.4f ms)",
          r.a->step_s * 1000.0 / (double)r.a->steps_timed, t0 * 1000.0 / (double)(n + 1));
    run_free(&r);
}

/* the same seed gives the same poses bit for bit, another seed differs */
static void test_determinism(const Opts *o) {
    Run r;
    PmxError err;
    long long k;
    unsigned long long h[3] = {14695981039346656037ULL, 14695981039346656037ULL, 14695981039346656037ULL};
    uint64_t seeds[3] = {5, 5, 6};
    int j;
    (void)o;
    memset(&err, 0, sizeof err);
    for (j = 0; j < 3; j++) {
        if (run_init(&r, seeds[j], &err) != 0) {
            check(0, "whole rig: %s", err.message);
            return;
        }
        rv_alive_schedule(r.a, RV_ACT_TWIRL, 2.0);
        for (k = 0; k <= (long long)(12.0 / RV_ALIVE_DT); k++) {
            run_step(&r, k);
            h[j] = hash_pose(r.a, h[j]);
        }
        run_free(&r);
    }
    check(h[0] == h[1], "determinism: seed 5 twice, 12 s, every pose and morph weight bit for bit equal (hash %016llx)", h[0]);
    check(h[0] != h[2], "seeds 5 and 6 give different motion (hash %016llx vs %016llx)", h[0], h[2]);
}

/* ------------------------------------------------------------------ the ribbon */

/* The ribbon at the back of her waist after a turn: it swings, may wrap round her for a moment,
   and hangs behind her again within RIBBON_SETTLE s. It never comes to rest across her forearms
   or her front. Watched as a viewer would: from RIBBON_SETTLE s after any action that throws it
   about (a twirl, a quick turn, a look-back, a hop, a jump) ends until the next such action
   begins, no part of it stays in front of her (tape_front) or on an arm (tape_on_arm; it may
   hang over hands held behind her back) for RIBBON_REST s or more at a stretch. Shorter is not
   the ribbon coming to rest: a hand that pushes it aside touches it for a moment (about 0.06 s
   seen). Before the rig override was retuned it could lie across both forearms and then her
   waist for about 15 s after a quick turn (seed 1, director on, seen from bust height, 26 to
   40 s), and 6 s of that come 4 s after the turn. */
#define RIBBON_SETTLE 4.0
#define RIBBON_REST 0.5

static int throws_ribbon(int act) {
    return act == RV_ACT_HOP || act == RV_ACT_JUMP || act == RV_ACT_TWIRL || act == RV_ACT_TURN || act == RV_ACT_LOOKBACK;
}

typedef struct RibbonWatch {
    double settle_at;   /* the ribbon should hang behind her from this time on, until the next throw */
    int prev_action;
    long long watched;  /* steps where it should hang behind her */
    long long front, arm; /* of those: some of it in front of her, some of it on an arm */
    double worst_from, worst_len, run_from; /* the longest time it stayed out of place, and when it began */
    int in_run;
    int throws;         /* such actions seen */
} RibbonWatch;

static void ribbon_watch_init(RibbonWatch *w) {
    memset(w, 0, sizeof *w);
    w->prev_action = RV_ACT_NONE;
}

static void ribbon_watch_add(RibbonWatch *w, const RvAliveFrame *f) {
    int throwing = throws_ribbon(f->action), out;
    if (throwing && f->action != w->prev_action) w->throws++;
    if (!throwing && throws_ribbon(w->prev_action)) w->settle_at = f->t + RIBBON_SETTLE;
    w->prev_action = f->action;
    if (throwing || f->t < w->settle_at) {
        w->in_run = 0;
        return;
    }
    w->watched++;
    if (f->tape_front > 0.0) w->front++;
    if (f->tape_on_arm > 0) w->arm++;
    out = f->tape_front > 0.0 || f->tape_on_arm > 0;
    if (!out) {
        w->in_run = 0;
        return;
    }
    if (!w->in_run) w->in_run = 1, w->run_from = f->t;
    if (f->t - w->run_from + RV_SIM_STEP > w->worst_len) w->worst_len = f->t - w->run_from + RV_SIM_STEP, w->worst_from = w->run_from;
}

static void ribbon_check(const RibbonWatch *w, const char *view, int seed, double seconds) {
    check(w->watched > 0 && w->worst_len < RIBBON_REST,
          "ribbon, seed %d from %s, %.0f s, %d turns, look-backs, hops and jumps: hangs behind her %.0f s after each (%.0f s watched); "
          "in front of her %.2f s, on an arm %.2f s; longest out of place %.2f s from %.2f s (limit %.1f s)",
          seed, view, seconds, w->throws, RIBBON_SETTLE, (double)w->watched * RV_SIM_STEP, (double)w->front * RV_SIM_STEP,
          (double)w->arm * RV_SIM_STEP, w->worst_len, w->worst_from, RIBBON_REST);
}

/* the physics rig of the live scenes on a run made by run_init */
static int run_physics(Run *r, RvPhysRig *pr, int rigmods, PmxError *err) {
    RvPhysParams params;
    rv_phys_params_default(&params);
    rv_rigmod_params(&params, rigmods);
    if (rv_physrig_init(pr, &r->sim.rig, r->sim.rig.main_model, &params, err) != 0) return -1;
    rv_rigmod_apply(pr, rigmods);
    rv_sim_set_physics(&r->sim, pr);
    return 0;
}

/* ------------------------------------------------------------------ with the physics */

/* Limits. Contact: a hand vertex deeper than RV_STATS_CONTACT_OVER (0.1 units, 8 mm) inside her
   solid surface (skin, the stiff parts of the outfit, the other hand) in at most this share of the
   samples taken while each action (or the idle) is under way, and never deeper than CONTACT_MAX
   (2 cm; the first version's idle reached 0.72). Stretch: no chain of skinned simulated bones
   longer than its rest length by more than STRETCH_MAX. Every action stays under 40 % (the most
   is the ribbon in the quick turn, about 35 %; the look-back's hair under 20 %); the first
   version's air spin, measured the same way, reached 166-216 % in the hair and 224-343 % in the
   ribbon, its strands flung out straight. */
#define CONTACT_SHARE 0.06
#define CONTACT_MAX 0.25
#define STRETCH_MAX 0.50

static void test_physics(const Opts *o) {
    static const int order[] = {RV_ACT_HOP, RV_ACT_JUMP, RV_ACT_TWIRL, RV_ACT_LOOKBACK, RV_ACT_WAVE,
                                RV_ACT_PEACE, RV_ACT_CHEEKS, RV_ACT_ARMUP, RV_ACT_LEAN, RV_ACT_TURN};
    const int nact = (int)(sizeof order / sizeof order[0]);
    const double seconds = o->phys_seconds;
    const int seeds = o->phys_seeds;
    static RvAliveStats tot;
    double peak_turn[RV_ACT_COUNT];
    int deep_seed[RV_ACT_COUNT] = {0};
    int seed, i, k;
    if (seeds <= 0) return;
    memset(&tot, 0, sizeof tot);
    memset(peak_turn, 0, sizeof peak_turn);
    for (seed = 1; seed <= seeds; seed++) {
        Run r;
        PmxError err;
        RvPhysParams params;
        static RvPhysRig pr;
        static RvContact ct;
        static RvAliveStats st;
        RvAliveFrame f;
        RibbonWatch rw;
        long long n, kk, ck = (long long)(0.1 / RV_SIM_STEP + 0.5);
        const float *pos;
        double yaw_prev = 0.0;
        memset(&err, 0, sizeof err);
        if (run_init(&r, (uint64_t)seed, &err) != 0) {
            check(0, "physics run: %s", err.message);
            return;
        }
        rv_phys_params_default(&params);
        rv_rigmod_params(&params, RV_RIGMOD_ALL);
        if (rv_physrig_init(&pr, &r.sim.rig, r.sim.rig.main_model, &params, &err) != 0 ||
            rv_contact_init(&ct, r.sim.rig.models[r.sim.rig.main_model].model, &err) != 0) {
            check(0, "physics run: %s", err.message);
            run_free(&r);
            return;
        }
        rv_rigmod_apply(&pr, RV_RIGMOD_ALL);
        rv_sim_set_physics(&r.sim, &pr);
        /* every action once, in an order drawn from the seed, then the director */
        rv_alive_set_director(r.a, 0);
        {
            int ord[16], j, t;
            uint64_t h = (uint64_t)seed * 0x9E3779B97F4A7C15ULL;
            for (i = 0; i < nact; i++) ord[i] = order[i];
            for (i = nact - 1; i > 0; i--) {
                h ^= h >> 29, h *= 0xBF58476D1CE4E5B9ULL, h ^= h >> 32;
                j = (int)(h % (uint64_t)(i + 1));
                t = ord[i], ord[i] = ord[j], ord[j] = t;
            }
            for (i = 0; i < nact; i++) rv_alive_schedule(r.a, ord[i], 1.0 + 5.5 * i);
        }
        rv_alive_preroll(r.a, &r.sim, 0.0);
        rv_alive_stats_init(&st, RV_SIM_STEP);
        ribbon_watch_init(&rw);
        n = (long long)(seconds / RV_SIM_STEP + 1e-6);
        pos = r.sim.poses[r.sim.rig.main_model].positions;
        for (kk = 0; kk <= n; kk++) {
            if (kk > 0) rv_sim_step(&r.sim);
            if (kk == 0) {
                rv_alive_drive(&r.sim, r.a);
                rv_skel_begin(&r.sim.rig.models[r.sim.rig.main_model].skel);
            }
            if ((double)kk * RV_SIM_STEP > 1.0 + 5.5 * nact + 2.0) rv_alive_set_director(r.a, 1);
            rv_alive_measure_frame(r.m, r.a, &r.sim.rig, &pr, &f);
            rv_alive_stats_add(&st, &f);
            ribbon_watch_add(&rw, &f);
            if (kk > 0) {
                double d = f.body_yaw - yaw_prev;
                while (d > 180.0) d -= 360.0;
                while (d < -180.0) d += 360.0;
                if (fabs(d) / RV_SIM_STEP > peak_turn[f.action] && f.action >= 0 && f.action < RV_ACT_COUNT) peak_turn[f.action] = fabs(d) / RV_SIM_STEP;
            }
            yaw_prev = f.body_yaw;
            if (kk % ck == 0) {
                RvContactFrame cf;
                rv_sim_write_poses(&r.sim);
                rv_contact_measure(&ct, pos, &cf);
                rv_alive_stats_contact(&st, f.action, f.t, &cf);
            }
        }
        check(st.drift[0] < 0.005 && st.drift[1] < 0.005, "seed %d with the physics, every action and the director, %.0f s: planted balls move at most %.5f / %.5f units", seed,
              seconds, st.drift[0], st.drift[1]);
        ribbon_check(&rw, "full body", seed, seconds);
        for (i = 0; i < RV_ACT_COUNT; i++) {
            tot.contact_n[i] += st.contact_n[i];
            tot.contact_over[i][0] += st.contact_over[i][0];
            if (st.contact_max[i][0] > tot.contact_max[i][0]) {
                tot.contact_max[i][0] = st.contact_max[i][0];
                tot.contact_t[i][0] = st.contact_t[i][0];
                deep_seed[i] = seed;
            }
            for (k = 0; k < RV_CHAIN_CLASSES; k++)
                if (st.stretch_act[i][k] > tot.stretch_act[i][k]) tot.stretch_act[i][k] = st.stretch_act[i][k];
        }
        rv_contact_free(&ct);
        rv_physrig_free(&pr);
        run_free(&r);
    }
    for (i = 0; i < RV_ACT_COUNT; i++) {
        const char *nm = i == RV_ACT_NONE ? "idle" : rv_alive_act_name(i);
        double share = tot.contact_n[i] ? (double)tot.contact_over[i][0] / (double)tot.contact_n[i] : 0.0, smax = 0.0;
        if (tot.contact_n[i] == 0) {
            check(0, "%s: no contact samples", nm);
            continue;
        }
        check(share <= CONTACT_SHARE && tot.contact_max[i][0] <= CONTACT_MAX,
              "hands inside her during %-8s (%d seeds, %lld samples): %4.1f %% deeper than %.2f (limit %.0f %%), deepest %.3f (limit %.2f; seed %d at %.1f s)",
              nm, seeds, tot.contact_n[i], 100.0 * share, RV_STATS_CONTACT_OVER, 100.0 * CONTACT_SHARE, tot.contact_max[i][0], CONTACT_MAX, deep_seed[i],
              tot.contact_t[i][0]);
        for (k = 0; k < RV_CHAIN_CLASSES; k++)
            if (tot.stretch_act[i][k] > smax) smax = tot.stretch_act[i][k];
        check(smax <= STRETCH_MAX, "chains during %-8s: stretch hair %.0f, skirt %.0f, ribbon %.0f, other %.0f %% (limit %.0f %%); peak turn %.0f deg/s", nm,
              100.0 * tot.stretch_act[i][0], 100.0 * tot.stretch_act[i][1], 100.0 * tot.stretch_act[i][2], 100.0 * tot.stretch_act[i][3], 100.0 * STRETCH_MAX,
              peak_turn[i]);
    }
}

/* ------------------------------------------------------------------ hands at rest */

/* Every pose of the hand-pose table held in each hand with the live physics rig, the other hand in
   a partner pose, as rv_alivedump --hold-hands holds them: the surface of each forearm and hand
   against the rest of her, counted as robin_oracle/judge_hands.py counts it (rv_cross). A hand that
   rests on her rests on the surface: under HELD_CROSS_MAX crossings per sample with her clothes,
   face and ornaments in every pose (hair is judged by eye), and for the hand at her cheek with her
   hair as well. The hands set out for the held pose when the run starts, so the samples begin once
   they have had HELD_SETTLE seconds to get there. */
#define HELD_CROSS_MAX 10
#define HELD_SETTLE 1.0
#define HELD_SECONDS 3.0
#define HELD_EVERY 0.5
#define HELD_POSES_MAX 64

/* the partner poses are the ones the idle and the actions pair them with */
static const char *const held_pairs[][2] = {
    {"clasp_top", "clasp_under"}, {"clasp_under", "clasp_top"}, {"together", "together"}, {"spin_in", "spin_in"}, {"behind", "behind"},
    {"penguin", "penguin"},       {"gattsu", "gattsu"},         {"banzai", "banzai"},     {"tada", "tada"},       {"backswing", "backswing"},
    {"cheek", "low"},             {"low", "cheek"},             {"chest", "low"},         {"low", "chest"},       {"chin", "low"},
    {"low", "chin"},              {"hip", "low"},               {"low", "hip"},           {"mouth", "low"},       {"low", "mouth"},
    {"wave", "peace"},            {"peace", "wave"},            {"peace_side", "armup"},  {"armup", "peace_side"}, {"cheek", "cheek"},
};

static void test_held(const Opts *o) {
    const int np = rv_alive_hand_pose_count(), npairs = (int)(sizeof held_pairs / sizeof held_pairs[0]);
    int worst[HELD_POSES_MAX][2][2]; /* per pose and hand: crossings in the worst sample, without and with hair */
    int i, s, p, cheek = rv_alive_hand_pose_find("cheek"), covered = 1;
    double t0 = pmx_fs_seconds();
    static RvPhysRig pr;
    static RvCross cx;
    PmxError err;
    (void)o;
    memset(&err, 0, sizeof err);
    if (np > HELD_POSES_MAX) {
        check(0, "held hand poses: %d poses, more than %d", np, HELD_POSES_MAX);
        return;
    }
    for (p = 0; p < np; p++)
        for (s = 0; s < 2; s++) worst[p][s][0] = worst[p][s][1] = -1;
    for (i = 0; i < npairs; i++) {
        Run r;
        int pose[2] = {rv_alive_hand_pose_find(held_pairs[i][0]), rv_alive_hand_pose_find(held_pairs[i][1])};
        long long n = (long long)(HELD_SECONDS / RV_SIM_STEP + 1e-6), every = (long long)(HELD_EVERY / RV_SIM_STEP + 0.5), k;
        long long settle = (long long)(HELD_SETTLE / RV_SIM_STEP + 0.5);
        const float *pos;
        if (pose[0] < 0 || pose[1] < 0) {
            check(0, "held hand poses: no pose \"%s\" or \"%s\"", held_pairs[i][0], held_pairs[i][1]);
            return;
        }
        if (run_init(&r, 1, &err) != 0 || run_physics(&r, &pr, RV_RIGMOD_ALL, &err) != 0 || (i == 0 && rv_cross_init(&cx, r.sim.rig.models[r.sim.rig.main_model].model, &err) != 0)) {
            check(0, "held hand poses: %s", err.message);
            run_free(&r);
            return;
        }
        rv_alive_hold_hands(r.a, pose[0], pose[1]);
        rv_alive_preroll(r.a, &r.sim, 0.0);
        pos = r.sim.poses[r.sim.rig.main_model].positions;
        for (k = 0; k <= n; k++) {
            if (k > 0) rv_sim_step(&r.sim);
            if (k == 0) {
                rv_alive_drive(&r.sim, r.a);
                rv_skel_begin(&r.sim.rig.models[r.sim.rig.main_model].skel);
            }
            if (k >= settle && k % every == 0) {
                RvCrossFrame cf;
                rv_sim_write_poses(&r.sim);
                rv_cross_measure(&cx, pos, &cf);
                for (s = 0; s < 2; s++) {
                    int body = cf.n[s][RV_CROSS_FACE] + cf.n[s][RV_CROSS_BODY], all = body + cf.n[s][RV_CROSS_HAIR];
                    if (body > worst[pose[s]][s][0]) worst[pose[s]][s][0] = body;
                    if (all > worst[pose[s]][s][1]) worst[pose[s]][s][1] = all;
                }
            }
        }
        rv_physrig_free(&pr);
        run_free(&r);
    }
    rv_cross_free(&cx);
    for (p = 0; p < np; p++) {
        int wb = worst[p][0][0] > worst[p][1][0] ? worst[p][0][0] : worst[p][1][0];
        int wa = worst[p][0][1] > worst[p][1][1] ? worst[p][0][1] : worst[p][1][1];
        if (worst[p][0][0] < 0 || worst[p][1][0] < 0) {
            covered = 0;
            continue;
        }
        check(wb < HELD_CROSS_MAX, "held hand pose %-10s: worst sample %3d crossings with her clothes, face and ornaments (left hand %d, right %d; limit %d); hair %d",
              rv_alive_hand_pose_name(p), wb, worst[p][0][0], worst[p][1][0], HELD_CROSS_MAX, wa - wb);
        if (p == cheek)
            check(wa < HELD_CROSS_MAX, "held hand pose %-10s: worst sample %3d crossings with her hair, face and clothes (left hand %d, right %d; limit %d)",
                  rv_alive_hand_pose_name(p), wa, worst[p][0][1], worst[p][1][1], HELD_CROSS_MAX);
    }
    check(covered, "held hand poses: every pose of the table held in each hand (%d pairs, %.0f s)", npairs, pmx_fs_seconds() - t0);
}

/* Seeds 1..--ribbon-seeds, --ribbon-seconds each (120), the director on from the start as in the
   window, with the live physics rig, watched from bust height: she looks at the camera of
   robin_view --eye 0,16.4,-18, whose coordinates are floats (the run is chaotic enough that
   16.4 and 16.4f part ways within seconds). The full-body view is watched by the physics test. */
static void test_ribbon(const Opts *o) {
    static const double bust[3] = {0.0, (double)16.4f, -18.0};
    int seed;
    for (seed = 1; seed <= o->ribbon_seeds; seed++) {
        Run r;
        PmxError err;
        static RvPhysRig pr;
        RvAliveFrame f;
        RibbonWatch w;
        long long kk, n = (long long)(o->ribbon_seconds / RV_SIM_STEP + 1e-6);
        memset(&err, 0, sizeof err);
        if (run_init(&r, (uint64_t)seed, &err) != 0 || run_physics(&r, &pr, RV_RIGMOD_ALL, &err) != 0) {
            check(0, "ribbon run: %s", err.message);
            return;
        }
        rv_alive_set_director(r.a, 1);
        rv_alive_set_look(r.a, bust);
        rv_alive_preroll(r.a, &r.sim, 0.0);
        ribbon_watch_init(&w);
        for (kk = 0; kk <= n; kk++) {
            if (kk > 0) rv_sim_step(&r.sim);
            if (kk == 0) {
                rv_alive_drive(&r.sim, r.a);
                rv_skel_begin(&r.sim.rig.models[r.sim.rig.main_model].skel);
            }
            rv_alive_measure_frame(r.m, r.a, &r.sim.rig, &pr, &f);
            ribbon_watch_add(&w, &f);
        }
        ribbon_check(&w, "bust height", seed, o->ribbon_seconds);
        rv_physrig_free(&pr);
        run_free(&r);
    }
}

/* ------------------------------------------------------------------ the tests by name */

/* Every test, in the order a full run takes them. A new test is a function and a row here. */
static const struct {
    const char *name;
    void (*run)(const Opts *o);
    const char *what;
} tests[] = {
    {"layer0", test_layer0, "random streams, springs, minimum-jerk moves, easing, smooth noise"},
    {"tables", test_tables, "support hull, expression tables, action names, --act refusals"},
    {"actions", test_actions, "every action once on the whole rig, no physics: feet, balance, joint ranges, flight, arm speeds"},
    {"director", test_director, "the director for --seconds (60) on the whole rig, no physics: blinks, breaths, time per step"},
    {"determinism", test_determinism, "the same seed twice gives the same poses bit for bit, another seed differs"},
    {"physics", test_physics, "--phys-seeds (3) runs of --phys-seconds (120) with the live physics rig: contact, stretch (slow)"},
    {"ribbon", test_ribbon, "--ribbon-seeds (3) runs of --ribbon-seconds (120) from bust height: the ribbon hangs behind her after turns (slow)"},
    {"held", test_held, "every hand pose of the table held in each hand with the live physics rig: crossings with clothes, face, hair"},
};
#define TEST_COUNT ((int)(sizeof tests / sizeof tests[0]))

static void list_tests(FILE *out) {
    int k;
    for (k = 0; k < TEST_COUNT; k++) fprintf(out, "%-12s %s\n", tests[k].name, tests[k].what);
}

static int alivetest_main(int argc, char **argv) {
    Opts o;
    int i, k, named = 0, chosen[TEST_COUNT];
    o.seconds = 60.0;
    o.phys_seconds = 120.0;
    o.phys_seeds = 3;
    o.ribbon_seconds = 120.0;
    o.ribbon_seeds = 3;
    memset(chosen, 0, sizeof chosen);
    for (i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--seconds") == 0 && i + 1 < argc) {
            o.seconds = atof(argv[++i]);
        } else if (strcmp(argv[i], "--phys-seconds") == 0 && i + 1 < argc) {
            o.phys_seconds = atof(argv[++i]);
        } else if (strcmp(argv[i], "--phys-seeds") == 0 && i + 1 < argc) {
            o.phys_seeds = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--ribbon-seconds") == 0 && i + 1 < argc) {
            o.ribbon_seconds = atof(argv[++i]);
        } else if (strcmp(argv[i], "--ribbon-seeds") == 0 && i + 1 < argc) {
            o.ribbon_seeds = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--list") == 0) {
            list_tests(stdout);
            return 0;
        } else if (argv[i][0] != '-') {
            for (k = 0; k < TEST_COUNT && strcmp(argv[i], tests[k].name) != 0; k++) {}
            if (k == TEST_COUNT) {
                fprintf(stderr, "rv_alivetest: no test is named \"%s\"; the tests are:\n", argv[i]);
                list_tests(stderr);
                return 1;
            }
            chosen[k] = 1;
            named = 1;
        } else {
            fprintf(stderr, "usage: rv_alivetest [NAME...] [--seconds T (60)] [--phys-seconds T (120)] [--phys-seeds N (3; 0: skip the physics runs)]\n"
                            "                    [--ribbon-seconds T (120)] [--ribbon-seeds N (3)]\n"
                            "       rv_alivetest --list\n");
            return 1;
        }
    }
    for (k = 0, i = 0; k < TEST_COUNT; k++)
        if (!named || chosen[k]) tests[k].run(&o), i++;
    if (named)
        printf("alivetest: %s (%d of %d tests)\n", g_fail ? "FAILED" : "all passed", i, TEST_COUNT);
    else
        printf("%s\n", g_fail ? "alivetest: FAILED" : "alivetest: all passed");
    return g_fail ? 1 : 0;
}

PMX_DEFINE_UTF8_MAIN(alivetest_main)
