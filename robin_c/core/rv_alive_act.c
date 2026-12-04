/*
 * rv_alive_act.c - layer 2 of Robin alive: named expressions, the idle style, the actions and the
 * director (see rv_alive.h). Each step it fills one RvCtl of targets for layer 3 and asks layer 3
 * for jumps; it never touches bones.
 *
 * Nothing here is a clip. A pose is a parameter set (where each palm goes, how the hand is turned,
 * a finger shape, a lean, an expression); an action is a few phases, each setting targets and how
 * stiff the followers are, with every length, size, side and variant drawn from the seed when the
 * action starts. The snap of a move comes from layer 3's underdamped followers (overshoot, settle),
 * the flight from gravity.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rv_alive_int.h"

/* ------------------------------------------------------------------ expressions */

typedef struct MorphW {
    int m;
    double w;
} MorphW;

typedef struct ExprDef {
    const char *name;
    int n;
    MorphW mw[6];
} ExprDef;

/* Morph mixes. Rest already carries a faint smile in the model, so "rest" is warm, not blank. Her
   fringe covers much of her right eye from the front, so the one-eyed expressions favour her left. */
static const ExprDef expr_tab[RV_EX_COUNT] = {
    {"rest", 2, {{RV_AM_CORNER_UP, 0.2}, {RV_AM_BROW_SMILE, 0.15}}},
    {"soft", 3, {{RV_AM_CORNER_UP, 0.7}, {RV_AM_BROW_SMILE, 0.5}, {RV_AM_LOWER_LID_UP, 0.3}}},
    {"smile", 4, {{RV_AM_WA, 0.45}, {RV_AM_CORNER_UP, 0.6}, {RV_AM_BROW_SMILE, 0.6}, {RV_AM_LOWER_LID_UP, 0.35}}},
    {"grin", 4, {{RV_AM_WA, 0.8}, {RV_AM_BROW_SMILE, 0.7}, {RV_AM_LOWER_LID_UP, 0.4}, {RV_AM_BROW_UP, 0.2}}},
    {"joy", 3, {{RV_AM_SMILE_EYES, 1.0}, {RV_AM_WA, 0.7}, {RV_AM_BROW_SMILE, 0.8}}},
    {"wink_l", 4, {{RV_AM_WINK2_L, 1.0}, {RV_AM_WA, 0.5}, {RV_AM_BROW_SMILE, 0.5}, {RV_AM_CORNER_UP, 0.3}}},
    {"wink_r", 4, {{RV_AM_WINK2_R, 1.0}, {RV_AM_WA, 0.5}, {RV_AM_BROW_SMILE, 0.5}, {RV_AM_CORNER_UP, 0.3}}},
    {"surprise", 3, {{RV_AM_WIDE, 1.0}, {RV_AM_BROW_UP, 0.8}, {RV_AM_O, 0.6}}},
    {"pout", 5, {{RV_AM_MOUTH_NARROW, 0.9}, {RV_AM_U, 0.45}, {RV_AM_BROW_ANGRY, 0.6}, {RV_AM_CORNER_DOWN, 0.5}, {RV_AM_JITO, 0.25}}},
    {"tease", 4, {{RV_AM_JITO, 0.6}, {RV_AM_CORNER_UP, 0.9}, {RV_AM_BROW_SMILE, 0.3}, {RV_AM_MOUTH_WIDE, 0.3}}},
    {"shy", 5, {{RV_AM_BROW_SAD, 0.4}, {RV_AM_LOWER_LID_UP, 0.4}, {RV_AM_CORNER_UP, 0.35}, {RV_AM_U, 0.12}, {RV_AM_SMILE_EYES, 0.3}}},
    {"excited", 4, {{RV_AM_WIDE, 0.35}, {RV_AM_WA, 0.85}, {RV_AM_BROW_UP, 0.5}, {RV_AM_CORNER_UP, 0.4}}},
};

const char *rv_alive_expr_name(int id) {
    return id >= 0 && id < RV_EX_COUNT ? expr_tab[id].name : "?";
}

void rv_alive_expr_targets(int expr, double amt, double out[RV_AM_COUNT]) {
    int k;
    memset(out, 0, sizeof(double) * RV_AM_COUNT);
    if (expr < 0 || expr >= RV_EX_COUNT) expr = RV_EX_REST;
    amt = rv_clamp(amt, 0.0, 1.0);
    for (k = 0; k < expr_tab[RV_EX_REST].n; k++) out[expr_tab[RV_EX_REST].mw[k].m] += (1.0 - amt) * expr_tab[RV_EX_REST].mw[k].w;
    for (k = 0; k < expr_tab[expr].n; k++) out[expr_tab[expr].mw[k].m] += amt * expr_tab[expr].mw[k].w;
}

/* ------------------------------------------------------------------ actions: names, scheduling */

static const char *const act_names[RV_ACT_COUNT] = {"none", "hop", "jump", "twirl", "lookback", "wave", "peace", "cheeks", "armup", "lean", "turn"};

const char *rv_alive_act_name(int id) {
    return id >= 0 && id < RV_ACT_COUNT ? act_names[id] : "?";
}

int rv_alive_act_find(const char *name) {
    int i;
    for (i = 1; i < RV_ACT_COUNT; i++)
        if (strcmp(name, act_names[i]) == 0) return i;
    return -1;
}

const char *rv_alive_act_list(void) {
    return "hop, jump, twirl, lookback, wave, peace, cheeks, armup, lean, turn";
}

int rv_alive_schedule(RvAlive *a, int id, double t) {
    RvAct *s = &a->act;
    int i;
    if (id <= RV_ACT_NONE || id >= RV_ACT_COUNT || s->queue_n >= (int)(sizeof s->queue_t / sizeof s->queue_t[0])) return -1;
    for (i = s->queue_n; i > 0 && s->queue_t[i - 1] > t; i--) { /* keep the queue in time order */
        s->queue_t[i] = s->queue_t[i - 1];
        s->queue_id[i] = s->queue_id[i - 1];
    }
    s->queue_t[i] = t;
    s->queue_id[i] = id;
    s->queue_n++;
    return 0;
}

int rv_alive_schedule_spec(RvAlive *a, const char *spec, PmxError *err) {
    char name[32];
    const char *at = strchr(spec, '@');
    char *end;
    double t;
    int id;
    size_t n = at ? (size_t)(at - spec) : 0;
    if (!at || n == 0 || n >= sizeof name) {
        snprintf(err->message, sizeof err->message, "--act wants NAME@SECONDS, got \"%s\"", spec);
        return -1;
    }
    memcpy(name, spec, n);
    name[n] = '\0';
    id = rv_alive_act_find(name);
    if (id < 0) {
        snprintf(err->message, sizeof err->message, "--act: no action \"%s\" (actions: %s)", name, rv_alive_act_list());
        return -1;
    }
    t = strtod(at + 1, &end);
    if (end == at + 1 || *end != '\0' || !(t >= 0.0 && t < 1e6)) {
        snprintf(err->message, sizeof err->message, "--act: bad time in \"%s\"", spec);
        return -1;
    }
    if (rv_alive_schedule(a, id, t) != 0) {
        snprintf(err->message, sizeof err->message, "--act: too many scheduled actions");
        return -1;
    }
    return 0;
}

void rv_alive_set_director(RvAlive *a, int on) {
    a->act.director = on ? 1 : 0;
    if (on && a->act.next < a->t) a->act.next = a->t + 1.0;
}

/* ------------------------------------------------------------------ hand poses */

/* All for her left hand, in rest-model coordinates riding on the anchor; the right hand mirrors x.
   pos is the palm's centre on its skin. A pose with contact has its hand slid along the palm (or
   the back of the hand) until it rests on her body or her other hand, wherever the table put it
   (layer 3), so a resting hand neither sinks in nor hovers. Her hands always have a home: at her
   chin or cheek, at her chest, clasped low, held together at the chest, behind her back. */
typedef struct HandPose {
    int anchor;
    double pos[3], fdir[3], palm[3], pole[3];
    int fingers;
    int contact;
} HandPose;

enum {
    HP_CLASP_TOP, HP_CLASP_UNDER, HP_TOGETHER, HP_CHEST, HP_CHEEK, HP_CHIN, HP_MOUTH, HP_PENGUIN, HP_HIP,
    HP_GATTSU, HP_WAVE, HP_PEACE, HP_PEACE_SIDE, HP_ARMUP, HP_BANZAI, HP_TADA, HP_BACKSWING, HP_SPIN_IN, HP_BEHIND,
    HP_LOW, HP_COUNT
};

static const HandPose hand_poses[HP_COUNT] = {
    /* clasped low in front: this hand over the back of the other, both palms toward her, fingers
       down and across */
    {RV_ANCHOR_PELVIS, {-0.30, 12.05, -2.35}, {-0.60, -0.70, -0.38}, {0.0, -0.48, 0.88}, {1.0, -0.4, 0.5}, RV_FING_CUP, RV_TOUCH_PALM},
    /* the hand under it, its palm on the front of her skirt, the thumb laid along the fingers (spread,
       it went into her skirt) */
    {RV_ANCHOR_PELVIS, {0.32, 11.95, -1.85}, {-0.50, -0.75, -0.43}, {0.0, -0.50, 0.86}, {1.0, -0.4, 0.5}, RV_FING_CUP, RV_TOUCH_PALM},
    /* both hands held together at the chest, palm to palm, fingers up, a little out from her (closer,
       the forearms dipped into her waist and its brooch as she came down from a hop) */
    {RV_ANCHOR_CHEST, {0.10, 14.45, -2.40}, {-0.05, 0.82, -0.57}, {-1.0, -0.05, 0.0}, {1.0, -0.9, 0.3}, RV_FING_FLAT, RV_TOUCH_NONE},
    /* a hand resting on her chest, below the bow, fingers up toward the other shoulder; the palm
       turned in a little toward the middle of her chest and the thumb folded under it, so the hand
       lies on the curve of her chest piece with nothing pressed into it, and stays on it when her
       chest bounces as she lands from a hop (the look-back) */
    {RV_ANCHOR_CHEST, {0.35, 14.70, -1.85}, {-0.45, 0.82, 0.35}, {-0.38, -0.53, 0.75}, {0.9, -1.0, 0.2}, RV_FING_LAY, RV_TOUCH_PALM},
    /* the hand along her jaw, the palm under it, the fingertips on the cheek below the eye and
       turned out toward the ear under the fringe (her fringe hangs over the cheek to the height of
       her mouth), the elbow out at her side. The fingertips touch; the palm does not rest. */
    {RV_ANCHOR_HEAD, {0.45, 16.05, -1.00}, {0.55, 0.82, 0.15}, {-0.39, 0.09, 0.92}, {1.0, -0.7, -0.2}, RV_FING_TUCK, RV_TOUCH_NONE},
    /* a finger to the chin, the forearm rising past the outside of the chest from the elbow at her
       side (up the middle it would have to pass through her chest) */
    {RV_ANCHOR_HEAD, {0.40, 15.85, -1.38}, {-0.55, 0.72, 0.42}, {-0.74, -0.66, 0.11}, {0.6, -1.0, -0.3}, RV_FING_POINT, RV_TOUCH_NONE},
    /* a hand over her mouth (surprise, a laugh), fingers up and across the lips */
    {RV_ANCHOR_HEAD, {0.45, 16.22, -1.30}, {-0.66, 0.75, -0.05}, {0.0, 0.05, 1.0}, {0.5, -1.0, -0.2}, RV_FING_SOFT, RV_TOUCH_PALM},
    /* penguin hands: down at the sides, flicked out */
    {RV_ANCHOR_PELVIS, {2.75, 11.95, -0.35}, {0.75, -0.60, -0.25}, {0.15, -0.95, 0.25}, {0.3, 0.2, 1.0}, RV_FING_SOFT, RV_TOUCH_NONE},
    /* hand on the hip, fingers forward, the palm on the skirt where it leaves the waist, the thumb
       laid along the fingers (spread, it went into her skirt) */
    {RV_ANCHOR_PELVIS, {1.83, 12.45, -0.20}, {0.15, -0.30, -0.94}, {-0.86, -0.50, 0.0}, {1.0, 0.15, 0.6}, RV_FING_CUP, RV_TOUCH_NONE},
    /* fist at the chest ("yatta") */
    {RV_ANCHOR_CHEST, {1.15, 14.25, -2.15}, {0.0, 0.75, -0.66}, {-0.95, 0.0, -0.30}, {0.8, -1.0, 0.3}, RV_FING_FIST, RV_TOUCH_NONE},
    /* raised to wave, palm to the viewer */
    {RV_ANCHOR_CHEST, {2.30, 17.50, -1.10}, {0.12, 0.99, -0.05}, {0.0, 0.0, -1.0}, {1.0, -0.8, 0.4}, RV_FING_OPEN, RV_TOUCH_NONE},
    /* V sign beside the eye */
    {RV_ANCHOR_HEAD, {1.35, 17.30, -1.10}, {-0.30, 0.95, 0.0}, {0.10, 0.0, -1.0}, {1.0, -1.0, 0.1}, RV_FING_PEACE, RV_TOUCH_NONE},
    /* V sign on its side, framing the eye */
    {RV_ANCHOR_HEAD, {1.30, 17.50, -1.05}, {-0.95, 0.30, 0.0}, {0.0, 0.0, -1.0}, {1.0, -0.6, 0.2}, RV_FING_PEACE, RV_TOUCH_NONE},
    /* one arm straight up, out past her halo (over her head the arm swept through it) */
    {RV_ANCHOR_CHEST, {2.30, 20.60, -0.60}, {0.15, 0.99, 0.0}, {-0.90, 0.14, -0.41}, {1.0, 0.0, 0.6}, RV_FING_FIST, RV_TOUCH_NONE},
    /* both arms up and open, up in front of the side hair and out past her halo */
    {RV_ANCHOR_CHEST, {2.50, 20.20, -1.30}, {0.30, 0.95, 0.0}, {0.05, 0.0, -1.0}, {1.0, 0.0, 0.5}, RV_FING_OPEN, RV_TOUCH_NONE},
    /* arms open, "ta-da" */
    {RV_ANCHOR_CHEST, {3.30, 14.80, -1.30}, {0.90, 0.35, -0.25}, {0.05, 0.35, -0.94}, {0.3, -1.0, 0.6}, RV_FING_OPEN, RV_TOUCH_NONE},
    /* swung back before a jump */
    {RV_ANCHOR_PELVIS, {2.30, 11.60, 1.50}, {0.10, -0.90, 0.40}, {-0.90, 0.0, 0.30}, {0.3, 0.3, 1.0}, RV_FING_SOFT, RV_TOUCH_NONE},
    /* drawn in for a spin: hands together at the breastbone */
    {RV_ANCHOR_CHEST, {0.10, 14.30, -2.05}, {0.0, 0.90, -0.43}, {-1.0, 0.0, 0.0}, {1.0, -1.0, 0.2}, RV_FING_FLAT, RV_TOUCH_NONE},
    /* behind the back, side by side, the backs of the hands at her skirt where it leaves the waist,
       held just off it (slid on to her, the knuckles went into the skirt; and the hands' collision
       bodies push the skirt, which closer in folded round them) */
    {RV_ANCHOR_PELVIS, {0.70, 12.10, 2.07}, {-0.12, -0.97, 0.20}, {0.12, 0.19, 0.97}, {0.7, -0.2, 1.0}, RV_FING_SOFT, RV_TOUCH_NONE},
    /* low at the side, the palm just clear of the skirt */
    {RV_ANCHOR_PELVIS, {3.25, 10.70, -0.30}, {0.45, -0.89, -0.05}, {-0.89, -0.45, 0.05}, {0.6, 0.0, 1.0}, RV_FING_SOFT, RV_TOUCH_NONE},
};

static const char *const hand_pose_names[HP_COUNT] = {
    "clasp_top", "clasp_under", "together", "chest", "cheek", "chin", "mouth", "penguin", "hip", "gattsu",
    "wave", "peace", "peace_side", "armup", "banzai", "tada", "backswing", "spin_in", "behind", "low"};

int rv_alive_hand_pose_count(void) {
    return HP_COUNT;
}

const char *rv_alive_hand_pose_name(int id) {
    return id >= 0 && id < HP_COUNT ? hand_pose_names[id] : "?";
}

int rv_alive_hand_pose_find(const char *name) {
    int i;
    for (i = 0; i < HP_COUNT; i++)
        if (strcmp(name, hand_pose_names[i]) == 0) return i;
    return -1;
}

void rv_alive_hold_hands(RvAlive *a, int left, int right) {
    a->act.hold[0] = left >= 0 && left < HP_COUNT ? left : -1;
    a->act.hold[1] = right >= 0 && right < HP_COUNT ? right : -1;
    if (a->act.hold[0] < 0 || a->act.hold[1] < 0) a->act.hold[0] = a->act.hold[1] = -1;
}

/* side 0: left hand, 1: right hand. jit: small offset of this instance (left-hand axes). */
static void set_hand(RvCtl *c, int side, int pose, const double jit[3]) {
    const HandPose *h = &hand_poses[pose];
    RvArmCtl *o = &c->arm[side];
    double m = side ? -1.0 : 1.0, d[3] = {0.0, 0.0, 0.0}, jn = 0.0, nn = 0.0;
    int i;
    /* hands that hold each other move as one: no jitter of their own, or they would slide apart
       or into each other */
    o->joined = pose == HP_CLASP_TOP || pose == HP_CLASP_UNDER || pose == HP_TOGETHER || pose == HP_SPIN_IN || pose == HP_BEHIND;
    if (o->joined || pose == HP_CHEEK) jit = NULL; /* fingertips on her cheek: any offset takes them into her face or off it */
    if (jit) { /* the offset moves the hand across its palm, never toward or away from what the palm
                  faces: a hand on her or just clear of her stays so */
        for (i = 0; i < 3; i++) {
            jn += jit[i] * h->palm[i];
            nn += h->palm[i] * h->palm[i];
        }
        for (i = 0; i < 3; i++) d[i] = jit[i] - (nn > 1e-12 ? jn / nn : 0.0) * h->palm[i];
    }
    o->anchor = h->anchor;
    for (i = 0; i < 3; i++) {
        double k = i == 0 ? m : 1.0;
        o->pos[i] = k * (h->pos[i] + d[i]);
        o->fdir[i] = k * h->fdir[i];
        o->palm[i] = k * h->palm[i];
        o->pole[i] = k * h->pole[i];
    }
    o->fingers = h->fingers;
    o->contact = h->contact;
    o->pose = pose;
}

/* turn a hand target's directions about an axis (left-hand axes, before mirroring is irrelevant
   because it is applied to the stored, already mirrored target) */
static void rot_dir(double v[3], const double axis[3], double ang_deg) {
    double q[4], o[3];
    rv_q_from_axis_angle(q, axis, ang_deg * 3.14159265358979323846 / 180.0);
    rv_q_rotate(o, q, v);
    memcpy(v, o, sizeof o);
}

static void set_follow(RvCtl *c, int side, double omega, double zeta) {
    if (side < 0 || side == 0) {
        c->hand_omega[0] = omega;
        c->hand_zeta[0] = zeta;
    }
    if (side < 0 || side == 1) {
        c->hand_omega[1] = omega;
        c->hand_zeta[1] = zeta;
    }
}

/* ------------------------------------------------------------------ idle style */

enum { IDLE_CLASP, IDLE_TOGETHER, IDLE_CHEST, IDLE_CHEEK, IDLE_CHIN, IDLE_HIP, IDLE_BEHIND, IDLE_COUNT };

typedef struct IdlePose {
    int first, other;     /* hand poses: the chosen hand, the other */
    double lean, bounce, tilt;
    double weight;        /* relative chance */
} IdlePose;

static const IdlePose idle_poses[IDLE_COUNT] = {
    {HP_CLASP_TOP, HP_CLASP_UNDER, -3.0, 0.6, 1.0, 1.4},
    {HP_TOGETHER, HP_TOGETHER, -4.0, 0.7, 0.9, 0.8},
    {HP_CHEST, HP_LOW, -2.0, 0.4, 1.2, 1.0},
    {HP_CHEEK, HP_LOW, -2.0, 0.3, 1.6, 0.7},
    {HP_CHIN, HP_LOW, -1.0, 0.2, 1.2, 0.6},
    {HP_HIP, HP_LOW, 0.0, 0.5, 1.2, 0.35},
    {HP_BEHIND, HP_BEHIND, -7.0, 0.5, 1.0, 1.0},
};

static const int idle_exprs[] = {RV_EX_SOFT, RV_EX_SOFT, RV_EX_SOFT, RV_EX_SMILE, RV_EX_SMILE, RV_EX_SMILE, RV_EX_GRIN, RV_EX_JOY,
                                 RV_EX_SHY, RV_EX_WINK_L};

static int pick_weighted(RvRng *r, const double *w, int n, int not_a, int not_b) {
    double sum = 0.0, u;
    int i;
    for (i = 0; i < n; i++)
        if (i != not_a && i != not_b) sum += w[i];
    if (sum <= 0.0) return 0;
    u = rv_rng_uniform(r) * sum;
    for (i = 0; i < n; i++) {
        if (i == not_a || i == not_b) continue;
        if (u < w[i]) return i;
        u -= w[i];
    }
    return n - 1;
}

static void idle_new_pose(RvAlive *a, int force) {
    RvAct *s = &a->act;
    double w[IDLE_COUNT];
    int i, k, prev = s->idle_pose;
    for (i = 0; i < IDLE_COUNT; i++) w[i] = idle_poses[i].weight;
    s->idle_pose = pick_weighted(&s->rng, w, IDLE_COUNT, force ? -1 : prev, -1);
    s->idle_side = rv_rng_chance(&s->rng, 0.5) ? 1 : -1;
    for (i = 0; i < 2; i++)
        for (k = 0; k < 3; k++) s->idle_jit[i][k] = rv_rng_range(&s->rng, -0.08, 0.08);
    s->idle_pose_next = a->t + rv_rng_lognormal(&s->rng, a->p.idle_pose_s, 0.45, 2.0, 15.0);
}

static void idle_new_expr(RvAlive *a) {
    RvAct *s = &a->act;
    int n = (int)(sizeof idle_exprs / sizeof idle_exprs[0]), e, tries = 0;
    do e = idle_exprs[(int)(rv_rng_uniform(&s->rng) * n) % n];
    while (e == s->idle_expr && ++tries < 4);
    s->idle_expr = e;
    /* the strong ones are brief */
    s->idle_expr_next = a->t + (e == RV_EX_JOY || e == RV_EX_WINK_L || e == RV_EX_POUT || e == RV_EX_GRIN
                                    ? rv_rng_range(&s->rng, 0.7, 1.6)
                                    : rv_rng_lognormal(&s->rng, a->p.idle_expr_s, 0.5, 1.2, 10.0));
}

/* the idle stance and life: the base every action builds on */
static void idle_ctl(RvAlive *a, RvCtl *c) {
    RvAct *s = &a->act;
    const RvAliveParams *p = &a->p;
    const IdlePose *ip = &idle_poses[s->idle_pose];
    int first = s->idle_side > 0 ? 0 : 1;
    memset(c, 0, sizeof *c);
    c->pel[1] = -p->pelvis_drop;
    c->lean[1] = -p->lean_deg + ip->lean;
    c->head[1] = p->head_pitch_deg;
    c->head[2] = s->idle_tilt_side * p->head_tilt_deg * ip->tilt;
    if (s->idle_pose == IDLE_CHEEK) c->head[2] = (first == 0 ? 1.0 : -1.0) * p->head_tilt_deg * ip->tilt;
    c->body_omega = p->body_omega_idle;
    c->body_zeta = p->body_zeta_idle;
    set_hand(c, first, ip->first, s->idle_jit[first]);
    set_hand(c, 1 - first, ip->other, s->idle_jit[1 - first]);
    set_follow(c, -1, p->hand_omega_idle, p->hand_zeta_idle);
    c->knee_in[0] = c->knee_in[1] = p->knee_in_deg;
    c->expr = s->idle_expr;
    c->expr_amt = 1.0;
    c->reach = p->viewer_reach_deg;
    c->bounce = s->idle_bounce * ip->bounce;
    c->weight = -1.0;
    if (s->hold[0] >= 0) { /* a held pose, for looking at it */
        set_hand(c, 0, s->hold[0], NULL);
        set_hand(c, 1, s->hold[1], NULL);
        c->expr = RV_EX_SMILE;
        c->head[2] = 0.0;
        if ((s->hold[0] == HP_CHEEK) != (s->hold[1] == HP_CHEEK)) /* one hand at her cheek: her head tilts as in the idle */
            c->head[2] = (s->hold[0] == HP_CHEEK ? 1.0 : -1.0) * p->head_tilt_deg * idle_poses[IDLE_CHEEK].tilt;
        return;
    }
    if (s->id != RV_ACT_NONE) return; /* an action is on: its own gaze, not the idle mood's */
    if (s->idle_pose == IDLE_CHIN && s->idle_expr != RV_EX_POUT) { /* thinking: eyes up and aside */
        c->gaze_off[0] = -s->idle_side * 14.0;
        c->gaze_off[1] = 9.0;
    }
    if (s->idle_expr == RV_EX_SHY) { /* shy: eyes down and aside, head down a little */
        c->gaze_off[0] = s->idle_side * 12.0;
        c->gaze_off[1] = -10.0;
        c->head[1] -= 4.0;
    }
}

static void idle_step(RvAlive *a) {
    RvAct *s = &a->act;
    if (a->t >= s->idle_pose_next) idle_new_pose(a, 0);
    if (a->t >= s->idle_expr_next) idle_new_expr(a);
    if (a->t >= s->idle_tilt_next) {
        if (rv_rng_chance(&s->rng, 0.6)) s->idle_tilt_side = -s->idle_tilt_side;
        s->idle_tilt_next = a->t + rv_rng_lognormal(&s->rng, 4.0, 0.5, 1.5, 12.0);
    }
    if (a->t >= s->idle_bounce_next) {
        s->idle_bounce = rv_rng_chance(&s->rng, 0.7) ? rv_rng_range(&s->rng, 0.6, 1.0) : 0.0;
        s->idle_bounce_next = a->t + rv_rng_lognormal(&s->rng, 6.0, 0.5, 2.0, 20.0);
    }
}

/* ------------------------------------------------------------------ actions */

static int jump_busy(const RvAlive *a) {
    int ph = a->jump.phase;
    return ph == RV_JUMP_CROUCH || ph == RV_JUMP_PUSH || ph == RV_JUMP_AIR || ph == RV_JUMP_LAND || a->turn.phase == RV_TURN_WIND ||
           a->turn.phase == RV_TURN_TURN;
}

static void act_end(RvAlive *a) {
    RvAct *s = &a->act;
    s->last[2] = s->last[1];
    s->last[1] = s->last[0];
    s->last[0] = s->id;
    s->id = RV_ACT_NONE;
    s->phase = 0;
    s->t_phase = 0.0;
    if (s->director) s->next = a->t + rv_rng_lognormal(&s->rng, a->p.director_gap_s, 0.45, 1.2, 9.0);
    /* back to the idle with a fresh pose and expression now and then */
    if (rv_rng_chance(&s->rng, 0.5)) idle_new_pose(a, 0);
    if (rv_rng_chance(&s->rng, 0.6)) idle_new_expr(a);
}

static void next_phase(RvAct *s) {
    s->phase++;
    s->t_phase = 0.0;
}

static int wink_expr(RvRng *r) {
    return rv_rng_chance(r, 0.7) ? RV_EX_WINK_L : RV_EX_WINK_R;
}

/* the viewer's direction from her heading (deg; + toward her right), and whether there is one */
static double viewer_rel_yaw(const RvAlive *a) {
    return a->gaze.viewer_yaw;
}

static void jump_hop(RvAlive *a, double crouch, double tc, double apex, double yaw, int kick) {
    RvAct *s = &a->act;
    RvJumpReq q;
    memset(&q, 0, sizeof q);
    q.crouch = crouch;
    q.t_crouch = tc;
    q.t_push = rv_rng_range(&s->rng, 0.09, 0.12);
    q.apex = apex;
    q.tuck_up = rv_rng_range(&s->rng, 0.5, 1.1);
    q.tuck_back = rv_rng_range(&s->rng, 0.4, 0.9);
    q.kick = kick;
    q.point_deg = rv_rng_range(&s->rng, 15.0, 30.0);
    q.yaw = yaw;
    q.absorb = rv_rng_range(&s->rng, 0.35, 0.55);
    q.new_stance = rv_rng_chance(&s->rng, 0.5);
    rv_alive_jump(a, &q);
}

static void act_begin(RvAlive *a, int id) {
    RvAct *s = &a->act;
    RvRng *r = &s->rng;
    RvJumpReq q;
    int i, k;
    if (s->id != RV_ACT_NONE) { /* replaced: count it as done */
        s->last[2] = s->last[1];
        s->last[1] = s->last[0];
        s->last[0] = s->id;
    }
    memset(s->dur, 0, sizeof s->dur);
    memset(s->v, 0, sizeof s->v);
    s->id = id;
    s->phase = 0;
    s->t_phase = 0.0;
    s->t_act = 0.0;
    s->side = rv_rng_chance(r, 0.5) ? 1 : -1;
    s->variant = 0;
    s->count[id]++;
    for (i = 0; i < 2; i++)
        for (k = 0; k < 3; k++) s->jit[i][k] = rv_rng_range(r, -0.07, 0.07);
    memset(&q, 0, sizeof q);
    switch (id) {
    case RV_ACT_HOP: {
        double vy = viewer_rel_yaw(a), yaw = rv_clamp(0.7 * vy, -10.0, 10.0) + rv_rng_range(r, -10.0, 10.0); /* drifting back toward the viewer */
        if (fabs(vy) > 40.0) yaw = rv_clamp(vy, -150.0, 150.0); /* hop round to face the viewer */
        s->variant = (int)(rv_rng_uniform(r) * 3.0);             /* 0 hands together, 1 penguin, 2 banzai */
        s->v[0] = rv_rng_chance(r, 0.3) ? 2.0 : 1.0;              /* hops */
        s->v[1] = (double)(rv_rng_chance(r, 0.5) ? RV_EX_GRIN : rv_rng_chance(r, 0.5) ? RV_EX_JOY : RV_EX_EXCITED);
        s->dur[1] = rv_rng_range(r, 0.5, 1.0);
        jump_hop(a, rv_rng_range(r, 0.35, 0.55), rv_rng_range(r, 0.12, 0.18), rv_rng_range(r, 0.6, 1.2), yaw,
                 rv_rng_chance(r, 0.7) ? 3 : (rv_rng_chance(r, 0.5) ? 1 : 2));
        break;
    }
    case RV_ACT_JUMP:
        s->variant = (int)(rv_rng_uniform(r) * 3.0); /* 0 both arms up, 1 one arm up, 2 star */
        s->v[1] = (double)(rv_rng_chance(r, 0.5) ? HP_GATTSU : HP_TOGETHER); /* landing hands */
        s->dur[1] = rv_rng_range(r, 0.7, 1.1);
        q.crouch = rv_rng_range(r, 1.0, 1.35);
        q.t_crouch = rv_rng_range(r, 0.24, 0.32);
        q.t_push = rv_rng_range(r, 0.13, 0.16);
        q.apex = rv_rng_range(r, 2.4, 3.4);
        q.tuck_up = rv_rng_range(r, 1.8, 2.6);
        q.tuck_back = rv_rng_range(r, 1.0, 1.5);
        q.kick = 3;
        q.point_deg = rv_rng_range(r, 30.0, 45.0);
        q.yaw = rv_rng_chance(r, 0.4) ? rv_rng_range(r, -20.0, 20.0) : 0.0;
        q.absorb = rv_rng_range(r, 0.9, 1.25);
        q.new_stance = 1;
        rv_alive_jump(a, &q);
        break;
    case RV_ACT_TWIRL: { /* on the ball of the foot on the side she turns to */
        RvTurnReq t;
        memset(&t, 0, sizeof t);
        s->variant = (int)(rv_rng_uniform(r) * 3.0); /* the finish: 0 hands together, 1 ta-da, 2 V sign and wink */
        s->v[1] = (double)wink_expr(r);
        s->dur[1] = rv_rng_range(r, 1.1, 1.6);       /* the finish held while skirt and hair settle */
        t.steps = 0;
        t.foot = s->side > 0 ? 1 : 0;
        t.yaw = s->side * 360.0;
        t.wind = rv_rng_range(r, 18.0, 26.0);
        t.t_wind = rv_rng_range(r, 0.38, 0.46);
        t.t_turn = rv_rng_range(r, 1.15, 1.3);
        t.rise = rv_rng_range(r, 28.0, 34.0);
        t.lift = rv_rng_range(r, 1.5, 1.9);
        t.t_settle = 0.45;
        s->v[0] = t.wind;
        if (rv_alive_turn(a, &t) != 0) s->id = RV_ACT_NONE;
        break;
    }
    case RV_ACT_TURN: { /* a quick turn in four small steps, the foot on the side she turns to first */
        RvTurnReq t;
        memset(&t, 0, sizeof t);
        s->variant = rv_rng_chance(r, 0.6) ? 0 : 1; /* the finish: 0 hands together and a tilt, 1 a hand to the cheek */
        s->dur[1] = rv_rng_range(r, 0.8, 1.2);
        t.steps = 4;
        t.foot = s->side > 0 ? 1 : 0;
        t.yaw = s->side * 360.0;
        t.wind = rv_rng_range(r, 8.0, 14.0);
        t.t_wind = 0.2;
        t.t_turn = rv_rng_range(r, 1.05, 1.2);
        t.rise = 14.0;
        t.lift = rv_rng_range(r, 0.35, 0.5);
        t.t_settle = 0.35;
        s->v[0] = t.wind;
        if (rv_alive_turn(a, &t) != 0) s->id = RV_ACT_NONE;
        break;
    }
    case RV_ACT_LOOKBACK:
        s->v[0] = s->side * rv_rng_range(r, 105.0, 130.0); /* the turn */
        s->v[1] = (double)(rv_rng_chance(r, 0.5) ? wink_expr(r) : rv_rng_chance(r, 0.5) ? RV_EX_TEASE : RV_EX_SMILE);
        s->variant = rv_rng_chance(r, 0.6) ? 0 : 1; /* 0 hands behind, 1 a hand at the cheek */
        s->dur[1] = rv_rng_range(r, 1.2, 1.8);
        s->dur[3] = rv_rng_range(r, 0.4, 0.7);
        jump_hop(a, rv_rng_range(r, 0.35, 0.45), rv_rng_range(r, 0.14, 0.18), rv_rng_range(r, 0.8, 1.1), s->v[0], 3);
        break;
    case RV_ACT_WAVE:
        s->v[0] = (double)(3 + (int)(rv_rng_uniform(r) * 3.0)); /* cycles */
        s->v[1] = rv_rng_range(r, 2.4, 3.2);                     /* Hz */
        s->v[2] = rv_rng_range(r, 18.0, 28.0);                   /* deg */
        s->variant = (int)(rv_rng_uniform(r) * 3.0);             /* other hand: hip, paw, low */
        s->dur[0] = rv_rng_range(r, 0.22, 0.30);
        s->dur[1] = s->v[0] / s->v[1];
        s->dur[2] = rv_rng_range(r, 0.2, 0.35);
        s->dur[3] = 0.3;
        break;
    case RV_ACT_PEACE:
        s->v[1] = (double)wink_expr(r);
        s->variant = rv_rng_chance(r, 0.65) ? 0 : 1;             /* V up, V on its side */
        s->v[2] = (double)(rv_rng_chance(r, 0.5) ? HP_HIP : HP_CHEST);
        s->dur[0] = rv_rng_range(r, 0.08, 0.12);
        s->dur[1] = rv_rng_range(r, 0.16, 0.22);
        s->dur[2] = rv_rng_range(r, 1.0, 1.6);
        s->dur[3] = 0.3;
        break;
    case RV_ACT_CHEEKS:
        s->v[0] = (double)(rv_rng_chance(r, 0.6) ? RV_EX_JOY : RV_EX_SHY);
        s->v[1] = rv_rng_range(r, 1.0, 1.4); /* sway Hz */
        s->v[2] = rv_rng_range(r, 6.0, 10.0); /* sway deg */
        s->dur[0] = 0.25;
        s->dur[1] = (double)(2 + (int)(rv_rng_uniform(r) * 2.0)) / s->v[1];
        s->dur[2] = 0.3;
        s->dur[3] = 0.3;
        break;
    case RV_ACT_ARMUP:
        s->variant = rv_rng_chance(r, 0.4) ? RV_FING_POINT : rv_rng_chance(r, 0.6) ? RV_FING_FIST : RV_FING_OPEN;
        s->v[1] = (double)(rv_rng_chance(r, 0.6) ? HP_HIP : HP_GATTSU);
        s->v[2] = rv_rng_range(r, 12.0, 20.0); /* heel raise */
        s->v[3] = (double)(rv_rng_chance(r, 0.5) ? RV_EX_GRIN : RV_EX_EXCITED);
        s->dur[0] = rv_rng_range(r, 0.12, 0.16);
        s->dur[1] = 0.2;
        s->dur[2] = rv_rng_range(r, 0.8, 1.2);
        s->dur[3] = 0.35;
        break;
    case RV_ACT_LEAN:
        s->v[0] = rv_rng_range(r, 14.0, 20.0);
        s->v[1] = (double)(rv_rng_chance(r, 0.35) ? RV_EX_TEASE : rv_rng_chance(r, 0.55) ? RV_EX_SMILE : wink_expr(r));
        s->v[2] = rv_rng_range(r, 10.0, 18.0);
        s->variant = rv_rng_chance(r, 0.6) ? 0 : 1; /* hands behind, clasped in front */
        s->dur[0] = rv_rng_range(r, 0.4, 0.55);
        s->dur[1] = rv_rng_range(r, 1.2, 1.9);
        s->dur[2] = 0.4;
        break;
    default:
        break;
    }
}

void rv_alive_trigger(RvAlive *a, int id) {
    if (id <= RV_ACT_NONE || id >= RV_ACT_COUNT) return;
    if (jump_busy(a)) {
        a->act.pending = id;
        return;
    }
    act_begin(a, id);
}

/* the phases of each action: targets on top of the idle base in c */
static void act_run(RvAlive *a, RvCtl *c, double dt) {
    RvAct *s = &a->act;
    const RvJump *j = &a->jump;
    int me = s->side > 0 ? 0 : 1, other = 1 - me;
    double sd = s->side; /* +1: her left */
    s->t_phase += dt;
    s->t_act += dt;
    switch (s->id) {
    case RV_ACT_HOP:
        if (s->phase == 0) {
            c->gaze_lock = 1;
            if (j->phase == RV_JUMP_CROUCH) {
                c->lean[1] = -6.0;
                c->head[1] -= 3.0;
                c->expr = RV_EX_SMILE;
                c->bounce = 0.0;
            } else if (j->phase == RV_JUMP_PUSH || j->phase == RV_JUMP_AIR || j->phase == RV_JUMP_LAND) {
                int hp = s->variant == 0 ? HP_TOGETHER : s->variant == 1 ? HP_PENGUIN : HP_BANZAI;
                set_hand(c, 0, hp, s->jit[0]);
                set_hand(c, 1, hp, s->jit[1]);
                set_follow(c, -1, 15.0, 0.6);
                c->lean[1] = j->phase == RV_JUMP_LAND ? -5.0 : 2.0;
                c->head[1] += 4.0;
                c->expr = (int)s->v[1];
                c->bounce = 0.0;
            } else if (s->v[0] > 1.5) { /* a second hop from the landing */
                s->v[0] = 1.0;
                jump_hop(a, rv_rng_range(&s->rng, 0.25, 0.4), rv_rng_range(&s->rng, 0.08, 0.12), rv_rng_range(&s->rng, 0.5, 0.9),
                         rv_rng_range(&s->rng, -10.0, 10.0), 3);
            } else {
                next_phase(s);
            }
        } else {
            /* landed: a hand to her mouth for a laugh, or both together at the chest */
            if (s->variant == 1) {
                set_hand(c, me, HP_MOUTH, s->jit[me]);
                set_hand(c, other, HP_LOW, s->jit[other]);
            } else {
                set_hand(c, 0, HP_TOGETHER, s->jit[0]);
                set_hand(c, 1, HP_TOGETHER, s->jit[1]);
            }
            c->expr = (int)s->v[1] == RV_EX_EXCITED ? RV_EX_GRIN : (int)s->v[1];
            c->head[2] = sd * 9.0;
            if (s->t_phase >= s->dur[1]) act_end(a);
        }
        break;
    case RV_ACT_JUMP:
        if (s->phase == 0) {
            c->gaze_lock = 1;
            c->bounce = 0.0;
            if (j->phase == RV_JUMP_CROUCH) {
                set_hand(c, 0, HP_BACKSWING, s->jit[0]);
                set_hand(c, 1, HP_BACKSWING, s->jit[1]);
                set_follow(c, -1, 12.0, 0.8);
                c->lean[1] = -14.0;
                c->head[1] -= 4.0;
                c->expr = RV_EX_EXCITED;
            } else if (j->phase == RV_JUMP_PUSH || j->phase == RV_JUMP_AIR) {
                if (s->variant == 0) {
                    set_hand(c, 0, HP_BANZAI, s->jit[0]);
                    set_hand(c, 1, HP_BANZAI, s->jit[1]);
                } else if (s->variant == 1) {
                    set_hand(c, me, HP_ARMUP, s->jit[me]);
                    set_hand(c, other, HP_GATTSU, s->jit[other]);
                } else {
                    set_hand(c, 0, HP_TADA, s->jit[0]);
                    set_hand(c, 1, HP_TADA, s->jit[1]);
                    c->arm[0].pos[1] += 2.2;
                    c->arm[1].pos[1] += 2.2;
                }
                set_follow(c, -1, 16.0, 0.55);
                c->lean[1] = 4.0;
                c->head[1] += 6.0;
                c->expr = j->phase == RV_JUMP_AIR && j->t > 0.3 * j->t_air_exp ? RV_EX_JOY : RV_EX_EXCITED;
            } else if (j->phase == RV_JUMP_LAND) {
                set_hand(c, 0, (int)s->v[1], s->jit[0]);
                set_hand(c, 1, (int)s->v[1], s->jit[1]);
                set_follow(c, -1, 16.0, 0.6);
                c->lean[1] = -10.0;
                c->expr = RV_EX_JOY;
            } else {
                next_phase(s);
            }
        } else {
            set_hand(c, 0, (int)s->v[1], s->jit[0]);
            set_hand(c, 1, (int)s->v[1], s->jit[1]);
            c->expr = RV_EX_GRIN;
            c->head[2] = sd * 8.0;
            if (s->t_phase >= s->dur[1]) act_end(a);
        }
        break;
    case RV_ACT_TWIRL:
    case RV_ACT_TURN: {
        const RvTurn *tu = &a->turn;
        int twirl = s->id == RV_ACT_TWIRL;
        c->gaze_lock = 1;
        if (s->phase == 0) {
            c->bounce = 0.0;
            if (tu->phase == RV_TURN_WIND) { /* the wind-up: hips the other way, a little dip, arms open */
                c->yaw = -sd * s->v[0];
                c->pel[1] -= twirl ? 0.3 : 0.15;
                c->lean[0] = -sd * 6.0;
                if (twirl) {
                    set_hand(c, 0, HP_TADA, s->jit[0]);
                    set_hand(c, 1, HP_TADA, s->jit[1]);
                    c->arm[0].pos[1] -= 1.2;
                    c->arm[1].pos[1] -= 1.2;
                    set_follow(c, -1, 10.0, 0.8);
                } else {
                    set_hand(c, 0, HP_TOGETHER, s->jit[0]);
                    set_hand(c, 1, HP_TOGETHER, s->jit[1]);
                }
                c->expr = RV_EX_SMILE;
            } else if (tu->phase == RV_TURN_TURN) { /* round: arms gathered in, up on the ball */
                set_hand(c, 0, twirl ? HP_SPIN_IN : HP_TOGETHER, s->jit[0]);
                set_hand(c, 1, twirl ? HP_SPIN_IN : HP_TOGETHER, s->jit[1]);
                set_follow(c, -1, twirl ? 12.0 : 14.0, 0.75);
                c->pel[1] += twirl ? 0.25 : 0.0;
                c->lean[0] = sd * 4.0;
                c->head[1] += 3.0;
                c->expr = RV_EX_JOY;
                /* the head goes round with her: following the viewer to the last moment and then
                   whipping round (a dancer's spotting) flings the hair harder than it can follow */
                c->reach = 1.0;
                c->gaze_lock = 0;
            } else {
                next_phase(s);
            }
        }
        if (s->phase == 1) { /* the finish, held */
            if (twirl && s->variant == 1) {
                set_hand(c, 0, HP_TADA, s->jit[0]);
                set_hand(c, 1, HP_TADA, s->jit[1]);
                c->expr = RV_EX_GRIN;
            } else if (twirl && s->variant == 2) {
                set_hand(c, me, HP_PEACE, s->jit[me]);
                set_hand(c, other, HP_HIP, s->jit[other]);
                c->expr = (int)s->v[1];
            } else if (!twirl && s->variant == 1) {
                set_hand(c, me, HP_CHEEK, s->jit[me]);
                set_hand(c, other, HP_LOW, s->jit[other]);
                c->expr = RV_EX_JOY;
            } else {
                set_hand(c, 0, HP_TOGETHER, s->jit[0]);
                set_hand(c, 1, HP_TOGETHER, s->jit[1]);
                c->expr = RV_EX_SMILE;
            }
            c->head[2] = sd * 10.0;
            c->lean[2] = sd * 3.0;
            set_follow(c, -1, 14.0, 0.6);
            if (s->t_phase >= s->dur[1]) act_end(a);
        }
        break;
    }
    case RV_ACT_LOOKBACK:
        c->gaze_lock = 1;
        c->reach = 179.0;
        if (s->phase == 0 || s->phase == 2) {
            c->bounce = 0.0;
            if (s->variant == 0) {
                set_hand(c, 0, HP_BEHIND, s->jit[0]);
                set_hand(c, 1, HP_BEHIND, s->jit[1]);
            } else { /* in the hop no hand rests on the face: the head turns faster than a hand can follow */
                set_hand(c, other, HP_CHEST, s->jit[other]);
                set_hand(c, me, HP_BEHIND, s->jit[me]);
            }
            set_follow(c, -1, 14.0, 0.7);
            if (j->phase == RV_JUMP_CROUCH) c->expr = RV_EX_SMILE;
            if (!jump_busy(a) && s->t_phase > 0.05) next_phase(s); /* landed: hold the look back, or settle */
        } else if (s->phase == 1) {
            double tw = rv_clamp(-s->v[0], -140.0, 140.0);
            if (s->variant == 0) {
                set_hand(c, 0, HP_BEHIND, s->jit[0]);
                set_hand(c, 1, HP_BEHIND, s->jit[1]);
            } else { /* the far hand to its cheek: the near cheek turns toward its own shoulder, out of reach */
                set_hand(c, other, HP_CHEEK, s->jit[other]);
                set_hand(c, me, HP_BEHIND, s->jit[me]);
            }
            c->lean[0] = 0.30 * tw;  /* chest turned back toward the viewer */
            c->pel_rot[0] = 0.14 * tw;
            c->lean[1] = -3.0;
            c->head[2] = (tw > 0 ? -1.0 : 1.0) * 8.0;
            c->expr = (int)s->v[1];
            if (s->t_phase >= s->dur[1]) { /* hop back round to the front */
                next_phase(s);
                jump_hop(a, rv_rng_range(&s->rng, 0.3, 0.4), rv_rng_range(&s->rng, 0.12, 0.16), rv_rng_range(&s->rng, 0.7, 1.0),
                         -s->v[0], 3);
            }
        } else {
            c->expr = RV_EX_SOFT;
            if (s->t_phase >= s->dur[3]) act_end(a);
        }
        break;
    case RV_ACT_WAVE: {
        int oh = s->variant == 0 ? HP_HIP : s->variant == 1 ? HP_CHEST : HP_LOW;
        c->gaze_lock = 1;
        if (s->phase <= 2) {
            set_hand(c, me, HP_WAVE, s->jit[me]);
            set_hand(c, other, oh, s->jit[other]);
            set_follow(c, me, s->phase == 0 ? 16.0 : 24.0, s->phase == 0 ? 0.6 : 0.5);
            c->head[2] = sd * 8.0;
            c->lean[2] = -sd * 3.0;
            c->expr = s->phase == 0 ? RV_EX_GRIN : RV_EX_SMILE;
            c->bounce = 0.5;
        }
        if (s->phase == 1) {
            double ph = 2.0 * 3.14159265358979323846 * s->v[1] * s->t_phase, env = rv_smoothstep(s->t_phase / 0.15);
            double sw = env * sin(ph), zax[3] = {0.0, 0.0, 1.0};
            RvArmCtl *ac = &c->arm[me];
            ac->pos[0] += sd * 0.32 * sw;
            rot_dir(ac->fdir, zax, -sd * s->v[2] * sw);
            rot_dir(ac->palm, zax, -sd * s->v[2] * sw);
            c->expr = sw > 0.0 ? RV_EX_GRIN : RV_EX_SMILE;
        }
        if (s->t_phase >= s->dur[s->phase]) {
            if (s->phase >= 3)
                act_end(a);
            else
                next_phase(s);
        }
        break;
    }
    case RV_ACT_PEACE:
        c->gaze_lock = 1;
        if (s->phase == 0) {
            c->pel[1] -= 0.15;
            set_follow(c, me, 12.0, 0.8);
        } else if (s->phase <= 2) {
            set_hand(c, me, s->variant ? HP_PEACE_SIDE : HP_PEACE, s->jit[me]);
            set_hand(c, other, (int)s->v[2], s->jit[other]);
            set_follow(c, me, 24.0, 0.5);
            c->head[2] = sd * 12.0;
            c->lean[1] = -6.0;
            c->lean[2] = sd * 4.0;
            c->heel[other] = 15.0;
            c->expr = (int)s->v[1];
            c->bounce = 0.3;
            c->weight = s->side > 0 ? 0.75 : 0.25; /* weight off the leg under the raised heel */
        }
        if (s->t_phase >= s->dur[s->phase]) {
            if (s->phase >= 3)
                act_end(a);
            else
                next_phase(s);
        }
        break;
    case RV_ACT_CHEEKS:
        c->gaze_lock = 1;
        if (s->phase <= 2) {
            set_hand(c, 0, HP_CHEEK, s->jit[0]);
            set_hand(c, 1, HP_CHEEK, s->jit[1]);
            set_follow(c, -1, 14.0, 0.65);
            c->expr = (int)s->v[0];
            c->knee_in[0] = c->knee_in[1] = a->p.knee_in_deg + 6.0;
            c->heel[me] = 12.0;
            c->bounce = 0.0;
            c->lean[1] = -4.0;
            if (c->expr == RV_EX_SHY) {
                c->gaze_off[0] = sd * 10.0;
                c->gaze_off[1] = -8.0;
                c->gaze_lock = 0;
            }
        }
        if (s->phase == 1) {
            double sw = sin(2.0 * 3.14159265358979323846 * s->v[1] * s->t_phase) * rv_smoothstep(s->t_phase / 0.2);
            c->lean[2] = s->v[2] * sw;
            c->head[2] = 1.3 * s->v[2] * sw;
            c->pel[0] = -0.1 * sw;
            c->pel_rot[2] = -0.4 * s->v[2] * sw;
            c->body_omega = 12.0;
            c->body_zeta = 0.6;
        }
        if (s->t_phase >= s->dur[s->phase]) {
            if (s->phase >= 3)
                act_end(a);
            else
                next_phase(s);
        }
        break;
    case RV_ACT_ARMUP:
        c->gaze_lock = 1;
        if (s->phase == 0) {
            c->pel[1] -= 0.3;
            c->lean[1] = -5.0;
            set_hand(c, me, HP_LOW, s->jit[me]);
            set_follow(c, me, 14.0, 0.8);
            c->bounce = 0.0;
        } else if (s->phase <= 2) {
            set_hand(c, me, HP_ARMUP, s->jit[me]);
            c->arm[me].fingers = s->variant;
            set_hand(c, other, (int)s->v[1], s->jit[other]);
            set_follow(c, me, 22.0, 0.5);
            set_follow(c, other, 16.0, 0.6);
            c->heel[0] = c->heel[1] = s->v[2];
            c->lean[2] = -sd * 6.0;
            c->head[2] = sd * 8.0;
            c->head[1] += 5.0;
            c->expr = (int)s->v[3];
            c->bounce = 0.0;
            c->body_omega = 12.0;
            c->body_zeta = 0.55;
        }
        if (s->t_phase >= s->dur[s->phase]) {
            if (s->phase >= 3)
                act_end(a);
            else
                next_phase(s);
        }
        break;
    case RV_ACT_LEAN:
        c->gaze_lock = 1;
        if (s->phase <= 1) {
            if (s->variant == 0) {
                set_hand(c, 0, HP_BEHIND, s->jit[0]);
                set_hand(c, 1, HP_BEHIND, s->jit[1]);
            } else {
                set_hand(c, me, HP_CLASP_TOP, s->jit[me]);
                set_hand(c, other, HP_CLASP_UNDER, s->jit[other]);
            }
            c->lean[1] = -s->v[0];
            c->pel[2] = 0.35;
            c->heel[0] = c->heel[1] = s->v[2];
            c->head[1] += 7.0;
            c->head[2] = sd * 10.0;
            c->expr = (int)s->v[1];
            c->bounce = 0.0;
            c->body_omega = 9.0;
            c->body_zeta = 0.7;
            if (s->phase == 1) c->lean[2] = 3.0 * sin(2.0 * 3.14159265358979323846 * 0.7 * s->t_phase) * sd;
        }
        if (s->t_phase >= s->dur[s->phase]) {
            if (s->phase >= 2)
                act_end(a);
            else
                next_phase(s);
        }
        break;
    default:
        s->id = RV_ACT_NONE;
        break;
    }
}

/* ------------------------------------------------------------------ director */

static const double director_w[RV_ACT_COUNT] = {0.0, 1.0, 0.7, 0.9, 0.6, 1.0, 1.0, 0.8, 0.7, 0.8, 0.7};

static void director_step(RvAlive *a) {
    RvAct *s = &a->act;
    double w[RV_ACT_COUNT];
    int i, id;
    /* the viewer far to one side for a while: hop round to face them */
    if (fabs(viewer_rel_yaw(a)) > 45.0 && a->gaze.mode != RV_GAZE_AWAY && s->id == RV_ACT_NONE && !jump_busy(a))
        s->viewer_off_t += RV_ALIVE_DT;
    else
        s->viewer_off_t = 0.0;
    if (!s->director || s->id != RV_ACT_NONE || jump_busy(a) || s->hold[0] >= 0) return;
    if (s->viewer_off_t > 1.5) {
        s->viewer_off_t = 0.0;
        act_begin(a, RV_ACT_HOP);
        return;
    }
    if (a->t < s->next) return;
    for (i = 0; i < RV_ACT_COUNT; i++) w[i] = director_w[i];
    w[s->last[0]] = 0.0;
    w[s->last[1]] = 0.0;
    if (s->last[0] == RV_ACT_JUMP || s->last[0] == RV_ACT_TWIRL) w[RV_ACT_JUMP] *= 0.3; /* not two big ones running */
    if (s->last[0] == RV_ACT_TWIRL || s->last[0] == RV_ACT_TURN || s->last[0] == RV_ACT_LOOKBACK) {
        w[RV_ACT_TWIRL] *= 0.3; /* nor two turns */
        w[RV_ACT_TURN] *= 0.3;
    }
    id = pick_weighted(&s->rng, w, RV_ACT_COUNT, 0, -1);
    act_begin(a, id);
}

/* ------------------------------------------------------------------ step */

void rv_alive_act_init(RvAlive *a) {
    RvAct *s = &a->act;
    memset(s, 0, sizeof *s);
    rv_rng_seed(&s->rng, a->seed, RV_STREAM_ACT);
    s->idle_tilt_side = rv_rng_chance(&s->rng, 0.5) ? 1 : -1;
    s->idle_expr = RV_EX_SOFT;
    idle_new_pose(a, 1);
    idle_new_expr(a);
    s->idle_expr = RV_EX_SOFT;
    s->idle_tilt_next = rv_rng_lognormal(&s->rng, 4.0, 0.5, 1.5, 12.0);
    s->idle_bounce = rv_rng_range(&s->rng, 0.6, 1.0);
    s->idle_bounce_next = rv_rng_lognormal(&s->rng, 6.0, 0.5, 2.0, 20.0);
    s->next = rv_rng_lognormal(&s->rng, 2.0, 0.4, 1.0, 5.0);
    s->last[0] = s->last[1] = s->last[2] = RV_ACT_NONE;
    s->hold[0] = s->hold[1] = -1;
}

void rv_alive_act_step(RvAlive *a, double dt) {
    RvAct *s = &a->act;
    RvCtl *c = &a->ctl;
    /* scheduled actions whose time has come; one waiting for a landing */
    while (s->queue_n > 0 && s->queue_t[0] <= a->t + 1e-9) {
        int id = s->queue_id[0], i;
        for (i = 1; i < s->queue_n; i++) {
            s->queue_t[i - 1] = s->queue_t[i];
            s->queue_id[i - 1] = s->queue_id[i];
        }
        s->queue_n--;
        rv_alive_trigger(a, id);
    }
    if (s->pending && !jump_busy(a)) {
        int id = s->pending;
        s->pending = 0;
        act_begin(a, id);
    }
    director_step(a);
    idle_step(a);
    idle_ctl(a, c);
    if (s->id != RV_ACT_NONE) act_run(a, c, dt);
}
