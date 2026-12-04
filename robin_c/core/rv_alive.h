/*
 * rv_alive.h - Robin alive: a cute idol idle and performance actions, generated in code at run time
 * (headless: no window, no GL).
 *
 * No keyframes, clips or curves authored over time. Poses are parameter sets (a wrist target, a
 * hand orientation, a finger shape, a lean, an expression); every movement between them comes from
 * dynamics stepped at a fixed rate: springs (underdamped where a snap should overshoot and settle),
 * minimum-jerk moves, random processes, ballistic flight under the physics engine's gravity, and
 * analytic two-bone IK for arms and legs (the model's own foot IK is switched off while she is
 * driven, and the leg bones are set directly). Each action is a small state
 * machine whose phases set targets; its timing and sizes are drawn from the seed every time.
 *
 * Layers, each separable and testable alone:
 *   0  rv_alive_dyn.h     random streams, smooth noise, springs, minimum-jerk moves.
 *   1  rv_alive_mind.c    behaviour signals that know nothing of the rig: breathing, balance
 *                         (weight shifts, sway), posture drift, gaze (saccades, glances, pursuit,
 *                         head targets), blinks, hand drift.
 *   2  rv_alive_act.c     expressions (named morph sets, blended), the idle style (hand poses,
 *                         bounce, head tilt), the actions (hop, jump, twirl, lookback, wave, peace,
 *                         cheeks, armup, lean) and the director that strings them together. Output:
 *                         one RvCtl of targets per step.
 *   3  rv_alive_body.c    follows the targets: pelvis, spine and head through springs (hips lead,
 *                         chest and head follow), eyes on the fixation point from the head as it
 *                         actually stands, arms by two-bone IK to wrist targets with hand
 *                         orientation and finger shapes, feet planted or in flight through the foot
 *                         leg IK, centre of mass kept over the feet when standing and on a parabola in
 *                         flight, lids following the eyes.
 *   4  rv_alive_measure.h centre of mass, support polygon, joint angles, the CSV columns and the
 *                         statistics.
 * Every tunable number is in RvAliveParams (defaults in rv_alive_params.c) or in the action and
 * expression tables of rv_alive_act.c.
 *
 * Time: the state advances in fixed steps of RV_ALIVE_DT (= RV_SIM_STEP); step k (counting from 0)
 * computes the state at time k RV_ALIVE_DT. As an RvSimDriver
 * (rv_alive_drive) it steps until its clock reaches sim->time and then writes the pose; called
 * again at the same time it only writes the pose again. The same seed and the same inputs (point of
 * interest, triggered or scheduled actions) give the same motion bit for bit.
 *
 * Start-up: rv_alive_preroll resets the physics in the stored A pose, eases into the stance while
 * physics runs, holds so hair and skirt settle, and puts the clock back to the start time.
 *
 * Conventions (MMD world: left-handed, Y up, she faces -Z, her left is +X). Yaw is a rotation about
 * +Y (positive turns her toward her right, -X), pitch about +X (positive lifts the front), roll
 * about +Z (positive raises her left side). Lengths in MMD units (about 8 cm each); gravity is the
 * physics engine's 98 units/s^2 so body and hair fall alike.
 */
#ifndef RV_ALIVE_H
#define RV_ALIVE_H

#include "rv_alive_dyn.h"
#include "rv_rig.h"
#include "rv_sim.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RV_ALIVE_DT RV_SIM_STEP
#define RV_ALIVE_GRAVITY 98.0

typedef struct RvAliveParams {
    /* --- stance --- */
    double stance_width;        /* half distance between the ankles (units; rest 1.47) */
    double stance_fwd;          /* the free foot ahead of the other (units) */
    double toe_in_deg;          /* feet turned in (cute, knees close) */
    double knee_in_deg;         /* thighs turned in so the knees come together */
    double pelvis_drop;         /* centre lowered (knees soft), units */
    double lean_deg;            /* resting lean toward the viewer */
    double head_tilt_deg;       /* resting head tilt; side chosen by the seed */
    double head_pitch_deg;      /* resting chin */
    /* --- idle life --- */
    double bounce_amp;          /* light bounce as if to music (units of centre height) */
    double bounce_bpm;          /* its tempo */
    double sway_deg;            /* side-to-side rock that goes with it */
    double idle_pose_s;         /* median time between idle hand poses */
    double idle_expr_s;         /* median time between idle expressions */
    /* --- breathing --- */
    double breath_period_s, breath_period_cv, breath_drift_cv, breath_drift_tau_s;
    double breath_inhale_frac, breath_pause_frac, breath_amp_cv;
    double sigh_interval_s, sigh_depth;
    double breath_chest_deg, breath_upper1_deg, breath_shoulder_deg, breath_neck_comp;
    /* --- balance --- */
    double sway_ml, sway_ap, sway_tau_s;
    double shift_interval_s, shift_lateral, shift_roll_deg, shift_yaw_deg, shift_drop, shift_time_s, shift_load;
    double counter_roll;        /* upper body roll per pelvis roll (negative: shoulders tilt opposite) */
    double head_righting;
    /* --- posture drift --- */
    double posture_interval_s, posture_spine_deg, posture_tilt_deg, posture_chin_deg, posture_shoulder_deg;
    /* --- gaze and head --- */
    double eye_gain, eye_yaw_max_deg, eye_pitch_up_deg, eye_pitch_down_deg;
    double head_share_attend, head_share_glance, head_deadzone_deg;
    double head_omega, head_zeta, neck_share;
    double head_yaw_max_deg, head_pitch_max_deg, viewer_reach_deg;
    double glance_interval_s, glance_hold_s, micro_interval_s, micro_deg, pursuit_deg_s, catchup_deg;
    double head_arc_dip;
    /* --- blinks and lids --- */
    double blink_median_s, blink_sigma_log, blink_min_s, blink_close_s, blink_closed_s, blink_open_s;
    double blink_double_p, blink_partial_p, blink_gaze_deg;
    double lid_follow_down, lid_follow_up;
    /* --- expressions --- */
    double expr_omega;          /* how fast the face changes (rad/s of the morph followers) */
    double face_drift;          /* slow drift of mouth corners and brows */
    /* --- arms and hands --- */
    double hand_omega_idle, hand_zeta_idle; /* hand follower when idle (soft, hangs) */
    double arm_drift_deg, elbow_drift_deg, twist_drift_deg, finger_drift_deg, hand_interval_s;
    /* --- body followers --- */
    double body_omega_idle, body_zeta_idle;
    /* --- director --- */
    double director_gap_s;      /* median idle time between actions */
    /* --- start-up --- */
    double preroll_ramp_s, preroll_hold_s;
    /* --- hands --- */
    int hands_keep_out;         /* 1: her shape keeps the hands and forearms out of her, resting hands
                                   settle onto her, and hands travel near the body (0: neither) */
} RvAliveParams;

void rv_alive_params_default(RvAliveParams *p);

/* ------------------------------------------------------------------ layer 1: behaviours */

typedef struct RvBreath {
    RvRng rng;
    RvNoise rate;
    int phase;            /* 0 inhale, 1 exhale, 2 pause */
    double tau, ti, te, tp, amp;
    int sigh;
    double value, rate_v; /* lung volume above end-expiration (1 = normal breath), its rate */
    int count;
    int sigh_exhale_edge;
} RvBreath;

typedef struct RvBalance {
    RvRng rng;
    RvMove weight;        /* share of the weight on the left leg (0.5 even) */
    double next_shift;
    RvNoise sway_x, sway_z;
    int shifts;
} RvBalance;

typedef struct RvPosture {
    RvRng rng;
    RvMove spine, tilt, chin, shoulder[2];
    RvNoise spine_n, tilt_n, chin_n;
    double next;
    int tilt_side;
} RvPosture;

enum { RV_GAZE_VIEWER = 0, RV_GAZE_GLANCE = 1, RV_GAZE_AWAY = 2 };

typedef struct RvGaze {
    RvRng rng;
    int mode;
    double dir[3];        /* gaze direction (world, unit) */
    double dist;
    int sacc;
    int s_ret;
    double s_from[3], s_to[3], s_t, s_dur, s_amp_deg, s_dist0, s_dist1;
    double micro[2];
    double next_micro, next_glance, hold_until;
    double glance_dir[3];
    double head_yaw, head_pitch; /* head target relative to the body heading (degrees) */
    int returned, sacc_start, saccades;
    double viewer_yaw, viewer_pitch; /* viewer direction relative to the body heading (degrees) */
} RvGaze;

typedef struct RvBlink {
    RvRng rng;
    double next;
    int active;
    double t, tc, th, to, amp;
    int pending_double;   /* 1: this blink is followed by a second; 2: the next blink is that second */
    double last_start;
    double value;
    int count;
} RvBlink;

typedef struct RvHand {
    RvRng rng;
    RvNoise down, fwd, elbow, twist, curl, wrist;
    RvMove adj_curl, adj_elbow, adj_twist, adj_wrist;
    double next;
    double out_down, out_fwd, out_elbow, out_twist, out_curl, out_wrist;
} RvHand;

/* ------------------------------------------------------------------ layer 2: expressions, actions */

enum {
    RV_AM_BLINK, RV_AM_SMILE_EYES, RV_AM_WIDE, RV_AM_WINK_L, RV_AM_WINK_R, RV_AM_WINK2_L, RV_AM_WINK2_R, RV_AM_JITO,
    RV_AM_EYE_SAD, RV_AM_LOWER_LID_UP, RV_AM_A, RV_AM_I, RV_AM_U, RV_AM_O, RV_AM_WA, RV_AM_CORNER_UP,
    RV_AM_CORNER_DOWN, RV_AM_MOUTH_WIDE, RV_AM_MOUTH_NARROW, RV_AM_BROW_UP, RV_AM_BROW_UP_L, RV_AM_BROW_UP_R,
    RV_AM_BROW_SMILE, RV_AM_BROW_SAD, RV_AM_BROW_ANGRY, RV_AM_COUNT
};

/* named expressions (rv_alive_act.c has their morph mixes) */
enum {
    RV_EX_REST, RV_EX_SOFT, RV_EX_SMILE, RV_EX_GRIN, RV_EX_JOY, RV_EX_WINK_L, RV_EX_WINK_R, RV_EX_SURPRISE,
    RV_EX_POUT, RV_EX_TEASE, RV_EX_SHY, RV_EX_EXCITED, RV_EX_COUNT
};

enum {
    RV_ACT_NONE, RV_ACT_HOP, RV_ACT_JUMP, RV_ACT_TWIRL, RV_ACT_LOOKBACK, RV_ACT_WAVE, RV_ACT_PEACE, RV_ACT_CHEEKS,
    RV_ACT_ARMUP, RV_ACT_LEAN, RV_ACT_TURN, RV_ACT_COUNT
};

/* the bone a hand target rides on */
enum { RV_ANCHOR_PELVIS, RV_ANCHOR_CHEST, RV_ANCHOR_HEAD };
enum { RV_FING_RELAXED, RV_FING_SOFT, RV_FING_OPEN, RV_FING_FIST, RV_FING_PEACE, RV_FING_POINT, RV_FING_CUP, RV_FING_FLAT, RV_FING_TUCK, RV_FING_LAY, RV_FING_COUNT };

/* One hand's target: where the middle of the palm goes and how the hand is turned, all in the rest
   model's coordinates and axes, carried along by the anchor bone (so "at the left cheek" is a point
   near the rest cheek, riding on the head). */
typedef struct RvArmCtl {
    int anchor;
    double pos[3];        /* palm centre */
    double fdir[3];       /* the way the fingers point */
    double palm[3];       /* the way the palm faces */
    double pole[3];       /* the way the elbow points */
    int fingers;          /* RV_FING_* */
    int contact;          /* RV_TOUCH_*: the palm (or the back of the hand) rests on her body or her other hand */
    int pose;             /* the hand-pose table entry it came from (rv_alive_hand_pose_name) */
    int joined;           /* the hands hold each other: they move as one (no life of their own) */
} RvArmCtl;

enum { RV_TOUCH_NONE, RV_TOUCH_PALM, RV_TOUCH_BACK };

/* Targets for one step, from layer 2 to layer 3. The root frame is the stance frame: x her left,
   y up, z behind her, turned with the stance heading. */
typedef struct RvCtl {
    double pel[3];        /* centre offset (units) */
    double pel_rot[3];    /* pelvis yaw, pitch, roll (deg) */
    double lean[3];       /* upper body twist, pitch (+ back), roll (deg) */
    double head[3];       /* head yaw, pitch, roll added to where the gaze puts it (deg) */
    double shoulder[2];   /* shoulder raise, left and right (deg) */
    double yaw;           /* whole-body turn against the planted feet (deg) */
    double body_omega, body_zeta;
    RvArmCtl arm[2];      /* left, right */
    double hand_omega[2], hand_zeta[2];
    double knee_in[2];    /* knees turned in (deg) */
    double heel[2];       /* heel raise (deg) */
    int expr;             /* RV_EX_* */
    double expr_amt;
    int gaze_lock;        /* 1: look at the viewer, no glances away */
    double gaze_off[2];   /* look this far from the viewer (yaw, pitch deg; shy glance) */
    double reach;         /* how far round she turns her head for the viewer (deg) */
    double bounce;        /* idle bounce, 0..1 */
    double weight;        /* weight share on the left leg wanted by the action, or < 0 to leave it to balance */
} RvCtl;

/* A jump (or a hop, or a jumping turn): crouch, push, flight under gravity, landing. */
typedef struct RvJumpReq {
    double crouch, t_crouch;  /* centre drop before take-off, and how long it takes */
    double t_push;            /* extension to take-off */
    double apex;              /* height of the flight above take-off (units) */
    double tuck_up, tuck_back; /* feet drawn up and back at the top (units) */
    int kick;                 /* legs that tuck: bit 0 left, bit 1 right */
    double point_deg;         /* toes pointed in flight */
    double yaw;               /* turn in the air (deg, + toward her right) */
    double turn_tail;         /* the turn runs from the push until this long after the expected
                                 landing (s; 0: 0.06), the legs taking up the rest on the ground */
    int turn_ease;            /* the turn's profile: 0 minimum jerk, 1 smoothstep (a lower peak
                                 speed for a long turn, so hair is flung less hard) */
    double absorb;            /* centre drop on landing */
    int new_stance;           /* land in a newly drawn stance */
} RvJumpReq;

enum { RV_JUMP_NONE, RV_JUMP_CROUCH, RV_JUMP_PUSH, RV_JUMP_AIR, RV_JUMP_LAND, RV_JUMP_RECOVER };

typedef struct RvJump {
    int phase;
    double t;                 /* time in the phase */
    RvJumpReq req;
    double y0, v0;            /* centre height offset and its rate at the phase start */
    double y_to, v_to;        /* at take-off */
    double t_air_exp;         /* expected flight time */
    double com0[3];           /* centre of mass at take-off */
    double yaw0, yaw1;        /* heading at the start of the push and at the end */
    double yaw_t, yaw_T;      /* time along the turn and its length */
    double yaw_total;         /* the whole turn (deg, unwrapped) */
    int has_turn;
    double rel0[2][3], rel1[2][3]; /* each ankle from the centre (stance axes) at take-off and as it should land */
    double fyaw0[2], fyaw1[2];
    double pitch0[2];         /* foot pitch at take-off (heel raise) */
    double y_abs, t_land;
    double cy, cvy;           /* centre height offset and rate this step */
    double t_push;            /* push length actually used */
    int yaw_active;           /* the turn is still running */
    int air_init;             /* first flight step: record the take-off state */
    double rec_off, rec_v;    /* recovery: height offset from standing and its rate */
    int jumps, landings;
} RvJump;

/* A turn on the ground: a twirl on the ball of one foot with the other drawn up behind it, or a
   quick turn in small steps. The stance turns with her: about the standing ball (the twirl) or
   about its own centre (the steps). */
typedef struct RvTurnReq {
    int steps;                /* 0: a twirl on the ball of `foot`; n >= 2: n steps, `foot` first */
    int foot;                 /* 0 left, 1 right */
    double yaw;               /* the turn (deg, + toward her right) */
    double wind, t_wind;      /* the wind-up: a turn of the hips the other way (deg), over t_wind (s) */
    double t_turn;            /* the turn itself (s) */
    double rise;              /* the standing heel raised (deg) */
    double lift;              /* twirl: the free foot drawn up (units); steps: each step's lift */
    double t_settle;          /* after: the weight back on both feet, the heels down (s) */
} RvTurnReq;

enum { RV_TURN_NONE, RV_TURN_WIND, RV_TURN_TURN, RV_TURN_SETTLE };

typedef struct RvTurn {
    int phase;
    double t;                 /* time in the phase */
    RvTurnReq req;
    double x;                 /* the turn's progress, 0..1 */
    double off[2];            /* the centre moved over the standing foot (stance axes x, z) */
    int swing;                /* the foot in the air, -1 none */
    int step;                 /* the step under way (steps), or the last one done */
    double sw_t0, sw_T;       /* its swing: start (time in the turn) and length */
    double sw_b0[3], sw_b1[3]; /* its ball from and to: twirl, from the standing ball in heading axes;
                                 steps, world */
    double sw_y0, sw_y1;      /* its yaw from and to: twirl, from the heading; steps, world (deg) */
    double peak;              /* the fastest turn so far (deg/s) */
    int turns;                /* turns finished */
} RvTurn;

typedef struct RvAct {
    RvRng rng;
    int id, phase;            /* current action (RV_ACT_NONE when idling) and its phase */
    double t_phase, t_act;    /* time in the phase, in the action */
    double dur[8];            /* phase lengths drawn at the start */
    double v[16];             /* sizes drawn at the start */
    int side;                 /* +1 / -1: which hand or which way, drawn at the start */
    int variant;
    double jit[2][3];         /* small offsets of the hand targets for this instance */
    int idle_side;            /* +1 / -1: which hand takes the idle pose's first role */
    int pending;              /* action asked for while one is in the air */
    int director;             /* 1: choose actions on its own */
    double next;              /* time of the director's next action */
    int last[3];
    int queue_n;
    int queue_id[64];
    double queue_t[64];
    int count[RV_ACT_COUNT];
    /* idle style */
    int idle_pose, idle_expr, idle_tilt_side;
    double idle_pose_next, idle_expr_next, idle_tilt_next, idle_bounce, idle_bounce_next;
    int idle_jit_seed;
    double idle_jit[2][3];
    double viewer_off_t;      /* how long the viewer has been far to one side */
    int hold[2];              /* hand poses held by rv_alive_hold_hands, -1: none */
} RvAct;
/* ------------------------------------------------------------------ layer 3: body */

enum {
    RV_AB_ROOT, RV_AB_CENTER, RV_AB_GROOVE, RV_AB_WAIST, RV_AB_LOWER, RV_AB_UPPER, RV_AB_UPPER1, RV_AB_UPPER2,
    RV_AB_NECK, RV_AB_HEAD, RV_AB_EYES, RV_AB_EYE_L, RV_AB_EYE_R,
    RV_AB_SHOULDER_P_L, RV_AB_SHOULDER_L, RV_AB_SHOULDER_C_L, RV_AB_ARM_L, RV_AB_ARM_TWIST_L, RV_AB_ELBOW_L,
    RV_AB_WRIST_TWIST_L, RV_AB_WRIST_L, RV_AB_HAND_TIP_L,
    RV_AB_SHOULDER_P_R, RV_AB_SHOULDER_R, RV_AB_SHOULDER_C_R, RV_AB_ARM_R, RV_AB_ARM_TWIST_R, RV_AB_ELBOW_R,
    RV_AB_WRIST_TWIST_R, RV_AB_WRIST_R, RV_AB_HAND_TIP_R,
    RV_AB_LEG_IK_PARENT_L, RV_AB_LEG_IK_L, RV_AB_TOE_IK_L, RV_AB_CANCEL_L, RV_AB_LEG_L, RV_AB_KNEE_L, RV_AB_ANKLE_L,
    RV_AB_TOE_L, RV_AB_TOE_EX_L,
    RV_AB_LEG_IK_PARENT_R, RV_AB_LEG_IK_R, RV_AB_TOE_IK_R, RV_AB_CANCEL_R, RV_AB_LEG_R, RV_AB_KNEE_R, RV_AB_ANKLE_R,
    RV_AB_TOE_R, RV_AB_TOE_EX_R,
    RV_AB_FINGERS_L, /* 15 finger bones: thumb 0-2, index 1-3, middle 1-3, ring 1-3, little 1-3 */
    RV_AB_FINGERS_R = RV_AB_FINGERS_L + 15,
    RV_AB_COUNT = RV_AB_FINGERS_R + 15
};

/* her shape for the hands (rv_alive_shape.c) */
#define RV_SHAPE_MAPS 6
#define RV_SHAPE_GLOVE 128
#define RV_SHAPE_ROWS 72
#define RV_SHAPE_SECTORS 36
typedef struct RvShapeMap {
    int bone;                 /* RV_AB_* it rides on */
    int ny;                   /* rows (0: no map) */
    double axis[2];           /* the vertical axis (rest x, z) */
    double y0, dy;            /* first row's rest height, row spacing */
    float r[RV_SHAPE_ROWS][RV_SHAPE_SECTORS]; /* outer radius per row and sector (sector 0 at -180 deg about the axis from +z) */
} RvShapeMap;
typedef struct RvShape {
    int ok;
    RvShapeMap map[RV_SHAPE_MAPS];
    double r_upper[2], r_fore[2][2], r_hand[2]; /* arm capsule radii: upper arm, forearm at elbow and wrist, hand */
    /* what the physics hangs on an arm, as a piece of capsule: the puffed sleeve on the upper arm
       (from the shoulder toward the elbow, u0..u1), a bracelet on the forearm (elbow toward wrist) */
    double sleeve_u[2][2], r_sleeve[2], brace_u[2][2], r_brace[2];
    /* the glove as points: a spread of its vertices (no two nearer than glove_h), each carried
       rigidly by the hand bone above it (a RV_AB_* table bone), with its outward normal */
    int glove_n[2];
    double glove_h;
    short glove_ab[2][RV_SHAPE_GLOVE];
    float glove_off[2][RV_SHAPE_GLOVE][3], glove_nrm[2][RV_SHAPE_GLOVE][3];
} RvShape;

typedef struct RvFoot {
    int planted;
    double ball[3];           /* contact point under the ball of the foot (world) when planted */
    double yaw;               /* foot heading (deg) */
    double heel;              /* heel raise this step (deg) */
    double pitch;             /* foot pitch this step (deg, + toes up) */
    double ankle[3];          /* ankle target this step (world) */
    double knee_in;           /* knee turned in (deg) */
} RvFoot;

typedef struct RvStance {
    double origin[2];         /* stance centre on the floor (world x, z) */
    double yaw;               /* stance heading (deg) */
    double foot[2][3];        /* each ball contact from the origin in stance axes (x, z) and its yaw offset (deg) */
} RvStance;

typedef struct RvAliveSignals {
    double breath;
    int breath_phase, sigh;
    double weight;           /* share of the weight on the left leg */
    double blink;            /* blink closure (blinks alone) */
    int gaze_mode, saccade;
    double look[3], fix[3], gaze_dir[3];
    double eye_yaw_deg[2], eye_pitch_deg[2];
    double head_target_deg[2];
    int action, phase;       /* RV_ACT_*, phase index */
    int jump_phase;          /* RV_JUMP_* */
    int air;                 /* both feet off the ground */
    int planted[2];
    int expr;
    double body_yaw;         /* deg */
    double centre[3];        /* centre bone (world) */
    double com[3];           /* centre of mass, the driver's own segment model */
    double hand_err[2];      /* how far each wrist stayed from its target (IK reach) */
    double reach_guard;      /* centre lowered so the legs reach the planted feet */
} RvAliveSignals;

typedef struct RvAlive {
    RvAliveParams p;
    uint64_t seed;
    int model;
    int bone[RV_AB_COUNT];
    int morph[RV_AM_COUNT];
    int missing;
    /* rest geometry and joint axes (bone frames are the model axes at rest) */
    double rest[RV_AB_COUNT][3];
    double rest_off[RV_AB_COUNT][3];
    int parent[RV_AB_COUNT];      /* nearest ancestor in the table, -1 for the root */
    double thigh_len[2], shin_len[2], upper_len[2], fore_len[2];
    double thigh_t0[2][3], knee_h0[2][3], shin_s0[2][3];
    double arm_d0[2][3], elbow_h0[2][3], fore_f0[2][3];
    double ax_wrist_twist[2][3];
    double hand_d0[2][3], palm_n0[2][3], palm_rel[2][3];
    double ax_finger[2][15][3];
    double ax_spread[2][3];       /* finger spread: positive moves a finger toward the thumb side */
    double ball_rel[2][3];        /* ball of the foot from the ankle at rest */
    RvShape shape;
    double sole[2][4][3];         /* sole corners from the ankle at rest: heel out, heel in, toe in, toe out */
    /* clock and inputs */
    long long step;
    double t;
    int hold;
    double blend;
    int still;
    double look[3];
    int have_look;
    /* layer 1 */
    RvBreath breath;
    RvBalance balance;
    RvPosture posture;
    RvGaze gaze;
    RvBlink blink;
    RvHand hand[2];
    RvRng face_rng, body_rng;
    RvNoise face_n[4];
    /* layer 2 */
    RvAct act;
    RvCtl ctl;
    double expr_w[RV_AM_COUNT], expr_v[RV_AM_COUNT];
    /* layer 3 */
    RvSpring pel[3], pel_rot[3], lean[3], head_off[3], shoulder[2], yaw_off, knee_in[2], heel[2], bounce_amt;
    RvSpring head_yaw, head_pitch, head_roll;
    RvSpring weight;
    /* wrist follower about the shoulder, chest axes: direction, its angular velocity, distance, its rate */
    double wrist_u[2][3], wrist_w[2][3], wrist_r[2], wrist_rv[2];
    double hand_q[2][4], hand_w[2][3]; /* hand orientation follower, chest axes, and its angular rate */
    double pole_s[2][3];
    double elbow_pp[2][3];        /* the elbow's side of the shoulder-wrist line last step (chest axes) */
    double hand_tgt[2][3];        /* wrist targets this step (world) */
    double finger_s[2][15], finger_v[2][15];
    double bounce_phase;
    RvNoise bounce_rate;
    RvJump jump;
    RvTurn turn;
    RvStance stance;
    RvFoot foot[2];
    double bal[2];                /* balance correction of the centre (world x, z) */
    double body_yaw;              /* heading this step (deg) */
    double com[3], com_prev[3];
    double eye_mid[3];            /* between the eyes, last step (world) */
    double prev_head_yaw;
    double twist_u[2];            /* forearm twist the hands ask for, followed without wrapping (rad) */
    double twist_a[2];            /* forearm twist applied (rad) */
    int started;
    /* the pose this step */
    double pose_t[RV_AB_COUNT][3];
    double pose_q[RV_AB_COUNT][4];
    unsigned char driven[RV_AB_COUNT];
    double world_r[RV_AB_COUNT][9];
    double world_t[RV_AB_COUNT][3];
    double morph_w[RV_AM_COUNT];
    RvAliveSignals sig;
    double step_s;
    long long steps_timed;
} RvAlive;

int rv_alive_init(RvAlive *a, const RvRig *rig, const RvAliveParams *params, uint64_t seed, PmxError *err);
void rv_alive_set_look(RvAlive *a, const double p[3]);
void rv_alive_step(RvAlive *a);
void rv_alive_advance_to(RvAlive *a, double t);
void rv_alive_apply(const RvAlive *a, RvRig *rig);
void rv_alive_drive(RvSim *sim, void *user);
void rv_alive_preroll(RvAlive *a, RvSim *sim, double start_time);

/* Actions. Names: hop, jump, twirl, lookback, wave, peace, cheeks, armup, lean, turn. */
const char *rv_alive_act_name(int id);
int rv_alive_act_find(const char *name);          /* RV_ACT_* or -1 */
const char *rv_alive_act_list(void);              /* comma-separated, for help text */
/* Start an action at once (it replaces any action under way, unless one is in the air, in which
   case it waits for the landing). */
void rv_alive_trigger(RvAlive *a, int id);
/* Start an action when the clock reaches t. Returns 0, or -1 if the queue is full. */
int rv_alive_schedule(RvAlive *a, int id, double t);
/* "NAME@SECONDS" -> rv_alive_schedule. Returns 0, or -1 with *err. */
int rv_alive_schedule_spec(RvAlive *a, const char *spec, PmxError *err);
/* The director: on, she performs an action every few seconds on her own (off after rv_alive_init). */
void rv_alive_set_director(RvAlive *a, int on);
const char *rv_alive_expr_name(int id);
/* The hand-pose table, by name (all written for the left hand; the right hand mirrors them). */
int rv_alive_hand_pose_count(void);
const char *rv_alive_hand_pose_name(int id);
int rv_alive_hand_pose_find(const char *name); /* or -1 */
/* Hold the left and right hands in table poses (-1 for both: let go), for looking at a pose on its
   own: the idle life goes on (breath, sway, gaze, blinks), the director and actions wait. */
void rv_alive_hold_hands(RvAlive *a, int left, int right);

/* Centre of mass of a pose given as world transforms of the table bones (segment model; used by
   the driver and by rv_alive_measure). */
void rv_alive_com(const RvAlive *a, const double (*world_r)[9], const double (*world_t)[3], double com[3]);

/* internal: layer 2 (rv_alive_act.c) and the layer-3 calls it makes */
void rv_alive_act_init(RvAlive *a);
void rv_alive_act_step(RvAlive *a, double dt);
int rv_alive_jump(RvAlive *a, const RvJumpReq *req); /* 0, or -1 if a jump is under way */
int rv_alive_turn(RvAlive *a, const RvTurnReq *req); /* 0, or -1 if a turn or a jump is under way */
void rv_alive_new_stance(RvAlive *a, double out[2][3]); /* a stance drawn from the seed (stance axes) */

#ifdef __cplusplus
}
#endif

#endif /* RV_ALIVE_H */
