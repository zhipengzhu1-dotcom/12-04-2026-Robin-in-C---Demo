/*
 * rv_alive_measure.h - measurements of Robin alive on the posed rig (headless): where the feet
 * are, the centre of mass and how far it is inside the support (from the shoe soles that touch the
 * floor), body and head angles, eye direction, joint angles, physics speeds; one CSV row per step
 * and the statistics over a run (rv_alivedump prints them, rv_alivetest checks them).
 *
 * Everything is read from the rig as it was evaluated (the skeleton's world transforms after the
 * step), not from the driver's own bookkeeping, except the driver's signals (action, phase,
 * expression, blink, breath, gaze target), which are inputs to the motion and are reported as such.
 */
#ifndef RV_ALIVE_MEASURE_H
#define RV_ALIVE_MEASURE_H

#include "rv_alive.h"
#include <stdio.h>
#include "rv_physrig.h"
#include "rv_contact.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RV_MEASURE_MAX_SOLE 1024
#define RV_MEASURE_MAX_CHAIN 1024
#define RV_MEASURE_MAX_CHAIN_BONES 16384
#define RV_MEASURE_MAX_TAPE 128
#define RV_MEASURE_MAX_ARM 64

typedef struct RvAliveFrame {
    double t;
    int action, phase, jump_phase, expr, air, planted[2];
    double ankle[2][3], ball[2][3];
    double height;            /* lowest sole point above the floor */
    double com[3];
    double margin;            /* signed distance of the centre of mass inside the support (NaN in the air) */
    int support_n;            /* sole points on the floor */
    double pelvis[3], chest[3], head[3]; /* world yaw, pitch, roll (deg) */
    double eye_dir[2];        /* yaw, pitch of the eyes' mean direction (deg, world) */
    double head_dir[2];       /* yaw, pitch of the head's forward direction (deg, world) */
    double gaze[3], look[3];
    double blink, lid, breath, weight, body_yaw;
    /* joints, per side: upper-arm elevation and its plane, elbow flexion, wrist bend, forearm twist,
       hip flexion, hip abduction, knee flexion, ankle plantar flexion (deg) */
    double joint[2][9];
    double hand_err[2], reach_guard;
    double smile_eyes, wa, wink;
    double phys_vmax, phys_vrms; /* dynamic rigid bodies (hair, skirt): fastest and RMS speed (units/s) */
    /* chain stretch, per class (RV_CHAIN_*): the largest over the class's chains of (summed
       distance between the chain's skinned bones) / (the same at rest) - 1; 0.1 = 10 % longer.
       Only bones that carry vertices count: helper bodies without any (the sleeves' hanging
       weights, the sub-segments between and past skinned hair bones) move nothing one can see. */
    double stretch[4];
    int stretch_chain[4];     /* the chain (RvAliveMeasure index) it came from, -1 none */
    /* The ribbon at the back of her waist, by its links (the simulated rigid bodies of its knot
       and its two tails), each where its body is (where its bone is without physics).
       tape_front: the share of the links in front of her, ahead of the upright plane across her
       hips (through the lower body's bone, facing the way her hips face): 0 while it all hangs
       behind or beside her, 1 when it all lies in front. tape_on_arm: how many links rest on an
       arm or a hand: the link's physics shape in contact with, or inside, a body that follows an
       arm or hand bone (whatever the collision masks say), at a point that is not behind her back
       (more than 1 unit behind that plane, where the ribbon hangs over hands held behind her
       back); 0 without physics. */
    double tape_front;
    int tape_on_arm;
} RvAliveFrame;

/* chains of simulated bones, by the name of their last bone */
enum { RV_CHAIN_HAIR, RV_CHAIN_SKIRT, RV_CHAIN_TAPE, RV_CHAIN_OTHER, RV_CHAIN_CLASSES };
extern const char *const rv_alive_chain_names[RV_CHAIN_CLASSES];

extern const char *const rv_alive_joint_names[9];

typedef struct RvAliveMeasure {
    int model;
    int sole_n;
    int sole_vertex[RV_MEASURE_MAX_SOLE];
    int sole_side[RV_MEASURE_MAX_SOLE];
    /* chains: from each simulated bone with no simulated child up through its simulated parents to
       the first bone that is not simulated (the anchor); bones listed tip first */
    int chain_n;
    int chain_start[RV_MEASURE_MAX_CHAIN + 1];
    int chain_class[RV_MEASURE_MAX_CHAIN];
    double chain_rest[RV_MEASURE_MAX_CHAIN];
    int chain_bone[RV_MEASURE_MAX_CHAIN_BONES];
    unsigned char chain_skin[RV_MEASURE_MAX_CHAIN_BONES]; /* the bone carries vertices (or is the anchor) */
    /* the ribbon's links (every simulated rigid body on a bone named as the ribbon's chains are,
       and its bone), and the rigid bodies that follow her arm and hand bones (physics mode 0, on a
       bone under an upper arm) */
    int tape_n;
    int tape_body[RV_MEASURE_MAX_TAPE];
    int tape_bone[RV_MEASURE_MAX_TAPE];
    int arm_n;
    int arm_body[RV_MEASURE_MAX_ARM];
} RvAliveMeasure;

int rv_alive_measure_init(RvAliveMeasure *m, const RvRig *rig, PmxError *err);
/* Read one frame from the rig as evaluated now (phys may be NULL). */
void rv_alive_measure_frame(const RvAliveMeasure *m, const RvAlive *a, const RvRig *rig, const RvPhysRig *phys, RvAliveFrame *f);
/* The CSV header line and one row per frame, written into buf (cap bytes, NUL-terminated); return
   the length, or -1 if cap is too small (RV_ALIVE_CSV_MAX is always enough). */
#define RV_ALIVE_CSV_MAX 4096
int rv_alive_csv_header(char *buf, int cap);
int rv_alive_csv_row(char *buf, int cap, const RvAliveFrame *f);

/* Statistics over a run, fed one frame at a time. */
typedef struct RvAliveStats {
    long long n;
    double dt;
    /* feet: the largest move of a ball contact while it stayed planted, per side */
    double drift[2];
    double plant_ref[2][3];
    int plant_on[2];
    long long plants[2];
    /* centre of mass inside the support while both feet are down */
    double margin_min, margin_sum;
    long long margin_n, outside_n;
    /* joints */
    double jmin[2][9], jmax[2][9];
    double jprev[2][9], jvel_prev[2][9];
    double jspeed_max[2][9], jacc_max[2][9];
    /* blinks */
    long long blinks;
    double blink_start, blink_last, blink_dur_sum, blink_dur_min, blink_dur_max, blink_prev;
    double blink_iv_sum, blink_iv_sq;
    long long blink_iv_n;
    int in_blink;
    /* breaths (rising edges of the inhale) */
    long long breaths;
    double breath_last, breath_iv_sum, breath_iv_sq, breath_prev;
    long long breath_iv_n;
    /* eyes and head: head lag after gaze shifts */
    long long saccades;
    /* flight */
    double air_time, max_height;
    long long jumps;
    int air_prev;
    double air_start;
    /* actions */
    long long actions[RV_ACT_COUNT];
    int act_prev;
    /* physics */
    double phys_vmax, phys_vrms_sum;
    double stretch_max[RV_CHAIN_CLASSES];
    double stretch_act[RV_ACT_COUNT][RV_CHAIN_CLASSES]; /* the largest while each action was under way */
    /* hands inside her (rv_contact), sampled: per action (RV_ACT_NONE: idle) and kind (solid, soft) */
    long long contact_n[RV_ACT_COUNT];
    double contact_max[RV_ACT_COUNT][RV_CONTACT_KINDS];
    long long contact_over[RV_ACT_COUNT][RV_CONTACT_KINDS]; /* samples with a hand deeper than RV_STATS_CONTACT_OVER */
    int contact_bone[RV_ACT_COUNT][RV_CONTACT_KINDS];
    double contact_t[RV_ACT_COUNT][RV_CONTACT_KINDS];       /* when the deepest was */
    /* left and right arms (upper-arm elevation): correlation */
    double lr_sx, lr_sy, lr_sxx, lr_syy, lr_sxy;
    /* the IK: worst miss */
    double hand_err_max, reach_guard_max;
} RvAliveStats;

#define RV_STATS_CONTACT_OVER 0.1 /* units: 8 mm */

void rv_alive_stats_init(RvAliveStats *s, double dt);
void rv_alive_stats_add(RvAliveStats *s, const RvAliveFrame *f);
void rv_alive_stats_print(const RvAliveStats *s, FILE *out);
/* One contact sample taken while `action` was on (at time t). */
void rv_alive_stats_contact(RvAliveStats *s, int action, double t, const RvContactFrame *c);
/* The contact figures per action, if any were sampled (pm names the bones). */
void rv_alive_stats_print_contact(const RvAliveStats *s, const PmxModel *pm, FILE *out);

#ifdef __cplusplus
}
#endif

#endif /* RV_ALIVE_MEASURE_H */
