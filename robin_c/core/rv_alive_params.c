/*
 * rv_alive_params.c - the tunable numbers of Robin alive, in one place (rv_alive.h says what each
 * field means; the action and expression tables are in rv_alive_act.c). Angles in degrees, lengths
 * in MMD units (about 8 cm), times in seconds.
 *
 * Human numbers the life signals sit inside: breathing 12-20 per minute with the inhale shorter
 * than the exhale and a few to 15 percent variation from breath to breath; saccades lasting about
 * 21 ms + 2.2 ms per degree, the head joining larger gaze shifts later and slower than the eyes;
 * spontaneous blinks 10-20 per minute at very irregular intervals, each 0.2-0.4 s, more likely
 * with large gaze shifts. The style numbers (stance, bounce, lean, how fast the face and hands
 * move) are taste: an idol on a character screen, not a person waiting for a bus.
 */
#include <string.h>
#include "rv_alive.h"

void rv_alive_params_default(RvAliveParams *p) {
    memset(p, 0, sizeof *p);
    /* stance */
    p->stance_width = 0.62;
    p->stance_fwd = 0.45;
    p->toe_in_deg = 7.0;
    p->knee_in_deg = 12.0;
    p->pelvis_drop = 0.22;
    p->lean_deg = 3.0;
    p->head_tilt_deg = 7.0;
    p->head_pitch_deg = -2.0;
    /* idle life */
    p->bounce_amp = 0.10;
    p->bounce_bpm = 112.0;
    p->sway_deg = 2.2;
    p->idle_pose_s = 5.0;
    p->idle_expr_s = 3.5;
    /* breathing */
    p->breath_period_s = 3.6;
    p->breath_period_cv = 0.10;
    p->breath_drift_cv = 0.08;
    p->breath_drift_tau_s = 40.0;
    p->breath_inhale_frac = 0.38;
    p->breath_pause_frac = 0.10;
    p->breath_amp_cv = 0.12;
    p->sigh_interval_s = 60.0;
    p->sigh_depth = 2.0;
    p->breath_chest_deg = 1.3;
    p->breath_upper1_deg = 0.5;
    p->breath_shoulder_deg = 1.8;
    p->breath_neck_comp = 0.6;
    /* balance */
    p->sway_ml = 0.03;
    p->sway_ap = 0.04;
    p->sway_tau_s = 2.0;
    p->shift_interval_s = 7.0;
    p->shift_lateral = 0.22;
    p->shift_roll_deg = 5.0;
    p->shift_yaw_deg = 4.0;
    p->shift_drop = 0.06;
    p->shift_time_s = 0.9;
    p->shift_load = 0.85;
    p->counter_roll = -0.55;
    p->head_righting = 0.5;
    /* posture drift */
    p->posture_interval_s = 6.0;
    p->posture_spine_deg = 2.0;
    p->posture_tilt_deg = 4.0;
    p->posture_chin_deg = 3.0;
    p->posture_shoulder_deg = 2.0;
    /* gaze and head */
    p->eye_gain = 0.6;
    p->eye_yaw_max_deg = 13.0;
    p->eye_pitch_up_deg = 8.0;
    p->eye_pitch_down_deg = 10.0;
    p->head_share_attend = 0.8;
    p->head_share_glance = 0.45;
    p->head_deadzone_deg = 5.0;
    p->head_omega = 11.0;
    p->head_zeta = 0.72;
    p->neck_share = 0.4;
    p->head_yaw_max_deg = 60.0;
    p->head_pitch_max_deg = 30.0;
    p->viewer_reach_deg = 110.0;
    p->glance_interval_s = 6.0;
    p->glance_hold_s = 0.8;
    p->micro_interval_s = 1.1;
    p->micro_deg = 0.6;
    p->pursuit_deg_s = 40.0;
    p->catchup_deg = 2.5;
    p->head_arc_dip = 0.03;
    /* blinks and lids */
    p->blink_median_s = 2.8;
    p->blink_sigma_log = 0.55;
    p->blink_min_s = 0.6;
    p->blink_close_s = 0.07;
    p->blink_closed_s = 0.035;
    p->blink_open_s = 0.15;
    p->blink_double_p = 0.12;
    p->blink_partial_p = 0.08;
    p->blink_gaze_deg = 12.0;
    p->lid_follow_down = 0.035;
    p->lid_follow_up = 0.02;
    /* expressions */
    p->expr_omega = 16.0;
    p->face_drift = 0.05;
    /* arms and hands */
    p->hand_omega_idle = 9.0;
    p->hand_zeta_idle = 0.75;
    p->arm_drift_deg = 1.5;
    p->elbow_drift_deg = 3.0;
    p->twist_drift_deg = 4.0;
    p->finger_drift_deg = 5.0;
    p->hand_interval_s = 9.0;
    /* body followers */
    p->body_omega_idle = 7.0;
    p->body_zeta_idle = 0.75;
    /* director */
    p->director_gap_s = 3.0;
    /* start-up */
    p->preroll_ramp_s = 1.2;
    p->preroll_hold_s = 2.5;
    /* hands */
    p->hands_keep_out = 1;
}
