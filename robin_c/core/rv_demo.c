/* rv_demo.c - the built-in moving test pose. See rv_demo.h. */
#include <math.h>
#include "rv_demo.h"

/* MMD standard names, UTF-8 (escaped so the source stays ASCII) */
#define N_CENTER "\343\202\273\343\203\263\343\202\277\343\203\274"     /* U+30BB U+30F3 U+30BF U+30FC */
#define N_UPPER "\344\270\212\345\215\212\350\272\253"                  /* upper body */
#define N_NECK "\351\246\226"                                           /* neck */
#define N_HEAD "\351\240\255"                                           /* head */
#define N_LEFT_ARM "\345\267\246\350\205\225"                           /* left arm */
#define N_RIGHT_ARM "\345\217\263\350\205\225"                          /* right arm */
#define N_BLINK "\343\201\276\343\201\260\343\201\237\343\201\215"      /* blink */

#define TAU 6.28318530717958647692

void rv_demo_init(RvDemo *d, const RvRig *rig) {
    const RvRigModel *m = &rig->models[rig->main_model];
    d->model = rig->main_model;
    d->center = rv_skel_find_bone(&m->skel, N_CENTER);
    d->upper = rv_skel_find_bone(&m->skel, N_UPPER);
    d->neck = rv_skel_find_bone(&m->skel, N_NECK);
    d->head = rv_skel_find_bone(&m->skel, N_HEAD);
    d->left_arm = rv_skel_find_bone(&m->skel, N_LEFT_ARM);
    d->right_arm = rv_skel_find_bone(&m->skel, N_RIGHT_ARM);
    d->blink = rv_skin_find_morph(&m->skin, N_BLINK);
}

static void set_rot(RvSkel *s, int bone, double ax, double ay, double az, double angle, const double t[3]) {
    const double zero[3] = {0, 0, 0};
    double axis[3], q[4];
    if (bone < 0) return;
    axis[0] = ax;
    axis[1] = ay;
    axis[2] = az;
    rv_q_from_axis_angle(q, axis, angle);
    rv_skel_set_bone(s, bone, t ? t : zero, q);
}

void rv_demo_apply(const RvDemo *d, RvRig *rig, double t) {
    RvRigModel *m = &rig->models[d->model];
    double sway = sin(TAU * t / 4.0), dip = 0.5 - 0.5 * cos(TAU * t / 2.0), center[3], phase;
    center[0] = 0.8 * sway;
    center[1] = -0.6 - 0.5 * dip;
    center[2] = 0.0;
    set_rot(&m->skel, d->center, 0, 0, 1, 0.0, center);
    set_rot(&m->skel, d->upper, 0, 0, 1, -0.07 * sway, NULL);
    set_rot(&m->skel, d->neck, 0, 1, 0, 0.45 * sin(TAU * t / 6.0), NULL);
    set_rot(&m->skel, d->head, 1, 0, 0, 0.08 * sin(TAU * t / 3.0), NULL);
    /* the arms hang lower than the A pose: about -Z on the left (+X) side, +Z on the right */
    set_rot(&m->skel, d->left_arm, 0, 0, 1, -0.45, NULL);
    set_rot(&m->skel, d->right_arm, 0, 0, 1, 0.45, NULL);
    if (d->blink >= 0) {
        phase = fmod(t, 3.2);
        rv_skin_set_morph(&m->skin, d->blink, phase < 0.18 ? (float)(1.0 - fabs(phase - 0.09) / 0.09) : 0.0f);
    }
}

void rv_demo_drive(RvSim *sim, void *user) {
    rv_demo_apply((const RvDemo *)user, &sim->rig, sim->time);
}
