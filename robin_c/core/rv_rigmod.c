/* rv_rigmod.c - named changes to the authored physics rig for the live scenes. See rv_rigmod.h. */
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "rv_rigmod.h"
#include "rv_scene.h"

#define ARM_GROUPS ((1u << 13) | (1u << 14))

/* the ribbon, tuned by eye and by rv_alivetest ribbon */
#define TAPE_MASS_ROOT 1.5     /* the first link of each chain; the masses fall evenly to */
#define TAPE_MASS_TIP 0.15     /* the last (equal masses let a long chain stretch out in a twirl) */
#define TAPE_LIN_DAMP 0.9      /* with 0.55 and 0.75, a ribbon flung round her in a turn could */
#define TAPE_ANG_DAMP 0.95     /* stay wrapped round her skirt or lie across her arms for seconds */
#define TAPE_BEND_DEG 40.0     /* each joint bends this far either way about its x and z axes */
#define TAPE_TWIST_DEG 12.0    /* and twists this far about its y axis */

/* the hands: a box from the wrist along the hand to past the middle finger's last joint */
#define HAND_CENTRE 0.75       /* from the wrist bone towards the middle finger's third bone */
#define HAND_HALF_LENGTH 0.80  /* along the hand */
#define HAND_HALF_THICK 0.14   /* palm to back */
#define HAND_HALF_WIDTH 0.35   /* across the fingers */

static const char *const WRIST[2] = {"\345\267\246\346\211\213\351\246\226", "\345\217\263\346\211\213\351\246\226"};
static const char *const MIDDLE3[2] = {"\345\267\246\344\270\255\346\214\207\357\274\223",
                                       "\345\217\263\344\270\255\346\214\207\357\274\223"};

static int tape_link(const char *name) {
    return name && (strncmp(name, "Ctr_Tape_03_", 12) == 0 || strncmp(name, "Ctr_Tape_10_", 12) == 0);
}

/* a ribbon link's number along its chain (1 at the waist), and which chain */
static int tape_index(const char *name, int *chain) {
    *chain = name[10] == '0' && name[11] == '3' ? 0 : 1;
    return atoi(name + 12);
}

/* Each hand's body (the one that follows its wrist bone) becomes a box along the hand. */
static void hand_boxes(RvPhysRig *pr) {
    const PmxModel *pm = pr->pmx;
    RvPhysWorld *w = &pr->world;
    int s, i, k;
    for (s = 0; s < 2; s++) {
        int wrist = rv_find_bone(pm, WRIST[s]), mid = rv_find_bone(pm, MIDDLE3[s]);
        double x[3], y[3], z[3] = {0.0, 0.0, 1.0}, len = 0.0, d = 0.0;
        if (wrist < 0 || mid < 0) continue;
        for (k = 0; k < 3; k++) y[k] = (double)pm->bones[mid].position[k] - (double)pm->bones[wrist].position[k], len += y[k] * y[k];
        len = sqrt(len);
        if (len < 1e-9) continue;
        for (k = 0; k < 3; k++) y[k] /= len, d += z[k] * y[k];
        /* z across the fingers (they spread along the model's z at rest), x from the palm out */
        for (k = 0; k < 3; k++) z[k] -= d * y[k];
        len = sqrt(z[0] * z[0] + z[1] * z[1] + z[2] * z[2]);
        for (k = 0; k < 3; k++) z[k] /= len;
        x[0] = y[1] * z[2] - y[2] * z[1];
        x[1] = y[2] * z[0] - y[0] * z[2];
        x[2] = y[0] * z[1] - y[1] * z[0];
        for (i = 0; i < w->body_count && i < pm->rigid_body_count; i++) {
            RvPhysBody *b = &w->bodies[i];
            RvXform xf;
            if (pm->rigid_bodies[i].bone != wrist || pr->mode[i] != PMX_PHYSICS_FOLLOW_BONE) continue;
            for (k = 0; k < 3; k++) {
                pr->offset[i].r[3 * k + 0] = x[k];
                pr->offset[i].r[3 * k + 1] = y[k];
                pr->offset[i].r[3 * k + 2] = z[k];
                pr->offset[i].t[k] = HAND_CENTRE * y[k];
            }
            rv_xf_inverse(&pr->offset_inv[i], &pr->offset[i]);
            b->shape = RV_PHYS_BOX;
            b->size[0] = HAND_HALF_THICK;
            b->size[1] = HAND_HALF_LENGTH;
            b->size[2] = HAND_HALF_WIDTH;
            b->breaking = rv_phys_shape_breaking(b->shape, b->size);
            xf = pr->offset[i];
            for (k = 0; k < 3; k++) xf.t[k] += pm->bones[wrist].position[k];
            rv_phys_place(w, i, &xf);
        }
    }
}

void rv_rigmod_params(RvPhysParams *p, int mods) {
    if (mods & RV_RIGMOD_TAPE) p->ground = 1;
}

int rv_rigmod_apply(RvPhysRig *pr, int mods) {
    const PmxModel *pm = pr->pmx;
    RvPhysWorld *w = &pr->world;
    int i, k, changed = 0;
    int last[2] = {1, 1};
    if (!pm || mods == 0) return 0;
    for (i = 0; i < w->body_count && i < pm->rigid_body_count; i++) {
        int ch, n;
        if (!tape_link(pm->rigid_bodies[i].name)) continue;
        n = tape_index(pm->rigid_bodies[i].name, &ch);
        if (n > last[ch]) last[ch] = n;
    }
    for (i = 0; i < w->body_count && i < pm->rigid_body_count; i++) {
        const PmxRigidBody *rb = &pm->rigid_bodies[i];
        RvPhysBody *b = &w->bodies[i];
        int touched = 0;
        if ((mods & RV_RIGMOD_ARMS) && (rb->group == 5 || rb->group == 6 || rb->group == 7 || rb->group == 9)) {
            b->mask |= ARM_GROUPS;
            touched = 1;
        }
        if ((mods & RV_RIGMOD_TAPE) && tape_link(rb->name) && !b->kinematic && b->inv_mass > 0.0) {
            double inertia[3], mass;
            int ch, n = tape_index(rb->name, &ch);
            mass = TAPE_MASS_ROOT + (TAPE_MASS_TIP - TAPE_MASS_ROOT) * (double)(n - 1) / (double)(last[ch] > 1 ? last[ch] - 1 : 1);
            b->inv_mass = 1.0 / mass;
            rv_phys_shape_inertia(b->shape, b->size, mass, inertia);
            for (k = 0; k < 3; k++) b->inv_inertia[k] = inertia[k] != 0.0 ? 1.0 / inertia[k] : 0.0;
            b->lin_damping = TAPE_LIN_DAMP;
            b->ang_damping = TAPE_ANG_DAMP;
            touched = 1;
        }
        changed += touched;
    }
    if (mods & RV_RIGMOD_ARMS) hand_boxes(pr);
    if (mods & RV_RIGMOD_TAPE) {
        const double bend = TAPE_BEND_DEG * 3.14159265358979323846 / 180.0, twist = TAPE_TWIST_DEG * 3.14159265358979323846 / 180.0;
        for (i = 0; i < w->joint_count; i++) {
            RvPhysJointDesc *d = &w->joints[i].d;
            if (d->body_b < 0 || d->body_b >= pm->rigid_body_count || !tape_link(pm->rigid_bodies[d->body_b].name)) continue;
            d->ang_lo[0] = -bend;
            d->ang_hi[0] = bend;
            d->ang_lo[1] = -twist;
            d->ang_hi[1] = twist;
            d->ang_lo[2] = -bend;
            d->ang_hi[2] = bend;
        }
    }
    return changed;
}
