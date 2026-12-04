/* rv_alive_measure.c - measurements of Robin alive on the posed rig. See rv_alive_measure.h. */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rv_alive_int.h"
#include "rv_alive_measure.h"
#include "rv_scene.h"
#include "rv_xform.h"

#define PI_D 3.14159265358979323846
#define R2D (180.0 / PI_D)
#define SIDE9(base, s) ((base) + 9 * (s))

const char *const rv_alive_chain_names[RV_CHAIN_CLASSES] = {"hair", "skirt", "tape", "other"};

const char *const rv_alive_joint_names[9] = {"shoulder_elev", "shoulder_plane", "elbow_flex", "wrist_bend", "forearm_twist",
                                             "hip_flex", "hip_abd", "knee_flex", "ankle_plantar"};

int rv_alive_measure_init(RvAliveMeasure *m, const RvRig *rig, PmxError *err) {
    const PmxModel *pm = rig->models[rig->main_model].model;
    int i;
    memset(m, 0, sizeof *m);
    m->model = rig->main_model;
    for (i = 0; i < pm->vertex_count; i++) {
        const float *p = pm->vertices[i].position;
        if (p[1] < 0.18f && m->sole_n < RV_MEASURE_MAX_SOLE) {
            m->sole_vertex[m->sole_n] = i;
            m->sole_side[m->sole_n] = p[0] > 0.0f ? 0 : 1;
            m->sole_n++;
        }
    }
    if (m->sole_n < 8) {
        snprintf(err->message, sizeof err->message, "measure: found only %d shoe-sole vertices", m->sole_n);
        return -1;
    }
    {
        /* chains of simulated bones (rigid bodies in mode 1 or 2), from the last skinned bone in */
        unsigned char *sim = (unsigned char *)calloc((size_t)pm->bone_count + 1, 1), *has_child, *skin;
        int b, nb = 0;
        if (!sim) {
            snprintf(err->message, sizeof err->message, "measure: out of memory");
            return -1;
        }
        has_child = (unsigned char *)calloc((size_t)pm->bone_count + 1, 1);
        skin = (unsigned char *)calloc((size_t)pm->bone_count + 1, 1);
        if (!has_child || !skin) {
            free(sim);
            free(has_child);
            free(skin);
            snprintf(err->message, sizeof err->message, "measure: out of memory");
            return -1;
        }
        for (i = 0; i < pm->vertex_count; i++) {
            const PmxVertex *v = &pm->vertices[i];
            int nw = v->deform == PMX_DEFORM_BDEF1 ? 1 : v->deform == PMX_DEFORM_BDEF2 || v->deform == PMX_DEFORM_SDEF ? 2 : 4, j;
            for (j = 0; j < nw; j++)
                if (v->bone[j] >= 0 && v->bone[j] < pm->bone_count) skin[v->bone[j]] = 1;
        }
        for (i = 0; i < pm->rigid_body_count; i++)
            if (pm->rigid_bodies[i].physics_mode != 0 && pm->rigid_bodies[i].bone >= 0) sim[pm->rigid_bodies[i].bone] = 1;
        for (b = 0; b < pm->bone_count; b++)
            if (sim[b] && pm->bones[b].parent >= 0 && sim[pm->bones[b].parent]) has_child[pm->bones[b].parent] = 1;
        for (b = 0; b < pm->bone_count && m->chain_n < RV_MEASURE_MAX_CHAIN; b++) {
            int k = b, start = nb, last = -1, ns = 0;
            double rest = 0.0;
            const char *name = pm->bones[b].name;
            if (!sim[b] || has_child[b] || pm->bones[b].parent < 0) continue;
            while (sim[k] && !skin[k] && pm->bones[k].parent >= 0) k = pm->bones[k].parent; /* bare tip bones */
            while (k >= 0 && nb < RV_MEASURE_MAX_CHAIN_BONES) {
                int par = pm->bones[k].parent, anchor = !sim[k] || par < 0;
                m->chain_bone[nb] = k;
                m->chain_skin[nb++] = (unsigned char)(skin[k] || anchor);
                if (skin[k] || anchor) {
                    if (last >= 0) {
                        double d0 = pm->bones[k].position[0] - pm->bones[last].position[0];
                        double d1 = pm->bones[k].position[1] - pm->bones[last].position[1];
                        double d2 = pm->bones[k].position[2] - pm->bones[last].position[2];
                        rest += sqrt(d0 * d0 + d1 * d1 + d2 * d2);
                    }
                    last = k;
                    ns++;
                }
                if (anchor) break;
                k = par;
            }
            if (nb - start < 2 || ns < 2 || rest < 1e-6) {
                nb = start;
                continue;
            }
            m->chain_start[m->chain_n] = start;
            m->chain_rest[m->chain_n] = rest;
            m->chain_class[m->chain_n] = strstr(name, "Hair")    ? RV_CHAIN_HAIR
                                         : strstr(name, "Skirt") ? RV_CHAIN_SKIRT
                                         : strstr(name, "Tape")  ? RV_CHAIN_TAPE
                                                                 : RV_CHAIN_OTHER;
            m->chain_n++;
        }
        m->chain_start[m->chain_n] = nb;
        free(sim);
        free(has_child);
        free(skin);
    }
    /* the ribbon's links: every simulated body on a ribbon bone (named as the chain classes are) */
    for (i = 0; i < pm->rigid_body_count && m->tape_n < RV_MEASURE_MAX_TAPE; i++) {
        const PmxRigidBody *rb = &pm->rigid_bodies[i];
        if (rb->physics_mode == PMX_PHYSICS_FOLLOW_BONE || rb->bone < 0 || rb->bone >= pm->bone_count || !pm->bones[rb->bone].name ||
            !strstr(pm->bones[rb->bone].name, "Tape"))
            continue;
        m->tape_body[m->tape_n] = i;
        m->tape_bone[m->tape_n++] = rb->bone;
    }
    {
        /* the bodies that follow her arms: on a bone under either upper arm (the bones named in
           the table, left and right) */
        static const char *const upper[2] = {"\345\267\246\350\205\225", "\345\217\263\350\205\225"};
        unsigned char *arm = (unsigned char *)calloc((size_t)pm->bone_count + 1, 1);
        int s, b, changed = 1;
        if (!arm) {
            snprintf(err->message, sizeof err->message, "measure: out of memory");
            return -1;
        }
        for (s = 0; s < 2; s++) {
            b = rv_find_bone(pm, upper[s]);
            if (b >= 0) arm[b] = 1;
        }
        while (changed) {
            changed = 0;
            for (b = 0; b < pm->bone_count; b++)
                if (!arm[b] && pm->bones[b].parent >= 0 && arm[pm->bones[b].parent]) arm[b] = 1, changed = 1;
        }
        for (i = 0; i < pm->rigid_body_count && m->arm_n < RV_MEASURE_MAX_ARM; i++) {
            const PmxRigidBody *rb = &pm->rigid_bodies[i];
            if (rb->physics_mode == PMX_PHYSICS_FOLLOW_BONE && rb->bone >= 0 && rb->bone < pm->bone_count && arm[rb->bone])
                m->arm_body[m->arm_n++] = i;
        }
        free(arm);
    }
    return 0;
}

/* radius of a sphere about the body's centre that holds its shape */
static double body_reach(const RvPhysBody *b) {
    if (b->shape == RV_PHYS_BOX) return sqrt(b->size[0] * b->size[0] + b->size[1] * b->size[1] + b->size[2] * b->size[2]);
    if (b->shape == RV_PHYS_CAPSULE) return b->size[0] + 0.5 * b->size[1];
    return b->size[0];
}

/* Behind her back: more than this far behind the upright plane across her hips (units). The
   ribbon hangs from a knot about 0.8 behind that plane; hands held behind her back lie on her at
   1 to 1.5 behind it, and the ribbon hanging over them touches them 1.7 to 2.2 behind it. */
#define TAPE_BACK 1.0

/* where the ribbon is: see tape_front and tape_on_arm in rv_alive_measure.h */
static void measure_tape(const RvAliveMeasure *m, const RvSkel *sk, const double hips_r[9], const double hips_t[3], const RvPhysRig *phys,
                         RvAliveFrame *f) {
    double fwd[3] = {-hips_r[2], 0.0, -hips_r[8]}, len = sqrt(fwd[0] * fwd[0] + fwd[2] * fwd[2]);
    int i, j, k, nc, front = 0;
    if (m->tape_n == 0) return;
    if (len > 1e-9) fwd[0] /= len, fwd[2] /= len;
    for (i = 0; i < m->tape_n; i++) {
        int body = phys && m->tape_body[i] < phys->body_count ? m->tape_body[i] : -1;
        const double *p = body >= 0 ? phys->world.bodies[body].xf.t : sk->world[m->tape_bone[i]].t;
        if ((p[0] - hips_t[0]) * fwd[0] + (p[2] - hips_t[2]) * fwd[2] > 0.0) front++;
        if (body < 0) continue;
        for (j = 0; j < m->arm_n; j++) {
            const RvPhysBody *ba = &phys->world.bodies[body], *bb = &phys->world.bodies[m->arm_body[j]];
            RvPhysContactOut c[4];
            double reach = body_reach(ba) + body_reach(bb) + 0.05;
            if (rv_d3_dist(ba->xf.t, bb->xf.t) > reach) continue;
            nc = rv_phys_collide(&phys->world, body, m->arm_body[j], c, 4);
            for (k = 0; k < nc; k++)
                if ((c[k].point_b[0] - hips_t[0]) * fwd[0] + (c[k].point_b[2] - hips_t[2]) * fwd[2] > -TAPE_BACK) break;
            if (k < nc) {
                f->tape_on_arm++;
                break;
            }
        }
    }
    f->tape_front = (double)front / (double)m->tape_n;
}

static void yxz_deg(const double r[9], double out[3]) {
    double x = asin(r[5] < -1.0 ? 1.0 : r[5] > 1.0 ? -1.0 : -r[5]);
    out[0] = atan2(r[2], r[8]) * R2D;
    out[1] = x * R2D;
    out[2] = atan2(r[3], r[4]) * R2D;
}

static void dir_angles(const double r[9], double out[2]) {
    double f[3], m[3] = {0.0, 0.0, -1.0};
    f[0] = r[0] * m[0] + r[1] * m[1] + r[2] * m[2];
    f[1] = r[3] * m[0] + r[4] * m[1] + r[5] * m[2];
    f[2] = r[6] * m[0] + r[7] * m[1] + r[8] * m[2];
    rv_gaze_angles(f, &out[0], &out[1]);
}

static double angle_between(const double a[3], const double b[3]) {
    return rv_angle_deg(a, b);
}

static void sub_unit(double o[3], const double a[3], const double b[3]) {
    double n;
    o[0] = a[0] - b[0];
    o[1] = a[1] - b[1];
    o[2] = a[2] - b[2];
    n = sqrt(o[0] * o[0] + o[1] * o[1] + o[2] * o[2]);
    if (n > 1e-12) o[0] /= n, o[1] /= n, o[2] /= n;
}

static void to_local(double o[3], const double r[9], const double v[3]) {
    double t[3];
    t[0] = r[0] * v[0] + r[3] * v[1] + r[6] * v[2];
    t[1] = r[1] * v[0] + r[4] * v[1] + r[7] * v[2];
    t[2] = r[2] * v[0] + r[5] * v[1] + r[8] * v[2];
    memcpy(o, t, sizeof t);
}

static double q_angle(const double q[4]) {
    double w = fabs(q[3]);
    return 2.0 * acos(w > 1.0 ? 1.0 : w) * R2D;
}

void rv_alive_measure_frame(const RvAliveMeasure *m, const RvAlive *a, const RvRig *rig, const RvPhysRig *phys, RvAliveFrame *f) {
    const RvSkel *sk = &rig->models[m->model].skel;
    const PmxModel *pm = rig->models[m->model].model;
    double wr[RV_AB_COUNT][9], wt[RV_AB_COUNT][3], pts[2 * RV_MEASURE_MAX_SOLE], hull[2 * RV_MEASURE_MAX_SOLE + 2];
    double rest_ang[2];
    int i, s, n = 0, nh;
    memset(f, 0, sizeof *f);
    for (i = 0; i < RV_AB_COUNT; i++) {
        memcpy(wr[i], sk->world[a->bone[i]].r, sizeof wr[i]);
        memcpy(wt[i], sk->world[a->bone[i]].t, sizeof wt[i]);
    }
    f->t = a->t;
    f->action = a->sig.action;
    f->phase = a->sig.phase;
    f->jump_phase = a->sig.jump_phase;
    f->expr = a->sig.expr;
    f->air = a->sig.air;
    for (s = 0; s < 2; s++) {
        f->planted[s] = a->sig.planted[s];
        memcpy(f->ankle[s], wt[SIDE9(RV_AB_ANKLE_L, s)], sizeof f->ankle[s]);
        memcpy(f->ball[s], wt[SIDE9(RV_AB_TOE_EX_L, s)], sizeof f->ball[s]);
    }
    /* shoe soles: the floor contact */
    f->height = 1e30;
    for (i = 0; i < m->sole_n; i++) {
        const PmxVertex *v = &pm->vertices[m->sole_vertex[i]];
        double p[3] = {0.0, 0.0, 0.0}, w[4] = {1.0, 0.0, 0.0, 0.0};
        int nb = 1, k;
        if (v->deform == PMX_DEFORM_BDEF2 || v->deform == PMX_DEFORM_SDEF) {
            nb = 2;
            w[0] = v->weight[0];
            w[1] = 1.0 - v->weight[0];
        } else if (v->deform == PMX_DEFORM_BDEF4) {
            nb = 4;
            for (k = 0; k < 4; k++) w[k] = v->weight[k];
        }
        for (k = 0; k < nb; k++) {
            int b = v->bone[k];
            double d[3], q[3];
            if (b < 0 || w[k] == 0.0) continue;
            d[0] = v->position[0] - sk->rest[b][0];
            d[1] = v->position[1] - sk->rest[b][1];
            d[2] = v->position[2] - sk->rest[b][2];
            rv_xf_apply_dir(q, &sk->world[b], d);
            p[0] += w[k] * (q[0] + sk->world[b].t[0]);
            p[1] += w[k] * (q[1] + sk->world[b].t[1]);
            p[2] += w[k] * (q[2] + sk->world[b].t[2]);
        }
        if (p[1] < f->height) f->height = p[1];
        if (p[1] < 0.10) {
            pts[2 * n] = p[0];
            pts[2 * n + 1] = p[2];
            n++;
        }
    }
    rv_alive_com(a, (const double(*)[9])wr, (const double(*)[3])wt, f->com);
    f->support_n = n;
    nh = n >= 3 ? rv_alive_hull(pts, n, hull) : 0;
    f->margin = nh >= 3 && !f->air ? rv_alive_hull_dist(hull, nh, f->com[0], f->com[2]) : NAN;
    yxz_deg(wr[RV_AB_LOWER], f->pelvis);
    yxz_deg(wr[RV_AB_UPPER2], f->chest);
    yxz_deg(wr[RV_AB_HEAD], f->head);
    {
        double el[2], er[2];
        dir_angles(wr[RV_AB_EYE_L], el);
        dir_angles(wr[RV_AB_EYE_R], er);
        f->eye_dir[0] = 0.5 * (el[0] + er[0]);
        f->eye_dir[1] = 0.5 * (el[1] + er[1]);
    }
    dir_angles(wr[RV_AB_HEAD], f->head_dir);
    memcpy(f->gaze, a->sig.fix, sizeof f->gaze);
    memcpy(f->look, a->look, sizeof f->look);
    f->blink = a->sig.blink;
    f->lid = a->morph_w[RV_AM_BLINK];
    f->breath = a->sig.breath;
    f->weight = a->sig.weight;
    f->body_yaw = a->sig.body_yaw;
    /* rest angle between shin and foot, for the plantar flexion */
    for (s = 0; s < 2; s++) {
        double sh[3], ft[3];
        sub_unit(sh, a->rest[SIDE9(RV_AB_ANKLE_L, s)], a->rest[SIDE9(RV_AB_KNEE_L, s)]);
        sub_unit(ft, a->rest[SIDE9(RV_AB_TOE_EX_L, s)], a->rest[SIDE9(RV_AB_ANKLE_L, s)]);
        rest_ang[s] = angle_between(sh, ft);
    }
    for (s = 0; s < 2; s++) {
        double sx = s ? -1.0 : 1.0, up[3], fo[3], hd[3], th[3], shn[3], ft[3], l[3], q[4];
        sub_unit(up, wt[SIDE9(RV_AB_ELBOW_L, s)], wt[SIDE9(RV_AB_ARM_L, s)]);
        sub_unit(fo, wt[SIDE9(RV_AB_WRIST_L, s)], wt[SIDE9(RV_AB_ELBOW_L, s)]);
        sub_unit(hd, wt[SIDE9(RV_AB_HAND_TIP_L, s)], wt[SIDE9(RV_AB_WRIST_L, s)]);
        to_local(l, wr[RV_AB_UPPER2], up);
        /* elevation: the upper arm's angle from hanging straight down (0) to straight up (180);
           plane: the direction it is raised in, 0 out to the side, 90 forward, negative behind
           (meaningless while the arm hangs nearly straight down or up) */
        f->joint[s][0] = acos(l[1] < -1.0 ? 1.0 : l[1] > 1.0 ? -1.0 : -l[1]) * R2D;
        f->joint[s][1] = atan2(-l[2], sx * l[0]) * R2D;
        f->joint[s][2] = angle_between(up, fo);
        rv_skel_local_rotation(sk, a->bone[SIDE9(RV_AB_WRIST_L, s)], q);
        f->joint[s][3] = q_angle(q);
        rv_skel_local_rotation(sk, a->bone[SIDE9(RV_AB_WRIST_TWIST_L, s)], q);
        f->joint[s][4] = rv_q_twist_angle(q, a->ax_wrist_twist[s]) * R2D;
        sub_unit(th, wt[SIDE9(RV_AB_KNEE_L, s)], wt[SIDE9(RV_AB_LEG_L, s)]);
        sub_unit(shn, wt[SIDE9(RV_AB_ANKLE_L, s)], wt[SIDE9(RV_AB_KNEE_L, s)]);
        sub_unit(ft, wt[SIDE9(RV_AB_TOE_EX_L, s)], wt[SIDE9(RV_AB_ANKLE_L, s)]);
        to_local(l, wr[RV_AB_LOWER], th);
        f->joint[s][5] = atan2(-l[2], -l[1]) * R2D;
        f->joint[s][6] = atan2(sx * l[0], -l[1]) * R2D;
        f->joint[s][7] = angle_between(th, shn);
        f->joint[s][8] = rest_ang[s] - angle_between(shn, ft);
        (void)hd;
        f->hand_err[s] = a->sig.hand_err[s];
    }
    f->reach_guard = a->sig.reach_guard;
    f->smile_eyes = a->morph_w[RV_AM_SMILE_EYES];
    f->wa = a->morph_w[RV_AM_WA];
    f->wink = a->morph_w[RV_AM_WINK2_L] > a->morph_w[RV_AM_WINK2_R] ? a->morph_w[RV_AM_WINK2_L] : a->morph_w[RV_AM_WINK2_R];
    if (phys) {
        double sum = 0.0, vmax = 0.0;
        int nd = 0;
        for (i = 0; i < phys->body_count; i++) {
            const RvPhysBody *b = &phys->world.bodies[i];
            double v2;
            if (phys->mode[i] == 0) continue;
            v2 = b->v[0] * b->v[0] + b->v[1] * b->v[1] + b->v[2] * b->v[2];
            sum += v2;
            if (v2 > vmax) vmax = v2;
            nd++;
        }
        f->phys_vmax = sqrt(vmax);
        f->phys_vrms = nd ? sqrt(sum / nd) : 0.0;
    }
    for (i = 0; i < RV_CHAIN_CLASSES; i++) f->stretch_chain[i] = -1;
    for (i = 0; i < m->chain_n; i++) {
        double len = 0.0, st, at[3];
        int k, e = m->chain_start[i + 1];
        /* Bone transforms along the chain from the anchor out. With physics they come from the
           bodies as rv_physrig_writeback writes them: between steps the skeleton holds the pose
           the bodies were driven by, not the simulated one. */
        RvXform w = sk->world[m->chain_bone[e - 1]], wn;
        memcpy(at, w.t, sizeof at);
        for (k = e - 2; k >= m->chain_start[i]; k--) {
            int b = m->chain_bone[k], par = m->chain_bone[k + 1], body = phys ? phys->writer[b] : -1;
            double d0, d1, d2;
            if (body >= 0) {
                rv_xf_mul(&wn, &phys->world.bodies[body].xf, &phys->offset_inv[body]);
                if (phys->mode[body] == PMX_PHYSICS_DYNAMIC_BONE_ALIGNED) rv_xf_apply(wn.t, &w, sk->loc_t[b]);
            } else if (phys) {
                RvXform inv, rel;
                rv_xf_inverse(&inv, &sk->world[par]);
                rv_xf_mul(&rel, &inv, &sk->world[b]);
                rv_xf_mul(&wn, &w, &rel);
            } else {
                wn = sk->world[b];
            }
            if (m->chain_skin[k]) {
                d0 = wn.t[0] - at[0], d1 = wn.t[1] - at[1], d2 = wn.t[2] - at[2];
                len += sqrt(d0 * d0 + d1 * d1 + d2 * d2);
                memcpy(at, wn.t, sizeof at);
            }
            w = wn;
        }
        st = len / m->chain_rest[i] - 1.0;
        if (st > f->stretch[m->chain_class[i]]) {
            f->stretch[m->chain_class[i]] = st;
            f->stretch_chain[m->chain_class[i]] = i;
        }
    }
    measure_tape(m, sk, wr[RV_AB_LOWER], wt[RV_AB_LOWER], phys, f);
}

typedef struct CsvBuf {
    char *p;
    int n, cap, bad;
} CsvBuf;

static void ap(CsvBuf *b, const char *fmt, ...) {
    va_list ap_;
    int k;
    if (b->bad) return;
    va_start(ap_, fmt);
    k = vsnprintf(b->p + b->n, (size_t)(b->cap - b->n), fmt, ap_);
    va_end(ap_);
    if (k < 0 || k >= b->cap - b->n) {
        b->bad = 1;
        return;
    }
    b->n += k;
}

int rv_alive_csv_header(char *buf, int cap) {
    CsvBuf o = {buf, 0, cap, 0};
    CsvBuf *out = &o;
    int s, k;
    ap(out, "time,action,phase,jump_phase,expression,air,height,"
                 "footL_x,footL_y,footL_z,footR_x,footR_y,footR_z,ballL_x,ballL_y,ballL_z,ballR_x,ballR_y,ballR_z,"
                 "plantedL,plantedR,com_x,com_y,com_z,com_ground_x,com_ground_z,com_margin,support_points,"
                 "pelvis_yaw,pelvis_pitch,pelvis_roll,chest_yaw,chest_pitch,chest_roll,head_yaw,head_pitch,head_roll,"
                 "eye_yaw,eye_pitch,headdir_yaw,headdir_pitch,gaze_x,gaze_y,gaze_z,look_x,look_y,look_z,"
                 "blink,lid,breath,weight_left,body_yaw");
    for (s = 0; s < 2; s++)
        for (k = 0; k < 9; k++) ap(out, ",%s_%s", s ? "R" : "L", rv_alive_joint_names[k]);
    ap(out, ",hand_err_L,hand_err_R,reach_guard,smile_eyes,mouth_wa,wink,phys_vmax,phys_vrms,stretch_hair,stretch_skirt,stretch_tape,"
            "stretch_other,tape_front,tape_on_arm\n");
    return o.bad ? -1 : o.n;
}

int rv_alive_csv_row(char *buf, int cap, const RvAliveFrame *f) {
    CsvBuf o = {buf, 0, cap, 0};
    CsvBuf *out = &o;
    int s, k;
    ap(out, "%.6f,%s,%d,%d,%s,%d,%.5f", f->t, rv_alive_act_name(f->action), f->phase, f->jump_phase,
            rv_alive_expr_name(f->expr), f->air, f->height);
    for (s = 0; s < 2; s++) ap(out, ",%.5f,%.5f,%.5f", f->ankle[s][0], f->ankle[s][1], f->ankle[s][2]);
    for (s = 0; s < 2; s++) ap(out, ",%.5f,%.5f,%.5f", f->ball[s][0], f->ball[s][1], f->ball[s][2]);
    ap(out, ",%d,%d,%.5f,%.5f,%.5f,%.5f,%.5f,", f->planted[0], f->planted[1], f->com[0], f->com[1], f->com[2], f->com[0],
            f->com[2]);
    if (f->margin == f->margin) ap(out, "%.5f", f->margin);
    ap(out, ",%d", f->support_n);
    ap(out, ",%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f", f->pelvis[0], f->pelvis[1], f->pelvis[2], f->chest[0],
            f->chest[1], f->chest[2], f->head[0], f->head[1], f->head[2]);
    ap(out, ",%.4f,%.4f,%.4f,%.4f", f->eye_dir[0], f->eye_dir[1], f->head_dir[0], f->head_dir[1]);
    ap(out, ",%.4f,%.4f,%.4f,%.4f,%.4f,%.4f", f->gaze[0], f->gaze[1], f->gaze[2], f->look[0], f->look[1], f->look[2]);
    ap(out, ",%.5f,%.5f,%.5f,%.5f,%.4f", f->blink, f->lid, f->breath, f->weight, f->body_yaw);
    for (s = 0; s < 2; s++)
        for (k = 0; k < 9; k++) ap(out, ",%.4f", f->joint[s][k]);
    ap(out, ",%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%.4f,%.4f", f->hand_err[0], f->hand_err[1], f->reach_guard, f->smile_eyes, f->wa,
       f->wink, f->phys_vmax, f->phys_vrms);
    ap(out, ",%.5f,%.5f,%.5f,%.5f,%.4f,%d\n", f->stretch[0], f->stretch[1], f->stretch[2], f->stretch[3], f->tape_front,
       f->tape_on_arm);
    return o.bad ? -1 : o.n;
}

/* ------------------------------------------------------------------ statistics */

void rv_alive_stats_init(RvAliveStats *s, double dt) {
    int i, k;
    memset(s, 0, sizeof *s);
    s->dt = dt;
    s->margin_min = 1e30;
    s->blink_dur_min = 1e30;
    s->breath_last = -1.0;
    s->blink_last = -1.0;
    for (i = 0; i < 2; i++)
        for (k = 0; k < 9; k++) {
            s->jmin[i][k] = 1e30;
            s->jmax[i][k] = -1e30;
        }
}

void rv_alive_stats_add(RvAliveStats *s, const RvAliveFrame *f) {
    int i, k;
    double x, y;
    for (i = 0; i < 2; i++) {
        if (f->planted[i]) {
            if (!s->plant_on[i]) {
                memcpy(s->plant_ref[i], f->ball[i], sizeof s->plant_ref[i]);
                s->plant_on[i] = 1;
                s->plants[i]++;
            } else {
                double d = rv_d3_dist(f->ball[i], s->plant_ref[i]);
                if (d > s->drift[i]) s->drift[i] = d;
            }
        } else {
            s->plant_on[i] = 0;
        }
    }
    if (f->margin == f->margin && f->planted[0] && f->planted[1]) {
        if (f->margin < s->margin_min) s->margin_min = f->margin;
        s->margin_sum += f->margin;
        s->margin_n++;
        if (f->margin < 0.0) s->outside_n++;
    }
    for (i = 0; i < 2; i++) {
        /* the plane of elevation only means something with the arm raised (now and a step ago):
           its speed is taken only then, and its acceleration not at all */
        int plane_ok = f->joint[i][0] > 20.0 && f->joint[i][0] < 160.0 && s->jprev[i][0] > 20.0 && s->jprev[i][0] < 160.0;
        for (k = 0; k < 9; k++) {
            double v = f->joint[i][k], sp, ac;
            if (v < s->jmin[i][k]) s->jmin[i][k] = v;
            if (v > s->jmax[i][k]) s->jmax[i][k] = v;
            if (k == 1 && !plane_ok) {
                /* nothing */
            } else if (s->n > 0) {
                sp = (v - s->jprev[i][k]) / s->dt;
                if (fabs(sp) > s->jspeed_max[i][k]) s->jspeed_max[i][k] = fabs(sp);
                if (s->n > 1 && k != 1) {
                    ac = (sp - s->jvel_prev[i][k]) / s->dt;
                    if (fabs(ac) > s->jacc_max[i][k]) s->jacc_max[i][k] = fabs(ac);
                }
                s->jvel_prev[i][k] = sp;
            }
            s->jprev[i][k] = v;
        }
    }
    /* blinks: a closure from below 0.05 that passes 0.5 */
    if (!s->in_blink && f->blink > 0.05 && s->blink_prev <= 0.05) {
        s->in_blink = 1;
        s->blink_start = f->t;
    }
    if (s->in_blink && f->blink <= 0.05) {
        double dur = f->t - s->blink_start;
        s->in_blink = 0;
        s->blinks++;
        s->blink_dur_sum += dur;
        if (dur < s->blink_dur_min) s->blink_dur_min = dur;
        if (dur > s->blink_dur_max) s->blink_dur_max = dur;
        if (s->blink_last >= 0.0) {
            double iv = s->blink_start - s->blink_last;
            s->blink_iv_sum += iv;
            s->blink_iv_sq += iv * iv;
            s->blink_iv_n++;
        }
        s->blink_last = s->blink_start;
    }
    s->blink_prev = f->blink;
    /* breaths: the volume rising through 0.3 */
    if (f->breath >= 0.3 && s->breath_prev < 0.3) {
        if (s->breath_last >= 0.0) {
            double iv = f->t - s->breath_last;
            s->breath_iv_sum += iv;
            s->breath_iv_sq += iv * iv;
            s->breath_iv_n++;
        }
        s->breath_last = f->t;
        s->breaths++;
    }
    s->breath_prev = f->breath;
    /* flights */
    if (f->air) {
        s->air_time += s->dt;
        if (!s->air_prev) s->jumps++;
    }
    if (f->height > s->max_height && f->air) s->max_height = f->height;
    s->air_prev = f->air;
    if (f->action != s->act_prev && f->action != RV_ACT_NONE) s->actions[f->action]++;
    s->act_prev = f->action;
    if (f->phys_vmax > s->phys_vmax) s->phys_vmax = f->phys_vmax;
    s->phys_vrms_sum += f->phys_vrms;
    {
        int c;
        for (c = 0; c < RV_CHAIN_CLASSES; c++) {
            if (f->stretch[c] > s->stretch_max[c]) s->stretch_max[c] = f->stretch[c];
            if (f->action >= 0 && f->action < RV_ACT_COUNT && f->stretch[c] > s->stretch_act[f->action][c])
                s->stretch_act[f->action][c] = f->stretch[c];
        }
    }
    x = f->joint[0][0];
    y = f->joint[1][0];
    s->lr_sx += x;
    s->lr_sy += y;
    s->lr_sxx += x * x;
    s->lr_syy += y * y;
    s->lr_sxy += x * y;
    for (i = 0; i < 2; i++)
        if (f->hand_err[i] > s->hand_err_max) s->hand_err_max = f->hand_err[i];
    if (f->reach_guard > s->reach_guard_max) s->reach_guard_max = f->reach_guard;
    s->n++;
}

void rv_alive_stats_print(const RvAliveStats *s, FILE *out) {
    double T = (double)s->n * s->dt, n = (double)s->n;
    int i, k;
    fprintf(out, "run: %lld steps, %.2f s\n", s->n, T);
    fprintf(out, "feet: largest move of a planted ball contact L %.5f, R %.5f units (%lld and %lld plantings)\n", s->drift[0],
            s->drift[1], s->plants[0], s->plants[1]);
    if (s->margin_n)
        fprintf(out, "centre of mass inside the support (both feet down, %lld steps): min %.4f, mean %.4f units; outside in %lld steps\n",
                s->margin_n, s->margin_min, s->margin_sum / (double)s->margin_n, s->outside_n);
    fprintf(out, "flight: %lld take-offs, %.2f s in the air, highest sole %.3f units above the floor\n", s->jumps, s->air_time,
            s->max_height);
    fprintf(out, "actions:");
    for (i = 1; i < RV_ACT_COUNT; i++) fprintf(out, " %s %lld", rv_alive_act_name(i), s->actions[i]);
    fprintf(out, "\n");
    fprintf(out, "joints (deg; min..max, peak speed deg/s, peak acceleration deg/s^2):\n");
    for (k = 0; k < 9; k++)
        for (i = 0; i < 2; i++)
            fprintf(out, "  %s %-14s %8.2f..%8.2f  speed %8.1f  acc %10.0f\n", i ? "R" : "L", rv_alive_joint_names[k], s->jmin[i][k],
                    s->jmax[i][k], s->jspeed_max[i][k], s->jacc_max[i][k]);
    if (s->blinks) {
        double mean = s->blink_iv_n ? s->blink_iv_sum / (double)s->blink_iv_n : 0.0;
        double var = s->blink_iv_n > 1 ? s->blink_iv_sq / (double)s->blink_iv_n - mean * mean : 0.0;
        fprintf(out, "blinks: %lld (%.1f per minute), duration mean %.3f s (%.3f..%.3f), interval mean %.2f s, CV %.2f\n", s->blinks,
                (double)s->blinks * 60.0 / T, s->blink_dur_sum / (double)s->blinks, s->blink_dur_min, s->blink_dur_max, mean,
                mean > 0.0 ? sqrt(var > 0.0 ? var : 0.0) / mean : 0.0);
    }
    if (s->breath_iv_n) {
        double mean = s->breath_iv_sum / (double)s->breath_iv_n, var = s->breath_iv_sq / (double)s->breath_iv_n - mean * mean;
        fprintf(out, "breaths: %lld (%.1f per minute), period mean %.2f s, CV %.2f\n", s->breaths, 60.0 / mean, mean,
                sqrt(var > 0.0 ? var : 0.0) / mean);
    }
    {
        double cov = s->lr_sxy / n - (s->lr_sx / n) * (s->lr_sy / n), vx = s->lr_sxx / n - (s->lr_sx / n) * (s->lr_sx / n);
        double vy = s->lr_syy / n - (s->lr_sy / n) * (s->lr_sy / n);
        fprintf(out, "left/right upper-arm elevation correlation %.3f (1 would be mirror images)\n",
                vx > 0.0 && vy > 0.0 ? cov / sqrt(vx * vy) : 0.0);
    }
    fprintf(out, "IK: worst wrist miss %.4f units; centre lowered for the legs' reach at most %.4f units\n", s->hand_err_max,
            s->reach_guard_max);
    fprintf(out, "physics: dynamic bodies fastest %.2f units/s, mean RMS %.3f units/s\n", s->phys_vmax, s->phys_vrms_sum / n);
    fprintf(out, "chain stretch, largest (%% over rest length)   hair skirt  tape other: %5.1f %5.1f %5.1f %5.1f\n", 100.0 * s->stretch_max[0],
            100.0 * s->stretch_max[1], 100.0 * s->stretch_max[2], 100.0 * s->stretch_max[3]);
    for (i = 0; i < RV_ACT_COUNT; i++)
        if (i == RV_ACT_NONE || s->actions[i] > 0)
            fprintf(out, "  during %-9s                                       %5.1f %5.1f %5.1f %5.1f\n",
                    i == RV_ACT_NONE ? "idle" : rv_alive_act_name(i), 100.0 * s->stretch_act[i][0], 100.0 * s->stretch_act[i][1],
                    100.0 * s->stretch_act[i][2], 100.0 * s->stretch_act[i][3]);
}

void rv_alive_stats_contact(RvAliveStats *s, int action, double t, const RvContactFrame *c) {
    int k, h;
    if (action < 0 || action >= RV_ACT_COUNT) action = RV_ACT_NONE;
    s->contact_n[action]++;
    for (k = 0; k < RV_CONTACT_KINDS; k++) {
        double d = 0.0;
        int b = -1;
        for (h = 0; h < 2; h++)
            if (c->depth[h][k] > d) {
                d = c->depth[h][k];
                b = c->bone[h][k];
            }
        if (d > RV_STATS_CONTACT_OVER) s->contact_over[action][k]++;
        if (d > s->contact_max[action][k]) {
            s->contact_max[action][k] = d;
            s->contact_bone[action][k] = b;
            s->contact_t[action][k] = t;
        }
    }
}

void rv_alive_stats_print_contact(const RvAliveStats *s, const PmxModel *pm, FILE *out) {
    int i, k;
    long long n = 0;
    for (i = 0; i < RV_ACT_COUNT; i++) n += s->contact_n[i];
    if (n == 0) return;
    fprintf(out, "hands inside her (skinned mesh; deepest hand vertex, units, 1 unit = 8 cm; %% of samples deeper than %.2f):\n",
            RV_STATS_CONTACT_OVER);
    for (i = 0; i < RV_ACT_COUNT; i++) {
        if (s->contact_n[i] == 0) continue;
        fprintf(out, "  %-9s %5lld samples:", i == RV_ACT_NONE ? "idle" : rv_alive_act_name(i), s->contact_n[i]);
        for (k = 0; k < RV_CONTACT_KINDS; k++) {
            int b = s->contact_bone[i][k];
            fprintf(out, "  %s %.3f (%4.1f %%%s%s at %.2f s)", k == RV_CONTACT_SOLID ? "solid" : "soft", s->contact_max[i][k],
                    100.0 * (double)s->contact_over[i][k] / (double)s->contact_n[i], b >= 0 && pm ? ", " : "",
                    b >= 0 && pm && pm->bones[b].name ? pm->bones[b].name : "", s->contact_t[i][k]);
        }
        fprintf(out, "\n");
    }
}
