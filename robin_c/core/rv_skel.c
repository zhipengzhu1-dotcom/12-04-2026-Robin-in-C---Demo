/*
 * rv_skel.c - skeleton evaluation under MMD's rules. See rv_skel.h for the order and the meaning
 * of each step.
 *
 * Precision: everything is double. Rest offsets are differences of float positions, which are
 * exact in double, and at rest every rotation is the exact identity, so at rest each world
 * translation equals the stored bone position bit for bit and each skinning transform is the
 * exact identity.
 *
 * IK (CCD, as MMD-compatible players such as saba reconstruct MMD's solver):
 *   - On entry the links start from their own rotation (pose, FK). A hinge link (limits on one
 *     axis only, e.g. the knee: X in [-180, -0.5] degrees) starts from the twist of that rotation
 *     about its axis and from then on is only ever a rotation about that axis.
 *   - loops times: for each link in the stored order (the knee before the thigh), express the
 *     effector (target bone) and the goal (IK bone) in the link's axes and rotate the link to bring
 *     the effector toward the goal, by at most limit_angle per step:
 *       free link: about effector x goal, by their angle;
 *       hinge link: by the signed angle between the two directions projected on the plane normal
 *         to the axis; in the first loop, if the new angle falls outside the limits, the opposite
 *         sign is taken when that one is inside (or nearer the middle of the range), which is
 *         how MMD bends a straight knee the right way; then the angle is clamped to the limits;
 *       Euler-limited link: rotated as a free link, then its Euler angles clamped.
 *     Before each step, if the effector is within RV_IK_CLOSE_ENOUGH of the goal the solve stops
 *     (as in MMDAgent's reconstruction); so a chain already on its goal, as at rest, is not
 *     touched. After each loop the effector distance is compared with the best so far; when a
 *     loop does not improve it, the best rotations are restored and the solve stops (as in saba).
 *   - Afterwards the links' descendants that were already visited are recomputed, so the effector,
 *     the foot, and so on follow; bones visited later (the D bones, layer 1 after the IK bones)
 *     read the solved rotations through inheritance.
 */
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pmx_fs.h"
#include "rv_skel.h"
#include "rv_util.h"

#define ALLOC(p, n) ((p) = calloc((size_t)((n) > 0 ? (n) : 1), sizeof *(p)))

/* The solve stops once the effector is this close to the goal (MMD units). MMDAgent's
   reconstruction of MMD's solver stops at 0.01 (squared distance 1e-4); a tighter value keeps the
   feet on their targets. Either way a chain that already sits on its goal is left as it is. */
#define RV_IK_CLOSE_ENOUGH 1e-4

int rv_skel_find_bone(const RvSkel *s, const char *name) {
    int i;
    for (i = 0; i < s->bone_count; i++)
        if (s->model->bones[i].name && strcmp(s->model->bones[i].name, name) == 0) return i;
    return -1;
}

static int bone_key_less(const PmxModel *m, int a, int b) {
    const PmxBone *ba = &m->bones[a], *bb = &m->bones[b];
    int pa = (ba->flags & PMX_BONE_AFTER_PHYSICS) != 0, pb = (bb->flags & PMX_BONE_AFTER_PHYSICS) != 0;
    if (pa != pb) return pa < pb;
    if (ba->layer != bb->layer) return ba->layer < bb->layer;
    return a < b;
}

void rv_skel_free(RvSkel *s) {
    int i;
    if (s->ik) {
        for (i = 0; i < s->ik_count; i++) {
            free(s->ik[i].links);
            free(s->ik[i].path);
            free(s->ik[i].update);
            free(s->ik[i].save_q);
            free(s->ik[i].ang);
            free(s->ik[i].save_ang);
            free(s->ik[i].link_path_pos);
        }
    }
    free(s->ik);
    free(s->ik_index);
    free(s->order);
    free(s->rank);
    free(s->rest);
    free(s->rest_offset);
    free(s->pose_t);
    free(s->pose_q);
    free(s->ik_on);
    free(s->attach);
    free(s->own_q);
    free(s->inh_q);
    free(s->inh_t);
    free(s->loc_q);
    free(s->loc_t);
    free(s->ik_solved);
    free(s->overridden);
    free(s->dirty);
    free(s->world);
    free(s->skin);
    memset(s, 0, sizeof *s);
}

static int is_ancestor_or_self(const PmxModel *m, int anc, int b) {
    int guard = 0;
    while (b >= 0 && guard++ < 100000) {
        if (b == anc) return 1;
        b = m->bones[b].parent;
    }
    return 0;
}

static int build_ik(RvSkel *s, int bi, RvIkChain *c, PmxError *err) {
    RvIkChain *w = c;
    const PmxModel *m = s->model;
    const PmxIk *ik = &m->bones[bi].ik;
    int j, k, n = s->bone_count, top = -1, count;
    c->bone = bi;
    c->target = ik->target;
    c->loops = ik->loop_count > 0 ? ik->loop_count : 0;
    c->limit_angle = ik->limit_angle;
    c->link_count = ik->link_count > 0 ? ik->link_count : 0;
    if (c->target < 0 || c->target >= n) {
        rv_set_error(err, "bone %d (%s): IK target %ld is not a bone", bi, m->bones[bi].name, (long)c->target);
        return -1;
    }
    if (!ALLOC(c->links, c->link_count) || !ALLOC(w->save_q, c->link_count) || !ALLOC(w->ang, c->link_count) ||
        !ALLOC(w->save_ang, c->link_count) || !ALLOC(w->link_path_pos, c->link_count)) {
        rv_set_error(err, "out of memory");
        return -1;
    }
    for (j = 0; j < c->link_count; j++) {
        const PmxIkLink *l = &ik->links[j];
        RvIkLink *o = &c->links[j];
        int free_axes = 0, axis = 0;
        if (l->bone < 0 || l->bone >= n) {
            rv_set_error(err, "bone %d (%s): IK link %d is bone %ld, out of range", bi, m->bones[bi].name, j, (long)l->bone);
            return -1;
        }
        o->bone = l->bone;
        o->mode = RV_IK_LINK_FREE;
        if (l->has_limits) {
            for (k = 0; k < 3; k++) {
                o->lo[k] = l->limit_min[k];
                o->hi[k] = l->limit_max[k];
                if (o->lo[k] > o->hi[k]) { /* tolerate swapped bounds */
                    double t = o->lo[k];
                    o->lo[k] = o->hi[k];
                    o->hi[k] = t;
                }
                if (!(o->lo[k] == 0.0 && o->hi[k] == 0.0)) {
                    free_axes++;
                    axis = k;
                }
            }
            if (free_axes == 1) {
                o->mode = RV_IK_LINK_AXIS;
                o->axis = axis;
            } else {
                o->mode = RV_IK_LINK_EULER;
            }
        }
    }
    /* path: from the outermost link that is an ancestor of the target, down to the target */
    for (j = 0; j < c->link_count; j++) {
        int lb = c->links[j].bone;
        if (is_ancestor_or_self(m, lb, c->target) && (top < 0 || is_ancestor_or_self(m, lb, top))) top = lb;
    }
    count = 0;
    if (top >= 0) {
        int b = c->target;
        while (b >= 0) {
            count++;
            if (b == top) break;
            b = m->bones[b].parent;
        }
    }
    if (!ALLOC(c->path, count)) {
        rv_set_error(err, "out of memory");
        return -1;
    }
    c->path_count = count;
    if (count > 0) {
        int b = c->target;
        for (k = count - 1; k >= 0; k--) {
            c->path[k] = b;
            b = m->bones[b].parent;
        }
    }
    for (j = 0; j < c->link_count; j++) {
        w->link_path_pos[j] = -1;
        for (k = 0; k < c->path_count; k++)
            if (c->path[k] == c->links[j].bone) w->link_path_pos[j] = k;
    }
    /* bones to refresh after the solve: links and their descendants visited before the IK bone */
    if (!ALLOC(c->update, n)) {
        rv_set_error(err, "out of memory");
        return -1;
    }
    count = 0;
    for (k = 0; k < s->rank[bi]; k++) {
        int b = s->order[k];
        for (j = 0; j < c->link_count; j++)
            if (is_ancestor_or_self(m, c->links[j].bone, b)) {
                c->update[count++] = b;
                break;
            }
    }
    c->update_count = count;
    return 0;
}

int rv_skel_init(RvSkel *s, const PmxModel *m, PmxError *err) {
    int n = m->bone_count, i, j;
    memset(s, 0, sizeof *s);
    s->model = m;
    s->bone_count = n;
    if (!ALLOC(s->order, n) || !ALLOC(s->rank, n) || !ALLOC(s->rest, n) || !ALLOC(s->rest_offset, n) ||
        !ALLOC(s->pose_t, n) || !ALLOC(s->pose_q, n) || !ALLOC(s->ik_on, n) || !ALLOC(s->attach, n) ||
        !ALLOC(s->own_q, n) || !ALLOC(s->inh_q, n) || !ALLOC(s->inh_t, n) || !ALLOC(s->loc_q, n) ||
        !ALLOC(s->loc_t, n) || !ALLOC(s->ik_solved, n) || !ALLOC(s->overridden, n) || !ALLOC(s->dirty, n) ||
        !ALLOC(s->world, n) || !ALLOC(s->skin, n) || !ALLOC(s->ik_index, n)) {
        rv_skel_free(s);
        rv_set_error(err, "out of memory for %d bones", n);
        return -1;
    }
    for (i = 0; i < n; i++) {
        const PmxBone *b = &m->bones[i];
        if (b->parent < -1 || b->parent >= n || b->parent == i) {
            rv_set_error(err, "bone %d (%s): parent %ld is not a bone", i, b->name, (long)b->parent);
            rv_skel_free(s);
            return -1;
        }
        if ((b->flags & (PMX_BONE_INHERIT_ROTATION | PMX_BONE_INHERIT_TRANSLATION)) &&
            (b->inherit_parent < -1 || b->inherit_parent >= n)) {
            rv_set_error(err, "bone %d (%s): inherit source %ld is not a bone", i, b->name, (long)b->inherit_parent);
            rv_skel_free(s);
            return -1;
        }
        for (j = 0; j < 3; j++) {
            s->rest[i][j] = b->position[j];
            s->rest_offset[i][j] = b->parent >= 0 ? (double)b->position[j] - (double)m->bones[b->parent].position[j]
                                                  : (double)b->position[j];
        }
    }
    /* deform order: insertion sort keeps it simple and stable (1,067 bones) */
    for (i = 0; i < n; i++) {
        int b = i, k = i;
        while (k > 0 && bone_key_less(m, b, s->order[k - 1])) {
            s->order[k] = s->order[k - 1];
            k--;
        }
        s->order[k] = b;
    }
    s->order_before = 0;
    for (i = 0; i < n; i++) {
        s->rank[s->order[i]] = i;
        if (!(m->bones[s->order[i]].flags & PMX_BONE_AFTER_PHYSICS)) s->order_before = i + 1;
    }
    for (i = 0; i < n; i++)
        if (m->bones[i].parent >= 0 && s->rank[m->bones[i].parent] > s->rank[i]) s->out_of_order++;
    /* IK chains */
    for (i = 0; i < n; i++) {
        s->ik_index[i] = -1;
        if (m->bones[i].flags & PMX_BONE_IK) s->ik_count++;
    }
    s->ik = (RvIkChain *)calloc((size_t)(s->ik_count > 0 ? s->ik_count : 1), sizeof(RvIkChain));
    if (!s->ik) {
        rv_skel_free(s);
        rv_set_error(err, "out of memory");
        return -1;
    }
    for (i = 0, j = 0; i < n; i++)
        if (m->bones[i].flags & PMX_BONE_IK) {
            s->ik_index[i] = j;
            if (build_ik(s, i, &s->ik[j], err) != 0) {
                rv_skel_free(s);
                return -1;
            }
            j++;
        }
    rv_skel_reset_pose(s);
    rv_skel_evaluate(s);
    return 0;
}

void rv_skel_reset_pose(RvSkel *s) {
    int i;
    for (i = 0; i < s->bone_count; i++) {
        s->pose_t[i][0] = s->pose_t[i][1] = s->pose_t[i][2] = 0.0;
        rv_q_identity(s->pose_q[i]);
        s->ik_on[i] = 1;
    }
    s->stage = 0;
}

void rv_skel_set_bone(RvSkel *s, int bone, const double t[3], const double q[4]) {
    if (bone < 0 || bone >= s->bone_count) return;
    s->pose_t[bone][0] = t[0];
    s->pose_t[bone][1] = t[1];
    s->pose_t[bone][2] = t[2];
    rv_q_normalize(s->pose_q[bone], q);
    s->stage = 0;
}

void rv_skel_set_ik(RvSkel *s, int bone, int on) {
    if (bone < 0 || bone >= s->bone_count) return;
    s->ik_on[bone] = on ? 1 : 0;
    s->stage = 0;
}

int rv_skel_set_bone_by_name(RvSkel *s, const char *name, const double t[3], const double q[4]) {
    int b = rv_skel_find_bone(s, name);
    if (b >= 0) rv_skel_set_bone(s, b, t, q);
    return b;
}

int rv_skel_set_ik_by_name(RvSkel *s, const char *name, int on) {
    int b = rv_skel_find_bone(s, name);
    if (b < 0 || s->ik_index[b] < 0) return -1;
    rv_skel_set_ik(s, b, on);
    return b;
}

int rv_skel_attach(RvSkel *s, int bone, const RvSkel *parent, int parent_bone, const RvXform *offset, PmxError *err) {
    if (bone < 0 || bone >= s->bone_count || !parent || parent_bone < 0 || parent_bone >= parent->bone_count ||
        parent == s) {
        rv_set_error(err, "attach: bad bone (%d) or parent bone (%d)", bone, parent_bone);
        return -1;
    }
    if (!s->attach[bone].parent) s->attach_count++;
    s->attach[bone].parent = parent;
    s->attach[bone].parent_bone = parent_bone;
    if (offset)
        s->attach[bone].offset = *offset;
    else
        rv_skel_rest_offset(s, bone, parent, parent_bone, &s->attach[bone].offset);
    s->stage = 0;
    return 0;
}

void rv_skel_detach(RvSkel *s, int bone) {
    if (bone < 0 || bone >= s->bone_count || !s->attach[bone].parent) return;
    s->attach[bone].parent = NULL;
    s->attach_count--;
    s->stage = 0;
}

void rv_skel_rest_offset(const RvSkel *s, int bone, const RvSkel *parent, int parent_bone, RvXform *offset) {
    int k;
    rv_xf_identity(offset);
    for (k = 0; k < 3; k++) offset->t[k] = s->rest[bone][k] - parent->rest[parent_bone][k];
}

/* ------------------------------------------------------------------ evaluation */

static const double *fixed_axis_unit(const RvSkel *s, int b, double out[3]) {
    const float *a = s->model->bones[b].fixed_axis;
    double len = sqrt((double)a[0] * a[0] + (double)a[1] * a[1] + (double)a[2] * a[2]);
    if (!(len > 0.0)) return NULL;
    out[0] = a[0] / len;
    out[1] = a[1] / len;
    out[2] = a[2] / len;
    return out;
}

/* The bone's own rotation from the pose (before IK), honouring a fixed axis. */
static void pose_rotation(const RvSkel *s, int b, double q[4]) {
    double ax[3];
    if ((s->model->bones[b].flags & PMX_BONE_FIXED_AXIS) && fixed_axis_unit(s, b, ax))
        rv_q_twist(q, s->pose_q[b], ax);
    else
        rv_q_copy(q, s->pose_q[b]);
}

static void eval_local(RvSkel *s, int b) {
    const PmxBone *pb = &s->model->bones[b];
    int src = pb->inherit_parent, k;
    if (!s->ik_solved[b]) pose_rotation(s, b, s->own_q[b]);
    rv_q_identity(s->inh_q[b]);
    s->inh_t[b][0] = s->inh_t[b][1] = s->inh_t[b][2] = 0.0;
    if ((pb->flags & (PMX_BONE_INHERIT_ROTATION | PMX_BONE_INHERIT_TRANSLATION)) && src >= 0 && src != b) {
        const PmxBone *ps = &s->model->bones[src];
        double w = pb->inherit_weight;
        if (pb->flags & PMX_BONE_INHERIT_ROTATION) {
            double sq[4];
            if (pb->flags & PMX_BONE_INHERIT_LOCAL)
                rv_q_copy(sq, s->loc_q[src]);
            else if (s->ik_solved[src])
                rv_q_copy(sq, s->own_q[src]);
            else if (ps->flags & PMX_BONE_INHERIT_ROTATION)
                rv_q_copy(sq, s->inh_q[src]);
            else
                pose_rotation(s, src, sq);
            rv_q_pow(s->inh_q[b], sq, w);
        }
        if (pb->flags & PMX_BONE_INHERIT_TRANSLATION) {
            for (k = 0; k < 3; k++) {
                double st;
                if (pb->flags & PMX_BONE_INHERIT_LOCAL)
                    st = s->pose_t[src][k] + s->inh_t[src][k];
                else if (ps->flags & PMX_BONE_INHERIT_TRANSLATION)
                    st = s->inh_t[src][k];
                else
                    st = s->pose_t[src][k];
                s->inh_t[b][k] = st * w;
            }
        }
    }
    rv_q_mul(s->loc_q[b], s->own_q[b], s->inh_q[b]);
    rv_q_normalize(s->loc_q[b], s->loc_q[b]);
    for (k = 0; k < 3; k++) s->loc_t[b][k] = s->rest_offset[b][k] + s->pose_t[b][k] + s->inh_t[b][k];
}

static void eval_world(RvSkel *s, int b) {
    RvXform l;
    const RvSkelAttach *a = &s->attach[b];
    if (a->parent) {
        double t[3];
        RvXform tmp;
        t[0] = s->pose_t[b][0] + s->inh_t[b][0];
        t[1] = s->pose_t[b][1] + s->inh_t[b][1];
        t[2] = s->pose_t[b][2] + s->inh_t[b][2];
        rv_xf_from_tq(&l, t, s->loc_q[b]);
        rv_xf_mul(&tmp, &a->offset, &l);
        rv_xf_mul(&s->world[b], &a->parent->world[a->parent_bone], &tmp);
        return;
    }
    rv_xf_from_tq(&l, s->loc_t[b], s->loc_q[b]);
    if (s->model->bones[b].parent >= 0)
        rv_xf_mul(&s->world[b], &s->world[s->model->bones[b].parent], &l);
    else
        s->world[b] = l;
}

static void set_own(RvSkel *s, int b, const double q[4]) {
    rv_q_normalize(s->own_q[b], q);
    rv_q_mul(s->loc_q[b], s->own_q[b], s->inh_q[b]);
    rv_q_normalize(s->loc_q[b], s->loc_q[b]);
}

static void update_path(RvSkel *s, const RvIkChain *c, int from) {
    int k;
    for (k = from < 0 ? 0 : from; k < c->path_count; k++) eval_world(s, c->path[k]);
}

static void update_link(RvSkel *s, const RvIkChain *c, int j) {
    const RvIkChain *w = c;
    if (w->link_path_pos[j] >= 0)
        update_path(s, c, w->link_path_pos[j]);
    else
        eval_world(s, c->links[j].bone);
}

static double clampd(double v, double lo, double hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static void ik_step(RvSkel *s, RvIkChain *c, int j, int iteration, const double goal[3]) {
    RvIkChain *w = c;
    const RvIkLink *L = &c->links[j];
    int b = L->bone;
    const RvXform *W = &s->world[b];
    double d[3], e[3], g[3], q[4];
    if (b == c->target) return;
    d[0] = s->world[c->target].t[0] - W->t[0];
    d[1] = s->world[c->target].t[1] - W->t[1];
    d[2] = s->world[c->target].t[2] - W->t[2];
    rv_xf_apply_dir_inv(e, W, d);
    d[0] = goal[0] - W->t[0];
    d[1] = goal[1] - W->t[1];
    d[2] = goal[2] - W->t[2];
    rv_xf_apply_dir_inv(g, W, d);
    if (L->mode == RV_IK_LINK_AXIS) {
        double ax[3] = {0, 0, 0}, ep[3], gp[3], cr[3], de, dg, delta = 0.0, a0, na;
        int k;
        ax[L->axis] = 1.0;
        de = rv_d3_dot(e, ax);
        dg = rv_d3_dot(g, ax);
        for (k = 0; k < 3; k++) {
            ep[k] = e[k] - de * ax[k];
            gp[k] = g[k] - dg * ax[k];
        }
        if (rv_d3_length(ep) > 1e-12 && rv_d3_length(gp) > 1e-12) {
            rv_d3_cross(cr, ep, gp);
            delta = atan2(rv_d3_dot(cr, ax), rv_d3_dot(ep, gp));
        }
        delta = clampd(delta, -c->limit_angle, c->limit_angle);
        a0 = w->ang[j];
        na = a0 + delta;
        if (iteration == 0 && (na < L->lo[L->axis] || na > L->hi[L->axis])) {
            double alt = a0 - delta, lo = L->lo[L->axis], hi = L->hi[L->axis], mid = 0.5 * (lo + hi);
            if (alt > lo && alt < hi)
                na = alt;
            else if (fabs(mid - na) > fabs(mid - alt))
                na = alt;
        }
        na = clampd(na, L->lo[L->axis], L->hi[L->axis]);
        w->ang[j] = na;
        rv_q_from_axis_angle(q, ax, na);
    } else {
        double le = rv_d3_length(e), lg = rv_d3_length(g), dot, angle, axis[3], la, dq[4];
        int k;
        if (le < 1e-12 || lg < 1e-12) return;
        for (k = 0; k < 3; k++) {
            e[k] /= le;
            g[k] /= lg;
        }
        dot = clampd(rv_d3_dot(e, g), -1.0, 1.0);
        angle = acos(dot);
        if (angle < 1.0e-3 * 3.14159265358979323846 / 180.0) return; /* below 0.001 degrees: done */
        if (angle > c->limit_angle) angle = c->limit_angle;
        rv_d3_cross(axis, e, g);
        la = rv_d3_length(axis);
        if (la < 1e-12) { /* opposite directions: any axis normal to e */
            const double ux[3] = {1, 0, 0}, uy[3] = {0, 1, 0};
            rv_d3_cross(axis, e, fabs(e[0]) < 0.9 ? ux : uy);
            la = rv_d3_length(axis);
        }
        for (k = 0; k < 3; k++) axis[k] /= la;
        rv_q_from_axis_angle(dq, axis, angle);
        rv_q_mul(q, s->own_q[b], dq);
        if (L->mode == RV_IK_LINK_EULER) {
            double eu[3];
            rv_q_to_euler_xyz(eu, q);
            for (k = 0; k < 3; k++) eu[k] = clampd(eu[k], L->lo[k], L->hi[k]);
            rv_q_from_euler_xyz(q, eu);
        }
        if (s->model->bones[b].flags & PMX_BONE_FIXED_AXIS) {
            double fa[3];
            if (fixed_axis_unit(s, b, fa)) rv_q_twist(q, q, fa);
        }
    }
    set_own(s, b, q);
    update_link(s, c, j);
}

static void ik_solve(RvSkel *s, RvIkChain *c) {
    RvIkChain *w = c;
    double goal[3], best = DBL_MAX;
    int it, j, k, done = 0;
    memcpy(goal, s->world[c->bone].t, sizeof goal);
    /* start from FK; hinge links become pure rotations about their axis */
    for (j = 0; j < c->link_count; j++) {
        const RvIkLink *L = &c->links[j];
        int b = L->bone;
        if (L->mode == RV_IK_LINK_AXIS) {
            double ax[3] = {0, 0, 0}, q[4];
            ax[L->axis] = 1.0;
            w->ang[j] = rv_q_twist_angle(s->own_q[b], ax);
            rv_q_from_axis_angle(q, ax, w->ang[j]);
            set_own(s, b, q);
        }
        w->save_ang[j] = w->ang[j];
        rv_q_copy(w->save_q[j], s->own_q[b]);
    }
    update_path(s, c, 0);
    for (j = 0; j < c->link_count; j++)
        if (w->link_path_pos[j] < 0) eval_world(s, c->links[j].bone);
    c->iterations = 0;
    for (it = 0; it < c->loops && !done; it++) {
        double dist;
        int steps = 0;
        for (j = 0; j < c->link_count; j++) {
            /* close enough: stop (so a chain already on its goal, as at rest, is left alone) */
            if (rv_d3_dist(s->world[c->target].t, goal) < RV_IK_CLOSE_ENOUGH) {
                done = 1;
                break;
            }
            ik_step(s, c, j, it, goal);
            steps++;
        }
        if (steps) c->iterations++;
        dist = rv_d3_dist(s->world[c->target].t, goal);
        if (dist < best) {
            best = dist;
            for (j = 0; j < c->link_count; j++) {
                rv_q_copy(w->save_q[j], s->own_q[c->links[j].bone]);
                w->save_ang[j] = w->ang[j];
            }
        } else {
            for (j = 0; j < c->link_count; j++) {
                set_own(s, c->links[j].bone, w->save_q[j]);
                w->ang[j] = w->save_ang[j];
            }
            update_path(s, c, 0);
            for (j = 0; j < c->link_count; j++)
                if (w->link_path_pos[j] < 0) eval_world(s, c->links[j].bone);
            break;
        }
    }
    for (j = 0; j < c->link_count; j++) s->ik_solved[c->links[j].bone] = 1;
    for (k = 0; k < c->update_count; k++) eval_world(s, c->update[k]);
    c->solved = 1;
    c->distance = rv_d3_dist(s->world[c->target].t, goal);
}

static void visit(RvSkel *s, int b) {
    eval_local(s, b);
    eval_world(s, b);
    if (s->ik_index[b] >= 0) {
        RvIkChain *c = &s->ik[s->ik_index[b]];
        if (s->ik_on[b] && c->link_count > 0) {
            ik_solve(s, c);
        } else {
            c->solved = 0;
            c->iterations = 0;
            c->distance = rv_d3_dist(s->world[c->target].t, s->world[b].t);
        }
    }
}

void rv_skel_begin(RvSkel *s) {
    int k;
    memset(s->ik_solved, 0, (size_t)s->bone_count);
    memset(s->overridden, 0, (size_t)s->bone_count);
    for (k = 0; k < s->order_before; k++) visit(s, s->order[k]);
    s->stage = 1;
}

void rv_skel_override_world(RvSkel *s, int bone, const RvXform *world) {
    if (bone < 0 || bone >= s->bone_count) return;
    s->world[bone] = *world;
    s->overridden[bone] = 1;
}

void rv_skel_refresh_world(RvSkel *s, int bone) {
    if (bone < 0 || bone >= s->bone_count) return;
    eval_world(s, bone);
}

void rv_skel_finish(RvSkel *s) {
    int k, b;
    if (s->stage != 1) rv_skel_begin(s);
    for (k = 0; k < s->order_before; k++) {
        int p, d;
        b = s->order[k];
        if (s->overridden[b]) {
            s->dirty[b] = 1;
            continue;
        }
        p = s->model->bones[b].parent;
        d = s->attach[b].parent != NULL || (p >= 0 && s->dirty[p]);
        if (d) eval_world(s, b);
        s->dirty[b] = (unsigned char)d;
    }
    for (k = s->order_before; k < s->bone_count; k++) visit(s, s->order[k]);
    for (b = 0; b < s->bone_count; b++) {
        const RvXform *w = &s->world[b];
        RvXform *o = &s->skin[b];
        double rp[3];
        memcpy(o->r, w->r, sizeof o->r);
        rv_xf_apply_dir(rp, w, s->rest[b]);
        o->t[0] = w->t[0] - rp[0];
        o->t[1] = w->t[1] - rp[1];
        o->t[2] = w->t[2] - rp[2];
    }
    s->stage = 2;
}

void rv_skel_evaluate(RvSkel *s) {
    rv_skel_begin(s);
    rv_skel_finish(s);
}

const RvXform *rv_skel_world(const RvSkel *s, int bone) {
    return &s->world[bone];
}

void rv_skel_world_position(const RvSkel *s, int bone, double out[3]) {
    memcpy(out, s->world[bone].t, 3 * sizeof(double));
}

void rv_skel_local_rotation(const RvSkel *s, int bone, double q[4]) {
    rv_q_copy(q, s->loc_q[bone]);
}

int rv_skel_write_bones(const RvSkel *s, const char *path, PmxError *err) {
    size_t cap = 4096, len = 0;
    char *buf = (char *)malloc(cap);
    int b, rc;
    if (!buf) {
        rv_set_error(err, "out of memory");
        return -1;
    }
    for (b = 0; b < s->bone_count; b++) {
        char line[512];
        const double *t = s->world[b].t;
        int n = snprintf(line, sizeof line, "%d\t%s\t%.9g\t%.9g\t%.9g\n", b, s->model->bones[b].name, t[0], t[1], t[2]);
        if (n < 0 || n >= (int)sizeof line) {
            free(buf);
            rv_set_error(err, "bone %d: line too long", b);
            return -1;
        }
        if (len + (size_t)n + 1 > cap) {
            char *nb;
            while (len + (size_t)n + 1 > cap) cap *= 2;
            nb = (char *)realloc(buf, cap);
            if (!nb) {
                free(buf);
                rv_set_error(err, "out of memory");
                return -1;
            }
            buf = nb;
        }
        memcpy(buf + len, line, (size_t)n);
        len += (size_t)n;
    }
    rc = pmx_fs_make_parent_dirs(path, err);
    if (rc == 0) rc = pmx_fs_write_file(path, buf, len, err);
    free(buf);
    return rc;
}
