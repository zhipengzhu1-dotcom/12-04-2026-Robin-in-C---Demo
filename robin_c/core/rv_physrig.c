/* rv_physrig.c - a model's rigid bodies and joints kept in step with its skeleton. See rv_physrig.h. */
#include <stdlib.h>
#include <string.h>
#include "rv_physrig.h"
#include "rv_util.h"

void rv_physrig_free(RvPhysRig *pr) {
    rv_phys_free(&pr->world);
    free(pr->bone);
    free(pr->mode);
    free(pr->writes);
    free(pr->offset);
    free(pr->offset_inv);
    free(pr->writer);
    free(pr->dirty);
    memset(pr, 0, sizeof *pr);
}

static void rest_xform(RvXform *x, const float pos[3], const float rot[3]) {
    double e[3];
    int k;
    for (k = 0; k < 3; k++) {
        e[k] = rot[k];
        x->t[k] = pos[k];
    }
    rv_phys_euler_mmd(x->r, e);
}

int rv_physrig_init(RvPhysRig *pr, const RvRig *rig, int model, const RvPhysParams *params, PmxError *err) {
    const RvSkel *s;
    const PmxModel *m;
    RvXform *rest = NULL;
    int i, nb, nbone;
    memset(pr, 0, sizeof *pr);
    if (model < 0 || model >= rig->model_count) {
        rv_set_error(err, "physics: no rig model %d", model);
        return -1;
    }
    s = &rig->models[model].skel;
    m = rig->models[model].model;
    nb = m->rigid_body_count;
    nbone = m->bone_count;
    pr->model = model;
    pr->pmx = m;
    pr->body_count = nb;
    if (rv_phys_init(&pr->world, params, err) != 0) return -1;
    pr->bone = (int *)calloc((size_t)(nb + 1), sizeof(int));
    pr->mode = (unsigned char *)calloc((size_t)(nb + 1), 1);
    pr->writes = (unsigned char *)calloc((size_t)(nb + 1), 1);
    pr->offset = (RvXform *)calloc((size_t)(nb + 1), sizeof(RvXform));
    pr->offset_inv = (RvXform *)calloc((size_t)(nb + 1), sizeof(RvXform));
    pr->writer = (int *)malloc(sizeof(int) * (size_t)(nbone + 1));
    pr->dirty = (unsigned char *)calloc((size_t)(nbone + 1), 1);
    rest = (RvXform *)calloc((size_t)(nb + 1), sizeof(RvXform));
    if (!pr->bone || !pr->mode || !pr->writes || !pr->offset || !pr->offset_inv || !pr->writer || !pr->dirty || !rest) {
        free(rest);
        rv_physrig_free(pr);
        rv_set_error(err, "out of memory");
        return -1;
    }
    for (i = 0; i < nbone; i++) pr->writer[i] = -1;
    for (i = 0; i < nb; i++) {
        const PmxRigidBody *rb = &m->rigid_bodies[i];
        RvPhysBodyDesc d;
        int b = rb->bone, k;
        if (b >= nbone) {
            free(rest);
            rv_physrig_free(pr);
            rv_set_error(err, "rigid body %d (%s) names bone %d of %d", i, rb->name, b, nbone);
            return -1;
        }
        rest_xform(&rest[i], rb->position, rb->rotation);
        pr->bone[i] = b >= 0 ? b : 0;
        pr->mode[i] = rb->physics_mode;
        /* offset = bone rest frame^-1 o body rest; the bone's rest frame is its rest position */
        pr->offset[i] = rest[i];
        for (k = 0; k < 3; k++) pr->offset[i].t[k] -= s->rest[pr->bone[i]][k];
        rv_xf_inverse(&pr->offset_inv[i], &pr->offset[i]);
        memset(&d, 0, sizeof d);
        d.shape = rb->shape;
        for (k = 0; k < 3; k++) d.size[k] = rb->size[k];
        d.mass = rb->mass;
        d.kinematic = rb->physics_mode == PMX_PHYSICS_FOLLOW_BONE;
        d.linear_damping = rb->linear_damping;
        d.angular_damping = rb->angular_damping;
        d.restitution = rb->restitution;
        d.friction = rb->friction;
        d.group = 1u << (rb->group & 15);
        d.mask = rb->no_collision_mask; /* the stored word is Bullet's mask as it is (README) */
        d.xf = rest[i];
        if (rv_phys_add_body(&pr->world, &d, err) < 0) {
            free(rest);
            rv_error_prefix(err, "rigid body %d (%s)", i, rb->name);
            rv_physrig_free(pr);
            return -1;
        }
        if (rb->physics_mode == PMX_PHYSICS_FOLLOW_BONE)
            pr->follow_count++;
        else if (rb->physics_mode == PMX_PHYSICS_DYNAMIC)
            pr->dynamic_count++;
        else
            pr->aligned_count++;
        if (rb->physics_mode != PMX_PHYSICS_FOLLOW_BONE && b >= 0) pr->writer[b] = i; /* the last one wins */
    }
    for (i = 0; i < nbone; i++)
        if (pr->writer[i] >= 0) {
            pr->writes[pr->writer[i]] = 1;
            pr->writer_count++;
        }
    for (i = 0; i < m->joint_count; i++) {
        const PmxJoint *pj = &m->joints[i];
        RvPhysJointDesc d;
        RvXform jw, inv;
        int k;
        if (pj->rigid_body_a < 0 || pj->rigid_body_a >= nb || pj->rigid_body_b < 0 || pj->rigid_body_b >= nb) {
            free(rest);
            rv_set_error(err, "joint %d (%s) connects bodies %d and %d of %d", i, pj->name, (int)pj->rigid_body_a,
                         (int)pj->rigid_body_b, nb);
            rv_physrig_free(pr);
            return -1;
        }
        memset(&d, 0, sizeof d);
        rest_xform(&jw, pj->position, pj->rotation);
        d.body_a = pj->rigid_body_a;
        d.body_b = pj->rigid_body_b;
        rv_xf_inverse(&inv, &rest[d.body_a]);
        rv_xf_mul(&d.frame_a, &inv, &jw);
        rv_xf_inverse(&inv, &rest[d.body_b]);
        rv_xf_mul(&d.frame_b, &inv, &jw);
        for (k = 0; k < 3; k++) {
            d.lin_lo[k] = pj->position_min[k];
            d.lin_hi[k] = pj->position_max[k];
            d.ang_lo[k] = pj->rotation_min[k];
            d.ang_hi[k] = pj->rotation_max[k];
            d.stiffness[k] = pj->spring_position[k];
            d.stiffness[3 + k] = pj->spring_rotation[k];
        }
        if (rv_phys_add_joint(&pr->world, &d, err) < 0) {
            free(rest);
            rv_error_prefix(err, "joint %d (%s)", i, pj->name);
            rv_physrig_free(pr);
            return -1;
        }
    }
    free(rest);
    return 0;
}

int rv_physrig_find_body(const RvPhysRig *pr, const char *name) {
    int i;
    for (i = 0; i < pr->body_count; i++)
        if (pr->pmx->rigid_bodies[i].name && strcmp(pr->pmx->rigid_bodies[i].name, name) == 0) return i;
    return -1;
}

static void body_from_bone(const RvPhysRig *pr, const RvSkel *s, int i, RvXform *xf) {
    rv_xf_mul(xf, &s->world[pr->bone[i]], &pr->offset[i]);
}

void rv_physrig_reset(RvPhysRig *pr, const RvRig *rig) {
    const RvSkel *s = &rig->models[pr->model].skel;
    int i;
    for (i = 0; i < pr->body_count; i++) {
        RvXform xf;
        body_from_bone(pr, s, i, &xf);
        rv_phys_place(&pr->world, i, &xf);
    }
    rv_phys_clear_contacts(&pr->world);
    pr->steps = 0;
}

void rv_physrig_step(RvPhysRig *pr, const RvRig *rig, double dt) {
    const RvSkel *s = &rig->models[pr->model].skel;
    int i;
    for (i = 0; i < pr->body_count; i++)
        if (pr->mode[i] == PMX_PHYSICS_FOLLOW_BONE) {
            RvXform xf;
            body_from_bone(pr, s, i, &xf);
            rv_phys_set_kinematic(&pr->world, i, &xf);
        }
    rv_phys_step(&pr->world, dt);
    pr->steps++;
}

void rv_physrig_writeback(RvRig *rig, void *user) {
    RvPhysRig *pr = (RvPhysRig *)user;
    RvSkel *s = &rig->models[pr->model].skel;
    const PmxModel *m = s->model;
    int k;
    memset(pr->dirty, 0, (size_t)s->bone_count);
    for (k = 0; k < s->order_before; k++) {
        int b = s->order[k], body = pr->writer[b], p = m->bones[b].parent;
        if (body >= 0) {
            RvXform w;
            rv_xf_mul(&w, &pr->world.bodies[body].xf, &pr->offset_inv[body]);
            if (pr->mode[body] == PMX_PHYSICS_DYNAMIC_BONE_ALIGNED) {
                if (p >= 0)
                    rv_xf_apply(w.t, &s->world[p], s->loc_t[b]);
                else
                    memcpy(w.t, s->loc_t[b], sizeof w.t);
            }
            rv_skel_override_world(s, b, &w);
            pr->dirty[b] = 1;
        } else if (p >= 0 && pr->dirty[p]) {
            rv_skel_refresh_world(s, b);
            pr->dirty[b] = 1;
        }
    }
}
