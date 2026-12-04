/* rv_rig.c - several posable models that move together. See rv_rig.h. */
#include <stdlib.h>
#include <string.h>
#include "rv_rig.h"
#include "rv_util.h"

void rv_rig_free(RvRig *rig) {
    int i;
    for (i = 0; i < rig->model_count; i++) {
        rv_skel_free(&rig->models[i].skel);
        rv_skin_free(&rig->models[i].skin);
    }
    memset(rig, 0, sizeof *rig);
}

static void update_order(RvRig *rig) {
    int placed[RV_RIG_MAX_MODELS] = {0}, n = 0, i, j, progress = 1;
    while (n < rig->model_count && progress) {
        progress = 0;
        for (i = 0; i < rig->model_count; i++) {
            int ready = 1;
            if (placed[i]) continue;
            for (j = 0; j < rig->model_count; j++)
                if (rig->depends[i][j] && !placed[j]) ready = 0;
            if (ready) {
                placed[i] = 1;
                rig->eval_order[n++] = i;
                progress = 1;
            }
        }
    }
}

int rv_rig_init(RvRig *rig, int count, const PmxModel *const *models, const char *const *symbols, int main_model,
                PmxError *err) {
    int i;
    memset(rig, 0, sizeof *rig);
    if (count < 1 || count > RV_RIG_MAX_MODELS || main_model < 0 || main_model >= count) {
        rv_set_error(err, "rig: %d models (1..%d), main model %d", count, RV_RIG_MAX_MODELS, main_model);
        return -1;
    }
    for (i = 0; i < count; i++) {
        RvRigModel *rm = &rig->models[i];
        rm->model = models[i];
        rm->symbol = symbols ? symbols[i] : "";
        if (rv_skel_init(&rm->skel, models[i], err) != 0 || rv_skin_init(&rm->skin, models[i], err) != 0) {
            rv_error_prefix(err, "%s", rm->symbol);
            rv_skel_free(&rm->skel);
            rig->model_count = i;
            rv_rig_free(rig);
            return -1;
        }
        rig->model_count = i + 1;
    }
    rig->main_model = main_model;
    update_order(rig);
    return 0;
}

static int ends_with(const char *s, const char *suffix) {
    size_t a = strlen(s), b = strlen(suffix);
    return a >= b && strcmp(s + a - b, suffix) == 0;
}

int rv_rig_init_scene(RvRig *rig, const RvScene *scene, PmxError *err) {
    const PmxModel *models[RV_RIG_MAX_MODELS];
    const char *symbols[RV_RIG_MAX_MODELS];
    int i;
    for (i = 0; i < scene->model_count; i++) {
        models[i] = scene->models[i].model;
        symbols[i] = scene->models[i].symbol;
    }
    if (rv_rig_init(rig, scene->model_count, models, symbols, scene->body, err) != 0) return -1;
    for (i = 0; i < rig->model_count; i++)
        if (i != rig->main_model && ends_with(symbols[i], "_wings") && rv_rig_follow(rig, i, rig->main_model, err) < 0) {
            rv_rig_free(rig);
            return -1;
        }
    return 0;
}

int rv_rig_find_model(const RvRig *rig, const char *name) {
    int i;
    for (i = 0; i < rig->model_count; i++) {
        const char *s = rig->models[i].symbol;
        if (strcmp(s, name) == 0 || (strncmp(s, "robin_", 6) == 0 && strcmp(s + 6, name) == 0)) return i;
    }
    return -1;
}

/* does model a depend on model b, directly or through others? */
static int depends_on(const RvRig *rig, int a, int b, int depth) {
    int j;
    if (a == b) return 1;
    if (depth > RV_RIG_MAX_MODELS) return 1;
    for (j = 0; j < rig->model_count; j++)
        if (rig->depends[a][j] && depends_on(rig, j, b, depth + 1)) return 1;
    return 0;
}

int rv_rig_attach(RvRig *rig, int child, int child_bone, int parent, int parent_bone, const RvXform *offset,
                  PmxError *err) {
    if (child < 0 || child >= rig->model_count || parent < 0 || parent >= rig->model_count || child == parent) {
        rv_set_error(err, "attach: bad models %d -> %d", child, parent);
        return -1;
    }
    if (depends_on(rig, parent, child, 0)) {
        rv_set_error(err, "attach: %s already depends on %s", rig->models[parent].symbol, rig->models[child].symbol);
        return -1;
    }
    if (rv_skel_attach(&rig->models[child].skel, child_bone, &rig->models[parent].skel, parent_bone, offset, err) != 0)
        return -1;
    rig->depends[child][parent] = 1;
    update_order(rig);
    return 0;
}

int rv_rig_follow(RvRig *rig, int child, int parent, PmxError *err) {
    const RvSkel *pc;
    int b, n = 0;
    if (child < 0 || child >= rig->model_count || parent < 0 || parent >= rig->model_count) {
        rv_set_error(err, "follow: bad models %d -> %d", child, parent);
        return -1;
    }
    pc = &rig->models[child].skel;
    for (b = 0; b < pc->bone_count; b++) {
        int pb = rv_skel_find_bone(&rig->models[parent].skel, pc->model->bones[b].name);
        if (pb < 0) continue;
        if (rv_rig_attach(rig, child, b, parent, pb, NULL, err) != 0) return -1;
        n++;
    }
    return n;
}

int rv_rig_attach_spec(RvRig *rig, const char *spec, PmxError *err) {
    char buf[512], *eq, *c1, *c2;
    int cm, pm, cb, pb;
    if (strlen(spec) >= sizeof buf) {
        rv_set_error(err, "attach spec too long");
        return -1;
    }
    strcpy(buf, spec);
    eq = strchr(buf, '=');
    c1 = strchr(buf, ':');
    c2 = eq ? strchr(eq + 1, ':') : NULL;
    if (!eq || !c1 || c1 > eq || !c2) {
        rv_set_error(err, "attach spec \"%s\": expected CHILD_MODEL:BONE=PARENT_MODEL:BONE", spec);
        return -1;
    }
    *eq = *c1 = *c2 = '\0';
    cm = rv_rig_find_model(rig, buf);
    pm = rv_rig_find_model(rig, eq + 1);
    if (cm < 0 || pm < 0) {
        rv_set_error(err, "attach spec \"%s\": no model \"%s\"", spec, cm < 0 ? buf : eq + 1);
        return -1;
    }
    cb = rv_skel_find_bone(&rig->models[cm].skel, c1 + 1);
    pb = rv_skel_find_bone(&rig->models[pm].skel, c2 + 1);
    if (cb < 0 || pb < 0) {
        rv_set_error(err, "attach spec \"%s\": no bone \"%s\" in %s", spec, cb < 0 ? c1 + 1 : c2 + 1,
                     cb < 0 ? rig->models[cm].symbol : rig->models[pm].symbol);
        return -1;
    }
    return rv_rig_attach(rig, cm, cb, pm, pb, NULL, err);
}

void rv_rig_reset_pose(RvRig *rig) {
    int i;
    for (i = 0; i < rig->model_count; i++) {
        rv_skel_reset_pose(&rig->models[i].skel);
        rv_skin_reset_morphs(&rig->models[i].skin);
    }
}

/* the model a bone name goes to: main first, then the others; attached bones are skipped */
static int bone_target(const RvRig *rig, const char *name, int *bone) {
    int k;
    for (k = -1; k < rig->model_count; k++) {
        int m = k < 0 ? rig->main_model : k, b;
        if (k == rig->main_model) continue;
        b = rv_skel_find_bone(&rig->models[m].skel, name);
        if (b >= 0 && !rig->models[m].skel.attach[b].parent) {
            *bone = b;
            return m;
        }
    }
    return -1;
}

int rv_rig_resolve_bone(const RvRig *rig, const char *name, int *bone) {
    int m = bone_target(rig, name, bone);
    if (m < 0) *bone = -1;
    return m;
}

int rv_rig_resolve_ik(const RvRig *rig, const char *name, int *bone) {
    int k;
    for (k = -1; k < rig->model_count; k++) {
        int m = k < 0 ? rig->main_model : k, b;
        const RvSkel *s;
        if (k == rig->main_model) continue;
        s = &rig->models[m].skel;
        b = rv_skel_find_bone(s, name);
        if (b >= 0 && s->ik_index[b] >= 0) {
            *bone = b;
            return m;
        }
    }
    *bone = -1;
    return -1;
}

int rv_rig_resolve_morph(const RvRig *rig, const char *name, int *morph) {
    int k;
    for (k = -1; k < rig->model_count; k++) {
        int m = k < 0 ? rig->main_model : k, i;
        if (k == rig->main_model) continue;
        i = rv_skin_find_morph(&rig->models[m].skin, name);
        if (i >= 0) {
            *morph = i;
            return m;
        }
    }
    *morph = -1;
    return -1;
}

int rv_rig_set_bone(RvRig *rig, const char *name, const double t[3], const double q[4]) {
    int b, m = bone_target(rig, name, &b);
    if (m >= 0) rv_skel_set_bone(&rig->models[m].skel, b, t, q);
    return m;
}

int rv_rig_set_ik(RvRig *rig, const char *name, int on) {
    int k;
    for (k = -1; k < rig->model_count; k++) {
        int m = k < 0 ? rig->main_model : k;
        if (k == rig->main_model) continue;
        if (rv_skel_set_ik_by_name(&rig->models[m].skel, name, on) >= 0) return m;
    }
    return -1;
}

int rv_rig_set_morph(RvRig *rig, const char *name, float weight) {
    int k;
    for (k = -1; k < rig->model_count; k++) {
        int m = k < 0 ? rig->main_model : k, i;
        if (k == rig->main_model) continue;
        i = rv_skin_find_morph(&rig->models[m].skin, name);
        if (i >= 0) {
            rv_skin_set_morph(&rig->models[m].skin, i, weight);
            return m;
        }
    }
    return -1;
}

int rv_rig_apply_posefile(RvRig *rig, const RvPoseFile *pf, int only_model, int *unmatched, PmxError *err) {
    int i, missing = 0;
    for (i = 0; i < pf->count; i++) {
        const RvPoseEntry *e = &pf->entries[i];
        int ok;
        if (only_model >= 0) {
            RvRigModel *rm = &rig->models[only_model];
            if (e->kind == RV_POSE_BONE) {
                ok = rv_skel_set_bone_by_name(&rm->skel, e->name, e->t, e->q) >= 0;
            } else if (e->kind == RV_POSE_IK) {
                ok = rv_skel_set_ik_by_name(&rm->skel, e->name, e->on) >= 0;
            } else {
                int mi = rv_skin_find_morph(&rm->skin, e->name);
                ok = mi >= 0;
                if (ok) rv_skin_set_morph(&rm->skin, mi, (float)e->weight);
            }
            if (!ok) missing++;
            continue;
        }
        if (e->kind == RV_POSE_BONE)
            ok = rv_rig_set_bone(rig, e->name, e->t, e->q) >= 0;
        else if (e->kind == RV_POSE_IK)
            ok = rv_rig_set_ik(rig, e->name, e->on) >= 0;
        else
            ok = rv_rig_set_morph(rig, e->name, (float)e->weight) >= 0;
        if (!ok) {
            rv_set_error(err, "line %d: no model has %s \"%s\"", e->line,
                         e->kind == RV_POSE_BONE ? "a bone" : e->kind == RV_POSE_IK ? "an IK bone" : "a morph", e->name);
            return -1;
        }
    }
    if (unmatched) *unmatched = missing;
    return 0;
}

void rv_rig_evaluate(RvRig *rig, RvRigPhysicsHook hook, void *user) {
    int k;
    for (k = 0; k < rig->model_count; k++) rv_skel_begin(&rig->models[rig->eval_order[k]].skel);
    if (hook) hook(rig, user);
    for (k = 0; k < rig->model_count; k++) rv_skel_finish(&rig->models[rig->eval_order[k]].skel);
}

void rv_rig_skin(RvRig *rig, int model, float *positions, float *normals) {
    rv_skin_apply(&rig->models[model].skin, &rig->models[model].skel, positions, normals);
}
