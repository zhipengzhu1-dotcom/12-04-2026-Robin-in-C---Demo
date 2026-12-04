/* rv_scene.c - assemble the drawable scene from a generated asset catalog. */
#include <stdlib.h>
#include <string.h>
#include "rv_math.h"
#include "rv_scene.h"
#include "rv_util.h"

/* MMD standard bone names, UTF-8 (escaped so the source stays ASCII) */
#define BONE_HEAD "\351\240\255"              /* U+982D */
#define BONE_LEFT_EYE "\345\267\246\347\233\256"  /* U+5DE6 U+76EE */
#define BONE_RIGHT_EYE "\345\217\263\347\233\256" /* U+53F3 U+76EE */

/* Texture paths compare with '\' and '/' equal and ASCII letters case-folded, as Windows would
   resolve them when MMD opens the file. */
static int same_path(const char *a, const char *b) {
    for (;; a++, b++) {
        unsigned char ca = (unsigned char)*a, cb = (unsigned char)*b;
        if (ca == '\\') ca = '/';
        if (cb == '\\') cb = '/';
        if (ca >= 'A' && ca <= 'Z') ca = (unsigned char)(ca - 'A' + 'a');
        if (cb >= 'A' && cb <= 'Z') cb = (unsigned char)(cb - 'A' + 'a');
        if (ca != cb) return 0;
        if (ca == 0) return 1;
    }
}

int rv_find_bone(const PmxModel *model, const char *utf8_name) {
    int i;
    for (i = 0; i < model->bone_count; i++)
        if (model->bones[i].name && strcmp(model->bones[i].name, utf8_name) == 0) return i;
    return -1;
}

int rv_scene_find_model(const RvScene *scene, const char *symbol) {
    int i;
    for (i = 0; i < scene->model_count; i++)
        if (strcmp(scene->models[i].symbol, symbol) == 0) return i;
    return -1;
}

static int add_model(RvScene *s, const PmxModelFile *mf, PmxError *err) {
    RvSceneModel *sm = &s->models[s->model_count];
    const PmxModel *m = mf->model;
    int t, v;
    memset(sm, 0, sizeof *sm);
    sm->model = m;
    sm->symbol = mf->symbol;
    sm->texture_ref = (int *)malloc(sizeof(int) * (size_t)(m->texture_count > 0 ? m->texture_count : 1));
    if (!sm->texture_ref) {
        rv_set_error(err, "out of memory");
        return -1;
    }
    for (t = 0; t < m->texture_count; t++) {
        int k, found = -1;
        for (k = 0; k < s->texture_count; k++)
            if (same_path(m->textures[t], s->textures[k]->path)) {
                found = k;
                break;
            }
        sm->texture_ref[t] = found;
    }
    /* every texture slot a material uses must resolve */
    for (t = 0; t < m->material_count; t++) {
        const PmxMaterial *mat = &m->materials[t];
        const int32_t slots[3] = {mat->texture, mat->sphere_texture, mat->toon_shared ? -1 : mat->toon};
        int k;
        for (k = 0; k < 3; k++) {
            int32_t idx = slots[k];
            if (idx < 0) continue;
            if (idx >= m->texture_count) {
                rv_set_error(err, "%s material %d (%s) refers to texture %ld of %ld", mf->symbol, t, mat->name,
                             (long)idx, (long)m->texture_count);
                free(sm->texture_ref);
                return -1;
            }
            if (sm->texture_ref[idx] < 0) {
                rv_set_error(err, "%s material %d (%s) uses texture \"%s\", which is not in the catalog", mf->symbol,
                             t, mat->name, m->textures[idx]);
                free(sm->texture_ref);
                return -1;
            }
        }
    }
    if (m->vertex_count > 0) {
        rv_v3_copy(sm->bbox_min, m->vertices[0].position);
        rv_v3_copy(sm->bbox_max, m->vertices[0].position);
        for (v = 1; v < m->vertex_count; v++) {
            rv_v3_min(sm->bbox_min, sm->bbox_min, m->vertices[v].position);
            rv_v3_max(sm->bbox_max, sm->bbox_max, m->vertices[v].position);
        }
    }
    s->model_count++;
    return 0;
}

/* is catalog model symbol sym named in the comma-separated list (symbols, or without "robin_")? */
static int listed(const char *list, const char *sym) {
    const char *p = list;
    while (*p) {
        const char *c = strchr(p, ',');
        size_t n = c ? (size_t)(c - p) : strlen(p);
        if ((strlen(sym) == n && strncmp(sym, p, n) == 0) ||
            (strncmp(sym, "robin_", 6) == 0 && strlen(sym + 6) == n && strncmp(sym + 6, p, n) == 0))
            return 1;
        if (!c) break;
        p = c + 1;
    }
    return 0;
}

int rv_scene_init(RvScene *s, const PmxAssetCatalog *cat, PmxError *err) {
    return rv_scene_init_models(s, cat, NULL, err);
}

int rv_scene_init_models(RvScene *s, const PmxAssetCatalog *cat, const char *names, PmxError *err) {
    int i, body_file = -1, body_vertices = -1;
    memset(s, 0, sizeof *s);
    if (names && strcmp(names, "all") == 0) names = NULL;
    if (names) {
        /* every name must be a standalone model of the catalog */
        const char *p = names;
        while (*p) {
            const char *c = strchr(p, ',');
            size_t n = c ? (size_t)(c - p) : strlen(p);
            int found = 0;
            for (i = 0; i < cat->model_count && !found; i++) {
                char one[128];
                if (!cat->models[i].model || n >= sizeof one) continue;
                memcpy(one, p, n);
                one[n] = '\0';
                if (listed(one, cat->models[i].symbol)) found = 1;
            }
            if (!found) {
                rv_set_error(err, "no model \"%.*s\" in the catalog (models: body, wings, microphone)", (int)n, p);
                return -1;
            }
            if (!c) break;
            p = c + 1;
        }
    }
    if (cat->texture_count > RV_MAX_TEXTURES) {
        rv_set_error(err, "catalog has %ld textures; at most %d are supported", (long)cat->texture_count,
                     RV_MAX_TEXTURES);
        return -1;
    }
    for (i = 0; i < cat->texture_count; i++) {
        s->textures[i] = cat->textures[i].texture;
        s->texture_symbols[i] = cat->textures[i].symbol;
    }
    s->texture_count = cat->texture_count;
    for (i = 0; i < cat->model_count; i++) {
        const PmxModel *m = cat->models[i].model;
        if (m && m->vertex_count > body_vertices) {
            body_vertices = m->vertex_count;
            body_file = i;
        }
    }
    if (body_file < 0) {
        rv_set_error(err, "catalog \"%s\" holds no standalone model", cat->name);
        return -1;
    }
    if (names && !listed(names, cat->models[body_file].symbol)) {
        rv_set_error(err, "the model list \"%s\" leaves out the body (%s)", names, cat->models[body_file].symbol);
        return -1;
    }
    /* accessories first, the body last */
    for (i = 0; i <= cat->model_count; i++) {
        int f = i < cat->model_count ? i : body_file;
        if (i < cat->model_count && (i == body_file || !cat->models[i].model)) continue;
        if (i < cat->model_count && names && !listed(names, cat->models[i].symbol)) continue;
        if (s->model_count >= RV_MAX_MODELS) {
            rv_set_error(err, "more than %d models", RV_MAX_MODELS);
            rv_scene_free(s);
            return -1;
        }
        if (add_model(s, &cat->models[f], err) != 0) {
            rv_scene_free(s);
            return -1;
        }
    }
    s->body = s->model_count - 1;
    rv_v3_copy(s->bbox_min, s->models[0].bbox_min);
    rv_v3_copy(s->bbox_max, s->models[0].bbox_max);
    for (i = 1; i < s->model_count; i++) {
        rv_v3_min(s->bbox_min, s->bbox_min, s->models[i].bbox_min);
        rv_v3_max(s->bbox_max, s->bbox_max, s->models[i].bbox_max);
    }
    {
        const PmxModel *body = s->models[s->body].model;
        int head = rv_find_bone(body, BONE_HEAD);
        int le = rv_find_bone(body, BONE_LEFT_EYE), re = rv_find_bone(body, BONE_RIGHT_EYE);
        if (head >= 0) {
            s->have_head = 1;
            rv_v3_copy(s->head, body->bones[head].position);
        }
        if (le >= 0 && re >= 0) {
            s->have_eyes = 1;
            rv_v3_add(s->eyes, body->bones[le].position, body->bones[re].position);
            rv_v3_scale(s->eyes, s->eyes, 0.5f);
        }
    }
    return 0;
}

void rv_scene_free(RvScene *s) {
    int i;
    for (i = 0; i < s->model_count; i++) free(s->models[i].texture_ref);
    memset(s, 0, sizeof *s);
}
