/*
 * pmx_verify - round-trip check of the generated C data.
 *
 *   pmx_verify [--input DIR] [--output DIR]
 *
 * Everything this program writes comes from the compiled-in generated sources:
 *   - each model: the typed PmxModel (for a variant, pmx_patch_apply on its base) is serialised
 *     by pmx_write, field by field;
 *   - each texture: its compiled-in byte array.
 * Each file is written to the output folder, read back from disk, and compared byte for byte
 * with the original in the input folder. The originals are read only for that comparison.
 * It also checks that every file of the input folder is in the catalog, and runs a self-test
 * of pmx_patch_diff/pmx_patch_apply that touches all nine record sections.
 * Prints PASS/FAIL per file; exits 1 if anything failed.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "default_paths.h"
#include "pmx.h"
#include "pmx_assets.h"
#include "pmx_fs.h"

static int g_pass, g_fail;

static void fail_line(const char *kind, const char *path, const char *why) {
    printf("FAIL  %-8s %s  %s\n", kind, path, why);
    g_fail++;
}

/* Write bytes to output/rel, read them back, compare with input/rel. */
static void check_file(const char *kind, const char *symbol, const char *rel, const unsigned char *bytes,
                       size_t size, const char *input, const char *output, double t0, const char *detail) {
    PmxError err;
    char why[700];
    char *out_path = pmx_fs_join(output, rel);
    char *in_path = pmx_fs_join(input, rel);
    unsigned char *back = NULL, *orig = NULL;
    size_t back_size = 0, orig_size = 0;
    if (!out_path || !in_path) {
        fail_line(kind, rel, "out of memory");
        goto done;
    }
    if (pmx_fs_make_parent_dirs(out_path, &err) != 0 || pmx_fs_write_file(out_path, bytes, size, &err) != 0 ||
        pmx_fs_read_file(out_path, &back, &back_size, &err) != 0) {
        fail_line(kind, rel, err.message);
        goto done;
    }
    if (back_size != size || memcmp(back, bytes, size) != 0) {
        fail_line(kind, rel, "the file read back differs from what was written");
        goto done;
    }
    if (pmx_fs_read_file(in_path, &orig, &orig_size, &err) != 0) {
        snprintf(why, sizeof why, "cannot read the original: %s", err.message);
        fail_line(kind, rel, why);
        goto done;
    }
    if (orig_size != back_size || memcmp(orig, back, orig_size) != 0) {
        size_t i, n = orig_size < back_size ? orig_size : back_size;
        for (i = 0; i < n && orig[i] == back[i]; i++) {
        }
        snprintf(why, sizeof why, "differs from the original: %lu vs %lu bytes, first difference at byte %lu",
                 (unsigned long)back_size, (unsigned long)orig_size, (unsigned long)i);
        fail_line(kind, rel, why);
        goto done;
    }
    printf("PASS  %-8s %9lu bytes %8.1f ms  %-24s %s  [%s]\n", kind, (unsigned long)size,
           (pmx_fs_seconds() - t0) * 1000.0, symbol, rel, detail);
    g_pass++;
done:
    free(back);
    free(orig);
    free(out_path);
    free(in_path);
}

static void check_model(const PmxModelFile *mf, const char *input, const char *output) {
    double t0 = pmx_fs_seconds();
    PmxModel built;
    const PmxModel *m;
    PmxError err;
    unsigned char *bytes;
    size_t size;
    char detail[300];
    memset(&built, 0, sizeof built);
    if (mf->patch) {
        if (pmx_patch_apply(mf->patch, &built, &err) != 0) {
            fail_line("model", mf->path, err.message);
            return;
        }
        m = &built;
    } else {
        m = mf->model;
    }
    if (pmx_write(m, &bytes, &size, &err) != 0) {
        fail_line("model", mf->path, err.message);
        pmx_model_free(&built);
        return;
    }
    if (mf->patch) {
        const char *base_symbol = "?";
        int32_t i;
        /* find the base's symbol for the report */
        for (i = 0; i < pmx_generated_catalog->model_count; i++)
            if (pmx_generated_catalog->models[i].model == mf->patch->base)
                base_symbol = pmx_generated_catalog->models[i].symbol;
        snprintf(detail, sizeof detail, "patch of %s: %ld records replaced, other arrays shared", base_symbol,
                 (long)mf->patch->patch_count);
    } else {
        snprintf(detail, sizeof detail,
                 "from typed fields: %ld vertices, %ld triangles, %ld bones, %ld morphs, %ld rigid bodies, %ld joints",
                 (long)m->vertex_count, (long)(m->index_count / 3), (long)m->bone_count, (long)m->morph_count,
                 (long)m->rigid_body_count, (long)m->joint_count);
    }
    check_file("model", mf->symbol, mf->path, bytes, size, input, output, t0, detail);
    free(bytes);
    pmx_model_free(&built);
}

static void check_texture(const PmxTextureFile *t, const char *symbol, const char *input, const char *output) {
    double t0 = pmx_fs_seconds();
    char detail[100];
    snprintf(detail, sizeof detail, "%s %lux%lu %u bpp", pmx_image_format_name(t->format), (unsigned long)t->width,
             (unsigned long)t->height, (unsigned)t->bits_per_pixel);
    check_file("texture", symbol, t->path, t->bytes, t->byte_length, input, output, t0, detail);
}

/* Every file in the input folder must be represented in the catalog. */
static void check_coverage(const PmxAssetCatalog *cat, const char *input) {
    char **paths;
    int n, i;
    int32_t k;
    PmxError err;
    int missing = 0;
    if (pmx_fs_list_files(input, &paths, &n, &err) != 0) {
        fail_line("folder", input, err.message);
        return;
    }
    for (i = 0; i < n; i++) {
        int found = 0;
        for (k = 0; k < cat->model_count && !found; k++) found = strcmp(cat->models[k].path, paths[i]) == 0;
        for (k = 0; k < cat->texture_count && !found; k++) found = strcmp(cat->textures[k].texture->path, paths[i]) == 0;
        if (!found) {
            fail_line("missing", paths[i], "is in the model folder but not in the generated catalog");
            missing++;
        }
    }
    if (!missing) {
        printf("PASS  coverage  all %d files of the model folder are in the catalog (%ld models, %ld textures)\n", n,
               (long)cat->model_count, (long)cat->texture_count);
        g_pass++;
    }
    pmx_fs_free_list(paths, n);
}

/* ---------------------------------------------------------------- patch self-test */

static int32_t count_of(const PmxModel *m, int s) {
    const int32_t c[PMX_SECTION_COUNT] = {m->vertex_count, m->index_count, m->texture_count, m->material_count,
                                          m->bone_count, m->morph_count, m->display_frame_count,
                                          m->rigid_body_count, m->joint_count};
    return c[s];
}

/* Change one record in every section of a copy of a real model, then check that pmx_patch_diff
   finds exactly those records and that pmx_patch_apply rebuilds the same bytes. The real
   variant only differs in bones and rigid bodies; this covers the other sections too. */
static void selftest_patches(const PmxAssetCatalog *cat) {
    const PmxModel *base = NULL;
    const char *base_symbol = NULL;
    PmxModel mod, rebuilt;
    PmxModelPatch mp;
    PmxRecordPatch *patches = NULL;
    int32_t count = 0, k;
    int hdr = 0, s, ok = 1;
    PmxError err;
    void *copies[PMX_SECTION_COUNT] = {0};
    unsigned char *a = NULL, *b = NULL;
    size_t na = 0, nb = 0;
    char why[600];
    double t0 = pmx_fs_seconds();
    for (k = 0; k < cat->model_count && !base; k++) {
        const PmxModel *m = cat->models[k].model;
        if (!m) continue;
        for (s = 0; s < PMX_SECTION_COUNT && count_of(m, s) > 0; s++) {
        }
        if (s == PMX_SECTION_COUNT) {
            base = m;
            base_symbol = cat->models[k].symbol;
        }
    }
    if (!base) {
        printf("SKIP  self-test no model has records in every section\n");
        return;
    }
    mod = *base;
    mod.storage = NULL;
    mod.header.name = "self-test header";
#define COPY_AND_CHANGE(sec, T, field, change)                                               \
    do {                                                                                     \
        int32_t n_ = count_of(base, sec), at_ = n_ / 2;                                      \
        T *c_ = (T *)malloc((size_t)n_ * sizeof(T));                                         \
        if (!c_) { ok = 0; break; }                                                          \
        memcpy(c_, base->field, (size_t)n_ * sizeof(T));                                     \
        change;                                                                              \
        mod.field = c_;                                                                      \
        copies[sec] = c_;                                                                    \
    } while (0)
    COPY_AND_CHANGE(PMX_SECTION_VERTICES, PmxVertex, vertices, c_[at_].position[0] += 1.0f);
    COPY_AND_CHANGE(PMX_SECTION_INDICES, int32_t, indices, c_[at_] = (c_[at_] + 1) % base->vertex_count);
    COPY_AND_CHANGE(PMX_SECTION_TEXTURES, const char *, textures, c_[at_] = "self-test/texture.png");
    COPY_AND_CHANGE(PMX_SECTION_MATERIALS, PmxMaterial, materials, c_[at_].edge_size += 0.5f);
    COPY_AND_CHANGE(PMX_SECTION_BONES, PmxBone, bones, c_[at_].position[1] += 1.0f);
    COPY_AND_CHANGE(PMX_SECTION_MORPHS, PmxMorph, morphs, c_[at_].name = "self-test morph");
    COPY_AND_CHANGE(PMX_SECTION_DISPLAY_FRAMES, PmxDisplayFrame, display_frames, c_[at_].special ^= 1);
    COPY_AND_CHANGE(PMX_SECTION_RIGID_BODIES, PmxRigidBody, rigid_bodies, c_[at_].mass += 1.0f);
    COPY_AND_CHANGE(PMX_SECTION_JOINTS, PmxJoint, joints, c_[at_].position[2] += 1.0f);
#undef COPY_AND_CHANGE
    if (!ok) {
        snprintf(why, sizeof why, "out of memory");
        goto done;
    }
    if (pmx_patch_diff(base, &mod, &patches, &count, &hdr, &err) != 0) {
        snprintf(why, sizeof why, "diff failed: %s", err.message);
        ok = 0;
        goto done;
    }
    if (count != PMX_SECTION_COUNT || !hdr) {
        snprintf(why, sizeof why, "diff found %ld records (expected %d) and header_differs=%d (expected 1)",
                 (long)count, PMX_SECTION_COUNT, hdr);
        ok = 0;
        goto done;
    }
    for (k = 0; k < count; k++) {
        if (patches[k].section != k || patches[k].element != count_of(base, (int)k) / 2) {
            snprintf(why, sizeof why, "diff record %ld is %s[%ld], expected %s[%ld]", (long)k,
                     pmx_section_name(patches[k].section), (long)patches[k].element, pmx_section_name((int)k),
                     (long)(count_of(base, (int)k) / 2));
            ok = 0;
            goto done;
        }
    }
    mp.base = base;
    mp.header = &mod.header;
    mp.patch_count = count;
    mp.patches = patches;
    if (pmx_patch_apply(&mp, &rebuilt, &err) != 0 || pmx_write(&rebuilt, &a, &na, &err) != 0) {
        snprintf(why, sizeof why, "apply/write failed: %s", err.message);
        ok = 0;
        goto done;
    }
    pmx_model_free(&rebuilt);
    if (pmx_write(&mod, &b, &nb, &err) != 0) {
        snprintf(why, sizeof why, "write of the changed model failed: %s", err.message);
        ok = 0;
        goto done;
    }
    if (na != nb || memcmp(a, b, na) != 0) {
        snprintf(why, sizeof why, "patched rebuild differs from the changed model");
        ok = 0;
        goto done;
    }
    free(patches);
    patches = NULL;
    if (pmx_patch_diff(base, base, &patches, &count, &hdr, &err) != 0 || count != 0 || hdr) {
        snprintf(why, sizeof why, "a model compared with itself gave %ld differences", (long)count);
        ok = 0;
        goto done;
    }
done:
    if (ok) {
        printf("PASS  self-test %8.1f ms  pmx_patch_diff/pmx_patch_apply: one record changed in each of the 9 "
               "sections of %s, plus the header, found and rebuilt exactly\n",
               (pmx_fs_seconds() - t0) * 1000.0, base_symbol);
        g_pass++;
    } else {
        fail_line("self-test", base_symbol, why);
    }
    free(patches);
    free(a);
    free(b);
    for (s = 0; s < PMX_SECTION_COUNT; s++) free(copies[s]);
}

/* ---------------------------------------------------------------- main */

static int tool_main(int argc, char **argv) {
    const char *input = PMX_DEFAULT_INPUT_DIR, *output = PMX_DEFAULT_OUTPUT_DIR;
    const PmxAssetCatalog *cat = pmx_generated_catalog;
    PmxError err;
    double t0 = pmx_fs_seconds();
    int32_t i;
    int files, identical;
    for (i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--input") == 0 && i + 1 < argc) input = argv[++i];
        else if (strcmp(argv[i], "--output") == 0 && i + 1 < argc) output = argv[++i];
        else {
            fprintf(stderr, "usage: pmx_verify [--input DIR] [--output DIR]\n  defaults: --input %s --output %s\n",
                    PMX_DEFAULT_INPUT_DIR, PMX_DEFAULT_OUTPUT_DIR);
            return 2;
        }
    }
    printf("pmx_verify: catalog \"%s\" (%ld models, %ld textures) -> %s, compared with %s\n", cat->name,
           (long)cat->model_count, (long)cat->texture_count, output, input);
    if (pmx_fs_make_dirs(output, &err) != 0) {
        fprintf(stderr, "pmx_verify: %s\n", err.message);
        return 1;
    }
    for (i = 0; i < cat->model_count; i++) check_model(&cat->models[i], input, output);
    for (i = 0; i < cat->texture_count; i++) check_texture(cat->textures[i].texture, cat->textures[i].symbol, input, output);
    files = g_pass + g_fail;
    identical = g_pass;
    check_coverage(cat, input);
    selftest_patches(cat);
    printf("pmx_verify: %d of %d files identical to the originals; %d checks passed, %d failed; %.2f s\n",
           identical, files, g_pass, g_fail, pmx_fs_seconds() - t0);
    return g_fail ? 1 : 0;
}

PMX_DEFINE_UTF8_MAIN(tool_main)
