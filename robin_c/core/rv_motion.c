/* rv_motion.c - motion text reader and evaluator. See rv_motion.h. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pmx_fs.h"
#include "rv_motion.h"
#include "rv_util.h"

void rv_motion_free(RvMotion *m) {
    free(m->samples);
    free(m->block_frame);
    free(m->tracks);
    free((void *)m->value);
    rv_posefile_free(&m->lines);
    memset(m, 0, sizeof *m);
}

/* a whole field as a non-negative integer frame */
static int parse_frame(const char *s, int *out) {
    long v = 0;
    const char *p = s;
    if (*p == '\0') return -1;
    for (; *p; p++) {
        if (*p < '0' || *p > '9') return -1;
        v = v * 10 + (*p - '0');
        if (v > 100000000L) return -1;
    }
    *out = (int)v;
    return 0;
}

static int push_int(int **arr, int *count, int *cap, int v) {
    if (*count == *cap) {
        int ncap = *cap ? *cap * 2 : 16;
        int *n = (int *)realloc(*arr, sizeof(int) * (size_t)ncap);
        if (!n) return -1;
        *arr = n;
        *cap = ncap;
    }
    (*arr)[(*count)++] = v;
    return 0;
}

int rv_motion_parse(const char *text, size_t size, const char *name, RvMotion *out, PmxError *err) {
    char *buf = NULL, *p, *end;
    int line_no = 0, scap = 0, bcap = 0, have_length = 0, i, k;
    int *block_line = NULL, blcount = 0, blcap = 0;
    memset(out, 0, sizeof *out);
    snprintf(out->name, sizeof out->name, "%s", name ? name : "motion");
    buf = (char *)malloc(size + 1);
    if (!buf) {
        rv_set_error(err, "out of memory");
        return -1;
    }
    memcpy(buf, text, size);
    buf[size] = '\0';
    if (memchr(buf, '\0', size)) {
        free(buf);
        rv_set_error(err, "motion file contains a NUL byte");
        return -1;
    }
    /* pass 1: the motion's own lines (length, sample, frame), which are then turned into comments
       so that the pose-file reader parses the rest with the line numbers kept */
    p = buf;
    if (size >= 3 && (unsigned char)p[0] == 0xEF && (unsigned char)p[1] == 0xBB && (unsigned char)p[2] == 0xBF) p += 3;
    end = buf + size;
    while (p < end) {
        char *nl = strchr(p, '\n'), *tab, *val, *val_end;
        char save = 0;
        line_no++;
        val_end = nl ? nl : end;
        if (val_end > p && val_end[-1] == '\r') val_end--;
        tab = memchr(p, '\t', (size_t)(val_end - p));
        if (p[0] != '#' && tab &&
            ((tab - p == 6 && memcmp(p, "length", 6) == 0) || (tab - p == 6 && memcmp(p, "sample", 6) == 0) ||
             (tab - p == 5 && memcmp(p, "frame", 5) == 0))) {
            int f, kind = p[0] == 'l' ? 0 : p[0] == 's' ? 1 : 2;
            val = tab + 1;
            save = *val_end;
            *val_end = '\0';
            if (parse_frame(val, &f) != 0) {
                rv_set_error(err, "line %d: \"%s\" wants a whole frame number >= 0, got \"%s\"", line_no,
                             kind == 0 ? "length" : kind == 1 ? "sample" : "frame", val);
                goto fail;
            }
            *val_end = save;
            if (kind == 0) {
                if (have_length) {
                    rv_set_error(err, "line %d: a second length line", line_no);
                    goto fail;
                }
                out->length = f;
                have_length = 1;
            } else if (kind == 1) {
                if (push_int(&out->samples, &out->sample_count, &scap, f) != 0) goto oom;
            } else {
                if (out->block_count > 0 && f <= out->block_frame[out->block_count - 1]) {
                    rv_set_error(err, "line %d: frame %d does not come after frame %d", line_no, f,
                                 out->block_frame[out->block_count - 1]);
                    goto fail;
                }
                if (out->block_count == 0 && f != 0) {
                    rv_set_error(err, "line %d: the first block must be at frame 0 (got %d)", line_no, f);
                    goto fail;
                }
                if (push_int(&out->block_frame, &out->block_count, &bcap, f) != 0) goto oom;
                if (push_int(&block_line, &blcount, &blcap, line_no) != 0) goto oom;
            }
            p[0] = '#';
        }
        if (!nl) break;
        p = nl + 1;
    }
    if (!have_length) {
        rv_set_error(err, "no length line");
        goto fail;
    }
    if (out->block_count == 0) {
        rv_set_error(err, "no frame block");
        goto fail;
    }
    if (rv_posefile_parse(buf, size, &out->lines, err) != 0) goto fail;
    free(buf);
    buf = NULL;
    /* tracks: every distinct (kind, name), in order of first appearance */
    out->tracks = (RvMotionTrack *)calloc((size_t)(out->lines.count + 1), sizeof(RvMotionTrack));
    if (!out->tracks) goto oom;
    for (i = 0; i < out->lines.count; i++) {
        const RvPoseEntry *e = &out->lines.entries[i];
        if (e->line < block_line[0]) {
            rv_set_error(err, "line %d: a %s line before the first frame line", e->line,
                         e->kind == RV_POSE_BONE ? "bone" : e->kind == RV_POSE_MORPH ? "morph" : "ik");
            goto fail;
        }
        for (k = 0; k < out->track_count; k++)
            if (out->tracks[k].kind == e->kind && strcmp(out->tracks[k].name, e->name) == 0) break;
        if (k == out->track_count) {
            out->tracks[k].kind = e->kind;
            out->tracks[k].name = e->name;
            out->tracks[k].model = -1;
            out->tracks[k].index = -1;
            out->track_count++;
        }
    }
    out->value = (const RvPoseEntry **)calloc((size_t)out->block_count * (size_t)(out->track_count + 1),
                                              sizeof(RvPoseEntry *));
    if (!out->value) goto oom;
    for (i = 0; i < out->lines.count; i++) {
        const RvPoseEntry *e = &out->lines.entries[i];
        int blk = 0;
        while (blk + 1 < out->block_count && block_line[blk + 1] < e->line) blk++;
        for (k = 0; k < out->track_count; k++)
            if (out->tracks[k].kind == e->kind && strcmp(out->tracks[k].name, e->name) == 0) break;
        if (out->value[(size_t)blk * out->track_count + k]) {
            rv_set_error(err, "line %d: %s \"%s\" appears twice in the block of frame %d", e->line,
                         e->kind == RV_POSE_BONE ? "bone" : e->kind == RV_POSE_MORPH ? "morph" : "ik", e->name,
                         out->block_frame[blk]);
            goto fail;
        }
        out->value[(size_t)blk * out->track_count + k] = e;
    }
    for (k = 0; k < out->track_count; k++) {
        if (out->tracks[k].kind == RV_POSE_IK) continue;
        for (i = 0; i < out->block_count; i++)
            if (!out->value[(size_t)i * out->track_count + k]) {
                rv_set_error(err, "the block of frame %d (line %d) has no line for %s \"%s\"; every block must list "
                                  "the same bones and morphs",
                             out->block_frame[i], block_line[i], out->tracks[k].kind == RV_POSE_BONE ? "bone" : "morph",
                             out->tracks[k].name);
                goto fail;
            }
    }
    free(block_line);
    return 0;
oom:
    rv_set_error(err, "out of memory");
fail:
    free(buf);
    free(block_line);
    rv_motion_free(out);
    return -1;
}

int rv_motion_load(const char *path, RvMotion *out, PmxError *err) {
    unsigned char *data = NULL;
    size_t size = 0, n;
    const char *base = path, *q;
    char name[256];
    int rc;
    memset(out, 0, sizeof *out);
    for (q = path; *q; q++)
        if (*q == '/' || *q == '\\') base = q + 1;
    snprintf(name, sizeof name, "%s", base);
    n = strlen(name);
    if (n > 11 && strcmp(name + n - 11, ".motion.txt") == 0)
        name[n - 11] = '\0';
    else {
        char *dot = strrchr(name, '.');
        if (dot && dot != name) *dot = '\0';
    }
    if (pmx_fs_read_file(path, &data, &size, err) != 0) return -1;
    rc = rv_motion_parse((const char *)data, size, name, out, err);
    free(data);
    if (rc != 0) rv_error_prefix(err, "%s", path);
    return rc;
}

int rv_motion_bind(RvMotion *m, const RvRig *rig, PmxError *err) {
    int k;
    for (k = 0; k < m->track_count; k++) {
        RvMotionTrack *t = &m->tracks[k];
        if (t->kind == RV_POSE_BONE)
            t->model = rv_rig_resolve_bone(rig, t->name, &t->index);
        else if (t->kind == RV_POSE_IK)
            t->model = rv_rig_resolve_ik(rig, t->name, &t->index);
        else
            t->model = rv_rig_resolve_morph(rig, t->name, &t->index);
        if (t->model < 0) {
            rv_set_error(err, "no model has %s \"%s\"",
                         t->kind == RV_POSE_BONE ? "a bone" : t->kind == RV_POSE_IK ? "an IK bone" : "a morph", t->name);
            return -1;
        }
    }
    return 0;
}

static void slerp(double out[4], const double a_in[4], const double b_in[4], double u) {
    double a[4], b[4], d, wa, wb;
    int k;
    rv_q_normalize(a, a_in);
    rv_q_normalize(b, b_in);
    d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    if (d < 0.0) { /* the shortest arc */
        for (k = 0; k < 4; k++) b[k] = -b[k];
        d = -d;
    }
    if (d > 1.0 - 1e-12) {
        wa = 1.0 - u;
        wb = u;
    } else {
        double th = acos(d), s = sin(th);
        wa = sin((1.0 - u) * th) / s;
        wb = sin(u * th) / s;
    }
    for (k = 0; k < 4; k++) out[k] = wa * a[k] + wb * b[k];
    rv_q_normalize(out, out);
}

void rv_motion_apply(const RvMotion *m, RvRig *rig, double t) {
    double f = t * RV_MOTION_FPS, u = 0.0, nearest = floor(f + 0.5);
    int b0 = 0, b1 = 0, k;
    if (fabs(f - nearest) < 1e-9) f = nearest; /* a whole frame reached through rounding */
    while (b0 + 1 < m->block_count && (double)m->block_frame[b0 + 1] <= f) b0++;
    b1 = b0 + 1 < m->block_count ? b0 + 1 : b0;
    if (b1 != b0 && f > (double)m->block_frame[b0])
        u = (f - (double)m->block_frame[b0]) / (double)(m->block_frame[b1] - m->block_frame[b0]);
    for (k = 0; k < m->track_count; k++) {
        const RvMotionTrack *tr = &m->tracks[k];
        const RvPoseEntry *e0 = m->value[(size_t)b0 * m->track_count + k], *e1 = m->value[(size_t)b1 * m->track_count + k];
        if (tr->model < 0) continue;
        if (tr->kind == RV_POSE_BONE) {
            double tt[3], q[4];
            int j;
            if (u == 0.0) {
                rv_skel_set_bone(&rig->models[tr->model].skel, tr->index, e0->t, e0->q);
                continue;
            }
            for (j = 0; j < 3; j++) tt[j] = e0->t[j] + (e1->t[j] - e0->t[j]) * u;
            slerp(q, e0->q, e1->q, u);
            rv_skel_set_bone(&rig->models[tr->model].skel, tr->index, tt, q);
        } else if (tr->kind == RV_POSE_MORPH) {
            double w = u == 0.0 ? e0->weight : e0->weight + (e1->weight - e0->weight) * u;
            rv_skin_set_morph(&rig->models[tr->model].skin, tr->index, (float)w);
        } else {
            int blk, on = 1;
            for (blk = b0; blk >= 0; blk--) {
                const RvPoseEntry *e = m->value[(size_t)blk * m->track_count + k];
                if (e) {
                    on = e->on;
                    break;
                }
            }
            rv_skel_set_ik(&rig->models[tr->model].skel, tr->index, on);
        }
    }
}

void rv_motion_drive(RvSim *sim, void *user) {
    rv_motion_apply((const RvMotion *)user, &sim->rig, sim->time);
}
