/* rv_posefile.c - pose text reader. See rv_posefile.h. */
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "pmx_fs.h"
#include "rv_posefile.h"
#include "rv_util.h"

void rv_posefile_free(RvPoseFile *pf) {
    free(pf->entries);
    free(pf->text);
    memset(pf, 0, sizeof *pf);
}

/* A whole field as a finite number. */
static int parse_number(const char *s, double *out) {
    char *end;
    if (*s == '\0') return -1;
    *out = strtod(s, &end);
    if (*end != '\0' || !(*out == *out) || fabs(*out) > 1e30) return -1;
    return 0;
}

int rv_posefile_parse(const char *text, size_t size, RvPoseFile *out, PmxError *err) {
    char *buf, *p, *end;
    int line_no = 0, cap = 0;
    memset(out, 0, sizeof *out);
    buf = (char *)malloc(size + 1);
    if (!buf) {
        rv_set_error(err, "out of memory");
        return -1;
    }
    memcpy(buf, text, size);
    buf[size] = '\0';
    out->text = buf;
    if (memchr(buf, '\0', size)) {
        rv_set_error(err, "pose file contains a NUL byte");
        rv_posefile_free(out);
        return -1;
    }
    p = buf;
    if (size >= 3 && (unsigned char)p[0] == 0xEF && (unsigned char)p[1] == 0xBB && (unsigned char)p[2] == 0xBF) p += 3;
    end = buf + size;
    while (p < end) {
        char *nl = strchr(p, '\n'), *fields[10];
        int nf = 0;
        RvPoseEntry e;
        line_no++;
        if (nl) *nl = '\0';
        if (nl && nl > p && nl[-1] == '\r') nl[-1] = '\0';
        if (!nl) {
            size_t len = strlen(p);
            if (len > 0 && p[len - 1] == '\r') p[len - 1] = '\0';
        }
        if (p[0] != '\0' && p[0] != '#') {
            char *f = p;
            for (;;) {
                char *tab = strchr(f, '\t');
                if (nf == 10) {
                    rv_set_error(err, "line %d: too many fields", line_no);
                    rv_posefile_free(out);
                    return -1;
                }
                fields[nf++] = f;
                if (!tab) break;
                *tab = '\0';
                f = tab + 1;
            }
            memset(&e, 0, sizeof e);
            e.line = line_no;
            e.name = nf > 1 ? fields[1] : "";
            if (nf > 1 && fields[1][0] == '\0') {
                rv_set_error(err, "line %d: empty name", line_no);
                rv_posefile_free(out);
                return -1;
            }
            if (strcmp(fields[0], "bone") == 0) {
                int k;
                double n2;
                if (nf != 9) {
                    rv_set_error(err, "line %d: a bone line has 9 fields (bone, name, tx ty tz, qx qy qz qw), found %d",
                                 line_no, nf);
                    rv_posefile_free(out);
                    return -1;
                }
                e.kind = RV_POSE_BONE;
                for (k = 0; k < 7; k++) {
                    double v;
                    if (parse_number(fields[2 + k], &v) != 0) {
                        rv_set_error(err, "line %d: field %d (\"%s\") is not a number", line_no, 3 + k, fields[2 + k]);
                        rv_posefile_free(out);
                        return -1;
                    }
                    if (k < 3)
                        e.t[k] = v;
                    else
                        e.q[k - 3] = v;
                }
                n2 = e.q[0] * e.q[0] + e.q[1] * e.q[1] + e.q[2] * e.q[2] + e.q[3] * e.q[3];
                if (!(n2 > 1e-12)) {
                    rv_set_error(err, "line %d: the quaternion is zero", line_no);
                    rv_posefile_free(out);
                    return -1;
                }
            } else if (strcmp(fields[0], "morph") == 0) {
                if (nf != 3) {
                    rv_set_error(err, "line %d: a morph line has 3 fields (morph, name, weight), found %d", line_no, nf);
                    rv_posefile_free(out);
                    return -1;
                }
                if (parse_number(fields[2], &e.weight) != 0) {
                    rv_set_error(err, "line %d: field 3 (\"%s\") is not a number", line_no, fields[2]);
                    rv_posefile_free(out);
                    return -1;
                }
                e.kind = RV_POSE_MORPH;
            } else if (strcmp(fields[0], "ik") == 0) {
                if (nf != 3 || (strcmp(fields[2], "0") != 0 && strcmp(fields[2], "1") != 0)) {
                    rv_set_error(err, "line %d: an ik line is: ik, name, 0 or 1", line_no);
                    rv_posefile_free(out);
                    return -1;
                }
                e.kind = RV_POSE_IK;
                e.on = fields[2][0] == '1';
            } else {
                rv_set_error(err, "line %d: unknown line kind \"%s\" (bone, morph or ik)", line_no, fields[0]);
                rv_posefile_free(out);
                return -1;
            }
            if (out->count == cap) {
                int ncap = cap ? cap * 2 : 32;
                RvPoseEntry *ne = (RvPoseEntry *)realloc(out->entries, sizeof(RvPoseEntry) * (size_t)ncap);
                if (!ne) {
                    rv_set_error(err, "out of memory");
                    rv_posefile_free(out);
                    return -1;
                }
                out->entries = ne;
                cap = ncap;
            }
            out->entries[out->count++] = e;
        }
        if (!nl) break;
        p = nl + 1;
    }
    return 0;
}

int rv_posefile_load(const char *path, RvPoseFile *out, PmxError *err) {
    unsigned char *data = NULL;
    size_t size = 0;
    int rc;
    memset(out, 0, sizeof *out);
    if (pmx_fs_read_file(path, &data, &size, err) != 0) return -1;
    rc = rv_posefile_parse((const char *)data, size, out, err);
    free(data);
    if (rc != 0) rv_error_prefix(err, "%s", path);
    return rc;
}
