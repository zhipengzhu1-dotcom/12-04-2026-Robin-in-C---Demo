/*
 * rv_posefile.h - reader for the pose text format (robin_oracle\POSE_FORMAT.md), headless.
 *
 * UTF-8 text, LF (a CR before the LF is tolerated), fields separated by one TAB. Lines starting
 * with '#' and empty lines are ignored. Each other line is one of
 *     bone <TAB> name <TAB> tx <TAB> ty <TAB> tz <TAB> qx <TAB> qy <TAB> qz <TAB> qw
 *     morph <TAB> name <TAB> weight
 *     ik <TAB> name <TAB> 0|1
 * where a bone line means a VMD bone keyframe (translation added to the rest position, local
 * rotation quaternion), a morph line a morph weight, an ik line the IK bone's on/off switch.
 * Anything else is refused with the line number. Applying a file to models is in rv_rig.h.
 */
#ifndef RV_POSEFILE_H
#define RV_POSEFILE_H

#include <stddef.h>
#include "pmx.h"

#ifdef __cplusplus
extern "C" {
#endif

enum RvPoseKind { RV_POSE_BONE = 0, RV_POSE_MORPH = 1, RV_POSE_IK = 2 };

typedef struct RvPoseEntry {
    int kind;        /* enum RvPoseKind */
    int line;        /* 1-based line number in the file */
    const char *name;/* UTF-8, as in the PMX */
    double t[3];     /* bone */
    double q[4];     /* bone: x y z w, as written (normalised when applied) */
    double weight;   /* morph */
    int on;          /* ik */
} RvPoseEntry;

typedef struct RvPoseFile {
    int count;
    RvPoseEntry *entries;
    char *text;      /* owns the names */
} RvPoseFile;

/* Parse text (not necessarily NUL-terminated). 0 on success, -1 with *err naming the line. */
int rv_posefile_parse(const char *text, size_t size, RvPoseFile *out, PmxError *err);
/* Read and parse a file (UTF-8 path). */
int rv_posefile_load(const char *path, RvPoseFile *out, PmxError *err);
void rv_posefile_free(RvPoseFile *pf);

#ifdef __cplusplus
}
#endif

#endif /* RV_POSEFILE_H */
