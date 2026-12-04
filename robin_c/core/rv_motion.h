/*
 * rv_motion.h - reader and evaluator for the motion text format (robin_oracle\MOTION_FORMAT.md),
 * headless.
 *
 * A motion is a list of key blocks ("frame f" followed by pose-file lines), frames counted at 30
 * per second, plus "length N" and any number of "sample f" lines. At any time t (seconds, not only
 * whole frames), with f = 30 t between blocks f0 <= f < f1:
 *   translation and morph weight: linear in f; rotation: slerp along the shortest arc, linear in f;
 *   before the first block: the first block's values; from the last block on: the last values;
 *   IK switches: the value of the latest block at or before f that has the line (on before any).
 * Every block must list the same bones and morphs (the format promises it; a block that does not
 * is refused). Bones and morphs in no block are not touched.
 *
 * rv_motion_bind resolves the names on a rig (rv_rig_resolve_*: the main model first), and
 * rv_motion_apply poses the rig at a time.
 */
#ifndef RV_MOTION_H
#define RV_MOTION_H

#include <stddef.h>
#include "pmx.h"
#include "rv_posefile.h"
#include "rv_rig.h"
#include "rv_sim.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RV_MOTION_FPS 30.0

typedef struct RvMotionTrack {
    int kind;               /* enum RvPoseKind */
    const char *name;
    int model, index;       /* after rv_motion_bind: rig model and bone / morph index (-1: unbound) */
} RvMotionTrack;

typedef struct RvMotion {
    char name[256];         /* file name without the directory and ".motion.txt" */
    int length;             /* last frame */
    int sample_count;
    int *samples;           /* in file order */
    int block_count;
    int *block_frame;       /* increasing */
    int track_count;
    RvMotionTrack *tracks;
    const RvPoseEntry **value; /* [block * track_count + track]: the line, or NULL (IK lines only) */
    RvPoseFile lines;       /* owns the names and values */
} RvMotion;

/* Parse text; name is stored as the motion's name. 0, or -1 with *err naming the line. */
int rv_motion_parse(const char *text, size_t size, const char *name, RvMotion *out, PmxError *err);
/* Read a file (UTF-8 path); the name is the file name without ".motion.txt" (or its extension). */
int rv_motion_load(const char *path, RvMotion *out, PmxError *err);
void rv_motion_free(RvMotion *m);

/* Resolve every track on the rig. A name no model has is an error (-1 with *err). */
int rv_motion_bind(RvMotion *m, const RvRig *rig, PmxError *err);
/* Set every track's bone, morph or IK switch for time t (seconds). */
void rv_motion_apply(const RvMotion *m, RvRig *rig, double t);
/* An RvSimDriver: user is the bound RvMotion; poses sim->rig at sim->time. */
void rv_motion_drive(RvSim *sim, void *user);

#ifdef __cplusplus
}
#endif

#endif /* RV_MOTION_H */
