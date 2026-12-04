/* pmx_internal.h - helpers shared by the library's .c files. Not part of the public API. */
#ifndef PMX_INTERNAL_H
#define PMX_INTERNAL_H

#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include "pmx.h"

/* ---- errors */
void pmx_set_error(PmxError *err, const char *fmt, ...);
/* Prepend "<prefix>: " to the message already in *err. */
void pmx_error_prefix(PmxError *err, const char *fmt, ...);

/* ---- growable byte buffer */
typedef struct PmxBuf {
    unsigned char *data;
    size_t size;
    size_t cap;
    int out_of_memory;
} PmxBuf;

int pmx_buf_reserve(PmxBuf *b, size_t extra);
void pmx_buf_put(PmxBuf *b, const void *p, size_t n);
void pmx_buf_free(PmxBuf *b);

/* ---- allocation owner for loaded models: every block is freed together */
typedef struct PmxArena PmxArena;
PmxArena *pmx_arena_new(void);
void *pmx_arena_alloc(PmxArena *a, size_t size); /* zeroed; NULL on failure */
char *pmx_arena_strdup(PmxArena *a, const char *s);
void pmx_arena_free(PmxArena *a);

/* ---- text: strict conversions (fail on odd lengths, lone surrogates, invalid UTF-8, NUL) */
/* UTF-16LE bytes -> malloc'd UTF-8 string, or NULL with *err set. */
char *pmx_utf16le_to_utf8(const unsigned char *src, size_t nbytes, PmxError *err);
/* UTF-8 string -> UTF-16LE bytes appended to *out. Returns 0 or -1 with *err set. */
int pmx_utf8_to_utf16le(const char *s, PmxBuf *out, PmxError *err);

/* ---- record serialisers used by the writer and by pmx_patch_diff.
   Each appends one record exactly as it appears in the file. Return 0 or -1 with *err. */
int pmx_put_header(PmxBuf *b, const PmxHeader *h, PmxError *err);
int pmx_put_vertex(PmxBuf *b, const PmxHeader *h, const PmxVertex *v, PmxError *err);
int pmx_put_vertex_index(PmxBuf *b, const PmxHeader *h, int32_t index, PmxError *err);
int pmx_put_text(PmxBuf *b, const char *s, PmxError *err);
int pmx_put_material(PmxBuf *b, const PmxHeader *h, const PmxMaterial *m, PmxError *err);
int pmx_put_bone(PmxBuf *b, const PmxHeader *h, const PmxBone *bone, PmxError *err);
int pmx_put_morph(PmxBuf *b, const PmxHeader *h, const PmxMorph *m, PmxError *err);
int pmx_put_display_frame(PmxBuf *b, const PmxHeader *h, const PmxDisplayFrame *f, PmxError *err);
int pmx_put_rigid_body(PmxBuf *b, const PmxHeader *h, const PmxRigidBody *r, PmxError *err);
int pmx_put_joint(PmxBuf *b, const PmxHeader *h, const PmxJoint *j, PmxError *err);

/* Validate the parts of a header that decide the file layout. */
int pmx_check_globals(const PmxHeader *h, PmxError *err);

#endif /* PMX_INTERNAL_H */
