/* pmx_util.c - errors, byte buffer, allocation arena and strict UTF-16LE <-> UTF-8. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pmx_internal.h"

/* ---------------------------------------------------------------- errors */

void pmx_set_error(PmxError *err, const char *fmt, ...) {
    va_list ap;
    if (!err) return;
    va_start(ap, fmt);
    vsnprintf(err->message, sizeof err->message, fmt, ap);
    va_end(ap);
}

void pmx_error_prefix(PmxError *err, const char *fmt, ...) {
    char old[sizeof err->message];
    char prefix[160];
    va_list ap;
    if (!err) return;
    memcpy(old, err->message, sizeof old);
    old[sizeof old - 1] = '\0';
    va_start(ap, fmt);
    vsnprintf(prefix, sizeof prefix, fmt, ap);
    va_end(ap);
    snprintf(err->message, sizeof err->message, "%s: %s", prefix, old);
}

const char *pmx_section_name(int section) {
    static const char *const names[PMX_SECTION_COUNT] = {
        "vertices", "indices", "textures", "materials", "bones",
        "morphs", "display frames", "rigid bodies", "joints"};
    return (section >= 0 && section < PMX_SECTION_COUNT) ? names[section] : "?";
}

/* ---------------------------------------------------------------- buffer */

int pmx_buf_reserve(PmxBuf *b, size_t extra) {
    size_t need, cap;
    unsigned char *p;
    if (b->out_of_memory) return -1;
    if (extra > (size_t)-1 - b->size) { b->out_of_memory = 1; return -1; }
    need = b->size + extra;
    if (need <= b->cap) return 0;
    cap = b->cap ? b->cap : 256;
    while (cap < need) cap = (cap > ((size_t)-1) / 2) ? need : cap * 2;
    p = (unsigned char *)realloc(b->data, cap);
    if (!p) { b->out_of_memory = 1; return -1; }
    b->data = p;
    b->cap = cap;
    return 0;
}

void pmx_buf_put(PmxBuf *b, const void *p, size_t n) {
    if (n == 0 || pmx_buf_reserve(b, n) != 0) return;
    memcpy(b->data + b->size, p, n);
    b->size += n;
}

void pmx_buf_free(PmxBuf *b) {
    free(b->data);
    b->data = NULL;
    b->size = b->cap = 0;
    b->out_of_memory = 0;
}

/* ---------------------------------------------------------------- arena */

struct PmxArena {
    void **blocks;
    size_t count;
    size_t cap;
};

PmxArena *pmx_arena_new(void) {
    return (PmxArena *)calloc(1, sizeof(PmxArena));
}

void *pmx_arena_alloc(PmxArena *a, size_t size) {
    void *p;
    if (a->count == a->cap) {
        size_t cap = a->cap ? a->cap * 2 : 64;
        void **blocks = (void **)realloc(a->blocks, cap * sizeof(void *));
        if (!blocks) return NULL;
        a->blocks = blocks;
        a->cap = cap;
    }
    p = calloc(1, size ? size : 1);
    if (!p) return NULL;
    a->blocks[a->count++] = p;
    return p;
}

char *pmx_arena_strdup(PmxArena *a, const char *s) {
    size_t n = strlen(s) + 1;
    char *p = (char *)pmx_arena_alloc(a, n);
    if (p) memcpy(p, s, n);
    return p;
}

void pmx_arena_free(PmxArena *a) {
    size_t i;
    if (!a) return;
    for (i = 0; i < a->count; i++) free(a->blocks[i]);
    free(a->blocks);
    free(a);
}

void pmx_model_free(PmxModel *model) {
    if (!model || !model->storage) return; /* static data owns nothing */
    pmx_arena_free((PmxArena *)model->storage);
    memset(model, 0, sizeof *model);
}

/* ---------------------------------------------------------------- text */

char *pmx_utf16le_to_utf8(const unsigned char *src, size_t nbytes, PmxError *err) {
    size_t units, i, o = 0;
    char *out;
    if (nbytes % 2 != 0) {
        pmx_set_error(err, "UTF-16LE text has an odd byte length (%lu)", (unsigned long)nbytes);
        return NULL;
    }
    units = nbytes / 2;
    out = (char *)malloc(units * 3 + 1); /* a unit becomes at most 3 bytes, a pair 4 */
    if (!out) {
        pmx_set_error(err, "out of memory");
        return NULL;
    }
    for (i = 0; i < units; i++) {
        uint32_t u = (uint32_t)src[2 * i] | ((uint32_t)src[2 * i + 1] << 8);
        uint32_t cp;
        if (u == 0) {
            pmx_set_error(err, "UTF-16LE text contains U+0000 (code unit %lu), which a C string cannot hold",
                          (unsigned long)i);
            free(out);
            return NULL;
        }
        if (u >= 0xD800 && u <= 0xDBFF) {
            uint32_t lo;
            if (i + 1 >= units) {
                pmx_set_error(err, "UTF-16LE text ends inside a surrogate pair");
                free(out);
                return NULL;
            }
            lo = (uint32_t)src[2 * i + 2] | ((uint32_t)src[2 * i + 3] << 8);
            if (lo < 0xDC00 || lo > 0xDFFF) {
                pmx_set_error(err, "UTF-16LE text has an unpaired high surrogate at code unit %lu",
                              (unsigned long)i);
                free(out);
                return NULL;
            }
            cp = 0x10000 + ((u - 0xD800) << 10) + (lo - 0xDC00);
            i++;
        } else if (u >= 0xDC00 && u <= 0xDFFF) {
            pmx_set_error(err, "UTF-16LE text has an unpaired low surrogate at code unit %lu", (unsigned long)i);
            free(out);
            return NULL;
        } else {
            cp = u;
        }
        if (cp < 0x80) {
            out[o++] = (char)cp;
        } else if (cp < 0x800) {
            out[o++] = (char)(0xC0 | (cp >> 6));
            out[o++] = (char)(0x80 | (cp & 0x3F));
        } else if (cp < 0x10000) {
            out[o++] = (char)(0xE0 | (cp >> 12));
            out[o++] = (char)(0x80 | ((cp >> 6) & 0x3F));
            out[o++] = (char)(0x80 | (cp & 0x3F));
        } else {
            out[o++] = (char)(0xF0 | (cp >> 18));
            out[o++] = (char)(0x80 | ((cp >> 12) & 0x3F));
            out[o++] = (char)(0x80 | ((cp >> 6) & 0x3F));
            out[o++] = (char)(0x80 | (cp & 0x3F));
        }
    }
    out[o] = '\0';
    return out;
}

static void put_u16le(PmxBuf *out, uint32_t u) {
    unsigned char b[2];
    b[0] = (unsigned char)(u & 0xFF);
    b[1] = (unsigned char)(u >> 8);
    pmx_buf_put(out, b, 2);
}

int pmx_utf8_to_utf16le(const char *s, PmxBuf *out, PmxError *err) {
    const unsigned char *p = (const unsigned char *)s;
    size_t pos = 0;
    while (p[pos]) {
        unsigned c = p[pos];
        uint32_t cp, min;
        int len, k;
        if (c < 0x80) { cp = c; len = 1; min = 0; }
        else if ((c & 0xE0) == 0xC0) { cp = c & 0x1F; len = 2; min = 0x80; }
        else if ((c & 0xF0) == 0xE0) { cp = c & 0x0F; len = 3; min = 0x800; }
        else if ((c & 0xF8) == 0xF0) { cp = c & 0x07; len = 4; min = 0x10000; }
        else {
            pmx_set_error(err, "invalid UTF-8 lead byte 0x%02x at byte %lu", c, (unsigned long)pos);
            return -1;
        }
        for (k = 1; k < len; k++) {
            unsigned cc = p[pos + k]; /* a NUL here fails the test, so we never read past the end */
            if ((cc & 0xC0) != 0x80) {
                pmx_set_error(err, "truncated UTF-8 sequence at byte %lu", (unsigned long)pos);
                return -1;
            }
            cp = (cp << 6) | (cc & 0x3F);
        }
        if (cp < min || cp > 0x10FFFF || (cp >= 0xD800 && cp <= 0xDFFF)) {
            pmx_set_error(err, "invalid UTF-8 code point U+%04lX at byte %lu", (unsigned long)cp,
                          (unsigned long)pos);
            return -1;
        }
        if (cp >= 0x10000) {
            cp -= 0x10000;
            put_u16le(out, 0xD800 + (cp >> 10));
            put_u16le(out, 0xDC00 + (cp & 0x3FF));
        } else {
            put_u16le(out, cp);
        }
        pos += (size_t)len;
    }
    if (out->out_of_memory) {
        pmx_set_error(err, "out of memory");
        return -1;
    }
    return 0;
}
