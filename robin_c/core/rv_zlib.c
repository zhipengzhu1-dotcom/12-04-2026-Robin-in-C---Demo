/*
 * rv_zlib.c - zlib/DEFLATE decoding, a stored-block zlib writer, CRC-32 and Adler-32.
 *
 * The decoder reads bits LSB-first from a 64-bit buffer. Huffman codes up to FAST_BITS long are
 * decoded with one table lookup; longer codes fall back to a canonical walk (as in zlib's puff).
 * Every length, distance and code-length sequence is range-checked, so malformed input fails
 * with a message instead of reading or writing out of bounds.
 */
#include <stdlib.h>
#include <string.h>
#include "rv_util.h"
#include "rv_zlib.h"

/* ------------------------------------------------------------------ checksums */

void rv_crc32_init(RvCrc32 *c) {
    uint32_t n, k, v;
    for (n = 0; n < 256; n++) {
        v = n;
        for (k = 0; k < 8; k++) v = (v & 1u) ? 0xEDB88320u ^ (v >> 1) : v >> 1;
        c->table[n] = v;
    }
}

uint32_t rv_crc32_update(const RvCrc32 *c, uint32_t crc, const unsigned char *p, size_t n) {
    size_t i;
    crc = ~crc;
    for (i = 0; i < n; i++) crc = c->table[(crc ^ p[i]) & 0xFFu] ^ (crc >> 8);
    return ~crc;
}

uint32_t rv_adler32_update(uint32_t adler, const unsigned char *p, size_t n) {
    uint32_t a = adler & 0xFFFFu, b = adler >> 16;
    while (n > 0) {
        size_t chunk = n < 5552 ? n : 5552; /* largest n with no 32-bit overflow before % */
        size_t i;
        for (i = 0; i < chunk; i++) {
            a += p[i];
            b += a;
        }
        a %= 65521u;
        b %= 65521u;
        p += chunk;
        n -= chunk;
    }
    return (b << 16) | a;
}

/* ------------------------------------------------------------------ bit reader */

typedef struct Bits {
    const unsigned char *in;
    size_t len;
    size_t pos;
    uint64_t buf;
    int count;      /* valid bits in buf */
    size_t overrun; /* zero bytes fed in past the end of the input */
} Bits;

static void bits_refill(Bits *b) {
    while (b->count <= 56) {
        uint64_t byte = 0;
        if (b->pos < b->len)
            byte = b->in[b->pos++];
        else
            b->overrun++;
        b->buf |= byte << b->count;
        b->count += 8;
    }
}

/* n <= 32 */
static uint32_t bits_get(Bits *b, int n) {
    uint32_t v;
    if (n == 0) return 0;
    if (b->count < n) bits_refill(b);
    v = (uint32_t)(b->buf & ((1ull << n) - 1));
    b->buf >>= n;
    b->count -= n;
    return v;
}

/* True if bits past the end of the input have been consumed. */
static int bits_overran(const Bits *b) {
    return (uint64_t)b->overrun * 8u > (uint64_t)b->count;
}

/* ------------------------------------------------------------------ Huffman tables */

#define FAST_BITS 10
#define MAX_BITS 15

typedef struct Huff {
    uint16_t fast[1 << FAST_BITS]; /* (length << 9) | symbol, 0 = code longer than FAST_BITS */
    uint16_t count[MAX_BITS + 1];  /* number of codes of each length */
    uint16_t symbol[320];          /* symbols ordered by code */
} Huff;

static unsigned reverse_bits(unsigned code, int len) {
    unsigned r = 0;
    int i;
    for (i = 0; i < len; i++) {
        r = (r << 1) | (code & 1u);
        code >>= 1;
    }
    return r;
}

/* Build a canonical Huffman table from code lengths. Incomplete codes are accepted (a symbol
   with no code is simply never decoded); over-subscribed codes are refused. */
static int huff_build(Huff *h, const uint8_t *lengths, int n, PmxError *err, const char *what) {
    uint16_t offs[MAX_BITS + 2];
    unsigned next_code[MAX_BITS + 2];
    int len, s, left;
    memset(h->count, 0, sizeof h->count);
    memset(h->fast, 0, sizeof h->fast);
    for (s = 0; s < n; s++) h->count[lengths[s]]++;
    h->count[0] = 0;
    left = 1;
    for (len = 1; len <= MAX_BITS; len++) {
        left <<= 1;
        left -= h->count[len];
        if (left < 0) {
            rv_set_error(err, "deflate: over-subscribed %s code", what);
            return -1;
        }
    }
    offs[1] = 0;
    for (len = 1; len < MAX_BITS; len++) offs[len + 1] = (uint16_t)(offs[len] + h->count[len]);
    for (s = 0; s < n; s++)
        if (lengths[s]) h->symbol[offs[lengths[s]]++] = (uint16_t)s;
    /* canonical codes, then the fast table indexed by the bit-reversed code */
    next_code[1] = 0;
    for (len = 2; len <= MAX_BITS; len++) next_code[len] = (next_code[len - 1] + h->count[len - 1]) << 1;
    for (s = 0; s < n; s++) {
        int l = lengths[s];
        if (l == 0) continue;
        if (l <= FAST_BITS) {
            unsigned r = reverse_bits(next_code[l], l), step = 1u << l, i;
            for (i = r; i < (1u << FAST_BITS); i += step) h->fast[i] = (uint16_t)((l << 9) | s);
        }
        next_code[l]++;
    }
    return 0;
}

/* Codes longer than FAST_BITS: walk the canonical code one bit at a time. */
static int huff_decode_slow(Bits *b, const Huff *h) {
    int code = 0, first = 0, index = 0, len;
    for (len = 1; len <= MAX_BITS; len++) {
        int count = h->count[len];
        code |= (int)((b->buf >> (len - 1)) & 1u);
        if (code - count < first) {
            b->buf >>= len;
            b->count -= len;
            return h->symbol[index + (code - first)];
        }
        index += count;
        first += count;
        first <<= 1;
        code <<= 1;
    }
    return -1; /* no code matches: incomplete table or corrupt data */
}

static int huff_decode(Bits *b, const Huff *h) {
    unsigned e;
    if (b->count < MAX_BITS) bits_refill(b);
    e = h->fast[b->buf & ((1u << FAST_BITS) - 1)];
    if (e) {
        int len = (int)(e >> 9);
        b->buf >>= len;
        b->count -= len;
        return (int)(e & 511u);
    }
    return huff_decode_slow(b, h);
}

/* ------------------------------------------------------------------ inflate */

static const uint16_t len_base[29] = {3,  4,  5,  6,  7,  8,  9,  10, 11,  13,  15,  17,  19,  23, 27,
                                      31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
static const uint8_t len_extra[29] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2,
                                      2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
static const uint16_t dist_base[30] = {1,    2,    3,    4,    5,    7,     9,     13,    17,  25,
                                       33,   49,   65,   97,   129,  193,   257,   385,   513, 769,
                                       1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577};
static const uint8_t dist_extra[30] = {0, 0, 0, 0, 1, 1, 2, 2,  3,  3,  4,  4,  5,  5,  6,
                                       6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13};

typedef struct Inflate {
    Bits bits;
    unsigned char *out;
    size_t cap;
    size_t pos;
    Huff lit;
    Huff dist;
} Inflate;

static int inflate_codes(Inflate *z, PmxError *err) {
    Bits *b = &z->bits;
    for (;;) {
        int sym = huff_decode(b, &z->lit);
        if (sym < 0) {
            rv_set_error(err, "deflate: invalid literal/length code");
            return -1;
        }
        if (sym < 256) {
            if (z->pos >= z->cap) {
                rv_set_error(err, "deflate: data longer than the expected %lu bytes", (unsigned long)z->cap);
                return -1;
            }
            z->out[z->pos++] = (unsigned char)sym;
        } else if (sym == 256) {
            if (bits_overran(b)) {
                rv_set_error(err, "deflate: stream is truncated");
                return -1;
            }
            return 0;
        } else {
            unsigned length, distance;
            int dsym;
            sym -= 257;
            if (sym >= 29) {
                rv_set_error(err, "deflate: invalid length symbol %d", sym + 257);
                return -1;
            }
            length = len_base[sym] + bits_get(b, len_extra[sym]);
            dsym = huff_decode(b, &z->dist);
            if (dsym < 0 || dsym >= 30) {
                rv_set_error(err, "deflate: invalid distance code");
                return -1;
            }
            distance = dist_base[dsym] + bits_get(b, dist_extra[dsym]);
            if (distance > z->pos) {
                rv_set_error(err, "deflate: distance %u reaches before the start of the data", distance);
                return -1;
            }
            if (length > z->cap - z->pos) {
                rv_set_error(err, "deflate: data longer than the expected %lu bytes", (unsigned long)z->cap);
                return -1;
            }
            {
                unsigned char *d = z->out + z->pos;
                const unsigned char *s = d - distance;
                if (distance >= length) {
                    memcpy(d, s, length);
                } else {
                    unsigned i;
                    for (i = 0; i < length; i++) d[i] = s[i];
                }
                z->pos += length;
            }
            if (b->overrun > 64) {
                rv_set_error(err, "deflate: stream is truncated");
                return -1;
            }
        }
    }
}

static int inflate_stored(Inflate *z, PmxError *err) {
    Bits *b = &z->bits;
    unsigned len, nlen;
    bits_get(b, b->count & 7); /* skip to a byte boundary */
    len = bits_get(b, 16);
    nlen = bits_get(b, 16);
    if (len != (~nlen & 0xFFFFu)) {
        rv_set_error(err, "deflate: stored block length check failed");
        return -1;
    }
    if (len > z->cap - z->pos) {
        rv_set_error(err, "deflate: data longer than the expected %lu bytes", (unsigned long)z->cap);
        return -1;
    }
    while (len > 0 && b->count >= 8) { /* bytes already in the bit buffer */
        z->out[z->pos++] = (unsigned char)bits_get(b, 8);
        len--;
    }
    if (bits_overran(b) || len > b->len - b->pos) {
        rv_set_error(err, "deflate: stored block is truncated");
        return -1;
    }
    memcpy(z->out + z->pos, b->in + b->pos, len);
    z->pos += len;
    b->pos += len;
    return 0;
}

static int inflate_fixed(Inflate *z, PmxError *err) {
    uint8_t lengths[320];
    int i;
    for (i = 0; i < 144; i++) lengths[i] = 8;
    for (; i < 256; i++) lengths[i] = 9;
    for (; i < 280; i++) lengths[i] = 7;
    for (; i < 288; i++) lengths[i] = 8;
    if (huff_build(&z->lit, lengths, 288, err, "fixed literal/length") != 0) return -1;
    for (i = 0; i < 30; i++) lengths[i] = 5;
    if (huff_build(&z->dist, lengths, 30, err, "fixed distance") != 0) return -1;
    return inflate_codes(z, err);
}

static int inflate_dynamic(Inflate *z, PmxError *err) {
    static const uint8_t order[19] = {16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15};
    Bits *b = &z->bits;
    uint8_t lengths[320];
    Huff codelen;
    int nlen, ndist, ncode, i, n;
    nlen = (int)bits_get(b, 5) + 257;
    ndist = (int)bits_get(b, 5) + 1;
    ncode = (int)bits_get(b, 4) + 4;
    if (nlen > 286 || ndist > 30) {
        rv_set_error(err, "deflate: bad code counts (%d literal/length, %d distance)", nlen, ndist);
        return -1;
    }
    memset(lengths, 0, sizeof lengths);
    for (i = 0; i < ncode; i++) lengths[order[i]] = (uint8_t)bits_get(b, 3);
    if (huff_build(&codelen, lengths, 19, err, "code length") != 0) return -1;
    n = 0;
    while (n < nlen + ndist) {
        int sym = huff_decode(b, &codelen), rep;
        uint8_t value = 0;
        if (sym < 0) {
            rv_set_error(err, "deflate: invalid code-length code");
            return -1;
        }
        if (sym < 16) {
            lengths[n++] = (uint8_t)sym;
            continue;
        }
        if (sym == 16) {
            if (n == 0) {
                rv_set_error(err, "deflate: repeat code with no previous length");
                return -1;
            }
            value = lengths[n - 1];
            rep = 3 + (int)bits_get(b, 2);
        } else if (sym == 17) {
            rep = 3 + (int)bits_get(b, 3);
        } else {
            rep = 11 + (int)bits_get(b, 7);
        }
        if (n + rep > nlen + ndist) {
            rv_set_error(err, "deflate: code lengths run past the end of the table");
            return -1;
        }
        while (rep-- > 0) lengths[n++] = value;
    }
    if (bits_overran(b)) {
        rv_set_error(err, "deflate: stream is truncated");
        return -1;
    }
    if (lengths[256] == 0) {
        rv_set_error(err, "deflate: no code for the end-of-block symbol");
        return -1;
    }
    if (huff_build(&z->lit, lengths, nlen, err, "literal/length") != 0) return -1;
    if (huff_build(&z->dist, lengths + nlen, ndist, err, "distance") != 0) return -1;
    return inflate_codes(z, err);
}

int rv_zlib_inflate(const unsigned char *in, size_t in_len, unsigned char *out, size_t out_cap,
                    size_t *out_len, PmxError *err) {
    Inflate *z;
    unsigned cmf, flg, last;
    uint32_t want, got;
    int i, rc = -1;
    *out_len = 0;
    if (in_len < 6) {
        rv_set_error(err, "zlib: stream of %lu bytes is too short", (unsigned long)in_len);
        return -1;
    }
    cmf = in[0];
    flg = in[1];
    if ((cmf & 15u) != 8 || (cmf >> 4) > 7) {
        rv_set_error(err, "zlib: compression method %u / window %u is not DEFLATE", cmf & 15u, cmf >> 4);
        return -1;
    }
    if (((cmf << 8) | flg) % 31u != 0) {
        rv_set_error(err, "zlib: header check bits are wrong");
        return -1;
    }
    if (flg & 0x20u) {
        rv_set_error(err, "zlib: preset dictionaries are not supported");
        return -1;
    }
    /* the Inflate state holds two 2.6 KB tables: keep it off the (thread) stack */
    z = (Inflate *)calloc(1, sizeof *z);
    if (!z) {
        rv_set_error(err, "zlib: out of memory");
        return -1;
    }
    z->bits.in = in + 2;
    z->bits.len = in_len - 2;
    z->out = out;
    z->cap = out_cap;
    do {
        unsigned type;
        last = bits_get(&z->bits, 1);
        type = bits_get(&z->bits, 2);
        if (type == 0)
            rc = inflate_stored(z, err);
        else if (type == 1)
            rc = inflate_fixed(z, err);
        else if (type == 2)
            rc = inflate_dynamic(z, err);
        else {
            rv_set_error(err, "deflate: invalid block type 3");
            rc = -1;
        }
        if (rc == 0 && bits_overran(&z->bits)) {
            rv_set_error(err, "deflate: stream is truncated");
            rc = -1;
        }
    } while (rc == 0 && !last);
    if (rc == 0) {
        /* Adler-32 follows on the next byte boundary, big-endian */
        bits_get(&z->bits, z->bits.count & 7);
        want = 0;
        for (i = 0; i < 4; i++) want = (want << 8) | bits_get(&z->bits, 8);
        if (bits_overran(&z->bits)) {
            rv_set_error(err, "zlib: stream ends before its Adler-32 checksum");
            rc = -1;
        } else {
            got = rv_adler32_update(1, out, z->pos);
            if (got != want) {
                rv_set_error(err, "zlib: Adler-32 mismatch (stream says %08lx, data gives %08lx)",
                             (unsigned long)want, (unsigned long)got);
                rc = -1;
            }
        }
    }
    if (rc == 0) *out_len = z->pos;
    free(z);
    return rc;
}

/* ------------------------------------------------------------------ stored-block writer */

size_t rv_zlib_store_bound(size_t n) {
    size_t blocks = n / 65535u + 1;
    return 2 + n + blocks * 5 + 4;
}

size_t rv_zlib_store_write(const unsigned char *data, size_t n, unsigned char *dst) {
    unsigned char *p = dst;
    uint32_t adler = rv_adler32_update(1, data, n);
    size_t left = n;
    *p++ = 0x78; /* CM 8, 32K window */
    *p++ = 0x01; /* no dictionary, fastest; (0x78 << 8 | 0x01) % 31 == 0 */
    do {
        size_t chunk = left < 65535u ? left : 65535u;
        int final = (chunk == left);
        *p++ = (unsigned char)(final ? 1 : 0); /* BFINAL, BTYPE 00, then pad to the byte */
        *p++ = (unsigned char)(chunk & 0xFF);
        *p++ = (unsigned char)(chunk >> 8);
        *p++ = (unsigned char)(~chunk & 0xFF);
        *p++ = (unsigned char)((~chunk >> 8) & 0xFF);
        memcpy(p, data, chunk);
        p += chunk;
        data += chunk;
        left -= chunk;
    } while (left > 0);
    *p++ = (unsigned char)(adler >> 24);
    *p++ = (unsigned char)(adler >> 16);
    *p++ = (unsigned char)(adler >> 8);
    *p++ = (unsigned char)adler;
    return (size_t)(p - dst);
}
