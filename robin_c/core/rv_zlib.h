/*
 * rv_zlib.h - zlib streams (RFC 1950) holding DEFLATE data (RFC 1951): a decoder for all three
 * block types, a writer that uses stored (uncompressed) blocks only, and the CRC-32 and
 * Adler-32 checksums that PNG and zlib need.
 *
 * Headless: no OS or GL headers. Thread-safe: no mutable static state.
 */
#ifndef RV_ZLIB_H
#define RV_ZLIB_H

#include <stddef.h>
#include <stdint.h>
#include "pmx.h" /* PmxError */

#ifdef __cplusplus
extern "C" {
#endif

/* CRC-32 (ISO 3309, as used by PNG), table built per call: cheap, and no shared state. */
typedef struct RvCrc32 {
    uint32_t table[256];
} RvCrc32;
void rv_crc32_init(RvCrc32 *c);
/* crc starts at 0; pass the previous result to continue a running checksum. */
uint32_t rv_crc32_update(const RvCrc32 *c, uint32_t crc, const unsigned char *p, size_t n);

/* Adler-32 (RFC 1950). adler starts at 1. */
uint32_t rv_adler32_update(uint32_t adler, const unsigned char *p, size_t n);

/* Decode a complete zlib stream into out[0..out_cap). The stream must end with a final block
   and a matching Adler-32. *out_len receives the number of bytes produced. Fails with a message
   on a malformed or truncated stream, a preset dictionary, or output larger than out_cap. */
int rv_zlib_inflate(const unsigned char *in, size_t in_len, unsigned char *out, size_t out_cap,
                    size_t *out_len, PmxError *err);

/* Bytes rv_zlib_store_write needs for n input bytes. */
size_t rv_zlib_store_bound(size_t n);
/* Write data as a zlib stream made of stored blocks (no compression). dst must hold
   rv_zlib_store_bound(n) bytes. Returns the number of bytes written. */
size_t rv_zlib_store_write(const unsigned char *data, size_t n, unsigned char *dst);

#ifdef __cplusplus
}
#endif

#endif /* RV_ZLIB_H */
