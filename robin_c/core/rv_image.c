/*
 * rv_image.c - PNG and BMP decoding to RGBA8, and a PNG writer (stored deflate).
 * See rv_image.h for exactly which variants are handled. Every size and offset read from a file
 * is checked against the buffer before use.
 */
#include <stdlib.h>
#include <string.h>
#include "rv_image.h"
#include "rv_util.h"
#include "rv_zlib.h"

#define RV_IMAGE_MAX_SIDE 32768u

static uint32_t be32(const unsigned char *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static uint32_t le32(const unsigned char *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static unsigned le16(const unsigned char *p) {
    return (unsigned)p[0] | ((unsigned)p[1] << 8);
}

static void put_be32(unsigned char *p, uint32_t v) {
    p[0] = (unsigned char)(v >> 24);
    p[1] = (unsigned char)(v >> 16);
    p[2] = (unsigned char)(v >> 8);
    p[3] = (unsigned char)v;
}

void rv_image_free(RvImage *img) {
    if (!img) return;
    free(img->rgba);
    memset(img, 0, sizeof *img);
}

static const unsigned char png_signature[8] = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n'};

int rv_image_decode(const unsigned char *bytes, size_t size, RvImage *out, PmxError *err) {
    memset(out, 0, sizeof *out);
    if (size >= 8 && memcmp(bytes, png_signature, 8) == 0) return rv_png_decode(bytes, size, out, err);
    if (size >= 2 && bytes[0] == 'B' && bytes[1] == 'M') return rv_bmp_decode(bytes, size, out, err);
    rv_set_error(err, "not a PNG or BMP file (unknown signature)");
    return -1;
}

/* ------------------------------------------------------------------ PNG */

static const char *png_colour_name(unsigned type) {
    switch (type) {
    case 0: return "greyscale";
    case 2: return "RGB";
    case 3: return "palette";
    case 4: return "greyscale+alpha";
    case 6: return "RGBA";
    default: return "invalid";
    }
}

static int is_chunk_letter(unsigned char c) {
    return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z');
}

static unsigned char paeth(unsigned char a, unsigned char b, unsigned char c) {
    int p = (int)a + (int)b - (int)c;
    int pa = abs(p - (int)a), pb = abs(p - (int)b), pc = abs(p - (int)c);
    if (pa <= pb && pa <= pc) return a;
    if (pb <= pc) return b;
    return c;
}

/* Undo the per-row filters in place. raw holds height rows of (1 + stride) bytes. */
static int png_unfilter(unsigned char *raw, uint32_t height, size_t stride, unsigned bpp, PmxError *err) {
    uint32_t y;
    size_t i;
    for (y = 0; y < height; y++) {
        unsigned char *row = raw + (size_t)y * (stride + 1);
        unsigned char *cur = row + 1;
        const unsigned char *prev = y ? row - stride : NULL; /* previous row's pixels */
        unsigned type = row[0];
        switch (type) {
        case 0:
            break;
        case 1:
            for (i = bpp; i < stride; i++) cur[i] = (unsigned char)(cur[i] + cur[i - bpp]);
            break;
        case 2:
            if (prev)
                for (i = 0; i < stride; i++) cur[i] = (unsigned char)(cur[i] + prev[i]);
            break;
        case 3:
            for (i = 0; i < stride; i++) {
                unsigned left = i >= bpp ? cur[i - bpp] : 0, up = prev ? prev[i] : 0;
                cur[i] = (unsigned char)(cur[i] + ((left + up) >> 1));
            }
            break;
        case 4:
            for (i = 0; i < stride; i++) {
                unsigned char left = i >= bpp ? cur[i - bpp] : 0;
                unsigned char up = prev ? prev[i] : 0;
                unsigned char upleft = (prev && i >= bpp) ? prev[i - bpp] : 0;
                cur[i] = (unsigned char)(cur[i] + paeth(left, up, upleft));
            }
            break;
        default:
            rv_set_error(err, "PNG row %lu has invalid filter type %u", (unsigned long)y, type);
            return -1;
        }
    }
    return 0;
}

int rv_png_decode(const unsigned char *d, size_t n, RvImage *out, PmxError *err) {
    RvCrc32 crc;
    size_t pos = 8, idat_total = 0, raw_size, raw_len = 0, stride;
    uint32_t width = 0, height = 0;
    unsigned depth = 0, colour = 0, bpp;
    int seen_ihdr = 0, seen_idat = 0, idat_ended = 0, seen_iend = 0;
    unsigned char *idat = NULL, *raw = NULL;
    memset(out, 0, sizeof *out);
    if (n < 8 || memcmp(d, png_signature, 8) != 0) {
        rv_set_error(err, "PNG signature missing");
        return -1;
    }
    rv_crc32_init(&crc);
    /* pass 1: walk and check every chunk, read IHDR, measure the IDAT data */
    while (!seen_iend) {
        uint32_t len, stored_crc;
        const unsigned char *type;
        if (pos >= n) {
            rv_set_error(err, "PNG ends without an IEND chunk");
            return -1;
        }
        if (n - pos < 12) {
            rv_set_error(err, "PNG chunk header at byte %lu is truncated", (unsigned long)pos);
            return -1;
        }
        len = be32(d + pos);
        type = d + pos + 4;
        if (!is_chunk_letter(type[0]) || !is_chunk_letter(type[1]) || !is_chunk_letter(type[2]) ||
            !is_chunk_letter(type[3])) {
            rv_set_error(err, "PNG chunk at byte %lu has an invalid type", (unsigned long)pos);
            return -1;
        }
        if (len > 0x7FFFFFFFu || len > n - pos - 12) {
            rv_set_error(err, "PNG chunk %.4s at byte %lu runs past the end of the file", (const char *)type,
                         (unsigned long)pos);
            return -1;
        }
        stored_crc = be32(d + pos + 8 + len);
        if (rv_crc32_update(&crc, 0, type, 4 + (size_t)len) != stored_crc) {
            rv_set_error(err, "PNG chunk %.4s at byte %lu fails its CRC", (const char *)type, (unsigned long)pos);
            return -1;
        }
        if (!seen_ihdr && memcmp(type, "IHDR", 4) != 0) {
            rv_set_error(err, "PNG first chunk is %.4s, not IHDR", (const char *)type);
            return -1;
        }
        if (memcmp(type, "IHDR", 4) == 0) {
            const unsigned char *h = d + pos + 8;
            if (seen_ihdr || len != 13) {
                rv_set_error(err, "PNG has a malformed or repeated IHDR chunk");
                return -1;
            }
            width = be32(h);
            height = be32(h + 4);
            depth = h[8];
            colour = h[9];
            if (width == 0 || height == 0 || width > RV_IMAGE_MAX_SIDE || height > RV_IMAGE_MAX_SIDE) {
                rv_set_error(err, "PNG size %lux%lu is not supported (each side 1..%u)", (unsigned long)width,
                             (unsigned long)height, RV_IMAGE_MAX_SIDE);
                return -1;
            }
            if (colour != 2 && colour != 6) {
                rv_set_error(err, "PNG colour type %u (%s) is not supported; only 8-bit RGB (2) and RGBA (6) are",
                             colour, png_colour_name(colour));
                return -1;
            }
            if (depth != 8) {
                rv_set_error(err, "PNG bit depth %u is not supported; only 8 bits per channel is", depth);
                return -1;
            }
            if (h[10] != 0) {
                rv_set_error(err, "PNG compression method %u is not valid", h[10]);
                return -1;
            }
            if (h[11] != 0) {
                rv_set_error(err, "PNG filter method %u is not valid", h[11]);
                return -1;
            }
            if (h[12] == 1) {
                rv_set_error(err, "Adam7-interlaced PNGs are not supported");
                return -1;
            }
            if (h[12] != 0) {
                rv_set_error(err, "PNG interlace method %u is not valid", h[12]);
                return -1;
            }
            seen_ihdr = 1;
        } else if (memcmp(type, "IDAT", 4) == 0) {
            if (idat_ended) {
                rv_set_error(err, "PNG IDAT chunks are not consecutive");
                return -1;
            }
            idat_total += len;
            seen_idat = 1;
        } else {
            if (seen_idat) idat_ended = 1;
            if (memcmp(type, "IEND", 4) == 0) {
                seen_iend = 1;
            } else if (memcmp(type, "PLTE", 4) == 0) {
                /* optional suggested palette for RGB/RGBA images: not needed to decode */
            } else if ((type[0] & 0x20) == 0) {
                rv_set_error(err, "PNG critical chunk %.4s is not supported", (const char *)type);
                return -1;
            }
            /* other ancillary chunks (gAMA, sRGB, iCCP, pHYs, tEXt, ...) are skipped: like MMD,
               the pixels are used as stored, with no colour management */
        }
        pos += 12 + (size_t)len;
    }
    if (!seen_idat) {
        rv_set_error(err, "PNG has no IDAT chunk");
        return -1;
    }
    bpp = colour == 6 ? 4u : 3u;
    stride = (size_t)width * bpp;
    raw_size = (size_t)height * (stride + 1);
    /* pass 2: gather the IDAT data */
    idat = (unsigned char *)malloc(idat_total ? idat_total : 1);
    raw = (unsigned char *)malloc(raw_size);
    out->rgba = (unsigned char *)malloc((size_t)width * height * 4);
    if (!idat || !raw || !out->rgba) {
        rv_set_error(err, "PNG: out of memory for a %lux%lu image", (unsigned long)width, (unsigned long)height);
        goto fail;
    }
    {
        size_t p = 8, at = 0;
        for (;;) {
            uint32_t len = be32(d + p);
            if (memcmp(d + p + 4, "IDAT", 4) == 0) {
                memcpy(idat + at, d + p + 8, len);
                at += len;
            } else if (memcmp(d + p + 4, "IEND", 4) == 0) {
                break;
            }
            p += 12 + (size_t)len;
        }
    }
    if (rv_zlib_inflate(idat, idat_total, raw, raw_size, &raw_len, err) != 0) {
        rv_error_prefix(err, "PNG image data");
        goto fail;
    }
    if (raw_len != raw_size) {
        rv_set_error(err, "PNG image data is %lu bytes, expected %lu for %lux%lu", (unsigned long)raw_len,
                     (unsigned long)raw_size, (unsigned long)width, (unsigned long)height);
        goto fail;
    }
    if (png_unfilter(raw, height, stride, bpp, err) != 0) goto fail;
    {
        uint32_t y, x;
        for (y = 0; y < height; y++) {
            const unsigned char *s = raw + (size_t)y * (stride + 1) + 1;
            unsigned char *o = out->rgba + (size_t)y * width * 4;
            if (bpp == 4) {
                memcpy(o, s, stride);
            } else {
                for (x = 0; x < width; x++, s += 3, o += 4) {
                    o[0] = s[0];
                    o[1] = s[1];
                    o[2] = s[2];
                    o[3] = 255;
                }
            }
        }
    }
    out->width = (int)width;
    out->height = (int)height;
    out->file_channels = (int)bpp;
    out->has_alpha_mask = colour == 6;
    free(idat);
    free(raw);
    return 0;
fail:
    free(idat);
    free(raw);
    rv_image_free(out);
    return -1;
}

/* ------------------------------------------------------------------ BMP */

typedef struct BmpChannel {
    uint32_t mask;
    int shift;
    int bits; /* 0 = channel absent */
} BmpChannel;

static int bmp_channel(BmpChannel *c, uint32_t mask, const char *name, PmxError *err) {
    uint32_t m = mask;
    c->mask = mask;
    c->shift = 0;
    c->bits = 0;
    if (mask == 0) return 0;
    while ((m & 1u) == 0) {
        m >>= 1;
        c->shift++;
    }
    while (m & 1u) {
        m >>= 1;
        c->bits++;
    }
    if (m != 0) {
        rv_set_error(err, "BMP %s mask %08lx is not contiguous", name, (unsigned long)mask);
        return -1;
    }
    if (c->bits > 8) {
        rv_set_error(err, "BMP %s mask %08lx is wider than 8 bits, which is not supported", name,
                     (unsigned long)mask);
        return -1;
    }
    return 0;
}

static unsigned char bmp_extract(const BmpChannel *c, uint32_t v, unsigned char absent) {
    uint32_t x, maxv;
    if (c->bits == 0) return absent;
    x = (v & c->mask) >> c->shift;
    if (c->bits == 8) return (unsigned char)x;
    maxv = (1u << c->bits) - 1u;
    return (unsigned char)((x * 255u + maxv / 2u) / maxv);
}

static const char *bmp_compression_name(uint32_t c) {
    switch (c) {
    case 0: return "BI_RGB";
    case 1: return "BI_RLE8";
    case 2: return "BI_RLE4";
    case 3: return "BI_BITFIELDS";
    case 4: return "BI_JPEG";
    case 5: return "BI_PNG";
    case 6: return "BI_ALPHABITFIELDS";
    default: return "unknown";
    }
}

int rv_bmp_decode(const unsigned char *d, size_t n, RvImage *out, PmxError *err) {
    uint32_t data_offset, dib, compression, rmask, gmask, bmask, amask;
    int32_t w, h;
    unsigned planes, bpp;
    int top_down;
    size_t stride, y;
    BmpChannel cr, cg, cb, ca;
    memset(out, 0, sizeof *out);
    if (n < 18 || d[0] != 'B' || d[1] != 'M') {
        rv_set_error(err, "BMP signature missing or file too short");
        return -1;
    }
    data_offset = le32(d + 10);
    dib = le32(d + 14);
    if (dib == 12) {
        rv_set_error(err, "BMP with an OS/2 BITMAPCOREHEADER (12 bytes) is not supported");
        return -1;
    }
    if (dib != 40 && dib != 52 && dib != 56 && dib != 108 && dib != 124) {
        rv_set_error(err, "BMP info header of %lu bytes is not supported (40, 52, 56, 108 or 124)",
                     (unsigned long)dib);
        return -1;
    }
    if (n < 14 + (size_t)dib) {
        rv_set_error(err, "BMP info header is truncated");
        return -1;
    }
    w = (int32_t)le32(d + 18);
    h = (int32_t)le32(d + 22);
    planes = le16(d + 26);
    bpp = le16(d + 28);
    compression = le32(d + 30);
    if (w <= 0 || h == 0 || h == INT32_MIN || (uint32_t)w > RV_IMAGE_MAX_SIDE ||
        (uint32_t)(h < 0 ? -h : h) > RV_IMAGE_MAX_SIDE) {
        rv_set_error(err, "BMP size %ldx%ld is not supported", (long)w, (long)h);
        return -1;
    }
    top_down = h < 0;
    if (top_down) h = -h;
    if (planes != 1) {
        rv_set_error(err, "BMP plane count %u is not valid", planes);
        return -1;
    }
    if (bpp != 24 && bpp != 32) {
        rv_set_error(err, "BMP with %u bits per pixel is not supported (only 24 and 32; no palettes or 16-bit)",
                     bpp);
        return -1;
    }
    if (compression == 0) {
        /* BI_RGB: bytes are B, G, R (and an unused fourth byte at 32 bpp, as Windows defines it) */
        rmask = 0x00FF0000u;
        gmask = 0x0000FF00u;
        bmask = 0x000000FFu;
        amask = 0;
    } else if ((compression == 3 || compression == 6) && bpp == 32) {
        if (dib >= 52) {
            rmask = le32(d + 54);
            gmask = le32(d + 58);
            bmask = le32(d + 62);
            amask = dib >= 56 ? le32(d + 66) : 0;
            if (compression == 6 && dib < 56) {
                rv_set_error(err, "BMP BI_ALPHABITFIELDS without an alpha mask field");
                return -1;
            }
        } else {
            /* 40-byte header: the masks follow it */
            size_t need = 14 + 40 + (compression == 6 ? 16 : 12);
            if (n < need) {
                rv_set_error(err, "BMP colour masks are truncated");
                return -1;
            }
            rmask = le32(d + 54);
            gmask = le32(d + 58);
            bmask = le32(d + 62);
            amask = compression == 6 ? le32(d + 66) : 0;
        }
    } else {
        rv_set_error(err, "BMP compression %lu (%s) at %u bpp is not supported", (unsigned long)compression,
                     bmp_compression_name(compression), bpp);
        return -1;
    }
    if (bmp_channel(&cr, rmask, "red", err) || bmp_channel(&cg, gmask, "green", err) ||
        bmp_channel(&cb, bmask, "blue", err) || bmp_channel(&ca, amask, "alpha", err))
        return -1;
    if (cr.bits == 0 || cg.bits == 0 || cb.bits == 0) {
        rv_set_error(err, "BMP has an empty red, green or blue mask");
        return -1;
    }
    stride = (((size_t)w * bpp + 31u) / 32u) * 4u;
    if (data_offset < 14 + dib || data_offset > n || stride * (size_t)h > n - data_offset) {
        rv_set_error(err, "BMP pixel data is truncated or its offset (%lu) is invalid", (unsigned long)data_offset);
        return -1;
    }
    out->rgba = (unsigned char *)malloc((size_t)w * (size_t)h * 4);
    if (!out->rgba) {
        rv_set_error(err, "BMP: out of memory for a %ldx%ld image", (long)w, (long)h);
        return -1;
    }
    for (y = 0; y < (size_t)h; y++) {
        const unsigned char *s = d + data_offset + y * stride;
        size_t dest_row = top_down ? y : (size_t)h - 1 - y; /* bottom-up unless the height was negative */
        unsigned char *o = out->rgba + dest_row * (size_t)w * 4;
        int32_t x;
        if (bpp == 24) {
            for (x = 0; x < w; x++, s += 3, o += 4) {
                o[0] = s[2];
                o[1] = s[1];
                o[2] = s[0];
                o[3] = 255;
            }
        } else {
            for (x = 0; x < w; x++, s += 4, o += 4) {
                uint32_t v = le32(s);
                o[0] = bmp_extract(&cr, v, 0);
                o[1] = bmp_extract(&cg, v, 0);
                o[2] = bmp_extract(&cb, v, 0);
                o[3] = bmp_extract(&ca, v, 255);
            }
        }
    }
    out->width = w;
    out->height = h;
    out->file_channels = ca.bits ? 4 : 3;
    out->has_alpha_mask = ca.bits != 0;
    return 0;
}

/* ------------------------------------------------------------------ PNG writer */

static unsigned char *put_chunk(unsigned char *p, const RvCrc32 *crc, const char *type, const unsigned char *data,
                                size_t len) {
    put_be32(p, (uint32_t)len);
    memcpy(p + 4, type, 4);
    if (len) memmove(p + 8, data, len);
    put_be32(p + 8 + len, rv_crc32_update(crc, 0, p + 4, 4 + len));
    return p + 12 + len;
}

int rv_png_encode(const unsigned char *pixels, int width, int height, int channels, size_t stride,
                  unsigned char **out, size_t *out_size, PmxError *err) {
    RvCrc32 crc;
    unsigned char ihdr[13], *raw = NULL, *buf = NULL, *p;
    size_t row_bytes, raw_size, zbound, zlen, total;
    int y;
    *out = NULL;
    *out_size = 0;
    if (width <= 0 || height <= 0 || (unsigned)width > RV_IMAGE_MAX_SIDE || (unsigned)height > RV_IMAGE_MAX_SIDE ||
        (channels != 3 && channels != 4)) {
        rv_set_error(err, "PNG encode: unsupported size %dx%d or channel count %d", width, height, channels);
        return -1;
    }
    row_bytes = (size_t)width * (size_t)channels;
    raw_size = (size_t)height * (row_bytes + 1);
    if (raw_size > 0x7FFFFFFFu - 1024u) {
        rv_set_error(err, "PNG encode: image too large for one IDAT chunk");
        return -1;
    }
    zbound = rv_zlib_store_bound(raw_size);
    total = 8 + (12 + 13) + (12 + zbound) + 12;
    raw = (unsigned char *)malloc(raw_size);
    buf = (unsigned char *)malloc(total);
    if (!raw || !buf) {
        free(raw);
        free(buf);
        rv_set_error(err, "PNG encode: out of memory");
        return -1;
    }
    for (y = 0; y < height; y++) {
        unsigned char *r = raw + (size_t)y * (row_bytes + 1);
        r[0] = 0; /* filter: none */
        memcpy(r + 1, pixels + (size_t)y * stride, row_bytes);
    }
    rv_crc32_init(&crc);
    put_be32(ihdr, (uint32_t)width);
    put_be32(ihdr + 4, (uint32_t)height);
    ihdr[8] = 8;
    ihdr[9] = (unsigned char)(channels == 4 ? 6 : 2);
    ihdr[10] = ihdr[11] = ihdr[12] = 0;
    p = buf;
    memcpy(p, png_signature, 8);
    p += 8;
    p = put_chunk(p, &crc, "IHDR", ihdr, 13);
    /* IDAT: write the zlib stream straight into place, then wrap it */
    zlen = rv_zlib_store_write(raw, raw_size, p + 8);
    p = put_chunk(p, &crc, "IDAT", p + 8, zlen);
    p = put_chunk(p, &crc, "IEND", NULL, 0);
    free(raw);
    *out = buf;
    *out_size = (size_t)(p - buf);
    return 0;
}
