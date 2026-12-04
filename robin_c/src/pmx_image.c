/* pmx_image.c - read width, height and bit depth from PNG and BMP file headers.
   Only the header is parsed; the image data stays encoded. */
#include <string.h>
#include "pmx_assets.h"
#include "pmx_internal.h"

static uint32_t be32(const unsigned char *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static uint32_t le32(const unsigned char *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static unsigned le16(const unsigned char *p) {
    return (unsigned)p[0] | ((unsigned)p[1] << 8);
}

const char *pmx_image_format_name(int format) {
    switch (format) {
    case PMX_IMAGE_PNG: return "PNG";
    case PMX_IMAGE_BMP: return "BMP";
    default: return "unknown";
    }
}

int pmx_image_probe(const unsigned char *d, size_t n, PmxImageInfo *info, PmxError *err) {
    static const unsigned char png_sig[8] = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n'};
    memset(info, 0, sizeof *info);
    if (n >= 8 && memcmp(d, png_sig, 8) == 0) {
        unsigned depth, color, channels;
        if (n < 33 || be32(d + 8) != 13 || memcmp(d + 12, "IHDR", 4) != 0) {
            pmx_set_error(err, "PNG without a valid IHDR chunk");
            return -1;
        }
        depth = d[24];
        color = d[25];
        switch (color) {
        case 0: channels = 1; break; /* grey */
        case 2: channels = 3; break; /* RGB */
        case 3: channels = 1; break; /* palette */
        case 4: channels = 2; break; /* grey + alpha */
        case 6: channels = 4; break; /* RGBA */
        default:
            pmx_set_error(err, "PNG colour type %u is not valid", color);
            return -1;
        }
        info->format = PMX_IMAGE_PNG;
        info->width = be32(d + 16);
        info->height = be32(d + 20);
        info->bits_per_pixel = (uint16_t)(depth * channels);
        return 0;
    }
    if (n >= 2 && d[0] == 'B' && d[1] == 'M') {
        uint32_t dib;
        if (n < 18) {
            pmx_set_error(err, "BMP shorter than its file header");
            return -1;
        }
        dib = le32(d + 14);
        if (dib == 12) { /* BITMAPCOREHEADER */
            if (n < 26) {
                pmx_set_error(err, "truncated BMP core header");
                return -1;
            }
            info->width = le16(d + 18);
            info->height = le16(d + 20);
            info->bits_per_pixel = (uint16_t)le16(d + 24);
        } else if (dib >= 40) { /* BITMAPINFOHEADER and its V2..V5 extensions */
            uint32_t w, h;
            if (n < 30) {
                pmx_set_error(err, "truncated BMP info header");
                return -1;
            }
            w = le32(d + 18);
            h = le32(d + 22);
            /* height is signed: negative means the rows are stored top-down */
            info->width = w;
            info->height = (h & 0x80000000u) ? (uint32_t)(0u - h) : h;
            info->bits_per_pixel = (uint16_t)le16(d + 28);
        } else {
            pmx_set_error(err, "BMP header size %lu is not one this reader knows", (unsigned long)dib);
            return -1;
        }
        info->format = PMX_IMAGE_BMP;
        return 0;
    }
    pmx_set_error(err, "not a PNG or BMP file");
    return -1;
}
