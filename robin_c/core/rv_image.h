/*
 * rv_image.h - decode the texture files this model uses into RGBA8 pixels, and write PNGs.
 *
 * Decoders (from the file bytes in memory, e.g. the compiled-in PmxTextureFile bytes):
 *   PNG: 8-bit RGB (colour type 2) and RGBA (colour type 6), non-interlaced, all five row
 *        filters, chunk CRCs and the zlib Adler-32 checked. Ancillary chunks are skipped.
 *   BMP: BITMAPINFOHEADER and its V2/V3/V4/V5 extensions; 24 bpp BI_RGB; 32 bpp BI_RGB
 *        (fourth byte ignored, opaque) and BI_BITFIELDS (masks from the header or after it,
 *        alpha used when an alpha mask is given); bottom-up and top-down rows.
 * Anything else (palette, grey, 16-bit, interlaced PNG; RLE, 1/4/8/16 bpp BMP, ...) fails with a
 * message naming the feature.
 *
 * Output is always RGBA, 8 bits per channel, rows top to bottom (the first row is the top of the
 * image, which is where MMD's UV origin is). Opaque formats get alpha 255.
 *
 * Headless: no OS or GL headers.
 */
#ifndef RV_IMAGE_H
#define RV_IMAGE_H

#include <stddef.h>
#include <stdint.h>
#include "pmx.h" /* PmxError */

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RvImage {
    int width;
    int height;
    int file_channels;   /* channels stored in the file: 3 (RGB) or 4 (RGBA) */
    int has_alpha_mask;  /* BMP: an alpha mask was present; PNG: colour type 6 */
    unsigned char *rgba; /* width * height * 4 bytes, malloc'd */
} RvImage;

/* Decode a PNG or BMP (chosen by signature). On success fills *out (free with rv_image_free). */
int rv_image_decode(const unsigned char *bytes, size_t size, RvImage *out, PmxError *err);
int rv_png_decode(const unsigned char *bytes, size_t size, RvImage *out, PmxError *err);
int rv_bmp_decode(const unsigned char *bytes, size_t size, RvImage *out, PmxError *err);
void rv_image_free(RvImage *img);

/* Encode 8-bit pixels (channels 3 = RGB or 4 = RGBA, rows top to bottom, stride bytes apart) as a
   PNG with stored deflate blocks. *out is malloc'd. The output depends only on the inputs. */
int rv_png_encode(const unsigned char *pixels, int width, int height, int channels, size_t stride,
                  unsigned char **out, size_t *out_size, PmxError *err);

#ifdef __cplusplus
}
#endif

#endif /* RV_IMAGE_H */
