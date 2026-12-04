/*
 * rv_texcheck - checks the core image codecs. Headless: links only the core library, the PMX
 * library (for UTF-8 file access) and the generated data; no window, no GL.
 *
 *   rv_texcheck dump DIR      for each of the 12 compiled-in textures write
 *                               DIR/<symbol>.png|.bmp   the file bytes, exactly as compiled in
 *                               DIR/<symbol>.rgba       this decoder's RGBA8 output, rows top-down
 *                             and DIR/list.txt (one "<symbol> <ext> <width> <height>" per line)
 *   rv_texcheck compare DIR   compare DIR/<symbol>.rgba with DIR/<symbol>.ref.rgba (written by a
 *                             reference decoder, e.g. ffmpeg -pix_fmt rgba) byte for byte, and
 *                             print what the 32-bpp BMP's alpha channel holds
 *   rv_texcheck selftest      PNG encoder round trips and refusal of unsupported image features
 *
 * Exit code 0 only if every check passed.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pmx_fs.h"
#include "robin_data.h"
#include "rv_image.h"
#include "rv_zlib.h"

static const char *ext_of(const PmxTextureFile *t) {
    return t->format == PMX_IMAGE_PNG ? "png" : "bmp";
}

static int write_file(const char *dir, const char *name, const void *data, size_t size) {
    PmxError err;
    char *path = pmx_fs_join(dir, name);
    int rc = path ? pmx_fs_write_file(path, data, size, &err) : -1;
    if (rc != 0) printf("FAIL  cannot write %s: %s\n", path ? path : name, path ? err.message : "no memory");
    free(path);
    return rc;
}

static int cmd_dump(const char *dir) {
    const PmxAssetCatalog *cat = &robin_catalog;
    PmxError err;
    char list[4096], name[256];
    size_t list_len = 0;
    int i, failures = 0;
    if (pmx_fs_make_dirs(dir, &err) != 0) {
        printf("FAIL  %s\n", err.message);
        return 1;
    }
    for (i = 0; i < cat->texture_count; i++) {
        const PmxTextureEntry *e = &cat->textures[i];
        const PmxTextureFile *t = e->texture;
        RvImage img;
        double t0 = pmx_fs_seconds();
        if (rv_image_decode(t->bytes, t->byte_length, &img, &err) != 0) {
            printf("FAIL  %-26s %s: %s\n", e->symbol, t->path, err.message);
            failures++;
            continue;
        }
        printf("decoded %-26s %4dx%-4d %d channels in file, %7.1f ms  (%s)\n", e->symbol, img.width, img.height,
               img.file_channels, (pmx_fs_seconds() - t0) * 1000.0, t->path);
        if ((uint32_t)img.width != t->width || (uint32_t)img.height != t->height) {
            printf("FAIL  %s: decoded size differs from the header record\n", e->symbol);
            failures++;
        }
        snprintf(name, sizeof name, "%s.%s", e->symbol, ext_of(t));
        failures += write_file(dir, name, t->bytes, t->byte_length) != 0;
        snprintf(name, sizeof name, "%s.rgba", e->symbol);
        failures += write_file(dir, name, img.rgba, (size_t)img.width * img.height * 4) != 0;
        list_len += (size_t)snprintf(list + list_len, sizeof list - list_len, "%s %s %d %d\n", e->symbol,
                                     ext_of(t), img.width, img.height);
        rv_image_free(&img);
    }
    failures += write_file(dir, "list.txt", list, list_len) != 0;
    return failures ? 1 : 0;
}

static void alpha_report(const char *symbol, const unsigned char *rgba, size_t pixels, const char *who) {
    size_t hist[256], i, distinct = 0;
    int lo = 255, hi = 0;
    memset(hist, 0, sizeof hist);
    for (i = 0; i < pixels; i++) hist[rgba[i * 4 + 3]]++;
    for (i = 0; i < 256; i++)
        if (hist[i]) {
            distinct++;
            if ((int)i < lo) lo = (int)i;
            if ((int)i > hi) hi = (int)i;
        }
    printf("      %s alpha (%s): min %d, max %d, %lu distinct values, %lu of %lu pixels at 255, %lu at 0\n",
           symbol, who, lo, hi, (unsigned long)distinct, (unsigned long)hist[255], (unsigned long)pixels,
           (unsigned long)hist[0]);
}

static int cmd_compare(const char *dir) {
    const PmxAssetCatalog *cat = &robin_catalog;
    int i, failures = 0;
    for (i = 0; i < cat->texture_count; i++) {
        const PmxTextureEntry *e = &cat->textures[i];
        const PmxTextureFile *t = e->texture;
        char name[256], *pa, *pb;
        unsigned char *a = NULL, *b = NULL;
        size_t na = 0, nb = 0, j, diff = 0, first = 0;
        int maxd[4] = {0, 0, 0, 0};
        PmxError err;
        size_t expect = (size_t)t->width * t->height * 4;
        snprintf(name, sizeof name, "%s.rgba", e->symbol);
        pa = pmx_fs_join(dir, name);
        snprintf(name, sizeof name, "%s.ref.rgba", e->symbol);
        pb = pmx_fs_join(dir, name);
        if (pmx_fs_read_file(pa, &a, &na, &err) != 0 || pmx_fs_read_file(pb, &b, &nb, &err) != 0) {
            printf("FAIL  %-26s %s\n", e->symbol, err.message);
            failures++;
            goto next;
        }
        if (na != expect || nb != expect) {
            printf("FAIL  %-26s sizes differ: ours %lu, reference %lu, expected %lu\n", e->symbol, (unsigned long)na,
                   (unsigned long)nb, (unsigned long)expect);
            failures++;
            goto next;
        }
        for (j = 0; j < na; j++) {
            if (a[j] != b[j]) {
                int d = abs((int)a[j] - (int)b[j]);
                if (!diff) first = j;
                diff++;
                if (d > maxd[j & 3]) maxd[j & 3] = d;
            }
        }
        if (diff) {
            printf("FAIL  %-26s %4lux%-4lu %lu of %lu bytes differ (first at pixel %lu,%lu channel %lu); max |diff| "
                   "R %d G %d B %d A %d\n",
                   e->symbol, (unsigned long)t->width, (unsigned long)t->height, (unsigned long)diff,
                   (unsigned long)na, (unsigned long)((first / 4) % t->width), (unsigned long)((first / 4) / t->width),
                   (unsigned long)(first & 3), maxd[0], maxd[1], maxd[2], maxd[3]);
            failures++;
        } else {
            printf("PASS  %-26s %4lux%-4lu %s %2u bpp: all %lu RGBA bytes identical to the reference\n", e->symbol,
                   (unsigned long)t->width, (unsigned long)t->height, ext_of(t), t->bits_per_pixel,
                   (unsigned long)na);
        }
        if (t->format == PMX_IMAGE_BMP && t->bits_per_pixel == 32) {
            alpha_report(e->symbol, a, na / 4, "ours");
            alpha_report(e->symbol, b, nb / 4, "reference");
        }
    next:
        free(a);
        free(b);
        free(pa);
        free(pb);
    }
    return failures ? 1 : 0;
}

/* ------------------------------------------------------------------ self test */

static int g_fail;

static void check(int ok, const char *what) {
    printf("%s  %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok) g_fail++;
}

static void expect_refusal(const unsigned char *bytes, size_t n, const char *what, const char *needle) {
    RvImage img;
    PmxError err;
    char line[700];
    int rc = rv_image_decode(bytes, n, &img, &err);
    if (rc == 0) {
        rv_image_free(&img);
        snprintf(line, sizeof line, "refuses %s (it was accepted)", what);
        check(0, line);
        return;
    }
    snprintf(line, sizeof line, "refuses %s: \"%s\"", what, err.message);
    check(strstr(err.message, needle) != NULL, line);
}

static void roundtrip(int w, int h, int channels) {
    size_t n = (size_t)w * h * channels, i;
    unsigned char *px = (unsigned char *)malloc(n), *png = NULL, *png2 = NULL;
    size_t png_size = 0, png2_size = 0;
    RvImage img;
    PmxError err;
    char what[200];
    int ok = 1;
    uint32_t s = 12345u + (uint32_t)(w * 31 + h * 7 + channels);
    for (i = 0; i < n; i++) {
        s = s * 1103515245u + 12345u;
        px[i] = (unsigned char)(s >> 16);
    }
    if (rv_png_encode(px, w, h, channels, (size_t)w * channels, &png, &png_size, &err) != 0 ||
        rv_png_decode(png, png_size, &img, &err) != 0) {
        ok = 0;
    } else {
        int x, y;
        if (img.width != w || img.height != h || img.file_channels != channels) ok = 0;
        for (y = 0; ok && y < h; y++)
            for (x = 0; x < w; x++) {
                const unsigned char *a = px + ((size_t)y * w + x) * channels;
                const unsigned char *b = img.rgba + ((size_t)y * w + x) * 4;
                if (a[0] != b[0] || a[1] != b[1] || a[2] != b[2] || b[3] != (channels == 4 ? a[3] : 255)) {
                    ok = 0;
                    break;
                }
            }
        rv_image_free(&img);
        /* deterministic: the same pixels give the same bytes */
        if (rv_png_encode(px, w, h, channels, (size_t)w * channels, &png2, &png2_size, &err) != 0 ||
            png2_size != png_size || memcmp(png, png2, png_size) != 0)
            ok = 0;
    }
    snprintf(what, sizeof what, "PNG encode -> decode round trip, %dx%d, %d channels (%lu bytes)", w, h, channels,
             (unsigned long)png_size);
    check(ok, what);
    free(px);
    free(png);
    free(png2);
}

/* A tiny valid PNG built with the encoder, then patched to exercise refusals. */
static unsigned char *small_png(size_t *n) {
    unsigned char px[4 * 4 * 3];
    unsigned char *png = NULL;
    PmxError err;
    memset(px, 128, sizeof px);
    if (rv_png_encode(px, 4, 4, 3, 12, &png, n, &err) != 0) return NULL;
    return png;
}

static void fix_crc(unsigned char *chunk, uint32_t len) {
    RvCrc32 c;
    uint32_t v;
    rv_crc32_init(&c);
    v = rv_crc32_update(&c, 0, chunk + 4, 4 + len);
    chunk[8 + len] = (unsigned char)(v >> 24);
    chunk[9 + len] = (unsigned char)(v >> 16);
    chunk[10 + len] = (unsigned char)(v >> 8);
    chunk[11 + len] = (unsigned char)v;
}

static void le32put(unsigned char *p, uint32_t v) {
    p[0] = (unsigned char)v;
    p[1] = (unsigned char)(v >> 8);
    p[2] = (unsigned char)(v >> 16);
    p[3] = (unsigned char)(v >> 24);
}

static int cmd_selftest(void) {
    size_t n;
    unsigned char *png;
    /* zlib streams from other encoders: fixed Huffman ("hello", zlib level 6) */
    {
        static const unsigned char hello[] = {0x78, 0x9c, 0xcb, 0x48, 0xcd, 0xc9, 0xc9, 0x07, 0x00, 0x06, 0x2c, 0x02, 0x15};
        unsigned char out[16];
        size_t len = 0;
        PmxError err;
        int rc = rv_zlib_inflate(hello, sizeof hello, out, sizeof out, &len, &err);
        check(rc == 0 && len == 5 && memcmp(out, "hello", 5) == 0, "inflate: fixed-Huffman zlib stream \"hello\"");
    }
    roundtrip(1, 1, 3);
    roundtrip(7, 5, 4);
    roundtrip(300, 200, 3);  /* > 65535 raw bytes: several stored blocks */
    roundtrip(257, 129, 4);
    png = small_png(&n);
    check(png != NULL, "small PNG for the refusal tests");
    if (png) {
        unsigned char *m = (unsigned char *)malloc(n);
        /* IHDR data starts at byte 16; fields: width 16, height 20, depth 24, colour 25, interlace 28 */
        memcpy(m, png, n); m[25] = 3; fix_crc(m + 8, 13);
        expect_refusal(m, n, "a palette PNG", "colour type 3");
        memcpy(m, png, n); m[25] = 0; fix_crc(m + 8, 13);
        expect_refusal(m, n, "a greyscale PNG", "colour type 0");
        memcpy(m, png, n); m[25] = 4; fix_crc(m + 8, 13);
        expect_refusal(m, n, "a greyscale+alpha PNG", "colour type 4");
        memcpy(m, png, n); m[24] = 16; fix_crc(m + 8, 13);
        expect_refusal(m, n, "a 16-bit PNG", "bit depth 16");
        memcpy(m, png, n); m[28] = 1; fix_crc(m + 8, 13);
        expect_refusal(m, n, "an interlaced PNG", "interlaced");
        memcpy(m, png, n); m[20] ^= 0x01;
        expect_refusal(m, n, "a PNG with a bad CRC", "CRC");
        memcpy(m, png, n);
        expect_refusal(m, n - 20, "a truncated PNG", "PNG");
        {
            /* IDAT starts at byte 33 (8 signature + 25 IHDR). Rebuild its zlib stream (stored
               blocks, valid Adler-32) around raw rows whose first filter byte is 7. */
            unsigned char raw[4 * (1 + 12)];
            uint32_t idat_len = (uint32_t)(n - 33 - 12 - 12);
            memset(raw, 128, sizeof raw);
            raw[0] = 7;
            raw[13] = raw[26] = raw[39] = 0;
            memcpy(m, png, n);
            if (rv_zlib_store_bound(sizeof raw) == idat_len) {
                rv_zlib_store_write(raw, sizeof raw, m + 33 + 8);
                fix_crc(m + 33, idat_len);
                expect_refusal(m, n, "a PNG row with filter type 7", "filter type 7");
            } else {
                check(0, "PNG with an invalid filter type could not be built");
            }
        }
        free(m);
        free(png);
    }
    {
        /* BMPs: start from a valid 2x2 24-bit file and change one field */
        unsigned char bmp[54 + 16];
        memset(bmp, 0, sizeof bmp);
        bmp[0] = 'B'; bmp[1] = 'M';
        le32put(bmp + 2, sizeof bmp);
        le32put(bmp + 10, 54);
        le32put(bmp + 14, 40);
        le32put(bmp + 18, 2);
        le32put(bmp + 22, 2);
        bmp[26] = 1; bmp[28] = 24;
        {
            RvImage img;
            PmxError err;
            int rc;
            bmp[54] = 10; bmp[55] = 20; bmp[56] = 30; /* bottom-left pixel B,G,R */
            rc = rv_bmp_decode(bmp, sizeof bmp, &img, &err);
            check(rc == 0 && img.rgba[(1 * 2 + 0) * 4 + 0] == 30 && img.rgba[(1 * 2 + 0) * 4 + 2] == 10,
                  "BMP 24-bit: first stored row is the bottom row, bytes are B,G,R");
            if (rc == 0) rv_image_free(&img);
            le32put(bmp + 22, (uint32_t)-2);
            rc = rv_bmp_decode(bmp, sizeof bmp, &img, &err);
            check(rc == 0 && img.rgba[0] == 30, "BMP 24-bit with negative height is top-down");
            if (rc == 0) rv_image_free(&img);
            le32put(bmp + 22, 2);
        }
        bmp[28] = 8;
        expect_refusal(bmp, sizeof bmp, "an 8-bit palette BMP", "8 bits per pixel");
        bmp[28] = 16;
        expect_refusal(bmp, sizeof bmp, "a 16-bit BMP", "16 bits per pixel");
        bmp[28] = 24; bmp[30] = 1;
        expect_refusal(bmp, sizeof bmp, "an RLE8 BMP", "BI_RLE8");
        bmp[30] = 0; le32put(bmp + 14, 12);
        expect_refusal(bmp, sizeof bmp, "an OS/2 BMP", "BITMAPCOREHEADER");
        le32put(bmp + 14, 40);
        expect_refusal(bmp, 60, "a truncated BMP", "truncated");
    }
    expect_refusal((const unsigned char *)"GIF89a....", 10, "a GIF", "not a PNG or BMP");
    printf("%s\n", g_fail ? "selftest: FAILED" : "selftest: all passed");
    return g_fail ? 1 : 0;
}

static int texcheck_main(int argc, char **argv) {
    if (argc >= 3 && strcmp(argv[1], "dump") == 0) return cmd_dump(argv[2]);
    if (argc >= 3 && strcmp(argv[1], "compare") == 0) return cmd_compare(argv[2]);
    if (argc >= 2 && strcmp(argv[1], "selftest") == 0) return cmd_selftest();
    fprintf(stderr, "usage: rv_texcheck dump DIR | compare DIR | selftest\n");
    return 2;
}

PMX_DEFINE_UTF8_MAIN(texcheck_main)
