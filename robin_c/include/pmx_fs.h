/*
 * pmx_fs.h - file access with UTF-8 paths.
 *
 * On Windows, fopen() and a plain main()'s argv go through the ANSI code page and can corrupt
 * non-ASCII names (the model files here have Chinese names). These helpers take UTF-8 paths and
 * use the wide-character APIs under _WIN32; elsewhere they use fopen/POSIX directly.
 * Tools use PMX_DEFINE_UTF8_MAIN(tool_main) to receive argv as UTF-8 on every platform.
 */
#ifndef PMX_FS_H
#define PMX_FS_H

#include <stddef.h>
#include "pmx.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Read a whole file. *out_data is malloc'd (release with free). Returns 0 or -1 with *err. */
int pmx_fs_read_file(const char *path, unsigned char **out_data, size_t *out_size, PmxError *err);

/* Create or replace a file with the given bytes. Returns 0 or -1 with *err. */
int pmx_fs_write_file(const char *path, const void *data, size_t size, PmxError *err);

/* Create a directory and any missing parents (like mkdir -p). Returns 0 or -1 with *err. */
int pmx_fs_make_dirs(const char *path, PmxError *err);

/* Create the parent directories of a file path. */
int pmx_fs_make_parent_dirs(const char *file_path, PmxError *err);

/* List every regular file below dir, recursively, as paths relative to dir with '/'
   separators, sorted bytewise (UTF-8 code point order). Release with pmx_fs_free_list. */
int pmx_fs_list_files(const char *dir, char ***out_paths, int *out_count, PmxError *err);
void pmx_fs_free_list(char **paths, int count);

/* Delete a file. Returns 0 on success. */
int pmx_fs_remove_file(const char *path);

/* Join two path pieces with '/'. Returns a malloc'd string. */
char *pmx_fs_join(const char *a, const char *b);

/* Wall-clock seconds from an arbitrary origin, for timing. */
double pmx_fs_seconds(void);

#ifdef _WIN32
/* Converts the wide argv to UTF-8 and switches the console to UTF-8 output. */
char **pmx_fs_utf8_argv(int argc, wchar_t **wargv);
#define PMX_DEFINE_UTF8_MAIN(fn)                                   \
    int wmain(int argc, wchar_t **wargv) {                         \
        char **argv_utf8 = pmx_fs_utf8_argv(argc, wargv);          \
        return argv_utf8 ? fn(argc, argv_utf8) : 1;                \
    }
#else
#define PMX_DEFINE_UTF8_MAIN(fn)                                   \
    int main(int argc, char **argv) { return fn(argc, argv); }
#endif

#ifdef __cplusplus
}
#endif

#endif /* PMX_FS_H */
