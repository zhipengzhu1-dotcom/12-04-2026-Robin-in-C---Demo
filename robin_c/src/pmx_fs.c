/* pmx_fs.c - file access with UTF-8 paths. Windows: wide-character APIs (_wfopen,
   CreateDirectoryW, FindFirstFileW). Elsewhere: fopen and POSIX directory calls (untested). */
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <dirent.h>
#include <errno.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <time.h>
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pmx_fs.h"
#include "pmx_internal.h"

static char *dup_str(const char *s) {
    size_t n = strlen(s) + 1;
    char *p = (char *)malloc(n);
    if (p) memcpy(p, s, n);
    return p;
}

char *pmx_fs_join(const char *a, const char *b) {
    size_t na = strlen(a), nb = strlen(b);
    int sep = na > 0 && a[na - 1] != '/' && a[na - 1] != '\\';
    char *p = (char *)malloc(na + nb + 2);
    if (!p) return NULL;
    memcpy(p, a, na);
    if (sep) p[na++] = '/';
    memcpy(p + na, b, nb + 1);
    return p;
}

/* ---------------------------------------------------------------- platform primitives */

#ifdef _WIN32

static wchar_t *to_wide(const char *s) {
    int n = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, s, -1, NULL, 0);
    wchar_t *w;
    if (n <= 0) return NULL;
    w = (wchar_t *)malloc((size_t)n * sizeof(wchar_t));
    if (!w) return NULL;
    if (MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, s, -1, w, n) != n) {
        free(w);
        return NULL;
    }
    return w;
}

static char *to_utf8(const wchar_t *w) {
    int n = WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, w, -1, NULL, 0, NULL, NULL);
    char *s;
    if (n <= 0) return NULL;
    s = (char *)malloc((size_t)n);
    if (!s) return NULL;
    if (WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, w, -1, s, n, NULL, NULL) != n) {
        free(s);
        return NULL;
    }
    return s;
}

static FILE *open_file(const char *path, const wchar_t *mode) {
    wchar_t *w = to_wide(path);
    FILE *f;
    if (!w) return NULL;
    f = _wfopen(w, mode);
    free(w);
    return f;
}
#define MODE_READ L"rb"
#define MODE_WRITE L"wb"

static int is_dir(const char *path) {
    wchar_t *w = to_wide(path);
    DWORD a;
    if (!w) return 0;
    a = GetFileAttributesW(w);
    free(w);
    return a != INVALID_FILE_ATTRIBUTES && (a & FILE_ATTRIBUTE_DIRECTORY);
}

static int make_one_dir(const char *path) {
    wchar_t *w = to_wide(path);
    BOOL ok;
    if (!w) return -1;
    ok = CreateDirectoryW(w, NULL);
    free(w);
    if (ok || GetLastError() == ERROR_ALREADY_EXISTS) return is_dir(path) ? 0 : -1;
    return -1;
}

int pmx_fs_remove_file(const char *path) {
    wchar_t *w = to_wide(path);
    int rc;
    if (!w) return -1;
    rc = _wremove(w);
    free(w);
    return rc;
}

double pmx_fs_seconds(void) {
    LARGE_INTEGER f, c;
    QueryPerformanceFrequency(&f);
    QueryPerformanceCounter(&c);
    return (double)c.QuadPart / (double)f.QuadPart;
}

static UINT g_saved_console_cp;

static void restore_console_cp(void) {
    SetConsoleOutputCP(g_saved_console_cp);
}

char **pmx_fs_utf8_argv(int argc, wchar_t **wargv) {
    char **argv = (char **)calloc((size_t)argc + 1, sizeof(char *));
    int i;
    if (!argv) return NULL;
    for (i = 0; i < argc; i++) {
        argv[i] = to_utf8(wargv[i]);
        if (!argv[i]) {
            fprintf(stderr, "error: argument %d is not valid Unicode\n", i);
            return NULL;
        }
    }
    /* print UTF-8 names correctly in a console, and give the console its code page back */
    g_saved_console_cp = GetConsoleOutputCP();
    if (g_saved_console_cp != 0 && g_saved_console_cp != CP_UTF8 && SetConsoleOutputCP(CP_UTF8))
        atexit(restore_console_cp);
    return argv;
}

#else /* POSIX */

static FILE *open_file(const char *path, const char *mode) {
    return fopen(path, mode);
}
#define MODE_READ "rb"
#define MODE_WRITE "wb"

static int is_dir(const char *path) {
    struct stat st;
    return stat(path, &st) == 0 && S_ISDIR(st.st_mode);
}

static int make_one_dir(const char *path) {
    if (mkdir(path, 0777) == 0) return 0;
    return (errno == EEXIST && is_dir(path)) ? 0 : -1;
}

int pmx_fs_remove_file(const char *path) {
    return remove(path);
}

double pmx_fs_seconds(void) {
    struct timespec ts;
    timespec_get(&ts, TIME_UTC);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

#endif

/* ---------------------------------------------------------------- files */

int pmx_fs_read_file(const char *path, unsigned char **out_data, size_t *out_size, PmxError *err) {
    FILE *f = open_file(path, MODE_READ);
    unsigned char *data = NULL;
    size_t size = 0, cap = 0;
    *out_data = NULL;
    *out_size = 0;
    if (!f) {
        pmx_set_error(err, "cannot open \"%s\" for reading", path);
        return -1;
    }
    for (;;) {
        size_t got;
        if (cap - size < 65536) {
            size_t ncap = cap ? cap * 2 : 1 << 20;
            unsigned char *nd = (unsigned char *)realloc(data, ncap);
            if (!nd) {
                free(data);
                fclose(f);
                pmx_set_error(err, "out of memory reading \"%s\"", path);
                return -1;
            }
            data = nd;
            cap = ncap;
        }
        got = fread(data + size, 1, cap - size, f);
        size += got;
        if (got == 0) break;
    }
    if (ferror(f)) {
        free(data);
        fclose(f);
        pmx_set_error(err, "read error on \"%s\"", path);
        return -1;
    }
    fclose(f);
    *out_data = data;
    *out_size = size;
    return 0;
}

int pmx_fs_write_file(const char *path, const void *data, size_t size, PmxError *err) {
    FILE *f = open_file(path, MODE_WRITE);
    size_t put;
    if (!f) {
        pmx_set_error(err, "cannot open \"%s\" for writing", path);
        return -1;
    }
    put = size ? fwrite(data, 1, size, f) : 0;
    if (fclose(f) != 0 || put != size) {
        pmx_set_error(err, "write error on \"%s\"", path);
        return -1;
    }
    return 0;
}

int pmx_fs_make_dirs(const char *path, PmxError *err) {
    char *p = dup_str(path);
    size_t i, n;
    if (!p) {
        pmx_set_error(err, "out of memory");
        return -1;
    }
    n = strlen(p);
    for (i = 1; i <= n; i++) {
        if (i == n || p[i] == '/' || p[i] == '\\') {
            char c = p[i];
            p[i] = '\0';
            /* skip a drive prefix like "C:"; create only what is missing */
            if (!(i == 2 && p[1] == ':') && !is_dir(p) && make_one_dir(p) != 0) {
                pmx_set_error(err, "cannot create directory \"%s\"", p);
                free(p);
                return -1;
            }
            p[i] = c;
        }
    }
    free(p);
    return 0;
}

int pmx_fs_make_parent_dirs(const char *file_path, PmxError *err) {
    char *p = dup_str(file_path);
    char *slash = NULL, *q;
    int rc = 0;
    if (!p) {
        pmx_set_error(err, "out of memory");
        return -1;
    }
    for (q = p; *q; q++)
        if (*q == '/' || *q == '\\') slash = q;
    if (slash && slash != p) {
        *slash = '\0';
        rc = pmx_fs_make_dirs(p, err);
    }
    free(p);
    return rc;
}

/* ---------------------------------------------------------------- directory listing */

typedef struct StrList {
    char **items;
    int count;
    int cap;
} StrList;

static int list_push(StrList *l, char *s) {
    if (l->count == l->cap) {
        int ncap = l->cap ? l->cap * 2 : 32;
        char **ni = (char **)realloc(l->items, (size_t)ncap * sizeof(char *));
        if (!ni) return -1;
        l->items = ni;
        l->cap = ncap;
    }
    l->items[l->count++] = s;
    return 0;
}

static int list_dir(const char *root, const char *rel, StrList *out, PmxError *err) {
    char *dir = rel[0] ? pmx_fs_join(root, rel) : dup_str(root);
    int rc = 0;
    if (!dir) {
        pmx_set_error(err, "out of memory");
        return -1;
    }
#ifdef _WIN32
    {
        char *pattern = pmx_fs_join(dir, "*");
        wchar_t *wpat = pattern ? to_wide(pattern) : NULL;
        WIN32_FIND_DATAW fd;
        HANDLE h = wpat ? FindFirstFileW(wpat, &fd) : INVALID_HANDLE_VALUE;
        free(pattern);
        free(wpat);
        if (h == INVALID_HANDLE_VALUE) {
            pmx_set_error(err, "cannot list directory \"%s\"", dir);
            free(dir);
            return -1;
        }
        do {
            char *name, *child;
            if (wcscmp(fd.cFileName, L".") == 0 || wcscmp(fd.cFileName, L"..") == 0) continue;
            name = to_utf8(fd.cFileName);
            child = name ? (rel[0] ? pmx_fs_join(rel, name) : dup_str(name)) : NULL;
            free(name);
            if (!child) {
                pmx_set_error(err, "cannot convert a file name in \"%s\" to UTF-8", dir);
                rc = -1;
                break;
            }
            if (fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) {
                rc = list_dir(root, child, out, err);
                free(child);
                if (rc != 0) break;
            } else if (list_push(out, child) != 0) {
                free(child);
                pmx_set_error(err, "out of memory");
                rc = -1;
                break;
            }
        } while (FindNextFileW(h, &fd));
        FindClose(h);
    }
#else
    {
        DIR *d = opendir(dir);
        struct dirent *e;
        if (!d) {
            pmx_set_error(err, "cannot list directory \"%s\"", dir);
            free(dir);
            return -1;
        }
        while ((e = readdir(d)) != NULL) {
            char *child, *full;
            if (strcmp(e->d_name, ".") == 0 || strcmp(e->d_name, "..") == 0) continue;
            child = rel[0] ? pmx_fs_join(rel, e->d_name) : dup_str(e->d_name);
            full = child ? pmx_fs_join(root, child) : NULL;
            if (!full) {
                free(child);
                pmx_set_error(err, "out of memory");
                rc = -1;
                break;
            }
            if (is_dir(full)) {
                rc = list_dir(root, child, out, err);
                free(child);
            } else if (list_push(out, child) != 0) {
                free(child);
                pmx_set_error(err, "out of memory");
                rc = -1;
            }
            free(full);
            if (rc != 0) break;
        }
        closedir(d);
    }
#endif
    free(dir);
    return rc;
}

static int cmp_str(const void *a, const void *b) {
    return strcmp(*(const char *const *)a, *(const char *const *)b);
}

int pmx_fs_list_files(const char *dir, char ***out_paths, int *out_count, PmxError *err) {
    StrList l = {0};
    *out_paths = NULL;
    *out_count = 0;
    if (list_dir(dir, "", &l, err) != 0) {
        pmx_fs_free_list(l.items, l.count);
        return -1;
    }
    if (l.count > 1) qsort(l.items, (size_t)l.count, sizeof(char *), cmp_str);
    *out_paths = l.items;
    *out_count = l.count;
    return 0;
}

void pmx_fs_free_list(char **paths, int count) {
    int i;
    for (i = 0; i < count; i++) free(paths[i]);
    free(paths);
}
