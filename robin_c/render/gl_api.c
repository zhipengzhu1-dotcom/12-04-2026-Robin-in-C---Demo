/* gl_api.c - resolve the OpenGL entry points declared in gl_api.h. */
#include <stdio.h>
#include <string.h>
#include "gl_api.h"

#define RVGL_DEFINE(ret, name, params) PFN_rvgl_##name rvgl_##name;
RVGL_FUNCTIONS(RVGL_DEFINE)
#undef RVGL_DEFINE

/* wglGetProcAddress returns NULL, or on some drivers 1, 2, 3 or -1, for functions it does not
   provide; OpenGL 1.1 functions come from opengl32.dll's export table instead. */
static PROC get_proc(HMODULE opengl32, const char *name) {
    PROC p = wglGetProcAddress(name);
    intptr_t v = (intptr_t)p;
    if (v == 0 || v == 1 || v == 2 || v == 3 || v == -1) p = opengl32 ? GetProcAddress(opengl32, name) : NULL;
    return p;
}

int rvgl_load(PmxError *err) {
    HMODULE opengl32 = GetModuleHandleA("opengl32.dll");
    char missing[400];
    size_t used = 0;
    int count = 0;
    missing[0] = '\0';
#define RVGL_LOAD(ret, name, params)                                                                         \
    {                                                                                                        \
        PROC p = get_proc(opengl32, "gl" #name);                                                             \
        memcpy(&rvgl_##name, &p, sizeof p);                                                                  \
        if (!p) {                                                                                            \
            count++;                                                                                         \
            if (used + 40 < sizeof missing) used += (size_t)snprintf(missing + used, sizeof missing - used, " gl%s", #name); \
        }                                                                                                    \
    }
    RVGL_FUNCTIONS(RVGL_LOAD)
#undef RVGL_LOAD
    if (count) {
        snprintf(err->message, sizeof err->message, "OpenGL driver lacks %d required functions:%s", count, missing);
        return -1;
    }
    return 0;
}

int rvgl_has_extension(const char *name) {
    GLint n = 0, i;
    glGetIntegerv(GL_NUM_EXTENSIONS, &n);
    for (i = 0; i < n; i++) {
        const char *e = (const char *)glGetStringi(GL_EXTENSIONS, (GLuint)i);
        if (e && strcmp(e, name) == 0) return 1;
    }
    return 0;
}
