/*
 * rv_window.h - a Win32 window with an OpenGL 3.3 core context created through WGL.
 *
 * The same window serves both modes: shown for interactive use, or never shown for offscreen
 * capture (the renderer draws into its own framebuffer objects either way; a hidden window just
 * supplies the device context the GL context needs).
 *
 * The header needs no Windows headers, so app code stays free of them.
 */
#ifndef RV_WINDOW_H
#define RV_WINDOW_H

#include "pmx.h" /* PmxError */

#ifdef __cplusplus
extern "C" {
#endif

enum { RV_MOUSE_LEFT = 1, RV_MOUSE_RIGHT = 2, RV_MOUSE_MIDDLE = 4 };

typedef struct RvWindow {
    void *hwnd;
    void *hdc;
    void *glrc;
    int width, height;        /* client area in pixels */
    int should_close;
    /* input, updated by rv_window_poll */
    int mouse_x, mouse_y;     /* client coordinates, y down */
    unsigned buttons;         /* RV_MOUSE_* held */
    float wheel;              /* notches turned since the last poll (+ away from the user) */
    unsigned char key_down[256];
    unsigned char key_pressed[256]; /* went down since the last poll; virtual-key codes */
    char gl_version[160];
    char gl_renderer[160];
} RvWindow;

/* Create the window and a current OpenGL 3.3 core context, and load the GL functions. */
int rv_window_create(RvWindow *w, const char *title, int width, int height, int visible, PmxError *err);
void rv_window_destroy(RvWindow *w);
void rv_window_poll(RvWindow *w);
void rv_window_swap(RvWindow *w);
/* 1 = wait for vertical blank, 0 = do not. Returns 0 if the driver could not set it. */
int rv_window_set_vsync(RvWindow *w, int interval);

/* Change the title bar's text (UTF-8). */
void rv_window_set_title(RvWindow *w, const char *title);
/* The largest 4:3 window client size that fits the primary monitor's work area with a margin. */
void rv_window_fit_size(int *width, int *height);
/* A message box with an OK button, UTF-8 text, owned by the window if w is not NULL. */
void rv_window_message(RvWindow *w, const char *title, const char *text, int is_error);
/* 1 if stdout and stderr reach someone: the program has a console, its output is redirected, or
   it attaches to the console of the program that started it (a GUI-subsystem build, such as the
   packaged Robin.exe, run from a terminal). 0 for a GUI-subsystem build started from Explorer,
   whose messages must go to message boxes. */
int rv_window_attach_console(void);

#ifdef __cplusplus
}
#endif

#endif /* RV_WINDOW_H */
