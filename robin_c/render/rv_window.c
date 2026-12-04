/* rv_window.c - Win32 window, WGL context creation (3.3 core) and input. */
#include <stdio.h>
#include <string.h>
#include "gl_api.h"
#include "rv_window.h"

#define RV_WINDOW_CLASS L"RobinViewWindow"
#define RV_ICON_ID 1 /* the icon resource of the packaged Robin.exe (package/Robin.rc) */

/* Laptops with two GPUs: ask for the discrete one. NVIDIA Optimus and AMD PowerXpress read
   these exports from the program that creates the OpenGL context. */
__declspec(dllexport) DWORD NvOptimusEnablement = 1;
__declspec(dllexport) int AmdPowerXpressRequestHighPerformance = 1;

static LRESULT CALLBACK window_proc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    RvWindow *w = (RvWindow *)GetWindowLongPtrW(hwnd, GWLP_USERDATA);
    if (w) {
        switch (msg) {
        case WM_CLOSE:
            w->should_close = 1;
            return 0;
        case WM_SIZE:
            w->width = LOWORD(lp);
            w->height = HIWORD(lp);
            return 0;
        case WM_MOUSEMOVE:
            w->mouse_x = (short)LOWORD(lp);
            w->mouse_y = (short)HIWORD(lp);
            return 0;
        case WM_LBUTTONDOWN:
        case WM_RBUTTONDOWN:
        case WM_MBUTTONDOWN:
            w->buttons |= msg == WM_LBUTTONDOWN ? RV_MOUSE_LEFT : msg == WM_RBUTTONDOWN ? RV_MOUSE_RIGHT : RV_MOUSE_MIDDLE;
            w->mouse_x = (short)LOWORD(lp);
            w->mouse_y = (short)HIWORD(lp);
            SetCapture(hwnd);
            return 0;
        case WM_LBUTTONUP:
        case WM_RBUTTONUP:
        case WM_MBUTTONUP:
            w->buttons &= ~(unsigned)(msg == WM_LBUTTONUP ? RV_MOUSE_LEFT : msg == WM_RBUTTONUP ? RV_MOUSE_RIGHT : RV_MOUSE_MIDDLE);
            if (!w->buttons) ReleaseCapture();
            return 0;
        case WM_MOUSEWHEEL:
            w->wheel += (float)GET_WHEEL_DELTA_WPARAM(wp) / (float)WHEEL_DELTA;
            return 0;
        case WM_KEYDOWN:
        case WM_SYSKEYDOWN:
            if (wp < 256) {
                if (!w->key_down[wp]) w->key_pressed[wp] = 1;
                w->key_down[wp] = 1;
            }
            if (msg == WM_KEYDOWN) return 0;
            break;
        case WM_KEYUP:
        case WM_SYSKEYUP:
            if (wp < 256) w->key_down[wp] = 0;
            if (msg == WM_KEYUP) return 0;
            break;
        case WM_KILLFOCUS:
            memset(w->key_down, 0, sizeof w->key_down);
            w->buttons = 0;
            return 0;
        default:
            break;
        }
    }
    return DefWindowProcW(hwnd, msg, wp, lp);
}

static void set_win32_error(PmxError *err, const char *what) {
    snprintf(err->message, sizeof err->message, "%s failed (Win32 error %lu)", what, (unsigned long)GetLastError());
}

int rv_window_create(RvWindow *w, const char *title, int width, int height, int visible, PmxError *err) {
    HINSTANCE inst = GetModuleHandleW(NULL);
    WNDCLASSEXW wc;
    RECT rc;
    DWORD style = WS_OVERLAPPEDWINDOW;
    PIXELFORMATDESCRIPTOR pfd;
    HGLRC legacy;
    int format, i;
    wchar_t wtitle[256];
    PFN_rv_wglCreateContextAttribsARB create_context;
    const int attribs[] = {WGL_CONTEXT_MAJOR_VERSION_ARB,
                           3,
                           WGL_CONTEXT_MINOR_VERSION_ARB,
                           3,
                           WGL_CONTEXT_PROFILE_MASK_ARB,
                           WGL_CONTEXT_CORE_PROFILE_BIT_ARB,
                           WGL_CONTEXT_FLAGS_ARB,
                           WGL_CONTEXT_FORWARD_COMPATIBLE_BIT_ARB,
                           0};
    memset(w, 0, sizeof *w);
    SetProcessDPIAware(); /* client sizes in physical pixels */

    memset(&wc, 0, sizeof wc);
    wc.cbSize = sizeof wc;
    wc.style = CS_OWNDC | CS_HREDRAW | CS_VREDRAW;
    wc.lpfnWndProc = window_proc;
    wc.hInstance = inst;
    wc.hCursor = LoadCursorW(NULL, (LPCWSTR)IDC_ARROW);
    /* NULL (the default icon) in a build without the icon resource */
    wc.hIcon = LoadIconW(inst, MAKEINTRESOURCEW(RV_ICON_ID));
    wc.hIconSm = (HICON)LoadImageW(inst, MAKEINTRESOURCEW(RV_ICON_ID), IMAGE_ICON, GetSystemMetrics(SM_CXSMICON),
                                   GetSystemMetrics(SM_CYSMICON), 0);
    wc.lpszClassName = RV_WINDOW_CLASS;
    if (!RegisterClassExW(&wc) && GetLastError() != ERROR_CLASS_ALREADY_EXISTS) {
        set_win32_error(err, "RegisterClassExW");
        return -1;
    }
    rc.left = 0;
    rc.top = 0;
    rc.right = width;
    rc.bottom = height;
    AdjustWindowRect(&rc, style, FALSE);
    if (!MultiByteToWideChar(CP_UTF8, 0, title, -1, wtitle, (int)(sizeof wtitle / sizeof wtitle[0])))
        wcscpy(wtitle, L"robin_view");
    w->hwnd = CreateWindowExW(0, RV_WINDOW_CLASS, wtitle, style, CW_USEDEFAULT, CW_USEDEFAULT, rc.right - rc.left,
                              rc.bottom - rc.top, NULL, NULL, inst, NULL);
    if (!w->hwnd) {
        set_win32_error(err, "CreateWindowExW");
        return -1;
    }
    SetWindowLongPtrW((HWND)w->hwnd, GWLP_USERDATA, (LONG_PTR)w);
    w->width = width;
    w->height = height;
    w->hdc = GetDC((HWND)w->hwnd);

    /* The default framebuffer only receives finished frames (the renderer draws into its own
       framebuffer objects), so a plain RGBA8 double-buffered format is enough. */
    memset(&pfd, 0, sizeof pfd);
    pfd.nSize = sizeof pfd;
    pfd.nVersion = 1;
    pfd.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
    pfd.iPixelType = PFD_TYPE_RGBA;
    pfd.cColorBits = 32;
    pfd.cAlphaBits = 8;
    pfd.cDepthBits = 24;
    pfd.cStencilBits = 8;
    pfd.iLayerType = PFD_MAIN_PLANE;
    format = ChoosePixelFormat((HDC)w->hdc, &pfd);
    if (!format || !SetPixelFormat((HDC)w->hdc, format, &pfd)) {
        set_win32_error(err, "choosing an OpenGL pixel format");
        rv_window_destroy(w);
        return -1;
    }
    /* wglCreateContextAttribsARB can only be fetched with some context current: make a legacy one
       on the same device context, use it to create the core context, then drop it. */
    legacy = wglCreateContext((HDC)w->hdc);
    if (!legacy || !wglMakeCurrent((HDC)w->hdc, legacy)) {
        set_win32_error(err, "creating the bootstrap OpenGL context");
        if (legacy) wglDeleteContext(legacy);
        rv_window_destroy(w);
        return -1;
    }
    {
        PROC p = wglGetProcAddress("wglCreateContextAttribsARB");
        memcpy(&create_context, &p, sizeof p);
    }
    if (!create_context) {
        snprintf(err->message, sizeof err->message, "the OpenGL driver lacks WGL_ARB_create_context");
        wglMakeCurrent(NULL, NULL);
        wglDeleteContext(legacy);
        rv_window_destroy(w);
        return -1;
    }
    w->glrc = create_context((HDC)w->hdc, NULL, attribs);
    wglMakeCurrent(NULL, NULL);
    wglDeleteContext(legacy);
    if (!w->glrc) {
        set_win32_error(err, "creating an OpenGL 3.3 core context");
        rv_window_destroy(w);
        return -1;
    }
    if (!wglMakeCurrent((HDC)w->hdc, (HGLRC)w->glrc)) {
        set_win32_error(err, "wglMakeCurrent");
        rv_window_destroy(w);
        return -1;
    }
    if (rvgl_load(err) != 0) {
        rv_window_destroy(w);
        return -1;
    }
    {
        GLint major = 0, minor = 0;
        const char *v = (const char *)glGetString(GL_VERSION), *r = (const char *)glGetString(GL_RENDERER);
        glGetIntegerv(GL_MAJOR_VERSION, &major);
        glGetIntegerv(GL_MINOR_VERSION, &minor);
        snprintf(w->gl_version, sizeof w->gl_version, "%s", v ? v : "?");
        snprintf(w->gl_renderer, sizeof w->gl_renderer, "%s", r ? r : "?");
        if (major < 3 || (major == 3 && minor < 3)) {
            snprintf(err->message, sizeof err->message, "OpenGL %d.%d context; 3.3 is required", (int)major, (int)minor);
            rv_window_destroy(w);
            return -1;
        }
    }
    for (i = 0; i < 256; i++) w->key_down[i] = w->key_pressed[i] = 0;
    if (visible) {
        ShowWindow((HWND)w->hwnd, SW_SHOWNORMAL);
        UpdateWindow((HWND)w->hwnd);
        {
            RECT c;
            GetClientRect((HWND)w->hwnd, &c);
            w->width = c.right - c.left;
            w->height = c.bottom - c.top;
        }
    }
    return 0;
}

void rv_window_destroy(RvWindow *w) {
    if (w->glrc) {
        wglMakeCurrent(NULL, NULL);
        wglDeleteContext((HGLRC)w->glrc);
    }
    if (w->hdc && w->hwnd) ReleaseDC((HWND)w->hwnd, (HDC)w->hdc);
    if (w->hwnd) {
        SetWindowLongPtrW((HWND)w->hwnd, GWLP_USERDATA, 0);
        DestroyWindow((HWND)w->hwnd);
    }
    w->glrc = NULL;
    w->hdc = NULL;
    w->hwnd = NULL;
}

void rv_window_poll(RvWindow *w) {
    MSG msg;
    memset(w->key_pressed, 0, sizeof w->key_pressed);
    w->wheel = 0.0f;
    while (PeekMessageW(&msg, NULL, 0, 0, PM_REMOVE)) {
        if (msg.message == WM_QUIT) w->should_close = 1;
        TranslateMessage(&msg);
        DispatchMessageW(&msg);
    }
}

void rv_window_swap(RvWindow *w) {
    SwapBuffers((HDC)w->hdc);
}

void rv_window_set_title(RvWindow *w, const char *title) {
    wchar_t wtitle[256];
    if (w->hwnd && MultiByteToWideChar(CP_UTF8, 0, title, -1, wtitle, (int)(sizeof wtitle / sizeof wtitle[0])))
        SetWindowTextW((HWND)w->hwnd, wtitle);
}

void rv_window_fit_size(int *width, int *height) {
    RECT area;
    int w, h;
    SetProcessDPIAware(); /* the work area in physical pixels, as rv_window_create sizes the window */
    if (!SystemParametersInfoW(SPI_GETWORKAREA, 0, &area, 0)) return;
    /* leave room for the title bar and borders */
    h = (area.bottom - area.top) * 8 / 10;
    w = h * 4 / 3;
    if (w > (area.right - area.left) * 9 / 10) {
        w = (area.right - area.left) * 9 / 10;
        h = w * 3 / 4;
    }
    if (w >= 320 && h >= 240) {
        *width = w;
        *height = h;
    }
}

void rv_window_message(RvWindow *w, const char *title, const char *text, int is_error) {
    static wchar_t wtitle[128], wtext[4096];
    if (!MultiByteToWideChar(CP_UTF8, 0, title, -1, wtitle, (int)(sizeof wtitle / sizeof wtitle[0])))
        wcscpy(wtitle, L"Robin");
    if (!MultiByteToWideChar(CP_UTF8, 0, text, -1, wtext, (int)(sizeof wtext / sizeof wtext[0])))
        wcscpy(wtext, L"(the message is too long to show)");
    MessageBoxW(w ? (HWND)w->hwnd : NULL, wtext, wtitle, MB_OK | (is_error ? MB_ICONERROR : MB_ICONINFORMATION));
}

int rv_window_attach_console(void) {
    HANDLE e = GetStdHandle(STD_ERROR_HANDLE);
    if (GetConsoleWindow()) return 1;
    if (e && e != INVALID_HANDLE_VALUE && GetFileType(e) != FILE_TYPE_UNKNOWN) return 1;
    if (!AttachConsole(ATTACH_PARENT_PROCESS)) return 0;
    if (!freopen("CONOUT$", "w", stdout) || !freopen("CONOUT$", "w", stderr)) return 0;
    return 1;
}

int rv_window_set_vsync(RvWindow *w, int interval) {
    PFN_rv_wglSwapIntervalEXT swap_interval;
    PROC p = wglGetProcAddress("wglSwapIntervalEXT");
    (void)w;
    memcpy(&swap_interval, &p, sizeof p);
    return swap_interval ? (int)swap_interval(interval) : 0;
}
