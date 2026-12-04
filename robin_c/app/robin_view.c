/*
 * robin_view - draws the compiled-in Robin body (and, with --models, the wings and microphone)
 * with OpenGL in MMD's style, interactively or as an offscreen capture to PNGs.
 *
 *   robin_view [options]                       open a window (orbit, pan, zoom; Esc closes)
 *   robin_view --capture FILE.png [options]    render offscreen, write a PNG, exit 0
 *   robin_view --capture-seq DIR --seconds T [--fps F] [options]
 *                                              render frames 0..T*F offscreen to DIR\frame_NNNNN.png
 *
 * Run with --help for the options. The main loop runs the fixed-timestep simulation
 * (rv_sim_advance: with physics, each 1/120 s step poses the skeleton at the step's time and steps
 * the body's rigid bodies), then rebuilds this frame's vertex arrays on the CPU (rv_sim_write_poses:
 * the driver, skeletons with the simulated bodies written back, morphs, skinning) and streams them
 * to the GPU (rv_renderer_upload_poses) before drawing; captures do the same per picture. --pose
 * FILE poses the scene from a pose file (robin_oracle\POSE_FORMAT.md) the way rv_posedump does;
 * --motion FILE plays a motion file (robin_oracle\MOTION_FORMAT.md); --demo the built-in test
 * motion; --alive Robin alive (rv_alive.h): a cute idol idle with actions, generated at run time, the
 * default for the interactive window when nothing else poses her. Physics is on unless --no-physics,
 * which gives the behaviour from before physics existed.
 *
 * By default the scene is the body alone: the wings and microphone are not posed, skinned,
 * uploaded, drawn or shadowed. --models body,wings,microphone (or "all") brings them back.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pmx_fs.h"
#include "robin_data.h"
#include "rv_alive.h"
#include "rv_camera.h"
#include "rv_demo.h"
#include "rv_image.h"
#include "rv_motion.h"
#include "rv_physrig.h"
#include "rv_rigmod.h"
#include "rv_posefile.h"
#include "rv_renderer.h"
#include "rv_scene.h"
#include "rv_sim.h"
#include "rv_window.h"

typedef struct Options {
    const char *capture;
    int width, height, size_given;
    const char *preset;
    int have_eye, have_target;
    float eye[3], target[3], fov;
    int frames;
    int msaa;
    int ssaa;
    int ssaa_given;        /* --ssaa given: the window keeps it */
    double gpu_budget;     /* --gpu-budget MS; -1: the default */
    const char *hide[16];
    int hide_count;
    int vsync; /* -1 = default */
    RvDrawOptions draw;
    const char *pose;      /* --pose FILE */
    int demo;              /* --demo: the built-in test motion */
    double time;           /* --time T: simulated seconds at the start (capture: the moment shown) */
    int time_given;
    const char *attach[8]; /* --attach CHILD:BONE=PARENT:BONE */
    int attach_count;
    const char *models;    /* --models LIST (default "body") */
    int no_physics;        /* --no-physics */
    int authored_rig;      /* --authored-rig */
    int keep_out;          /* --keep-out 0|1 (-1: the default) */
    const char *motion;    /* --motion FILE */
    const char *capture_seq; /* --capture-seq DIR */
    double seconds, fps;   /* --seconds T, --fps F (default 30) */
    int seconds_given;
    int alive;             /* --alive (window default when nothing else poses her); --no-alive */
    int no_alive;
    unsigned long long seed; /* --seed N */
    int have_look;         /* --look X,Y,Z */
    double look[3];
    const char *acts[64];  /* --act NAME@SECONDS */
    int act_count;
    int director;          /* --director 0|1; -1: on unless --act is given */
    const char *hold_hands; /* --hold-hands LEFT[,RIGHT] */
} Options;

/* The window's title and its F1 help, in English and Chinese: UTF-8 with the non-ASCII bytes
   escaped, so that the source stays ASCII. */
static const char window_title[] =
    "Robin \347\237\245\346\233\264\351\270\237  \302\267  F1: controls / \346\223\215\344\275\234\350\257\264\346\230\216";
static const char help_text[] =
    "Mouse / \351\274\240\346\240\207\n"
    "    Left drag: turn the camera around her / \345\267\246\351\224\256\346\213\226\345\212\250\357\274\232\346\227\213\350\275\254\350\247\206\350\247\222\n"
    "    Right drag: move the camera / \345\217\263\351\224\256\346\213\226\345\212\250\357\274\232\345\271\263\347\247\273\n"
    "    Wheel: closer or farther / \346\273\232\350\275\256\357\274\232\346\213\211\350\277\221\343\200\201\346\213\211\350\277\234\n"
    "    She keeps her eyes on you. / \345\245\271\347\232\204\347\233\256\345\205\211\344\274\232\344\270\200\347\233\264\350\277\275\351\232\217\344\275\240\343\200\202\n"
    "\n"
    "Ask Robin / \350\256\251\347\237\245\346\233\264\351\270\237\342\200\246\342\200\246\n"
    "    Space: hop / \345\260\217\350\267\263        J: jump / \350\267\263\350\267\203\n"
    "    T: twirl / \350\275\254\345\234\210        Q: quick turn / \345\277\253\351\200\237\350\275\254\350\272\253\n"
    "    B: look back / \345\233\236\347\234\270        W: wave / \346\214\245\346\211\213\n"
    "    V: wink and peace sign / \347\234\250\347\234\274\346\257\224\350\200\266\n"
    "    C: hands to her cheeks / \346\215\247\350\204\270\n"
    "    U: arm up / \344\270\276\346\211\213        I: lean in / \345\207\221\350\277\221\n"
    "    X: a surprise / \351\232\217\346\234\272\345\212\250\344\275\234\n"
    "    D: she picks her own moves, on or off / \350\207\252\347\224\261\345\217\221\346\214\245\357\274\232\345\274\200 / \345\205\263\n"
    "\n"
    "View / \347\224\273\351\235\242\n"
    "    1 to 8: camera presets / \351\225\234\345\244\264\351\242\204\350\256\276\n"
    "    E: outlines / \346\217\217\350\276\271    G: floor / \345\234\260\351\235\242    H: shadow / \345\275\261\345\255\220\n"
    "    P: screenshot, saved by Robin.exe / \346\210\252\345\233\276\357\274\214\345\255\230\345\234\250\347\250\213\345\272\217\346\227\201\350\276\271\n"
    "    F1: this help / \346\234\254\350\257\264\346\230\216    Esc: quit / \351\200\200\345\207\272";

/* 0 when the packaged Robin.exe (a GUI-subsystem program) was started from Explorer: it has
   nowhere to print, so errors also go to a message box. */
static int have_console = 1;

static void report_error(const char *message) {
    fprintf(stderr, "robin_view: %s\n", message);
    if (!have_console) rv_window_message(NULL, "Robin", message, 1);
}

/* "LEFT,RIGHT" or "BOTH" hand-pose names -> rv_alive_hold_hands; 0, or -1 if a name is unknown */
static int hold_hands_spec(RvAlive *a, const char *spec) {
    char l[64], r[64];
    const char *comma = strchr(spec, ',');
    size_t n = comma ? (size_t)(comma - spec) : strlen(spec);
    int li, ri;
    if (n >= sizeof l || (comma && strlen(comma + 1) >= sizeof r)) return -1;
    memcpy(l, spec, n);
    l[n] = '\0';
    strcpy(r, comma ? comma + 1 : l);
    li = rv_alive_hand_pose_find(l);
    ri = rv_alive_hand_pose_find(r);
    if (li < 0 || ri < 0) return -1;
    rv_alive_hold_hands(a, li, ri);
    return 0;
}


static void usage(FILE *f) {
    fprintf(f,
            "usage: robin_view [options]                     interactive window\n"
            "       robin_view --capture FILE.png [options]  render offscreen, write a PNG, exit\n"
            "       robin_view --capture-seq DIR --seconds T [--fps F] (--alive | --motion FILE | --demo | --pose FILE) [options]\n"
            "                                                render frames 0..T*F offscreen to DIR\\frame_NNNNN.png\n"
            "\n"
            "options:\n"
            "  --models LIST       models in the scene, comma-separated: body (default), wings, microphone, or all;\n"
            "                      the body is always included\n"
            "  --no-physics        no rigid-body simulation: hair, skirt and other physics bones follow their parents\n"
            "                      rigidly (the behaviour from before physics existed)\n"
            "  --motion FILE       play a motion file (robin_oracle\\MOTION_FORMAT.md) from time 0\n"
            "  --seconds T         --capture-seq: length; frame i shows time i / F, i = 0..round(T F)\n"
            "  --fps F             --capture-seq: frames per second (default 30)\n"
            "  --size WxH          image size (capture default 900x1200) or window size (default: 4:3, fitted to\n"
            "                      the screen; 1200x900 with --frames)\n"
            "  --preset NAME       camera preset (default front): %s\n"
            "  --eye X,Y,Z         explicit camera position (MMD units; she is ~21 tall, faces -Z)\n"
            "  --target X,Y,Z      explicit look-at point (with --eye; default: the preset's target)\n"
            "  --fov DEG           vertical field of view (default 30, MMD's default)\n"
            "  --frames N          window: run N frames, print the average frame time, exit\n"
            "  --vsync 0|1         window: wait for vertical blank (default 1, but 0 with --frames)\n"
            "  --ssaa N            supersampling: draw N x N samples per pixel and average them (default 3, max 4)\n"
            "  --gpu-budget MS     window: while a frame takes the GPU longer than MS milliseconds, lower the\n"
            "                      supersampling (default 8; 0 never; off with --ssaa or --frames unless given)\n"
            "  --msaa N            multisampling (default 1; with 4 or more the pixels can vary run to run)\n"
            "  --hide MODEL:I,J    do not draw these materials (MODEL: body, wings, microphone); repeatable\n"
            "  --no-edges          no outlines\n"
            "  --edge-scale F      outline width multiplier (default 1)\n"
            "  --no-floor          no floor grid\n"
            "  --no-shadow         no ground shadow\n"
            "  --bg R,G,B          background colour, 0..1 each (default 0.80,0.82,0.85)\n"
            "  --pose FILE         pose the scene from a pose file (robin_oracle\\POSE_FORMAT.md): lines go to\n"
            "                      the body (or the first model with the name); the wings follow the body\n"
            "  --demo              the built-in test motion: hips sway and dip with the feet held by IK, head\n"
            "                      turns and nods, arms lowered, a blink every 3.2 s (on top of --pose, if any)\n"
            "  --alive             Robin alive: a cute idol idle (breathing, bounce, gaze at the camera, blinks,\n"
            "                      expressions) with actions (%s), all generated at run time;\n"
            "                      the default for the window when no --demo, --motion or --pose is given\n"
            "  --no-alive          the window shows the rest pose (as before --alive existed)\n"
            "  --seed N            --alive: the seed (default 1); the same seed and inputs give the same motion\n"
            "  --look X,Y,Z        --alive: the point she looks at (default: the camera; the window follows the camera)\n"
            "  --act NAME@T        --alive: perform action NAME at T seconds (repeatable); turns the director off\n"
            "  --director 0|1      --alive: the director picks actions every few seconds (default on, off with --act)\n"
            "  --hold-hands L[,R]  --alive: hold the hands in poses from the hand-pose table, to look at one\n"
            "  --authored-rig      --alive: the physics rig exactly as the model has it (default: the arms push\n"
            "                      hair and cloth aside and the ribbon hangs as cloth; see core/rv_rigmod.h)\n"
            "  --keep-out 0|1      --alive: keep her hands out of her body and her other hand (default 1)\n"
            "  --time T            simulated seconds at the start (capture: the moment shown; default 0); with\n"
            "                      physics a capture simulates from 0 to T, the window resets the bodies at T\n"
            "  --attach C:B=P:B    attach bone B of model C to bone B of model P, keeping their rest placement\n"
            "                      (e.g. microphone:BONE=body:BONE, with --models all); the microphone stands free\n"
            "\n"
            "window controls: left drag orbit, right or middle drag pan, wheel zoom, 1-8 presets,\n"
            "  E outlines, G floor, H ground shadow, P save a screenshot (robin_view_shot_N.png), F1 the controls\n"
            "  in a message box, Esc quit;\n"
            "  with --alive: Space hop, J jump, T twirl, Q quick turn, B look back, W wave, V peace sign, C hands to cheeks,\n"
            "  U arm up, I lean in, X an action the director picks, D director on/off\n",
            rv_camera_preset_list(), rv_alive_act_list());
}

static int parse_floats(const char *s, float *out, int n) {
    int i;
    char *end;
    for (i = 0; i < n; i++) {
        out[i] = strtof(s, &end);
        if (end == s) return -1;
        s = end;
        if (i + 1 < n) {
            if (*s != ',') return -1;
            s++;
        }
    }
    return *s == '\0' ? 0 : -1;
}

static int parse_args(int argc, char **argv, Options *o) {
    int i;
    memset(o, 0, sizeof *o);
    o->preset = "front";
    o->fov = 30.0f;
    o->msaa = 1;
    o->ssaa = 3;
    o->gpu_budget = -1.0;
    o->vsync = -1;
    o->models = "body";
    o->fps = 30.0;
    o->seed = 1;
    o->director = -1;
    o->keep_out = -1;
    rv_draw_options_default(&o->draw);
    for (i = 1; i < argc; i++) {
        const char *a = argv[i];
        const char *v = i + 1 < argc ? argv[i + 1] : NULL;
#define NEED_VALUE                                                                                           \
    if (!v) {                                                                                                \
        fprintf(stderr, "robin_view: %s needs a value\n", a);                                                \
        return -1;                                                                                           \
    }                                                                                                        \
    i++
        if (strcmp(a, "--help") == 0 || strcmp(a, "-h") == 0) {
            usage(stdout);
            exit(0);
        } else if (strcmp(a, "--capture") == 0) {
            NEED_VALUE;
            o->capture = v;
        } else if (strcmp(a, "--size") == 0) {
            NEED_VALUE;
            if (sscanf(v, "%dx%d", &o->width, &o->height) != 2 || o->width < 1 || o->height < 1) {
                fprintf(stderr, "robin_view: --size wants WxH, got \"%s\"\n", v);
                return -1;
            }
            o->size_given = 1;
        } else if (strcmp(a, "--preset") == 0) {
            NEED_VALUE;
            o->preset = v;
        } else if (strcmp(a, "--eye") == 0) {
            NEED_VALUE;
            if (parse_floats(v, o->eye, 3) != 0) {
                fprintf(stderr, "robin_view: --eye wants X,Y,Z, got \"%s\"\n", v);
                return -1;
            }
            o->have_eye = 1;
        } else if (strcmp(a, "--target") == 0) {
            NEED_VALUE;
            if (parse_floats(v, o->target, 3) != 0) {
                fprintf(stderr, "robin_view: --target wants X,Y,Z, got \"%s\"\n", v);
                return -1;
            }
            o->have_target = 1;
        } else if (strcmp(a, "--fov") == 0) {
            NEED_VALUE;
            o->fov = strtof(v, NULL);
            if (!(o->fov > 1.0f && o->fov < 170.0f)) {
                fprintf(stderr, "robin_view: --fov must be between 1 and 170 degrees\n");
                return -1;
            }
        } else if (strcmp(a, "--frames") == 0) {
            NEED_VALUE;
            o->frames = atoi(v);
            if (o->frames < 1) {
                fprintf(stderr, "robin_view: --frames wants a positive count\n");
                return -1;
            }
        } else if (strcmp(a, "--vsync") == 0) {
            NEED_VALUE;
            o->vsync = atoi(v) ? 1 : 0;
        } else if (strcmp(a, "--msaa") == 0) {
            NEED_VALUE;
            o->msaa = atoi(v);
        } else if (strcmp(a, "--ssaa") == 0) {
            NEED_VALUE;
            o->ssaa = atoi(v);
            o->ssaa_given = 1;
            if (o->ssaa < 1 || o->ssaa > RV_MAX_SSAA) {
                fprintf(stderr, "robin_view: --ssaa must be 1..%d\n", RV_MAX_SSAA);
                return -1;
            }
        } else if (strcmp(a, "--gpu-budget") == 0) {
            NEED_VALUE;
            o->gpu_budget = atof(v);
            if (o->gpu_budget < 0.0) {
                fprintf(stderr, "robin_view: --gpu-budget must be 0 or more\n");
                return -1;
            }
        } else if (strcmp(a, "--hide") == 0) {
            NEED_VALUE;
            if (o->hide_count >= (int)(sizeof o->hide / sizeof o->hide[0])) {
                fprintf(stderr, "robin_view: too many --hide options\n");
                return -1;
            }
            o->hide[o->hide_count++] = v;
        } else if (strcmp(a, "--no-edges") == 0) {
            o->draw.edges = 0;
        } else if (strcmp(a, "--edge-scale") == 0) {
            NEED_VALUE;
            o->draw.edge_scale = strtof(v, NULL);
        } else if (strcmp(a, "--no-floor") == 0) {
            o->draw.floor = 0;
        } else if (strcmp(a, "--no-shadow") == 0) {
            o->draw.ground_shadow = 0;
        } else if (strcmp(a, "--pose") == 0) {
            NEED_VALUE;
            o->pose = v;
        } else if (strcmp(a, "--demo") == 0) {
            o->demo = 1;
        } else if (strcmp(a, "--alive") == 0) {
            o->alive = 1;
        } else if (strcmp(a, "--no-alive") == 0) {
            o->no_alive = 1;
        } else if (strcmp(a, "--seed") == 0) {
            char *end;
            NEED_VALUE;
            o->seed = strtoull(v, &end, 10);
            if (end == v || *end != '\0') {
                fprintf(stderr, "robin_view: --seed wants a whole number, got \"%s\"\n", v);
                return -1;
            }
        } else if (strcmp(a, "--look") == 0) {
            float f[3];
            NEED_VALUE;
            if (parse_floats(v, f, 3) != 0) {
                fprintf(stderr, "robin_view: --look wants X,Y,Z, got \"%s\"\n", v);
                return -1;
            }
            o->look[0] = f[0], o->look[1] = f[1], o->look[2] = f[2];
            o->have_look = 1;
        } else if (strcmp(a, "--act") == 0) {
            NEED_VALUE;
            if (o->act_count >= (int)(sizeof o->acts / sizeof o->acts[0])) {
                fprintf(stderr, "robin_view: too many --act options\n");
                return -1;
            }
            o->acts[o->act_count++] = v;
        } else if (strcmp(a, "--director") == 0) {
            NEED_VALUE;
            o->director = atoi(v) ? 1 : 0;
        } else if (strcmp(a, "--hold-hands") == 0) {
            NEED_VALUE;
            o->hold_hands = v;
        } else if (strcmp(a, "--time") == 0) {
            char *end;
            NEED_VALUE;
            o->time = strtod(v, &end);
            if (end == v || *end != '\0' || !(o->time >= 0.0 && o->time < 1e6)) {
                fprintf(stderr, "robin_view: --time wants seconds >= 0, got \"%s\"\n", v);
                return -1;
            }
            o->time_given = 1;
        } else if (strcmp(a, "--models") == 0) {
            NEED_VALUE;
            o->models = v;
        } else if (strcmp(a, "--no-physics") == 0) {
            o->no_physics = 1;
        } else if (strcmp(a, "--authored-rig") == 0) {
            o->authored_rig = 1;
        } else if (strcmp(a, "--keep-out") == 0) {
            NEED_VALUE;
            o->keep_out = atoi(v) ? 1 : 0;
        } else if (strcmp(a, "--motion") == 0) {
            NEED_VALUE;
            o->motion = v;
        } else if (strcmp(a, "--capture-seq") == 0) {
            NEED_VALUE;
            o->capture_seq = v;
        } else if (strcmp(a, "--seconds") == 0) {
            char *end;
            NEED_VALUE;
            o->seconds = strtod(v, &end);
            if (end == v || *end != '\0' || !(o->seconds >= 0.0 && o->seconds <= 3600.0)) {
                fprintf(stderr, "robin_view: --seconds wants 0..3600, got \"%s\"\n", v);
                return -1;
            }
            o->seconds_given = 1;
        } else if (strcmp(a, "--fps") == 0) {
            char *end;
            NEED_VALUE;
            o->fps = strtod(v, &end);
            if (end == v || *end != '\0' || !(o->fps >= 1.0 && o->fps <= 240.0)) {
                fprintf(stderr, "robin_view: --fps wants 1..240, got \"%s\"\n", v);
                return -1;
            }
        } else if (strcmp(a, "--attach") == 0) {
            NEED_VALUE;
            if (o->attach_count >= (int)(sizeof o->attach / sizeof o->attach[0])) {
                fprintf(stderr, "robin_view: too many --attach options\n");
                return -1;
            }
            o->attach[o->attach_count++] = v;
        } else if (strcmp(a, "--bg") == 0) {
            NEED_VALUE;
            if (parse_floats(v, o->draw.background, 3) != 0) {
                fprintf(stderr, "robin_view: --bg wants R,G,B, got \"%s\"\n", v);
                return -1;
            }
        } else {
            fprintf(stderr, "robin_view: unknown option \"%s\" (see --help)\n", a);
            return -1;
        }
#undef NEED_VALUE
    }
    if (o->have_target && !o->have_eye) {
        fprintf(stderr, "robin_view: --target needs --eye\n");
        return -1;
    }
    if (o->demo && o->motion) {
        fprintf(stderr, "robin_view: --demo and --motion cannot be combined\n");
        return -1;
    }
    if (o->alive && (o->demo || o->motion || o->pose)) {
        fprintf(stderr, "robin_view: --alive cannot be combined with --demo, --motion or --pose\n");
        return -1;
    }
    if (!o->alive && !o->no_alive && !o->capture && !o->capture_seq && !o->demo && !o->motion && !o->pose) o->alive = 1;
    if (!o->alive && (o->have_look || o->act_count || o->director >= 0)) {
        fprintf(stderr, "robin_view: --look, --act and --director need --alive\n");
        return -1;
    }
    if (o->capture_seq) {
        if (o->capture) {
            fprintf(stderr, "robin_view: --capture and --capture-seq cannot be combined\n");
            return -1;
        }
        if (!o->seconds_given) {
            fprintf(stderr, "robin_view: --capture-seq needs --seconds\n");
            return -1;
        }
        if (!o->motion && !o->demo && !o->pose && !o->alive) {
            fprintf(stderr, "robin_view: --capture-seq needs --alive, --motion, --demo or --pose\n");
            return -1;
        }
        if (o->time_given) {
            fprintf(stderr, "robin_view: --capture-seq always starts at time 0 (no --time)\n");
            return -1;
        }
    } else if (o->seconds_given) {
        fprintf(stderr, "robin_view: --seconds needs --capture-seq\n");
        return -1;
    }
    if (!o->size_given) {
        o->width = o->capture || o->capture_seq ? 900 : 1200;
        o->height = o->capture || o->capture_seq ? 1200 : 900;
        /* the window fits the screen; a timed run (--frames) keeps the fixed size */
        if (!o->capture && !o->capture_seq && !o->frames) rv_window_fit_size(&o->width, &o->height);
    }
    return 0;
}

/* The camera the options ask for, framed for this aspect. */
static int make_camera(const Options *o, const RvScene *scene, const char *preset, float aspect, RvCamera *cam,
                       PmxError *err) {
    if (rv_camera_preset(scene, preset, aspect, cam, err) != 0) return -1;
    if (o->have_eye) {
        memcpy(cam->eye, o->eye, sizeof cam->eye);
        if (o->have_target) memcpy(cam->target, o->target, sizeof cam->target);
    }
    cam->fov_y_deg = o->fov;
    return 0;
}

/* --hide MODEL:I,J,... -> bits in draw->hidden. MODEL is a catalog symbol or it without "robin_". */
static int resolve_hidden(const Options *o, const RvScene *scene, RvDrawOptions *draw, PmxError *err) {
    int k;
    for (k = 0; k < o->hide_count; k++) {
        const char *spec = o->hide[k], *colon = strchr(spec, ':'), *p;
        char name[64];
        int model = -1, i;
        size_t n = colon ? (size_t)(colon - spec) : 0;
        if (!colon || n == 0 || n >= sizeof name - 8) {
            snprintf(err->message, sizeof err->message, "--hide wants MODEL:I,J,..., got \"%s\"", spec);
            return -1;
        }
        memcpy(name, spec, n);
        name[n] = '\0';
        for (i = 0; i < scene->model_count && model < 0; i++) {
            const char *sym = scene->models[i].symbol;
            if (strcmp(sym, name) == 0 || (strncmp(sym, "robin_", 6) == 0 && strcmp(sym + 6, name) == 0)) model = i;
        }
        if (model < 0) {
            snprintf(err->message, sizeof err->message, "--hide: no model \"%s\"", name);
            return -1;
        }
        for (p = colon + 1; *p;) {
            char *end;
            long idx = strtol(p, &end, 10);
            if (end == p || idx < 0 || idx >= scene->models[model].model->material_count || idx >= 64) {
                snprintf(err->message, sizeof err->message, "--hide: bad material index in \"%s\"", spec);
                return -1;
            }
            draw->hidden[model] |= 1ull << idx;
            p = *end == ',' ? end + 1 : end;
            if (*end && *end != ',') {
                snprintf(err->message, sizeof err->message, "--hide: bad material list in \"%s\"", spec);
                return -1;
            }
        }
    }
    return 0;
}

/* Decode the textures the scene's models use; the others stay empty (the renderer gives them a
   1x1 white placeholder). Returns the number decoded, or -1. */
static int decode_textures(const RvScene *scene, RvImage *images, PmxError *err) {
    unsigned char used[RV_MAX_TEXTURES];
    int i, m, n = 0;
    memset(used, 0, sizeof used);
    for (m = 0; m < scene->model_count; m++)
        for (i = 0; i < scene->models[m].model->texture_count; i++)
            if (scene->models[m].texture_ref[i] >= 0) used[scene->models[m].texture_ref[i]] = 1;
    for (i = 0; i < scene->texture_count; i++) {
        const PmxTextureFile *t = scene->textures[i];
        if (!used[i]) continue;
        n++;
        if (rv_image_decode(t->bytes, t->byte_length, &images[i], err) != 0) {
            char msg[sizeof err->message];
            snprintf(msg, sizeof msg, "texture %s (%s): %s", scene->texture_symbols[i], t->path, err->message);
            memcpy(err->message, msg, sizeof msg);
            return -1;
        }
    }
    return n;
}

static int write_png(const char *path, const unsigned char *rgb, int w, int h, PmxError *err) {
    unsigned char *png = NULL;
    size_t size = 0;
    int rc;
    if (rv_png_encode(rgb, w, h, 3, (size_t)w * 3, &png, &size, err) != 0) return -1;
    rc = pmx_fs_make_parent_dirs(path, err);
    if (rc == 0) rc = pmx_fs_write_file(path, png, size, err);
    free(png);
    return rc;
}

typedef struct App {
    RvScene scene;
    RvSim sim;
    RvDemo demo;
    RvAlive alive;
    int alive_on;
    RvMotion motion;
    RvPhysRig phys;
    int textures_decoded;
    RvImage images[RV_MAX_TEXTURES];
    RvWindow window;
    RvRenderer *renderer;
} App;

static void app_free(App *a) {
    int i;
    if (a->renderer) rv_renderer_destroy(a->renderer);
    if (a->window.hwnd) rv_window_destroy(&a->window);
    for (i = 0; i < RV_MAX_TEXTURES; i++) rv_image_free(&a->images[i]);
    rv_motion_free(&a->motion);
    rv_physrig_free(&a->phys);
    rv_sim_free(&a->sim);
    rv_scene_free(&a->scene);
}

/* Physics on the body (unless --no-physics) and the clock: without physics the clock is set to
   --time as it always was; with physics the bodies are reset in the pose at the start time, which
   is --time for the window and 0 for captures (which then simulate up to the moment shown). */
static int setup_physics(App *a, const Options *o, PmxError *err) {
    RvPhysParams params;
    if (o->no_physics) {
        a->sim.time = o->time;
        return 0;
    }
    rv_phys_params_default(&params);
    if (a->alive_on && !o->authored_rig) rv_rigmod_params(&params, RV_RIGMOD_ALL);
    if (rv_physrig_init(&a->phys, &a->sim.rig, a->sim.rig.main_model, &params, err) != 0) return -1;
    if (a->alive_on && !o->authored_rig) rv_rigmod_apply(&a->phys, RV_RIGMOD_ALL);
    rv_sim_set_physics(&a->sim, &a->phys);
    if (a->alive_on) { /* settle hair and skirt while easing from the stored pose into her stance */
        rv_alive_preroll(&a->alive, &a->sim, o->capture || o->capture_seq ? 0.0 : o->time);
        return 0;
    }
    rv_sim_set_time(&a->sim, o->capture || o->capture_seq ? 0.0 : o->time);
    rv_sim_reset_physics(&a->sim);
    return 0;
}

/* --attach, --pose, --demo, --motion: what the rig shows. The pose file's values stay set; the
   test motion overwrites only the bones and the morph it moves, every frame; a motion file sets
   the bones and morphs it keys. */
static int setup_pose(App *a, const Options *o, PmxError *err) {
    int i;
    for (i = 0; i < o->attach_count; i++)
        if (rv_rig_attach_spec(&a->sim.rig, o->attach[i], err) != 0) return -1;
    if (o->pose) {
        RvPoseFile pf;
        int rc;
        if (rv_posefile_load(o->pose, &pf, err) != 0) return -1;
        rc = rv_rig_apply_posefile(&a->sim.rig, &pf, -1, NULL, err);
        if (rc == 0) printf("pose %s: %d entries\n", o->pose, pf.count);
        rv_posefile_free(&pf);
        if (rc != 0) {
            char msg[sizeof err->message];
            snprintf(msg, sizeof msg, "%s: %s", o->pose, err->message);
            memcpy(err->message, msg, sizeof msg);
            return -1;
        }
    }
    if (o->demo) {
        rv_demo_init(&a->demo, &a->sim.rig);
        a->sim.driver = rv_demo_drive;
        a->sim.driver_user = &a->demo;
    }
    if (o->alive) {
        RvCamera cam;
        if (rv_alive_init(&a->alive, &a->sim.rig, NULL, (uint64_t)o->seed, err) != 0) return -1;
        for (i = 0; i < o->act_count; i++)
            if (rv_alive_schedule_spec(&a->alive, o->acts[i], err) != 0) return -1;
        rv_alive_set_director(&a->alive, o->director >= 0 ? o->director : o->act_count == 0);
        if (o->keep_out >= 0) a->alive.p.hands_keep_out = o->keep_out;
        if (o->hold_hands && hold_hands_spec(&a->alive, o->hold_hands) != 0) {
            snprintf(err->message, sizeof err->message, "--hold-hands: unknown hand pose in \"%s\"", o->hold_hands);
            return -1;
        }
        /* she looks at the camera unless told otherwise (the window keeps this up to date) */
        if (o->have_look) {
            rv_alive_set_look(&a->alive, o->look);
        } else if (make_camera(o, &a->scene, o->preset, (float)o->width / (float)o->height, &cam, err) == 0) {
            double eye[3];
            eye[0] = cam.eye[0], eye[1] = cam.eye[1], eye[2] = cam.eye[2];
            rv_alive_set_look(&a->alive, eye);
        } else {
            return -1;
        }
        a->alive_on = 1;
        a->sim.driver = rv_alive_drive;
        a->sim.driver_user = &a->alive;
        printf("alive: seed %llu, director %s, %d scheduled action%s\n", o->seed, a->alive.act.director ? "on" : "off",
               o->act_count, o->act_count == 1 ? "" : "s");
    }
    if (o->motion) {
        if (rv_motion_load(o->motion, &a->motion, err) != 0 || rv_motion_bind(&a->motion, &a->sim.rig, err) != 0)
            return -1;
        printf("motion %s: %d blocks, %d keyed tracks, length %d frames (%.2f s)\n", a->motion.name,
               a->motion.block_count, a->motion.track_count, a->motion.length, a->motion.length / RV_MOTION_FPS);
        a->sim.driver = rv_motion_drive;
        a->sim.driver_user = &a->motion;
    }
    return 0;
}

static void print_physics_timing(const App *a, long long frames) {
    const RvPhysRig *pr = &a->phys;
    double steps = (double)pr->steps, c, s, p;
    if (a->alive_on && a->alive.steps_timed > 0)
        printf("alive: %lld steps, %.4f ms per step (the motion alone)\n", a->alive.steps_timed,
               a->alive.step_s * 1000.0 / (double)a->alive.steps_timed);
    if (!a->sim.phys || pr->steps == 0) return;
    c = pr->world.stats.collide_s * 1000.0 / steps;
    s = pr->world.stats.solve_s * 1000.0 / steps;
    p = a->sim.pose_s * 1000.0 / steps;
    printf("physics: body only, %d rigid bodies, %d joints; %lld steps of 1/120 s (%.2f per frame); per step %.3f ms "
           "(collision %.3f, solve %.3f, posing %.3f); per 60 fps frame (2 steps) %.3f ms\n",
           pr->body_count, pr->world.joint_count, (long long)pr->steps, frames ? steps / (double)frames : 0.0,
           c + s + p, c, s, p, 2.0 * (c + s + p));
}

static int run_capture(App *a, const Options *o) {
    PmxError err;
    RvCamera cam;
    unsigned char *rgb;
    double t0 = pmx_fs_seconds();
    if (make_camera(o, &a->scene, o->preset, (float)o->width / (float)o->height, &cam, &err) != 0) {
        fprintf(stderr, "robin_view: %s\n", err.message);
        return 1;
    }
    /* the same per-frame path as the window: simulation, CPU vertex arrays, upload, draw; with
       physics the bodies were reset at time 0 and are simulated up to the moment shown */
    if (a->sim.phys) rv_sim_run_until(&a->sim, o->time);
    rv_sim_advance(&a->sim, 0.0);
    rv_sim_write_poses(&a->sim);
    rv_renderer_upload_poses(a->renderer, a->sim.poses);
    if (rv_renderer_render(a->renderer, &cam, o->width, o->height, &o->draw, &err) != 0) {
        fprintf(stderr, "robin_view: %s\n", err.message);
        return 1;
    }
    rgb = (unsigned char *)malloc((size_t)o->width * o->height * 3);
    if (!rgb) {
        fprintf(stderr, "robin_view: out of memory\n");
        return 1;
    }
    if (rv_renderer_read_rgb(a->renderer, rgb, &err) != 0 || write_png(o->capture, rgb, o->width, o->height, &err) != 0) {
        fprintf(stderr, "robin_view: %s\n", err.message);
        free(rgb);
        return 1;
    }
    free(rgb);
    printf("wrote %s (%dx%d, %dx%d supersampled, msaa %d, camera eye %.3f,%.3f,%.3f target %.3f,%.3f,%.3f fov %.1f) "
           "in %.1f ms\n",
           o->capture, o->width, o->height, rv_renderer_ssaa(a->renderer), rv_renderer_ssaa(a->renderer),
           rv_renderer_msaa(a->renderer), cam.eye[0], cam.eye[1], cam.eye[2],
           cam.target[0], cam.target[1], cam.target[2], cam.fov_y_deg, (pmx_fs_seconds() - t0) * 1000.0);
    if (a->sim.phys) print_physics_timing(a, 1);
    return 0;
}

/* --capture-seq: frame i shows time i / fps (with physics, the clock after the whole 1/120 s
   steps up to it), for i = 0..round(seconds * fps); the same per-frame path as the window. */
static int run_capture_seq(App *a, const Options *o) {
    PmxError err;
    RvCamera cam;
    unsigned char *rgb;
    int i, n = (int)(o->seconds * o->fps + 0.5);
    double t0 = pmx_fs_seconds(), t_render = 0.0;
    if (make_camera(o, &a->scene, o->preset, (float)o->width / (float)o->height, &cam, &err) != 0) {
        fprintf(stderr, "robin_view: %s\n", err.message);
        return 1;
    }
    rgb = (unsigned char *)malloc((size_t)o->width * o->height * 3);
    if (!rgb) {
        fprintf(stderr, "robin_view: out of memory\n");
        return 1;
    }
    for (i = 0; i <= n; i++) {
        char path[1200];
        double t = (double)i / o->fps, r0;
        if (a->sim.phys)
            rv_sim_run_until(&a->sim, t);
        else
            a->sim.time = t;
        rv_sim_write_poses(&a->sim);
        r0 = pmx_fs_seconds();
        rv_renderer_upload_poses(a->renderer, a->sim.poses);
        snprintf(path, sizeof path, "%s/frame_%05d.png", o->capture_seq, i);
        if (rv_renderer_render(a->renderer, &cam, o->width, o->height, &o->draw, &err) != 0 ||
            rv_renderer_read_rgb(a->renderer, rgb, &err) != 0 || write_png(path, rgb, o->width, o->height, &err) != 0) {
            fprintf(stderr, "robin_view: %s\n", err.message);
            free(rgb);
            return 1;
        }
        t_render += pmx_fs_seconds() - r0;
    }
    free(rgb);
    printf("wrote %d frames %s/frame_00000.png .. frame_%05d.png (%dx%d, %.4g fps, %.4g s, camera eye %.3f,%.3f,%.3f "
           "target %.3f,%.3f,%.3f) in %.1f s (%.1f s drawing and writing PNGs)\n",
           n + 1, o->capture_seq, n, o->width, o->height, o->fps, o->seconds, cam.eye[0], cam.eye[1], cam.eye[2],
           cam.target[0], cam.target[1], cam.target[2], pmx_fs_seconds() - t0, t_render);
    if (a->sim.phys) print_physics_timing(a, n + 1);
    return 0;
}

static const char *const key_presets[8] = {"front", "back", "side", "side_right", "three_quarter", "face", "front_wide", "back_wide"};

static int run_window(App *a, const Options *o) {
    PmxError err;
    RvCamera cam;
    RvOrbit orbit;
    RvDrawOptions draw = o->draw;
    RvWindow *w = &a->window;
    int last_x = w->mouse_x, last_y = w->mouse_y, shot = 0, vsync;
    unsigned last_buttons = 0, held;
    long long frames = 0;
    double t_prev, t_start, t_first = 0.0, gpu_sum = 0.0;
    /* A slow GPU: the supersampling steps down until a frame takes the GPU under the budget. It
       is measured over gpu_n frames, after skipping the frames that set up or rebuild targets. */
    double budget = o->gpu_budget >= 0.0 ? o->gpu_budget : o->ssaa_given || o->frames ? 0.0 : 8.0;
    double title_until = 0.0; /* when a message in the title bar gives way to the title again */
    double gpu_acc = 0.0;
    int gpu_n = 0, gpu_skip = 10;
    vsync = o->vsync >= 0 ? o->vsync : (o->frames ? 0 : 1);
    rv_window_set_vsync(w, vsync);
    if (make_camera(o, &a->scene, o->preset, (float)w->width / (float)(w->height > 0 ? w->height : 1), &cam, &err) != 0) {
        report_error(err.message);
        return 1;
    }
    rv_orbit_from_camera(&orbit, &cam);
    t_start = t_prev = pmx_fs_seconds();
    while (!w->should_close) {
        double now, dt;
        int i;
        rv_window_poll(w);
        if (w->key_pressed[0x1B]) break; /* Esc */
        /* camera controls: a drag moves the camera by the mouse motion since the last frame, counted
           only while the button was already held then (the press itself never jumps the camera) */
        held = w->buttons & last_buttons;
        if (held & RV_MOUSE_LEFT) rv_orbit_rotate(&orbit, -(float)(w->mouse_x - last_x) * 0.4f, (float)(w->mouse_y - last_y) * 0.3f);
        if (held & (RV_MOUSE_RIGHT | RV_MOUSE_MIDDLE))
            rv_orbit_pan(&orbit, (float)(w->mouse_x - last_x), (float)(w->mouse_y - last_y), w->height);
        last_x = w->mouse_x;
        last_y = w->mouse_y;
        last_buttons = w->buttons;
        if (w->wheel != 0.0f) {
            float f = 1.0f, k;
            for (k = 0.0f; k < (w->wheel > 0 ? w->wheel : -w->wheel); k += 1.0f) f *= w->wheel > 0 ? 0.88f : 1.0f / 0.88f;
            rv_orbit_zoom(&orbit, f);
        }
        for (i = 0; i < 8; i++)
            if (w->key_pressed['1' + i] &&
                rv_camera_preset(&a->scene, key_presets[i], (float)w->width / (float)(w->height > 0 ? w->height : 1), &cam, &err) == 0)
                rv_orbit_from_camera(&orbit, &cam);
        if (w->key_pressed[0x70]) rv_window_message(w, window_title, help_text, 0); /* F1 */
        if (w->key_pressed['E']) draw.edges = !draw.edges;
        if (w->key_pressed['G']) draw.floor = !draw.floor;
        if (w->key_pressed['H']) draw.ground_shadow = !draw.ground_shadow;
        rv_orbit_to_camera(&orbit, &cam);
        if (a->alive_on) { /* she looks at the camera; keys start actions */
            static const struct { int key, act; } keys[] = {{' ', RV_ACT_HOP}, {'J', RV_ACT_JUMP}, {'T', RV_ACT_TWIRL}, {'Q', RV_ACT_TURN},
                                                            {'B', RV_ACT_LOOKBACK}, {'W', RV_ACT_WAVE}, {'V', RV_ACT_PEACE},
                                                            {'C', RV_ACT_CHEEKS}, {'U', RV_ACT_ARMUP}, {'I', RV_ACT_LEAN}};
            double eye[3];
            int k;
            if (!o->have_look) {
                eye[0] = cam.eye[0], eye[1] = cam.eye[1], eye[2] = cam.eye[2];
                rv_alive_set_look(&a->alive, eye);
            }
            for (k = 0; k < (int)(sizeof keys / sizeof keys[0]); k++)
                if (w->key_pressed[keys[k].key]) rv_alive_trigger(&a->alive, keys[k].act);
            if (w->key_pressed['X']) rv_alive_trigger(&a->alive, 1 + (int)(a->alive.step % (RV_ACT_COUNT - 1)));
            if (w->key_pressed['D']) {
                rv_alive_set_director(&a->alive, !a->alive.act.director);
                printf("alive: director %s\n", a->alive.act.director ? "on" : "off");
            }
        }
        if (w->width < 1 || w->height < 1) continue; /* minimised */

        /* fixed-timestep simulation, then this frame's vertex arrays, then draw */
        now = pmx_fs_seconds();
        dt = now - t_prev;
        t_prev = now;
        rv_sim_advance(&a->sim, dt);
        rv_sim_write_poses(&a->sim);
        rv_renderer_upload_poses(a->renderer, a->sim.poses);
        if (rv_renderer_render(a->renderer, &cam, w->width, w->height, &draw, &err) != 0) {
            report_error(err.message);
            return 1;
        }
        if (w->key_pressed['P']) {
            char name[64];
            unsigned char *rgb = (unsigned char *)malloc((size_t)w->width * w->height * 3);
            snprintf(name, sizeof name, "robin_view_shot_%d.png", ++shot);
            if (rgb && rv_renderer_read_rgb(a->renderer, rgb, &err) == 0 && write_png(name, rgb, w->width, w->height, &err) == 0) {
                char title[160];
                printf("saved %s\n", name);
                snprintf(title, sizeof title, "Robin  -  saved %s", name);
                rv_window_set_title(w, title);
                title_until = pmx_fs_seconds() + 3.0;
            } else {
                char message[sizeof err.message + 32];
                snprintf(message, sizeof message, "screenshot failed: %s", rgb ? err.message : "out of memory");
                report_error(message);
            }
            free(rgb);
        }
        if (title_until > 0.0 && pmx_fs_seconds() > title_until) {
            rv_window_set_title(w, window_title);
            title_until = 0.0;
        }
        rv_renderer_present(a->renderer);
        rv_window_swap(w);
        frames++;
        if (frames == 1) t_first = pmx_fs_seconds();
        else gpu_sum += rv_renderer_gpu_ms(a->renderer);
        if (budget > 0.0 && gpu_skip > 0) {
            gpu_skip--;
        } else if (budget > 0.0) {
            gpu_acc += rv_renderer_gpu_ms(a->renderer);
            if (++gpu_n == 20) {
                double avg = gpu_acc / gpu_n;
                int s = rv_renderer_ssaa(a->renderer), t = s;
                /* the cost of a frame is about proportional to the number of samples */
                while (t > 1 && avg * (double)(t * t) / (double)(s * s) > budget) t--;
                if (t != s) {
                    printf("quality: a frame took the GPU %.1f ms, over the budget of %.3g ms; supersampling %dx%d -> %dx%d\n",
                           avg, budget, s, s, t, t);
                    rv_renderer_set_ssaa(a->renderer, t);
                    gpu_skip = 10;
                }
                if (t == 1) budget = 0.0; /* nothing left to lower */
                gpu_acc = 0.0;
                gpu_n = 0;
            }
        }
        if (o->frames && frames >= o->frames) break;
    }
    if (o->frames) {
        double t_end = pmx_fs_seconds();
        double avg_all = (t_end - t_start) * 1000.0 / (double)frames;
        double avg_rest = frames > 1 ? (t_end - t_first) * 1000.0 / (double)(frames - 1) : avg_all;
        printf("frames: %lld at %dx%d, %dx%d supersampled, msaa %d, vsync %s\n", frames, w->width, w->height,
               rv_renderer_ssaa(a->renderer), rv_renderer_ssaa(a->renderer), rv_renderer_msaa(a->renderer),
               vsync ? "on" : "off");
        printf("average frame time: %.3f ms (%.1f fps) over frames 2..%lld; %.3f ms including the first\n", avg_rest,
               avg_rest > 0.0 ? 1000.0 / avg_rest : 0.0, frames, avg_all);
        if (frames > 1) printf("average GPU time per frame: %.3f ms\n", gpu_sum / (double)(frames - 1));
        printf("simulation: %lld fixed steps of %.4f s, %lld pose uploads\n", a->sim.steps, RV_SIM_STEP, a->sim.frames);
        print_physics_timing(a, frames);
    }
    return 0;
}

static int view_main(int argc, char **argv) {
    Options o;
    App app;
    PmxError err;
    int rc;
    double t0 = pmx_fs_seconds(), t_decode;
    have_console = rv_window_attach_console();
    if (parse_args(argc, argv, &o) != 0) return 2;
    memset(&app, 0, sizeof app);
    if (rv_scene_init_models(&app.scene, &robin_catalog, o.models, &err) != 0 ||
        rv_sim_init(&app.sim, &app.scene, &err) != 0 || setup_pose(&app, &o, &err) != 0 ||
        setup_physics(&app, &o, &err) != 0 || resolve_hidden(&o, &app.scene, &o.draw, &err) != 0 ||
        (app.textures_decoded = decode_textures(&app.scene, app.images, &err)) < 0) {
        report_error(err.message);
        app_free(&app);
        return 1;
    }
    t_decode = pmx_fs_seconds();
    if (rv_window_create(&app.window, window_title, o.width, o.height, !o.capture && !o.capture_seq, &err) != 0 ||
        rv_renderer_create(&app.renderer, &app.scene, app.images, o.msaa, o.ssaa, &err) != 0) {
        report_error(err.message);
        app_free(&app);
        return 1;
    }
    printf("OpenGL %s on %s; %d model%s (%s), %d of %d textures decoded in %.0f ms, GPU ready after %.0f ms; "
           "physics %s\n",
           app.window.gl_version, app.window.gl_renderer, app.scene.model_count, app.scene.model_count == 1 ? "" : "s",
           o.models, app.textures_decoded, app.scene.texture_count, (t_decode - t0) * 1000.0,
           (pmx_fs_seconds() - t0) * 1000.0, app.sim.phys ? "on (the body's rigid bodies)" : "off");
    rc = o.capture ? run_capture(&app, &o) : o.capture_seq ? run_capture_seq(&app, &o) : run_window(&app, &o);
    app_free(&app);
    return rc;
}

PMX_DEFINE_UTF8_MAIN(view_main)
