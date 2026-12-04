/*
 * rv_renderer.c - OpenGL 3.3 core renderer in the style of MikuMikuDance's default shading.
 *
 * Coordinates: vertex data stays in MMD's left-handed world space. The view matrix maps it to a
 * left-handed view space (x right, y up, z forward) and the projection to GL clip space, so the
 * picture equals MMD's and PMX front faces (clockwise in MMD) are clockwise on screen too:
 * glFrontFace(GL_CW). Textures are uploaded with their first row (the image top) at t = 0, so
 * MMD's top-left UVs are used unchanged.
 *
 * Per material, following MMD as MikuMikuEffect's reference shader (full.fx) reproduces it:
 *   - MME passes MMD's lighting as: material "ambient" = PMX diffuse, material "emissive" = PMX
 *     ambient, light diffuse = 0, light ambient = light colour. So the vertex colour is
 *     saturate(diffuse.rgb * light_colour + ambient.rgb) with alpha = diffuse.a, and the light's
 *     N.L term contributes nothing on its own: shading comes from the toon ramp.
 *   - colour *= diffuse texture.
 *   - sphere map, UV from the view-space normal (u = n.x/2 + 1/2, v = -n.y/2 + 1/2), per vertex:
 *     mode 1 rgb *= sphere, mode 2 rgb += sphere, and alpha *= sphere alpha in both;
 *     mode 3 (sub-texture) colour *= texture at additional UV 1. (Mode 3 is not used by this
 *     model and is implemented from the PMX specification only.)
 *   - toon: colour *= toon(0, 0.5 - 0.5 * dot(N, -L)), clamped; no toon texture = white.
 *   - colour += specular * light * max(0, N.H)^power.
 *   - Blending: src alpha / one minus src alpha, every material in file order, depth writes on,
 *     depth test LEQUAL (MMD's Direct3D default; overlay materials that reuse a mesh's
 *     vertices, like the second hair layer, depend on equal depths passing).
 *   - Departure: fragments with alpha below 0.5/255 are discarded, so fully transparent texels do
 *     not write depth and hide materials drawn after them.
 * Outlines (edge flag 0x10): back faces only (front faces culled), each vertex pushed out along
 * its normal by edge_size * vertex edge_scale pixels, converted to world units at the vertex's
 * depth so the outline keeps its pixel width at any distance. Pushing along the normal (not just
 * sideways on screen) keeps the outline behind the surface except at silhouettes. The width per
 * edge-size unit is a guess at MMD's look, not a measured match: see RV_EDGE_PX_PER_UNIT.
 * Ground shadow (flag 0x02): each vertex projected onto y = 0 along the light, drawn once per
 * pixel through the stencil buffer, before the models.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "gl_api.h"
#include "rv_math.h"
#include "rv_renderer.h"

/* Outline width in pixels for edge size 1.0 in a 1000-pixel-tall image; scales with height. */
#define RV_EDGE_PX_PER_UNIT 1.5f
#define RV_FLOOR_RADIUS 60.0f
#define RV_FLOOR_SPACING 5.0f
#define RV_GROUND_SHADOW_ALPHA 0.35f

enum { ATTR_POSITION = 0, ATTR_NORMAL = 1, ATTR_UV = 2, ATTR_UV1 = 3, ATTR_EDGE = 4 };
enum { UNIT_TEXTURE = 0, UNIT_SPHERE = 1, UNIT_TOON = 2 };

typedef struct GpuModel {
    GLuint vao;
    GLuint vbo_dynamic; /* positions block, then normals block */
    GLuint vbo_static;  /* uv.xy, uv1.xy, edge scale */
    GLuint ebo;
    int vertex_count;
    int index_count;
    int *material_first; /* first index of each material */
} GpuModel;

typedef struct ModelProgram {
    GLuint id;
    GLint view, proj, diffuse, ambient, specular, specular_power, light_color, light_dir, eye;
    GLint has_texture, sphere_mode, has_toon, tex, sphere, toon;
} ModelProgram;

typedef struct EdgeProgram {
    GLuint id;
    GLint view, proj, edge_px, px_to_view, color;
} EdgeProgram;

typedef struct ShadowProgram {
    GLuint id;
    GLint view, proj, light_dir, color;
} ShadowProgram;

typedef struct FloorProgram {
    GLuint id;
    GLint view, proj, floor_color, line_color, spacing, radius, line_px;
} FloorProgram;

typedef struct DownsampleProgram {
    GLuint id;
    GLint src, factor;
} DownsampleProgram;

/* Render targets, for an output of width x height and a supersampling factor k:
   scene:  (k*width) x (k*height), colour + depth/stencil, msaa samples (1 = a plain texture)
   single: the scene resolved to one sample per pixel (only when msaa > 1), a texture
   out:    width x height, the k x k box average of the scene: what is read back or shown */
struct RvRenderer {
    const RvScene *scene;
    GpuModel models[RV_MAX_MODELS];
    GLuint textures[RV_MAX_TEXTURES];
    GLuint sampler_wrap, sampler_clamp, sampler_toon;
    ModelProgram mp;
    EdgeProgram ep;
    ShadowProgram sp;
    FloorProgram fp;
    DownsampleProgram dp;
    GLuint floor_vao, floor_vbo, empty_vao;
    int msaa, ssaa;
    int width, height;
    GLuint fbo_scene, scene_color_tex, scene_color_rb, scene_depth_rb;
    GLuint fbo_single, single_color_tex;
    GLuint fbo_out, out_color_rb;
    GLuint queries[2];
    int query_used[2];
    int query_next;
    double gpu_ms;
};

/* ------------------------------------------------------------------ shaders */

static const char *model_vs =
    "#version 330 core\n"
    "layout(location = 0) in vec3 a_position;\n"
    "layout(location = 1) in vec3 a_normal;\n"
    "layout(location = 2) in vec2 a_uv;\n"
    "layout(location = 3) in vec2 a_uv1;\n"
    "uniform mat4 u_view;\n"
    "uniform mat4 u_proj;\n"
    "out vec3 v_normal;\n"
    "out vec3 v_world;\n"
    "out vec2 v_uv;\n"
    "out vec2 v_uv1;\n"
    "out vec2 v_sphere_uv;\n"
    "invariant gl_Position;\n"
    "void main() {\n"
    "    gl_Position = u_proj * (u_view * vec4(a_position, 1.0));\n"
    "    v_normal = a_normal;\n"
    "    v_world = a_position;\n"
    "    v_uv = a_uv;\n"
    "    v_uv1 = a_uv1;\n"
    "    vec3 n_view = mat3(u_view) * a_normal;\n"
    "    v_sphere_uv = vec2(n_view.x * 0.5 + 0.5, n_view.y * -0.5 + 0.5);\n"
    "}\n";

static const char *model_fs =
    "#version 330 core\n"
    "in vec3 v_normal;\n"
    "in vec3 v_world;\n"
    "in vec2 v_uv;\n"
    "in vec2 v_uv1;\n"
    "in vec2 v_sphere_uv;\n"
    "uniform vec4 u_diffuse;\n"
    "uniform vec3 u_ambient;\n"
    "uniform vec3 u_specular;\n"
    "uniform float u_specular_power;\n"
    "uniform vec3 u_light_color;\n"
    "uniform vec3 u_light_dir;\n"
    "uniform vec3 u_eye;\n"
    "uniform int u_has_texture;\n"
    "uniform int u_sphere_mode;\n"
    "uniform int u_has_toon;\n"
    "uniform sampler2D u_texture;\n"
    "uniform sampler2D u_sphere;\n"
    "uniform sampler2D u_toon;\n"
    "out vec4 o_color;\n"
    "void main() {\n"
    "    vec3 n = normalize(v_normal);\n"
    "    vec4 color = vec4(clamp(u_diffuse.rgb * u_light_color + u_ambient, 0.0, 1.0), u_diffuse.a);\n"
    "    if (u_has_texture != 0) color *= texture(u_texture, v_uv);\n"
    "    if (u_sphere_mode == 1) {\n"
    "        vec4 s = texture(u_sphere, v_sphere_uv);\n"
    "        color.rgb *= s.rgb; color.a *= s.a;\n"
    "    } else if (u_sphere_mode == 2) {\n"
    "        vec4 s = texture(u_sphere, v_sphere_uv);\n"
    "        color.rgb += s.rgb; color.a *= s.a;\n"
    "    } else if (u_sphere_mode == 3) {\n"
    "        color *= texture(u_sphere, v_uv1);\n"
    "    }\n"
    "    if (u_has_toon != 0) {\n"
    "        float ln = dot(n, -u_light_dir);\n"
    "        color *= texture(u_toon, vec2(0.0, clamp(0.5 - ln * 0.5, 0.0, 1.0)));\n"
    "    }\n"
    "    if (u_specular_power > 0.0 && any(greaterThan(u_specular, vec3(0.0)))) {\n"
    "        vec3 h = normalize(normalize(u_eye - v_world) - u_light_dir);\n"
    "        color.rgb += pow(max(dot(h, n), 0.0), u_specular_power) * u_specular * u_light_color;\n"
    "    }\n"
    "    if (color.a < 0.5 / 255.0) discard;\n"
    "    o_color = clamp(color, 0.0, 1.0);\n"
    "}\n";

static const char *edge_vs =
    "#version 330 core\n"
    "layout(location = 0) in vec3 a_position;\n"
    "layout(location = 1) in vec3 a_normal;\n"
    "layout(location = 4) in float a_edge_scale;\n"
    "uniform mat4 u_view;\n"
    "uniform mat4 u_proj;\n"
    "uniform float u_edge_px;\n"
    "uniform float u_px_to_view;\n"
    "void main() {\n"
    "    vec4 p = u_view * vec4(a_position, 1.0);\n"
    "    vec3 n = mat3(u_view) * a_normal;\n"
    "    p.xyz += n * (u_edge_px * a_edge_scale * u_px_to_view * max(p.z, 0.0));\n"
    "    gl_Position = u_proj * p;\n"
    "}\n";

static const char *color_fs =
    "#version 330 core\n"
    "uniform vec4 u_color;\n"
    "out vec4 o_color;\n"
    "void main() { o_color = u_color; }\n";

static const char *shadow_vs =
    "#version 330 core\n"
    "layout(location = 0) in vec3 a_position;\n"
    "uniform mat4 u_view;\n"
    "uniform mat4 u_proj;\n"
    "uniform vec3 u_light_dir;\n"
    "void main() {\n"
    "    vec3 p = a_position - u_light_dir * (a_position.y / u_light_dir.y);\n"
    "    p.y = 0.0;\n"
    "    gl_Position = u_proj * (u_view * vec4(p, 1.0));\n"
    "}\n";

static const char *floor_vs =
    "#version 330 core\n"
    "layout(location = 0) in vec2 a_xz;\n"
    "uniform mat4 u_view;\n"
    "uniform mat4 u_proj;\n"
    "out vec2 v_xz;\n"
    "void main() {\n"
    "    v_xz = a_xz;\n"
    "    gl_Position = u_proj * (u_view * vec4(a_xz.x, 0.0, a_xz.y, 1.0));\n"
    "}\n";

static const char *floor_fs =
    "#version 330 core\n"
    "in vec2 v_xz;\n"
    "uniform vec3 u_floor_color;\n"
    "uniform vec3 u_line_color;\n"
    "uniform float u_spacing;\n"
    "uniform float u_radius;\n"
    "uniform float u_line_px;\n"
    "out vec4 o_color;\n"
    "void main() {\n"
    "    vec2 g = v_xz / u_spacing;\n"
    "    vec2 w = max(fwidth(g), vec2(1e-4)) * u_line_px;\n"
    "    vec2 d = abs(fract(g - 0.5) - 0.5) / w;\n"
    "    float line = 1.0 - min(min(d.x, d.y), 1.0);\n"
    "    float fade = 1.0 - smoothstep(u_radius * 0.45, u_radius, length(v_xz));\n"
    "    o_color = vec4(mix(u_floor_color, u_line_color, line), fade);\n"
    "}\n";

/* full-screen triangle from gl_VertexID, and a k x k box filter with exact texel fetches */
static const char *downsample_vs =
    "#version 330 core\n"
    "void main() {\n"
    "    vec2 p = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2));\n"
    "    gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);\n"
    "}\n";

static const char *downsample_fs =
    "#version 330 core\n"
    "uniform sampler2D u_src;\n"
    "uniform int u_factor;\n"
    "out vec4 o_color;\n"
    "void main() {\n"
    "    ivec2 base = ivec2(gl_FragCoord.xy) * u_factor;\n"
    "    vec4 sum = vec4(0.0);\n"
    "    for (int y = 0; y < u_factor; y++)\n"
    "        for (int x = 0; x < u_factor; x++) sum += texelFetch(u_src, base + ivec2(x, y), 0);\n"
    "    o_color = sum / float(u_factor * u_factor);\n"
    "}\n";

/* ------------------------------------------------------------------ helpers */

static int gl_check(PmxError *err, const char *where) {
    GLenum e = glGetError(), first = e;
    int n = 0;
    while (e != GL_NO_ERROR && n < 16) {
        e = glGetError();
        n++;
    }
    if (first != GL_NO_ERROR) {
        snprintf(err->message, sizeof err->message, "OpenGL error 0x%04x during %s", (unsigned)first, where);
        return -1;
    }
    return 0;
}

static GLuint compile(GLenum type, const char *src, const char *name, PmxError *err) {
    GLuint s = glCreateShader(type);
    GLint ok = 0;
    glShaderSource(s, 1, &src, NULL);
    glCompileShader(s);
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[400];
        GLsizei len = 0;
        glGetShaderInfoLog(s, (GLsizei)sizeof log, &len, log);
        snprintf(err->message, sizeof err->message, "shader %s does not compile: %.*s", name, (int)len, log);
        glDeleteShader(s);
        return 0;
    }
    return s;
}

static GLuint link_program(const char *vs, const char *fs, const char *name, PmxError *err) {
    GLuint v = compile(GL_VERTEX_SHADER, vs, name, err), f, p;
    GLint ok = 0;
    if (!v) return 0;
    f = compile(GL_FRAGMENT_SHADER, fs, name, err);
    if (!f) {
        glDeleteShader(v);
        return 0;
    }
    p = glCreateProgram();
    glAttachShader(p, v);
    glAttachShader(p, f);
    glLinkProgram(p);
    glDeleteShader(v);
    glDeleteShader(f);
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[400];
        GLsizei len = 0;
        glGetProgramInfoLog(p, (GLsizei)sizeof log, &len, log);
        snprintf(err->message, sizeof err->message, "program %s does not link: %.*s", name, (int)len, log);
        glDeleteProgram(p);
        return 0;
    }
    return p;
}

void rv_draw_options_default(RvDrawOptions *o) {
    memset(o, 0, sizeof *o);
    rv_v3_set(o->background, 0.80f, 0.82f, 0.85f);
    rv_v3_set(o->light_dir, -0.5f, -1.0f, 0.5f);       /* MMD's default light direction */
    rv_v3_set(o->light_color, 154.0f / 255.0f, 154.0f / 255.0f, 154.0f / 255.0f); /* and colour */
    o->edges = 1;
    o->edge_scale = 1.0f;
    o->floor = 1;
    o->ground_shadow = 1;
}

/* ------------------------------------------------------------------ creation */

static int create_programs(RvRenderer *r, PmxError *err) {
    GLuint p;
    p = r->mp.id = link_program(model_vs, model_fs, "model", err);
    if (!p) return -1;
    r->mp.view = glGetUniformLocation(p, "u_view");
    r->mp.proj = glGetUniformLocation(p, "u_proj");
    r->mp.diffuse = glGetUniformLocation(p, "u_diffuse");
    r->mp.ambient = glGetUniformLocation(p, "u_ambient");
    r->mp.specular = glGetUniformLocation(p, "u_specular");
    r->mp.specular_power = glGetUniformLocation(p, "u_specular_power");
    r->mp.light_color = glGetUniformLocation(p, "u_light_color");
    r->mp.light_dir = glGetUniformLocation(p, "u_light_dir");
    r->mp.eye = glGetUniformLocation(p, "u_eye");
    r->mp.has_texture = glGetUniformLocation(p, "u_has_texture");
    r->mp.sphere_mode = glGetUniformLocation(p, "u_sphere_mode");
    r->mp.has_toon = glGetUniformLocation(p, "u_has_toon");
    r->mp.tex = glGetUniformLocation(p, "u_texture");
    r->mp.sphere = glGetUniformLocation(p, "u_sphere");
    r->mp.toon = glGetUniformLocation(p, "u_toon");
    glUseProgram(p);
    glUniform1i(r->mp.tex, UNIT_TEXTURE);
    glUniform1i(r->mp.sphere, UNIT_SPHERE);
    glUniform1i(r->mp.toon, UNIT_TOON);

    p = r->ep.id = link_program(edge_vs, color_fs, "edge", err);
    if (!p) return -1;
    r->ep.view = glGetUniformLocation(p, "u_view");
    r->ep.proj = glGetUniformLocation(p, "u_proj");
    r->ep.edge_px = glGetUniformLocation(p, "u_edge_px");
    r->ep.px_to_view = glGetUniformLocation(p, "u_px_to_view");
    r->ep.color = glGetUniformLocation(p, "u_color");

    p = r->sp.id = link_program(shadow_vs, color_fs, "ground shadow", err);
    if (!p) return -1;
    r->sp.view = glGetUniformLocation(p, "u_view");
    r->sp.proj = glGetUniformLocation(p, "u_proj");
    r->sp.light_dir = glGetUniformLocation(p, "u_light_dir");
    r->sp.color = glGetUniformLocation(p, "u_color");

    p = r->fp.id = link_program(floor_vs, floor_fs, "floor", err);
    if (!p) return -1;
    r->fp.view = glGetUniformLocation(p, "u_view");
    r->fp.proj = glGetUniformLocation(p, "u_proj");
    r->fp.floor_color = glGetUniformLocation(p, "u_floor_color");
    r->fp.line_color = glGetUniformLocation(p, "u_line_color");
    r->fp.spacing = glGetUniformLocation(p, "u_spacing");
    r->fp.radius = glGetUniformLocation(p, "u_radius");
    r->fp.line_px = glGetUniformLocation(p, "u_line_px");

    p = r->dp.id = link_program(downsample_vs, downsample_fs, "downsample", err);
    if (!p) return -1;
    r->dp.src = glGetUniformLocation(p, "u_src");
    r->dp.factor = glGetUniformLocation(p, "u_factor");
    glUseProgram(0);
    return 0;
}

static int create_model(RvRenderer *r, int index, PmxError *err) {
    const RvSceneModel *sm = &r->scene->models[index];
    const PmxModel *m = sm->model;
    GpuModel *g = &r->models[index];
    float *stat;
    int i, sum = 0, uv1 = m->header.additional_uv_count > 0;
    g->vertex_count = m->vertex_count;
    g->index_count = m->index_count;
    /* validate what the GPU will read */
    for (i = 0; i < m->index_count; i++)
        if (m->indices[i] < 0 || m->indices[i] >= m->vertex_count) {
            snprintf(err->message, sizeof err->message, "%s: index %d (%ld) is outside the %d vertices", sm->symbol, i,
                     (long)m->indices[i], m->vertex_count);
            return -1;
        }
    g->material_first = (int *)malloc(sizeof(int) * (size_t)(m->material_count + 1));
    if (!g->material_first) {
        snprintf(err->message, sizeof err->message, "out of memory");
        return -1;
    }
    for (i = 0; i < m->material_count; i++) {
        g->material_first[i] = sum;
        if (m->materials[i].index_count < 0 || m->materials[i].index_count % 3 != 0 ||
            m->materials[i].index_count > m->index_count - sum) {
            snprintf(err->message, sizeof err->message, "%s: material %d draws %ld indices, which do not fit",
                     sm->symbol, i, (long)m->materials[i].index_count);
            return -1;
        }
        sum += m->materials[i].index_count;
    }
    g->material_first[m->material_count] = sum;

    stat = (float *)malloc(sizeof(float) * 5 * (size_t)(m->vertex_count > 0 ? m->vertex_count : 1));
    if (!stat) {
        snprintf(err->message, sizeof err->message, "out of memory");
        return -1;
    }
    for (i = 0; i < m->vertex_count; i++) {
        const PmxVertex *v = &m->vertices[i];
        float *s = stat + (size_t)i * 5;
        s[0] = v->uv[0];
        s[1] = v->uv[1];
        s[2] = uv1 ? v->additional_uv[0][0] : 0.0f;
        s[3] = uv1 ? v->additional_uv[0][1] : 0.0f;
        s[4] = v->edge_scale;
    }
    glGenVertexArrays(1, &g->vao);
    glBindVertexArray(g->vao);
    glGenBuffers(1, &g->vbo_static);
    glBindBuffer(GL_ARRAY_BUFFER, g->vbo_static);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(sizeof(float) * 5 * (size_t)m->vertex_count), stat, GL_STATIC_DRAW);
    free(stat);
    glVertexAttribPointer(ATTR_UV, 2, GL_FLOAT, GL_FALSE, 5 * sizeof(float), (const void *)0);
    glVertexAttribPointer(ATTR_UV1, 2, GL_FLOAT, GL_FALSE, 5 * sizeof(float), (const void *)(2 * sizeof(float)));
    glVertexAttribPointer(ATTR_EDGE, 1, GL_FLOAT, GL_FALSE, 5 * sizeof(float), (const void *)(4 * sizeof(float)));
    glEnableVertexAttribArray(ATTR_UV);
    glEnableVertexAttribArray(ATTR_UV1);
    glEnableVertexAttribArray(ATTR_EDGE);

    glGenBuffers(1, &g->vbo_dynamic);
    glBindBuffer(GL_ARRAY_BUFFER, g->vbo_dynamic);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(sizeof(float) * 6 * (size_t)m->vertex_count), NULL, GL_STREAM_DRAW);
    glVertexAttribPointer(ATTR_POSITION, 3, GL_FLOAT, GL_FALSE, 0, (const void *)0);
    glVertexAttribPointer(ATTR_NORMAL, 3, GL_FLOAT, GL_FALSE, 0,
                          (const void *)(sizeof(float) * 3 * (size_t)m->vertex_count));
    glEnableVertexAttribArray(ATTR_POSITION);
    glEnableVertexAttribArray(ATTR_NORMAL);

    /* PMX indices are int32 and were checked to be in range, so their bits are valid GLuints */
    glGenBuffers(1, &g->ebo);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, g->ebo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, (GLsizeiptr)(sizeof(int32_t) * (size_t)m->index_count), m->indices,
                 GL_STATIC_DRAW);
    glBindVertexArray(0);
    return gl_check(err, "vertex buffer creation");
}

static int create_textures(RvRenderer *r, const RvImage *images, PmxError *err) {
    static const unsigned char white[4] = {255, 255, 255, 255};
    int i;
    GLfloat max_aniso = 1.0f;
    for (i = 0; i < r->scene->texture_count; i++) {
        const RvImage *img = &images[i];
        glGenTextures(1, &r->textures[i]);
        glBindTexture(GL_TEXTURE_2D, r->textures[i]);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        if (img->rgba)
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, img->width, img->height, 0, GL_RGBA, GL_UNSIGNED_BYTE, img->rgba);
        else /* no scene model uses it, so it was not decoded */
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, white);
        glGenerateMipmap(GL_TEXTURE_2D);
    }
    glBindTexture(GL_TEXTURE_2D, 0);
    if (rvgl_has_extension("GL_EXT_texture_filter_anisotropic") || rvgl_has_extension("GL_ARB_texture_filter_anisotropic"))
        glGetFloatv(GL_MAX_TEXTURE_MAX_ANISOTROPY, &max_aniso);
    if (max_aniso > 16.0f) max_aniso = 16.0f;
    glGenSamplers(1, &r->sampler_wrap);
    glSamplerParameteri(r->sampler_wrap, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glSamplerParameteri(r->sampler_wrap, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glSamplerParameteri(r->sampler_wrap, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glSamplerParameteri(r->sampler_wrap, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    if (max_aniso > 1.0f) glSamplerParameterf(r->sampler_wrap, GL_TEXTURE_MAX_ANISOTROPY, max_aniso);
    glGenSamplers(1, &r->sampler_clamp);
    glSamplerParameteri(r->sampler_clamp, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glSamplerParameteri(r->sampler_clamp, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glSamplerParameteri(r->sampler_clamp, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glSamplerParameteri(r->sampler_clamp, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glGenSamplers(1, &r->sampler_toon);
    glSamplerParameteri(r->sampler_toon, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glSamplerParameteri(r->sampler_toon, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glSamplerParameteri(r->sampler_toon, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glSamplerParameteri(r->sampler_toon, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    return gl_check(err, "texture upload");
}

static int create_floor(RvRenderer *r, PmxError *err) {
    const float R = RV_FLOOR_RADIUS;
    const float quad[12] = {-R, -R, R, -R, R, R, -R, -R, R, R, -R, R};
    glGenVertexArrays(1, &r->floor_vao);
    glBindVertexArray(r->floor_vao);
    glGenBuffers(1, &r->floor_vbo);
    glBindBuffer(GL_ARRAY_BUFFER, r->floor_vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof quad, quad, GL_STATIC_DRAW);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, (const void *)0);
    glEnableVertexAttribArray(0);
    glBindVertexArray(0);
    glGenVertexArrays(1, &r->empty_vao); /* core profile draws need a vertex array bound */
    return gl_check(err, "floor creation");
}

int rv_renderer_create(RvRenderer **out, const RvScene *scene, const RvImage *images, int msaa, int ssaa,
                       PmxError *err) {
    RvRenderer *r = (RvRenderer *)calloc(1, sizeof *r);
    GLint max_samples = 1;
    int i;
    *out = NULL;
    if (!r) {
        snprintf(err->message, sizeof err->message, "out of memory");
        return -1;
    }
    r->scene = scene;
    glGetIntegerv(GL_MAX_SAMPLES, &max_samples);
    if (msaa < 1) msaa = 1;
    if (msaa > max_samples) msaa = max_samples;
    r->msaa = msaa;
    r->ssaa = ssaa < 1 ? 1 : ssaa > RV_MAX_SSAA ? RV_MAX_SSAA : ssaa;
    if (create_programs(r, err) != 0 || create_textures(r, images, err) != 0 || create_floor(r, err) != 0) {
        rv_renderer_destroy(r);
        return -1;
    }
    for (i = 0; i < scene->model_count; i++)
        if (create_model(r, i, err) != 0) {
            rv_renderer_destroy(r);
            return -1;
        }
    glGenQueries(2, r->queries);
    if (gl_check(err, "renderer creation") != 0) {
        rv_renderer_destroy(r);
        return -1;
    }
    *out = r;
    return 0;
}

static void delete_targets(RvRenderer *r) {
    GLuint fbos[3], rbs[3], texs[2];
    fbos[0] = r->fbo_scene;
    fbos[1] = r->fbo_single;
    fbos[2] = r->fbo_out;
    rbs[0] = r->scene_color_rb;
    rbs[1] = r->scene_depth_rb;
    rbs[2] = r->out_color_rb;
    texs[0] = r->scene_color_tex;
    texs[1] = r->single_color_tex;
    glDeleteFramebuffers(3, fbos); /* zero names are ignored */
    glDeleteRenderbuffers(3, rbs);
    glDeleteTextures(2, texs);
    r->fbo_scene = r->fbo_single = r->fbo_out = 0;
    r->scene_color_rb = r->scene_depth_rb = r->out_color_rb = 0;
    r->scene_color_tex = r->single_color_tex = 0;
    r->width = r->height = 0;
}

void rv_renderer_destroy(RvRenderer *r) {
    int i;
    if (!r) return;
    delete_targets(r);
    for (i = 0; i < RV_MAX_MODELS; i++) {
        GpuModel *g = &r->models[i];
        if (g->vao) glDeleteVertexArrays(1, &g->vao);
        if (g->vbo_dynamic) glDeleteBuffers(1, &g->vbo_dynamic);
        if (g->vbo_static) glDeleteBuffers(1, &g->vbo_static);
        if (g->ebo) glDeleteBuffers(1, &g->ebo);
        free(g->material_first);
    }
    for (i = 0; i < RV_MAX_TEXTURES; i++)
        if (r->textures[i]) glDeleteTextures(1, &r->textures[i]);
    if (r->sampler_wrap) glDeleteSamplers(1, &r->sampler_wrap);
    if (r->sampler_clamp) glDeleteSamplers(1, &r->sampler_clamp);
    if (r->sampler_toon) glDeleteSamplers(1, &r->sampler_toon);
    if (r->floor_vao) glDeleteVertexArrays(1, &r->floor_vao);
    if (r->empty_vao) glDeleteVertexArrays(1, &r->empty_vao);
    if (r->floor_vbo) glDeleteBuffers(1, &r->floor_vbo);
    if (r->mp.id) glDeleteProgram(r->mp.id);
    if (r->ep.id) glDeleteProgram(r->ep.id);
    if (r->sp.id) glDeleteProgram(r->sp.id);
    if (r->fp.id) glDeleteProgram(r->fp.id);
    if (r->dp.id) glDeleteProgram(r->dp.id);
    if (r->queries[0]) glDeleteQueries(2, r->queries);
    free(r);
}

static GLuint make_color_texture(int w, int h) {
    GLuint t;
    glGenTextures(1, &t);
    glBindTexture(GL_TEXTURE_2D, t);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, NULL);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, 0);
    glBindTexture(GL_TEXTURE_2D, 0);
    return t;
}

static GLuint make_renderbuffer(int samples, GLenum format, int w, int h) {
    GLuint rb;
    glGenRenderbuffers(1, &rb);
    glBindRenderbuffer(GL_RENDERBUFFER, rb);
    if (samples > 1)
        glRenderbufferStorageMultisample(GL_RENDERBUFFER, samples, format, w, h);
    else
        glRenderbufferStorage(GL_RENDERBUFFER, format, w, h);
    glBindRenderbuffer(GL_RENDERBUFFER, 0);
    return rb;
}

static int framebuffer_ok(const char *what, int w, int h, PmxError *err) {
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE) return 0;
    snprintf(err->message, sizeof err->message, "%s framebuffer %dx%d is incomplete", what, w, h);
    return -1;
}

static int ensure_targets(RvRenderer *r, int w, int h, PmxError *err) {
    GLint max_rb = 0, max_tex = 0, limit;
    int sw = w * r->ssaa, sh = h * r->ssaa;
    if (r->width == w && r->height == h && r->fbo_scene) return 0;
    delete_targets(r);
    glGetIntegerv(GL_MAX_RENDERBUFFER_SIZE, &max_rb);
    glGetIntegerv(GL_MAX_TEXTURE_SIZE, &max_tex);
    limit = max_rb < max_tex ? max_rb : max_tex;
    if (w < 1 || h < 1 || sw > limit || sh > limit) {
        snprintf(err->message, sizeof err->message,
                 "image size %dx%d with %dx supersampling (%dx%d) is outside the GPU's limit of %d", w, h, r->ssaa, sw,
                 sh, (int)limit);
        return -1;
    }
    /* scene */
    glGenFramebuffers(1, &r->fbo_scene);
    glBindFramebuffer(GL_FRAMEBUFFER, r->fbo_scene);
    if (r->msaa > 1) {
        r->scene_color_rb = make_renderbuffer(r->msaa, GL_RGBA8, sw, sh);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, r->scene_color_rb);
    } else {
        r->scene_color_tex = make_color_texture(sw, sh);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, r->scene_color_tex, 0);
    }
    r->scene_depth_rb = make_renderbuffer(r->msaa, GL_DEPTH24_STENCIL8, sw, sh);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, r->scene_depth_rb);
    if (framebuffer_ok("scene", sw, sh, err) != 0) goto fail;
    /* single-sample copy of a multisampled scene */
    if (r->msaa > 1) {
        r->single_color_tex = make_color_texture(sw, sh);
        glGenFramebuffers(1, &r->fbo_single);
        glBindFramebuffer(GL_FRAMEBUFFER, r->fbo_single);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, r->single_color_tex, 0);
        if (framebuffer_ok("resolve", sw, sh, err) != 0) goto fail;
    }
    /* output */
    r->out_color_rb = make_renderbuffer(1, GL_RGBA8, w, h);
    glGenFramebuffers(1, &r->fbo_out);
    glBindFramebuffer(GL_FRAMEBUFFER, r->fbo_out);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, r->out_color_rb);
    if (framebuffer_ok("output", w, h, err) != 0) goto fail;
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    r->width = w;
    r->height = h;
    return gl_check(err, "framebuffer creation");
fail:
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    delete_targets(r);
    return -1;
}

/* ------------------------------------------------------------------ per frame */

void rv_renderer_upload_poses(RvRenderer *r, const RvPose *poses) {
    int i;
    for (i = 0; i < r->scene->model_count; i++) {
        const GpuModel *g = &r->models[i];
        size_t block = sizeof(float) * 3 * (size_t)g->vertex_count;
        if (poses[i].vertex_count != g->vertex_count) continue;
        glBindBuffer(GL_ARRAY_BUFFER, g->vbo_dynamic);
        glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(2 * block), NULL, GL_STREAM_DRAW); /* orphan last frame's */
        glBufferSubData(GL_ARRAY_BUFFER, 0, (GLsizeiptr)block, poses[i].positions);
        glBufferSubData(GL_ARRAY_BUFFER, (GLintptr)block, (GLsizeiptr)block, poses[i].normals);
    }
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}

static void bind_texture(GLenum unit, GLuint tex, GLuint sampler) {
    glActiveTexture(GL_TEXTURE0 + unit);
    glBindTexture(GL_TEXTURE_2D, tex);
    glBindSampler(unit, sampler);
}

static void draw_range(const GpuModel *g, int material) {
    int first = g->material_first[material], count = g->material_first[material + 1] - first;
    if (count > 0)
        glDrawElements(GL_TRIANGLES, count, GL_UNSIGNED_INT, (const void *)(sizeof(GLuint) * (size_t)first));
}

static int is_hidden(const RvDrawOptions *o, int model, int material) {
    return material < 64 && ((o->hidden[model] >> material) & 1u);
}

static void draw_model(RvRenderer *r, int index, const float view[16], const float proj[16], const float eye[3],
                       const float light_dir[3], const RvDrawOptions *o) {
    const RvSceneModel *sm = &r->scene->models[index];
    const PmxModel *m = sm->model;
    const GpuModel *g = &r->models[index];
    int i;
    glUseProgram(r->mp.id);
    glUniformMatrix4fv(r->mp.view, 1, GL_FALSE, view);
    glUniformMatrix4fv(r->mp.proj, 1, GL_FALSE, proj);
    glUniform3fv(r->mp.light_color, 1, o->light_color);
    glUniform3fv(r->mp.light_dir, 1, light_dir);
    glUniform3fv(r->mp.eye, 1, eye);
    glBindVertexArray(g->vao);
    for (i = 0; i < m->material_count; i++) {
        const PmxMaterial *mat = &m->materials[i];
        int sphere_mode = 0, has_toon = 0;
        if (is_hidden(o, index, i)) continue;
        if (mat->flags & PMX_MATERIAL_DOUBLE_SIDED) {
            glDisable(GL_CULL_FACE);
        } else {
            glEnable(GL_CULL_FACE);
            glCullFace(GL_BACK);
        }
        glUniform4fv(r->mp.diffuse, 1, mat->diffuse);
        glUniform3fv(r->mp.ambient, 1, mat->ambient);
        glUniform3fv(r->mp.specular, 1, mat->specular);
        glUniform1f(r->mp.specular_power, mat->specular_strength);
        glUniform1i(r->mp.has_texture, mat->texture >= 0);
        if (mat->texture >= 0) bind_texture(UNIT_TEXTURE, r->textures[sm->texture_ref[mat->texture]], r->sampler_wrap);
        if (mat->sphere_texture >= 0 && mat->sphere_mode >= PMX_SPHERE_MULTIPLY && mat->sphere_mode <= PMX_SPHERE_SUBTEXTURE) {
            sphere_mode = mat->sphere_mode;
            bind_texture(UNIT_SPHERE, r->textures[sm->texture_ref[mat->sphere_texture]],
                         sphere_mode == PMX_SPHERE_SUBTEXTURE ? r->sampler_wrap : r->sampler_clamp);
        }
        glUniform1i(r->mp.sphere_mode, sphere_mode);
        /* shared toons (toon01..10.bmp ship with MMD, not with the model) are not available: white */
        if (!mat->toon_shared && mat->toon >= 0) {
            has_toon = 1;
            bind_texture(UNIT_TOON, r->textures[sm->texture_ref[mat->toon]], r->sampler_toon);
        }
        glUniform1i(r->mp.has_toon, has_toon);
        draw_range(g, i);
    }
    glBindVertexArray(0);
}

static void draw_edges(RvRenderer *r, int index, const float view[16], const float proj[16], float px_to_view,
                       float edge_px_per_unit, const RvDrawOptions *o) {
    const PmxModel *m = r->scene->models[index].model;
    const GpuModel *g = &r->models[index];
    int i;
    glUseProgram(r->ep.id);
    glUniformMatrix4fv(r->ep.view, 1, GL_FALSE, view);
    glUniformMatrix4fv(r->ep.proj, 1, GL_FALSE, proj);
    glUniform1f(r->ep.px_to_view, px_to_view);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_FRONT);
    glBindVertexArray(g->vao);
    for (i = 0; i < m->material_count; i++) {
        const PmxMaterial *mat = &m->materials[i];
        if (!(mat->flags & PMX_MATERIAL_EDGE) || mat->edge_size <= 0.0f || mat->edge_color[3] <= 0.0f ||
            is_hidden(o, index, i))
            continue;
        glUniform1f(r->ep.edge_px, mat->edge_size * edge_px_per_unit);
        glUniform4fv(r->ep.color, 1, mat->edge_color);
        draw_range(g, i);
    }
    glBindVertexArray(0);
    glCullFace(GL_BACK);
}

static void draw_ground_shadow(RvRenderer *r, const float view[16], const float proj[16], const float light_dir[3],
                               const RvDrawOptions *o) {
    int k, i;
    const float color[4] = {0.0f, 0.0f, 0.0f, RV_GROUND_SHADOW_ALPHA};
    if (light_dir[1] >= -0.01f) return; /* light from below the floor: no shadow on it */
    glUseProgram(r->sp.id);
    glUniformMatrix4fv(r->sp.view, 1, GL_FALSE, view);
    glUniformMatrix4fv(r->sp.proj, 1, GL_FALSE, proj);
    glUniform3fv(r->sp.light_dir, 1, light_dir);
    glUniform4fv(r->sp.color, 1, color);
    glDisable(GL_CULL_FACE);
    glEnable(GL_STENCIL_TEST);
    glStencilFunc(GL_EQUAL, 0, 0xFF);
    glStencilOp(GL_KEEP, GL_KEEP, GL_INCR);
    for (k = 0; k < r->scene->model_count; k++) {
        const PmxModel *m = r->scene->models[k].model;
        const GpuModel *g = &r->models[k];
        glBindVertexArray(g->vao);
        for (i = 0; i < m->material_count; i++)
            if ((m->materials[i].flags & PMX_MATERIAL_GROUND_SHADOW) && !is_hidden(o, k, i)) draw_range(g, i);
    }
    glBindVertexArray(0);
    glDisable(GL_STENCIL_TEST);
}

static void draw_floor(RvRenderer *r, const float view[16], const float proj[16], const RvDrawOptions *o) {
    float floor_color[3], line_color[3];
    rv_v3_scale(floor_color, o->background, 0.93f);
    rv_v3_scale(line_color, o->background, 0.72f);
    glUseProgram(r->fp.id);
    glUniformMatrix4fv(r->fp.view, 1, GL_FALSE, view);
    glUniformMatrix4fv(r->fp.proj, 1, GL_FALSE, proj);
    glUniform3fv(r->fp.floor_color, 1, floor_color);
    glUniform3fv(r->fp.line_color, 1, line_color);
    glUniform1f(r->fp.spacing, RV_FLOOR_SPACING);
    glUniform1f(r->fp.radius, RV_FLOOR_RADIUS);
    glUniform1f(r->fp.line_px, (float)r->ssaa); /* grid lines one output pixel wide */
    glDisable(GL_CULL_FACE);
    glBindVertexArray(r->floor_vao);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glBindVertexArray(0);
}

int rv_renderer_render(RvRenderer *r, const RvCamera *cam, int w, int h, const RvDrawOptions *o, PmxError *err) {
    float view[16], proj[16], floor_proj[16], near_z, far_z, light_dir[3], aspect, px_to_view, edge_px;
    float floor_far;
    int q = r->query_next, i, sw, sh;
    if (ensure_targets(r, w, h, err) != 0) return -1;
    sw = w * r->ssaa;
    sh = h * r->ssaa;
    if (r->query_used[q]) {
        GLuint64 ns = 0;
        glGetQueryObjectui64v(r->queries[q], GL_QUERY_RESULT, &ns);
        r->gpu_ms = (double)ns / 1.0e6;
    }
    glBeginQuery(GL_TIME_ELAPSED, r->queries[q]);

    aspect = (float)w / (float)h;
    rv_camera_clip(cam, r->scene, &near_z, &far_z);
    rv_camera_matrices(cam, aspect, near_z, far_z, view, proj);
    {
        float d[3];
        rv_v3_sub(d, cam->eye, cam->target);
        floor_far = rv_v3_length(d) + RV_FLOOR_RADIUS * 1.5f + rv_v3_length(cam->target);
        if (floor_far < far_z) floor_far = far_z;
        rv_m4_perspective_lh(floor_proj, cam->fov_y_deg * (float)(RV_PI / 180.0), aspect, near_z, floor_far);
    }
    rv_v3_normalize(light_dir, o->light_dir);
    /* outline widths are set in output pixels; the scene is drawn ssaa times larger */
    px_to_view = 2.0f * tanf(cam->fov_y_deg * (float)(RV_PI / 360.0)) / (float)sh;
    edge_px = RV_EDGE_PX_PER_UNIT * o->edge_scale * (float)h / 1000.0f * (float)r->ssaa;

    glBindFramebuffer(GL_FRAMEBUFFER, r->fbo_scene);
    glViewport(0, 0, sw, sh);
    glDisable(GL_SCISSOR_TEST);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glDepthMask(GL_TRUE);
    glStencilMask(0xFF);
    glClearColor(o->background[0], o->background[1], o->background[2], 1.0f);
    glClearDepth(1.0);
    glClearStencil(0);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
    glEnable(GL_BLEND);
    glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
    glFrontFace(GL_CW);

    /* floor and ground shadow: under everything, no depth */
    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    if (o->floor) draw_floor(r, view, floor_proj, o);
    if (o->ground_shadow) draw_ground_shadow(r, view, floor_proj, light_dir, o);

    /* models, each followed by its outlines */
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_TRUE);
    for (i = 0; i < r->scene->model_count; i++) {
        draw_model(r, i, view, proj, cam->eye, light_dir, o);
        if (o->edges) draw_edges(r, i, view, proj, px_to_view, edge_px, o);
    }
    glDisable(GL_CULL_FACE);
    for (i = 0; i < 3; i++) glBindSampler((GLuint)i, 0);

    /* multisampled scene -> one sample per pixel (only if msaa > 1) */
    if (r->msaa > 1) {
        glBindFramebuffer(GL_READ_FRAMEBUFFER, r->fbo_scene);
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, r->fbo_single);
        glBlitFramebuffer(0, 0, sw, sh, 0, 0, sw, sh, GL_COLOR_BUFFER_BIT, GL_NEAREST);
    }
    /* supersampled scene -> output: average each ssaa x ssaa block */
    glBindFramebuffer(GL_FRAMEBUFFER, r->fbo_out);
    glViewport(0, 0, w, h);
    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    glDisable(GL_BLEND);
    glUseProgram(r->dp.id);
    glUniform1i(r->dp.src, 0);
    glUniform1i(r->dp.factor, r->ssaa);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, r->msaa > 1 ? r->single_color_tex : r->scene_color_tex);
    glBindVertexArray(r->empty_vao);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glBindVertexArray(0);
    glBindTexture(GL_TEXTURE_2D, 0);
    glUseProgram(0);
    glDepthMask(GL_TRUE);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);

    glEndQuery(GL_TIME_ELAPSED);
    r->query_used[q] = 1;
    r->query_next = q ^ 1;
    return gl_check(err, "drawing");
}

int rv_renderer_read_rgb(RvRenderer *r, unsigned char *rgb, PmxError *err) {
    int w = r->width, h = r->height, y, x;
    unsigned char *rgba = (unsigned char *)malloc((size_t)w * h * 4);
    if (!rgba) {
        snprintf(err->message, sizeof err->message, "out of memory");
        return -1;
    }
    glBindFramebuffer(GL_READ_FRAMEBUFFER, r->fbo_out);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, rgba);
    glBindFramebuffer(GL_READ_FRAMEBUFFER, 0);
    for (y = 0; y < h; y++) {
        const unsigned char *s = rgba + (size_t)(h - 1 - y) * w * 4; /* GL rows run bottom to top */
        unsigned char *d = rgb + (size_t)y * w * 3;
        for (x = 0; x < w; x++, s += 4, d += 3) {
            d[0] = s[0];
            d[1] = s[1];
            d[2] = s[2];
        }
    }
    free(rgba);
    return gl_check(err, "reading pixels");
}

void rv_renderer_present(RvRenderer *r) {
    glBindFramebuffer(GL_READ_FRAMEBUFFER, r->fbo_out);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, 0);
    glBlitFramebuffer(0, 0, r->width, r->height, 0, 0, r->width, r->height, GL_COLOR_BUFFER_BIT, GL_NEAREST);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

int rv_renderer_msaa(const RvRenderer *r) {
    return r->msaa;
}

int rv_renderer_ssaa(const RvRenderer *r) {
    return r->ssaa;
}

void rv_renderer_set_ssaa(RvRenderer *r, int ssaa) {
    ssaa = ssaa < 1 ? 1 : ssaa > RV_MAX_SSAA ? RV_MAX_SSAA : ssaa;
    if (ssaa == r->ssaa) return;
    r->ssaa = ssaa;
    r->width = r->height = 0; /* ensure_targets rebuilds them */
}

double rv_renderer_gpu_ms(const RvRenderer *r) {
    return r->gpu_ms;
}
