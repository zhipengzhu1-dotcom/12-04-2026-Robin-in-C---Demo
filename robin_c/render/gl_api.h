/*
 * gl_api.h - the OpenGL 3.3 core API this viewer uses, loaded by hand through WGL.
 *
 * The Windows SDK's <GL/gl.h> declares only OpenGL 1.1 (whose functions opengl32.dll exports
 * directly). Everything newer is declared here as a function pointer and resolved at run time
 * by rvgl_load(): wglGetProcAddress first, then opengl32.dll's own exports. No third-party code.
 *
 * Include this instead of <GL/gl.h>. Only the render\ sources include it.
 */
#ifndef RV_GL_API_H
#define RV_GL_API_H

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <GL/gl.h>
#include <stddef.h>
#include <stdint.h>
#include "pmx.h" /* PmxError */

typedef char GLchar;
typedef ptrdiff_t GLsizeiptr;
typedef ptrdiff_t GLintptr;
typedef uint64_t GLuint64;
typedef int64_t GLint64;

/* ---- constants beyond OpenGL 1.1 */
#define GL_CLAMP_TO_EDGE 0x812F
#define GL_TEXTURE_MAX_LEVEL 0x813D
#define GL_TEXTURE_BASE_LEVEL 0x813C
#define GL_TEXTURE0 0x84C0
#define GL_MAX_RENDERBUFFER_SIZE 0x84E8
#define GL_TEXTURE_MAX_ANISOTROPY 0x84FE     /* EXT/ARB_texture_filter_anisotropic, core in 4.6 */
#define GL_MAX_TEXTURE_MAX_ANISOTROPY 0x84FF
#define GL_ARRAY_BUFFER 0x8892
#define GL_ELEMENT_ARRAY_BUFFER 0x8893
#define GL_STREAM_DRAW 0x88E0
#define GL_STATIC_DRAW 0x88E4
#define GL_DYNAMIC_DRAW 0x88E8
#define GL_QUERY_RESULT 0x8866
#define GL_QUERY_RESULT_AVAILABLE 0x8867
#define GL_TIME_ELAPSED 0x88BF
#define GL_FRAGMENT_SHADER 0x8B30
#define GL_VERTEX_SHADER 0x8B31
#define GL_COMPILE_STATUS 0x8B81
#define GL_LINK_STATUS 0x8B82
#define GL_INFO_LOG_LENGTH 0x8B84
#define GL_SHADING_LANGUAGE_VERSION 0x8B8C
#define GL_READ_FRAMEBUFFER 0x8CA8
#define GL_DRAW_FRAMEBUFFER 0x8CA9
#define GL_FRAMEBUFFER_COMPLETE 0x8CD5
#define GL_COLOR_ATTACHMENT0 0x8CE0
#define GL_DEPTH_STENCIL_ATTACHMENT 0x821A
#define GL_FRAMEBUFFER 0x8D40
#define GL_RENDERBUFFER 0x8D41
#define GL_MAX_SAMPLES 0x8D57
#define GL_DEPTH24_STENCIL8 0x88F0
#define GL_NUM_EXTENSIONS 0x821D
#define GL_MAJOR_VERSION 0x821B
#define GL_MINOR_VERSION 0x821C
#define GL_MULTISAMPLE 0x809D
#define GL_FRAMEBUFFER_SRGB 0x8DB9

/* ---- WGL_ARB_create_context / WGL_EXT_swap_control */
#define WGL_CONTEXT_MAJOR_VERSION_ARB 0x2091
#define WGL_CONTEXT_MINOR_VERSION_ARB 0x2092
#define WGL_CONTEXT_FLAGS_ARB 0x2094
#define WGL_CONTEXT_PROFILE_MASK_ARB 0x9126
#define WGL_CONTEXT_CORE_PROFILE_BIT_ARB 0x00000001
#define WGL_CONTEXT_FORWARD_COMPATIBLE_BIT_ARB 0x00000002

typedef HGLRC(WINAPI *PFN_rv_wglCreateContextAttribsARB)(HDC, HGLRC, const int *);
typedef BOOL(WINAPI *PFN_rv_wglSwapIntervalEXT)(int);

/* ---- function pointers: X-macro list of (return type, name, parameters) */
#define RVGL_FUNCTIONS(X)                                                                                   \
    X(void, GenBuffers, (GLsizei n, GLuint *buffers))                                                        \
    X(void, DeleteBuffers, (GLsizei n, const GLuint *buffers))                                               \
    X(void, BindBuffer, (GLenum target, GLuint buffer))                                                      \
    X(void, BufferData, (GLenum target, GLsizeiptr size, const void *data, GLenum usage))                   \
    X(void, BufferSubData, (GLenum target, GLintptr offset, GLsizeiptr size, const void *data))             \
    X(void, GenVertexArrays, (GLsizei n, GLuint *arrays))                                                    \
    X(void, DeleteVertexArrays, (GLsizei n, const GLuint *arrays))                                           \
    X(void, BindVertexArray, (GLuint array))                                                                 \
    X(void, VertexAttribPointer,                                                                             \
      (GLuint index, GLint size, GLenum type, GLboolean normalized, GLsizei stride, const void *pointer))    \
    X(void, EnableVertexAttribArray, (GLuint index))                                                         \
    X(GLuint, CreateShader, (GLenum type))                                                                   \
    X(void, DeleteShader, (GLuint shader))                                                                   \
    X(void, ShaderSource, (GLuint shader, GLsizei count, const GLchar *const *string, const GLint *length)) \
    X(void, CompileShader, (GLuint shader))                                                                  \
    X(void, GetShaderiv, (GLuint shader, GLenum pname, GLint *params))                                       \
    X(void, GetShaderInfoLog, (GLuint shader, GLsizei bufSize, GLsizei *length, GLchar *infoLog))           \
    X(GLuint, CreateProgram, (void))                                                                         \
    X(void, DeleteProgram, (GLuint program))                                                                 \
    X(void, AttachShader, (GLuint program, GLuint shader))                                                   \
    X(void, LinkProgram, (GLuint program))                                                                   \
    X(void, GetProgramiv, (GLuint program, GLenum pname, GLint *params))                                     \
    X(void, GetProgramInfoLog, (GLuint program, GLsizei bufSize, GLsizei *length, GLchar *infoLog))         \
    X(void, UseProgram, (GLuint program))                                                                    \
    X(GLint, GetUniformLocation, (GLuint program, const GLchar *name))                                       \
    X(void, Uniform1i, (GLint location, GLint v0))                                                           \
    X(void, Uniform1f, (GLint location, GLfloat v0))                                                         \
    X(void, Uniform3f, (GLint location, GLfloat v0, GLfloat v1, GLfloat v2))                                 \
    X(void, Uniform4f, (GLint location, GLfloat v0, GLfloat v1, GLfloat v2, GLfloat v3))                     \
    X(void, Uniform3fv, (GLint location, GLsizei count, const GLfloat *value))                               \
    X(void, Uniform4fv, (GLint location, GLsizei count, const GLfloat *value))                               \
    X(void, UniformMatrix4fv, (GLint location, GLsizei count, GLboolean transpose, const GLfloat *value))    \
    X(void, ActiveTexture, (GLenum texture))                                                                 \
    X(void, GenerateMipmap, (GLenum target))                                                                 \
    X(void, GenSamplers, (GLsizei count, GLuint *samplers))                                                  \
    X(void, DeleteSamplers, (GLsizei count, const GLuint *samplers))                                         \
    X(void, BindSampler, (GLuint unit, GLuint sampler))                                                      \
    X(void, SamplerParameteri, (GLuint sampler, GLenum pname, GLint param))                                  \
    X(void, SamplerParameterf, (GLuint sampler, GLenum pname, GLfloat param))                                \
    X(void, GenFramebuffers, (GLsizei n, GLuint *framebuffers))                                              \
    X(void, DeleteFramebuffers, (GLsizei n, const GLuint *framebuffers))                                     \
    X(void, BindFramebuffer, (GLenum target, GLuint framebuffer))                                            \
    X(void, FramebufferRenderbuffer,                                                                         \
      (GLenum target, GLenum attachment, GLenum renderbuffertarget, GLuint renderbuffer))                    \
    X(void, FramebufferTexture2D,                                                                            \
      (GLenum target, GLenum attachment, GLenum textarget, GLuint texture, GLint level))                     \
    X(GLenum, CheckFramebufferStatus, (GLenum target))                                                       \
    X(void, GenRenderbuffers, (GLsizei n, GLuint *renderbuffers))                                            \
    X(void, DeleteRenderbuffers, (GLsizei n, const GLuint *renderbuffers))                                   \
    X(void, BindRenderbuffer, (GLenum target, GLuint renderbuffer))                                          \
    X(void, RenderbufferStorage, (GLenum target, GLenum internalformat, GLsizei width, GLsizei height))      \
    X(void, RenderbufferStorageMultisample,                                                                  \
      (GLenum target, GLsizei samples, GLenum internalformat, GLsizei width, GLsizei height))                \
    X(void, BlitFramebuffer,                                                                                 \
      (GLint srcX0, GLint srcY0, GLint srcX1, GLint srcY1, GLint dstX0, GLint dstY0, GLint dstX1,            \
       GLint dstY1, GLbitfield mask, GLenum filter))                                                         \
    X(void, BlendFuncSeparate, (GLenum sfactorRGB, GLenum dfactorRGB, GLenum sfactorAlpha, GLenum dfactorAlpha)) \
    X(void, GenQueries, (GLsizei n, GLuint *ids))                                                            \
    X(void, DeleteQueries, (GLsizei n, const GLuint *ids))                                                   \
    X(void, BeginQuery, (GLenum target, GLuint id))                                                          \
    X(void, EndQuery, (GLenum target))                                                                       \
    X(void, GetQueryObjectiv, (GLuint id, GLenum pname, GLint *params))                                      \
    X(void, GetQueryObjectui64v, (GLuint id, GLenum pname, GLuint64 *params))                                \
    X(const GLubyte *, GetStringi, (GLenum name, GLuint index))

#define RVGL_DECLARE(ret, name, params)                                                                      \
    typedef ret(APIENTRY *PFN_rvgl_##name) params;                                                           \
    extern PFN_rvgl_##name rvgl_##name;
RVGL_FUNCTIONS(RVGL_DECLARE)
#undef RVGL_DECLARE

/* Call the loaded functions by their usual names. */
#define glGenBuffers rvgl_GenBuffers
#define glDeleteBuffers rvgl_DeleteBuffers
#define glBindBuffer rvgl_BindBuffer
#define glBufferData rvgl_BufferData
#define glBufferSubData rvgl_BufferSubData
#define glGenVertexArrays rvgl_GenVertexArrays
#define glDeleteVertexArrays rvgl_DeleteVertexArrays
#define glBindVertexArray rvgl_BindVertexArray
#define glVertexAttribPointer rvgl_VertexAttribPointer
#define glEnableVertexAttribArray rvgl_EnableVertexAttribArray
#define glCreateShader rvgl_CreateShader
#define glDeleteShader rvgl_DeleteShader
#define glShaderSource rvgl_ShaderSource
#define glCompileShader rvgl_CompileShader
#define glGetShaderiv rvgl_GetShaderiv
#define glGetShaderInfoLog rvgl_GetShaderInfoLog
#define glCreateProgram rvgl_CreateProgram
#define glDeleteProgram rvgl_DeleteProgram
#define glAttachShader rvgl_AttachShader
#define glLinkProgram rvgl_LinkProgram
#define glGetProgramiv rvgl_GetProgramiv
#define glGetProgramInfoLog rvgl_GetProgramInfoLog
#define glUseProgram rvgl_UseProgram
#define glGetUniformLocation rvgl_GetUniformLocation
#define glUniform1i rvgl_Uniform1i
#define glUniform1f rvgl_Uniform1f
#define glUniform3f rvgl_Uniform3f
#define glUniform4f rvgl_Uniform4f
#define glUniform3fv rvgl_Uniform3fv
#define glUniform4fv rvgl_Uniform4fv
#define glUniformMatrix4fv rvgl_UniformMatrix4fv
#define glActiveTexture rvgl_ActiveTexture
#define glGenerateMipmap rvgl_GenerateMipmap
#define glGenSamplers rvgl_GenSamplers
#define glDeleteSamplers rvgl_DeleteSamplers
#define glBindSampler rvgl_BindSampler
#define glSamplerParameteri rvgl_SamplerParameteri
#define glSamplerParameterf rvgl_SamplerParameterf
#define glGenFramebuffers rvgl_GenFramebuffers
#define glDeleteFramebuffers rvgl_DeleteFramebuffers
#define glBindFramebuffer rvgl_BindFramebuffer
#define glFramebufferRenderbuffer rvgl_FramebufferRenderbuffer
#define glFramebufferTexture2D rvgl_FramebufferTexture2D
#define glCheckFramebufferStatus rvgl_CheckFramebufferStatus
#define glGenRenderbuffers rvgl_GenRenderbuffers
#define glDeleteRenderbuffers rvgl_DeleteRenderbuffers
#define glBindRenderbuffer rvgl_BindRenderbuffer
#define glRenderbufferStorage rvgl_RenderbufferStorage
#define glRenderbufferStorageMultisample rvgl_RenderbufferStorageMultisample
#define glBlitFramebuffer rvgl_BlitFramebuffer
#define glBlendFuncSeparate rvgl_BlendFuncSeparate
#define glGenQueries rvgl_GenQueries
#define glDeleteQueries rvgl_DeleteQueries
#define glBeginQuery rvgl_BeginQuery
#define glEndQuery rvgl_EndQuery
#define glGetQueryObjectiv rvgl_GetQueryObjectiv
#define glGetQueryObjectui64v rvgl_GetQueryObjectui64v
#define glGetStringi rvgl_GetStringi

/* Resolve every function above. A context must be current. Fails naming the missing entry points. */
int rvgl_load(PmxError *err);
/* Nonzero if the current context lists this extension (glGetStringi). */
int rvgl_has_extension(const char *name);

#endif /* RV_GL_API_H */
