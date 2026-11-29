#pragma once

#include "../../core/types.hpp"
#include <cstddef>

#ifdef _WIN32
  #define WIN32_LEAN_AND_MEAN
  #include <windows.h>
  #include <GL/gl.h>
  #define GL_APIENTRY APIENTRY
#else
  #include <GL/gl.h>
  #include <GL/glx.h>
  #define GL_APIENTRY
#endif

// OpenGL 3.3 Core constants for VAO, VBO, Shaders, Shadow FBO & Samplers
#ifndef GL_ARRAY_BUFFER
  #define GL_ARRAY_BUFFER                   0x8892
  #define GL_STATIC_DRAW                    0x88E4
  #define GL_DYNAMIC_DRAW                   0x88E8
  #define GL_FRAGMENT_SHADER                0x8B30
  #define GL_VERTEX_SHADER                  0x8B31
  #define GL_COMPILE_STATUS                 0x8B81
  #define GL_LINK_STATUS                    0x8B82
  #define GL_MULTISAMPLE                    0x809D
  #define GL_CLAMP_TO_EDGE                  0x812F
#endif

#ifndef GL_FRAMEBUFFER
  #define GL_FRAMEBUFFER                    0x8D40
  #define GL_DEPTH_ATTACHMENT               0x8D00
  #define GL_DEPTH_COMPONENT24              0x81A6
  #define GL_FRAMEBUFFER_COMPLETE           0x8CD5
  #define GL_TEXTURE0                       0x84C0
  #define GL_CLAMP_TO_BORDER                0x812D
  #define GL_TEXTURE_BORDER_COLOR           0x1004
#endif

// Offscreen scene target (render scale + MSAA) and GPU timer queries
#ifndef GL_RENDERBUFFER
  #define GL_RENDERBUFFER                   0x8D41
#endif
#ifndef GL_COLOR_ATTACHMENT0
  #define GL_COLOR_ATTACHMENT0              0x8CE0
#endif
#ifndef GL_READ_FRAMEBUFFER
  #define GL_READ_FRAMEBUFFER               0x8CA8
  #define GL_DRAW_FRAMEBUFFER               0x8CA9
#endif
#ifndef GL_MAX_SAMPLES
  #define GL_MAX_SAMPLES                    0x8D57
#endif
#ifndef GL_TIME_ELAPSED
  #define GL_TIME_ELAPSED                   0x88BF
#endif
#ifndef GL_QUERY_RESULT
  #define GL_QUERY_RESULT                   0x8866
  #define GL_QUERY_RESULT_AVAILABLE         0x8867
#endif
#ifndef GL_RGBA8
  #define GL_RGBA8                          0x8058
#endif

typedef char GLchar;
typedef unsigned long long GLuint64_t;
typedef ptrdiff_t GLsizeiptr;
typedef ptrdiff_t GLintptr;

struct GL33Procs {
    void (GL_APIENTRY* GenVertexArrays)(GLsizei n, GLuint* arrays) = nullptr;
    void (GL_APIENTRY* BindVertexArray)(GLuint array) = nullptr;
    void (GL_APIENTRY* DeleteVertexArrays)(GLsizei n, const GLuint* arrays) = nullptr;

    void (GL_APIENTRY* GenBuffers)(GLsizei n, GLuint* buffers) = nullptr;
    void (GL_APIENTRY* BindBuffer)(GLenum target, GLuint buffer) = nullptr;
    void (GL_APIENTRY* BufferData)(GLenum target, GLsizeiptr size, const void* data, GLenum usage) = nullptr;
    void (GL_APIENTRY* BufferSubData)(GLenum target, GLintptr offset, GLsizeiptr size, const void* data) = nullptr;
    void (GL_APIENTRY* DeleteBuffers)(GLsizei n, const GLuint* buffers) = nullptr;

    void (GL_APIENTRY* EnableVertexAttribArray)(GLuint index) = nullptr;
    void (GL_APIENTRY* VertexAttribPointer)(GLuint index, GLint size, GLenum type, GLboolean normalized, GLsizei stride, const void* pointer) = nullptr;

    GLuint (GL_APIENTRY* CreateShader)(GLenum type) = nullptr;
    void (GL_APIENTRY* ShaderSource)(GLuint shader, GLsizei count, const GLchar* const* string, const GLint* length) = nullptr;
    void (GL_APIENTRY* CompileShader)(GLuint shader) = nullptr;
    void (GL_APIENTRY* GetShaderiv)(GLuint shader, GLenum pname, GLint* params) = nullptr;
    void (GL_APIENTRY* GetShaderInfoLog)(GLuint shader, GLsizei bufSize, GLsizei* length, GLchar* infoLog) = nullptr;
    void (GL_APIENTRY* DeleteShader)(GLuint shader) = nullptr;

    GLuint (GL_APIENTRY* CreateProgram)(void) = nullptr;
    void (GL_APIENTRY* AttachShader)(GLuint program, GLuint shader) = nullptr;
    void (GL_APIENTRY* LinkProgram)(GLuint program) = nullptr;
    void (GL_APIENTRY* GetProgramiv)(GLuint program, GLenum pname, GLint* params) = nullptr;
    void (GL_APIENTRY* UseProgram)(GLuint program) = nullptr;
    void (GL_APIENTRY* DeleteProgram)(GLuint program) = nullptr;

    GLint (GL_APIENTRY* GetUniformLocation)(GLuint program, const GLchar* name) = nullptr;
    void (GL_APIENTRY* Uniform1i)(GLint location, GLint v0) = nullptr;
    void (GL_APIENTRY* Uniform1f)(GLint location, GLfloat v0) = nullptr;
    void (GL_APIENTRY* Uniform2f)(GLint location, GLfloat v0, GLfloat v1) = nullptr;
    void (GL_APIENTRY* Uniform3f)(GLint location, GLfloat v0, GLfloat v1, GLfloat v2) = nullptr;
    void (GL_APIENTRY* Uniform4f)(GLint location, GLfloat v0, GLfloat v1, GLfloat v2, GLfloat v3) = nullptr;
    void (GL_APIENTRY* UniformMatrix4fv)(GLint location, GLsizei count, GLboolean transpose, const GLfloat* value) = nullptr;

    void (GL_APIENTRY* ActiveTexture)(GLenum texture) = nullptr;
    void (GL_APIENTRY* GenFramebuffers)(GLsizei n, GLuint* framebuffers) = nullptr;
    void (GL_APIENTRY* BindFramebuffer)(GLenum target, GLuint framebuffer) = nullptr;
    void (GL_APIENTRY* DeleteFramebuffers)(GLsizei n, const GLuint* framebuffers) = nullptr;
    void (GL_APIENTRY* FramebufferTexture2D)(GLenum target, GLenum attachment, GLenum textarget, GLuint texture, GLint level) = nullptr;
    GLenum (GL_APIENTRY* CheckFramebufferStatus)(GLenum target) = nullptr;

    // Renderbuffers + blit (GL 3.0 core) for the scaled / multisampled scene target
    void (GL_APIENTRY* GenRenderbuffers)(GLsizei n, GLuint* renderbuffers) = nullptr;
    void (GL_APIENTRY* BindRenderbuffer)(GLenum target, GLuint renderbuffer) = nullptr;
    void (GL_APIENTRY* DeleteRenderbuffers)(GLsizei n, const GLuint* renderbuffers) = nullptr;
    void (GL_APIENTRY* RenderbufferStorage)(GLenum target, GLenum internalformat, GLsizei width, GLsizei height) = nullptr;
    void (GL_APIENTRY* RenderbufferStorageMultisample)(GLenum target, GLsizei samples, GLenum internalformat, GLsizei width, GLsizei height) = nullptr;
    void (GL_APIENTRY* FramebufferRenderbuffer)(GLenum target, GLenum attachment, GLenum renderbuffertarget, GLuint renderbuffer) = nullptr;
    void (GL_APIENTRY* BlitFramebuffer)(GLint srcX0, GLint srcY0, GLint srcX1, GLint srcY1,
                                        GLint dstX0, GLint dstY0, GLint dstX1, GLint dstY1,
                                        GLbitfield mask, GLenum filter) = nullptr;

    // Timer queries (GL 3.3 core / ARB_timer_query). Optional: null when unsupported.
    void (GL_APIENTRY* GenQueries)(GLsizei n, GLuint* ids) = nullptr;
    void (GL_APIENTRY* DeleteQueries)(GLsizei n, const GLuint* ids) = nullptr;
    void (GL_APIENTRY* BeginQuery)(GLenum target, GLuint id) = nullptr;
    void (GL_APIENTRY* EndQuery)(GLenum target) = nullptr;
    void (GL_APIENTRY* GetQueryObjectiv)(GLuint id, GLenum pname, GLint* params) = nullptr;
    void (GL_APIENTRY* GetQueryObjectui64v)(GLuint id, GLenum pname, GLuint64_t* params) = nullptr;
};

inline void* load_gl_symbol(const char* name) {
#ifdef _WIN32
    void* p = reinterpret_cast<void*>(wglGetProcAddress(name));
    if (!p || p == reinterpret_cast<void*>(0x1) || p == reinterpret_cast<void*>(0x2) ||
        p == reinterpret_cast<void*>(0x3) || p == reinterpret_cast<void*>(-1)) {
        static HMODULE mod = LoadLibraryA("opengl32.dll");
        if (mod) p = reinterpret_cast<void*>(GetProcAddress(mod, name));
    }
    return p;
#else
    return reinterpret_cast<void*>(glXGetProcAddressARB(reinterpret_cast<const GLubyte*>(name)));
#endif
}

inline bool load_gl33_procs(GL33Procs& gl) {
    gl.GenVertexArrays         = reinterpret_cast<decltype(gl.GenVertexArrays)>(load_gl_symbol("glGenVertexArrays"));
    gl.BindVertexArray         = reinterpret_cast<decltype(gl.BindVertexArray)>(load_gl_symbol("glBindVertexArray"));
    gl.DeleteVertexArrays      = reinterpret_cast<decltype(gl.DeleteVertexArrays)>(load_gl_symbol("glDeleteVertexArrays"));
    gl.GenBuffers              = reinterpret_cast<decltype(gl.GenBuffers)>(load_gl_symbol("glGenBuffers"));
    gl.BindBuffer              = reinterpret_cast<decltype(gl.BindBuffer)>(load_gl_symbol("glBindBuffer"));
    gl.BufferData              = reinterpret_cast<decltype(gl.BufferData)>(load_gl_symbol("glBufferData"));
    gl.BufferSubData           = reinterpret_cast<decltype(gl.BufferSubData)>(load_gl_symbol("glBufferSubData"));
    gl.DeleteBuffers           = reinterpret_cast<decltype(gl.DeleteBuffers)>(load_gl_symbol("glDeleteBuffers"));
    gl.EnableVertexAttribArray = reinterpret_cast<decltype(gl.EnableVertexAttribArray)>(load_gl_symbol("glEnableVertexAttribArray"));
    gl.VertexAttribPointer     = reinterpret_cast<decltype(gl.VertexAttribPointer)>(load_gl_symbol("glVertexAttribPointer"));
    gl.CreateShader            = reinterpret_cast<decltype(gl.CreateShader)>(load_gl_symbol("glCreateShader"));
    gl.ShaderSource            = reinterpret_cast<decltype(gl.ShaderSource)>(load_gl_symbol("glShaderSource"));
    gl.CompileShader           = reinterpret_cast<decltype(gl.CompileShader)>(load_gl_symbol("glCompileShader"));
    gl.GetShaderiv             = reinterpret_cast<decltype(gl.GetShaderiv)>(load_gl_symbol("glGetShaderiv"));
    gl.GetShaderInfoLog        = reinterpret_cast<decltype(gl.GetShaderInfoLog)>(load_gl_symbol("glGetShaderInfoLog"));
    gl.DeleteShader            = reinterpret_cast<decltype(gl.DeleteShader)>(load_gl_symbol("glDeleteShader"));
    gl.CreateProgram           = reinterpret_cast<decltype(gl.CreateProgram)>(load_gl_symbol("glCreateProgram"));
    gl.AttachShader            = reinterpret_cast<decltype(gl.AttachShader)>(load_gl_symbol("glAttachShader"));
    gl.LinkProgram             = reinterpret_cast<decltype(gl.LinkProgram)>(load_gl_symbol("glLinkProgram"));
    gl.GetProgramiv            = reinterpret_cast<decltype(gl.GetProgramiv)>(load_gl_symbol("glGetProgramiv"));
    gl.UseProgram              = reinterpret_cast<decltype(gl.UseProgram)>(load_gl_symbol("glUseProgram"));
    gl.DeleteProgram           = reinterpret_cast<decltype(gl.DeleteProgram)>(load_gl_symbol("glDeleteProgram"));
    gl.GetUniformLocation      = reinterpret_cast<decltype(gl.GetUniformLocation)>(load_gl_symbol("glGetUniformLocation"));
    gl.Uniform1i               = reinterpret_cast<decltype(gl.Uniform1i)>(load_gl_symbol("glUniform1i"));
    gl.Uniform1f               = reinterpret_cast<decltype(gl.Uniform1f)>(load_gl_symbol("glUniform1f"));
    gl.Uniform2f               = reinterpret_cast<decltype(gl.Uniform2f)>(load_gl_symbol("glUniform2f"));
    gl.Uniform3f               = reinterpret_cast<decltype(gl.Uniform3f)>(load_gl_symbol("glUniform3f"));
    gl.Uniform4f               = reinterpret_cast<decltype(gl.Uniform4f)>(load_gl_symbol("glUniform4f"));
    gl.UniformMatrix4fv        = reinterpret_cast<decltype(gl.UniformMatrix4fv)>(load_gl_symbol("glUniformMatrix4fv"));

    gl.ActiveTexture           = reinterpret_cast<decltype(gl.ActiveTexture)>(load_gl_symbol("glActiveTexture"));
    gl.GenFramebuffers         = reinterpret_cast<decltype(gl.GenFramebuffers)>(load_gl_symbol("glGenFramebuffers"));
    gl.BindFramebuffer         = reinterpret_cast<decltype(gl.BindFramebuffer)>(load_gl_symbol("glBindFramebuffer"));
    gl.DeleteFramebuffers      = reinterpret_cast<decltype(gl.DeleteFramebuffers)>(load_gl_symbol("glDeleteFramebuffers"));
    gl.FramebufferTexture2D    = reinterpret_cast<decltype(gl.FramebufferTexture2D)>(load_gl_symbol("glFramebufferTexture2D"));
    gl.CheckFramebufferStatus  = reinterpret_cast<decltype(gl.CheckFramebufferStatus)>(load_gl_symbol("glCheckFramebufferStatus"));

    gl.GenRenderbuffers        = reinterpret_cast<decltype(gl.GenRenderbuffers)>(load_gl_symbol("glGenRenderbuffers"));
    gl.BindRenderbuffer        = reinterpret_cast<decltype(gl.BindRenderbuffer)>(load_gl_symbol("glBindRenderbuffer"));
    gl.DeleteRenderbuffers     = reinterpret_cast<decltype(gl.DeleteRenderbuffers)>(load_gl_symbol("glDeleteRenderbuffers"));
    gl.RenderbufferStorage     = reinterpret_cast<decltype(gl.RenderbufferStorage)>(load_gl_symbol("glRenderbufferStorage"));
    gl.RenderbufferStorageMultisample = reinterpret_cast<decltype(gl.RenderbufferStorageMultisample)>(load_gl_symbol("glRenderbufferStorageMultisample"));
    gl.FramebufferRenderbuffer = reinterpret_cast<decltype(gl.FramebufferRenderbuffer)>(load_gl_symbol("glFramebufferRenderbuffer"));
    gl.BlitFramebuffer         = reinterpret_cast<decltype(gl.BlitFramebuffer)>(load_gl_symbol("glBlitFramebuffer"));

    gl.GenQueries              = reinterpret_cast<decltype(gl.GenQueries)>(load_gl_symbol("glGenQueries"));
    gl.DeleteQueries           = reinterpret_cast<decltype(gl.DeleteQueries)>(load_gl_symbol("glDeleteQueries"));
    gl.BeginQuery              = reinterpret_cast<decltype(gl.BeginQuery)>(load_gl_symbol("glBeginQuery"));
    gl.EndQuery                = reinterpret_cast<decltype(gl.EndQuery)>(load_gl_symbol("glEndQuery"));
    gl.GetQueryObjectiv        = reinterpret_cast<decltype(gl.GetQueryObjectiv)>(load_gl_symbol("glGetQueryObjectiv"));
    gl.GetQueryObjectui64v     = reinterpret_cast<decltype(gl.GetQueryObjectui64v)>(load_gl_symbol("glGetQueryObjectui64v"));

    return gl.GenVertexArrays && gl.GenBuffers && gl.CreateShader && gl.CreateProgram && gl.UniformMatrix4fv;
}