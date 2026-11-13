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

// Costanti OpenGL 3.3 Core necessarie per VAO, VBO e Shader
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

typedef char GLchar;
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
    void (GL_APIENTRY* Uniform1f)(GLint location, GLfloat v0) = nullptr;
    void (GL_APIENTRY* Uniform2f)(GLint location, GLfloat v0, GLfloat v1) = nullptr;
    void (GL_APIENTRY* Uniform3f)(GLint location, GLfloat v0, GLfloat v1, GLfloat v2) = nullptr;
    void (GL_APIENTRY* Uniform4f)(GLint location, GLfloat v0, GLfloat v1, GLfloat v2, GLfloat v3) = nullptr;
    void (GL_APIENTRY* UniformMatrix4fv)(GLint location, GLsizei count, GLboolean transpose, const GLfloat* value) = nullptr;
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
    gl.Uniform1f               = reinterpret_cast<decltype(gl.Uniform1f)>(load_gl_symbol("glUniform1f"));
    gl.Uniform2f               = reinterpret_cast<decltype(gl.Uniform2f)>(load_gl_symbol("glUniform2f"));
    gl.Uniform3f               = reinterpret_cast<decltype(gl.Uniform3f)>(load_gl_symbol("glUniform3f"));
    gl.Uniform4f               = reinterpret_cast<decltype(gl.Uniform4f)>(load_gl_symbol("glUniform4f"));
    gl.UniformMatrix4fv        = reinterpret_cast<decltype(gl.UniformMatrix4fv)>(load_gl_symbol("glUniformMatrix4fv"));

    return gl.GenVertexArrays && gl.GenBuffers && gl.CreateShader && gl.CreateProgram && gl.UniformMatrix4fv;
}