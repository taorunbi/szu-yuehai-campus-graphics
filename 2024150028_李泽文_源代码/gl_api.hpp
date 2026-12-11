#pragma once
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <GL/gl.h>
#include <cstddef>

namespace campus {

// Windows SDK 导出的 OpenGL 头只覆盖 1.1。以下声明是本程序用到的 3.3 接口子集。
inline constexpr GLenum ArrayBuffer = 0x8892, StaticDraw = 0x88E4, StreamDraw = 0x88E0;
inline constexpr GLenum VertexShader = 0x8B31, FragmentShader = 0x8B30;
inline constexpr GLenum CompileStatus = 0x8B81, LinkStatus = 0x8B82, InfoLogLength = 0x8B84;
inline constexpr GLenum Texture0 = 0x84C0, ClampToEdge = 0x812F, Rgba8 = 0x8058;
inline constexpr GLenum Framebuffer = 0x8D40, Renderbuffer = 0x8D41;
inline constexpr GLenum ReadFramebuffer = 0x8CA8, DrawFramebuffer = 0x8CA9;
inline constexpr GLenum MaximumSamples = 0x8D57, Multisample = 0x809D;
inline constexpr GLenum ColorAttachment0 = 0x8CE0, DepthAttachment = 0x8D00;
inline constexpr GLenum FbComplete = 0x8CD5, DepthComponent24 = 0x81A6;

#define GL_FUNCTIONS(X) \
    X(void, GenVertexArrays, GLsizei, GLuint*) \
    X(void, BindVertexArray, GLuint) \
    X(void, DeleteVertexArrays, GLsizei, const GLuint*) \
    X(void, GenBuffers, GLsizei, GLuint*) \
    X(void, BindBuffer, GLenum, GLuint) \
    X(void, BufferData, GLenum, std::ptrdiff_t, const void*, GLenum) \
    X(void, GenQueries, GLsizei, GLuint*) \
    X(void, DeleteQueries, GLsizei, const GLuint*) \
    X(void, BeginQuery, GLenum, GLuint) \
    X(void, EndQuery, GLenum) \
    X(void, GetQueryObjectiv, GLuint, GLenum, GLint*) \
    X(void, GetQueryObjectui64v, GLuint, GLenum, unsigned long long*) \
    X(void, DeleteBuffers, GLsizei, const GLuint*) \
    X(void, EnableVertexAttribArray, GLuint) \
    X(void, VertexAttribPointer, GLuint, GLint, GLenum, GLboolean, GLsizei, const void*) \
    X(GLuint, CreateShader, GLenum) \
    X(void, ShaderSource, GLuint, GLsizei, const char* const*, const GLint*) \
    X(void, CompileShader, GLuint) \
    X(void, GetShaderiv, GLuint, GLenum, GLint*) \
    X(void, GetShaderInfoLog, GLuint, GLsizei, GLsizei*, char*) \
    X(void, DeleteShader, GLuint) \
    X(GLuint, CreateProgram) \
    X(void, AttachShader, GLuint, GLuint) \
    X(void, LinkProgram, GLuint) \
    X(void, GetProgramiv, GLuint, GLenum, GLint*) \
    X(void, GetProgramInfoLog, GLuint, GLsizei, GLsizei*, char*) \
    X(void, UseProgram, GLuint) \
    X(void, DeleteProgram, GLuint) \
    X(GLint, GetUniformLocation, GLuint, const char*) \
    X(void, Uniform1i, GLint, GLint) \
    X(void, Uniform1f, GLint, GLfloat) \
    X(void, Uniform2f, GLint, GLfloat, GLfloat) \
    X(void, Uniform3f, GLint, GLfloat, GLfloat, GLfloat) \
    X(void, Uniform4f, GLint, GLfloat, GLfloat, GLfloat, GLfloat) \
    X(void, UniformMatrix4fv, GLint, GLsizei, GLboolean, const GLfloat*) \
    X(void, ActiveTexture, GLenum) \
    X(void, GenerateMipmap, GLenum) \
    X(void, GenFramebuffers, GLsizei, GLuint*) \
    X(void, BindFramebuffer, GLenum, GLuint) \
    X(void, FramebufferTexture2D, GLenum, GLenum, GLenum, GLuint, GLint) \
    X(GLenum, CheckFramebufferStatus, GLenum) \
    X(void, DeleteFramebuffers, GLsizei, const GLuint*) \
    X(void, GenRenderbuffers, GLsizei, GLuint*) \
    X(void, BindRenderbuffer, GLenum, GLuint) \
    X(void, RenderbufferStorage, GLenum, GLenum, GLsizei, GLsizei) \
    X(void, RenderbufferStorageMultisample, GLenum, GLsizei, GLenum, GLsizei, GLsizei) \
    X(void, FramebufferRenderbuffer, GLenum, GLenum, GLenum, GLuint) \
    X(void, BlitFramebuffer, GLint, GLint, GLint, GLint, GLint, GLint, GLint, GLint, GLbitfield, GLenum) \
    X(void, DeleteRenderbuffers, GLsizei, const GLuint*)

struct Gl {
#define DECLARE(result, name, ...) result (APIENTRY *name)(__VA_ARGS__){};
    GL_FUNCTIONS(DECLARE)
#undef DECLARE
    void load();
};

extern Gl gl;
} // namespace campus
