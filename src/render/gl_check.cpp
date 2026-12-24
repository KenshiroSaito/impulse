#include "render/gl_check.hpp"

#include <glad/gl.h>

#include <cstdio>

namespace impulse::render {

namespace {

const char* error_name(GLenum error) {
    switch (error) {
    case GL_INVALID_ENUM:
        return "GL_INVALID_ENUM";
    case GL_INVALID_VALUE:
        return "GL_INVALID_VALUE";
    case GL_INVALID_OPERATION:
        return "GL_INVALID_OPERATION";
    case GL_INVALID_FRAMEBUFFER_OPERATION:
        return "GL_INVALID_FRAMEBUFFER_OPERATION";
    case GL_OUT_OF_MEMORY:
        return "GL_OUT_OF_MEMORY";
    default:
        return "unknown error";
    }
}

} // namespace

bool report_gl_errors(const char* expression, const std::source_location& location) {
    // Bounded, because glGetError can keep returning an error when no context is current.
    constexpr int max_errors = 16;
    for (int count = 0; count < max_errors; ++count) {
        const GLenum error = glGetError();
        if (error == GL_NO_ERROR) {
            return count == 0;
        }
        std::fprintf(stderr, "%s:%u: %s (0x%04x) in %s\n", location.file_name(),
                     static_cast<unsigned>(location.line()), error_name(error), error, expression);
    }
    return false;
}

} // namespace impulse::render
