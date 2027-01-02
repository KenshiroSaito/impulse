#pragma once

#include "render/gl_check.hpp"

#include <glad/gl.h>

#include <cstddef>

namespace impulse::render {

/// Reads a number of floats of each vertex in the bound array buffer, `offset` bytes from its
/// start.
inline void enable_attribute(GLuint index, GLint floats, std::size_t vertex_size,
                             std::size_t offset) {
    // OpenGL takes the offset into the bound buffer as a pointer.
    // NOLINTNEXTLINE(performance-no-int-to-ptr)
    const void* pointer = reinterpret_cast<const void*>(offset);
    IMPULSE_GL_CHECK(glEnableVertexAttribArray(index));
    IMPULSE_GL_CHECK(glVertexAttribPointer(index, floats, GL_FLOAT, GL_FALSE,
                                           static_cast<GLsizei>(vertex_size), pointer));
}

} // namespace impulse::render
