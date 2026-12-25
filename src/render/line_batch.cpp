#include "render/line_batch.hpp"

#include "render/gl_check.hpp"
#include "render/shader_sources.hpp"
#include "render/vertex_attribute.hpp"

#include <cstddef>

namespace impulse::render {

LineBatch::LineBatch()
    : shader_(shaders::line_vert, shaders::line_frag),
      view_projection_uniform_(shader_.uniform("view_projection")) {
    IMPULSE_GL_CHECK(glGenVertexArrays(1, &vertex_array_));
    IMPULSE_GL_CHECK(glGenBuffers(1, &vertex_buffer_));
    IMPULSE_GL_CHECK(glBindVertexArray(vertex_array_));
    IMPULSE_GL_CHECK(glBindBuffer(GL_ARRAY_BUFFER, vertex_buffer_));
    enable_vec3_attribute(0, sizeof(Vertex), offsetof(Vertex, position));
    enable_vec3_attribute(1, sizeof(Vertex), offsetof(Vertex, color));
    IMPULSE_GL_CHECK(glBindVertexArray(0));
}

LineBatch::~LineBatch() {
    IMPULSE_GL_CHECK(glDeleteVertexArrays(1, &vertex_array_));
    IMPULSE_GL_CHECK(glDeleteBuffers(1, &vertex_buffer_));
}

void LineBatch::add(const math::Vec3& from, const math::Vec3& to, const math::Vec3& color) {
    vertices_.push_back({.position = from, .color = color});
    vertices_.push_back({.position = to, .color = color});
}

void LineBatch::draw(const math::Mat4& view_projection) {
    if (vertices_.empty()) {
        return;
    }
    shader_.use();
    set_uniform(view_projection_uniform_, view_projection);
    IMPULSE_GL_CHECK(glBindVertexArray(vertex_array_));
    IMPULSE_GL_CHECK(glBindBuffer(GL_ARRAY_BUFFER, vertex_buffer_));
    IMPULSE_GL_CHECK(glBufferData(GL_ARRAY_BUFFER,
                                  static_cast<GLsizeiptr>(vertices_.size() * sizeof(Vertex)),
                                  vertices_.data(), GL_STREAM_DRAW));
    // Contacts lie between bodies, so they would be hidden with the depth test.
    IMPULSE_GL_CHECK(glDisable(GL_DEPTH_TEST));
    IMPULSE_GL_CHECK(glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(vertices_.size())));
    IMPULSE_GL_CHECK(glEnable(GL_DEPTH_TEST));
    vertices_.clear();
}

} // namespace impulse::render
