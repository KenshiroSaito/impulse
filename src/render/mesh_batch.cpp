#include "render/mesh_batch.hpp"

#include "math/quaternion.hpp"
#include "render/gl_check.hpp"
#include "render/vertex_attribute.hpp"

#include <cstddef>
#include <vector>

namespace impulse::render {

namespace {

/// Replaces the contents of the buffer that is bound to `target`.
template <typename T>
void fill_buffer(GLenum target, const std::vector<T>& values, GLenum usage) {
    const auto size = static_cast<GLsizeiptr>(values.size() * sizeof(T));
    IMPULSE_GL_CHECK(glBufferData(target, size, values.data(), usage));
}

} // namespace

MeshBatch::MeshBatch(const math::MeshData& mesh)
    : index_count_(static_cast<GLsizei>(mesh.indices.size())) {
    IMPULSE_GL_CHECK(glGenVertexArrays(1, &vertex_array_));
    IMPULSE_GL_CHECK(glGenBuffers(1, &vertex_buffer_));
    IMPULSE_GL_CHECK(glGenBuffers(1, &index_buffer_));
    IMPULSE_GL_CHECK(glGenBuffers(1, &instance_buffer_));

    IMPULSE_GL_CHECK(glBindVertexArray(vertex_array_));
    IMPULSE_GL_CHECK(glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, index_buffer_));
    fill_buffer(GL_ELEMENT_ARRAY_BUFFER, mesh.indices, GL_STATIC_DRAW);
    IMPULSE_GL_CHECK(glBindBuffer(GL_ARRAY_BUFFER, vertex_buffer_));
    fill_buffer(GL_ARRAY_BUFFER, mesh.vertices, GL_STATIC_DRAW);
    enable_attribute(0, 3, sizeof(math::Vertex), offsetof(math::Vertex, position));
    enable_attribute(1, 3, sizeof(math::Vertex), offsetof(math::Vertex, normal));

    IMPULSE_GL_CHECK(glBindBuffer(GL_ARRAY_BUFFER, instance_buffer_));
    constexpr std::size_t transform = offsetof(Instance, transform);
    enable_attribute(2, 3, sizeof(Instance), transform + offsetof(math::Transform, position));
    enable_attribute(3, 4, sizeof(Instance), transform + offsetof(math::Transform, orientation));
    enable_attribute(4, 3, sizeof(Instance), offsetof(Instance, scale));
    enable_attribute(5, 3, sizeof(Instance), offsetof(Instance, color));
    for (const GLuint index : {2U, 3U, 4U, 5U}) {
        IMPULSE_GL_CHECK(glVertexAttribDivisor(index, 1)); // advances once per copy
    }
    IMPULSE_GL_CHECK(glBindVertexArray(0));
}

MeshBatch::~MeshBatch() {
    IMPULSE_GL_CHECK(glDeleteVertexArrays(1, &vertex_array_));
    IMPULSE_GL_CHECK(glDeleteBuffers(1, &vertex_buffer_));
    IMPULSE_GL_CHECK(glDeleteBuffers(1, &index_buffer_));
    IMPULSE_GL_CHECK(glDeleteBuffers(1, &instance_buffer_));
}

void MeshBatch::add(const math::Transform& transform, const math::Vec3& scale,
                    const math::Vec3& color) {
    instances_.push_back({.transform = transform, .scale = scale, .color = color});
}

void MeshBatch::upload() {
    IMPULSE_GL_CHECK(glBindBuffer(GL_ARRAY_BUFFER, instance_buffer_));
    fill_buffer(GL_ARRAY_BUFFER, instances_, GL_STREAM_DRAW);
    uploaded_count_ = static_cast<GLsizei>(instances_.size());
    instances_.clear();
}

void MeshBatch::draw() const {
    if (uploaded_count_ == 0) {
        return;
    }
    IMPULSE_GL_CHECK(glBindVertexArray(vertex_array_));
    IMPULSE_GL_CHECK(glDrawElementsInstanced(GL_TRIANGLES, index_count_, GL_UNSIGNED_INT, nullptr,
                                             uploaded_count_));
}

} // namespace impulse::render
