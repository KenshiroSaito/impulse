#include "render/gpu_mesh.hpp"

#include "render/gl_check.hpp"
#include "render/vertex_attribute.hpp"

#include <cstddef>
#include <vector>

namespace impulse::render {

namespace {

template <typename T>
void upload(GLenum target, const std::vector<T>& values) {
    const auto size = static_cast<GLsizeiptr>(values.size() * sizeof(T));
    IMPULSE_GL_CHECK(glBufferData(target, size, values.data(), GL_STATIC_DRAW));
}

} // namespace

GpuMesh::GpuMesh(const math::MeshData& data)
    : index_count_(static_cast<GLsizei>(data.indices.size())) {
    IMPULSE_GL_CHECK(glGenVertexArrays(1, &vertex_array_));
    IMPULSE_GL_CHECK(glGenBuffers(1, &vertex_buffer_));
    IMPULSE_GL_CHECK(glGenBuffers(1, &index_buffer_));

    IMPULSE_GL_CHECK(glBindVertexArray(vertex_array_));
    IMPULSE_GL_CHECK(glBindBuffer(GL_ARRAY_BUFFER, vertex_buffer_));
    upload(GL_ARRAY_BUFFER, data.vertices);
    IMPULSE_GL_CHECK(glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, index_buffer_));
    upload(GL_ELEMENT_ARRAY_BUFFER, data.indices);
    enable_vec3_attribute(0, sizeof(math::Vertex), offsetof(math::Vertex, position));
    enable_vec3_attribute(1, sizeof(math::Vertex), offsetof(math::Vertex, normal));
    IMPULSE_GL_CHECK(glBindVertexArray(0));
}

GpuMesh::~GpuMesh() {
    IMPULSE_GL_CHECK(glDeleteVertexArrays(1, &vertex_array_));
    IMPULSE_GL_CHECK(glDeleteBuffers(1, &vertex_buffer_));
    IMPULSE_GL_CHECK(glDeleteBuffers(1, &index_buffer_));
}

void GpuMesh::draw() const {
    IMPULSE_GL_CHECK(glBindVertexArray(vertex_array_));
    IMPULSE_GL_CHECK(glDrawElements(GL_TRIANGLES, index_count_, GL_UNSIGNED_INT, nullptr));
}

} // namespace impulse::render
