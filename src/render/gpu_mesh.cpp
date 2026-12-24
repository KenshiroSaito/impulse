#include "render/gpu_mesh.hpp"

#include "render/gl_check.hpp"

#include <cstddef>
#include <vector>

namespace impulse::render {

namespace {

template <typename T>
void upload(GLenum target, const std::vector<T>& values) {
    const auto size = static_cast<GLsizeiptr>(values.size() * sizeof(T));
    IMPULSE_GL_CHECK(glBufferData(target, size, values.data(), GL_STATIC_DRAW));
}

void enable_vec3_attribute(GLuint index, std::size_t offset) {
    // OpenGL takes the offset into the bound buffer as a pointer.
    // NOLINTNEXTLINE(performance-no-int-to-ptr)
    const void* pointer = reinterpret_cast<const void*>(offset);
    IMPULSE_GL_CHECK(glEnableVertexAttribArray(index));
    IMPULSE_GL_CHECK(
        glVertexAttribPointer(index, 3, GL_FLOAT, GL_FALSE, sizeof(math::Vertex), pointer));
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
    enable_vec3_attribute(0, offsetof(math::Vertex, position));
    enable_vec3_attribute(1, offsetof(math::Vertex, normal));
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
