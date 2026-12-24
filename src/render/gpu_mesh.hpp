#pragma once

#include "math/mesh_data.hpp"

#include <glad/gl.h>

namespace impulse::render {

/// A mesh in GPU memory, with the position at attribute 0 and the normal at attribute 1. Needs a
/// current OpenGL context for its whole lifetime.
class GpuMesh {
public:
    explicit GpuMesh(const math::MeshData& data);
    ~GpuMesh();
    GpuMesh(const GpuMesh&) = delete;
    GpuMesh& operator=(const GpuMesh&) = delete;
    GpuMesh(GpuMesh&&) = delete;
    GpuMesh& operator=(GpuMesh&&) = delete;

    void draw() const;

private:
    GLuint vertex_array_ = 0;
    GLuint vertex_buffer_ = 0;
    GLuint index_buffer_ = 0;
    GLsizei index_count_;
};

} // namespace impulse::render
