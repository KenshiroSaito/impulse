#pragma once

#include "math/mesh_data.hpp"
#include "math/transform.hpp"
#include "math/vec3.hpp"

#include <glad/gl.h>

#include <vector>

namespace impulse::render {

/// Collects copies of one mesh during a frame and draws all of them with a single call. Needs a
/// current OpenGL context for its whole lifetime.
class MeshBatch {
public:
    explicit MeshBatch(const math::MeshData& mesh);
    ~MeshBatch();
    MeshBatch(const MeshBatch&) = delete;
    MeshBatch& operator=(const MeshBatch&) = delete;
    MeshBatch(MeshBatch&&) = delete;
    MeshBatch& operator=(MeshBatch&&) = delete;

    /// The mesh is scaled along its own axes before it is turned and moved.
    void add(const math::Transform& transform, const math::Vec3& scale, const math::Vec3& color);

    /// Sends the collected copies to the GPU and forgets them here.
    void upload();

    /// Draws the copies of the last upload with the shader in use. lit.vert declares the
    /// attributes.
    void draw() const;

private:
    /// What differs between the copies. The vertex shader does the rest.
    struct Instance {
        math::Transform transform;
        math::Vec3 scale;
        math::Vec3 color;
    };

    GLuint vertex_array_ = 0;
    GLuint vertex_buffer_ = 0;
    GLuint index_buffer_ = 0;
    GLuint instance_buffer_ = 0;
    GLsizei index_count_;
    std::vector<Instance> instances_;
    GLsizei uploaded_count_ = 0;
};

} // namespace impulse::render
