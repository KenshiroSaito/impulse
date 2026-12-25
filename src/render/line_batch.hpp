#pragma once

#include "math/mat4.hpp"
#include "math/vec3.hpp"
#include "render/shader.hpp"

#include <glad/gl.h>

#include <vector>

namespace impulse::render {

/// Collects lines during a frame and draws them together. Needs a current OpenGL context for its
/// whole lifetime.
class LineBatch {
public:
    LineBatch();
    ~LineBatch();
    LineBatch(const LineBatch&) = delete;
    LineBatch& operator=(const LineBatch&) = delete;
    LineBatch(LineBatch&&) = delete;
    LineBatch& operator=(LineBatch&&) = delete;

    void add(const math::Vec3& from, const math::Vec3& to, const math::Vec3& color);

    /// Draws the collected lines on top of everything else and forgets them.
    void draw(const math::Mat4& view_projection);

private:
    struct Vertex {
        math::Vec3 position;
        math::Vec3 color;
    };

    Shader shader_;
    GLint view_projection_uniform_;
    GLuint vertex_array_ = 0;
    GLuint vertex_buffer_ = 0;
    std::vector<Vertex> vertices_;
};

} // namespace impulse::render
