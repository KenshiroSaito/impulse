#pragma once

#include "math/fly_camera.hpp"
#include "math/mat4.hpp"
#include "math/transform.hpp"
#include "math/vec3.hpp"
#include "render/gpu_mesh.hpp"
#include "render/line_batch.hpp"
#include "render/shader.hpp"

namespace impulse::render {

/// Draws lit spheres, boxes and the ground, and lines on top of them. Colors are linear RGB. Needs
/// a current OpenGL context for its whole lifetime.
class Renderer {
public:
    static constexpr float vertical_fov = 1.05F; // 60 degrees

    Renderer();

    /// Clears the framebuffer and sets the view for the draw calls that follow. The size is in
    /// pixels and must not be zero.
    void begin_frame(int width, int height, const math::FlyCamera& camera);

    void draw_sphere(const math::Transform& transform, float radius, const math::Vec3& color);
    void draw_box(const math::Transform& transform, const math::Vec3& size,
                  const math::Vec3& color);
    /// The horizontal plane y = 0 around the camera, with grid lines every metre.
    void draw_ground();
    /// For debug drawing: not hidden by other objects. It appears in end_frame().
    void draw_line(const math::Vec3& from, const math::Vec3& to, const math::Vec3& color);

    /// Call this after the other draw calls of a frame.
    void end_frame();

private:
    void draw(const GpuMesh& mesh, const math::Transform& transform, const math::Vec3& scale,
              const math::Vec3& color);

    Shader shader_;
    GpuMesh box_;
    GpuMesh sphere_;
    GpuMesh plane_;
    LineBatch lines_;
    math::Vec3 camera_position_;
    math::Mat4 view_projection_;

    GLint view_projection_uniform_;
    GLint model_uniform_;
    GLint normal_matrix_uniform_;
    GLint camera_position_uniform_;
    GLint to_light_uniform_;
    GLint base_color_uniform_;
    GLint sky_color_uniform_;
    GLint is_ground_uniform_;
};

} // namespace impulse::render
