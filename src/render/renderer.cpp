#include "render/renderer.hpp"

#include "render/gl_check.hpp"
#include "render/shader_sources.hpp"

#include <cassert>
#include <cmath>

namespace impulse::render {

namespace {

using math::Mat3;
using math::Mat4;
using math::Vec3;

constexpr float vertical_fov = 1.05F; // 60 degrees
constexpr float near_distance = 0.05F;
constexpr float far_distance = 500.0F;
constexpr float ground_size = 400.0F;
constexpr Vec3 sky_color{0.30F, 0.42F, 0.55F};
constexpr Vec3 ground_color{0.22F, 0.24F, 0.26F};
constexpr Vec3 light_direction{0.5F, 1.0F, 0.35F}; // towards the light

float to_srgb(float linear) {
    return std::pow(linear, 1.0F / 2.2F); // the same curve as in lit.frag
}

} // namespace

Renderer::Renderer()
    : shader_(shaders::lit_vert, shaders::lit_frag), box_(math::make_box()),
      sphere_(math::make_sphere(24, 48)), plane_(math::make_plane()),
      view_projection_uniform_(shader_.uniform("view_projection")),
      model_uniform_(shader_.uniform("model")),
      normal_matrix_uniform_(shader_.uniform("normal_matrix")),
      camera_position_uniform_(shader_.uniform("camera_position")),
      to_light_uniform_(shader_.uniform("to_light")),
      base_color_uniform_(shader_.uniform("base_color")),
      sky_color_uniform_(shader_.uniform("sky_color")),
      is_ground_uniform_(shader_.uniform("is_ground")) {}

void Renderer::begin_frame(int width, int height, const math::FlyCamera& camera) {
    assert(width > 0 && height > 0);
    IMPULSE_GL_CHECK(glViewport(0, 0, width, height));
    IMPULSE_GL_CHECK(glEnable(GL_DEPTH_TEST));
    IMPULSE_GL_CHECK(glEnable(GL_CULL_FACE));
    IMPULSE_GL_CHECK(
        glClearColor(to_srgb(sky_color.x), to_srgb(sky_color.y), to_srgb(sky_color.z), 1.0F));
    IMPULSE_GL_CHECK(glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT));

    const Mat4 projection = math::perspective_opengl(
        {.vertical_fov = vertical_fov,
         .aspect_ratio = static_cast<float>(width) / static_cast<float>(height),
         .near_distance = near_distance,
         .far_distance = far_distance});
    camera_position_ = camera.position();
    view_projection_ = projection * camera.view();
    shader_.use();
    set_uniform(view_projection_uniform_, view_projection_);
    set_uniform(camera_position_uniform_, camera_position_);
    set_uniform(to_light_uniform_, math::normalize(light_direction));
    set_uniform(sky_color_uniform_, sky_color);
    set_uniform(is_ground_uniform_, false);
}

void Renderer::draw_sphere(const math::Transform& transform, float radius, const Vec3& color) {
    draw(sphere_, transform, {radius, radius, radius}, color);
}

void Renderer::draw_box(const math::Transform& transform, const Vec3& size, const Vec3& color) {
    draw(box_, transform, size, color);
}

void Renderer::draw_ground() {
    const math::Transform below_camera{.position = {camera_position_.x, 0.0F, camera_position_.z},
                                       .orientation = {}};
    set_uniform(is_ground_uniform_, true);
    draw(plane_, below_camera, {ground_size, 1.0F, ground_size}, ground_color);
    set_uniform(is_ground_uniform_, false);
}

void Renderer::draw_line(const Vec3& from, const Vec3& to, const Vec3& color) {
    lines_.add(from, to, color);
}

void Renderer::end_frame() {
    lines_.draw(view_projection_);
}

void Renderer::draw(const GpuMesh& mesh, const math::Transform& transform, const Vec3& scale,
                    const Vec3& color) {
    // The inverse transpose of rotation * scale. The shader normalises the result.
    const Mat3 normal_matrix = math::to_mat3(transform.orientation) *
                               Mat3::diagonal({1.0F / scale.x, 1.0F / scale.y, 1.0F / scale.z});
    set_uniform(model_uniform_, math::to_mat4(transform) * Mat4::scaling(scale));
    set_uniform(normal_matrix_uniform_, normal_matrix);
    set_uniform(base_color_uniform_, color);
    mesh.draw();
}

} // namespace impulse::render
