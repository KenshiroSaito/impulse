#include "render/renderer.hpp"

#include "render/gl_check.hpp"
#include "render/shader_sources.hpp"

#include <cassert>
#include <cmath>

namespace impulse::render {

namespace {

using math::Aabb;
using math::Mat4;
using math::Vec3;

constexpr float near_distance = 0.05F;
constexpr float far_distance = 500.0F;
constexpr float ground_size = 400.0F;
constexpr Vec3 sky_color{0.30F, 0.42F, 0.55F};
constexpr Vec3 ground_color{0.22F, 0.24F, 0.26F};
constexpr Vec3 light_direction{0.5F, 1.0F, 0.35F}; // towards the light
constexpr int shadow_resolution = 4096;

float to_srgb(float linear) {
    return std::pow(linear, 1.0F / 2.2F); // the same curve as in lit.frag
}

} // namespace

Renderer::Renderer()
    : shader_(shaders::lit_vert, shaders::lit_frag),
      shadow_shader_(shaders::lit_vert, shaders::shadow_frag), shadow_map_(shadow_resolution),
      boxes_(math::make_box()), spheres_(math::make_sphere(24, 48)), ground_(math::make_plane()),
      view_projection_uniform_(shader_.uniform("view_projection")),
      camera_position_uniform_(shader_.uniform("camera_position")),
      to_light_uniform_(shader_.uniform("to_light")),
      sky_color_uniform_(shader_.uniform("sky_color")),
      is_ground_uniform_(shader_.uniform("is_ground")),
      shadow_view_projection_uniform_(shader_.uniform("shadow_view_projection")),
      shadow_texel_size_uniform_(shader_.uniform("shadow_texel_size")),
      shadow_pass_view_projection_uniform_(shadow_shader_.uniform("view_projection")) {}

void Renderer::begin_frame(int width, int height, const math::FlyCamera& camera) {
    assert(width > 0 && height > 0);
    width_ = width;
    height_ = height;
    casters_.reset();
    const Mat4 projection = math::perspective_opengl(
        {.vertical_fov = vertical_fov,
         .aspect_ratio = static_cast<float>(width) / static_cast<float>(height),
         .near_distance = near_distance,
         .far_distance = far_distance});
    camera_position_ = camera.position();
    view_projection_ = projection * camera.view();
}

void Renderer::draw_sphere(const math::Transform& transform, float radius, const Vec3& color) {
    spheres_.add(transform, {radius, radius, radius}, color);
    add_caster(transform.position, radius);
}

void Renderer::draw_box(const math::Transform& transform, const Vec3& size, const Vec3& color) {
    boxes_.add(transform, size, color);
    add_caster(transform.position, 0.5F * math::length(size));
}

void Renderer::draw_ground() {
    const math::Transform below_camera{.position = {camera_position_.x, 0.0F, camera_position_.z},
                                       .orientation = {}};
    ground_.add(below_camera, {ground_size, 1.0F, ground_size}, ground_color);
}

void Renderer::draw_line(const Vec3& from, const Vec3& to, const Vec3& color) {
    lines_.add(from, to, color);
}

void Renderer::add_caster(const Vec3& center, float radius) {
    const Aabb box = math::expand({.min = center, .max = center}, radius);
    casters_ = casters_ ? math::merge(*casters_, box) : box;
}

math::ShadowView Renderer::draw_shadow_map() {
    const math::ShadowView view = math::fit_shadow_view(
        math::normalize(light_direction), casters_.value_or(Aabb{}), shadow_map_.resolution());
    shadow_map_.begin();
    shadow_shader_.use();
    set_uniform(shadow_pass_view_projection_uniform_, view.view_projection);
    boxes_.draw();
    spheres_.draw();
    shadow_map_.end();
    return view;
}

void Renderer::end_frame() {
    boxes_.upload();
    spheres_.upload();
    ground_.upload();
    IMPULSE_GL_CHECK(glEnable(GL_DEPTH_TEST));
    IMPULSE_GL_CHECK(glEnable(GL_CULL_FACE));
    const math::ShadowView shadow_view = draw_shadow_map();

    IMPULSE_GL_CHECK(glViewport(0, 0, width_, height_));
    IMPULSE_GL_CHECK(
        glClearColor(to_srgb(sky_color.x), to_srgb(sky_color.y), to_srgb(sky_color.z), 1.0F));
    IMPULSE_GL_CHECK(glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT));
    shader_.use();
    shadow_map_.bind();
    set_uniform(shadow_view_projection_uniform_, shadow_view.view_projection);
    set_uniform(shadow_texel_size_uniform_, shadow_view.texel_size);
    set_uniform(view_projection_uniform_, view_projection_);
    set_uniform(camera_position_uniform_, camera_position_);
    set_uniform(to_light_uniform_, math::normalize(light_direction));
    set_uniform(sky_color_uniform_, sky_color);
    set_uniform(is_ground_uniform_, false);
    boxes_.draw();
    spheres_.draw();
    set_uniform(is_ground_uniform_, true);
    ground_.draw();
    lines_.draw(view_projection_);
}

} // namespace impulse::render
