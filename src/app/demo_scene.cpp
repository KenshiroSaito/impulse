#include "app/demo_scene.hpp"

#include <cmath>
#include <numbers>

namespace impulse::app {

using math::Transform;
using math::Vec3;

DemoScene::DemoScene() {
    const auto add = [this](Shape shape, const Vec3& size, const Vec3& color, const Vec3& center,
                            float bounce_height, float phase, float spin) {
        bodies_.push_back({.shape = shape,
                           .size = size,
                           .color = color,
                           .center = center,
                           .bounce_height = bounce_height,
                           .phase = phase,
                           .spin = spin,
                           .previous = {},
                           .current = {}});
    };
    add(Shape::sphere, {0.5F, 0.0F, 0.0F}, {0.80F, 0.15F, 0.10F}, {-2.5F, 0.5F, 0.0F}, 2.0F, 0.0F,
        0.0F);
    add(Shape::sphere, {0.8F, 0.0F, 0.0F}, {0.10F, 0.35F, 0.75F}, {0.0F, 0.8F, -1.5F}, 1.5F, 0.4F,
        0.0F);
    add(Shape::sphere, {0.3F, 0.0F, 0.0F}, {0.85F, 0.55F, 0.05F}, {1.2F, 0.3F, 1.0F}, 1.0F, 0.7F,
        0.0F);
    add(Shape::box, {1.0F, 1.0F, 1.0F}, {0.15F, 0.50F, 0.20F}, {2.8F, 0.5F, -0.5F}, 0.0F, 0.0F,
        1.0F);
    add(Shape::box, {2.0F, 0.4F, 0.8F}, {0.45F, 0.20F, 0.55F}, {-0.8F, 0.2F, 2.0F}, 0.0F, 0.0F,
        0.0F);
    for (Body& body : bodies_) {
        body.current = pose(body);
        body.previous = body.current;
    }
}

void DemoScene::step(float seconds) {
    time_ += static_cast<double>(seconds);
    for (Body& body : bodies_) {
        body.previous = body.current;
        body.current = pose(body);
    }
}

void DemoScene::draw(render::Renderer& renderer, float alpha) const {
    for (const Body& body : bodies_) {
        const Transform transform = math::interpolate(body.previous, body.current, alpha);
        if (body.shape == Shape::sphere) {
            renderer.draw_sphere(transform, body.size.x, body.color);
        } else {
            renderer.draw_box(transform, body.size, body.color);
        }
    }
}

Transform DemoScene::pose(const Body& body) const {
    // A parabola that touches the ground once per second, like a bouncing ball.
    const auto t = static_cast<float>(std::fmod(time_ + static_cast<double>(body.phase), 1.0));
    const float height = 4.0F * t * (1.0F - t) * body.bounce_height;
    const auto angle = static_cast<float>(
        std::fmod(time_ * static_cast<double>(body.spin), 2.0 * std::numbers::pi));
    return {.position = body.center + Vec3{0.0F, height, 0.0F},
            .orientation = math::from_axis_angle({0.0F, 1.0F, 0.0F}, angle)};
}

} // namespace impulse::app
