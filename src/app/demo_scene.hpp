#pragma once

#include "math/transform.hpp"
#include "math/vec3.hpp"
#include "render/renderer.hpp"

#include <cstdint>
#include <vector>

namespace impulse::app {

/// Shapes on fixed paths that show the simulation loop until M1c adds rigid bodies.
class DemoScene {
public:
    DemoScene();

    /// Advances every shape by one simulation step.
    void step(float seconds);

    /// Draws the scene between the previous step (alpha 0) and the current one (alpha 1).
    void draw(render::Renderer& renderer, float alpha) const;

private:
    enum class Shape : std::uint8_t { sphere, box };

    struct Body {
        Shape shape;
        math::Vec3 size; // for a sphere, x is the radius
        math::Vec3 color;
        math::Vec3 center;
        float bounce_height;
        float phase;
        float spin; // radians per second
        math::Transform previous;
        math::Transform current;
    };

    [[nodiscard]] math::Transform pose(const Body& body) const;

    std::vector<Body> bodies_;
    double time_ = 0.0;
};

} // namespace impulse::app
