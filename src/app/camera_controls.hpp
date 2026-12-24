#pragma once

#include "math/fly_camera.hpp"

struct GLFWwindow;

namespace impulse::app {

/// Moves a camera with the keyboard and turns it while the right mouse button is held.
class CameraControls {
public:
    /// Call once per frame after ImGui::NewFrame(), which decides whether the UI has the input.
    void update(GLFWwindow* window, math::FlyCamera& camera, float seconds);

private:
    bool looking_ = false;
    double cursor_x_ = 0.0;
    double cursor_y_ = 0.0;
};

} // namespace impulse::app
