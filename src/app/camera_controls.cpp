#include "app/camera_controls.hpp"

#include <GLFW/glfw3.h>
#include <imgui.h>

#include <algorithm>

namespace impulse::app {

namespace {

constexpr float radians_per_unit = 0.003F;
constexpr float normal_speed = 4.0F; // m/s
constexpr float fast_speed = 16.0F;
constexpr float longest_frame = 0.1F; // seconds; keeps the camera from jumping after a pause

bool is_down(GLFWwindow* window, int key) {
    return glfwGetKey(window, key) == GLFW_PRESS;
}

/// -1, 0 or 1, depending on which of two opposite directions is held.
float axis(bool negative, bool positive) {
    return (positive ? 1.0F : 0.0F) - (negative ? 1.0F : 0.0F);
}

} // namespace

void CameraControls::update(GLFWwindow* window, math::FlyCamera& camera, float seconds) {
    const ImGuiIO& io = ImGui::GetIO();

    const bool button = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
    if (button && !looking_ && !io.WantCaptureMouse) {
        looking_ = true;
        glfwSetInputMode(window, GLFW_CURSOR, GLFW_CURSOR_DISABLED);
        glfwGetCursorPos(window, &cursor_x_, &cursor_y_);
    } else if (!button && looking_) {
        looking_ = false;
        glfwSetInputMode(window, GLFW_CURSOR, GLFW_CURSOR_NORMAL);
    }
    if (looking_) {
        double x = 0.0;
        double y = 0.0;
        glfwGetCursorPos(window, &x, &y);
        camera.turn(static_cast<float>(x - cursor_x_) * radians_per_unit,
                    static_cast<float>(cursor_y_ - y) * radians_per_unit);
        cursor_x_ = x;
        cursor_y_ = y;
    }

    if (!io.WantCaptureKeyboard) {
        const bool fast =
            is_down(window, GLFW_KEY_LEFT_SHIFT) || is_down(window, GLFW_KEY_RIGHT_SHIFT);
        const bool up = is_down(window, GLFW_KEY_SPACE) || is_down(window, GLFW_KEY_E);
        const bool down = is_down(window, GLFW_KEY_LEFT_CONTROL) || is_down(window, GLFW_KEY_Q);
        const math::Vec3 direction{
            axis(is_down(window, GLFW_KEY_A), is_down(window, GLFW_KEY_D)),
            axis(down, up),
            axis(is_down(window, GLFW_KEY_S), is_down(window, GLFW_KEY_W)),
        };
        camera.move(direction,
                    (fast ? fast_speed : normal_speed) * std::min(seconds, longest_frame));
    }
}

} // namespace impulse::app
