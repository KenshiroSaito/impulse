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

/// -1, 0 or 1, depending on which of two opposite keys is held.
float axis(GLFWwindow* window, int negative_key, int positive_key) {
    return (is_down(window, positive_key) ? 1.0F : 0.0F) -
           (is_down(window, negative_key) ? 1.0F : 0.0F);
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
        camera.move({axis(window, GLFW_KEY_A, GLFW_KEY_D), axis(window, GLFW_KEY_Q, GLFW_KEY_E),
                     axis(window, GLFW_KEY_S, GLFW_KEY_W)},
                    (fast ? fast_speed : normal_speed) * std::min(seconds, longest_frame));
    }
}

} // namespace impulse::app
