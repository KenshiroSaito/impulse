#include "app/build_info.hpp"
#include "app/camera_controls.hpp"
#include "app/scene.hpp"
#include "math/fly_camera.hpp"
#include "physics/fixed_timestep.hpp"
#include "physics/simulation.hpp"
#include "render/gl_check.hpp"
#include "render/renderer.hpp"

#include <glad/gl.h>

#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>

#include <cstdio>
#include <cstdlib>
#include <exception>
#include <memory>

namespace impulse::app {
namespace {

constexpr int initial_width = 1280;
constexpr int initial_height = 720;

struct GlfwTerminator {
    GlfwTerminator() = default;
    ~GlfwTerminator() { glfwTerminate(); }
    GlfwTerminator(const GlfwTerminator&) = delete;
    GlfwTerminator& operator=(const GlfwTerminator&) = delete;
    GlfwTerminator(GlfwTerminator&&) = delete;
    GlfwTerminator& operator=(GlfwTerminator&&) = delete;
};

struct WindowDeleter {
    void operator()(GLFWwindow* window) const { glfwDestroyWindow(window); }
};
using WindowPtr = std::unique_ptr<GLFWwindow, WindowDeleter>;

/// Owns the ImGui context and its GLFW and OpenGL backends.
class ImGuiSession {
public:
    explicit ImGuiSession(GLFWwindow* window) {
        IMGUI_CHECKVERSION();
        ImGui::CreateContext();
        ImGui::GetIO().IniFilename = nullptr; // do not write imgui.ini to the working directory
        ImGui::StyleColorsDark();
        ImGui_ImplGlfw_InitForOpenGL(window, true);
        ImGui_ImplOpenGL3_Init("#version 410 core");
    }
    ~ImGuiSession() {
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();
    }
    ImGuiSession(const ImGuiSession&) = delete;
    ImGuiSession& operator=(const ImGuiSession&) = delete;
    ImGuiSession(ImGuiSession&&) = delete;
    ImGuiSession& operator=(ImGuiSession&&) = delete;
};

struct GlInfo {
    const char* version;
    const char* renderer;
    const char* glsl_version;
};

const char* gl_string(GLenum name) {
    const GLubyte* text = IMPULSE_GL_CHECK(glGetString(name));
    return text != nullptr ? reinterpret_cast<const char*>(text) : "unknown";
}

void on_glfw_error(int code, const char* description) {
    std::fprintf(stderr, "GLFW error 0x%08x: %s\n", static_cast<unsigned>(code), description);
}

WindowPtr create_window() {
    // 4.1 core is the newest version macOS offers, and macOS requires forward compatibility.
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
    glfwWindowHint(GLFW_SAMPLES, 4);
    return WindowPtr{glfwCreateWindow(initial_width, initial_height, "Impulse", nullptr, nullptr)};
}

/// Everything that lives from the start of the main loop to its end.
struct App {
    render::Renderer renderer;
    math::FlyCamera camera{{0.0F, 4.5F, 10.0F}, 0.0F, -0.32F};
    CameraControls controls;
    physics::FixedTimestep timestep;
    physics::Simulation simulation{make_scene()};
    DebugView debug_view;
    double last_frame_time = 0.0;
    double slowed_until = 0.0;
};

void draw_panel(GLFWwindow* window, const GlInfo& gl, App& app) {
    ImGui::SetNextWindowPos(ImVec2(16.0F, 16.0F), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(440.0F, 0.0F), ImGuiCond_FirstUseEver);
    if (ImGui::Begin("Impulse")) {
        ImGui::Text("%.1f FPS", static_cast<double>(ImGui::GetIO().Framerate));
        if (app.last_frame_time < app.slowed_until) {
            ImGui::SameLine();
            ImGui::TextColored(ImVec4(1.0F, 0.6F, 0.1F, 1.0F), "Slowed");
        }
        if (ImGui::CollapsingHeader("Controls", ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::TextUnformatted("Right mouse button: look around\n"
                                   "W A S D: move\n"
                                   "Space or E: up    Left Ctrl or Q: down\n"
                                   "Shift: faster");
        }
        if (ImGui::CollapsingHeader("Debug drawing", ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::Checkbox("Contact points", &app.debug_view.contact_points);
            ImGui::Checkbox("Contact normals", &app.debug_view.contact_normals);
            ImGui::Checkbox("Velocities", &app.debug_view.velocities);
        }
        if (ImGui::CollapsingHeader("Build")) {
            int window_width = 0;
            int window_height = 0;
            int framebuffer_width = 0;
            int framebuffer_height = 0;
            glfwGetWindowSize(window, &window_width, &window_height);
            glfwGetFramebufferSize(window, &framebuffer_width, &framebuffer_height);

            ImGui::Text("Architecture: %s", build_architecture);
            ImGui::Text("Compiler:     %s", build_compiler);
            ImGui::Text("Build type:   %s", build_type);
            ImGui::Text("Sanitizers:   %s", build_sanitizers);
            ImGui::Text("OpenGL:       %s", gl.version);
            ImGui::Text("GLSL:         %s", gl.glsl_version);
            ImGui::Text("Renderer:     %s", gl.renderer);
            ImGui::Text("Window:       %d x %d", window_width, window_height);
            ImGui::Text("Framebuffer:  %d x %d", framebuffer_width, framebuffer_height);
        }
    }
    ImGui::End();
}

void simulate(App& app, double frame_seconds) {
    const int steps = app.timestep.advance(frame_seconds);
    for (int i = 0; i < steps; ++i) {
        app.simulation.step();
    }
    if (app.timestep.slowed()) {
        constexpr double badge_seconds = 1.0; // long enough to notice
        app.slowed_until = app.last_frame_time + badge_seconds;
    }
}

void run_frame(GLFWwindow* window, const GlInfo& gl, App& app) {
    const double now = glfwGetTime();
    const double frame_seconds = now - app.last_frame_time;
    app.last_frame_time = now;

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();
    app.controls.update(window, app.camera, static_cast<float>(frame_seconds));
    simulate(app, frame_seconds);
    draw_panel(window, gl, app);
    ImGui::Render();

    // In pixels: larger than the window on Retina displays, and zero while it is minimised.
    int width = 0;
    int height = 0;
    glfwGetFramebufferSize(window, &width, &height);
    if (width > 0 && height > 0) {
        app.renderer.begin_frame(width, height, app.camera);
        app.renderer.draw_ground();
        draw_world(app.renderer, app.simulation.world(), app.timestep.alpha());
        draw_debug(app.renderer, app.simulation.world(), app.timestep.alpha(), app.debug_view);
        app.renderer.end_frame();
        IMPULSE_GL_CHECK(ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData()));
    }
    glfwSwapBuffers(window);
}

int run() {
    glfwSetErrorCallback(on_glfw_error);
    if (glfwInit() == GLFW_FALSE) {
        return EXIT_FAILURE;
    }
    const GlfwTerminator terminator;

    const WindowPtr window = create_window();
    if (window == nullptr) {
        return EXIT_FAILURE;
    }
    glfwMakeContextCurrent(window.get());
    if (gladLoadGL(glfwGetProcAddress) == 0) {
        std::fprintf(stderr, "Failed to load the OpenGL functions\n");
        return EXIT_FAILURE;
    }
    glfwSwapInterval(1);

    const GlInfo gl{.version = gl_string(GL_VERSION),
                    .renderer = gl_string(GL_RENDERER),
                    .glsl_version = gl_string(GL_SHADING_LANGUAGE_VERSION)};
    std::printf("Impulse: %s, %s, %s, OpenGL %s\n", build_architecture, build_compiler, build_type,
                gl.version);

    const ImGuiSession imgui(window.get());
    App app;
    glfwPollEvents(); // shows the window, which takes long enough to look like a slow frame
    app.last_frame_time = glfwGetTime();
    while (glfwWindowShouldClose(window.get()) == GLFW_FALSE) {
        glfwPollEvents();
        run_frame(window.get(), gl, app);
    }
    return EXIT_SUCCESS;
}

} // namespace
} // namespace impulse::app

int main() {
    try {
        return impulse::app::run();
    } catch (const std::exception& error) {
        std::fprintf(stderr, "Impulse stopped: %s\n", error.what());
        return EXIT_FAILURE;
    }
}
