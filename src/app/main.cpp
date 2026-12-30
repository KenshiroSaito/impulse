#include "app/build_info.hpp"
#include "app/camera_controls.hpp"
#include "app/panel.hpp"
#include "app/pushing.hpp"
#include "app/scene.hpp"
#include "math/fly_camera.hpp"
#include "physics/fixed_timestep.hpp"
#include "physics/rolling_stats.hpp"
#include "physics/simulation.hpp"
#include "render/gl_check.hpp"
#include "render/renderer.hpp"

#include <glad/gl.h>

#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>

#include <chrono>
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
    Panel panel;
    physics::RollingStats step_milliseconds;
    double last_frame_time = 0.0;
    double slowed_until = 0.0;
};

void run_steps(App& app, int count) {
    using Clock = std::chrono::steady_clock;
    for (int i = 0; i < count; ++i) {
        const Clock::time_point start = Clock::now();
        app.simulation.step();
        app.step_milliseconds.add(
            std::chrono::duration<float, std::milli>(Clock::now() - start).count());
    }
}

void simulate(App& app, double frame_seconds) {
    app.simulation.apply_commands();
    app.timestep.set_step(app.simulation.world().settings().time_step);
    if (app.panel.paused()) {
        run_steps(app, app.panel.take_step_request() ? 1 : 0);
        return;
    }
    run_steps(app, app.timestep.advance(frame_seconds));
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
    push_clicked_body(app.camera, app.simulation);
    app.panel.draw(window, gl,
                   {.step_milliseconds = app.step_milliseconds, .slowed = now < app.slowed_until},
                   app.simulation);
    ImGui::Render();

    // In pixels: larger than the window on Retina displays, and zero while it is minimised.
    int width = 0;
    int height = 0;
    glfwGetFramebufferSize(window, &width, &height);
    if (width > 0 && height > 0) {
        const physics::World& world = app.simulation.world();
        app.renderer.begin_frame(width, height, app.camera);
        draw_world(app.renderer, world, app.timestep.alpha(), app.panel.debug_view());
        draw_debug(app.renderer, world, app.timestep.alpha(), app.panel.debug_view());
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
