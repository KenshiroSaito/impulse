#include "app/build_info.hpp"
#include "render/gl_check.hpp"

#include <glad/gl.h>

#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>

#include <cstdio>
#include <cstdlib>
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
    return WindowPtr{glfwCreateWindow(initial_width, initial_height, "Impulse", nullptr, nullptr)};
}

void draw_panel(GLFWwindow* window, const GlInfo& gl) {
    ImGui::SetNextWindowPos(ImVec2(16.0F, 16.0F), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(440.0F, 0.0F), ImGuiCond_FirstUseEver);
    if (ImGui::Begin("Impulse")) {
        ImGui::Text("%.1f FPS", static_cast<double>(ImGui::GetIO().Framerate));
        if (ImGui::CollapsingHeader("Build", ImGuiTreeNodeFlags_DefaultOpen)) {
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

void render_frame(GLFWwindow* window, const GlInfo& gl) {
    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();
    draw_panel(window, gl);
    ImGui::Render();

    // The framebuffer is larger than the window on Retina displays.
    int width = 0;
    int height = 0;
    glfwGetFramebufferSize(window, &width, &height);
    IMPULSE_GL_CHECK(glViewport(0, 0, width, height));
    IMPULSE_GL_CHECK(glClearColor(0.10F, 0.12F, 0.15F, 1.0F));
    IMPULSE_GL_CHECK(glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT));
    IMPULSE_GL_CHECK(ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData()));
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
    while (glfwWindowShouldClose(window.get()) == GLFW_FALSE) {
        glfwPollEvents();
        render_frame(window.get(), gl);
    }
    return EXIT_SUCCESS;
}

} // namespace
} // namespace impulse::app

int main() {
    return impulse::app::run();
}
