#pragma once

#include <source_location>

namespace impulse::render {

/// Prints every pending OpenGL error to stderr. Returns true if there was none.
bool report_gl_errors(const char* expression, const std::source_location& location);

/// Reports the OpenGL errors raised during its lifetime. Use it through IMPULSE_GL_CHECK.
class GlErrorScope {
public:
    explicit GlErrorScope(const char* expression,
                          std::source_location location = std::source_location::current())
        : expression_(expression), location_(location) {}
    ~GlErrorScope() { report_gl_errors(expression_, location_); }

    GlErrorScope(const GlErrorScope&) = delete;
    GlErrorScope& operator=(const GlErrorScope&) = delete;
    GlErrorScope(GlErrorScope&&) = delete;
    GlErrorScope& operator=(GlErrorScope&&) = delete;

private:
    const char* expression_;
    std::source_location location_;
};

} // namespace impulse::render

/// Wraps one OpenGL call and yields its value. OpenGL 4.1 has no debug output, so debug builds call
/// glGetError after the call; other builds make the plain call.
#if IMPULSE_GL_CHECK_ENABLED
#define IMPULSE_GL_CHECK(expression)                                                               \
    [&]() -> decltype(auto) {                                                                      \
        const ::impulse::render::GlErrorScope impulse_gl_error_scope{#expression};                 \
        return expression;                                                                         \
    }()
#else
#define IMPULSE_GL_CHECK(expression) expression
#endif
