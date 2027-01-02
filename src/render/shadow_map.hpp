#pragma once

#include <glad/gl.h>

namespace impulse::render {

/// A square depth texture that the scene is drawn into from the light. Needs a current OpenGL
/// context for its whole lifetime.
class ShadowMap {
public:
    explicit ShadowMap(int resolution);
    ~ShadowMap();
    ShadowMap(const ShadowMap&) = delete;
    ShadowMap& operator=(const ShadowMap&) = delete;
    ShadowMap(ShadowMap&&) = delete;
    ShadowMap& operator=(ShadowMap&&) = delete;

    [[nodiscard]] int resolution() const { return resolution_; }

    /// Clears the texture and directs the following draw calls to it.
    void begin() const;
    /// Directs the following draw calls to the window again. The viewport stays as it is.
    void end() const;

    /// Makes the texture available to a sampler2DShadow at texture unit 0.
    void bind() const;

private:
    int resolution_;
    GLuint texture_ = 0;
    GLuint framebuffer_ = 0;
};

} // namespace impulse::render
