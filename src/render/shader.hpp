#pragma once

#include "math/mat3.hpp"
#include "math/mat4.hpp"
#include "math/vec3.hpp"

#include <glad/gl.h>

namespace impulse::render {

/// A linked shader program. Needs a current OpenGL context for its whole lifetime.
class Shader {
public:
    /// Throws std::runtime_error with the driver's log if the sources do not compile and link.
    Shader(const char* vertex_source, const char* fragment_source);
    ~Shader();
    Shader(const Shader&) = delete;
    Shader& operator=(const Shader&) = delete;
    Shader(Shader&&) = delete;
    Shader& operator=(Shader&&) = delete;

    void use() const;

    /// Throws std::runtime_error if the program has no such active uniform.
    [[nodiscard]] GLint uniform(const char* name) const;

private:
    GLuint program_ = 0;
};

// These set a uniform of the shader in use.
void set_uniform(GLint location, bool value);
void set_uniform(GLint location, const math::Vec3& value);
void set_uniform(GLint location, const math::Mat3& value);
void set_uniform(GLint location, const math::Mat4& value);

} // namespace impulse::render
