#include "render/shader.hpp"

#include "render/gl_check.hpp"

#include <cstddef>
#include <stdexcept>
#include <string>

namespace impulse::render {

namespace {

/// Deletes the shader object at the end of the scope. The linked program does not need it.
class ShaderStage {
public:
    ShaderStage(GLenum type, const char* source) : id_(IMPULSE_GL_CHECK(glCreateShader(type))) {
        IMPULSE_GL_CHECK(glShaderSource(id_, 1, &source, nullptr));
        IMPULSE_GL_CHECK(glCompileShader(id_));
    }
    ~ShaderStage() { IMPULSE_GL_CHECK(glDeleteShader(id_)); }
    ShaderStage(const ShaderStage&) = delete;
    ShaderStage& operator=(const ShaderStage&) = delete;
    ShaderStage(ShaderStage&&) = delete;
    ShaderStage& operator=(ShaderStage&&) = delete;

    [[nodiscard]] GLuint id() const { return id_; }

    void require_compiled() const {
        GLint compiled = GL_FALSE;
        IMPULSE_GL_CHECK(glGetShaderiv(id_, GL_COMPILE_STATUS, &compiled));
        if (compiled == GL_FALSE) {
            GLint size = 0;
            IMPULSE_GL_CHECK(glGetShaderiv(id_, GL_INFO_LOG_LENGTH, &size));
            std::string log(static_cast<std::size_t>(size), '\0');
            IMPULSE_GL_CHECK(glGetShaderInfoLog(id_, size, nullptr, log.data()));
            throw std::runtime_error("A shader does not compile:\n" + log);
        }
    }

private:
    GLuint id_;
};

} // namespace

Shader::Shader(const char* vertex_source, const char* fragment_source) {
    const ShaderStage vertex(GL_VERTEX_SHADER, vertex_source);
    const ShaderStage fragment(GL_FRAGMENT_SHADER, fragment_source);
    vertex.require_compiled();
    fragment.require_compiled();

    program_ = IMPULSE_GL_CHECK(glCreateProgram());
    IMPULSE_GL_CHECK(glAttachShader(program_, vertex.id()));
    IMPULSE_GL_CHECK(glAttachShader(program_, fragment.id()));
    IMPULSE_GL_CHECK(glLinkProgram(program_));
    IMPULSE_GL_CHECK(glDetachShader(program_, vertex.id()));
    IMPULSE_GL_CHECK(glDetachShader(program_, fragment.id()));

    GLint linked = GL_FALSE;
    IMPULSE_GL_CHECK(glGetProgramiv(program_, GL_LINK_STATUS, &linked));
    if (linked == GL_FALSE) {
        GLint size = 0;
        IMPULSE_GL_CHECK(glGetProgramiv(program_, GL_INFO_LOG_LENGTH, &size));
        std::string log(static_cast<std::size_t>(size), '\0');
        IMPULSE_GL_CHECK(glGetProgramInfoLog(program_, size, nullptr, log.data()));
        IMPULSE_GL_CHECK(glDeleteProgram(program_));
        throw std::runtime_error("A shader program does not link:\n" + log);
    }
}

Shader::~Shader() {
    IMPULSE_GL_CHECK(glDeleteProgram(program_));
}

void Shader::use() const {
    IMPULSE_GL_CHECK(glUseProgram(program_));
}

GLint Shader::uniform(const char* name) const {
    const GLint location = IMPULSE_GL_CHECK(glGetUniformLocation(program_, name));
    if (location < 0) {
        throw std::runtime_error(std::string("The shader has no active uniform named ") + name);
    }
    return location;
}

void set_uniform(GLint location, bool value) {
    IMPULSE_GL_CHECK(glUniform1i(location, value ? 1 : 0));
}

void set_uniform(GLint location, const math::Vec3& value) {
    IMPULSE_GL_CHECK(glUniform3f(location, value.x, value.y, value.z));
}

void set_uniform(GLint location, const math::Mat3& value) {
    IMPULSE_GL_CHECK(glUniformMatrix3fv(location, 1, GL_FALSE, value.elements.data()));
}

void set_uniform(GLint location, const math::Mat4& value) {
    IMPULSE_GL_CHECK(glUniformMatrix4fv(location, 1, GL_FALSE, value.data()));
}

} // namespace impulse::render
