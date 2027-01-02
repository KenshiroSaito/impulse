#include "render/shadow_map.hpp"

#include "render/gl_check.hpp"

#include <array>
#include <stdexcept>

namespace impulse::render {

ShadowMap::ShadowMap(int resolution) : resolution_(resolution) {
    IMPULSE_GL_CHECK(glGenTextures(1, &texture_));
    IMPULSE_GL_CHECK(glBindTexture(GL_TEXTURE_2D, texture_));
    IMPULSE_GL_CHECK(glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, resolution, resolution, 0,
                                  GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, nullptr));
    // Each lookup compares four texels and blends the results.
    IMPULSE_GL_CHECK(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR));
    IMPULSE_GL_CHECK(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR));
    IMPULSE_GL_CHECK(
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE));
    IMPULSE_GL_CHECK(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL));
    // Nothing outside the map casts a shadow.
    constexpr std::array farthest{1.0F, 1.0F, 1.0F, 1.0F};
    IMPULSE_GL_CHECK(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_BORDER));
    IMPULSE_GL_CHECK(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_BORDER));
    IMPULSE_GL_CHECK(glTexParameterfv(GL_TEXTURE_2D, GL_TEXTURE_BORDER_COLOR, farthest.data()));

    IMPULSE_GL_CHECK(glGenFramebuffers(1, &framebuffer_));
    IMPULSE_GL_CHECK(glBindFramebuffer(GL_FRAMEBUFFER, framebuffer_));
    IMPULSE_GL_CHECK(
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, texture_, 0));
    IMPULSE_GL_CHECK(glDrawBuffer(GL_NONE));
    IMPULSE_GL_CHECK(glReadBuffer(GL_NONE));
    const GLenum status = IMPULSE_GL_CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER));
    end();
    if (status != GL_FRAMEBUFFER_COMPLETE) {
        IMPULSE_GL_CHECK(glDeleteFramebuffers(1, &framebuffer_));
        IMPULSE_GL_CHECK(glDeleteTextures(1, &texture_));
        throw std::runtime_error("The driver does not support the shadow map");
    }
}

ShadowMap::~ShadowMap() {
    IMPULSE_GL_CHECK(glDeleteFramebuffers(1, &framebuffer_));
    IMPULSE_GL_CHECK(glDeleteTextures(1, &texture_));
}

void ShadowMap::begin() const {
    IMPULSE_GL_CHECK(glBindFramebuffer(GL_FRAMEBUFFER, framebuffer_));
    IMPULSE_GL_CHECK(glViewport(0, 0, resolution_, resolution_));
    IMPULSE_GL_CHECK(glClear(GL_DEPTH_BUFFER_BIT));
}

void ShadowMap::end() const {
    IMPULSE_GL_CHECK(glBindFramebuffer(GL_FRAMEBUFFER, 0));
}

void ShadowMap::bind() const {
    IMPULSE_GL_CHECK(glActiveTexture(GL_TEXTURE0));
    IMPULSE_GL_CHECK(glBindTexture(GL_TEXTURE_2D, texture_));
}

} // namespace impulse::render
