add_library(impulse_render STATIC gl_check.cpp gl_check.hpp)
impulse_configure_target(impulse_render)
target_include_directories(impulse_render PUBLIC "${PROJECT_SOURCE_DIR}/src")
target_link_libraries(impulse_render PUBLIC glad glfw)
target_compile_definitions(impulse_render PUBLIC
  GLFW_INCLUDE_NONE # glad provides the OpenGL declarations
  IMPULSE_GL_CHECK_ENABLED=$<CONFIG:Debug>)
