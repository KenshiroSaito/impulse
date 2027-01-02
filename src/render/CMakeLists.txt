include(EmbedShaders)
impulse_embed_shaders("${CMAKE_CURRENT_BINARY_DIR}/generated/render/shader_sources.hpp"
  "${PROJECT_SOURCE_DIR}/shaders/lit.vert"
  "${PROJECT_SOURCE_DIR}/shaders/lit.frag"
  "${PROJECT_SOURCE_DIR}/shaders/shadow.frag"
  "${PROJECT_SOURCE_DIR}/shaders/line.vert"
  "${PROJECT_SOURCE_DIR}/shaders/line.frag")

add_library(impulse_render STATIC
  gl_check.cpp gl_check.hpp
  line_batch.cpp line_batch.hpp
  mesh_batch.cpp mesh_batch.hpp
  renderer.cpp renderer.hpp
  shader.cpp shader.hpp
  shadow_map.cpp shadow_map.hpp
  vertex_attribute.hpp)
impulse_configure_target(impulse_render)
target_include_directories(impulse_render
  PUBLIC "${PROJECT_SOURCE_DIR}/src"
  PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/generated")
target_link_libraries(impulse_render PUBLIC impulse_math glad glfw)
target_compile_definitions(impulse_render PUBLIC
  GLFW_INCLUDE_NONE # glad provides the OpenGL declarations
  IMPULSE_GL_CHECK_ENABLED=$<CONFIG:Debug>)
