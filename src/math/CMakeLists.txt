add_library(impulse_math STATIC
  aabb.hpp
  fly_camera.cpp fly_camera.hpp
  mat3.cpp mat3.hpp
  mat4.cpp mat4.hpp
  mesh_data.cpp mesh_data.hpp
  quaternion.cpp quaternion.hpp
  shadow_view.cpp shadow_view.hpp
  transform.cpp transform.hpp
  vec3.hpp)
impulse_configure_target(impulse_math)
target_include_directories(impulse_math PUBLIC "${PROJECT_SOURCE_DIR}/src")
