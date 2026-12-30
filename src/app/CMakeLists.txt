if(IMPULSE_SANITIZE)
  set(IMPULSE_SANITIZERS "address, undefined")
else()
  set(IMPULSE_SANITIZERS "none")
endif()
configure_file(build_info.hpp.in generated/app/build_info.hpp @ONLY)

add_executable(impulse
  camera_controls.cpp camera_controls.hpp
  main.cpp
  panel.cpp panel.hpp
  pushing.cpp pushing.hpp
  scene.cpp scene.hpp)
impulse_configure_target(impulse)
target_include_directories(impulse PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/generated")
target_link_libraries(impulse PRIVATE impulse_physics impulse_render imgui)
