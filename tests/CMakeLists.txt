add_executable(impulse_tests
  math/aabb_test.cpp
  math/fly_camera_test.cpp
  math/mat3_test.cpp
  math/mat4_test.cpp
  math/math_test_support.hpp
  math/mesh_data_test.cpp
  math/projection_zero_to_one_test.cpp
  math/quaternion_test.cpp
  math/shadow_view_test.cpp
  math/transform_test.cpp
  math/vec3_test.cpp
  physics/aabb_tree_test.cpp
  physics/box_collision_test.cpp
  physics/box_world_test.cpp
  physics/broad_phase_test.cpp
  physics/collision_test.cpp
  physics/contact_solver_test.cpp
  physics/fixed_timestep_test.cpp
  physics/physics_test_support.hpp
  physics/raycast_test.cpp
  physics/rigid_body_test.cpp
  physics/rolling_stats_test.cpp
  physics/simulation_test.cpp
  physics/sleep_test.cpp
  physics/spawn_test.cpp
  physics/world_test.cpp
  toolchain_test.cpp)
impulse_configure_target(impulse_tests)
target_link_libraries(impulse_tests PRIVATE impulse_physics Catch2::Catch2WithMain glm::glm)

list(APPEND CMAKE_MODULE_PATH "${catch2_SOURCE_DIR}/extras")
include(Catch)
catch_discover_tests(impulse_tests DISCOVERY_MODE PRE_TEST)
