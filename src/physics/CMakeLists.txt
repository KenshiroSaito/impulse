add_library(impulse_physics STATIC
  aabb_tree.cpp aabb_tree.hpp
  box_collision.cpp
  broad_phase.cpp broad_phase.hpp
  collision.cpp collision.hpp
  contact_solver.cpp contact_solver.hpp
  fixed_timestep.cpp fixed_timestep.hpp
  islands.cpp islands.hpp
  plane.hpp
  raycast.cpp raycast.hpp
  rigid_body.cpp rigid_body.hpp
  rolling_stats.hpp
  simulation.cpp simulation.hpp
  spawn.cpp spawn.hpp
  step_times.hpp
  world.cpp world.hpp)
impulse_configure_target(impulse_physics)
target_link_libraries(impulse_physics PUBLIC impulse_math)
