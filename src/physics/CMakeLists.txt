add_library(impulse_physics STATIC
  collision.cpp collision.hpp
  contact_solver.cpp contact_solver.hpp
  fixed_timestep.cpp fixed_timestep.hpp
  plane.hpp
  rigid_body.cpp rigid_body.hpp
  simulation.cpp simulation.hpp
  world.cpp world.hpp)
impulse_configure_target(impulse_physics)
target_link_libraries(impulse_physics PUBLIC impulse_math)
