add_executable(impulse_bench main.cpp)
impulse_configure_target(impulse_bench)
target_link_libraries(impulse_bench PRIVATE impulse_physics)

# Checks that the scenarios run, not how fast they are.
add_test(NAME impulse_bench COMMAND impulse_bench --quick)
