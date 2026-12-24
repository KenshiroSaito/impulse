add_executable(impulse_tests toolchain_test.cpp)
impulse_configure_target(impulse_tests)
target_link_libraries(impulse_tests PRIVATE Catch2::Catch2WithMain glm::glm)

list(APPEND CMAKE_MODULE_PATH "${catch2_SOURCE_DIR}/extras")
include(Catch)
catch_discover_tests(impulse_tests DISCOVERY_MODE PRE_TEST)
