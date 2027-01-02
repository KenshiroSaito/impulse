cmake_minimum_required(VERSION 3.25)
project(impulse VERSION 0.1.0 LANGUAGES C CXX) # C is for glad and GLFW

list(APPEND CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/cmake")
include(ArchitectureCheck)
include(Sanitizers)
include(ClangTidy)
include(Warnings)
include(Dependencies)

enable_testing()
add_subdirectory(src/math)
add_subdirectory(src/physics)
add_subdirectory(src/render)
add_subdirectory(src/app)
add_subdirectory(bench)
add_subdirectory(tests)
