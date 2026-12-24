# Stops the configuration when an Apple Silicon Mac would produce anything but arm64 binaries.
#
# A CMake running under Rosetta reports an x86_64 host, so this asks the compiler what it really
# targets instead of trusting CMake variables. hw.optional.arm64 is 1 even under Rosetta.
if(NOT APPLE)
  return()
endif()

execute_process(
  COMMAND /usr/sbin/sysctl -n hw.optional.arm64
  OUTPUT_VARIABLE impulse_host_is_arm64
  OUTPUT_STRIP_TRAILING_WHITESPACE
  ERROR_QUIET)
if(NOT impulse_host_is_arm64 STREQUAL "1")
  return()
endif()

if(CMAKE_OSX_ARCHITECTURES AND NOT CMAKE_OSX_ARCHITECTURES STREQUAL "arm64")
  message(FATAL_ERROR
    "Impulse must be built for arm64 on Apple Silicon, "
    "but CMAKE_OSX_ARCHITECTURES is '${CMAKE_OSX_ARCHITECTURES}'.")
endif()

include(CheckCXXSourceCompiles)
check_cxx_source_compiles("
  #if !defined(__aarch64__)
  #error not arm64
  #endif
  int main() { return 0; }"
  IMPULSE_TARGETS_ARM64)

if(NOT IMPULSE_TARGETS_ARM64)
  message(FATAL_ERROR
    "The compiler does not target arm64 on this Apple Silicon Mac. "
    "The usual cause is an x86_64 CMake, Ninja or shell running under Rosetta.\n"
    "  CMake in use: ${CMAKE_COMMAND}\n"
    "Use the tools in .venv (see README.md), delete this build directory and configure again.")
endif()
