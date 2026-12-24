# Sets IMPULSE_CLANG_TIDY_COMMAND, which impulse_configure_target() applies to our own targets only.
option(IMPULSE_CLANG_TIDY "Run clang-tidy on the project's own targets while building" OFF)

if(IMPULSE_CLANG_TIDY)
  find_program(IMPULSE_CLANG_TIDY_EXECUTABLE clang-tidy
    HINTS "${PROJECT_SOURCE_DIR}/.venv/bin" /opt/homebrew/opt/llvm/bin
    REQUIRED)
  set(IMPULSE_CLANG_TIDY_COMMAND
    "${IMPULSE_CLANG_TIDY_EXECUTABLE}"
    "--warnings-as-errors=*"
    "--header-filter=^${PROJECT_SOURCE_DIR}/(src|tests)/")

  if(APPLE)
    # Apple's clang finds the SDK by itself; an upstream clang-tidy has to be told.
    execute_process(
      COMMAND xcrun --show-sdk-path
      OUTPUT_VARIABLE impulse_sdk_path
      OUTPUT_STRIP_TRAILING_WHITESPACE
      COMMAND_ERROR_IS_FATAL ANY)
    list(APPEND IMPULSE_CLANG_TIDY_COMMAND "--extra-arg=-isysroot${impulse_sdk_path}")
  endif()
endif()
