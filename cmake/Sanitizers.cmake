# Included before the dependencies so that they are instrumented too. Mixing instrumented and
# uninstrumented code gives false container-overflow reports.
option(IMPULSE_SANITIZE "Build everything with AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

if(IMPULSE_SANITIZE)
  add_compile_options(
    -fsanitize=address,undefined
    -fno-sanitize-recover=all # a report makes the test fail
    -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()
