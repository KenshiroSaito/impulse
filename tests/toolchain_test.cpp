#include <catch2/catch_test_macros.hpp>

#include <limits>

TEST_CASE("The toolchain matches what the simulation assumes", "[toolchain]") {
    using Limits = std::numeric_limits<float>;
    // IEEE 754 binary32
    CHECK(Limits::is_iec559);
    CHECK(Limits::radix == 2);
    CHECK(Limits::digits == 24);
    CHECK(Limits::max_exponent == 128);

#if defined(__APPLE__)
#if defined(__aarch64__)
    constexpr bool is_arm64 = true;
#else
    constexpr bool is_arm64 = false;
#endif
    CHECK(is_arm64);
#endif
}
