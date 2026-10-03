#pragma once

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

namespace ackermann_test {

inline int checks = 0;

inline void check(bool condition, const char* expression, int line) {
    ++checks;
    if (!condition) {
        std::fprintf(stderr, "FAIL line %d: %s\n", line, expression);
        std::exit(EXIT_FAILURE);
    }
}

inline void near(double actual, double expected, double tolerance = 2e-6) {
    check(std::isfinite(actual), "finite actual", __LINE__);
    check(std::abs(actual - expected) <= tolerance * (1.0 + std::abs(expected)),
          "independent expected value", __LINE__);
}

inline constexpr float max = std::numeric_limits<float>::max();
inline constexpr float tiny = std::numeric_limits<float>::denorm_min();
inline constexpr float inf = std::numeric_limits<float>::infinity();
inline constexpr float quiet_nan = std::numeric_limits<float>::quiet_NaN();

} // namespace ackermann_test

#define CHECK(expression) ::ackermann_test::check(bool(expression), #expression, __LINE__)
