#pragma once

#include <bit>
#include <cstdint>
#include <doctest/doctest.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <source_location>
#include <string>
#include <type_traits>

#include "rammp_math/math.hpp"

#include "rammp_support/text.hpp"

/**
 * doctest's checks with what is expected said in words, before the value: the
 * tests of the control laws make most of their checks in loops, over many
 * robots and frame rates, where the words say which one failed. Each gives back
 * whether it held, for a test that cannot go on without it.
 */
namespace rammp::test {

using Where = std::source_location;

/// @brief The test case a check failed in last.
inline const void *&failed_in() {
  static const void *test = nullptr;
  return test;
}
/// @brief A check of this test case has failed: what to print more for.
inline bool failing() {
  return failed_in() && failed_in() == doctest::getContextOptions()->currentTest;
}

inline bool report(const std::string &what, bool ok, const Where &at,
                   const std::string &found = {}) {
  if (ok) {
    CHECK_UNARY(ok); // counted
  } else {
    failed_in() = doctest::getContextOptions()->currentTest;
    ADD_FAIL_CHECK_AT(at.file_name(), static_cast<int>(at.line()), what << found);
  }
  return ok;
}

inline bool check(const std::string &what, bool ok, const Where &at = Where::current()) {
  return report(what, ok, at);
}
inline bool check_not(const std::string &what, bool wrong, const Where &at = Where::current()) {
  return report(what, !wrong, at);
}
inline void fail(const std::string &what, const Where &at = Where::current()) {
  report(what, false, at);
}
inline bool check_there(const std::string &what, const void *pointer,
                        const Where &at = Where::current()) {
  return report(what, pointer != nullptr, at);
}

/**
 * @brief How far a number the law makes may be off what it should be exactly: tolerance with
 *        double, and with float no less than coarse. An acceleration is made of the difference of
 *        two differences, over a tick each: float leaves it a hundred times coarser than an angle.
 */
constexpr double slack(double tolerance, double coarse = 2e-3) {
  return std::is_same_v<Real, float> && tolerance < coarse ? coarse : tolerance;
}
constexpr double kCoarseAccel = 0.05;

/// @brief The numbers are within tolerance.
template <typename A, typename B>
  requires(std::is_floating_point_v<A> || std::is_floating_point_v<B>)
bool check_equal(const std::string &what, A actual, B expected, double tolerance = 1e-4,
                 const Where &at = Where::current()) {
  const double a = static_cast<double>(actual), b = static_cast<double>(expected);
  const bool ok = a == b || std::abs(a - b) <= slack(tolerance);
  char found[96];
  std::snprintf(found, sizeof(found), ": %.9g, not %.9g (+-%.3g)", a, b, slack(tolerance));
  return report(what, ok, at, found);
}
template <typename A, typename B>
  requires(!std::is_floating_point_v<A> && !std::is_floating_point_v<B>)
bool check_equal(const std::string &what, const A &actual, const B &expected,
                 const Where &at = Where::current()) {
  return report(what, actual == expected, at);
}

/// The value, which the compiler cannot reckon with beforehand.
template <typename T> T at_run_time(const T &value) {
  const volatile T &read = value;
  return read;
}

/// Not a number, and past the largest, as a sensor's driver may leave them in memory. (Made of
/// their bits: with fast math std::numeric_limits' own is nothing at all to Clang 19 and later.)
template <typename T> T nan_reading() {
  if constexpr (sizeof(T) == 4) {
    return std::bit_cast<T>(at_run_time(std::uint32_t{0x7fc00000u}));
  } else {
    return std::bit_cast<T>(at_run_time(std::uint64_t{0x7ff8000000000000u}));
  }
}
template <typename T> T infinite_reading() {
  if constexpr (sizeof(T) == 4) {
    return std::bit_cast<T>(at_run_time(std::uint32_t{0x7f800000u}));
  } else {
    return std::bit_cast<T>(at_run_time(std::uint64_t{0x7ff0000000000000u}));
  }
}

/// @brief What a run measured, for whoever tunes the law: shown with
/// RAMMP_TEST_NOTES set.
inline void note(const std::string &what) {
  static const bool shown = std::getenv("RAMMP_TEST_NOTES") != nullptr;
  if (shown) {
    std::printf("%s\n", what.c_str());
  }
}

using rammp::text;

} // namespace rammp::test
