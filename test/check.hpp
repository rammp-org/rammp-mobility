#pragma once

#include <doctest/doctest.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <source_location>
#include <string>
#include <type_traits>

#include "rammp_math/math.hpp"

/**
 * doctest's checks with what is expected said in words, before the value: the
 * tests of the control laws make most of their checks in loops, over many
 * robots and frame rates, where the words say which one failed. Each gives back
 * whether it held, for a test that cannot go on without it.
 */
namespace rammp::test {

using Where = std::source_location;

inline bool report(const std::string &what, bool ok, const Where &at,
                   const std::string &found = {}) {
  if (ok) {
    CHECK_UNARY(ok); // counted
  } else {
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

/// @brief What a run measured, for whoever tunes the law: shown with
/// RAMMP_TEST_NOTES set.
inline void note(const std::string &what) {
  static const bool shown = std::getenv("RAMMP_TEST_NOTES") != nullptr;
  if (shown) {
    std::printf("%s\n", what.c_str());
  }
}

inline const char *raw(const std::string &s) { return s.c_str(); }
template <typename T>
  requires std::is_arithmetic_v<T> || std::is_pointer_v<T>
T raw(T value) {
  return value;
}

/// @brief A string, printf's way.
template <typename... Args> std::string text(const char *format, const Args &...args) {
  const int size = std::snprintf(nullptr, 0, format, raw(args)...);
  std::string out(static_cast<std::size_t>(size), '\0');
  std::snprintf(out.data(), out.size() + 1, format, raw(args)...);
  return out;
}

} // namespace rammp::test
