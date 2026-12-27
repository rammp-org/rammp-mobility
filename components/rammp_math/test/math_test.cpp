#include <limits>

#include "check.hpp"
#include "rammp_math/math.hpp"

using namespace rammp;
using rammp::test::check;
using rammp::test::check_equal;

// Catches: std::max's order (which gives back the reading that is none), or a clamp that lets one
// through: a sensor's nan would reach a leg's command.
TEST_CASE("Math.WhatIsNotANumber") {
  const Real nan = std::numeric_limits<Real>::quiet_NaN();
#ifndef RAMMP_TEST_FAST_MATH // (a compiler may then take either)
  check_equal("max: the limit", max(nan, Real(2)), Real(2));
  check_equal("min: the limit", min(nan, Real(2)), Real(2));
  check("max: the second is none", !is_finite(max(Real(2), nan)));
  check_equal("clamp: the upper bound", clamp(nan, Real(-1), Real(3)), Real(3));
#endif
  const Real infinite = std::numeric_limits<Real>::infinity();
  check("not a number, nor infinite",
        !is_finite(nan) && !is_finite(infinite) && !is_finite(-infinite));
  check("the largest and the least are finite",
        is_finite(std::numeric_limits<Real>::max()) &&
            is_finite(-std::numeric_limits<Real>::denorm_min()));
  check("a vector with one is not finite", !is_finite(Vec2(1, nan)));
  check("a vector without is", is_finite(Vec3(1, 2, 3)));
}

// Catches: a length rounded another way than sqrt(x^2 + y^2): a run would no longer repeat.
TEST_CASE("Math.Vectors") {
  const Vec2 v(Real(0.1), Real(0.7));
  check("length is the root of the squares", length(v) == std::sqrt(v.x() * v.x() + v.y() * v.y()));
  check_equal("unit", length(unit(v)), Real(1), 1e-6);
  check("too short for a direction", unit(Vec2(Real(1e-6), 0)) == Vec2{});
  check_equal("cross: +Y is to x's left", cross(Vec2(1, 0), Vec2(0, 1)), Real(1));
  check("xy", xy(Vec3(1, 2, 3)) == Vec2(1, 2));
  check("nearly equal, each axis on its own",
        nearly_equal(Vec2(1, 1), Vec2(Real(1.09), Real(0.91)), Real(0.1)));
}

// Catches: halves rounded to even, or an arc sine of a ratio just past 1.
TEST_CASE("Math.Numbers") {
  check_equal("half goes up", round_to_int(Real(2.5)), 3);
  check_equal("... below zero too", round_to_int(Real(-2.5)), -2);
  check_equal("ceil", ceil_to_int(Real(2.01)), 3);
  check_equal("asin past 1", rad_to_deg(rammp::asin(Real(1.0000001))), Real(90), 1e-4);
  check_equal("sign", sign(Real(-3)), Real(-1));
  check_equal("sign of nothing", sign(Real(0)), Real(0));
  check_equal("there and back", rad_to_deg(deg_to_rad(Real(37))), Real(37), 1e-5);
}
