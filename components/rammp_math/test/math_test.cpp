#include <cstdint>
#include <limits>

#include "check.hpp"
#include "rammp_math/math.hpp"
#include "rammp_math/random.hpp"

using namespace rammp;
using rammp::test::check;
using rammp::test::check_equal;

// Catches: std::max's order (which gives back the reading that is none), or a clamp that lets one
// through: a sensor's nan would reach a leg's command.
TEST_CASE("Math.WhatIsNotANumber") {
  const Real nan = test::nan_reading<Real>();
#ifndef RAMMP_TEST_FAST_MATH // (a compiler may then take either)
  check_equal("max: the limit", max(nan, Real(2)), Real(2));
  check_equal("min: the limit", min(nan, Real(2)), Real(2));
  check("max: the second is none", !is_finite(max(Real(2), nan)));
  check_equal("clamp: the upper bound", clamp(nan, Real(-1), Real(3)), Real(3));
#endif
  const Real infinite = test::infinite_reading<Real>();
  check("not a number, nor infinite",
        !is_finite(nan) && !is_finite(infinite) && !is_finite(-infinite));
  check("the largest and the least are finite",
        is_finite(std::numeric_limits<Real>::max()) &&
            is_finite(-std::numeric_limits<Real>::denorm_min()));
  check("a vector with one is not finite", !is_finite(Vec2(1, nan)));
  check("a vector without is", is_finite(Vec3(1, 2, 3)));
  // Catches: a compiler that takes what comes of the arithmetic to be a number, whatever its bits.
  const Real none = test::at_run_time(Real(0)), nothing = test::at_run_time(Real(0));
  check("what a division by nothing gives",
        !is_finite(Real(1) / nothing) && !is_finite(none / nothing));
  static_assert(is_finite(1.0) && is_finite(-1.0f));
}

// Catches: an angle that is none, or a large one, unwound a turn at a time for ever.
TEST_CASE("Math.UnwindRadians") {
  const double turn = 2.0 * std::numbers::pi;
  check_equal("within half a turn", unwind_radians(3.0), 3.0, 0.0);
  check_equal("a turn on", unwind_radians(3.0 + turn), 3.0, 1e-12);
  check_equal("two back", unwind_radians(-3.0 - 2.0 * turn), -3.0, 1e-12);
  check_equal("a million on", unwind_radians(1.0 + 1e6 * turn), 1.0, 1e-8);
  check_equal("a million back", unwind_radians(-1.0 - 1e6 * turn), -1.0, 1e-8);
  check("too many to tell", abs(unwind_radians(1e17)) <= std::numbers::pi);
  check("the largest there is", abs(unwind_radians(std::numeric_limits<float>::max())) < 3.2f);
  check("none is none", !is_finite(unwind_radians(test::infinite_reading<double>())) &&
                            !is_finite(unwind_radians(test::nan_reading<double>())));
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

// Catches: a direction that is none taken for one too short to have any: an attitude that was lost
// read as exactly the one planned.
TEST_CASE("Math.UnitOfWhatIsNoNumber") {
#ifndef RAMMP_TEST_FAST_MATH // (a compiler may then take it for either)
  const Real nan = test::nan_reading<Real>();
  check("in the plane", !is_finite(unit(Vec2(nan, 1))));
  check("in space", !is_finite(unit(Vec3(0, nan, 1))));
#endif
}

// Catches: another sequence than Unreal's FRandomStream (what is fitted to a terrain there would
// change), or a number out of its range.
TEST_CASE("Math.Random") {
  Random random(0x5eed);
  int low = 100, high = -100;
  std::uint64_t all = 0;
  for (int k = 0; k < 1000; ++k) {
    const int one = random.pick(-3, 9);
    low = min(low, one);
    high = max(high, one);
    all = all * 31 + static_cast<std::uint64_t>(one + 3);
  }
  check("from one end to the other", low == -3 && high == 9);
  std::uint32_t state = 0x5eed;
  std::uint64_t same = 0;
  for (int k = 0; k < 1000; ++k) {
    state = state * 196314165u + 907633515u;
    // (Its fraction is the state's upper 23 bits.)
    same = same * 31 + ((std::uint64_t{state >> 9} * 13) >> 23);
  }
  check("the sequence", all == same);
}
