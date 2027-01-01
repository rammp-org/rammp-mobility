// Tests for the leg kinematics the curb controller plans with.
//
// They are pure functions of a spec, so they are checked against
// themselves: an inverse that does not land where the forward says it does, or a height range that
// is not the range the crank sweeps, plans a step the legs cannot take. The legs here are made up
// -- a parallelogram crank-rocker and a 5-bar in round numbers -- rather
// than any robot's.

#include <limits>
#include <numbers>

#include "check.hpp"

#include "rammp_linkage/five_bar.hpp"
#include "rammp_linkage/five_bar_spec.hpp"
#include "rammp_linkage/four_bar.hpp"
#include "rammp_linkage/four_bar_spec.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/text.hpp"

using namespace rammp;
using namespace rammp::test;
using namespace rammp::linkage;

namespace {
/**
 * A parallelogram crank-rocker: crank and rocker are equal and parallel, so the rocker turns with
 * the crank and the wheel, 25 cm out on it, rises and falls monotonically over +-0.6 rad.
 */
linkage::FourBarSpec make_parallelogram_leg() {
  linkage::FourBarSpec spec;
  spec.crank_motor = "test_crank";
  spec.crank_pivot = Vec2d(0.0, 0.0);
  spec.crank_arm = Vec2d(15.0, 0.0);
  spec.crank_angle_sign = 1.0f;
  spec.coupler_length = 6.0f;
  spec.rocker_pivot = Vec2d(0.0, -6.0);
  spec.rocker_pin = Vec2d(15.0, 0.0);
  spec.rocker_angle_sign = 1.0f;
  spec.wheel_on_rocker = Vec2d(25.0, -10.0);
  spec.wheel_offset = Vec2d{};
  spec.crank_range = Vec2d(-0.6, 0.6);
  spec.rocker_range = Vec2d(-1.0, 1.0);
  return spec;
}

/** A made-up 5-bar: its hips either side of the wheel, the wheel below its knees. */
linkage::FiveBarSpec make_five_bar() {
  linkage::FiveBarSpec spec;
  spec.pivot_a = Vec2d(5.0, 17.0);
  spec.pivot_b = Vec2d(-5.0, 17.0);
  spec.proximal_length_a = spec.proximal_length_b = 13.0f;
  spec.distal_length_a = spec.distal_length_b = 18.0f;
  spec.zero_dir_a = -0.25f;
  spec.zero_dir_b = -2.9f;
  return spec;
}

// A made-up 5-bar whose knee stops bind: 12 cm proximal links on pivots 10 cm apart at z = 20, 18
// cm distal links, mirror-symmetric about x = 0, knee A ahead and knee B behind, the endpoint below
// them.
constexpr double kKneeTestPivotX = 5.0;
constexpr double kKneeTestPivotZ = 20.0;
constexpr double kKneeTestProximal = 12.0;
constexpr double kKneeTestDistal = 18.0;
// Each knee may fold to 2.4 rad from straight and must keep 0.3 rad of bend.
constexpr double kKneeTestMostBend = 2.4;
constexpr double kKneeTestLeastBend = 0.3;

/**
 * The symmetric test linkage. With knee_stops false it keeps the spec's
 * default knee ranges, which bound nothing.
 */
linkage::FiveBarSpec make_knee_limited_five_bar(bool knee_stops) {
  linkage::FiveBarSpec spec;
  spec.proximal_motor_a = "test_hip_a";
  spec.proximal_motor_b = "test_hip_b";
  spec.pivot_a = Vec2d(kKneeTestPivotX, kKneeTestPivotZ);
  spec.pivot_b = Vec2d(-kKneeTestPivotX, kKneeTestPivotZ);
  spec.proximal_length_a = spec.proximal_length_b = static_cast<float>(kKneeTestProximal);
  spec.distal_length_a = spec.distal_length_b = static_cast<float>(kKneeTestDistal);
  // Hinge A about +Y (joint angle turns the link clockwise in x-z),
  // hinge B about -Y, both links level at joint angle 0.
  spec.zero_dir_a = 0.0f;
  spec.angle_sign_a = -1.0f;
  spec.zero_dir_b = std::numbers::pi_v<float>;
  spec.angle_sign_b = 1.0f;
  spec.elbow_up_a = true;
  spec.elbow_up_b = false;
  spec.flip_endpoint_side = false;
  if (knee_stops) {
    // Elbow-up bends negative, elbow-down positive (see the spec).
    spec.distal_range_a = Vec2d(-kKneeTestMostBend, -kKneeTestLeastBend);
    spec.distal_range_b = Vec2d(kKneeTestLeastBend, kKneeTestMostBend);
  }
  return spec;
}

/**
 * The analytic height at x = 0 where both knees of the test linkage bend Bend rad from straight: by
 * symmetry they bend alike there, and the pivot-to-endpoint distance d obeys d^2 = l1^2 + l2^2 + 2
 * l1 l2 cos(Bend).
 */
double knee_bend_height_at_zero_x(double bend) {
  const double d2 = kKneeTestProximal * kKneeTestProximal + kKneeTestDistal * kKneeTestDistal +
                    2.0 * kKneeTestProximal * kKneeTestDistal * cos(bend);
  return kKneeTestPivotZ - sqrt(d2 - kKneeTestPivotX * kKneeTestPivotX);
}

bool reachable_at(const linkage::FiveBarSpec &spec, double x, double z) {
  bool reachable = false;
  rammp::linkage::solve_ik(spec, Vec2d(x, z), reachable);
  return reachable;
}

/**
 * The edge of the reachable span along x = 0 between a height that
 * reaches and one that does not, by bisection.
 */
double reach_edge_at_zero_x(const linkage::FiveBarSpec &spec, double inside, double outside) {
  for (int i = 0; i < 60; ++i) {
    const double mid = 0.5 * (inside + outside);
    (reachable_at(spec, 0.0, mid) ? inside : outside) = mid;
  }
  return inside;
}

} // namespace

// ---------------------------------------------------------------------------
// 4-bar
// ---------------------------------------------------------------------------

TEST_CASE("Kinematics.FourBar.ZeroPoseIsTheAssembly") {
  // At crank 0 the loop closes in the pose the spec was measured in, rocker
  // at 0: the wheel is where the spec says it is.
  const linkage::FourBarSpec spec = make_parallelogram_leg();
  bool valid = false;
  const Vec2d wheel = rammp::linkage::compute_wheel_center(spec, 0.0f, valid);
  check("the zero pose closes", valid);
  check("the wheel sits at RockerPivot + WheelOnRocker",
        nearly_equal(wheel, spec.rocker_pivot + spec.wheel_on_rocker + spec.wheel_offset, 0.01));
}

TEST_CASE("Kinematics.FourBar.HeightRoundTrips") {
  // Every height inside the range solves to a crank angle whose wheel is at
  // that height, and at the fore/aft position the solve reports.
  const linkage::FourBarSpec spec = make_parallelogram_leg();
  const Vec2d range = rammp::linkage::get_height_range(spec);
  check("the range is not empty", range.y() > range.x() + 1.0);
  for (int i = 1; i < 20; ++i) {
    const float z = static_cast<float>(lerp(range.x(), range.y(), i / 20.0));
    bool reachable = false;
    float wheel_x = 0.0f;
    const float crank = rammp::linkage::solve_crank_for_height(spec, z, reachable, wheel_x);
    bool valid = false;
    const Vec2d wheel = rammp::linkage::compute_wheel_center(spec, crank, valid);
    if (!reachable || !valid || abs(wheel.y() - z) > 0.01 || abs(wheel.x() - wheel_x) > 0.01) {
      fail(text("z %.3f: crank %.4f reaches (%.3f, %.3f), reported x %.3f, reachable %d valid %d",
                z, crank, wheel.x(), wheel.y(), wheel_x, reachable, valid));
    }
  }
}

TEST_CASE("Kinematics.FourBar.TheEndsAreReached") {
  // The ends of the range the leg says it has, as floats: reached, whichever way they round.
  linkage::FourBarSpec spec = make_parallelogram_leg();
  for (int i = 0; i < 40; ++i) {
    spec.crank_range = spec.crank_range + Vec2d(0.003, -0.002);
    const Vec2d range = rammp::linkage::get_height_range(spec);
    for (const double end : {range.x(), range.y()}) {
      bool reachable = false, valid = false;
      float wheel_x = 0.0f;
      const float crank =
          rammp::linkage::solve_crank_for_height(spec, static_cast<float>(end), reachable, wheel_x);
      const Vec2d wheel = rammp::linkage::compute_wheel_center(spec, crank, valid);
      check(text("%.5f reached (%.5f)", end, wheel.y()),
            reachable && valid && abs(wheel.y() - end) < 1e-3 && abs(wheel.x() - wheel_x) < 1e-3);
    }
  }
}

TEST_CASE("Kinematics.FourBar.NoHeightIsNotReached") {
  // Catches: a height that is no number found reachable, at an end of the crank's range.
  bool reachable = true;
  float wheel_x = 0.0f;
  rammp::linkage::solve_crank_for_height(make_parallelogram_leg(), nan_reading<float>(), reachable,
                                         wheel_x);
  check("not reachable", !reachable && is_finite(wheel_x));
}

TEST_CASE("Kinematics.FourBar.RangeIsTheSweep") {
  // The height range is what the crank actually sweeps over crank_range, not
  // what its two ends reach.
  const linkage::FourBarSpec spec = make_parallelogram_leg();
  double lo = std::numeric_limits<double>::max(), hi = std::numeric_limits<double>::lowest();
  for (int i = 0; i <= 600; ++i) {
    bool valid = false;
    const Vec2d wheel = rammp::linkage::compute_wheel_center(
        spec, static_cast<float>(lerp(spec.crank_range.x(), spec.crank_range.y(), i / 600.0)),
        valid);
    if (valid) {
      lo = min(lo, wheel.y());
      hi = max(hi, wheel.y());
    }
  }
  const Vec2d range = rammp::linkage::get_height_range(spec);
  check_equal("lowest height", range.x(), lo, 0.05);
  check_equal("highest height", range.y(), hi, 0.05);
}

TEST_CASE("Kinematics.FourBar.OutOfReachClampsToTheNearestEnd") {
  // A height past either end is refused, and the angle returned is the end of
  // the crank's range that gets nearest -- what a planner holds the leg at.
  const linkage::FourBarSpec spec = make_parallelogram_leg();
  const Vec2d range = rammp::linkage::get_height_range(spec);
  for (const float z :
       {static_cast<float>(range.x()) - 5.0f, static_cast<float>(range.y()) + 5.0f}) {
    bool reachable = true;
    float wheel_x = 0.0f;
    const float crank = rammp::linkage::solve_crank_for_height(spec, z, reachable, wheel_x);
    check_not(text("z %.1f is out of reach", z), reachable);
    bool valid = false;
    const Vec2d wheel = rammp::linkage::compute_wheel_center(spec, crank, valid);
    const double nearest_end = z < range.x() ? range.x() : range.y();
    check_equal(text("z %.1f holds the wheel at the nearest end", z), wheel.y(), nearest_end, 0.05);
  }
}

// ---------------------------------------------------------------------------
// 5-bar
// ---------------------------------------------------------------------------

TEST_CASE("Kinematics.FiveBar.EndpointRoundTrips") {
  // Joint angles around the assembly pose put the endpoint somewhere; asking
  // the inverse for that point gives the same angles back.
  const linkage::FiveBarSpec spec = make_five_bar();
  int checked = 0;
  for (int a = -3; a <= 3; ++a) {
    for (int b = -3; b <= 3; ++b) {
      const Vec2d angles(a * 0.08, b * 0.08);
      bool valid = false;
      const Vec2d endpoint = rammp::linkage::compute_endpoint(spec, angles, valid);
      if (!valid) {
        continue;
      }
      ++checked;
      bool reachable = false;
      const Vec2d back = rammp::linkage::solve_ik(spec, endpoint, reachable);
      if (!reachable || !nearly_equal(back, angles, 1e-3)) {
        fail(text(
            "angles (%.3f, %.3f) -> endpoint (%.2f, %.2f) -> angles (%.4f, %.4f), reachable %d",
            angles.x(), angles.y(), endpoint.x(), endpoint.y(), back.x(), back.y(), reachable));
      }
    }
  }
  check("the assembly pose and most of its neighbourhood are valid", checked >= 25);
}

TEST_CASE("Kinematics.FiveBar.RefusesWhatItCannotReach") {
  // A target further from both pivots than the arms reach is refused.
  const linkage::FiveBarSpec spec = make_five_bar();
  const double reach = max(spec.proximal_length_a + spec.distal_length_a,
                           spec.proximal_length_b + spec.distal_length_b);
  const Vec2d mid = 0.5 * (spec.pivot_a + spec.pivot_b);
  bool reachable = true;
  rammp::linkage::solve_ik(spec, mid - Vec2d(0.0, reach + 10.0), reachable);
  check_not("a target beyond both arms' reach", reachable);
}

TEST_CASE("Kinematics.FiveBar.KneeLimits") {
  // With knee stops the endpoint reaches exactly as far up and down x = 0 as the stops allow -- the
  // analytic heights where both knees bend their most and least -- and not as far as the free links
  // could: past a stop the IK refuses a target it would otherwise accept.
  const linkage::FiveBarSpec limited = make_knee_limited_five_bar(true);
  const linkage::FiveBarSpec free = make_knee_limited_five_bar(false);
  const double ceiling = knee_bend_height_at_zero_x(kKneeTestMostBend);
  const double floor = knee_bend_height_at_zero_x(kKneeTestLeastBend);

  // The bisection brackets: a height both specs reach, and one beyond any reach (closer to the
  // pivots than the folded links, or further than the straight ones).
  const double mid = 0.5 * (ceiling + floor);
  const double above = kKneeTestPivotZ - 0.5;
  const double below = kKneeTestPivotZ - (kKneeTestProximal + kKneeTestDistal) - 1.0;
  if (!check("the knee-limited linkage reaches the middle of its span",
             reachable_at(limited, 0.0, mid)) ||
      !check_not("nothing reaches next to the pivots", reachable_at(free, 0.0, above)) ||
      !check_not("nothing reaches below the straight links", reachable_at(free, 0.0, below))) {
    return;
  }

  check_equal("knee-limited ceiling at x = 0 (cm)", reach_edge_at_zero_x(limited, mid, above),
              ceiling, 1e-3);
  check_equal("knee-limited floor at x = 0 (cm)", reach_edge_at_zero_x(limited, mid, below), floor,
              1e-3);

  // The stops are what binds: without them the same links reach well past both heights (the free
  // ceiling is where the knees fold flat, the free floor where they straighten).
  const double free_ceiling = reach_edge_at_zero_x(free, mid, above);
  const double free_floor = reach_edge_at_zero_x(free, mid, below);
  check(text("the free ceiling %.3f is well above the knee-limited %.3f", free_ceiling, ceiling),
        free_ceiling > ceiling + 5.0);
  check(text("the free floor %.3f is below the knee-limited %.3f", free_floor, floor),
        free_floor < floor - 0.2);

  // Just past a stop: refused with the stop, accepted without it, and the
  // angles are the same solution either way (refusing does not move them).
  for (const double z : {ceiling + 0.5, floor - 0.1}) {
    bool with_stops = true;
    bool without = false;
    const Vec2d angles_with = rammp::linkage::solve_ik(limited, Vec2d(0.0, z), with_stops);
    const Vec2d angles_without = rammp::linkage::solve_ik(free, Vec2d(0.0, z), without);
    check_not(text("z %.2f is past a knee stop", z), with_stops);
    check(text("z %.2f is reachable with free knees", z), without);
    check(text("z %.2f: the refused solution is still the solution", z),
          nearly_equal(angles_with, angles_without, 1e-9));
  }
  check("just inside the ceiling is reachable", reachable_at(limited, 0.0, ceiling - 0.05));
  check("just inside the floor is reachable", reachable_at(limited, 0.0, floor + 0.05));

  // Off the centreline too, the stops only ever take targets away: anything
  // the knee-limited linkage reaches, the free one does.
  int taken = 0;
  for (double z = below; z <= above; z += 0.5) {
    for (double x = -20.0; x <= 20.0; x += 0.5) {
      const bool limited_reaches = reachable_at(limited, x, z);
      const bool free_reaches = reachable_at(free, x, z);
      if (limited_reaches && !free_reaches) {
        fail(text("(%.1f, %.1f) reaches only with knee stops", x, z));
      }
      taken += (free_reaches && !limited_reaches) ? 1 : 0;
    }
  }
  check("the stops remove part of the region", taken > 0);

  // The range is read modulo 2 pi: the same stops written a turn round
  // bound the same knee.
  linkage::FiveBarSpec turned = limited;
  turned.distal_range_a += Vec2d((2.0 * std::numbers::pi), (2.0 * std::numbers::pi));
  turned.distal_range_b -= Vec2d((2.0 * std::numbers::pi), (2.0 * std::numbers::pi));
  check_equal("ceiling with the ranges a turn round", reach_edge_at_zero_x(turned, mid, above),
              ceiling, 1e-3);
}
