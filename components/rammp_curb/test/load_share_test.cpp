// Tests for the curb controller's load sharing: how a leg's
// motors carry its wheel, and how the weight shares out among the wheels carrying it. Every number
// is made up -- the parallelogram crank-rocker of the leg kinematics tests, round wheel positions
// and a round weight -- no robot's own.

#include <span>
#include <vector>

#include "check.hpp"

#include "rammp_curb/load_share.hpp"
#include "rammp_linkage/four_bar.hpp"
#include "rammp_linkage/four_bar_spec.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/text.hpp"

using namespace rammp;
using namespace rammp::test;
using namespace rammp::curb;

namespace {
/**
 * The leg kinematics tests' parallelogram crank-rocker: the wheel 25 cm
 * out on a rocker that turns with the crank over +-0.6 rad.
 */
linkage::FourBarSpec make_load_share_leg() {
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

double load_share_sum(const std::vector<double> &v) {
  double s = 0.0;
  for (const double x : v) {
    s += x;
  }
  return s;
}

/** The shares' moment about the origin over the weight: where they put the centre of mass. */
Vec2d load_share_centre(std::span<const Vec2d> p, const std::vector<double> &f) {
  Vec2d m = Vec2d{};
  double w = 0.0;
  for (int i = 0; i < count(p); ++i) {
    m += p[i] * f[i];
    w += f[i];
  }
  return w > 0.0 ? m / w : Vec2d{};
}
} // namespace

TEST_CASE("Curb.LoadShare.FourBarRate") {
  // The wheel's rate per radian of crank is the slope of the height (and the fore/aft) the crank
  // reaches: a finer difference of the height solve's round trips, anywhere in the range and at its
  // ends.
  const linkage::FourBarSpec spec = make_load_share_leg();
  for (const double crank : {-0.6, -0.598, -0.3, 0.0, 0.25, 0.598, 0.6}) {
    Vec2d rate = Vec2d{};
    if (!rammp::curb::four_bar_wheel_rate(spec, crank, rate)) {
      fail(text("crank %.3f: no rate", crank));
      continue;
    }
    // Heights a hair either side of the crank's (just inside its range: the solve does not reach an
    // end's height exactly), solved back to their cranks.
    bool a = false, b = false;
    const Vec2d pa = rammp::linkage::compute_wheel_center(
        spec, static_cast<float>(max(-0.599, crank - 0.002)), a);
    const Vec2d pb = rammp::linkage::compute_wheel_center(
        spec, static_cast<float>(min(0.599, crank + 0.002)), b);
    bool lo = false, hi = false;
    float x_lo = 0.0f, x_hi = 0.0f;
    const double c_lo =
        rammp::linkage::solve_crank_for_height(spec, static_cast<float>(pa.y()), lo, x_lo);
    const double c_hi =
        rammp::linkage::solve_crank_for_height(spec, static_cast<float>(pb.y()), hi, x_hi);
    if (!a || !b || !lo || !hi || abs(c_hi - c_lo) < 1e-6) {
      fail(text("crank %.3f: the height solve does not reach about it", crank));
      continue;
    }
    const double dz_dc = (pb.y() - pa.y()) / (c_hi - c_lo);
    const double dx_dc = (x_hi - x_lo) / (c_hi - c_lo);
    if (abs(rate.y() - dz_dc) > 0.02 * max(1.0, abs(dz_dc)) ||
        abs(rate.x() - dx_dc) > 0.05 * max(1.0, abs(dz_dc))) {
      fail(text("crank %.3f: rate (%.3f, %.3f) cm/rad, the height solve's (%.3f, %.3f)", crank,
                rate.x(), rate.y(), dx_dc, dz_dc));
    }
  }
}

TEST_CASE("Curb.LoadShare.PressTorqueCap") {
  // A made-up 5-bar's Jacobian (rows x, z; columns hips A, B, cm/rad)
  // [[-12, 0.5], [-6, -10]], capped at 800 N with 0.8 of it allowed fore/aft:
  // hip A (6 * 800 + 12 * 0.8 * 800) / 100 = 124.8 N*m, hip B
  // (10 * 800 + 0.5 * 0.8 * 800) / 100 = 83.2 N*m; both press down by turning
  // +, against their negative Jz.
  double cap = 0.0;
  int sign = 0;
  check("hip A caps", rammp::curb::press_torque_cap(-12.0, -6.0, 800.0, 0.8, 0.0, 0.5, cap, sign));
  check_equal("hip A's cap", cap, 124.8, 1e-9);
  check_equal("hip A presses turning +", sign, 1);
  check("hip B caps", rammp::curb::press_torque_cap(0.5, -10.0, 800.0, 0.8, 0.0, 0.5, cap, sign));
  check_equal("hip B's cap", cap, 83.2, 1e-9);
  check_equal("hip B presses turning +", sign, 1);

  // A positive Jz presses turning -; a drive reaction adds its lever.
  check("a crank caps", rammp::curb::press_torque_cap(2.0, 10.0, 500.0, 0.8, 3.0, 0.5, cap, sign));
  check_equal("the crank's cap", cap, (10.0 * 500.0 + (2.0 + 3.0) * 0.8 * 500.0) / 100.0, 1e-9);
  check_equal("the crank presses turning -", sign, -1);

  // A motor with almost no vertical lever does not carry its wheel.
  check_not("too little vertical lever",
            rammp::curb::press_torque_cap(-12.0, 0.3, 800.0, 0.8, 0.0, 0.5, cap, sign));
  check_not("no force", rammp::curb::press_torque_cap(-12.0, -6.0, 0.0, 0.8, 0.0, 0.5, cap, sign));
}

TEST_CASE("Curb.LoadShare.Shares") {
  const double w = 1000.0;
  std::vector<double> f;

  // Six wheels symmetric about the centre of mass: W/6 each.
  {
    const std::vector<Vec2d> p = {Vec2d(45, -25), Vec2d(45, 25),   Vec2d(0, -27),
                                  Vec2d(0, 27),   Vec2d(-45, -25), Vec2d(-45, 25)};
    check("six: solved", rammp::curb::min_norm_load_shares(p, Vec2d{}, w, f));
    for (int i = 0; i < count(p); ++i) {
      check_equal(text("six: wheel %d", i), f[i], w / 6.0, 1e-6);
    }
  }
  // Four wheels on two axles, the centre of mass 10 cm ahead of the middle:
  // the statics' fore/aft split, equal left and right.
  {
    const std::vector<Vec2d> p = {Vec2d(45, -25), Vec2d(45, 25), Vec2d(-45, -25), Vec2d(-45, 25)};
    check("four: solved", rammp::curb::min_norm_load_shares(p, Vec2d(10, 0), w, f));
    const double front = w * (45.0 + 10.0) / 90.0;
    check_equal("four: front left", f[0], front / 2.0, 1e-6);
    check_equal("four: front right", f[1], front / 2.0, 1e-6);
    check_equal("four: rear left", f[2], (w - front) / 2.0, 1e-6);
    check_equal("four: rear right", f[3], (w - front) / 2.0, 1e-6);
  }
  // Three wheels: the statics exactly (the weight and its moments).
  {
    const std::vector<Vec2d> p = {Vec2d(40, 0), Vec2d(-20, -30), Vec2d(-20, 30)};
    const Vec2d com(5, 4);
    check("three: solved", rammp::curb::min_norm_load_shares(p, com, w, f));
    check_equal("three: the weight", load_share_sum(f), w, 1e-6);
    const Vec2d at = load_share_centre(p, f);
    check_equal("three: centre x", at.x(), com.x(), 1e-6);
    check_equal("three: centre y", at.y(), com.y(), 1e-6);
  }
  // The centre of mass near an edge: the far wheel's share would be negative;
  // it carries nothing and the rest carry the weight about the centre of mass.
  {
    const std::vector<Vec2d> p = {Vec2d(45, -25), Vec2d(45, 25), Vec2d(-45, -25), Vec2d(-45, 25),
                                  Vec2d(-10, 0)};
    const Vec2d com(40, 0);
    check("edge: solved", rammp::curb::min_norm_load_shares(p, com, w, f));
    bool negative = false;
    for (const double x : f) {
      negative = negative || x < 0.0;
    }
    check_not("edge: no negative share", negative);
    check_equal("edge: the weight", load_share_sum(f), w, 1e-6);
    const Vec2d at = load_share_centre(p, f);
    check_equal("edge: centre x", at.x(), com.x(), 1e-6);
    check_equal("edge: centre y", at.y(), com.y(), 1e-6);
  }
  // Contacts on one line share along it.
  {
    const std::vector<Vec2d> p = {Vec2d(-30, 0), Vec2d(0, 0), Vec2d(30, 0)};
    check("line: solved", rammp::curb::min_norm_load_shares(p, Vec2d(10, 0), w, f));
    check_equal("line: the weight", load_share_sum(f), w, 1e-6);
    check_equal("line: centre", load_share_centre(p, f).x(), 10.0, 1e-6);
    check_not("line: the centre of mass off it",
              rammp::curb::min_norm_load_shares(p, Vec2d(0, 5), w, f));
  }
  // The centre of mass outside the contacts: none carry it.
  {
    const std::vector<Vec2d> p = {Vec2d(45, -25), Vec2d(45, 25), Vec2d(-45, -25), Vec2d(-45, 25)};
    check_not("outside: not solved", rammp::curb::min_norm_load_shares(p, Vec2d(60, 0), w, f));
    check_not("one contact: not solved",
              rammp::curb::min_norm_load_shares(std::vector<Vec2d>{Vec2d(0, 0)}, Vec2d{}, w, f));
  }
}
