// Tests for the curb controller's robot model.
//
// The convex-hull margin against closed forms and brute force; the shift of the zero-moment point
// under braking and speeding up; the centre of mass the legs' moving masses carry; where a wheel
// touches a slope; which wheels a six-wheeled robot may lift at once (same-side corner and centre
// pairs tip it, a front pair needs the centre wheels forward); the margin as measured in the world
// against the one planned in the chassis frame; and the 4-bar table and 5-bar grid the model keeps.
// Every number is made up -- the made-up six-wheeled robot of the terrain and level tests (corners
// 90 cm apart fore/aft and 50 across, the middle pair 54 across) on 9 cm wheels, with a made-up 100
// kg and made-up moving masses -- no robot's own.

#include <limits>
#include <numbers>
#include <span>
#include <string>
#include <vector>

#include "check.hpp"

#include "rammp_curb/robot_model.hpp"
#include "rammp_curb/terrain_fit.hpp"
#include "rammp_linkage/five_bar.hpp"
#include "rammp_linkage/five_bar_spec.hpp"
#include "rammp_linkage/four_bar.hpp"
#include "rammp_linkage/four_bar_spec.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/lists.hpp"
#include "rammp_support/text.hpp"

using namespace rammp;
using namespace rammp::test;
using namespace rammp::curb;

namespace {
/**
 * The made-up robot's wheels (chassis x, y), in leg order: front -Y,
 * front +Y, centre -Y, centre +Y, rear -Y, rear +Y.
 */
const Vec2d kStabTestWheelXy[6] = {Vec2d(45.0, -25.0), Vec2d(45.0, 25.0),   Vec2d(0.0, -27.0),
                                   Vec2d(0.0, 27.0),   Vec2d(-45.0, -25.0), Vec2d(-45.0, 25.0)};
constexpr int kStabFl = 0, kStabFr = 1, kStabCl = 2, kStabCr = 3, kStabRl = 4, kStabRr = 5;
const char *stab_test_wheel_name[6] = {"FL", "FR", "CL", "CR", "RL", "RR"};
constexpr double kStabTestRadiusCm = 9.0;
constexpr double kStabTestMassKg = 100.0;
constexpr double kStabTestCornerMassKg = 6.0;
constexpr double kStabTestCentreMassKg = 7.0;
/** The centre of mass at the zero pose: 12 cm over the chassis origin. */
const Vec3d kStabTestCenterOfMass(0.0, 0.0, 12.0);
/**
 * Its wheel centres at the zero pose sit at the chassis origin's height
 * plus this (cm): the robot stands with the origin on the ground.
 */
constexpr double kStabTestZeroZ = kStabTestRadiusCm;
constexpr double kStabTestAccel = 60.0;

/** The made-up robot as a model, its zero pose every wheel at its (x, y) and kStabTestZeroZ. */
rammp::curb::RobotModel stab_test_robot() {
  rammp::curb::RobotModel m;
  m.center_of_mass = kStabTestCenterOfMass;
  m.mass_kg = kStabTestMassKg;
  for (int i = 0; i < 6; ++i) {
    rammp::curb::ModelLeg &l = m.legs.emplace_back();
    l.kind = (i == kStabCl || i == kStabCr) ? LegKind::FIVE_BAR : LegKind::FOUR_BAR;
    l.axle = i < 2 ? Axle::FRONT : (i < 4 ? Axle::CENTER : Axle::REAR);
    l.y = kStabTestWheelXy[i].y();
    l.radius_cm = kStabTestRadiusCm;
    l.moving_mass_kg =
        (i == kStabCl || i == kStabCr) ? kStabTestCentreMassKg : kStabTestCornerMassKg;
    l.zero_pose = Vec2d(kStabTestWheelXy[i].x(), kStabTestZeroZ);
  }
  return m;
}

/**
 * Standing level on flat ground with the chassis origin Height over it, every wheel down but those
 * in Lifted, raised lift_cm; the centre wheels at centre_x (cm fore/aft, -Y side first).
 */
std::vector<rammp::curb::PoseLeg> stab_stance(double height, const std::vector<int> &lifted,
                                              double lift_cm = 8.0,
                                              const Vec2d &centre_x = Vec2d{}) {
  std::vector<rammp::curb::PoseLeg> pose;
  for (int i = 0; i < 6; ++i) {
    rammp::curb::PoseLeg &p = pose.emplace_back();
    const double x =
        i == kStabCl ? centre_x.x() : (i == kStabCr ? centre_x.y() : kStabTestWheelXy[i].x());
    const bool up = contains(lifted, i);
    p.xz = Vec2d(x, kStabTestRadiusCm - height + (up ? lift_cm : 0.0));
    p.support = !up;
  }
  return pose;
}

/**
 * The margin of a point inside a convex polygon, by brute force: its
 * least distance to the edges (the polygon given counter-clockwise).
 */
double stab_inside_distance(std::span<const Vec2d> ccw, const Vec2d &p) {
  double least = std::numeric_limits<double>::max();
  for (int k = 0; k < count(ccw); ++k) {
    const Vec2d a = ccw[k], b = ccw[(k + 1) % count(ccw)];
    const Vec2d e = b - a;
    const double t = clamp(dot(p - a, e) / e.magnitude_squared(), 0.0, 1.0);
    least = min(least, length(p - (a + e * t)));
  }
  return least;
}

/** A parallelogram crank-rocker over +-0.6 rad (as the leg kinematics tests'). */
linkage::FourBarSpec stab_parallelogram_leg() {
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

// The knee-limited test 5-bar of the leg kinematics tests: 12 cm proximal links on pivots 10 cm
// apart at z = 20, 18 cm distal links, symmetric about x = 0, each knee bending 0.3 .. 2.4 rad from
// straight.
constexpr double kStabKneePivotX = 5.0;
constexpr double kStabKneePivotZ = 20.0;
constexpr double kStabKneeProximal = 12.0;
constexpr double kStabKneeDistal = 18.0;
constexpr double kStabKneeMostBend = 2.4;
constexpr double kStabKneeLeastBend = 0.3;

linkage::FiveBarSpec stab_knee_limited_five_bar() {
  linkage::FiveBarSpec spec;
  spec.proximal_motor_a = "test_hip_a";
  spec.proximal_motor_b = "test_hip_b";
  spec.pivot_a = Vec2d(kStabKneePivotX, kStabKneePivotZ);
  spec.pivot_b = Vec2d(-kStabKneePivotX, kStabKneePivotZ);
  spec.proximal_length_a = spec.proximal_length_b = static_cast<float>(kStabKneeProximal);
  spec.distal_length_a = spec.distal_length_b = static_cast<float>(kStabKneeDistal);
  spec.zero_dir_a = 0.0f;
  spec.angle_sign_a = -1.0f;
  spec.zero_dir_b = std::numbers::pi_v<float>;
  spec.angle_sign_b = 1.0f;
  spec.elbow_up_a = true;
  spec.elbow_up_b = false;
  spec.flip_endpoint_side = false;
  spec.distal_range_a = Vec2d(-kStabKneeMostBend, -kStabKneeLeastBend);
  spec.distal_range_b = Vec2d(kStabKneeLeastBend, kStabKneeMostBend);
  return spec;
}

/** Its height at x = 0 with both knees bent Bend rad from straight. */
double stab_knee_height_at_zero_x(double bend) {
  const double d2 = kStabKneeProximal * kStabKneeProximal + kStabKneeDistal * kStabKneeDistal +
                    2.0 * kStabKneeProximal * kStabKneeDistal * cos(bend);
  return kStabKneePivotZ - sqrt(d2 - kStabKneePivotX * kStabKneePivotX);
}
} // namespace

TEST_CASE("Curb.Stability.HullMargin") {
  using rammp::curb::hull_margin;
  // A 20 x 10 rectangle, its corners in no order, a point inside it and a
  // repeated corner that change nothing.
  const std::vector<Vec2d> box = {Vec2d(10.0, 5.0),  Vec2d(-10.0, -5.0), Vec2d(0.0, 1.0),
                                  Vec2d(10.0, -5.0), Vec2d(-10.0, 5.0),  Vec2d(10.0, 5.0)};
  check_equal("centre of a 20 x 10 box: 5 cm in", hull_margin(box, Vec2d(0.0, 0.0)), 5.0, 1e-9);
  check_equal("2 cm from its end", hull_margin(box, Vec2d(8.0, 0.0)), 2.0, 1e-9);
  check_equal("2 cm outside its end: -2", hull_margin(box, Vec2d(12.0, 1.0)), -2.0, 1e-9);
  check_equal("on its edge: 0", hull_margin(box, Vec2d(-3.0, 5.0)), 0.0, 1e-9);

  // A triangle against brute force over a grid inside it.
  const std::vector<Vec2d> tri = {Vec2d(-45.0, -25.0), Vec2d(45.0, 0.0), Vec2d(-45.0, 25.0)};
  int checked = 0;
  for (double x = -44.0; x <= 44.0; x += 4.0) {
    for (double y = -24.0; y <= 24.0; y += 4.0) {
      const double m = hull_margin(tri, Vec2d(x, y));
      if (m > 0.0) {
        ++checked;
        if (!nearly_equal(m, stab_inside_distance(tri, Vec2d(x, y)), 1e-9)) {
          fail(text("(%.0f, %.0f): margin %.6f, distance to the edges %.6f", x, y, m,
                    stab_inside_distance(tri, Vec2d(x, y))));
        }
      }
    }
  }
  check("the grid had points inside the triangle", checked > 20);

  // No area: a segment or a point stands nothing up -- 0 at best, minus the
  // distance from it.
  const std::vector<Vec2d> line = {Vec2d(-10.0, 0.0), Vec2d(0.0, 0.0), Vec2d(10.0, 0.0)};
  check_equal("on a line of wheels: 0", hull_margin(line, Vec2d(3.0, 0.0)), 0.0, 1e-9);
  check_equal("beside a line of wheels: minus the distance", hull_margin(line, Vec2d(3.0, 4.0)),
              -4.0, 1e-9);
  check_equal("past its end", hull_margin(line, Vec2d(13.0, 4.0)), -5.0, 1e-9);
  const std::vector<Vec2d> one = {Vec2d(1.0, 1.0)};
  check_equal("one wheel", hull_margin(one, Vec2d(4.0, 5.0)), -5.0, 1e-9);
  check("no wheels at all", hull_margin(std::vector<Vec2d>(), Vec2d{}) < -1e9);
}

TEST_CASE("Curb.Stability.ZmpShift") {
  // h a / g: 25 cm up at 60 cm/s^2 is 1.53 cm.
  check_equal("h 25 cm at 60 cm/s^2", rammp::curb::zmp_shift_cm(25.0, 60.0), 25.0 * 60.0 / 980.665,
              1e-9);
  check_equal("... 1.53 cm", rammp::curb::zmp_shift_cm(25.0, 60.0), 1.53, 0.005);
  check_equal("standing still: none", rammp::curb::zmp_shift_cm(25.0, 0.0), 0.0, 1e-12);

  // A box 20 long and 40 wide, the centre of mass 2 cm ahead of its middle, 25 cm up, heading +X:
  // braking moves the zero-moment point forward, towards the front edge 8 cm away; speeding up
  // moves it back, towards the rear edge 12 cm away. The dynamic margin is the less of the two.
  const std::vector<Vec2d> wide = {Vec2d(10.0, 20.0), Vec2d(-10.0, -20.0), Vec2d(10.0, -20.0),
                                   Vec2d(-10.0, 20.0)};
  const double shift = rammp::curb::zmp_shift_cm(25.0, 60.0);
  check_equal("braking binds: 8 - h a / g",
              rammp::curb::dynamic_margin(wide, Vec2d(2.0, 0.0), 25.0, Vec2d(1.0, 0.0), 60.0, 60.0),
              8.0 - shift, 1e-9);
  check_equal(
      "braking harder binds harder",
      rammp::curb::dynamic_margin(wide, Vec2d(6.0, 0.0), 25.0, Vec2d(1.0, 0.0), 60.0, 120.0),
      4.0 - rammp::curb::zmp_shift_cm(25.0, 120.0), 1e-9);
  check_equal(
      "speeding up binds when the centre of mass is near the rear",
      rammp::curb::dynamic_margin(wide, Vec2d(-8.0, 0.0), 25.0, Vec2d(1.0, 0.0), 60.0, 60.0),
      2.0 - shift, 1e-9);
  check_equal("standing still is the static margin",
              rammp::curb::dynamic_margin(wide, Vec2d(2.0, 0.0), 25.0, Vec2d(1.0, 0.0), 0.0, 0.0),
              8.0, 1e-9);
  // A box 20 long and 10 wide, heading along its width: the sides bind.
  const std::vector<Vec2d> narrow = {Vec2d(10.0, 5.0), Vec2d(-10.0, -5.0), Vec2d(10.0, -5.0),
                                     Vec2d(-10.0, 5.0)};
  check_equal(
      "heading across: the sides bind",
      rammp::curb::dynamic_margin(narrow, Vec2d(0.0, 0.0), 25.0, Vec2d(0.0, 1.0), 60.0, 60.0),
      5.0 - shift, 1e-9);
}

TEST_CASE("Curb.Stability.SameSideForbidden") {
  // The made-up robot standing level, chassis origin 15 cm up, the centre wheels under the middle,
  // wheels lifted 8 cm. A corner and the centre wheel on its own side leave the centre of mass on
  // the diagonal between the other corners (or past it); so do both fronts with a centre, or a
  // centre with both rears. Any one wheel, the two centres, the diagonal pairs and the zig-zag
  // triples leave plenty.
  const rammp::curb::RobotModel robot = stab_test_robot();
  const double need = 3.0; // min_stability_margin
  struct Case {
    std::vector<int> lifted;
    bool allowed;
  };
  const std::vector<Case> cases = {
      {{kStabFl, kStabCl}, false},
      {{kStabFr, kStabCr}, false},
      {{kStabCl, kStabRl}, false},
      {{kStabCr, kStabRr}, false},
      {{kStabFl, kStabFr, kStabCl}, false},
      {{kStabFl, kStabFr, kStabCr}, false},
      {{kStabCl, kStabRl, kStabRr}, false},
      {{kStabCr, kStabRl, kStabRr}, false},
      {{kStabFl, kStabCl, kStabRl}, false},
      {{kStabFl}, true},
      {{kStabFr}, true},
      {{kStabCl}, true},
      {{kStabCr}, true},
      {{kStabRl}, true},
      {{kStabRr}, true},
      {{kStabCl, kStabCr}, true},
      {{kStabFl, kStabCr}, true},
      {{kStabFr, kStabCl}, true},
      {{kStabCl, kStabRr}, true},
      {{kStabCr, kStabRl}, true},
      {{kStabFl, kStabRr}, true},
      {{kStabFr, kStabRl}, true},
      {{kStabFl, kStabCr, kStabRl}, true},
      {{kStabFr, kStabCl, kStabRr}, true},
  };
  for (const Case &c : cases) {
    std::string name;
    for (const int w : c.lifted) {
      name += (name.empty() ? "" : "+") + std::string(stab_test_wheel_name[w]);
    }
    const rammp::curb::PoseMargin m = rammp::curb::pose_margin(robot, stab_stance(15.0, c.lifted),
                                                               kStabTestAccel, kStabTestAccel);
    if (c.allowed) {
      check(text("%s up: %.2f cm in, braking or speeding up included (%.0f needed)", name,
                 m.dynamic_cm, need),
            m.dynamic_cm >= need);
    } else {
      check(text("%s up: forbidden, %.2f cm in standing still", name, m.static_cm),
            m.static_cm <= 1.3);
    }
  }

  // The same-side pair's centre of mass is on the diagonal: within the
  // shift of the lifted wheels' own mass of the line.
  const rammp::curb::PoseMargin pair = rammp::curb::pose_margin(
      robot, stab_stance(15.0, {kStabFl, kStabCl}), kStabTestAccel, kStabTestAccel);
  check_equal("FL+CL: the centre of mass on the diagonal from FR to RL", pair.static_cm, 0.0, 0.05);
  // The zig-zag triple: the triangle FR, CL, RR, its slanted sides 17.7 cm
  // from the middle.
  const rammp::curb::PoseMargin zig =
      rammp::curb::pose_margin(robot, stab_stance(15.0, {kStabFl, kStabCr, kStabRl}), 0.0, 0.0);
  check_equal("FL+CR+RL: 17.7 cm in", zig.static_cm, 27.0 * 45.0 / sqrt(45.0 * 45.0 + 52.0 * 52.0),
              0.05);
}

TEST_CASE("Curb.Stability.AxlePairNeedsShift") {
  // Both front corners up: the robot stands on the centre wheels and the rear corners, the front of
  // its support the line between the centre wheels. With them under the middle the centre of mass
  // is on that line; the margin needs them forward of it, by more than the shift braking puts on
  // the zero-moment point -- and walking them forward carries their own mass, and the centre of
  // mass, with them.
  const rammp::curb::RobotModel robot = stab_test_robot();
  const double height = 15.0;
  const double lift = 8.0;
  // The closed form: the centre wheels carry the centre of mass forward by 2 m_c / M of their
  // offset; every wheel stands Height - r below its zero pose but for the lifted pair, Lift higher,
  // so the centre of mass is 12 + (2 m_corner (Lift - Height) + (2 m_corner + 2 m_c) (-Height)) / M
  // over the chassis origin, whose ground -- every contact -- is Height below it. Braking moves the
  // zero-moment point h a / g towards the line between the centre wheels.
  auto expected = [&](double xc) {
    const double cx = 2.0 * kStabTestCentreMassKg / kStabTestMassKg * xc;
    const double cz = kStabTestCenterOfMass.z() +
                      (2.0 * kStabTestCornerMassKg * (lift - height) +
                       (2.0 * kStabTestCornerMassKg + 2.0 * kStabTestCentreMassKg) * -height) /
                          kStabTestMassKg;
    return xc - cx - rammp::curb::zmp_shift_cm(cz + height, kStabTestAccel);
  };
  double previous = -std::numeric_limits<double>::max();
  for (const double xc : {0.0, 2.0, 4.0, 6.0, 8.0, 12.0, 16.0}) {
    const rammp::curb::PoseMargin m = rammp::curb::pose_margin(
        robot, stab_stance(height, {kStabFl, kStabFr}, lift, Vec2d(xc, xc)), kStabTestAccel,
        kStabTestAccel);
    check_equal(text("centre wheels %+.0f cm: the closed form", xc), m.dynamic_cm, expected(xc),
                1e-6);
    check(text("centre wheels %+.0f cm: further forward is steadier", xc), m.dynamic_cm > previous);
    previous = m.dynamic_cm;
  }
  check("under the middle: not enough",
        rammp::curb::pose_margin(robot, stab_stance(height, {kStabFl, kStabFr}, lift),
                                 kStabTestAccel, kStabTestAccel)
                .dynamic_cm < 0.0);
  check("8 cm forward: enough",
        rammp::curb::pose_margin(robot,
                                 stab_stance(height, {kStabFl, kStabFr}, lift, Vec2d(8.0, 8.0)),
                                 kStabTestAccel, kStabTestAccel)
                .dynamic_cm >= 3.0);

  // The centre wheels need not stand alike: the front of the support is the line between them, and
  // what counts is where it crosses the centre of mass's line of travel (here the middle) -- their
  // mean, less a little for the line's slant.
  const rammp::curb::PoseMargin even = rammp::curb::pose_margin(
      robot, stab_stance(height, {kStabFl, kStabFr}, lift, Vec2d(8.0, 8.0)), 0.0, 0.0);
  const rammp::curb::PoseMargin uneven = rammp::curb::pose_margin(
      robot, stab_stance(height, {kStabFl, kStabFr}, lift, Vec2d(12.0, 4.0)), 0.0, 0.0);
  check_equal("+12 / +4 stands as +8 / +8, but for the slant", uneven.static_cm,
              even.static_cm * 54.0 / sqrt(54.0 * 54.0 + 8.0 * 8.0), 0.01);

  // The rear pair mirrors it: the centre wheels aft, and it is speeding up,
  // which moves the zero-moment point back, that binds.
  const rammp::curb::PoseMargin rear = rammp::curb::pose_margin(
      robot, stab_stance(height, {kStabRl, kStabRr}, lift, Vec2d(-8.0, -8.0)), kStabTestAccel,
      kStabTestAccel);
  const rammp::curb::PoseMargin front = rammp::curb::pose_margin(
      robot, stab_stance(height, {kStabFl, kStabFr}, lift, Vec2d(8.0, 8.0)), kStabTestAccel,
      kStabTestAccel);
  check_equal("the rear pair mirrors the front", rear.dynamic_cm, front.dynamic_cm, 1e-6);
  check_equal("... and speeding up binds it", rear.dynamic_cm,
              rammp::curb::dynamic_margin(std::vector<Vec2d>{Vec2d(-8.0, -27.0), Vec2d(-8.0, 27.0),
                                                             Vec2d(45.0, -25.0), Vec2d(45.0, 25.0)},
                                          Vec2d(rear.center_of_mass.x(), rear.center_of_mass.y()),
                                          rear.height_cm, Vec2d(1.0, 0.0), kStabTestAccel, 0.0),
              1e-9);
}

TEST_CASE("Curb.Stability.CenterOfMass") {
  rammp::curb::RobotModel robot = stab_test_robot();
  std::vector<Vec2d> xz;
  for (const rammp::curb::ModelLeg &l : robot.legs) {
    xz.push_back(l.zero_pose);
  }
  check("at the zero pose, the centre of mass given",
        nearly_equal(robot.center_of_mass_at(xz), kStabTestCenterOfMass, 1e-12));
  // One corner up 10 cm and 2 cm forward: its 6 kg of 100 moves the centre of mass 0.6 cm up and
  // 0.12 cm forward; a centre wheel walked 8 cm, 7 kg of it, 0.56 cm.
  xz[kStabFl] += Vec2d(2.0, 10.0);
  xz[kStabCr] += Vec2d(8.0, 0.0);
  const Vec3d c = robot.center_of_mass_at(xz);
  check_equal("forward", c.x(), 0.12 + 0.56, 1e-12);
  check_equal("across: the legs move fore/aft and up only", c.y(), 0.0, 1e-12);
  check_equal("up", c.z(), 12.6, 1e-12);
  // No robot mass: the centre of mass stays put.
  robot.mass_kg = 0.0;
  check("no mass given: fixed",
        nearly_equal(robot.center_of_mass_at(xz), kStabTestCenterOfMass, 1e-12));

  // The tuning's centre of mass: center_of_mass, its X from the deprecated
  // center_of_mass_x while center_of_mass.x() is 0.
  Tuning tuning;
  tuning.center_of_mass_x = 1.5f;
  tuning.center_of_mass = Vec3d(0.0, -0.2, 11.0);
  check("CenterOfMassX stands in for an unset X",
        nearly_equal(rammp::curb::tuned_center_of_mass(tuning), Vec3d(1.5, -0.2, 11.0), 1e-6));
  tuning.center_of_mass[0] = -0.4;
  check("CenterOfMass.x() wins once set",
        nearly_equal(rammp::curb::tuned_center_of_mass(tuning), Vec3d(-0.4, -0.2, 11.0), 1e-6));

  // Built from legs: each 4-bar's zero pose its wheel at crank 0, and the
  // masses checked.
  std::vector<LegSpec> legs;
  for (int i = 0; i < 6; ++i) {
    LegSpec &leg = legs.emplace_back();
    leg.name = std::string(stab_test_wheel_name[i]);
    leg.kind = (i == kStabCl || i == kStabCr) ? LegKind::FIVE_BAR : LegKind::FOUR_BAR;
    leg.four_bar = stab_parallelogram_leg();
    leg.wheel.position = kStabTestWheelXy[i];
    leg.wheel_radius_cm = static_cast<float>(kStabTestRadiusCm);
    leg.moving_mass_kg = 6.0f;
  }
  tuning.robot_mass_kg = 100.0f;
  std::vector<Vec2d> zeros;
  zeros.assign(6, Vec2d(0.5, 7.0));
  rammp::curb::RobotModel built;
  std::string why;
  check("a sound robot builds", rammp::curb::build_robot_model(legs, tuning, zeros, built, why));
  bool valid = false;
  const Vec2d crank0 = rammp::linkage::compute_wheel_center(legs[kStabFl].four_bar, 0.0f, valid);
  check("a 4-bar's zero pose: its wheel at crank 0",
        valid && nearly_equal(built.legs[kStabFl].zero_pose, crank0, 1e-9));
  check("a 5-bar's zero pose: as given",
        nearly_equal(built.legs[kStabCl].zero_pose, Vec2d(0.5, 7.0), 1e-9));
  check("the tuned centre of mass",
        nearly_equal(built.center_of_mass, Vec3d(-0.4, -0.2, 11.0), 1e-6));
  check_equal("a tread touches across the tyre's width when no contact width is set",
              built.legs[kStabFl].contact_width_cm,
              static_cast<double>(legs[kStabFl].tyre_width_cm), 1e-9);
  legs[kStabFl].contact_width_cm = 2.5f;
  check("... and across its contact width when one is",
        rammp::curb::build_robot_model(legs, tuning, zeros, built, why) &&
            nearly_equal(built.legs[kStabFl].contact_width_cm, 2.5, 1e-9));
  legs[kStabRr].moving_mass_kg = -1.0f;
  check_not("a negative moving mass refuses",
            rammp::curb::build_robot_model(legs, tuning, zeros, built, why));
  check(text("... naming the leg: %s", why), mentions(why, "RR"));
  legs[kStabRr].moving_mass_kg = 80.0f;
  check_not("legs heavier than the robot refuse",
            rammp::curb::build_robot_model(legs, tuning, zeros, built, why));
}

namespace {
/**
 * The point of a cylinder (centre C, unit axle A, radius R, tread W wide) lowest against the plane
 * of gradient G, by brute force: every point of its surface on a fine mesh, the least z - G . (x,
 * y) (proportional to its height over the plane along the normal).
 */
Vec3d stab_brute_contact(const Vec3d &c, const Vec3d &a, const Vec2d &g, double r, double w) {
  const Vec3d u = unit(cross(a, abs(a.z()) < 0.9 ? Vec3d(0.0, 0.0, 1.0) : Vec3d(1.0, 0.0, 0.0)));
  const Vec3d v = cross(a, u);
  Vec3d best = c;
  double least = std::numeric_limits<double>::max();
  for (int k = 0; k <= 40; ++k) {
    const Vec3d across = a * (w * (k / 40.0 - 0.5));
    for (double t = 0.0; t < 2.0 * std::numbers::pi; t += 2e-4) {
      const Vec3d p = c + across + (u * cos(t) + v * sin(t)) * r;
      const double height = p.z() - g.x() * p.x() - g.y() * p.y();
      if (height < least) {
        least = height;
        best = p;
      }
    }
  }
  return best;
}
} // namespace

TEST_CASE("Curb.Stability.ContactPoint") {
  using rammp::curb::wheel_contact;
  const double r = kStabTestRadiusCm;
  const double w = 6.0;
  const Vec3d c(10.0, -4.0, 30.0);
  const Vec3d level(0.0, 1.0, 0.0); // the axle of a wheel rolling along +X
  auto tan_of = [](double deg) { return tan(deg_to_rad(deg)); };

  // A slope s along the rolling direction, the axle level: the disc leans R s / sqrt(1 + s^2)
  // uphill of its centre's foot, R / sqrt(1 + s^2) below its centre, and the axle lies along the
  // plane, so the tread touches across its middle.
  for (const double slope_deg : {-6.0, 3.0, 6.0, 10.0}) {
    const double s = tan_of(slope_deg);
    const Vec3d p = wheel_contact(c, level, Vec2d(s, 0.0), r, w);
    const Vec3d brute = stab_brute_contact(c, level, Vec2d(s, 0.0), r, 0.0);
    check_equal(text("%.0f deg along: the contact, by brute force", slope_deg), p.x(), brute.x(),
                2e-3);
    check_equal(text("%.0f deg along: closed form", slope_deg), p.x() - c.x(),
                r * s / sqrt(1.0 + s * s), 1e-9);
    check(text("%.0f deg along: uphill", slope_deg), (p.x() - c.x()) * s >= 0.0);
    check_equal(text("%.0f deg along: under the centre's height", slope_deg), c.z() - p.z(),
                r / sqrt(1.0 + s * s), 1e-9);
    check_equal(text("%.0f deg along: the tread's middle", slope_deg), p.y(), c.y(), 1e-9);
  }

  // A slope across a level axle: a cylinder touches on its uphill rim, half its tread from the
  // middle, straight under its centre fore/aft -- the wheel-centre height rho, R + (W / 2) |g . a|,
  // over the plane under the centre.
  for (const double slope_deg : {-6.0, -2.0, 4.0, 6.0}) {
    const double g = tan_of(slope_deg);
    const Vec3d p = wheel_contact(c, level, Vec2d(0.0, g), r, w);
    const Vec3d brute = stab_brute_contact(c, level, Vec2d(0.0, g), r, w);
    const std::string at = text("%.0f deg across", slope_deg);
    check((at + ": the contact, by brute force"), nearly_equal(p, brute, 2e-3));
    check_equal((at + ": on the uphill rim"), p.y() - c.y(), 0.5 * w * sign(g), 1e-9);
    check_equal((at + ": not fore/aft"), p.x(), c.x(), 1e-9);
    // The centre over the plane through the contact, straight below it.
    const double rho = (c.z() - p.z()) + g * (p.y() - c.y());
    check_equal((at + ": rho"), rho, r + 0.5 * w * abs(g), 1e-9);
    check_equal((at + ": rho as the legs reckon it"), rho,
                rammp::curb::wheel_centre_height(r, w, Vec2d(0.0, g), Vec2d(1.0, 0.0)), 1e-9);
  }

  // Both at once (4 deg along, 4 deg across): brute force.
  {
    const Vec2d g(tan_of(4.0), tan_of(-4.0));
    check("4 + 4 deg: the contact, by brute force",
          nearly_equal(wheel_contact(c, level, g, r, w), stab_brute_contact(c, level, g, r, w),
                       2e-3));
  }

  // The chassis rolled with a 6 deg cross slope, the axle along the plane: the tread touches across
  // its middle, R along the plane's normal from the centre -- R sin(6 deg) uphill of the centre's
  // foot.
  {
    const double g = tan_of(6.0);
    const Vec3d axle = unit(Vec3d(0.0, 1.0, g));
    const Vec3d n = unit(Vec3d(0.0, -g, 1.0));
    const Vec3d p = wheel_contact(c, axle, Vec2d(0.0, g), r, w);
    check("rolled with the slope: R along the normal", nearly_equal(p, c - n * r, 1e-9));
    check_equal("... R sin(6 deg) uphill", p.y() - c.y(), r * sin(deg_to_rad(6.0)), 1e-9);
  }

  // On flat ground with the chassis rolled 2 deg (+Y up), the lower rim.
  {
    const double roll = deg_to_rad(2.0);
    const Vec3d axle(0.0, cos(roll), sin(roll));
    const Vec3d p = wheel_contact(c, axle, Vec2d{}, r, w);
    check("rolled 2 deg on flat ground: by brute force",
          nearly_equal(p, stab_brute_contact(c, axle, Vec2d{}, r, w), 2e-3));
    check_equal("... on the lower rim", dot(p - c, axle), -0.5 * w, 1e-9);
    check("... either sense of the axle alike",
          nearly_equal(p, wheel_contact(c, -axle, Vec2d{}, r, w), 1e-9));
  }

  // Within kRimContactRampDeg of parallel, part way, in proportion: half a
  // degree across puts it halfway to the rim (sin 0.5 / sin 1 of the way).
  {
    const double half = tan_of(0.5 * rammp::curb::kRimContactRampDeg);
    const Vec3d p = wheel_contact(c, level, Vec2d(0.0, half), r, w);
    const double expected = 0.5 * w * sin(deg_to_rad(0.5 * rammp::curb::kRimContactRampDeg)) /
                            sin(deg_to_rad(rammp::curb::kRimContactRampDeg));
    check_equal("half the ramp across: halfway to the rim", p.y() - c.y(), expected, 1e-9);
    check("flat: the middle, straight under the centre",
          nearly_equal(wheel_contact(c, level, Vec2d{}, r, w), c - Vec3d(0.0, 0.0, r), 1e-12));
    check("no tread: the disc",
          nearly_equal(wheel_contact(c, level, Vec2d(0.0, tan_of(6.0)), r, 0.0),
                       c - Vec3d(0.0, 0.0, r), 1e-12));
  }

  // The robot standing level, every wheel down, on a 6 deg cross slope rising to +Y: each contact
  // is on its uphill rim, so the downhill side of the support polygon comes in by half the tread --
  // the centre wheels' 3 cm there, against the robot's middle.
  {
    rammp::curb::RobotModel robot = stab_test_robot();
    for (int i = 0; i < 6; ++i) {
      robot.legs[i].contact_width_cm = (i == kStabCl || i == kStabCr) ? 6.0 : 4.0;
    }
    std::vector<rammp::curb::PoseLeg> pose = stab_stance(15.0, std::vector<int>());
    const rammp::curb::PoseMargin flat =
        rammp::curb::pose_margin(robot, pose, kStabTestAccel, kStabTestAccel);
    const double g = tan_of(6.0);
    std::vector<Vec2d> expected;
    for (int i = 0; i < 6; ++i) {
      pose[i].gradient = Vec2d(0.0, g);
      expected.push_back(
          Vec2d(pose[i].xz.x(), kStabTestWheelXy[i].y() + 0.5 * robot.legs[i].contact_width_cm));
    }
    const rammp::curb::PoseMargin sloped =
        rammp::curb::pose_margin(robot, pose, kStabTestAccel, kStabTestAccel);
    const Vec2d com(sloped.center_of_mass.x(), sloped.center_of_mass.y());
    check_equal("6 deg across: the uphill rims' polygon", sloped.static_cm,
                rammp::curb::hull_margin(expected, com), 1e-9);
    check(text("... the downhill side 3 cm in (flat %.3f, sloped %.3f)", flat.static_cm,
               sloped.static_cm),
          nearly_equal(flat.static_cm - sloped.static_cm, 3.0, 0.05));
  }
}

TEST_CASE("Curb.Stability.MeasuredMatchesPlanned") {
  // The robot standing level with its front corners up, yawed 30 deg and moved: its margin measured
  // in the world (each wheel's world centre, the chassis frame from its attitude and pivots) is the
  // one planned in the chassis frame.
  const rammp::curb::RobotModel robot = stab_test_robot();
  const std::vector<rammp::curb::PoseLeg> pose =
      stab_stance(15.0, {kStabFl, kStabFr}, 8.0, Vec2d(9.0, 7.0));
  const rammp::curb::PoseMargin planned =
      rammp::curb::pose_margin(robot, pose, kStabTestAccel, kStabTestAccel);

  const double yaw = deg_to_rad(30.0);
  const Vec3d forward(cos(yaw), sin(yaw), 0.0);
  const Vec3d origin(120.0, -40.0, 15.0 - 200.0);
  // Pivots 40 cm fore/aft of the origin and 10 cm up, their mean 10 cm up.
  rammp::curb::ChassisFrame frame = rammp::curb::chassis_frame_from(
      forward, 0.0, 0.0, origin + Vec3d(0.0, 0.0, 10.0), Vec3d(0.0, 0.0, 10.0));
  check("level: the origin back where it was", nearly_equal(frame.origin, origin, 1e-9));
  std::vector<Vec2d> xz;
  std::vector<rammp::curb::MeasuredWheel> wheels;
  for (int i = 0; i < 6; ++i) {
    xz.push_back(pose[i].xz);
    rammp::curb::MeasuredWheel &w = wheels.emplace_back();
    w.centre = frame.to_world(Vec3d(pose[i].xz.x(), kStabTestWheelXy[i].y(), pose[i].xz.y()));
    w.support = pose[i].support;
  }
  const rammp::curb::PoseMargin measured = rammp::curb::measured_margin(
      robot, frame, xz, wheels, Vec2d(forward.x(), forward.y()), kStabTestAccel, kStabTestAccel);
  check_equal("level and yawed: the same margin standing", measured.static_cm, planned.static_cm,
              1e-6);
  check_equal("... and braking or speeding up", measured.dynamic_cm, planned.dynamic_cm, 1e-6);
  check_equal("... the same height", measured.height_cm, planned.height_cm, 1e-6);

  // Pitched 3 deg nose up about the origin, the same legs: the centre of mass, CoM.z over the
  // origin, swings back by CoM.z sin(3 deg) -- and so does every wheel, by its own height. Against
  // the front of the support (the centre wheels, below the origin) the margin falls by the
  // difference.
  const double pitch = deg_to_rad(3.0);
  // The pivots 10 cm up the chassis' Z, which leans back as the nose rises.
  const Vec3d up(-forward.x() * sin(pitch), -forward.y() * sin(pitch), cos(pitch));
  frame = rammp::curb::chassis_frame_from(forward, pitch, 0.0, origin + up * 10.0,
                                          Vec3d(0.0, 0.0, 10.0));
  check("pitched: the origin where it was", nearly_equal(frame.origin, origin, 1e-9));
  check("pitched: X rises at the nose",
        frame.x.z() > 0.0 && nearly_equal(frame.x.z(), sin(pitch), 1e-12));
  for (int i = 0; i < 6; ++i) {
    wheels[i].centre =
        frame.to_world(Vec3d(pose[i].xz.x(), kStabTestWheelXy[i].y(), pose[i].xz.y()));
  }
  const rammp::curb::PoseMargin pitched = rammp::curb::measured_margin(
      robot, frame, xz, wheels, Vec2d(forward.x(), forward.y()), 0.0, 0.0);
  // The front support line is where the centre wheels stand: their x, z.
  const double front = 0.5 * (9.0 + 7.0);
  const double centre_z = pose[kStabCl].xz.y();
  const double expected =
      (front * cos(pitch) - centre_z * sin(pitch)) -
      (planned.center_of_mass.x() * cos(pitch) - planned.center_of_mass.z() * sin(pitch));
  check_equal("pitched 3 deg: the centre of mass and the wheels swing back by their heights",
              pitched.static_cm, expected * 54.0 / sqrt(54.0 * 54.0 + 2.0 * 2.0), 1e-3);
  check("... which the level margin does not see",
        !nearly_equal(pitched.static_cm, planned.static_cm, 0.1));

  // On a 6 deg slope rising to the chassis' -Y, yawed as above, every tread 5 cm wide. Level, the
  // margin measured is the one planned (each tread on its uphill rim). Rolled 6 deg with the slope,
  // every tread touches across its middle, R along the plane's normal from its centre.
  {
    rammp::curb::RobotModel wide = stab_test_robot();
    for (rammp::curb::ModelLeg &l : wide.legs) {
      l.contact_width_cm = 5.0;
    }
    const double g = tan(deg_to_rad(6.0));
    const Vec2d right_w(-forward.y(), forward.x()); // the chassis' +Y in the world
    const Vec2d gw = right_w * -g;
    std::vector<rammp::curb::PoseLeg> sloped = pose;
    for (rammp::curb::PoseLeg &p : sloped) {
      p.gradient = Vec2d(0.0, -g);
    }
    const rammp::curb::PoseMargin planned_sloped =
        rammp::curb::pose_margin(wide, sloped, kStabTestAccel, kStabTestAccel);
    rammp::curb::ChassisFrame level_frame =
        rammp::curb::chassis_frame_from(forward, 0.0, 0.0, origin, Vec3d{});
    for (int i = 0; i < 6; ++i) {
      wheels[i].centre =
          level_frame.to_world(Vec3d(pose[i].xz.x(), kStabTestWheelXy[i].y(), pose[i].xz.y()));
      wheels[i].gradient = gw;
    }
    const rammp::curb::PoseMargin measured_sloped =
        rammp::curb::measured_margin(wide, level_frame, xz, wheels, Vec2d(forward.x(), forward.y()),
                                     kStabTestAccel, kStabTestAccel);
    check_equal("level on a cross slope: the same margin standing", measured_sloped.static_cm,
                planned_sloped.static_cm, 1e-6);
    check_equal("... and braking or speeding up", measured_sloped.dynamic_cm,
                planned_sloped.dynamic_cm, 1e-6);
    check_equal("... the same height", measured_sloped.height_cm, planned_sloped.height_cm, 1e-6);

    // Rolled with the slope: +Y down.
    const rammp::curb::ChassisFrame rolled =
        rammp::curb::chassis_frame_from(forward, 0.0, -atan(g), origin, Vec3d{});
    const Vec3d n = unit(Vec3d(-gw.x(), -gw.y(), 1.0));
    std::vector<Vec2d> contacts;
    for (int i = 0; i < 6; ++i) {
      wheels[i].centre =
          rolled.to_world(Vec3d(pose[i].xz.x(), kStabTestWheelXy[i].y(), pose[i].xz.y()));
      if (wheels[i].support) {
        const Vec3d c = wheels[i].centre - n * kStabTestRadiusCm;
        contacts.push_back(Vec2d(c.x(), c.y()));
      }
    }
    const Vec3d com = rolled.to_world(wide.center_of_mass_at(xz));
    const rammp::curb::PoseMargin rolled_margin = rammp::curb::measured_margin(
        wide, rolled, xz, wheels, Vec2d(forward.x(), forward.y()), 0.0, 0.0);
    check_equal("rolled with the slope: each tread R along the normal", rolled_margin.static_cm,
                rammp::curb::hull_margin(contacts, Vec2d(com.x(), com.y())), 1e-9);
  }
}

TEST_CASE("Curb.RobotModel.FourBarTable") {
  const linkage::FourBarSpec spec = stab_parallelogram_leg();
  rammp::curb::FourBarTable table;
  if (!check("a sound leg tabulates", table.build(spec))) {
    return;
  }
  const Vec2d range = rammp::linkage::get_height_range(spec);
  check_equal("its lowest height, the crank sweep's", table.height_range().x(), range.x(), 1e-3);
  check_equal("its highest", table.height_range().y(), range.y(), 1e-3);
  // Against the crank solver, between the samples too.
  for (double z = range.x() + 0.01; z < range.y(); z += 0.37) {
    bool reachable = false;
    float wheel_x = 0.0f;
    const float crank =
        rammp::linkage::solve_crank_for_height(spec, static_cast<float>(z), reachable, wheel_x);
    check_equal(text("z %.2f: fore/aft", z), table.x_at(z), static_cast<double>(wheel_x), 0.01);
    check_equal(text("z %.2f: crank", z), table.crank_at(z), static_cast<double>(crank), 1e-3);
  }
  // Beyond the range, held at its ends.
  check_equal("below the range: the lowest wheel's x", table.x_at(range.x() - 5.0),
              table.x_at(range.x()), 1e-12);
  check_equal("above it: the highest's", table.x_at(range.y() + 5.0), table.x_at(range.y()), 1e-12);
  // A leg that does not close over its range has no table.
  linkage::FourBarSpec broken = spec;
  broken.coupler_length = 40.0f;
  check_not("a leg that does not close has no table", table.build(broken));
  check_not("... and is left empty", table.is_valid());
}

TEST_CASE("Curb.RobotModel.FiveBarGrid") {
  // The knee-limited test 5-bar's reach, gridded from its own test (as the
  // controller grids a leg from its 5-bar controller's own test).
  const linkage::FiveBarSpec spec = stab_knee_limited_five_bar();
  auto reaches = [&spec](double x, double z) {
    bool reachable = false;
    rammp::linkage::solve_ik(spec, Vec2d(x, z), reachable);
    return reachable;
  };
  rammp::curb::FiveBarGrid grid;
  grid.build(reaches, Vec2d(-20.0, 20.0), Vec2d(-15.0, 20.0));
  if (!check("built", grid.is_valid() && grid.count_reachable() > 0)) {
    return;
  }
  // Every cell is the test's answer at its centre.
  int wrong = 0;
  for (double z = -15.0; z <= 20.0; z += 0.25) {
    for (double x = -20.0; x <= 20.0; x += 1.0) {
      wrong += grid.contains(x, z) != reaches(x, z) ? 1 : 0;
    }
  }
  check_equal("cells that disagree with the reach test", wrong, 0);
  check_not("outside the grid: not reachable", grid.contains(0.0, 30.0));
  // At x = 0 the column spans the knee-limited span, to a cell.
  const Vec2d span = grid.height_range_at(0.0);
  const double ceiling = stab_knee_height_at_zero_x(kStabKneeMostBend);
  const double floor = stab_knee_height_at_zero_x(kStabKneeLeastBend);
  check(text("its top %.2f within a cell under the knee-limited ceiling %.3f", span.y(), ceiling),
        span.y() <= ceiling && span.y() > ceiling - rammp::curb::kFiveBarGridZStepCm);
  check(text("its bottom %.2f within a cell over the floor %.3f", span.x(), floor),
        span.x() >= floor && span.x() < floor + rammp::curb::kFiveBarGridZStepCm);
  // The row through the middle of the span reaches either way of x = 0,
  // symmetrically.
  const Vec2d row = grid.x_range_at(0.5 * (ceiling + floor));
  check("the middle row reaches fore and aft", row.x() < 0.0 && row.y() > 0.0);
  check_equal("... as far each way, to a cell", -row.x(), row.y(),
              rammp::curb::kFiveBarGridXStepCm);
  check("a column outside the grid: none",
        grid.height_range_at(40.0).x() > grid.height_range_at(40.0).y());
}
