// Tests for the curb planner's robot model: built from a robot's legs and tuning, what its
// stability takes of it, and the 4-bar table and 5-bar grid it keeps. Every number is made up, no
// robot's own.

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
 * A made-up robot's wheels (chassis x, y), in leg order: front -Y,
 * front +Y, centre -Y, centre +Y, rear -Y, rear +Y.
 */
const Vec2d kStabTestWheelXy[6] = {Vec2d(45.0, -25.0), Vec2d(45.0, 25.0),   Vec2d(0.0, -27.0),
                                   Vec2d(0.0, 27.0),   Vec2d(-45.0, -25.0), Vec2d(-45.0, 25.0)};
constexpr int kStabFl = 0, kStabCl = 2, kStabCr = 3, kStabRr = 5;
const char *stab_test_wheel_name[6] = {"FL", "FR", "CL", "CR", "RL", "RR"};
constexpr double kStabTestRadiusCm = 9.0;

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

TEST_CASE("Curb.RobotModel.Built") {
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

TEST_CASE("Curb.RobotModel.AsItsStabilityTakesIt") {
  // A model's legs have more to them than a stability::Leg: each is found all the same, and what is
  // reckoned from it is what the model itself says.
  RobotModel model;
  model.center_of_mass = Vec3d(1.0, 0.5, 12.0);
  model.mass_kg = 100.0;
  std::vector<Vec2d> xz;
  std::vector<PoseLeg> pose;
  for (int i = 0; i < 6; ++i) {
    ModelLeg &leg = model.legs.emplace_back();
    leg.y = kStabTestWheelXy[i].y();
    leg.radius_cm = kStabTestRadiusCm + i;
    leg.moving_mass_kg = 5.0 + i;
    leg.zero_pose = Vec2d(kStabTestWheelXy[i].x(), 9.0);
    xz.push_back(leg.zero_pose + Vec2d(1.0 * i, -0.5 * i));
    pose.push_back({xz.back(), i != kStabFl, Vec2d{}});
  }
  model.seat.has = true;
  model.seat.zero_pivot = Vec2d(-5.0, 40.0);
  model.seat.mechanism_mass_kg = 10.0;
  model.seat.payload_mass_kg = 20.0;
  model.seat.payload_offset = Vec2d(2.0, 25.0);
  model.seat.x_range = Vec2d(-20.0, 5.0);

  const stability::Robot robot = model;
  check_equal("as many legs", count(robot.legs), 6);
  bool same = true;
  for (int i = 0; i < 6; ++i) {
    same = same && &robot.legs[i] == &model.legs[i];
  }
  check("each the model's own, not a copy", same);
  check("its centre of mass",
        model.center_of_mass_at(xz) == stability::center_of_mass_at(robot, xz));
  const MeasuredSeat seat{true, Vec2d(-12.0, 45.0), 0.1};
  const Vec3d with_seat = model.center_of_mass_at(xz, seat.pivot, seat.pitch_rad);
  check("... with its seat elsewhere",
        with_seat == stability::center_of_mass_at(robot, xz, seat) &&
            !nearly_equal(with_seat, model.center_of_mass_at(xz), 0.1));
  const PoseMargin a = pose_margin(model, pose, seat, 60.0, 60.0);
  const PoseMargin b = stability::pose_margin(robot, pose, seat, 60.0, 60.0);
  check("its margin",
        a.dynamic_cm == b.dynamic_cm && a.center_of_mass == with_seat && a.support == 5);
}

TEST_CASE("Curb.RobotModel.WheelCentreHeight") {
  // The height the legs hold a wheel's centre at over a slope across a level axle (rho,
  // wheel_centre_height) is the one its contact is reckoned at (wheel_contact).
  const double r = kStabTestRadiusCm;
  const double w = 6.0;
  const Vec3d c(10.0, -4.0, 30.0);
  for (const double slope_deg : {-6.0, -2.0, 4.0, 6.0}) {
    const double g = tan(deg_to_rad(slope_deg));
    const Vec3d p = wheel_contact(c, Vec3d(0.0, 1.0, 0.0), Vec2d(0.0, g), r, w);
    check_equal(text("%.0f deg across", slope_deg), (c.z() - p.z()) + g * (p.y() - c.y()),
                wheel_centre_height(r, w, Vec2d(0.0, g), Vec2d(1.0, 0.0)), 1e-9);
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
