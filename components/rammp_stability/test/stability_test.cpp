// Tests for how far a robot is from tipping.
//
// The convex-hull margin against closed forms and brute force; the shift of the zero-moment point
// under braking and speeding up; the centre of mass the legs' moving masses carry; where a wheel
// touches a slope; which wheels a six-wheeled robot may lift at once (same-side corner and centre
// pairs tip it, a front pair needs the centre wheels forward); the margin as measured in the world
// against the one planned in the chassis frame; and a seat that moves with its rider. Every number
// is made up -- a six-wheeled robot (corners 90 cm apart fore/aft and 50 across, the middle pair 54
// across) on 9 cm wheels, of 100 kg -- no robot's own.

#include <iterator>
#include <limits>
#include <numbers>
#include <span>
#include <string>
#include <type_traits>
#include <vector>

#include "check.hpp"

#include "rammp_math/math.hpp"
#include "rammp_stability/margin.hpp"
#include "rammp_stability/robot.hpp"
#include "rammp_stability/support_hull.hpp"
#include "rammp_stability/wheel_contact.hpp"
#include "rammp_support/lists.hpp"
#include "rammp_support/text.hpp"

using namespace rammp;
using namespace rammp::test;
using namespace rammp::stability;

/** How often memory was asked for so far: counted in allocations_test.cpp. */
int allocations();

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

/** A robot with its legs, which a stability::Robot only looks at. */
struct Made {
  std::vector<Leg> legs;
  Seat seat;
  Vec3d center_of_mass = kStabTestCenterOfMass;
  double mass_kg = kStabTestMassKg;
  operator Robot() const { return {legs, seat, center_of_mass, mass_kg}; }
};

/** The made-up robot, its zero pose every wheel at its (x, y) and kStabTestZeroZ. */
Made stab_test_robot() {
  Made m;
  for (int i = 0; i < 6; ++i) {
    Leg &l = m.legs.emplace_back();
    l.y = kStabTestWheelXy[i].y();
    l.radius_cm = kStabTestRadiusCm;
    l.moving_mass_kg =
        (i == kStabCl || i == kStabCr) ? kStabTestCentreMassKg : kStabTestCornerMassKg;
    l.zero_pose = Vec2d(kStabTestWheelXy[i].x(), kStabTestZeroZ);
  }
  return m;
}

/** Of the robot as it is made here: with no seat that moves. */
PoseMargin pose_margin(const Robot &robot, std::span<const PoseLeg> pose, double acceleration,
                       double deceleration) {
  return stability::pose_margin(robot, pose, MeasuredSeat(), acceleration, deceleration);
}
PoseMargin measured_margin(const Robot &robot, const ChassisFrame &frame,
                           std::span<const Vec2d> leg_xz, std::span<const MeasuredWheel> wheels,
                           const Vec2d &heading, double acceleration, double deceleration) {
  return stability::measured_margin(robot, frame, leg_xz, wheels, MeasuredSeat(), heading,
                                    acceleration, deceleration);
}

/**
 * Standing level on flat ground with the chassis origin Height over it, every wheel down but those
 * in Lifted, raised lift_cm; the centre wheels at centre_x (cm fore/aft, -Y side first).
 */
std::vector<PoseLeg> stab_stance(double height, const std::vector<int> &lifted,
                                 double lift_cm = 8.0, const Vec2d &centre_x = Vec2d{}) {
  std::vector<PoseLeg> pose;
  for (int i = 0; i < 6; ++i) {
    PoseLeg &p = pose.emplace_back();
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

} // namespace

TEST_CASE("Stability.HullMargin") {
  using rammp::stability::hull_margin;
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

TEST_CASE("Stability.ZmpShift") {
  // h a / g: 25 cm up at 60 cm/s^2 is 1.53 cm.
  check_equal("h 25 cm at 60 cm/s^2", zmp_shift_cm(25.0, 60.0), 25.0 * 60.0 / 980.665, 1e-9);
  check_equal("... 1.53 cm", zmp_shift_cm(25.0, 60.0), 1.53, 0.005);
  check_equal("standing still: none", zmp_shift_cm(25.0, 0.0), 0.0, 1e-12);

  // A box 20 long and 40 wide, the centre of mass 2 cm ahead of its middle, 25 cm up, heading +X:
  // braking moves the zero-moment point forward, towards the front edge 8 cm away; speeding up
  // moves it back, towards the rear edge 12 cm away. The dynamic margin is the less of the two.
  const std::vector<Vec2d> wide = {Vec2d(10.0, 20.0), Vec2d(-10.0, -20.0), Vec2d(10.0, -20.0),
                                   Vec2d(-10.0, 20.0)};
  const double shift = zmp_shift_cm(25.0, 60.0);
  check_equal("braking binds: 8 - h a / g",
              dynamic_margin(wide, Vec2d(2.0, 0.0), 25.0, Vec2d(1.0, 0.0), 60.0, 60.0), 8.0 - shift,
              1e-9);
  check_equal("braking harder binds harder",
              dynamic_margin(wide, Vec2d(6.0, 0.0), 25.0, Vec2d(1.0, 0.0), 60.0, 120.0),
              4.0 - zmp_shift_cm(25.0, 120.0), 1e-9);
  check_equal("speeding up binds when the centre of mass is near the rear",
              dynamic_margin(wide, Vec2d(-8.0, 0.0), 25.0, Vec2d(1.0, 0.0), 60.0, 60.0),
              2.0 - shift, 1e-9);
  check_equal("standing still is the static margin",
              dynamic_margin(wide, Vec2d(2.0, 0.0), 25.0, Vec2d(1.0, 0.0), 0.0, 0.0), 8.0, 1e-9);
  // A box 20 long and 10 wide, heading along its width: the sides bind.
  const std::vector<Vec2d> narrow = {Vec2d(10.0, 5.0), Vec2d(-10.0, -5.0), Vec2d(10.0, -5.0),
                                     Vec2d(-10.0, 5.0)};
  check_equal("heading across: the sides bind",
              dynamic_margin(narrow, Vec2d(0.0, 0.0), 25.0, Vec2d(0.0, 1.0), 60.0, 60.0),
              5.0 - shift, 1e-9);
}

TEST_CASE("Stability.SameSideForbidden") {
  // The made-up robot standing level, chassis origin 15 cm up, the centre wheels under the middle,
  // wheels lifted 8 cm. A corner and the centre wheel on its own side leave the centre of mass on
  // the diagonal between the other corners (or past it); so do both fronts with a centre, or a
  // centre with both rears. Any one wheel, the two centres, the diagonal pairs and the zig-zag
  // triples leave plenty.
  const Made robot = stab_test_robot();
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
    const PoseMargin m =
        pose_margin(robot, stab_stance(15.0, c.lifted), kStabTestAccel, kStabTestAccel);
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
  const PoseMargin pair =
      pose_margin(robot, stab_stance(15.0, {kStabFl, kStabCl}), kStabTestAccel, kStabTestAccel);
  check_equal("FL+CL: the centre of mass on the diagonal from FR to RL", pair.static_cm, 0.0, 0.05);
  // The zig-zag triple: the triangle FR, CL, RR, its slanted sides 17.7 cm
  // from the middle.
  const PoseMargin zig =
      pose_margin(robot, stab_stance(15.0, {kStabFl, kStabCr, kStabRl}), 0.0, 0.0);
  check_equal("FL+CR+RL: 17.7 cm in", zig.static_cm, 27.0 * 45.0 / sqrt(45.0 * 45.0 + 52.0 * 52.0),
              0.05);
}

TEST_CASE("Stability.AxlePairNeedsShift") {
  // Both front corners up: the robot stands on the centre wheels and the rear corners, the front of
  // its support the line between the centre wheels. With them under the middle the centre of mass
  // is on that line; the margin needs them forward of it, by more than the shift braking puts on
  // the zero-moment point -- and walking them forward carries their own mass, and the centre of
  // mass, with them.
  const Made robot = stab_test_robot();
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
    return xc - cx - zmp_shift_cm(cz + height, kStabTestAccel);
  };
  double previous = -std::numeric_limits<double>::max();
  for (const double xc : {0.0, 2.0, 4.0, 6.0, 8.0, 12.0, 16.0}) {
    const PoseMargin m =
        pose_margin(robot, stab_stance(height, {kStabFl, kStabFr}, lift, Vec2d(xc, xc)),
                    kStabTestAccel, kStabTestAccel);
    check_equal(text("centre wheels %+.0f cm: the closed form", xc), m.dynamic_cm, expected(xc),
                1e-6);
    check(text("centre wheels %+.0f cm: further forward is steadier", xc), m.dynamic_cm > previous);
    previous = m.dynamic_cm;
  }
  check("under the middle: not enough",
        pose_margin(robot, stab_stance(height, {kStabFl, kStabFr}, lift), kStabTestAccel,
                    kStabTestAccel)
                .dynamic_cm < 0.0);
  check("8 cm forward: enough",
        pose_margin(robot, stab_stance(height, {kStabFl, kStabFr}, lift, Vec2d(8.0, 8.0)),
                    kStabTestAccel, kStabTestAccel)
                .dynamic_cm >= 3.0);

  // The centre wheels need not stand alike: the front of the support is the line between them, and
  // what counts is where it crosses the centre of mass's line of travel (here the middle) -- their
  // mean, less a little for the line's slant.
  const PoseMargin even =
      pose_margin(robot, stab_stance(height, {kStabFl, kStabFr}, lift, Vec2d(8.0, 8.0)), 0.0, 0.0);
  const PoseMargin uneven =
      pose_margin(robot, stab_stance(height, {kStabFl, kStabFr}, lift, Vec2d(12.0, 4.0)), 0.0, 0.0);
  check_equal("+12 / +4 stands as +8 / +8, but for the slant", uneven.static_cm,
              even.static_cm * 54.0 / sqrt(54.0 * 54.0 + 8.0 * 8.0), 0.01);

  // The rear pair mirrors it: the centre wheels aft, and it is speeding up,
  // which moves the zero-moment point back, that binds.
  const PoseMargin rear =
      pose_margin(robot, stab_stance(height, {kStabRl, kStabRr}, lift, Vec2d(-8.0, -8.0)),
                  kStabTestAccel, kStabTestAccel);
  const PoseMargin front =
      pose_margin(robot, stab_stance(height, {kStabFl, kStabFr}, lift, Vec2d(8.0, 8.0)),
                  kStabTestAccel, kStabTestAccel);
  check_equal("the rear pair mirrors the front", rear.dynamic_cm, front.dynamic_cm, 1e-6);
  check_equal("... and speeding up binds it", rear.dynamic_cm,
              dynamic_margin(std::vector<Vec2d>{Vec2d(-8.0, -27.0), Vec2d(-8.0, 27.0),
                                                Vec2d(45.0, -25.0), Vec2d(45.0, 25.0)},
                             Vec2d(rear.center_of_mass.x(), rear.center_of_mass.y()),
                             rear.height_cm, Vec2d(1.0, 0.0), kStabTestAccel, 0.0),
              1e-9);
}

TEST_CASE("Stability.CenterOfMass") {
  Made robot = stab_test_robot();
  std::vector<Vec2d> xz;
  for (const Leg &l : robot.legs) {
    xz.push_back(l.zero_pose);
  }
  check("at the zero pose, the centre of mass given",
        nearly_equal(center_of_mass_at(robot, xz), kStabTestCenterOfMass, 1e-12));
  // One corner up 10 cm and 2 cm forward: its 6 kg of 100 moves the centre of mass 0.6 cm up and
  // 0.12 cm forward; a centre wheel walked 8 cm, 7 kg of it, 0.56 cm.
  xz[kStabFl] += Vec2d(2.0, 10.0);
  xz[kStabCr] += Vec2d(8.0, 0.0);
  const Vec3d c = center_of_mass_at(robot, xz);
  check_equal("forward", c.x(), 0.12 + 0.56, 1e-12);
  check_equal("across: the legs move fore/aft and up only", c.y(), 0.0, 1e-12);
  check_equal("up", c.z(), 12.6, 1e-12);
  // No robot mass: the centre of mass stays put.
  robot.mass_kg = 0.0;
  check("no mass given: fixed",
        nearly_equal(center_of_mass_at(robot, xz), kStabTestCenterOfMass, 1e-12));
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

TEST_CASE("Stability.ContactPoint") {
  using rammp::stability::wheel_contact;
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
    const double half = tan_of(0.5 * kRimContactRampDeg);
    const Vec3d p = wheel_contact(c, level, Vec2d(0.0, half), r, w);
    const double expected =
        0.5 * w * sin(deg_to_rad(0.5 * kRimContactRampDeg)) / sin(deg_to_rad(kRimContactRampDeg));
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
    Made robot = stab_test_robot();
    for (int i = 0; i < 6; ++i) {
      robot.legs[i].contact_width_cm = (i == kStabCl || i == kStabCr) ? 6.0 : 4.0;
    }
    std::vector<PoseLeg> pose = stab_stance(15.0, std::vector<int>());
    const PoseMargin flat = pose_margin(robot, pose, kStabTestAccel, kStabTestAccel);
    const double g = tan_of(6.0);
    std::vector<Vec2d> expected;
    for (int i = 0; i < 6; ++i) {
      pose[i].gradient = Vec2d(0.0, g);
      expected.push_back(
          Vec2d(pose[i].xz.x(), kStabTestWheelXy[i].y() + 0.5 * robot.legs[i].contact_width_cm));
    }
    const PoseMargin sloped = pose_margin(robot, pose, kStabTestAccel, kStabTestAccel);
    const Vec2d com(sloped.center_of_mass.x(), sloped.center_of_mass.y());
    check_equal("6 deg across: the uphill rims' polygon", sloped.static_cm,
                hull_margin(expected, com), 1e-9);
    check(text("... the downhill side 3 cm in (flat %.3f, sloped %.3f)", flat.static_cm,
               sloped.static_cm),
          nearly_equal(flat.static_cm - sloped.static_cm, 3.0, 0.05));
  }
}

TEST_CASE("Stability.MeasuredMatchesPlanned") {
  // The robot standing level with its front corners up, yawed 30 deg and moved: its margin measured
  // in the world (each wheel's world centre, the chassis frame from its attitude and pivots) is the
  // one planned in the chassis frame.
  const Made robot = stab_test_robot();
  const std::vector<PoseLeg> pose = stab_stance(15.0, {kStabFl, kStabFr}, 8.0, Vec2d(9.0, 7.0));
  const PoseMargin planned = pose_margin(robot, pose, kStabTestAccel, kStabTestAccel);

  const double yaw = deg_to_rad(30.0);
  const Vec3d forward(cos(yaw), sin(yaw), 0.0);
  const Vec3d origin(120.0, -40.0, 15.0 - 200.0);
  // Pivots 40 cm fore/aft of the origin and 10 cm up, their mean 10 cm up.
  ChassisFrame frame =
      chassis_frame_from(forward, 0.0, 0.0, origin + Vec3d(0.0, 0.0, 10.0), Vec3d(0.0, 0.0, 10.0));
  check("level: the origin back where it was", nearly_equal(frame.origin, origin, 1e-9));
  std::vector<Vec2d> xz;
  std::vector<MeasuredWheel> wheels;
  for (int i = 0; i < 6; ++i) {
    xz.push_back(pose[i].xz);
    MeasuredWheel &w = wheels.emplace_back();
    w.centre = frame.to_world(Vec3d(pose[i].xz.x(), kStabTestWheelXy[i].y(), pose[i].xz.y()));
    w.support = pose[i].support;
  }
  const PoseMargin measured = measured_margin(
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
  frame = chassis_frame_from(forward, pitch, 0.0, origin + up * 10.0, Vec3d(0.0, 0.0, 10.0));
  check("pitched: the origin where it was", nearly_equal(frame.origin, origin, 1e-9));
  check("pitched: X rises at the nose",
        frame.x.z() > 0.0 && nearly_equal(frame.x.z(), sin(pitch), 1e-12));
  for (int i = 0; i < 6; ++i) {
    wheels[i].centre =
        frame.to_world(Vec3d(pose[i].xz.x(), kStabTestWheelXy[i].y(), pose[i].xz.y()));
  }
  const PoseMargin pitched =
      measured_margin(robot, frame, xz, wheels, Vec2d(forward.x(), forward.y()), 0.0, 0.0);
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
    Made wide = stab_test_robot();
    for (Leg &l : wide.legs) {
      l.contact_width_cm = 5.0;
    }
    const double g = tan(deg_to_rad(6.0));
    const Vec2d right_w(-forward.y(), forward.x()); // the chassis' +Y in the world
    const Vec2d gw = right_w * -g;
    std::vector<PoseLeg> sloped = pose;
    for (PoseLeg &p : sloped) {
      p.gradient = Vec2d(0.0, -g);
    }
    const PoseMargin planned_sloped = pose_margin(wide, sloped, kStabTestAccel, kStabTestAccel);
    ChassisFrame level_frame = chassis_frame_from(forward, 0.0, 0.0, origin, Vec3d{});
    for (int i = 0; i < 6; ++i) {
      wheels[i].centre =
          level_frame.to_world(Vec3d(pose[i].xz.x(), kStabTestWheelXy[i].y(), pose[i].xz.y()));
      wheels[i].gradient = gw;
    }
    const PoseMargin measured_sloped =
        measured_margin(wide, level_frame, xz, wheels, Vec2d(forward.x(), forward.y()),
                        kStabTestAccel, kStabTestAccel);
    check_equal("level on a cross slope: the same margin standing", measured_sloped.static_cm,
                planned_sloped.static_cm, 1e-6);
    check_equal("... and braking or speeding up", measured_sloped.dynamic_cm,
                planned_sloped.dynamic_cm, 1e-6);
    check_equal("... the same height", measured_sloped.height_cm, planned_sloped.height_cm, 1e-6);

    // Rolled with the slope: +Y down.
    const ChassisFrame rolled = chassis_frame_from(forward, 0.0, -atan(g), origin, Vec3d{});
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
    const Vec3d com = rolled.to_world(center_of_mass_at(wide, xz));
    const PoseMargin rolled_margin =
        measured_margin(wide, rolled, xz, wheels, Vec2d(forward.x(), forward.y()), 0.0, 0.0);
    check_equal("rolled with the slope: each tread R along the normal", rolled_margin.static_cm,
                hull_margin(contacts, Vec2d(com.x(), com.y())), 1e-9);
  }
}

TEST_CASE("Stability.Seat") {
  // A seat 10 cm further back and 5 up, its mechanism 10 kg and its rider 20 of the robot's 100: 30
  // % of that way, for the centre of mass. Tilted nose up about its pivot, the rider's lump 30 cm
  // over it and 5 ahead goes back by 30 sin + 5 (1 - cos) and down by 30 (1 - cos) - 5 sin beside.
  Made robot = stab_test_robot();
  robot.seat.has = true;
  robot.seat.zero_pivot = Vec2d(-5.0, 40.0);
  robot.seat.mechanism_mass_kg = 10.0;
  robot.seat.payload_mass_kg = 20.0;
  robot.seat.payload_offset = Vec2d(5.0, 30.0);
  check_equal("what of it moves", robot.seat.moving_mass_kg(), 30.0);
  std::vector<Vec2d> xz;
  for (const Leg &l : robot.legs) {
    xz.push_back(l.zero_pose);
  }
  MeasuredSeat seat{true, Vec2d(-15.0, 45.0), 0.0};
  check("shifted", nearly_equal(center_of_mass_at(robot, xz, seat), Vec3d(-3.0, 0.0, 13.5), 1e-12));
  seat.pitch_rad = 0.2;
  check("and tilted", nearly_equal(center_of_mass_at(robot, xz, seat),
                                   Vec3d(-3.0 - 6.0 * sin(0.2) - 1.0 * (1.0 - cos(0.2)), 0.0,
                                         13.5 - 6.0 * (1.0 - cos(0.2)) + 1.0 * sin(0.2)),
                                   1e-12));
  seat.valid = false;
  check("not measured: as at its zero pose",
        center_of_mass_at(robot, xz, seat) == center_of_mass_at(robot, xz));
  seat.valid = true;
  // The margin takes it along, planned and measured.
  const std::vector<PoseLeg> pose = stab_stance(15.0, {});
  const PoseMargin home = pose_margin(robot, pose, 0.0, 0.0);
  const PoseMargin back = pose_margin(robot, pose, seat, 0.0, 0.0);
  check(text("the margin: %.2f cm, and %.2f with the seat back", home.static_cm, back.static_cm),
        back.center_of_mass.x() < home.center_of_mass.x() - 3.0);
  std::vector<MeasuredWheel> wheels;
  std::vector<Vec2d> at;
  for (int i = 0; i < 6; ++i) {
    at.push_back(pose[i].xz);
    wheels.push_back(
        {Vec3d(pose[i].xz.x(), kStabTestWheelXy[i].y(), pose[i].xz.y()), true, Vec2d{}});
  }
  const PoseMargin measured =
      measured_margin(robot, ChassisFrame(), at, wheels, seat, Vec2d(1.0, 0.0), 0.0, 0.0);
  check_equal("measured as planned", measured.static_cm, back.static_cm, 1e-9);
  robot.seat.has = false;
  check("no seat: the plain robot",
        center_of_mass_at(robot, xz, seat) == center_of_mass_at(robot, xz));
}

TEST_CASE("Stability.WhicheverWay") {
  // Speeding up harder than it brakes, or the other way round: each moves its own way. Wheels that
  // roll 30 deg off the chassis' x, on a chassis both pitched and rolled: each contact where the
  // wheel's own axle, as the chassis carries it, puts it.
  Made robot = stab_test_robot();
  robot.center_of_mass = Vec3d(-10.0, 0.0, 12.0);
  const std::vector<PoseLeg> pose = stab_stance(15.0, {});
  const std::vector<Vec2d> under(std::begin(kStabTestWheelXy), std::end(kStabTestWheelXy));
  const PoseMargin faster = pose_margin(robot, pose, 700.0, 100.0);
  const PoseMargin slower = pose_margin(robot, pose, 100.0, 700.0);
  const Vec2d at(faster.center_of_mass.x(), faster.center_of_mass.y());
  check_equal("planned, speeding up harder", faster.dynamic_cm,
              dynamic_margin(under, at, faster.height_cm, Vec2d(1.0, 0.0), 700.0, 100.0), 1e-9);
  check("... which is nearer to tipping than braking as hard: its mass is behind",
        faster.dynamic_cm < slower.dynamic_cm - 1.0);

  const double turned = deg_to_rad(30.0);
  for (Leg &l : robot.legs) {
    l.roll_direction = Vec2d(cos(turned), sin(turned));
    l.contact_width_cm = 5.0;
  }
  const Vec3d forward(0.0, 1.0, 0.0);
  const ChassisFrame frame =
      chassis_frame_from(forward, deg_to_rad(7.0), deg_to_rad(-11.0), Vec3d{}, Vec3d{});
  check("a frame's axes are square to each other", abs(dot(frame.x, frame.y)) < 1e-12 &&
                                                       abs(dot(frame.x, frame.z)) < 1e-12 &&
                                                       abs(dot(frame.y, frame.z)) < 1e-12);
  check("... the first as high as the pitch has it",
        nearly_equal(frame.x.z(), sin(deg_to_rad(7.0)), 1e-12));
  std::vector<Vec2d> xz;
  std::vector<MeasuredWheel> wheels;
  for (int i = 0; i < 6; ++i) {
    xz.push_back(pose[i].xz);
    MeasuredWheel &w = wheels.emplace_back();
    w.centre = frame.to_world(Vec3d(pose[i].xz.x(), kStabTestWheelXy[i].y(), pose[i].xz.y()));
    w.support = i != kStabFl;
    w.gradient = Vec2d(0.05, -0.1);
  }
  SmallVector<Vec3d, 8> contacts;
  const PoseMargin m = measured_margin(robot, frame, xz, wheels, MeasuredSeat(), Vec2d(0.0, 1.0),
                                       400.0, 100.0, &contacts);
  if (!check_equal("a contact for each wheel", count(contacts), 6)) {
    return;
  }
  const Vec3d axle = frame.to_world(Vec3d(-sin(turned), cos(turned), 0.0));
  std::vector<Vec2d> down;
  double ground = 0.0;
  for (int i = 0; i < 6; ++i) {
    if (!wheels[i].support) {
      check("a lifted wheel's: its centre", contacts[i] == wheels[i].centre);
      continue;
    }
    const Vec3d brute =
        stab_brute_contact(wheels[i].centre, axle, wheels[i].gradient, kStabTestRadiusCm, 5.0);
    check(text("wheel %d's, by brute force", i), nearly_equal(contacts[i], brute, 3e-3));
    down.push_back(Vec2d(contacts[i].x(), contacts[i].y()));
    ground += contacts[i].z() / 5.0;
  }
  const Vec3d com = frame.to_world(center_of_mass_at(robot, xz));
  check_equal("its margin, speeding up harder than it brakes", m.dynamic_cm,
              dynamic_margin(down, Vec2d(com.x(), com.y()), com.z() - ground, Vec2d(0.0, 1.0),
                             400.0, 100.0),
              1e-9);
}

TEST_CASE("Stability.NotKnown") {
  // Something that is no number, wherever it is, and it is not a robot that stands: its margins are
  // the least there are.
  const double none = nan_reading<double>(), inf = infinite_reading<double>();
  const std::vector<PoseLeg> pose = stab_stance(15.0, {kStabFl});
  struct Given {
    Made robot = stab_test_robot();
    std::vector<PoseLeg> pose;
    std::vector<Vec2d> xz;
    std::vector<MeasuredWheel> wheels;
    double pitch = 0.0, roll = 0.0;
    Vec3d forward = Vec3d(1.0, 0.0, 0.0);
    Vec3d origin = Vec3d{};
    MeasuredSeat seat;
    Vec2d heading = Vec2d(1.0, 0.0);
    double acceleration = 60.0, deceleration = 60.0;
  };
  Given good;
  good.robot.seat.has = true;
  good.robot.seat.mechanism_mass_kg = 10.0;
  good.robot.seat.payload_mass_kg = 10.0;
  good.seat = {true, Vec2d{}, 0.0};
  good.pose = pose;
  for (int i = 0; i < 6; ++i) {
    good.xz.push_back(pose[i].xz);
    good.wheels.push_back(
        {Vec3d(pose[i].xz.x(), kStabTestWheelXy[i].y(), pose[i].xz.y()), pose[i].support, Vec2d{}});
  }
  const auto measured = [](const Given &g) {
    const ChassisFrame frame = chassis_frame_from(g.forward, g.pitch, g.roll, g.origin, Vec3d{});
    return measured_margin(g.robot, frame, g.xz, g.wheels, g.seat, g.heading, g.acceleration,
                           g.deceleration);
  };
  const auto planned = [](const Given &g) {
    return pose_margin(g.robot, g.pose, g.seat, g.acceleration, g.deceleration);
  };
  const auto unknown = [](const PoseMargin &m) {
    return m.dynamic_cm < -1e9 && m.static_cm < -1e9 && m.support == 0;
  };
  check("it stands, all known", measured(good).dynamic_cm > 1.0 && planned(good).dynamic_cm > 1.0);
  const auto spoilt = [&](const char *what, auto spoil, bool in_pose, bool in_world) {
    for (const double value : {none, inf, -inf}) {
      Given g = good;
      spoil(g, value);
      check(text("%s: as measured", what), unknown(measured(g)) == in_world);
      check(text("%s: as planned", what), unknown(planned(g)) == in_pose);
    }
  };
  spoilt("the pitch", [](Given &g, double v) { g.pitch = v; }, false, true);
  spoilt("the roll", [](Given &g, double v) { g.roll = v; }, false, true);
  spoilt("the way it faces", [](Given &g, double v) { g.forward[1] = v; }, false, true);
  spoilt("where it is", [](Given &g, double v) { g.origin[2] = v; }, false, true);
  spoilt("a wheel", [](Given &g, double v) { g.wheels[kStabRr].centre[0] = v; }, false, true);
  spoilt(
      "a lifted wheel", [](Given &g, double v) { g.wheels[kStabFl].centre[0] = v; }, false, false);
  spoilt(
      "the ground under one",
      [](Given &g, double v) { g.wheels[kStabCr].gradient[1] = g.pose[kStabCr].gradient[1] = v; },
      true, true);
  spoilt(
      "a leg", [](Given &g, double v) { g.xz[kStabFl][1] = g.pose[kStabFl].xz[1] = v; }, true,
      true);
  spoilt("the seat", [](Given &g, double v) { g.seat.pivot[0] = v; }, true, true);
  spoilt("its pitch", [](Given &g, double v) { g.seat.pitch_rad = v; }, true, true);
  spoilt("the way it goes", [](Given &g, double v) { g.heading[0] = v; }, false, true);
  spoilt("how it brakes", [](Given &g, double v) { g.deceleration = v; }, true, true);
  spoilt("how it speeds up", [](Given &g, double v) { g.acceleration = v; }, true, true);
  spoilt("its mass", [](Given &g, double v) { g.robot.mass_kg = v; }, true, true);
  spoilt("a leg's", [](Given &g, double v) { g.robot.legs[2].moving_mass_kg = v; }, true, true);
  spoilt(
      "the way a wheel rolls", [](Given &g, double v) { g.robot.legs[2].roll_direction[1] = v; },
      true, true);
  spoilt("where a leg is across", [](Given &g, double v) { g.robot.legs[2].y = v; }, true, true);
  spoilt("a wheel's radius", [](Given &g, double v) { g.robot.legs[2].radius_cm = v; }, true, true);
  spoilt(
      "a leg's zero pose", [](Given &g, double v) { g.robot.legs[2].zero_pose[1] = v; }, true,
      true);
  spoilt("the seat's", [](Given &g, double v) { g.robot.seat.zero_pivot[1] = v; }, true, true);
  spoilt("the rider", [](Given &g, double v) { g.robot.seat.payload_mass_kg = v; }, true, true);
  spoilt("... where", [](Given &g, double v) { g.robot.seat.payload_offset[0] = v; }, true, true);
  spoilt("a tread", [](Given &g, double v) { g.robot.legs[2].contact_width_cm = v; }, true, true);
  spoilt(
      "where its mass is", [](Given &g, double v) { g.robot.center_of_mass[0] = v; }, true, true);
  // A seat that is not said to be anywhere, or a robot that has none, is not asked about it.
  spoilt(
      "a seat not measured", [](Given &g, double v) { g.seat = {false, Vec2d(v, v), v}; }, false,
      false);
  spoilt(
      "no seat's",
      [](Given &g, double v) {
        g.robot.seat.has = g.seat.valid = false;
        g.robot.seat.zero_pivot[0] = g.robot.seat.payload_mass_kg = v;
      },
      false, false);
  // A frame that came by way of float is one; one whose axes are not of length 1 is none.
  const auto as_float = [](const Vec3d &v) {
    return Vec3d(static_cast<float>(v.x()), static_cast<float>(v.y()), static_cast<float>(v.z()));
  };
  ChassisFrame frame = chassis_frame_from(Vec3d(0.6, 0.8, 0.0), 0.1, -0.05, Vec3d{}, Vec3d{});
  frame.x = as_float(frame.x);
  frame.y = as_float(frame.y);
  frame.z = as_float(frame.z);
  const auto within = [&](const ChassisFrame &f) {
    return unknown(stability::measured_margin(good.robot, f, good.xz, good.wheels, good.seat,
                                              good.heading, 60.0, 60.0));
  };
  check_not("a frame made in float", within(frame));
  for (int axis = 0; axis < 3; ++axis) {
    ChassisFrame shorter = frame;
    (axis == 0 ? shorter.x : axis == 1 ? shorter.y : shorter.z) *= 0.99;
    check("one with a shorter axis", within(shorter));
  }
  // Nor what cannot be: braking by less than nothing, a seat measured on a robot that is said to
  // have none though what moves with it is given.
  Given odd = good;
  odd.deceleration = -60.0;
  check("braking by less than nothing", unknown(measured(odd)) && unknown(planned(odd)));
  odd = good;
  odd.acceleration = -60.0;
  check("speeding up by less", unknown(measured(odd)) && unknown(planned(odd)));
  odd = good;
  odd.robot.seat.has = false;
  check("a seat, and none", unknown(measured(odd)) && unknown(planned(odd)));
  odd.seat.valid = false;
  check("none, and none measured", !unknown(measured(odd)) && !unknown(planned(odd)));
  // Nor is no direction one.
  Given g = good;
  g.forward = Vec3d{};
  check("facing nowhere", unknown(measured(g)));
  g = good;
  g.heading = Vec2d{};
  check("going nowhere", unknown(measured(g)));
}

TEST_CASE("Stability.LegsWhereTheyAre") {
  // Legs are looked at where they are kept: in an array, in a vector, or as part of something that
  // has more to it, on either side of what a Leg has.
  struct Tagged {
    double before = -1.0;
  };
  struct Own : Tagged, Leg {
    double after = -2.0;
  };
  std::vector<Own> own(3);
  Leg array[3];
  std::vector<Leg> plain(3);
  for (int i = 0; i < 3; ++i) {
    own[i].y = array[i].y = plain[i].y = 10.0 * i;
    own[i].moving_mass_kg = array[i].moving_mass_kg = plain[i].moving_mass_kg = 1.0 + i;
  }
  for (const Legs &legs : {Legs(own), Legs(array), Legs(plain), Legs(std::span<const Own>(own))}) {
    bool right = count(legs) == 3;
    for (int i = 0; right && i < 3; ++i) {
      right = legs[i].y == 10.0 * i && legs[i].moving_mass_kg == 1.0 + i;
    }
    check("all three", right);
  }
  check_equal("none", count(Legs()), 0);
  const std::vector<Own> empty;
  check_equal("an empty list", count(Legs(empty)), 0);
  // One that is gone at the end of the line is not taken; a span, which looks too, is.
  static_assert(!std::is_constructible_v<Legs, std::vector<Leg>>);
  static_assert(!std::is_constructible_v<Legs, const std::vector<Own>>);
  static_assert(std::is_constructible_v<Legs, std::vector<Own> &>);
  static_assert(std::is_constructible_v<Legs, std::span<const Leg>>);
  static_assert(!std::is_constructible_v<Legs, std::vector<double> &>);
}

TEST_CASE("Stability.AllocatesNothing") {
  // For eight legs, every wheel down, with a seat.
  Made robot = stab_test_robot();
  robot.legs.resize(8, robot.legs[0]);
  robot.seat.has = true;
  PoseLeg pose[8];
  MeasuredWheel wheels[8];
  Vec2d xz[8];
  for (int i = 0; i < 8; ++i) {
    pose[i].xz = xz[i] = Vec2d(10.0 * i, 9.0);
    robot.legs[i].y = i % 2 == 0 ? 25.0 : -25.0;
    pose[i].support = wheels[i].support = true;
    wheels[i].centre = Vec3d(10.0 * i, robot.legs[i].y, 9.0);
  }
  const MeasuredSeat seat{true, Vec2d(1.0, 2.0), 0.1};
  const int before = allocations();
  const PoseMargin planned = pose_margin(robot, pose, seat, 60.0, 60.0);
  const PoseMargin measured =
      measured_margin(robot, ChassisFrame(), xz, wheels, seat, Vec2d(1.0, 0.0), 60.0, 60.0);
  const int during = allocations() - before;
  check_equal("allocated", during, 0);
  check("and stands", planned.support == 8 && measured.support == 8);
}
