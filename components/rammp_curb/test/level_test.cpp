// Tests for the curb controller's level base.
//
// The attitude loop's signs, deadband, freeze and clamps; the support legs' share of a correction;
// what the terrain does to each leg against the plan's level ground; the surfaces' bias; the
// per-side drive roles; the lift a tilted chassis gives a swinging wheel; where the level-in
// starts, the attitude loop finishing it, and the cap on one that runs late; a lifted wheel's
// clearance height over a path; the chassis' path through a corridor; and a 4-bar crank read a hair
// past its stop. Every number is made up -- the made-up six-wheeled robot of the terrain tests
// (corners 90 cm apart fore/aft and 50 across, the middle pair 54 across), on 9 cm wheels -- no
// robot's own.

#include <limits>
#include <span>
#include <string>
#include <vector>

#include "check.hpp"

#include "rammp_curb/level.hpp"
#include "rammp_curb/speed_law.hpp"
#include "rammp_curb/terrain_fit.hpp"
#include "rammp_linkage/four_bar.hpp"
#include "rammp_linkage/four_bar_spec.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/small_vector.hpp"
#include "rammp_support/text.hpp"

using namespace rammp;
using namespace rammp::test;
using namespace rammp::curb;

namespace {
/** TestNearlyEqual on doubles, whatever the floats and doubles fed it. */
void check_near(const std::string &what, double actual, double expected, double tolerance) {
  check_equal(what, actual, expected, tolerance);
}

constexpr float kLevelKp = 0.3f;
constexpr float kLevelKi = 2.0f;
constexpr float kLevelBand = 0.15f;
constexpr float kLevelMaxDeg = 3.0f;

/**
 * The made-up robot's wheels (chassis x, y): front, centre, rear, each
 * side; their radius and contact width (cm).
 */
const Vec2d kWheelXy[6] = {Vec2d(45.0, -25.0), Vec2d(45.0, 25.0),   Vec2d(0.0, -27.0),
                           Vec2d(0.0, 27.0),   Vec2d(-45.0, -25.0), Vec2d(-45.0, 25.0)};
constexpr double kTestRadiusCm = 9.0;
constexpr double kTestContactCm = 5.0;

/**
 * A plane through Z at the origin with the given slope (deg) falling
 * away towards -Dir (world xy).
 */
Plane sloped_plane(double z, double slope_deg, const Vec2d &dir) {
  Plane p;
  p.origin = Vec3d(0.0, 0.0, z);
  p.gradient = unit(dir) * tan(deg_to_rad(slope_deg));
  return p;
}

/** Two parallel planes Step apart, an edge square to +X at X = edge_x. */
Terrain two_planes(const Plane &near_side, double step, double edge_x) {
  Terrain t;
  t.valid = true;
  t.edge_normal = Vec2d(1.0, 0.0);
  t.edge_direction = Vec2d(0.0, 1.0);
  t.edge_point = Vec3d(edge_x, 0.0, near_side.height_at(Vec2d(edge_x, 0.0)));
  t.near_side = near_side;
  t.far_side = near_side;
  t.far_side.origin[2] += step;
  t.step_height_cm = static_cast<float>(step);
  t.step_height_range_cm = Vec2d(step, step);
  return t;
}

/** The robot's wheels at chassis origin At (world xy), heading +X. */
std::vector<rammp::curb::TerrainLeg> robot(const Vec2d &at, int far_wheels = 0) {
  std::vector<rammp::curb::TerrainLeg> out;
  for (int i = 0; i < 6; ++i) {
    rammp::curb::TerrainLeg &l = out.emplace_back();
    l.xy = at + kWheelXy[i];
    l.far_side = i < far_wheels;
    l.radius_cm = kTestRadiusCm;
    l.contact_width_cm = kTestContactCm;
    l.roll_direction = Vec2d(1.0, 0.0);
  }
  return out;
}

/**
 * A parallelogram crank-rocker whose rocker stops sit where the crank's range ends: the crank turns
 * the rocker one for one, so a crank read past its range puts the rocker past its stop and the leg
 * does not close.
 */
linkage::FourBarSpec stopped_leg() {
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
  spec.rocker_range = Vec2d(-0.6, 0.6);
  return spec;
}
} // namespace

TEST_CASE("Curb.Level.AttitudeLoop") {
  using rammp::curb::AttitudeLoop;
  {
    // 1.15 deg nose up, 0.1 s: the error past the deadband is 1.0, the
    // integral 2 * 1.0 * 0.1 = 0.2, the proportional term 0.3.
    AttitudeLoop loop;
    const Vec2d c =
        loop.tick(Vec2d(1.15, 0.0), 0.1f, true, kLevelKp, kLevelKi, kLevelBand, kLevelMaxDeg);
    check_near("nose up: a positive pitch correction, Ki e dt + Kp e", c.x(), 0.5, 1e-5);
    check_near("no roll error, no roll correction", c.y(), 0.0, 1e-9);
    const Vec2d r =
        loop.tick(Vec2d(0.0, -1.15), 0.1f, true, kLevelKp, kLevelKi, kLevelBand, kLevelMaxDeg);
    check_near("the pitch integral is kept", r.x(), 0.2, 1e-5);
    check_near("+Y down: a negative roll correction", r.y(), -0.5, 1e-5);
  }
  {
    // Within the deadband nothing moves, the integral included.
    AttitudeLoop loop;
    for (int i = 0; i < 100; ++i) {
      loop.tick(Vec2d(0.14, -0.14), 0.01f, true, kLevelKp, kLevelKi, kLevelBand, kLevelMaxDeg);
    }
    check("errors inside the deadband are left alone", nearly_zero(loop.get_correction(), 1e-9));
    check_near("the deadband is taken off, not a threshold", rammp::curb::deadband(0.5f, 0.15f),
               0.35f, 1e-6f);
    check_near("either way", rammp::curb::deadband(-0.5f, 0.15f), -0.35f, 1e-6f);
  }
  {
    // Frozen: the integral holds, the proportional term still acts.
    AttitudeLoop loop;
    loop.tick(Vec2d(1.15, 0.0), 0.1f, true, kLevelKp, kLevelKi, kLevelBand, kLevelMaxDeg);
    const Vec2d c =
        loop.tick(Vec2d(2.15, 0.0), 0.5f, false, kLevelKp, kLevelKi, kLevelBand, kLevelMaxDeg);
    check_near("frozen: the integral does not move", loop.get_integral().x(), 0.2, 1e-5);
    check_near("frozen: the proportional term still acts", c.x(), 0.2 + 0.3 * 2.0, 1e-5);
  }
  {
    // Wound up: the integral and the whole correction stop at the limit.
    AttitudeLoop loop;
    for (int i = 0; i < 1000; ++i) {
      loop.tick(Vec2d(5.0, -5.0), 0.01f, true, kLevelKp, kLevelKi, kLevelBand, kLevelMaxDeg);
    }
    check_near("the integral is clamped to the limit", loop.get_integral().x(), kLevelMaxDeg, 1e-5);
    check_near("so is the correction", loop.get_correction().x(), kLevelMaxDeg, 1e-5);
    check_near("either way", loop.get_correction().y(), -kLevelMaxDeg, 1e-5);
    // And it comes off at once when the error turns: no windup beyond it.
    const Vec2d c =
        loop.tick(Vec2d(-1.15, 0.0), 0.01f, true, kLevelKp, kLevelKi, kLevelBand, kLevelMaxDeg);
    check("unwinding starts from the limit", c.x() < kLevelMaxDeg - 0.29);
  }
}

TEST_CASE("Curb.Level.Correction") {
  std::vector<Vec2d> xy;
  for (const Vec2d &p : kWheelXy) {
    xy.push_back(p);
  }
  const double tan1 = tan(deg_to_rad(1.0));
  {
    // Nose up corrected by 1 deg: the front legs retract (their wheels go
    // up the chassis), the rear ones extend, about the support's middle.
    const SmallVector<bool, 8> all = {true, true, true, true, true, true};
    std::vector<float> dz;
    dz.assign(6, 0.0f);
    rammp::curb::attitude_offsets(xy, all, Vec2d(1.0, 0.0), dz);
    check_near("a front leg rises 45 tan(1 deg)", dz[0], 45.0 * tan1, 1e-4);
    check_near("a rear leg falls as much", dz[5], -45.0 * tan1, 1e-4);
    check_near("a centre leg stays", dz[2], 0.0, 1e-4);
    float sum = 0.0f;
    for (const float v : dz) {
      sum += v;
    }
    check_near("a pure rotation: the support's mean height stays", sum, 0.0f, 1e-4f);
  }
  {
    // The front axle lifted: the rotation is about the centre and rear
    // wheels' middle, and the lifted legs are left alone.
    const SmallVector<bool, 8> support = {false, false, true, true, true, true};
    std::vector<float> dz;
    dz.assign(6, 0.0f);
    rammp::curb::attitude_offsets(xy, support, Vec2d(1.0, 0.0), dz);
    check_near("a lifted leg is not turned", dz[1], 0.0, 1e-6);
    check_near("centre: 22.5 cm ahead of the support's middle", dz[3], 22.5 * tan1, 1e-4);
    check_near("rear: 22.5 cm behind it", dz[4], -22.5 * tan1, 1e-4);
  }
  {
    // +Y side up corrected: the +Y legs retract.
    const SmallVector<bool, 8> all = {true, true, true, true, true, true};
    std::vector<float> dz;
    dz.assign(6, 0.0f);
    rammp::curb::attitude_offsets(xy, all, Vec2d(0.0, 1.0), dz);
    check("+Y up: the +Y legs rise", dz[1] > 0.0f && dz[3] > 0.0f && dz[5] > 0.0f);
    check("and the -Y legs fall", dz[0] < 0.0f && dz[2] < 0.0f && dz[4] < 0.0f);
    check_near("by y tan(roll)", dz[3], kWheelXy[3].y() * tan1, 1e-4);
  }
}

TEST_CASE("Curb.Level.TerrainOffsets") {
  using rammp::curb::terrain_offsets;
  const double ground_z = 7.0;
  {
    // Level ground at ground_z: the level-ground plan exactly.
    const Terrain t = two_planes(sloped_plane(ground_z, 0.0, Vec2d(1.0, 0.0)), 15.0, 200.0);
    std::vector<double> out;
    out.assign(6, 1.0);
    const double d = terrain_offsets(t, robot(Vec2d(0.0, 0.0), 2), ground_z, 15.0, Vec2d{}, out);
    check_near("level ground: no reference shift", d, 0.0, 1e-9);
    for (int i = 0; i < 6; ++i) {
      check_near(text("level ground: leg %d where the plan puts it", i), out[i], 0.0, 1e-9);
    }
  }
  // A 6 deg slope falling away 30 deg off the heading: each leg sits by its
  // own wheel's ground against the others', plus rho less its radius.
  const Vec2d fall(cos(deg_to_rad(30.0)), sin(deg_to_rad(30.0)));
  const Plane near_side = sloped_plane(10.0, 6.0, fall);
  const Terrain t = two_planes(near_side, 15.0, 200.0);
  std::vector<double> a, b, c, biased;
  a.assign(6, 0.0);
  b.assign(6, 0.0);
  c.assign(6, 0.0);
  biased.assign(6, 0.0);
  const double da = terrain_offsets(t, robot(Vec2d(0.0, 0.0)), ground_z, 15.0, Vec2d{}, a);
  check_near("the reference is the mean of the wheels' ground over GroundZ", da,
             near_side.height_at(Vec2d{}) - ground_z, 1e-9);
  const double rho = rammp::curb::wheel_centre_height(kTestRadiusCm, kTestContactCm,
                                                      near_side.gradient, Vec2d(1.0, 0.0));
  check("rho on the slope is more than the radius", rho > kTestRadiusCm + 0.1);
  for (int i = 0; i < 6; ++i) {
    const double expected =
        near_side.height_at(kWheelXy[i]) - near_side.height_at(Vec2d{}) + rho - kTestRadiusCm;
    check_near(text("leg %d: its ground against the others', plus rho - R", i), a[i], expected,
               1e-9);
  }
  // The robot moved 37 cm on along the heading and 5 across: on one plane
  // every leg keeps its offset -- the reference moves with the ground.
  terrain_offsets(t, robot(Vec2d(37.0, 5.0)), ground_z, 15.0, Vec2d{}, b);
  // And with its front axle already on the far side, which here is the near
  // plane raised by exactly the step its level stands for: the same.
  terrain_offsets(t, robot(Vec2d(0.0, 0.0), 2), ground_z, 15.0, Vec2d{}, c);
  for (int i = 0; i < 6; ++i) {
    check_near(text("leg %d: unchanged as the robot moves over the plane", i), b[i], a[i], 1e-9);
    check_near(text("leg %d: unchanged on a far side a step up", i), c[i], a[i], 1e-9);
  }
  // A bias on the near surface raises every near wheel's ground: the
  // reference moves with it and the legs keep their places.
  const double d_biased =
      terrain_offsets(t, robot(Vec2d(0.0, 0.0)), ground_z, 15.0, Vec2d(0.4, 0.0), biased);
  check_near("a bias moves the reference", d_biased, da + 0.4, 1e-9);
  for (int i = 0; i < 6; ++i) {
    check_near(text("leg %d: a bias on every wheel's surface leaves it be", i), biased[i], a[i],
               1e-9);
  }
  // A far side 3 cm higher than its level: the far wheels sit 3 cm higher against the near ones,
  // the reference taking a third of it (two wheels of six).
  {
    Terrain high = t;
    high.far_side.origin[2] += 3.0;
    std::vector<double> far2;
    far2.assign(6, 0.0);
    const double d2 =
        terrain_offsets(high, robot(Vec2d(0.0, 0.0), 2), ground_z, 15.0, Vec2d{}, far2);
    check_near("the reference takes the mean", d2, da + 1.0, 1e-9);
    check_near("a far wheel sits 2 cm over the plan against the mean", far2[0] - a[0], 2.0, 1e-9);
    check_near("a near wheel 1 cm under it", far2[4] - a[4], -1.0, 1e-9);
  }
}

TEST_CASE("Curb.Level.PlaneBias") {
  using rammp::curb::PlaneBias;
  {
    // Followed with a 0.5 s time constant: about 63 % of the way after it.
    PlaneBias bias;
    const float dt = 0.001f;
    const std::vector<float> residuals = {1.0f, 1.0f, 1.0f};
    for (int i = 0; i < 500; ++i) {
      bias.tick(residuals, dt);
    }
    check_near("one time constant: 1 - 1/e of the way", bias.get(), 1.0f - exp(-1.0f), 0.01f);
  }
  {
    // The lowest: wheels carrying little float over their surface, and do
    // not move it.
    PlaneBias bias;
    const std::vector<float> residuals = {0.6f, -0.2f, 0.6f, 1.4f};
    for (int i = 0; i < 5000; ++i) {
      bias.tick(residuals, 0.001f);
    }
    check_near("the lowest planted wheel says where the surface is", bias.get(), -0.2f, 1e-3f);
  }
  {
    // Clamped, and held on fewer than kMinWheelsForBias wheels.
    PlaneBias bias;
    const std::vector<float> far_side = {9.0f, 9.0f, 9.0f};
    for (int i = 0; i < 5000; ++i) {
      bias.tick(far_side, 0.001f);
    }
    check_near("never more than MaxPlaneBiasCm", bias.get(), rammp::curb::kMaxPlaneBiasCm, 1e-4f);
    // Two wheels alone may both be floating: they do not move it.
    const std::vector<float> two = {-1.0f, -1.0f};
    bias.tick(two, 1.0f);
    check_near("two wheels alone do not move it", bias.get(), rammp::curb::kMaxPlaneBiasCm, 1e-4f);
    // Two known to carry do.
    bias.tick(two, 100.0f, 2);
    check_near("two that carry do", bias.get(), -1.0f, 1e-4f);
  }
}

TEST_CASE("Curb.Level.DriveRoles") {
  using rammp::curb::DriveWheel;
  using Role = WheelDrive;
  auto roles = [](std::span<const DriveWheel> wheels) {
    SmallVector<bool, 8> out;
    out.assign(count(wheels), false);
    rammp::curb::drive_roles(wheels, out);
    return out;
  };
  {
    // Corner fallbacks and centre mains, all planted: the mains drive.
    std::vector<DriveWheel> w = {{Role::FALLBACK, false, true}, {Role::FALLBACK, true, true},
                                 {Role::MAIN, false, true},     {Role::MAIN, true, true},
                                 {Role::FALLBACK, false, true}, {Role::FALLBACK, true, true}};
    SmallVector<bool, 8> d = roles(w);
    check("planted mains drive", d[2] && d[3]);
    check("their fallbacks roll free", !d[0] && !d[1] && !d[4] && !d[5]);
    // The -Y main off the ground: that side's fallbacks take over, the
    // other side keeps its main.
    w[2].planted = false;
    d = roles(w);
    check_not("a lifted main does not drive", d[2]);
    check("its side's fallbacks drive", d[0] && d[4]);
    check("the other side's main still drives", d[3]);
    check("and its fallbacks still roll free", !d[1] && !d[5]);
  }
  {
    // Assist always; passive never; a side without a main hands its
    // fallbacks the drive.
    const std::vector<DriveWheel> w = {{Role::ASSIST, false, false}, {Role::ASSIST, true, true},
                                       {Role::MAIN, false, true},    {Role::FALLBACK, true, true},
                                       {Role::PASSIVE, false, true}, {Role::PASSIVE, true, false}};
    const SmallVector<bool, 8> d = roles(w);
    check("an assist wheel drives, lifted (spun to ground speed) or not", d[0] && d[1]);
    check("a passive one never does", !d[4] && !d[5]);
    check("a fallback on a side with no main drives", d[3]);
  }
}

TEST_CASE("Curb.Level.SwingTilt") {
  using rammp::curb::swing_tilt_raise;
  const float two = deg_to_rad(2.0f);
  check_near("nose up: a rear wheel is raised by |x| sin(pitch)",
             swing_tilt_raise(-45.0f, 0.0f, two, 0.0f), 45.0f * sin(two), 1e-4f);
  check_equal("and a front one is not lowered", swing_tilt_raise(45.0f, 0.0f, two, 0.0f), 0.0f);
  check_near("+Y down: a +Y wheel is raised by y sin(roll)",
             swing_tilt_raise(0.0f, 25.0f, 0.0f, -two), 25.0f * sin(two), 1e-4f);
  check_equal("and a -Y one is not lowered", swing_tilt_raise(0.0f, -25.0f, 0.0f, -two), 0.0f);
  check_near("pitch and roll add", swing_tilt_raise(-45.0f, 25.0f, two, -two),
             (45.0f + 25.0f) * sin(two), 1e-4f);
}

TEST_CASE("Curb.Level.LevelIn") {
  using rammp::curb::late_level_speed;
  using rammp::curb::level_in_start_cm;
  const float line = rammp::curb::kLevelBeforeEdgeCm;
  const float lag = rammp::curb::kDriveLagSeconds;
  check_near("square on: the line, the margin, the level-in's distance and the chassis' lag",
             level_in_start_cm(0.5f, 35.0f, 0.0f),
             line + rammp::curb::kLevelInMarginCm +
                 35.0f * (0.5f + rammp::curb::kLevelInSpareSeconds + lag),
             1e-4f);
  check_near("at 10 deg the line is further along the heading",
             level_in_start_cm(0.5f, 35.0f, 10.0f) - level_in_start_cm(0.5f, 35.0f, 0.0f),
             line / cos(deg_to_rad(10.0f)) - line, 1e-3f);
  check_equal("past the line: no nearer",
              late_level_speed(line + 0.5f, 0.0f, 0.0f, 0.3f, 60.0f, 0.0f, lag), 0.0f);
  check("late: slowed", late_level_speed(line + 10.0f, 0.0f, 0.0f, 0.5f, 60.0f, 0.0f, lag) < 20.0f);
  check("still to start, the time after the gate counts",
        late_level_speed(100.0f, 0.0f, 60.0f, 0.5f, 60.0f, 0.0f, lag) < 20.0f);
  check("a chassis running on behind its command has less room",
        late_level_speed(line + 20.0f, 0.0f, 0.0f, 0.05f, 60.0f, 30.0f, lag) <
            late_level_speed(line + 20.0f, 0.0f, 0.0f, 0.05f, 60.0f, 0.0f, lag));

  // The robot driven at 35 cm/s, the command ramped at 60 cm/s^2 under the cap, from 80 cm out, its
  // level-in starting where level_in_start_cm puts it for a level-in planned at 0.6 s. The chassis
  // follows the command as a first-order lag (none, 0.1 s, and kDriveLagSeconds), and the cap is
  // fed its speed. Taking 0.6 s it is never slowed. Taking 2.5 s it is slowed so as to reach the
  // line no sooner than it is level, and goes on at full speed after. Never done -- its time left
  // stuck at 0.05 s, always nearly there -- it brakes to rest short of the line: the chassis, not
  // just its command.
  const float planned = 0.6f;
  for (const float chassis_lag : {0.0f, 0.1f, lag}) {
    for (const float takes : {0.6f, 2.5f, -1.0f}) {
      const bool never = takes < 0.0f;
      const float start_at = level_in_start_cm(planned, 35.0f, 0.0f);
      const float dt = 1.0f / 120.0f;
      float distance = 80.0f;
      float command = 35.0f;
      float chassis = 35.0f;
      float least = command;
      float started = -1.0f;
      float t = 0.0f;
      bool level = false;
      float nearest = distance;
      const std::string Case = text("chassis lag %.2f s, level-in %s", chassis_lag,
                                    never ? "never done" : text("taking %.1f s", takes));
      for (int i = 0; i < 2400 && distance > 0.0f; ++i, t += dt) {
        if (started < 0.0f && distance <= start_at) {
          started = t;
        }
        level = level || (!never && started >= 0.0f && t - started >= takes);
        const float left =
            started < 0.0f ? planned : (never ? 0.05f : max(0.0f, takes - (t - started)));
        const float gate = started < 0.0f ? distance - start_at : 0.0f;
        const float cap = level ? std::numeric_limits<float>::max()
                                : late_level_speed(distance, 0.0f, gate, left, 60.0f, chassis, lag);
        command = rammp::curb::ramp_speed(command, min(35.0f, cap), 60.0f, 60.0f, dt);
        chassis =
            chassis_lag > 0.0f ? rammp::curb::lag_step(chassis, command, dt, chassis_lag) : command;
        distance -= chassis * dt;
        if (!level) {
          least = min(least, command);
          nearest = min(nearest, distance);
        }
      }
      if (takes == planned) {
        check_near(Case + ": on time, never slowed", least, 35.0f, 1e-3f);
        check(Case + ": on time, across", distance <= 0.0f);
      } else if (!never) {
        check(Case + ": slowed while not level", least < 20.0f);
        check(Case +
                  text(": no nearer the edge than the line before it is level (%.2f cm)", nearest),
              nearest >= line);
        check(Case + ": on again once level", level && distance <= 0.0f);
      } else {
        check(Case + ": stopped", chassis < 0.5f && command < 0.5f);
        check(Case + text(": the chassis short of the line (%.2f cm)", nearest),
              nearest >= line && distance >= line);
      }
    }
  }
}

TEST_CASE("Curb.Level.LevelInTrims") {
  // The level-in, with what the controller does each tick: the attitude loop
  // (LevelState::tick_attitude), then the level-in's latches (tick_level_in). The base comes out of
  // the drive stance's pitch over 0.3 s, as the support legs' commands catch up with the terrain;
  // the legs alone then leave it Leaves off level (servo sag, a drive wheel's preload rocking it).
  // The loop's correction turns the base back by what it has applied, the legs taking it up a servo
  // lag later.
  const Tuning tuning;
  const float dt = 1.0f / 120.0f;
  const float catch_up = 0.3f;
  const Vec2d stance(2.8, 0.0);
  for (const Vec2d &leaves : {Vec2d(1.6, -1.3), Vec2d(0.5, 0.2), Vec2d(-2.5, 0.0)}) {
    const std::string Case = text("left %+.1f / %+.1f deg", leaves.x(), leaves.y());
    rammp::curb::LevelState state;
    Vec2d applied = Vec2d{};
    Vec2d measured = stance;
    float levelled_at = -1.0f;
    Vec2d at_latch = Vec2d{};
    bool acted_early = false;
    for (float t = 0.0f; t < 4.0f; t += dt) {
      const Vec2d legs = t < catch_up ? stance + (leaves - stance) * (t / catch_up) : leaves;
      measured = legs - applied;
      const Vec2d correction =
          state.tick_attitude(measured, Vec2d{}, dt, /*integrate=*/true, tuning);
      acted_early = acted_early || (t < catch_up && !nearly_zero(correction, 1e-6));
      applied[0] = rammp::curb::lag_step(static_cast<float>(applied.x()),
                                         static_cast<float>(correction.x()), dt, 0.1f);
      applied[1] = rammp::curb::lag_step(static_cast<float>(applied.y()),
                                         static_cast<float>(correction.y()), dt, 0.1f);
      if (state.tick_level_in(/*under_way=*/true, /*caught_up=*/t >= catch_up) &&
          levelled_at < 0.0f) {
        levelled_at = t;
        at_latch = state.filtered_attitude_deg;
      }
    }
    check_not(Case + ": no correction before the legs are on the terrain", acted_early);
    check(Case + text(": levelled in (at %.2f s)", levelled_at),
          levelled_at >= catch_up && levelled_at < catch_up + 1.5f);
    check(Case + ": within 1 deg when it latched",
          abs(at_latch.x()) <= rammp::curb::kLevelInToleranceDeg &&
              abs(at_latch.y()) <= rammp::curb::kLevelInToleranceDeg);
    check(Case + text(": trimmed to the deadband after (%+.2f / %+.2f deg)", measured.x(),
                      measured.y()),
          abs(measured.x()) <= tuning.attitude_deadband_deg + 0.05f &&
              abs(measured.y()) <= tuning.attitude_deadband_deg + 0.05f);
  }
  {
    // Not under way (the approach): nothing latches, the loop stays off.
    rammp::curb::LevelState state;
    state.tick_attitude(Vec2d(0.2, 0.0), Vec2d{}, dt, true, tuning);
    check_not("before the level-in: not done", state.tick_level_in(false, true));
    check_not("before the level-in: the loop off", state.attitude_active);
    check("the loop off: no correction",
          nearly_zero(state.tick_attitude(Vec2d(2.0, 0.0), Vec2d{}, dt, true, tuning), 1e-9));
  }
}

TEST_CASE("Curb.Level.CorridorPath") {
  using rammp::curb::corridor_path;
  const double rate = 1.0;
  {
    // The corridor's floor steps up 8 cm at sample 10; the chassis moves 1 cm a sample at most, and
    // would rather stay at 0. It must start rising 8 samples early, and no sooner.
    std::vector<Vec2d> bands;
    std::vector<double> wish;
    for (int k = 0; k < 20; ++k) {
      bands.push_back(k < 10 ? Vec2d(0.0, 10.0) : Vec2d(8.0, 10.0));
      wish.push_back(0.0);
    }
    std::vector<float> path;
    int stuck = kNone;
    check("a floor that steps up within reach: a path",
          corridor_path(bands, wish, rate, path, stuck));
    check_equal("a sample per band", count(path), count(bands));
    bool inside = count(path) == count(bands), slow = true;
    for (int k = 0; k < count(path); ++k) {
      inside = inside && path[k] >= bands[k].x() - 1e-4 && path[k] <= bands[k].y() + 1e-4;
      slow = slow && (k == 0 || abs(path[k] - path[k - 1]) <= rate + 1e-4);
    }
    check("inside every band", inside);
    check("never faster than the rate", slow);
    if (count(path) == 20) {
      check_near("as low as it may be until it must rise", path[2], 0.0, 1e-4);
      check_near("rising in time: 3 cm five samples out", path[5], 3.0, 1e-4);
      check_near("on the new floor where it begins", path[10], 8.0, 1e-4);
    }
  }
  {
    // The same step, too steep: 8 cm in 5 samples at 1 cm a sample. No
    // path; where it ran dry is said.
    std::vector<Vec2d> bands;
    std::vector<double> wish;
    for (int k = 0; k < 10; ++k) {
      bands.push_back(k < 5 ? Vec2d(0.0, 2.0) : Vec2d(8.0, 10.0));
      wish.push_back(1.0);
    }
    std::vector<float> path;
    int stuck = kNone;
    check_not("a corridor that moves faster than the chassis: no path",
              corridor_path(bands, wish, rate, path, stuck));
    check("where it ran dry, at the step", stuck >= 4 && stuck <= 5);
  }
  {
    // NaN wishes hold the height before; a wish out of reach is
    // approached at the rate.
    const std::vector<Vec2d> bands = {Vec2d(0.0, 10.0), Vec2d(0.0, 10.0), Vec2d(0.0, 10.0),
                                      Vec2d(0.0, 10.0)};
    const std::vector<double> wish = {5.0, NAN, NAN, 2.0};
    std::vector<float> path;
    int stuck = kNone;
    check("a wide corridor: a path", corridor_path(bands, wish, rate, path, stuck));
    if (count(path) == 4) {
      check_near("no wish: it holds", path[2], 5.0, 1e-4);
      check_near("a wish too far: as far as the rate lets it", path[3], 4.0, 1e-4);
    }
  }
}

TEST_CASE("Curb.Level.SwingHeight") {
  // A wheel of radius 10 carried from 60 cm short of a 15 cm edge to 6 cm past it: on level ground,
  // the top plus the radius, as the level-ground plan has it -- climbing or descending.
  std::vector<Vec2d> path;
  for (double x = 40.0; x <= 106.0; x += 2.0) {
    path.push_back(Vec2d(x, 0.0));
  }
  const Vec2d roll(1.0, 0.0);
  const Terrain climb = two_planes(sloped_plane(0.0, 0.0, roll), 15.0, 100.0);
  check_near("a climb: the curb top plus the radius",
             rammp::curb::path_clearance_height(climb, path, roll, 10.0, 6.0, 3.0), 25.0, 1e-6);
  Terrain descent = two_planes(sloped_plane(15.0, 0.0, roll), -15.0, 100.0);
  check_near("a descent: the top it leaves plus the radius",
             rammp::curb::path_clearance_height(descent, path, roll, 10.0, 6.0, 2.0), 25.0, 1e-6);
  // The top rising 6 deg away from the edge: the highest point of the
  // crossing is where it lands, about 6 cm past the edge.
  Terrain rising = climb;
  rising.far_side = sloped_plane(15.0 - 100.0 * tan(deg_to_rad(6.0)), 6.0, roll);
  const double top = rammp::curb::path_clearance_height(rising, path, roll, 10.0, 6.0, 3.0);
  check("a rising top: higher where the wheel lands",
        top > 15.0 + 6.0 * tan(deg_to_rad(6.0)) + 10.0 - 1e-3 &&
            top < 15.0 + 6.5 * tan(deg_to_rad(6.0)) + 10.2);
}

TEST_CASE("Curb.Level.CrankPastItsStop") {
  const linkage::FourBarSpec spec = stopped_leg();
  const float tol = rammp::curb::kCrankReadingToleranceRad;
  Vec2d wheel;
  float used = 0.0f;
  bool clamped = true;
  {
    bool valid = false;
    rammp::linkage::compute_wheel_center(spec, -0.6f - 0.5f * tol, valid);
    check_not("the fixture: just past the range, the leg does not close", valid);
  }
  check("inside the range: measured",
        rammp::curb::measure_four_bar_crank(spec, 0.1f, tol, wheel, used, clamped));
  check_not("inside the range: as read", clamped);
  check_equal("inside the range: the reading used", used, 0.1f);
  for (const float end : {-0.6f, 0.6f}) {
    const float reading = end + sign(end) * 0.5f * tol;
    check(text("a hair past %+.1f: measured", end),
          rammp::curb::measure_four_bar_crank(spec, reading, tol, wheel, used, clamped));
    check("a hair past: taken at the end", clamped && used == end);
    bool valid = false;
    const Vec2d at_end = rammp::linkage::compute_wheel_center(spec, end, valid);
    check("a hair past: where the end puts the wheel", valid && nearly_equal(wheel, at_end, 1e-6));
    check_not(text("well past %+.1f: not measured", end),
              rammp::curb::measure_four_bar_crank(spec, end + sign(end) * 2.0f * tol, tol, wheel,
                                                  used, clamped));
  }
}
