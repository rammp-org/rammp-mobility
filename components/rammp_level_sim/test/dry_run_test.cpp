// Tests for the level assist's kinematic dry run (rammp_level_sim/dry_run.hpp):
// the made-up grounds, the rest solve on its own, and then the real law
// (Law::step) run once a frame against the dry run's plant -- over ramps,
// cross slopes, crests and sags, a crown, a grade with a cross fall, an
// oblique fold and a slope past the legs' reach, and through the things that
// go wrong: a knock, a stalled leg, legs that travel more or less than the
// law believes, a wrong support set, a stance change and a take-over in the
// middle of a slope, the switch thrown while parked, a noisy and biased
// sensor, joints that sag, and a base wired backwards; and the same grade
// breaks with the sensor a frame late, and at two and three times the pace;
// a hard stop from speed and a knock, against the same with the switch off;
// a stance ramped under a base at rest; a slope past what the clearance
// of wheels carried off the ground allows; a taker's hand-back to a stance
// its pose is centimetres off; and a drive mode switched on a slope, into the
// mode that is levelled and out of it.
//
// Two made-up robots, each at 16, 30 and 60 frames a second: the six-wheeled
// robot of the curb's tests (four corner legs and two centre legs, all
// independent), and one with two independent drive legs and two ganged pairs
// that roll does not reach. Every number is made up; no robot's own.
//
// Beside each test is what it must catch. Each run also logs one line of its
// figures (steady residual, peak, floating-wheel time ...), which together are
// the table of what to expect on a map.

#include "check.hpp"

#include "rammp_level/law.hpp"
#include "rammp_level/types.hpp"
#include "rammp_level_sim/dry_run.hpp"

using namespace rammp;
using namespace rammp::test;

namespace {
using namespace rammp::level;
using namespace rammp::level::sim;

/** With the sensor a frame late, the most the base may be off level
 *  through a break of the whole grade (deg). */
constexpr double kLateSensorPeakBoundDeg = 1.1;
/** At up to three times the usual pace, the most the base may be off
 *  level through a grade break, as a share of the grade (doing nothing
 *  would be all of it). */
constexpr double kSpeedPeakShare = 0.65;

/** The law's ticks the cases are run at (s). */
const double kFrameSeconds[3] = {1.0 / 16.0, 1.0 / 30.0, 1.0 / 60.0};
const char *const kFrameNames[3] = {"16 fps", "30 fps", "60 fps"};

/** One of the two made-up robots, with what the cases ask of it. */
struct Kit {
  const char *name = "";
  Robot robot;
  Tuning tuning;
  /** The grade (deg) and the cross fall (deg) its courses are built at,
   *  and the speed it is driven at (cm/s). */
  double grade_deg = 0.0;
  double cross_deg = 0.0;
  double speed_cm_s = 40.0;
  /** A stance change that tilts it: these legs' baselines move by
   *  ramp_cm (positive retracts). Small enough that they still stand. */
  std::vector<int> ramp_legs;
  double ramp_cm = 0.0;
  /** A support set that is not the true one (bit i: leg i stands). */
  std::uint32_t wrong_mask = 0;
  /** When its first leg meets the ramp of ramp_up at speed_cm_s (s): the
   *  moment to stall that leg so that the stall costs something. */
  double stall_at_seconds = 0.0;
  /** For the base wired backwards: the slope it is parked on (deg) and
   *  a correction limit (deg) its legs can give in full, so that the
   *  runaway stops at the limit and not at the legs' reach. */
  double backwards_ground_deg = 0.0;
  double backwards_limit_deg = 0.0;
  /** How far apart the legs it stands on are (cm; the lesser of fore and
   *  aft and across, as the law takes it): the speed cap keeps it to the
   *  speed at which a grade's end turns the ground 6 deg/s under them. */
  double span_cm = 0.0;
  /** How much correction it may carry at speed (CarryLimit::tuning). */
  CarryTuning carry;
};

/** The six-wheeled robot: four corner legs and two centre legs. */
Kit six_wheel() {
  Kit kit;
  kit.name = "six wheels";
  kit.robot = make_six_wheel_robot();
  kit.grade_deg = 6.0;
  kit.cross_deg = 6.0;
  // The rear pair of legs: the robot then sits back on them, nose up.
  kit.ramp_legs.push_back(4);
  kit.ramp_legs.push_back(5);
  kit.ramp_cm = 1.5;
  // "Only the front legs and one centre leg stand."
  kit.wrong_mask = 0x07;
  // Leg 0 is a front wheel, 45 cm ahead of the origin: on the ramp
  // (at 120 cm) 2.0 s in, at 40 cm/s after the drive's 0.15 s lag.
  kit.stall_at_seconds = 2.2;
  kit.backwards_ground_deg = 3.0;
  kit.backwards_limit_deg = 8.0;
  // 90 cm fore and aft, 54 across.
  kit.span_cm = 54.0;
  return kit;
}

/** Two drive legs and two ganged pairs; roll only on the drive legs, and
 *  capped. Its front pair is carried 4 cm clear, so its grades are kept to
 *  where that pair stays clear of a break. */
Kit drive_pairs() {
  Kit kit;
  kit.name = "drive pairs";
  kit.robot = make_two_drive_pairs_robot();
  kit.tuning.max_correction_deg = Vec2(15.0, 6.0);
  // Its courses show the law's own roll levelling, at a walk. That a robot
  // of this kind is to carry roll at a crawl only (it stands on three
  // points with any) is tried where that rule is the subject
  // (RollCarriedAtACrawlOnly); here the rule is off.
  kit.carry.three_point = false;
  kit.grade_deg = 3.0;
  kit.cross_deg = 5.0;
  kit.ramp_legs.push_back(2);
  kit.ramp_cm = 0.8;
  // "The front pair stands too."
  kit.wrong_mask = 0x0F;
  // Leg 0 is a drive wheel, under the origin: on the ramp 3.15 s in.
  // (The front pair is carried clear and asks nothing before that.)
  // 3.0 s is a whole frame at each of the three rates, so the leg is
  // caught at the same moment in all of them.
  kit.stall_at_seconds = 3.0;
  kit.backwards_ground_deg = -3.0;
  kit.backwards_limit_deg = 7.0;
  // The drive wheels to the rear pair, 40 cm; 56 across.
  kit.span_cm = 40.0;
  return kit;
}

std::vector<Kit> kits() {
  std::vector<Kit> out;
  out.push_back(six_wheel());
  out.push_back(drive_pairs());
  return out;
}

/**
 * A kit for the cases whose subject is how the legs FOLLOW the ground at speed, or what the speed
 * cap and the seat do for that: the crest rule (how much correction a robot may carry at the speed
 * it has, CarryTuning) is off, so that the base is levelled all the way up a slope at any speed, as
 * those cases were written for. What the rule does, and costs, is CarriedAtSpeed's subject.
 */
Kit following_only(Kit kit) {
  kit.carry.crest = false;
  return kit;
}

Options make_options(const Kit &kit, int rate) {
  Options options;
  options.tuning = kit.tuning;
  options.carry = kit.carry;
  options.frame_seconds = kFrameSeconds[rate];
  options.speed_cm_s = kit.speed_cm_s;
  options.max_seconds = 40.0;
  return options;
}

DryEvent make_event(double at_seconds, Event kind, double seconds = 0.0, double value = 0.0,
                    int leg = kNone) {
  DryEvent event;
  event.at_seconds = at_seconds;
  event.kind = kind;
  event.seconds = seconds;
  event.value = value;
  event.leg = leg;
  return event;
}

/** How much a slope of Deg rises over length_cm (cm). */
double rise(double length_cm, double deg) { return length_cm * tan(deg_to_rad(deg)); }

/** Flat, then a grade of Deg from X = 120 for length_cm, then flat. */
Ground ramp_up(double deg, double length_cm) {
  const Vec2d knots[2] = {Vec2d(120.0, 0.0), Vec2d(120.0 + length_cm, rise(length_cm, deg))};
  return profile(knots);
}

/** Each wheel's contact point at the stance (chassis frame, cm). */
std::vector<Vec3d> stance_bottoms(const Robot &robot) {
  std::vector<Vec3d> out;
  for (const RobotLeg &leg : robot.legs) {
    if (leg.pair_half_track_cm > 0.0) {
      out.push_back(
          Vec3d(leg.xy.x(), leg.xy.y() - leg.pair_half_track_cm, leg.stance_z - leg.radius_cm));
      out.push_back(
          Vec3d(leg.xy.x(), leg.xy.y() + leg.pair_half_track_cm, leg.stance_z - leg.radius_cm));
    } else {
      out.push_back(Vec3d(leg.xy.x(), leg.xy.y(), leg.stance_z - leg.radius_cm));
    }
  }
  return out;
}

/** The most the base was off level between two times (deg), from a trace. */
double peak_tilt_between(const Result &result, const Tuning &tuning, double from_seconds,
                         double to_seconds) {
  double most = 0.0;
  for (const Sample &sample : result.trace) {
    if (sample.seconds >= from_seconds && sample.seconds <= to_seconds) {
      most = max(most,
                 inclination(sample.true_attitude_deg - cast<double>(tuning.level_reference_deg)));
    }
  }
  return most;
}

/** One line of a run's figures, for the table. */
void report(const Kit &kit, const std::string &trial, int rate, const Result &result) {
  note(text("%s | %s | %s | steady %.2f deg | peak %.2f deg | lag %.2f s | wanted "
            "%.2f deg/s %.2f deg/s2 | true %.2f deg/s | floating %.2f s (longest "
            "%.2f) | at reach %.2f s | scale >= %.2f | mean %.1f cm/s | %.1f s",
            kit.name, trial, kFrameNames[rate], result.steady_residual_deg, result.peak_tilt_deg,
            result.longest_off_level_seconds, result.max_wanted_rate_deg_per_sec,
            result.max_wanted_accel_deg_per_sec2, result.max_true_rate_deg_per_sec,
            result.floating_seconds, result.longest_float_seconds, result.seconds_at_reach,
            result.min_speed_scale, result.mean_speed_cm_s, result.seconds));
}

std::string label(const Kit &kit, int rate, const std::string &what) {
  return text("%s, %s: %s", kit.name, kFrameNames[rate], what);
}

/**
 * What holds for every run that goes well: the robot always at a stable
 * rest, no fault, the wanted attitude moved within the tilt policy, and
 * the drive never stopped.
 */
void expect_sound(const Kit &kit, int rate, const Result &result) {
  check_equal(label(kit, rate, "every pose a stable rest"), result.unstable_frames, 0);
  check_not(label(kit, rate, "no fault"), result.ever_faulted);
  check(label(kit, rate, "the wanted attitude within its rate"),
        result.max_wanted_rate_deg_per_sec <= kit.tuning.tilt_rate_deg_per_sec + 1.0e-3);
  check(label(kit, rate, "the wanted attitude within its acceleration"),
        result.max_wanted_accel_deg_per_sec2 <=
            kit.tuning.tilt_accel_deg_per_sec2 + slack(1.0e-3, kCoarseAccel));
  check(label(kit, rate, "the speed scale never under its floor"),
        result.min_speed_scale >= kit.tuning.min_speed_scale - 1.0e-9);
}

/**
 * The three frame rates tell the same story: the largest of the three
 * values is within 10 percent, or absolute_deg, of the smallest (the plan's
 * figure; the absolute part is for values so small that a tenth of them
 * is under what one frame of a moving ground changes).
 */
void expect_rates_agree(const Kit &kit, const std::string &what, const double values[3],
                        double absolute_deg) {
  const double most = max3(values[0], values[1], values[2]);
  const double least = min3(values[0], values[1], values[2]);
  check(text("%s: %s agrees across frame rates (%.2f, %.2f, %.2f)", kit.name, what, values[0],
             values[1], values[2]),
        most - least <= max(0.1 * most, absolute_deg));
}

/** A base's swing between two times, from a trace: the true pitch's
 *  peak-to-peak (deg) and the true attitude's largest rate over 0.3 s
 *  (deg/s) of the frames in between. */
struct Swing {
  double range_deg = 0.0;
  double rate_deg_per_sec = 0.0;
};

Swing swing_between(const Result &result, double from_seconds, double to_seconds,
                    double tick_seconds) {
  Swing out;
  double low = 0.0;
  double high = 0.0;
  bool any = false;
  const int window = max(1, round_to_int(0.3 / tick_seconds));
  for (int index = 0; index < count(result.trace); ++index) {
    const Sample &sample = result.trace[index];
    if (sample.seconds < from_seconds || sample.seconds > to_seconds) {
      continue;
    }
    low = any ? min(low, sample.true_attitude_deg.x()) : sample.true_attitude_deg.x();
    high = any ? max(high, sample.true_attitude_deg.x()) : sample.true_attitude_deg.x();
    any = true;
    if (index >= window) {
      out.rate_deg_per_sec =
          max(out.rate_deg_per_sec,
              length(sample.true_attitude_deg - result.trace[index - window].true_attitude_deg) /
                  (window * tick_seconds));
    }
  }
  out.range_deg = high - low;
  return out;
}

/** The law as it was before it asked how far the ground can have turned:
 *  the attitude as read taken for the ground's, at once. */
GroundTuning no_gate() {
  GroundTuning tuning;
  tuning.break_deg = 0.0;
  return tuning;
}

/** What a change of speed does to the made-up robots' bodies (deg of
 *  pitch per cm/s^2): 1.2 deg at a fifth of gravity. */
constexpr double kBodyPitchPerAccel = 0.006;
} // namespace

// Catches: a ground with a slope's sign turned, a profile read off the wrong
// knots, a fold line turned the wrong way.
TEST_CASE("Level.DryRun.Grounds") {

  const Ground slope = plane(5.0, -3.0);
  check_equal("Plane: rises along +X by the pitch, falls along +Y by a negative roll",
              slope(100.0, 50.0), rise(100.0, 5.0) - rise(50.0, 3.0), 1.0e-9);
  check_equal("Plane: through the origin", slope(0.0, 0.0), 0.0, 1.0e-12);

  const Vec2d knots[3] = {Vec2d(0.0, 0.0), Vec2d(100.0, 10.0), Vec2d(200.0, 10.0)};
  const Ground line = profile(knots, 2.0);
  check_equal("Profile: level before the first knot", line(-50.0, 0.0), 0.0, 1.0e-12);
  check_equal("Profile: a straight line between knots", line(50.0, 0.0), 5.0, 1.0e-9);
  check_equal("Profile: the next stretch", line(150.0, 0.0), 10.0, 1.0e-9);
  check_equal("Profile: level after the last knot", line(300.0, 0.0), 10.0, 1.0e-12);
  check_equal("Profile: the cross fall rises along +Y", line(50.0, 10.0), 5.0 + rise(10.0, 2.0),
              1.0e-9);

  const Ground ridge = crown(2.0);
  check_equal("Crown: falls to +Y", ridge(70.0, 30.0), -rise(30.0, 2.0), 1.0e-9);
  check_equal("Crown: and to -Y", ridge(-20.0, -30.0), -rise(30.0, 2.0), 1.0e-9);
  check_equal("Crown: the ridge is the X axis", ridge(55.0, 0.0), 0.0, 1.0e-12);

  const Ground folded = fold(6.0, 30.0, 100.0);
  const double cos_fold = cos(deg_to_rad(30.0));
  const double sin_fold = sin(deg_to_rad(30.0));
  check_equal("Fold: flat before the line", folded(90.0, 0.0), 0.0, 1.0e-12);
  check_equal("Fold: zero along the line", folded(100.0 - 20.0 * sin_fold, 20.0 * cos_fold), 0.0,
              1.0e-9);
  check_equal("Fold: rises straight away from the line",
              folded(100.0 + 50.0 * cos_fold, 50.0 * sin_fold), rise(50.0, 6.0), 1.0e-9);
  check("Fold: a wheel at +Y meets it before one at -Y",
        folded(100.0, 25.0) > 0.0 && folded(100.0, -25.0) == 0.0);
}

// Catches: a rest that does not put the wheels on the ground, a wheel left
// under it, and lifted wheels counted as touching.
TEST_CASE("Level.DryRun.Rest.Flat") {

  const Ground flat = plane(0.0, 0.0);
  {
    const Robot robot = make_six_wheel_robot();
    const std::vector<Vec3d> bottoms = stance_bottoms(robot);
    RestPose pose;
    check("Six wheels: a rest is found",
          solve_rest(bottoms, flat, Vec2d(30.0, -70.0), 25.0, robot.centre_of_mass, nullptr, pose));
    check("Six wheels: stable", pose.stable);
    check_equal("Six wheels: the origin 39 cm up", pose.height_cm, 39.0, 1.0e-6);
    check_equal("Six wheels: level (pitch)", pose.attitude_deg.x(), 0.0, 1.0e-6);
    check_equal("Six wheels: level (roll)", pose.attitude_deg.y(), 0.0, 1.0e-6);
    check_equal("Six wheels: all six touch", pose.touching, 6);
  }
  {
    const Robot robot = make_two_drive_pairs_robot();
    const std::vector<Vec3d> bottoms = stance_bottoms(robot);
    RestPose pose;
    check("Drive pairs: a rest is found",
          solve_rest(bottoms, flat, Vec2d{}, 0.0, robot.centre_of_mass, nullptr, pose));
    check_equal("Drive pairs: the origin 30 cm up", pose.height_cm, 30.0, 1.0e-6);
    check_equal("Drive pairs: level (pitch)", pose.attitude_deg.x(), 0.0, 1.0e-6);
    check_equal("Drive pairs: level (roll)", pose.attitude_deg.y(), 0.0, 1.0e-6);
    check_equal("Drive pairs: the drive wheels and the rear pair touch", pose.touching, 4);
    check_equal("Drive pairs: six bottoms in all", count(pose.gap_cm), 6);
    if (count(pose.gap_cm) == 6) {
      check_equal("Drive pairs: the front pair is carried 4 cm clear", pose.gap_cm[4], 4.0, 1.0e-6);
      check_not("... and does not touch", pose.on_ground[5]);
    }

    // With the weight out beyond the wheels there is no rest to find.
    RestPose tipped;
    check_not("A centre of mass beyond the wheels: no rest",
              solve_rest(bottoms, flat, Vec2d{}, 0.0, Vec3d(80.0, 0.0, 5.0), nullptr, tipped));
    check_not("... and it says so", tipped.stable);
  }
}

// Catches: the pose built with a roll of the wrong hand, pitch
// and roll swapped when the robot is turned, and a slope's effect on where a
// tilted wheel meets it left out.
TEST_CASE("Level.DryRun.Rest.TiltedPlaneGivesItsAttitude") {

  const Robot robot = make_six_wheel_robot();
  const std::vector<Vec3d> bottoms = stance_bottoms(robot);
  const Ground slope = plane(5.0, -3.0);
  const double tan5 = tan(deg_to_rad(5.0));
  const double tan3 = tan(deg_to_rad(3.0));

  // Heading +X: the pitch is the plane's along X. The roll is the plane's
  // along Y seen from a chassis that is already pitched: a hair less.
  RestPose ahead;
  check("Heading +X: a rest",
        solve_rest(bottoms, slope, Vec2d(200.0, 40.0), 0.0, robot.centre_of_mass, nullptr, ahead));
  check_equal("Heading +X: nose up by the plane's pitch", ahead.attitude_deg.x(), 5.0, 1.0e-4);
  check_equal("Heading +X: +Y side down by the plane's roll", ahead.attitude_deg.y(),
              -rad_to_deg(atan(tan3 * cos(deg_to_rad(5.0)))), 1.0e-4);
  check_equal("Heading +X: all six touch", ahead.touching, 6);

  // Turned to head +Y: the plane falls ahead, and its rise along +X is now
  // on the robot's -Y side.
  RestPose across;
  check("Heading +Y: a rest", solve_rest(bottoms, slope, Vec2d(200.0, 40.0), 90.0,
                                         robot.centre_of_mass, nullptr, across));
  check_equal("Heading +Y: nose down by the plane's fall along Y", across.attitude_deg.x(), -3.0,
              1.0e-4);
  check_equal("Heading +Y: +Y side down by the plane's rise along X", across.attitude_deg.y(),
              -rad_to_deg(atan(tan5 * cos(deg_to_rad(3.0)))), 1.0e-4);
  check_equal("Heading +Y: all six touch", across.touching, 6);

  // A warm start from somewhere else finds the same rest.
  RestPose warm = across;
  warm.attitude_deg = Vec2d(1.0, 2.0);
  check("Warm start: a rest",
        solve_rest(bottoms, slope, Vec2d(200.0, 40.0), 0.0, robot.centre_of_mass, &warm, warm));
  check_equal("Warm start: the same pitch", warm.attitude_deg.x(), ahead.attitude_deg.x(), 1.0e-5);
  check_equal("Warm start: the same roll", warm.attitude_deg.y(), ahead.attitude_deg.y(), 1.0e-5);
  check_equal("Warm start: the same height", warm.height_cm, ahead.height_cm, 1.0e-5);
}

// Catches: the attitude taken as a fit through all the wheels (a short leg
// would then tilt the robot it does not even touch the ground with).
TEST_CASE("Level.DryRun.Rest.ShortLegFloats") {

  const Robot robot = make_six_wheel_robot();
  std::vector<Vec3d> bottoms = stance_bottoms(robot);
  // The front -Y wheel drawn up 2 cm: the other five still hold the robot.
  bottoms[0][2] += 2.0;
  RestPose pose;
  check("A rest",
        solve_rest(bottoms, plane(0.0, 0.0), Vec2d{}, 0.0, robot.centre_of_mass, nullptr, pose));
  check_equal("Still level (pitch)", pose.attitude_deg.x(), 0.0, 1.0e-6);
  check_equal("Still level (roll)", pose.attitude_deg.y(), 0.0, 1.0e-6);
  check_equal("Still 39 cm up", pose.height_cm, 39.0, 1.0e-6);
  check_equal("Five touch", pose.touching, 5);
  check_not("The short leg does not", pose.on_ground[0]);
  check_equal("It floats by the 2 cm", pose.gap_cm[0], 2.0, 1.0e-6);
}

// Catches: a rest that needs every wheel down, and the wrong one of two
// ganged wheels left bearing (the rest then would not be the lowest).
TEST_CASE("Level.DryRun.Rest.ThreePointStance") {

  // The drive legs set 4 cm apart in height, as a roll correction sets
  // them: -Y drawn up 2, +Y let down 2. The rear pair is one leg and
  // cannot follow, so one of its two wheels comes off the ground.
  const Robot robot = make_two_drive_pairs_robot();
  std::vector<Vec3d> bottoms = stance_bottoms(robot);
  bottoms[0][2] += 2.0;
  bottoms[1][2] -= 2.0;
  RestPose pose;
  check("A rest on three wheels",
        solve_rest(bottoms, plane(0.0, 0.0), Vec2d{}, 0.0, robot.centre_of_mass, nullptr, pose));
  check_equal("Three touch", pose.touching, 3);
  check("Both drive wheels", pose.on_ground[0] && pose.on_ground[1]);
  check("The rear wheel on the low side", pose.on_ground[2]);
  check_not("... and not the one on the high side", pose.on_ground[3]);

  // The drive wheels' bottoms are 56 cm apart and 4 cm apart in height.
  const double roll_deg = rad_to_deg(atan(4.0 / 56.0));
  check_equal("The +Y side is up by the drive legs' difference", pose.attitude_deg.y(), roll_deg,
              1.0e-3);
  // The rear wheel that bears is 20 cm out on the low side, so it holds the
  // rear up: the nose comes down. (Worked by hand from the three contacts.)
  const double sin_r = sin(deg_to_rad(roll_deg));
  const double cos_r = cos(deg_to_rad(roll_deg));
  const double pitch_deg =
      rad_to_deg(atan(-((-28.0 * sin_r - 28.0 * cos_r) - (-20.0 * sin_r - 30.0 * cos_r)) / 40.0));
  check_equal("The nose comes down as the rear rides on one wheel", pose.attitude_deg.x(),
              pitch_deg, 1.0e-3);
  check("... by about two degrees", pitch_deg < -1.9 && pitch_deg > -2.2);
  check("The other rear wheel floats by its 40 cm of track at that roll",
        pose.gap_cm[3] > 2.6 && pose.gap_cm[3] < 3.1);
}

// Catches: a wheel left out for want of room: a robot whose every leg is a pair has twice as many
// wheels as legs, and one with more legs than the law takes must not be run on some of them.
TEST_CASE("Level.DryRun.AsManyWheelsAsThereIsRoomFor") {
  const Ground slope = plane(4.0, 0.0);
  for (const int legs : {5, kMaxLegs, kMaxLegs + 1}) {
    Robot robot;
    for (int index = 0; index < legs; ++index) {
      RobotLeg &leg = robot.legs.emplace_back();
      leg.xy = Vec2d(50.0 - 100.0 * index / (legs - 1), 0.0);
      leg.pair_half_track_cm = 25.0;
      leg.roll = false;
    }
    Options options;
    options.speed_cm_s = 0.0;
    options.max_seconds = 8.0;
    const Result result = sim::run(robot, slope, options);
    const std::string which = text("%d legs, each a pair", legs);
    if (legs > kMaxLegs) {
      check(which + ": not run", result.seconds == 0.0 && !result.completed);
    } else {
      check(which + text(": a stable rest throughout (%d poses were not)", result.unstable_frames),
            result.unstable_frames == 0);
      check(which + text(": levelled (%.2f deg off)", result.final_tilt_deg),
            result.final_tilt_deg <= 0.3);
    }
  }
}

// Catches: a law that moves legs with nothing to level (hunting on flat
// ground), and a dry run that does not give the same answer twice.
TEST_CASE("Level.DryRun.FlatStaysStillAndRepeats") {

  const Ground flat = plane(0.0, 0.0);
  for (const Kit &kit : kits()) {
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.distance_cm = 300.0;
      const Result result = sim::run(kit.robot, flat, options);
      report(kit, "flat", rate, result);
      expect_sound(kit, rate, result);
      check(label(kit, rate, "it got there"), result.travel_cm >= 300.0);
      check(label(kit, rate, "level throughout"), result.peak_tilt_deg <= 0.05);
      check(label(kit, rate, "no leg moved"), result.max_offset_cm <= 0.05);
      check(label(kit, rate, "at full speed"), result.min_speed_scale >= 1.0 - 1.0e-9);
      check_equal(label(kit, rate, "levelling at the end"), static_cast<int>(result.final_state),
                  static_cast<int>(State::ACTIVE));

      if (rate == 0) {
        // The same again, with noise so there is something to differ in.
        options.noise_deg = 0.2;
        const Result first = sim::run(kit.robot, ramp_up(kit.grade_deg, 200.0), options);
        const Result second = sim::run(kit.robot, ramp_up(kit.grade_deg, 200.0), options);
        check(label(kit, rate, "the same run twice: the same time"),
              first.seconds == second.seconds);
        check(label(kit, rate, "... the same peak"), first.peak_tilt_deg == second.peak_tilt_deg);
        check(label(kit, rate, "... the same end"),
              first.final_tilt_deg == second.final_tilt_deg &&
                  first.max_offset_cm == second.max_offset_cm);
      }
    }
  }
}

// Catches: a feed-forward of the wrong sign or left out (the base then
// follows the ramp), a terrain estimate too slow for a grade break, and a
// correction that is not taken out again at the top and the bottom.
TEST_CASE("Level.DryRun.RampUpAndDown") {

  for (const Kit &kit : kits()) {
    // Flat, up for 2 m, a 2 m landing, down for 2 m, flat.
    const double top = rise(200.0, kit.grade_deg);
    const Vec2d knots[4] = {Vec2d(120.0, 0.0), Vec2d(320.0, top), Vec2d(520.0, top),
                            Vec2d(720.0, 0.0)};
    const Ground course = profile(knots);
    double peaks[3] = {0.0, 0.0, 0.0};
    double lags[3] = {0.0, 0.0, 0.0};
    double steadies[3] = {0.0, 0.0, 0.0};
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.distance_cm = 900.0;
      const Result result = sim::run(kit.robot, course, options);
      report(kit, "ramp up and down", rate, result);
      expect_sound(kit, rate, result);
      peaks[rate] = result.peak_tilt_deg;
      lags[rate] = result.longest_off_level_seconds;
      steadies[rate] = result.steady_residual_deg;
      check(label(kit, rate, "it got there"), result.travel_cm >= 900.0);
      // Through four breaks of the whole grade. With the feed-forward
      // the base stays within a degree; without it (the integral alone)
      // it goes well over one, which is what this bound is for.
      check(label(kit, rate, "the peak through the breaks"), result.peak_tilt_deg <= 1.0);
      check(label(kit, rate, "the legs did the levelling"),
            result.max_correction_deg >= 0.8 * kit.grade_deg);
      check(label(kit, rate, "level again on the flat"), result.steady_residual_deg <= 0.5);
      check(label(kit, rate, "never at the legs' reach"), result.seconds_at_reach == 0.0);
      check(label(kit, rate, "most of the speed kept"),
            result.mean_speed_cm_s >= 0.6 * kit.speed_cm_s);
    }
    expect_rates_agree(kit, "the peak", peaks, 0.05);
    // The lag is counted in whole frames: a slow frame of slack.
    expect_rates_agree(kit, "the lag", lags, kFrameSeconds[0]);
    expect_rates_agree(kit, "the steady residual", steadies, 0.02);
  }
}

// Catches: a loop that rings or runs away when the ground turns over quickly
// (a crest of twice the grade straight into a sag of twice the grade).
TEST_CASE("Level.DryRun.CrestAndSag") {

  for (const Kit &kit : kits()) {
    // Half the grade up, straight over into half the grade down, straight
    // into half the grade up again, then a landing: breaks of the whole
    // grade at the crest and in the sag.
    const double half_deg = 0.5 * kit.grade_deg;
    const double top = rise(180.0, half_deg);
    const Vec2d knots[4] = {Vec2d(120.0, 0.0), Vec2d(300.0, top), Vec2d(480.0, 0.0),
                            Vec2d(660.0, top)};
    const Ground course = profile(knots);
    double peaks[3] = {0.0, 0.0, 0.0};
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.distance_cm = 860.0;
      const Result result = sim::run(kit.robot, course, options);
      report(kit, "crest and sag", rate, result);
      expect_sound(kit, rate, result);
      peaks[rate] = result.peak_tilt_deg;
      check(label(kit, rate, "it got there"), result.travel_cm >= 860.0);
      // The slopes are half the grade, so a base that did nothing
      // would never be further off than that (3 and 1.5 deg), and
      // one levelled by the integral alone is 1.3 deg off through a
      // break of the whole grade. With the feed-forward it is half
      // a degree or so: the bound has to be under all of those.
      check(label(kit, rate, "the peak through the breaks"), result.peak_tilt_deg <= 0.9);
      check(label(kit, rate, "the legs did the levelling"),
            result.max_correction_deg >= 0.8 * half_deg);
      check(label(kit, rate, "level again on the landing"), result.steady_residual_deg <= 0.5);
      check(label(kit, rate, "no ringing at the end"), result.steady_tilt_range_deg <= 0.3);
    }
    expect_rates_agree(kit, "the peak", peaks, 0.05);
  }
}

// Catches: roll and pitch swapped or roll's sign turned, roll given to a
// ganged pair, and (the robot starts on the slope with the switch on) the
// base snapped level rather than walked there.
TEST_CASE("Level.DryRun.CrossSlope") {

  for (const Kit &kit : kits()) {
    const Ground course = plane(0.0, kit.cross_deg);
    double steadies[3] = {0.0, 0.0, 0.0};
    double lags[3] = {0.0, 0.0, 0.0};
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.max_seconds = 9.0;
      const Result result = sim::run(kit.robot, course, options);
      report(kit, "cross slope", rate, result);
      expect_sound(kit, rate, result);
      steadies[rate] = result.steady_residual_deg;
      lags[rate] = result.longest_off_level_seconds;
      check(label(kit, rate, "it starts on the slope"),
            result.peak_tilt_deg >= kit.cross_deg - 0.1);
      check(label(kit, rate, "... and is never tilted further"),
            result.peak_tilt_deg <= kit.cross_deg + 0.3);
      check(label(kit, rate, "level at the end"), result.steady_residual_deg <= 0.5);
      check(label(kit, rate, "walked there, not snapped"), result.max_true_rate_deg_per_sec <= 3.5);
      check(label(kit, rate, "the roll came out of the legs"),
            result.max_correction_deg >= 0.8 * kit.cross_deg);
    }
    // Where it comes to rest inside the deadband is a matter of the
    // frame it stopped on: the rates agree to the deadband, no closer.
    expect_rates_agree(kit, "the steady residual", steadies, kit.tuning.deadband_deg);
    expect_rates_agree(kit, "the walk to level", lags, kFrameSeconds[0]);
  }
}

// Catches: a law that only works with every wheel on one plane (the crown
// puts the two sides on different ones, and crossing it at an angle takes
// the wheels over one at a time).
TEST_CASE("Level.DryRun.Crown") {

  const double crown_deg = 2.3;
  const Ground course = crown(crown_deg);
  for (const Kit &kit : kits()) {
    for (int rate = 0; rate < 3; ++rate) {
      // Straddling the ridge: next to nothing to level. (Wheels at
      // different tracks stand at different heights on the two falls,
      // which pitches the robot with the ganged pairs by half a degree.)
      Options straddle = make_options(kit, rate);
      straddle.distance_cm = 200.0;
      const Result astride = sim::run(kit.robot, course, straddle);
      check_equal(label(kit, rate, "astride: every pose a stable rest"), astride.unstable_frames,
                  0);
      check(label(kit, rate, "astride: all but level throughout"), astride.peak_tilt_deg <= 0.6);
      check(label(kit, rate, "astride: level at the end"), astride.steady_residual_deg <= 0.3);
      check(label(kit, rate, "astride: the legs hardly moved"), astride.max_offset_cm <= 0.6);

      // From one side over to the other, 20 deg off the ridge.
      Options options = make_options(kit, rate);
      options.start_xy = Vec2d(0.0, -100.0);
      options.yaw_deg = 20.0;
      options.distance_cm = 560.0;
      options.keep_trace = true;
      const Result result = sim::run(kit.robot, course, options);
      report(kit, "crown, crossed at 20 deg", rate, result);
      expect_sound(kit, rate, result);
      check(label(kit, rate, "it got there"), result.travel_cm >= 560.0);
      // Once walked level on the first side, the crossing itself.
      check(label(kit, rate, "the crossing"),
            peak_tilt_between(result, kit.tuning, 3.5, 100.0) <= 1.5);
      check(label(kit, rate, "level on the far side"), result.steady_residual_deg <= 0.5);
    }
  }
}

// Catches: pitch and roll corrections that disturb each other (a grade that
// carries a cross fall needs both at once, and on the robot with ganged
// pairs the roll correction itself changes the pitch).
TEST_CASE("Level.DryRun.GradeWithCrossFall") {

  for (const Kit &kit : kits()) {
    // The cross fall is there from the start; the grade comes on at 120.
    const double cross_deg = 0.5 * kit.cross_deg;
    const Vec2d knots[2] = {Vec2d(120.0, 0.0), Vec2d(620.0, rise(500.0, kit.grade_deg))};
    const Ground course = profile(knots, cross_deg);
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.distance_cm = 480.0;
      options.keep_trace = true;
      const Result result = sim::run(kit.robot, course, options);
      report(kit, "grade with cross fall", rate, result);
      expect_sound(kit, rate, result);
      check(label(kit, rate, "it got there"), result.travel_cm >= 480.0);
      check(label(kit, rate, "never tilted further than it started"),
            result.peak_tilt_deg <= cross_deg + 0.3);
      // It is walked level on the cross fall by 2.6 s; the grade
      // comes under the wheels from 2.0 s (six wheels) or 3.15 s on.
      // From there the peak is the grade break's, under what the
      // integral alone would leave (1.3 deg).
      const double break_peak_deg = peak_tilt_between(result, kit.tuning, 2.6, 100.0);
      note(text("%s | grade with cross fall | %s | through the grade break, "
                "once level on the cross fall: at most %.2f deg off level",
                kit.name, kFrameNames[rate], break_peak_deg));
      check(label(kit, rate, "the peak through the grade break"), break_peak_deg <= 0.7);
      check(label(kit, rate, "level on the grade, both ways"), result.steady_residual_deg <= 0.5);
      check(label(kit, rate, "both corrections in use"),
            result.max_correction_deg >= 0.8 * sqrt(square(kit.grade_deg) + square(cross_deg)));
    }
  }
}

// Catches: a plane of offsets that is not rigid, or a terrain estimate that
// depends on which wheels bear (the fold line is crossed one wheel at a
// time, so the robot is twisted over it on three wheels at every moment).
TEST_CASE("Level.DryRun.ObliqueFold") {

  for (const Kit &kit : kits()) {
    const Ground course = fold(kit.grade_deg, 30.0, 150.0);
    double peaks[3] = {0.0, 0.0, 0.0};
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.distance_cm = 520.0;
      const Result result = sim::run(kit.robot, course, options);
      report(kit, "oblique fold", rate, result);
      expect_sound(kit, rate, result);
      peaks[rate] = result.peak_tilt_deg;
      check(label(kit, rate, "it got there"), result.travel_cm >= 520.0);
      // Half a degree with the feed-forward; over one without.
      check(label(kit, rate, "the peak over the fold"), result.peak_tilt_deg <= 0.8);
      check(label(kit, rate, "level on the plane beyond"), result.steady_residual_deg <= 0.5);
      check(label(kit, rate, "the legs did the levelling"),
            result.max_correction_deg >= 0.8 * kit.grade_deg);
    }
    expect_rates_agree(kit, "the peak", peaks, 0.05);
  }
}

// Catches: a wanted attitude that stays level on a slope the legs cannot
// take out, a tilt past reach that is not bounded or does not come back to
// level, a slope past reach taken for a fault, and the drive stopped.
TEST_CASE("Level.DryRun.SlopePastReach") {

  // The six-wheeled robot with its legs cut to 6 cm either way, on 8 deg.
  // Planned with (0.5 margin and 2 soft zone off) that is 3.5 cm at the
  // corners' 45 cm: 4.45 deg of the 8, the base keeping the other 3.55.
  {
    Kit kit = six_wheel();
    kit.name = "six wheels, short legs";
    for (RobotLeg &leg : kit.robot.legs) {
      leg.min_z = leg.stance_z - 6.0;
      leg.max_z = leg.stance_z + 6.0;
    }
    const double slope_deg = 8.0;
    const double kept_deg = slope_deg - rad_to_deg(atan(3.5 / 45.0));
    const Ground course = ramp_up(slope_deg, 300.0);
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.distance_cm = 680.0;
      options.max_seconds = 60.0;
      options.keep_trace = true;
      const Result result = sim::run(kit.robot, course, options);
      report(kit, "slope past reach", rate, result);
      expect_sound(kit, rate, result);
      check(label(kit, rate, "it got there"), result.travel_cm >= 680.0);
      // Every wheel is on the ramp from 165 to 375 cm of travel; settled
      // on it, the base holds the part the legs cannot take out.
      double most = 0.0;
      double least = 100.0;
      for (const Sample &sample : result.trace) {
        if (sample.travel_cm >= 310.0 && sample.travel_cm <= 365.0) {
          most = max(most, inclination(sample.true_attitude_deg));
          least = min(least, inclination(sample.true_attitude_deg));
        }
      }
      check(label(kit, rate, "on the ramp: the slope less the reach, to half a degree"),
            most <= kept_deg + 0.5 && least >= kept_deg - 0.5);
      check(label(kit, rate, "never worse than the slope itself"),
            result.peak_tilt_deg <= slope_deg);
      check(label(kit, rate, "level again on the flat beyond"), result.steady_residual_deg <= 0.5);
      check_equal(label(kit, rate, "levelling at the end"), static_cast<int>(result.final_state),
                  static_cast<int>(State::ACTIVE));
      check(label(kit, rate, "no leg past its travel"), result.max_offset_cm <= 6.0);
    }
  }

  // Far past reach: the same robot with 4 cm either way, on 14 deg. The
  // wanted tilt stops at the policy's 5 deg, and the 9 left are more than
  // the legs' 3.5 cm to the margin (4.45 deg): here the allocation really is
  // cut back, the legs sit on their margin, and the base keeps the rest.
  {
    Kit kit = six_wheel();
    kit.name = "six wheels, shorter legs";
    for (RobotLeg &leg : kit.robot.legs) {
      leg.min_z = leg.stance_z - 4.0;
      leg.max_z = leg.stance_z + 4.0;
    }
    const double slope_deg = 14.0;
    const double kept_deg = slope_deg - rad_to_deg(atan(3.5 / 45.0));
    const Ground course = ramp_up(slope_deg, 300.0);
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.distance_cm = 680.0;
      options.max_seconds = 120.0;
      options.keep_trace = true;
      const Result result = sim::run(kit.robot, course, options);
      report(kit, "slope far past reach", rate, result);
      expect_sound(kit, rate, result);
      check(label(kit, rate, "it got there"), result.travel_cm >= 680.0);
      // On the ramp, and on the flat once the last wheel has left it (the
      // rear wheels do at 465 cm of travel).
      double most = 0.0;
      double least = 100.0;
      double most_beyond = 0.0;
      double level_at = -1.0;
      double beyond_at = -1.0;
      bool past_reach_said = false;
      for (const Sample &sample : result.trace) {
        const double tilt = inclination(sample.true_attitude_deg);
        if (sample.travel_cm >= 310.0 && sample.travel_cm <= 365.0) {
          most = max(most, tilt);
          least = min(least, tilt);
          past_reach_said = past_reach_said || sample.out.status == Status::PAST_REACH;
        }
        if (sample.travel_cm >= 470.0) {
          beyond_at = beyond_at < 0.0 ? sample.seconds : beyond_at;
          most_beyond = max(most_beyond, tilt);
          if (tilt > 0.5) {
            level_at = -1.0;
          } else if (level_at < 0.0) {
            level_at = sample.seconds;
          }
        }
      }
      note(text("%s | slope far past reach | %s | on the flat beyond: at most "
                "%.2f deg off level, level to half a degree %.2f s after the "
                "last wheel left the ramp",
                kit.name, kFrameNames[rate], most_beyond,
                level_at >= 0.0 ? level_at - beyond_at : -1.0));
      check(label(kit, rate, "the allocation was cut back"), result.seconds_at_reach > 1.0);
      check(label(kit, rate, "... and it said so"), past_reach_said);
      check(label(kit, rate,
                  "on the ramp: the slope less the legs' hard reach, to half a "
                  "degree"),
            most <= kept_deg + 0.5 && least >= kept_deg - 0.5);
      check(label(kit, rate, "never worse than the slope itself"),
            result.peak_tilt_deg <= slope_deg);
      check(label(kit, rate, "no leg past its margin"), result.max_offset_cm <= 3.5 + 0.01);
      check(label(kit, rate, "level again on the flat beyond"), result.steady_residual_deg <= 0.5);
      check_equal(label(kit, rate, "levelling at the end"), static_cast<int>(result.final_state),
                  static_cast<int>(State::ACTIVE));
    }
  }

  // The robot with ganged pairs has its roll capped at 6 deg: on 9 deg of
  // cross fall it plans to keep the other 3.
  //
  // Its front pair is carried 7 cm clear here, not its usual 4. With the
  // drive legs set 6 deg apart the rear pair rides on its uphill wheel, 2 cm
  // up, which the pitch correction takes out with a plane that also lets the
  // lifted front pair down by 2.7 cm; and that pair's own uphill wheel is
  // 2.3 cm nearer the ground at this roll. That is 5 cm of a 4 cm clearance:
  // at its usual height the front pair comes down, the robot ends up on it,
  // on one rear wheel and on ONE drive wheel, and 6 deg at the legs is then
  // no longer 6 deg at the base. The law has no term for a ganged pair's
  // half track (LegReach does not carry one), so it cannot see this coming;
  // the last block below logs what happens. Here the pair is kept clear so
  // that the case tests the cap and nothing else.
  {
    Kit kit = drive_pairs();
    kit.robot.legs[3].stance_z = -17.0;
    const double slope_deg = 9.0;
    const double kept_deg = slope_deg - kit.tuning.max_correction_deg.y();
    const Ground course = plane(0.0, slope_deg);
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.speed_cm_s = 20.0;
      options.max_seconds = 10.0;
      options.keep_trace = true;
      const Result result = sim::run(kit.robot, course, options);
      report(kit, "cross fall past the roll cap", rate, result);
      expect_sound(kit, rate, result);
      check(label(kit, rate, "the base keeps the roll past the cap"),
            abs(result.steady_residual_deg - kept_deg) <= 0.5);
      check(label(kit, rate, "... and holds it steadily"), result.steady_tilt_range_deg <= 0.3);
      check(label(kit, rate, "never worse than the slope itself"),
            result.peak_tilt_deg <= slope_deg + 0.3);
      if (count(result.trace) > 0) {
        const Outputs &last = result.trace.back().out;
        check_equal(label(kit, rate, "the wanted roll is what the cap leaves"), last.wanted_deg.y(),
                    kept_deg, 0.3);
        check(label(kit, rate, "the roll correction sits on its cap"),
              last.applied_deg.y() <= kit.tuning.max_correction_deg.y() + 1.0e-6 &&
                  last.applied_deg.y() >= kit.tuning.max_correction_deg.y() - 0.5);
        // Both drive wheels and one rear wheel: the other rear wheel
        // is the only one of a standing leg off the ground.
        check_equal(label(kit, rate, "it stands on both drive wheels and one rear wheel"),
                    result.trace.back().floating, 1);
        check_equal(label(kit, rate, "... and on nothing else"), result.trace.back().touching, 3);
      }
    }
  }

  // The same with the front pair at its usual 4 cm: logged, not judged (see
  // above). What it shows is a limit of the law as it stands.
  {
    const Kit kit = drive_pairs();
    const Ground course = plane(0.0, 9.0);
    Options options = make_options(kit, 0);
    options.speed_cm_s = 20.0;
    options.max_seconds = 10.0;
    options.keep_trace = true;
    const Result result = sim::run(kit.robot, course, options);
    report(kit, "cross fall past the roll cap, front pair 4 cm clear (it grounds)", 0, result);
    if (count(result.trace) > 0) {
      const Sample &last = result.trace.back();
      note(text("drive pairs | front pair 4 cm clear on 9 deg of cross fall: "
                "wheels of standing legs off the ground at the end %d (1 is "
                "the rear pair's; 2 means a drive wheel too), base roll %.2f "
                "deg with %.2f deg at the legs",
                last.floating, last.true_attitude_deg.y(), last.out.applied_deg.y()));
    }
  }
}

// Catches: a loop that answers a knock with a larger one, or goes on
// rocking after it.
TEST_CASE("Level.DryRun.AttitudeKick") {

  const Ground flat = plane(0.0, 0.0);
  // See below: what may be left 0.6 s after the knock (deg): half the
  // knock.
  const double kick_answer_bound_deg = 1.8;
  for (const Kit &kit : kits()) {
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.speed_cm_s = 20.0;
      options.max_seconds = 8.0;
      options.keep_trace = true;
      DryEvent kick = make_event(2.0, Event::ATTITUDE_KICK, 0.3);
      kick.plane_deg = Vec2d(3.0, -2.0);
      options.events.push_back(kick);
      const Result result = sim::run(kit.robot, flat, options);
      report(kit, "attitude kick", rate, result);
      expect_sound(kit, rate, result);
      // The knock itself is added to the pose, whatever the legs do,
      // so the whole run's peak is the knock's. What the legs did
      // about it shows once it has died away: 0.6 s on it is down to
      // 0.49 deg (3.6 e^-2), and anything over that is the legs',
      // sent against a "slope" that has gone.
      const double after_deg = peak_tilt_between(result, kit.tuning, 2.6, 100.0);
      const double later_deg = peak_tilt_between(result, kit.tuning, 3.5, 100.0);
      note(text("%s | attitude kick | %s | from 0.6 s after the knock: at most "
                "%.2f deg off level (the knock's own share by then 0.49); from "
                "1.5 s after: %.2f deg",
                kit.name, kFrameNames[rate], after_deg, later_deg));
      check(label(kit, rate,
                  "the legs' answer, once the knock has gone, is smaller than "
                  "the knock"),
            after_deg <= kick_answer_bound_deg);
      check(label(kit, rate, "... and is over a second and a half after it"), later_deg <= 0.5);
      // The knock is 3.6 deg and dies away by itself in a third of a
      // second: the legs' answer must not add to it.
      check(label(kit, rate, "the knock was felt"), result.peak_tilt_deg >= 3.0);
      check(label(kit, rate, "... and not made worse"), result.peak_tilt_deg <= 4.2);
      check(label(kit, rate, "level after it"), result.steady_residual_deg <= 0.3);
      check(label(kit, rate, "no rocking after it"), result.steady_tilt_range_deg <= 0.2);
    }
  }
}

// Catches: a terrain estimate or a loop thrown by one leg that is not where
// it was told to be (it must go on levelling with the others, and come back).
TEST_CASE("Level.DryRun.StalledLeg") {

  for (const Kit &kit : kits()) {
    const Ground course = ramp_up(kit.grade_deg, 400.0);
    double peaks[3] = {0.0, 0.0, 0.0};
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.distance_cm = 420.0;
      // The same ramp with nothing stalled, to measure the stall by.
      const Result clean = sim::run(kit.robot, course, options);
      // The first leg holds for a second just as the ramp comes
      // under it (each robot's own moment: a leg stalled while
      // nothing is asked of it stalls nothing).
      options.events.push_back(make_event(kit.stall_at_seconds, Event::STALL_LEG, 1.0, 0.0, 0));
      const Result result = sim::run(kit.robot, course, options);
      report(kit, "stalled leg", rate, result);
      peaks[rate] = result.peak_tilt_deg;
      note(text("%s | stalled leg | %s | peak %.2f deg against %.2f deg with "
                "no leg stalled",
                kit.name, kFrameNames[rate], result.peak_tilt_deg, clean.peak_tilt_deg));
      check_not(label(kit, rate, "no fault"), result.ever_faulted);
      check(label(kit, rate, "it got there"), result.travel_cm >= 420.0);
      check(label(kit, rate, "the stall cost something"),
            result.peak_tilt_deg >= clean.peak_tilt_deg + 0.1);
      // One leg held for a second through a break of the whole grade
      // (3 or 6 deg, which is what doing nothing would leave).
      check(label(kit, rate, "... but not much: the others went on levelling"),
            result.peak_tilt_deg <= 1.1);
      check(label(kit, rate, "level on the ramp once the leg is back"),
            result.steady_residual_deg <= 0.5);
      check(label(kit, rate, "the speed scale never under its floor"),
            result.min_speed_scale >= kit.tuning.min_speed_scale - 1.0e-9);
    }
    expect_rates_agree(kit, "the peak", peaks, 0.05);
  }
}

// Catches: a law that needs its model of the legs to be right (travel 15
// percent more or less than it believes must still come level, and without
// hunting).
TEST_CASE("Level.DryRun.LegGainError") {

  const double gains[2] = {1.15, 0.85};
  for (const Kit &kit : kits()) {
    const Ground course = ramp_up(kit.grade_deg, 400.0);
    for (const double gain : gains) {
      double peaks[3] = {0.0, 0.0, 0.0};
      for (int rate = 0; rate < 3; ++rate) {
        Options options = make_options(kit, rate);
        options.distance_cm = 420.0;
        options.events.push_back(make_event(0.0, Event::LEG_GAIN, 0.0, gain));
        const Result result = sim::run(kit.robot, course, options);
        report(kit, gain > 1.0 ? "legs travel 15 percent more" : "legs travel 15 percent less",
               rate, result);
        expect_sound(kit, rate, result);
        peaks[rate] = result.peak_tilt_deg;
        check(label(kit, rate, "it got there"), result.travel_cm >= 420.0);
        // 0.3 to 0.45 deg with the feed-forward; 1.3 without.
        check(label(kit, rate, "the peak through the break"), result.peak_tilt_deg <= 0.7);
        // Within the deadband on each axis.
        check(label(kit, rate, "level on the ramp to the deadband"),
              result.steady_residual_deg <= 0.3);
        check(label(kit, rate, "no hunting"), result.steady_tilt_range_deg <= 0.2);
      }
      expect_rates_agree(kit, "the peak", peaks, 0.05);
    }
  }
}

// Catches: a terrain estimate that a wrong support set bends (the legs the
// law is told do not stand follow the plane all the same here, and a plane
// through any of the legs that do is the same plane: a wrong set must cost
// ride height at most, never level).
TEST_CASE("Level.DryRun.WrongSupportSet") {

  for (const Kit &kit : kits()) {
    const Ground course = ramp_up(kit.grade_deg, 500.0);
    double peaks[3] = {0.0, 0.0, 0.0};
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.distance_cm = 520.0;
      options.keep_trace = true;
      // Told wrong for three seconds, once it is on the ramp and level.
      DryEvent wrong = make_event(7.0, Event::WRONG_SUPPORT, 3.0);
      wrong.mask = kit.wrong_mask;
      options.events.push_back(wrong);
      const Result result = sim::run(kit.robot, course, options);
      report(kit, "wrong support set", rate, result);
      expect_sound(kit, rate, result);
      check(label(kit, rate, "it got there"), result.travel_cm >= 520.0);
      peaks[rate] = peak_tilt_between(result, kit.tuning, 6.5, 100.0);
      note(text("%s | wrong support set | %s | while told wrong and after: at "
                "most %.2f deg off level",
                kit.name, kFrameNames[rate], peaks[rate]));
      // A support set told wrong moves the height term and nothing
      // else: the base stays as level as it was on the ramp.
      check(label(kit, rate, "level while told wrong, and when told right again"),
            peaks[rate] <= 0.3);
      check(label(kit, rate, "level at the end"), result.steady_residual_deg <= 0.5);
    }
    expect_rates_agree(kit, "the peak while told wrong", peaks, 0.05);
  }
}

// Catches: a level assist that fights a drive mode's stance change, or loses
// level while the baselines move under its offsets.
TEST_CASE("Level.DryRun.StanceRampMidSlope") {

  for (const Kit &kit : kits()) {
    const Ground course = plane(kit.grade_deg, 0.0);
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.speed_cm_s = 20.0;
      options.max_seconds = 11.0;
      options.keep_trace = true;
      for (const int leg : kit.ramp_legs) {
        options.events.push_back(make_event(5.0, Event::STANCE_RAMP, 1.5, kit.ramp_cm, leg));
      }
      const Result result = sim::run(kit.robot, course, options);
      report(kit, "stance ramp mid-slope", rate, result);
      expect_sound(kit, rate, result);
      check(label(kit, rate, "level before it"),
            peak_tilt_between(result, kit.tuning, 4.0, 5.0) <= 0.5);
      // The stance change alone would tilt the base by one to two degrees.
      check(label(kit, rate, "level through it"),
            peak_tilt_between(result, kit.tuning, 5.0, 100.0) <= 1.0);
      check(label(kit, rate, "level after it"), result.steady_residual_deg <= 0.5);
      if (count(result.trace) > 0) {
        // The baseline went where the drive mode put it: the offsets
        // are the law's, the baselines are not.
        const Sample &last = result.trace.back();
        const int leg = kit.ramp_legs[0];
        check_equal(label(kit, rate, "the baseline is where the stance change left it"),
                    last.baseline_z[leg], kit.robot.legs[leg].stance_z + kit.ramp_cm, 1.0e-6);
      }
    }
  }
}

// Catches: a fold or an adopt that moves a leg (the correction counted twice
// or not at all across a take-over), and levelling that does not go on after
// the hand-back.
TEST_CASE("Level.DryRun.FoldAdoptMidSlope") {

  for (const Kit &kit : kits()) {
    const Ground course = plane(kit.grade_deg, 0.5 * kit.cross_deg);
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.speed_cm_s = 20.0;
      options.max_seconds = 10.0;
      options.keep_trace = true;
      options.events.push_back(make_event(5.0, Event::FOLD_ADOPT, 1.0));
      const Result result = sim::run(kit.robot, course, options);
      report(kit, "fold and adopt mid-slope", rate, result);
      expect_sound(kit, rate, result);

      bool folded = false;
      bool adopted = false;
      bool wrote_while_taken = false;
      for (const Sample &sample : result.trace) {
        folded = folded || sample.out.action == Action::FOLD;
        adopted = adopted || sample.out.action == Action::ADOPT;
        wrote_while_taken =
            wrote_while_taken || (sample.out.state == State::YIELDED && sample.out.write);
      }
      check(label(kit, rate, "the offsets were folded"), folded);
      check(label(kit, rate, "... and a plane adopted back"), adopted);
      check_not(label(kit, rate, "nothing was written in between"), wrote_while_taken);
      check(label(kit, rate, "there was a plane to fold"),
            result.max_correction_deg >= 0.8 * kit.grade_deg);
      check(label(kit, rate, "no leg stepped across the fold and the adopt"),
            result.max_event_leg_step_cm <= 0.05);
      check(label(kit, rate, "level across them"),
            peak_tilt_between(result, kit.tuning, 4.5, 100.0) <= 0.5);
      check_equal(label(kit, rate, "levelling at the end"), static_cast<int>(result.final_state),
                  static_cast<int>(State::ACTIVE));
    }
  }
}

// Catches: a switch that bumps the base on or off, a parked robot whose
// motors are written for ever, and a release that leaves the robot anywhere
// but exactly on its stance.
TEST_CASE("Level.DryRun.EnableAndDisableParked") {

  for (const Kit &kit : kits()) {
    const Ground course = plane(kit.grade_deg, 0.5 * kit.cross_deg);
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.speed_cm_s = 0.0;
      options.enabled_at_start = false;
      options.max_seconds = 22.0;
      options.keep_trace = true;
      options.events.push_back(make_event(1.0, Event::ENABLE));
      options.events.push_back(make_event(9.0, Event::DISABLE));
      const Result result = sim::run(kit.robot, course, options);
      report(kit, "enable and disable, parked", rate, result);
      expect_sound(kit, rate, result);

      const bool traced = count(result.trace) > 0;
      const double start_deg = traced ? inclination(result.trace[0].true_attitude_deg) : 0.0;
      check(label(kit, rate, "parked on the slope"), start_deg >= 0.9 * kit.grade_deg);
      check(label(kit, rate, "off until switched on"),
            traced && result.trace[0].out.state == State::OFF);
      check(label(kit, rate, "... and untouched"),
            peak_tilt_between(result, kit.tuning, 0.0, 0.9) <= start_deg + 1.0e-6);
      check(label(kit, rate, "level before it is switched off"),
            peak_tilt_between(result, kit.tuning, 7.5, 8.9) <= 0.5);
      int writes = 0;
      for (const Sample &sample : result.trace) {
        writes += sample.seconds >= 7.5 && sample.seconds <= 8.9 && sample.out.write ? 1 : 0;
      }
      check_equal(label(kit, rate, "parked and level: no command changes"), writes, 0);
      // 3 deg/s by the policy, and a little for the legs catching up.
      check(label(kit, rate, "on and off within the tilt policy"),
            result.max_true_rate_deg_per_sec <= 3.5);
      check(label(kit, rate, "never tilted further than the slope"),
            result.peak_tilt_deg <= start_deg + 0.3);

      check_equal(label(kit, rate, "off at the end"), static_cast<int>(result.final_state),
                  static_cast<int>(State::OFF));
      check(label(kit, rate, "every offset exactly zero"), result.final_max_offset_cm == 0.0);
      check_equal(label(kit, rate, "nothing written once off"), result.steady_writes, 0);
      check_equal(label(kit, rate, "back on its stance, as it started"), result.final_tilt_deg,
                  start_deg, 0.02);
    }
  }
}

// Catches: a loop that turns sensor noise into a limit cycle of the legs, or
// that cannot settle on a biased reading.
TEST_CASE("Level.DryRun.NoiseAndBias") {

  for (const Kit &kit : kits()) {
    const Ground course = plane(kit.grade_deg, 0.0);
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.speed_cm_s = 20.0;
      options.max_seconds = 10.0;
      options.noise_deg = 0.2;
      options.bias_deg = Vec2d(0.5, -0.5);
      options.delay_one_frame = true;
      const Result result = sim::run(kit.robot, course, options);
      report(kit, "noise 0.2 deg, bias 0.5 deg, a frame late", rate, result);
      expect_sound(kit, rate, result);
      // The base is levelled to the sensor, so it rests the bias off
      // (0.71 deg over the two axes), give or take the deadband.
      check(label(kit, rate, "level to the sensor's bias"),
            result.steady_residual_deg <= inclination(options.bias_deg) + 0.4);
      check(label(kit, rate, "no limit cycle in the attitude"),
            result.steady_tilt_range_deg <= 0.5);
      check(label(kit, rate, "... nor in the legs"), result.steady_leg_range_cm <= 0.6);
      check(label(kit, rate, "the noise does not slow the drive to its floor"),
            result.min_speed_scale > 0.5);

      // One seed is one draw: the same again on four more.
      double most_range_deg = result.steady_tilt_range_deg;
      double most_leg_range_cm = result.steady_leg_range_cm;
      for (int seed = 2; seed <= 5; ++seed) {
        options.seed = seed;
        const Result other = sim::run(kit.robot, course, options);
        most_range_deg = max(most_range_deg, other.steady_tilt_range_deg);
        most_leg_range_cm = max(most_leg_range_cm, other.steady_leg_range_cm);
        check_not(label(kit, rate, "another seed: no fault"), other.ever_faulted);
      }
      note(text("%s | noise, five seeds | %s | tilt range at most %.2f deg "
                "(seed 1: %.2f) | leg range at most %.2f cm (seed 1: %.2f)",
                kit.name, kFrameNames[rate], most_range_deg, result.steady_tilt_range_deg,
                most_leg_range_cm, result.steady_leg_range_cm));
      // The worst draw is rougher than the first (the table says by how
      // much); a limit cycle, as the sweep's rows with a 0.1 s terrain
      // filter show one, is 1.2 deg and a centimetre or more. (The
      // robot with a raised pair reads 0.81 deg on its worst draw at
      // 16 fps, where it read 0.65 while the raised pair was fitted
      // into the achieved correction: that pair answers slowest, and
      // with the sensor a frame late its lateness happened to stand in
      // for the frame. The estimate is now exact for the legs that
      // carry, and the late frame shows in full.)
      check(label(kit, rate, "no limit cycle on any of five seeds"),
            most_range_deg <= 0.9 && most_leg_range_cm <= 0.7);
    }
  }
}

// Catches: a terrain estimate that takes the commanded correction for the
// achieved one (joints that give under load would then read as a slope, and
// the estimate would chase the correction).
TEST_CASE("Level.DryRun.JointSag") {

  for (const Kit &kit : kits()) {
    const Ground course = ramp_up(kit.grade_deg, 400.0);
    double peaks[3] = {0.0, 0.0, 0.0};
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.distance_cm = 420.0;
      // Half a centimetre with the load shared evenly; more where the
      // weight is.
      options.sag_cm = 0.5;
      const Result result = sim::run(kit.robot, course, options);
      report(kit, "joints sag under load", rate, result);
      expect_sound(kit, rate, result);
      peaks[rate] = result.peak_tilt_deg;
      check(label(kit, rate, "it got there"), result.travel_cm >= 420.0);
      // Under half a degree with the feed-forward; 1.3 without.
      check(label(kit, rate, "the peak through the break"), result.peak_tilt_deg <= 0.8);
      check(label(kit, rate, "level on the ramp"), result.steady_residual_deg <= 0.5);
      check(label(kit, rate, "no hunting"), result.steady_tilt_range_deg <= 0.3);
    }
    expect_rates_agree(kit, "the peak", peaks, 0.05);
  }
}

// Catches: a sign or geometry error left to run (legs that move the wrong
// way must be caught, ramped out with no snap, and stay off).
TEST_CASE("Level.DryRun.SignFlippedPlantFaults") {

  for (Kit kit : kits()) {
    // The correction stops at a limit the legs can give in full: a
    // runaway that ran into the legs' reach first would read as a slope
    // past reach, which the divergence watch leaves alone.
    kit.tuning.max_correction_deg = Vec2(kit.backwards_limit_deg, kit.backwards_limit_deg);
    const Ground course = plane(kit.backwards_ground_deg, 0.0);
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.speed_cm_s = 0.0;
      options.max_seconds = 20.0;
      // Every leg moves the other way from what it is told.
      options.events.push_back(make_event(0.0, Event::LEG_GAIN, 0.0, -1.0));
      const Result result = sim::run(kit.robot, course, options);
      report(kit, "legs wired backwards", rate, result);
      check_equal(label(kit, rate, "every pose a stable rest"), result.unstable_frames, 0);
      // (Parked, the ground cannot have turned: the law takes the base's
      // going the wrong way for the body's own doing and follows it
      // only slowly, so the runaway is caught some degrees in, not at
      // the correction's limit.)
      check(label(kit, rate, "it ran away"),
            result.peak_tilt_deg >= abs(kit.backwards_ground_deg) + kDivergenceErrorDeg);
      check(label(kit, rate, "... not as far as the correction's limit"),
            result.peak_tilt_deg <= abs(kit.backwards_ground_deg) + kit.backwards_limit_deg);
      check(label(kit, rate, "... and was caught"), result.ever_faulted);
      check_equal(label(kit, rate, "faulted at the end"), static_cast<int>(result.final_state),
                  static_cast<int>(State::FAULTED));
      check_equal(label(kit, rate, "and says so"), static_cast<int>(result.final_status),
                  static_cast<int>(Status::DIVERGED));
      check(label(kit, rate, "every offset exactly zero"), result.final_max_offset_cm == 0.0);
      check_equal(label(kit, rate, "back on its stance"), result.final_tilt_deg,
                  abs(kit.backwards_ground_deg), 0.05);
      check_equal(label(kit, rate, "nothing written once latched"), result.steady_writes, 0);
      check(label(kit, rate, "the speed scale never under its floor"),
            result.min_speed_scale >= kit.tuning.min_speed_scale - 1.0e-9);
    }
  }
}

// The gain sweep that fixes the defaults: feed-forward on or off, the
// integral gain from 1 to 6, the terrain filter from 0.1 to 0.3 s, at the
// slowest and the fastest frame rate. Every row is logged, with two runs
// behind it: a grade break taken at speed (what a quick estimate and a
// strong integral are good for) and a slow drive on a steady grade with a
// noisy, biased sensor a frame late (what they cost). Catches: defaults that
// are not among the settings that level a ramp well, a feed-forward that
// does not earn its place, and a setting in the sweep that hunts.
TEST_CASE("Level.DryRun.GainSweep") {

  const double feed_forwards[2] = {1.0, 0.0};
  const double integral_gains[5] = {1.0, 2.0, 3.0, 4.0, 6.0};
  const double terrain_filters[4] = {0.1, 0.15, 0.2, 0.3};
  const int rates[2] = {0, 2};
  for (const Kit &base : kits()) {
    const Ground grade_break = ramp_up(base.grade_deg, 400.0);
    const Ground steady = plane(base.grade_deg, 0.0);
    for (const int rate : rates) {
      const auto run_break = [&](const Kit &kit) {
        Options options = make_options(kit, rate);
        options.distance_cm = 420.0;
        return sim::run(kit.robot, grade_break, options);
      };
      const auto run_noise = [&](const Kit &kit) {
        Options options = make_options(kit, rate);
        options.speed_cm_s = 20.0;
        options.max_seconds = 10.0;
        options.noise_deg = 0.2;
        options.bias_deg = Vec2d(0.5, -0.5);
        options.delay_one_frame = true;
        return sim::run(kit.robot, steady, options);
      };

      // The defaults: the reference.
      const Result as_built = run_break(base);
      const Result default_noise = run_noise(base);
      report(base, "sweep: the defaults", rate, as_built);

      double best_with_peak = as_built.peak_tilt_deg;
      double best_without_peak = 1.0e6;
      double best_with_leg_range = default_noise.steady_leg_range_cm;
      for (const double feed_forward : feed_forwards) {
        for (const double integral_gain : integral_gains) {
          for (const double terrain_filter : terrain_filters) {
            Kit kit = base;
            kit.tuning.feed_forward_gain = feed_forward;
            kit.tuning.integral_gain = integral_gain;
            kit.tuning.terrain_filter_seconds = terrain_filter;
            if (feed_forward <= 0.0) {
              // The pure-PI fallback: the integral has to hold the
              // whole correction.
              kit.tuning.integral_max_deg = 15.0;
            }
            const Result result = run_break(kit);
            const Result noise = run_noise(kit);
            note(text("SWEEP | %s | %s | Kff %.0f | Ki %.0f | terrain %.2f s | "
                      "break: peak %.2f deg | lag %.2f s | steady %.2f deg | "
                      "range %.2f deg | mean %.1f cm/s | noise: tilt range "
                      "%.2f deg | leg range %.2f cm | scale >= %.2f%s",
                      kit.name, kFrameNames[rate], feed_forward, integral_gain, terrain_filter,
                      result.peak_tilt_deg, result.longest_off_level_seconds,
                      result.steady_residual_deg, result.steady_tilt_range_deg,
                      result.mean_speed_cm_s, noise.steady_tilt_range_deg,
                      noise.steady_leg_range_cm, noise.min_speed_scale,
                      (result.ever_faulted || noise.ever_faulted) ? " | FAULTED" : ""));
            const std::string setting =
                text("%s, %s, Kff %.0f, Ki %.0f, terrain %.2f s", kit.name, kFrameNames[rate],
                     feed_forward, integral_gain, terrain_filter);
            if (feed_forward > 0.0) {
              best_with_peak = min(best_with_peak, result.peak_tilt_deg);
              best_with_leg_range = min(best_with_leg_range, noise.steady_leg_range_cm);
              // With the feed-forward the law is not touchy on a clean
              // sensor: every setting in the sweep levels the ramp.
              // (On a noisy one it is, at 16 frames a second with a
              // terrain filter of 0.1 s: the rows say so, and only
              // the defaults are judged on it, below.)
              check_not(setting + ": no fault", result.ever_faulted || noise.ever_faulted);
              check(setting + ": level on the ramp", result.steady_residual_deg <= 0.5);
              check(setting + ": no hunting", result.steady_tilt_range_deg <= 0.3);
            } else {
              best_without_peak = min(best_without_peak, result.peak_tilt_deg);
            }
          }
        }
      }
      check(text("%s, %s: the defaults are within a quarter of a degree of the "
                 "best peak in the sweep (%.2f against %.2f)",
                 base.name, kFrameNames[rate], as_built.peak_tilt_deg, best_with_peak),
            as_built.peak_tilt_deg <= best_with_peak + 0.25);
      check(text("%s, %s: the feed-forward is no worse through the break than "
                 "the best without it (%.2f against %.2f)",
                 base.name, kFrameNames[rate], as_built.peak_tilt_deg, best_without_peak),
            as_built.peak_tilt_deg <= best_without_peak + 0.25);
      check(text("%s, %s: on a noisy sensor the defaults move the legs within "
                 "a quarter of a centimetre of the quietest setting (%.2f "
                 "against %.2f)",
                 base.name, kFrameNames[rate], default_noise.steady_leg_range_cm,
                 best_with_leg_range),
            default_noise.steady_leg_range_cm <= best_with_leg_range + 0.25);
    }

    // Below the slowest rate asked for: 10 frames a second, the noisy
    // sensor, the feed-forward on, Ki 2. Logged, not judged -- the low-pass
    // closes dt / Seconds of the gap each frame, so a slower frame is a
    // quicker filter, and this is where the terrain filter's time runs out.
    const double slow_filters[3] = {0.15, 0.2, 0.3};
    for (const double terrain_filter : slow_filters) {
      Kit kit = base;
      kit.tuning.terrain_filter_seconds = terrain_filter;
      Options options = make_options(kit, 0);
      options.frame_seconds = 0.1;
      options.speed_cm_s = 20.0;
      options.max_seconds = 10.0;
      options.noise_deg = 0.2;
      options.bias_deg = Vec2d(0.5, -0.5);
      options.delay_one_frame = true;
      const Result noise = sim::run(kit.robot, steady, options);
      note(text("SLOW | %s | 10 fps | Kff 1 | Ki 2 | terrain %.2f s | noise: "
                "tilt range %.2f deg | leg range %.2f cm | scale >= %.2f%s",
                kit.name, terrain_filter, noise.steady_tilt_range_deg, noise.steady_leg_range_cm,
                noise.min_speed_scale, noise.ever_faulted ? " | FAULTED" : ""));
    }
  }
}

// Catches: break figures that hold only for a sensor with no latency. Every
// other course reads the attitude solved on the very millisecond the law
// runs (the exact source); here the reading is a frame old, as a sensor's
// would be, through the same four breaks as RampUpAndDown. The frame of
// delay is a frame of lag nothing cancels, so it costs more the slower the
// frame: the rates are NOT expected to agree here, and the figures logged
// are the ones to carry over to an attitude source that is not exact.
TEST_CASE("Level.DryRun.GradeBreaksWithASensorAFrameLate") {

  for (const Kit &kit : kits()) {
    const double top = rise(200.0, kit.grade_deg);
    const Vec2d knots[4] = {Vec2d(120.0, 0.0), Vec2d(320.0, top), Vec2d(520.0, top),
                            Vec2d(720.0, 0.0)};
    const Ground course = profile(knots);
    double late[3] = {0.0, 0.0, 0.0};
    double exact[3] = {0.0, 0.0, 0.0};
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.distance_cm = 900.0;
      exact[rate] = sim::run(kit.robot, course, options).peak_tilt_deg;
      options.delay_one_frame = true;
      const Result result = sim::run(kit.robot, course, options);
      report(kit, "ramp up and down, sensor a frame late", rate, result);
      expect_sound(kit, rate, result);
      late[rate] = result.peak_tilt_deg;
      check(label(kit, rate, "it got there"), result.travel_cm >= 900.0);
      check(label(kit, rate, "a late reading does not help"), late[rate] >= exact[rate] - 0.02);
      // Still well under what the integral alone leaves with an exact
      // sensor (1.3 deg): the feed-forward earns its place a frame late.
      check(label(kit, rate, "the peak through the breaks"), late[rate] <= kLateSensorPeakBoundDeg);
      check(label(kit, rate, "level again on the flat"), result.steady_residual_deg <= 0.5);
      check(label(kit, rate, "no ringing at the end"), result.steady_tilt_range_deg <= 0.3);
    }
    note(text("%s | sensor a frame late | peak through the breaks %.2f / %.2f / %.2f "
              "deg at 16 / 30 / 60 fps, against %.2f / %.2f / %.2f deg read exactly",
              kit.name, late[0], late[1], late[2], exact[0], exact[1], exact[2]));
    check(text("%s: a frame of delay costs most at the slowest frame", kit.name),
          late[0] - exact[0] >= late[2] - exact[2] - 0.02);
  }
}

// Catches: figures that hold only at walking pace. Every other course is
// driven at 40 cm/s or less, where the legs never come near their rate
// through a break; here the same grade break is taken at 40, 80 and 120
// cm/s, to show where a law that only reacts runs out: the peak grows with
// the speed, the legs reach their rate, and the speed cap takes over.
TEST_CASE("Level.DryRun.GradeBreakAtSpeed") {

  const double speeds[3] = {40.0, 80.0, 120.0};
  const char *const cases[3] = {"grade break at 40 cm/s", "grade break at 80 cm/s",
                                "grade break at 120 cm/s"};
  for (const Kit &each : kits()) {
    const Kit kit = following_only(each);
    const Ground course = ramp_up(kit.grade_deg, 900.0);
    for (int rate = 0; rate < 3; ++rate) {
      double peaks[3] = {0.0, 0.0, 0.0};
      for (int speed_index = 0; speed_index < 3; ++speed_index) {
        Options options = make_options(kit, rate);
        options.speed_cm_s = speeds[speed_index];
        options.distance_cm = 800.0;
        options.keep_trace = true;
        const Result result = sim::run(kit.robot, course, options);
        report(kit, cases[speed_index], rate, result);
        expect_sound(kit, rate, result);
        peaks[speed_index] = result.peak_tilt_deg;
        {
          // The ground that turns under a robot at speed is followed
          // as it was before the law asked how far the ground can
          // have turned: the same run with the reading taken for the
          // ground at once.
          Options before = options;
          before.ground = no_gate();
          const Result was = sim::run(kit.robot, course, before);
          note(text("%s | %s | %s | peak %.2f deg, lag %.2f s; with the "
                    "reading taken for the ground at once %.2f deg, %.2f s",
                    kit.name, cases[speed_index], kFrameNames[rate], result.peak_tilt_deg,
                    result.longest_off_level_seconds, was.peak_tilt_deg,
                    was.longest_off_level_seconds));
          check(label(kit, rate,
                      text("%s: the break is followed as well as with no gate "
                           "(%.2f against %.2f deg)",
                           cases[speed_index], result.peak_tilt_deg, was.peak_tilt_deg)),
                result.peak_tilt_deg <= was.peak_tilt_deg + 0.1);
          check(label(kit, rate, text("%s: ... and no later", cases[speed_index])),
                result.longest_off_level_seconds <= was.longest_off_level_seconds + 0.07);
        }

        double limited_seconds = 0.0;
        double most_use = 0.0;
        for (const Sample &sample : result.trace) {
          limited_seconds += sample.out.rate_limited ? options.frame_seconds : 0.0;
          most_use = max(most_use, sample.out.rate_use);
        }
        note(text("%s | %s | %s | legs rate-limited %.2f s, at most %.2f of "
                  "their rate asked | least speed %.1f cm/s",
                  kit.name, cases[speed_index], kFrameNames[rate], limited_seconds, most_use,
                  result.min_speed_cm_s));
        check(label(kit, rate, "it got there"), result.travel_cm >= 800.0);
        check(label(kit, rate, "level on the grade"), result.steady_residual_deg <= 0.5);
        check(label(kit, rate, "no hunting"), result.steady_tilt_range_deg <= 0.3);
        // At 40 cm/s the base is a third of a degree behind; at three
        // times that, the robot with the quicker legs a degree (of 6)
        // and the one with the slower legs 1.8 (of 3), its legs at
        // their rate for half a second and the drive slowed for it.
        // That is where a law that only reacts runs out.
        check(label(kit, rate, "the peak through the break"),
              result.peak_tilt_deg <= kSpeedPeakShare * kit.grade_deg);
        // (On the grade itself nothing is asked of the drive: a steady
        // slope the legs hold level costs the rider no speed.)
        check(label(kit, rate,
                    text("the speed kept (%.1f of %.1f cm/s)", result.mean_speed_cm_s,
                         speeds[speed_index])),
              result.mean_speed_cm_s >= 0.93 * speeds[speed_index]);
      }
      check(label(kit, rate,
                  "the faster the break is taken, the further the base is left "
                  "behind"),
            peaks[1] > peaks[0] && peaks[2] > peaks[1]);
    }
  }
}

namespace {
/** The tilt each made-up robot's rider prefers in the preference cases
 *  (deg; pitch, roll): a few degrees, both axes, inside what its legs can
 *  give on top of its courses' slopes. */
Vec2d preferred_tilt(const Kit &kit) {
  return count(kit.robot.legs) == 6 ? Vec2d(2.0, -1.5) : Vec2d(1.5, 1.0);
}

/** The true attitude at a time (the last frame at or before it). */
Vec2d true_attitude_at(const Result &result, double seconds) {
  Vec2d out = Vec2d{};
  for (const Sample &sample : result.trace) {
    if (sample.seconds > seconds + 1.0e-6) {
      break;
    }
    out = sample.true_attitude_deg;
  }
  return out;
}

/** The level reference the law is given for a rider's preference, on a robot that lets the rider
 *  ask for 8 deg of pitch and 5 of roll. */
Vec2 reference_for(const Vec2d &preference_deg) {
  return clamp_axes(cast<Real>(preference_deg), Vec2(8.0, 5.0));
}

const Sample *sample_at(const Result &result, double seconds) {
  const Sample *out = nullptr;
  for (const Sample &sample : result.trace) {
    if (sample.seconds > seconds + 1.0e-6) {
      break;
    }
    out = &sample;
  }
  return out;
}
} // namespace

// Catches: a law that levels to the horizontal whatever the rider prefers
// (the reference left out of the wanted attitude's goal), a preference held
// on one kind of ground and lost on another, and a preference reached by a
// snap rather than on the tilt policy.
TEST_CASE("Level.DryRun.PreferredTiltHeld") {

  for (const Kit &kit : kits()) {
    const Vec2d preferred = preferred_tilt(kit);
    const double cross_deg = 0.5 * kit.cross_deg;
    const Vec2d grade_knots[2] = {Vec2d(120.0, 0.0), Vec2d(620.0, rise(500.0, kit.grade_deg))};
    struct Course {
      const char *name;
      Ground ground;
      /** The ground's own attitude where the run starts and where it
       *  ends (deg). */
      Vec2d start_ground_deg;
      Vec2d end_ground_deg;
      double distance_cm;
      double max_seconds;
    };
    const Course courses[3] = {
        {"preferred tilt, ramp", ramp_up(kit.grade_deg, 500.0), Vec2d{}, Vec2d(kit.grade_deg, 0.0),
         480.0, 40.0},
        {"preferred tilt, cross slope", plane(0.0, kit.cross_deg), Vec2d(0.0, kit.cross_deg),
         Vec2d(0.0, kit.cross_deg), 0.0, 9.0},
        {"preferred tilt, grade with cross fall", profile(grade_knots, cross_deg),
         Vec2d(0.0, cross_deg), Vec2d(kit.grade_deg, cross_deg), 480.0, 40.0},
    };
    for (const Course &course : courses) {
      double steadies[3] = {0.0, 0.0, 0.0};
      for (int rate = 0; rate < 3; ++rate) {
        Options options = make_options(kit, rate);
        options.tuning.level_reference_deg = reference_for(preferred);
        check(label(kit, rate,
                    "(the preference is inside its bounds: the law is given "
                    "all of it)"),
              nearly_equal(cast<double>(options.tuning.level_reference_deg), preferred, 1.0e-9));
        options.distance_cm = course.distance_cm;
        options.max_seconds = course.max_seconds;
        options.keep_trace = true;
        const Result result = sim::run(kit.robot, course.ground, options);
        report(kit, course.name, rate, result);
        expect_sound(kit, rate, result);
        steadies[rate] = result.steady_residual_deg;
        if (!check(label(kit, rate, "a trace"), count(result.trace) > 0)) {
          continue;
        }
        const Vec2d end = result.trace.back().true_attitude_deg;
        // It starts as the ground has it and is walked to the
        // preference on the tilt policy: that far at its rate, the time
        // to get up to that rate, and a little for the legs. From there
        // on what is left is the grade breaks'.
        const double walked_by = max(
            2.6, length(preferred - course.start_ground_deg) / kit.tuning.tilt_rate_deg_per_sec +
                     kit.tuning.tilt_rate_deg_per_sec / kit.tuning.tilt_accel_deg_per_sec2 + 0.4);
        const double break_peak_deg = peak_tilt_between(result, options.tuning, walked_by, 100.0);
        note(text("%s | %s | %s | prefers (%.1f, %.1f) deg on ground ending "
                  "(%.1f, %.1f): ends at (%.2f, %.2f), at most %.2f deg off "
                  "its preference from %.1f s on",
                  kit.name, course.name, kFrameNames[rate], preferred.x(), preferred.y(),
                  course.end_ground_deg.x(), course.end_ground_deg.y(), end.x(), end.y(),
                  break_peak_deg, walked_by));
        // (off level here is off the preference: the reference is the
        // preference, dry_run.hpp.)
        check(label(kit, rate, text("%s: held at the preferred tilt", course.name)),
              result.steady_residual_deg <= 0.5);
        check_equal(label(kit, rate, text("%s: the preferred pitch", course.name)), end.x(),
                    preferred.x(), 0.25);
        check_equal(label(kit, rate, text("%s: the preferred roll", course.name)), end.y(),
                    preferred.y(), 0.25);
        // ... which is neither level nor the ground's own attitude.
        check(label(kit, rate, text("%s: not levelled to the horizontal", course.name)),
              inclination(end) >= inclination(preferred) - 0.4);
        check(label(kit, rate, text("%s: the legs took the ground out", course.name)),
              length(end - course.end_ground_deg) >= 1.0);
        check(label(kit, rate, text("%s: the peak once at the preference", course.name)),
              break_peak_deg <= 0.7);
        check(label(kit, rate, text("%s: walked there, not snapped", course.name)),
              result.max_true_rate_deg_per_sec <= 3.5);
        check(label(kit, rate, text("%s: inside the legs' reach", course.name)),
              result.seconds_at_reach == 0.0);
      }
      expect_rates_agree(kit, course.name, steadies, kit.tuning.deadband_deg);
    }
  }
}

// Catches: a change of the preferred tilt that steps the rider (the wanted
// attitude set to its new goal at once, or moved past the tilt policy's rate
// or acceleration), one that overshoots, and one that a robot at rest on a
// slope never answers (settled, it stopped looking at where level is).
TEST_CASE("Level.DryRun.PreferenceChangeOnASlope") {

  for (const Kit &kit : kits()) {
    // Parked on a grade with a cross fall. Level first; at 6 s the rider
    // asks for the preferred tilt, at 11 s for its opposite, at 17 s for
    // level again.
    const Ground course = plane(kit.grade_deg, 0.5 * kit.cross_deg);
    const Vec2d preferred = preferred_tilt(kit);
    const double change_at[3] = {6.0, 11.0, 17.0};
    const Vec2d references[4] = {Vec2d{}, preferred, -preferred, Vec2d{}};
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.speed_cm_s = 0.0;
      options.max_seconds = 22.0;
      options.keep_trace = true;
      for (int change = 0; change < 3; ++change) {
        DryEvent event = make_event(change_at[change], Event::SET_REFERENCE);
        event.plane_deg = cast<double>(reference_for(references[change + 1]));
        options.events.push_back(event);
      }
      const Result result = sim::run(kit.robot, course, options);
      report(kit, "preference change, parked on a slope", rate, result);
      // The wanted attitude within the tilt policy's rate and
      // acceleration over the whole run, the three changes included.
      expect_sound(kit, rate, result);
      check(label(kit, rate, "the rider moved, and no faster than the tilt policy allows"),
            result.max_true_rate_deg_per_sec >= 1.0 && result.max_true_rate_deg_per_sec <= 3.5);
      check(label(kit, rate, "inside the legs' reach throughout"), result.seconds_at_reach == 0.0);
      check(label(kit, rate, "level again at the end"), result.final_tilt_deg <= 0.4);

      // At rest before the first change: settled, nothing written.
      const Sample *before = sample_at(result, change_at[0] - 0.1);
      if (check_there(label(kit, rate, "a frame before the first change"), before)) {
        check(label(kit, rate, "settled level before the change"),
              before->out.quiet && inclination(before->true_attitude_deg) <= 0.4);
      }
      for (int change = 0; change < 3; ++change) {
        const Vec2d from = references[change];
        const Vec2d to = references[change + 1];
        const double until = change < 2 ? change_at[change + 1] : options.max_seconds;
        const double way_deg = length(to - from);
        const Vec2d along = (to - from) / way_deg;
        // The change wakes it, and it is at the new preference well
        // before the next one.
        const Sample *woken = sample_at(result, change_at[change] + 0.5);
        const Sample *there = sample_at(result, until - 0.1);
        if (!check_there(label(kit, rate, "frames after the change"), woken) ||
            !check_there(label(kit, rate, "frames before the next"), there)) {
          continue;
        }
        check_not(
            label(kit, rate, text("change %d: it is answered (not left at rest)", change + 1)),
            woken->out.quiet);
        check(label(kit, rate, text("change %d: the wanted attitude arrives", change + 1)),
              nearly_equal(cast<double>(there->out.wanted_deg), to, 0.05));
        check(label(kit, rate,
                    text("change %d: the rider is held at the new preference", change + 1)),
              length(there->true_attitude_deg - to) <= 0.4);
        // No overshoot, and no wandering off the straight line between
        // the two: frame by frame from the change to the next.
        double most_along = 0.0, most_wanted_along = 0.0, most_across = 0.0, most_step_deg = 0.0;
        Vec2d last = true_attitude_at(result, change_at[change] - 1.0e-3);
        for (const Sample &sample : result.trace) {
          if (sample.seconds < change_at[change] - 1.0e-6 || sample.seconds >= until - 1.0e-6) {
            continue;
          }
          most_along = max(most_along, dot(sample.true_attitude_deg - from, along));
          most_wanted_along =
              max(most_wanted_along, dot(cast<double>(sample.out.wanted_deg) - from, along));
          most_across =
              max(most_across, abs(cross(cast<double>(sample.out.wanted_deg) - from, along)));
          most_step_deg = max(most_step_deg, length(sample.true_attitude_deg - last));
          last = sample.true_attitude_deg;
        }
        note(text("%s | preference change %d | %s | %.2f deg asked: rider at "
                  "most %.2f deg along it, wanted %.3f; wanted off the line "
                  "%.3f; largest step in a frame %.3f deg",
                  kit.name, change + 1, kFrameNames[rate], way_deg, most_along, most_wanted_along,
                  most_across, most_step_deg));
        check(label(kit, rate,
                    text("change %d: the wanted attitude never passes the "
                         "preference",
                         change + 1)),
              most_wanted_along <= way_deg + 1.0e-6);
        check(label(kit, rate,
                    text("change %d: the wanted attitude goes straight there", change + 1)),
              most_across <= 0.02);
        check(label(kit, rate, text("change %d: the rider does not overshoot", change + 1)),
              most_along <= way_deg + 0.1);
        // A frame's worth of the policy's rate, and the legs' lag.
        check(label(kit, rate, text("change %d: no step in any one frame", change + 1)),
              most_step_deg <= 3.5 * kFrameSeconds[rate] + 0.05);
      }
    }
  }
}

// Catches: a change of the preferred tilt made on the move, as the ground
// changes under the robot, that is lost (the grade break's own correction
// taken for the answer), that steps the rider, or that takes the wanted
// attitude past the tilt policy while both are being answered at once.
TEST_CASE("Level.DryRun.PreferenceChangeOverAGradeBreak") {

  for (const Kit &kit : kits()) {
    // Driving level ground onto a grade; the rider asks for the preferred
    // tilt as the first wheels meet it.
    const Vec2d preferred = preferred_tilt(kit);
    const Ground course = ramp_up(kit.grade_deg, 500.0);
    double steadies[3] = {0.0, 0.0, 0.0};
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.distance_cm = 480.0;
      options.max_seconds = 40.0;
      options.keep_trace = true;
      DryEvent event = make_event(kit.stall_at_seconds, Event::SET_REFERENCE);
      event.plane_deg = cast<double>(reference_for(preferred));
      options.events.push_back(event);
      const Result result = sim::run(kit.robot, course, options);
      report(kit, "preference change over a grade break", rate, result);
      // The wanted attitude within the tilt policy's rate and
      // acceleration throughout, the change and the break together.
      expect_sound(kit, rate, result);
      steadies[rate] = result.steady_residual_deg;
      if (!check(label(kit, rate, "a trace"), count(result.trace) > 0)) {
        continue;
      }
      const Sample *before = sample_at(result, kit.stall_at_seconds - 0.2);
      const Vec2d end = result.trace.back().true_attitude_deg;
      // The most the rider was off the reference in force from when the
      // walk to the preference is over.
      const double walked_by =
          kit.stall_at_seconds + length(preferred) / kit.tuning.tilt_rate_deg_per_sec +
          kit.tuning.tilt_rate_deg_per_sec / kit.tuning.tilt_accel_deg_per_sec2 + 0.4;
      double most_off_deg = 0.0;
      for (const Sample &sample : result.trace) {
        if (sample.seconds >= walked_by) {
          most_off_deg = max(most_off_deg, inclination(sample.true_attitude_deg - preferred));
        }
      }
      note(text("%s | preference change over a grade break | %s | asked (%.1f, "
                "%.1f) deg at %.1f s: ends at (%.2f, %.2f) on %.1f deg of "
                "grade, at most %.2f deg off it from %.1f s on",
                kit.name, kFrameNames[rate], preferred.x(), preferred.y(), kit.stall_at_seconds,
                end.x(), end.y(), kit.grade_deg, most_off_deg, walked_by));
      if (check_there(label(kit, rate, "a frame before the change"), before)) {
        check(label(kit, rate, "level before the change"),
              inclination(before->true_attitude_deg) <= 0.4 &&
                  length(cast<double>(before->out.wanted_deg)) <= 0.05);
      }
      check(label(kit, rate, "it got onto the grade"), result.travel_cm >= 480.0);
      check_equal(label(kit, rate, "the preferred pitch, on the grade"), end.x(), preferred.x(),
                  0.25);
      check_equal(label(kit, rate, "the preferred roll, on the grade"), end.y(), preferred.y(),
                  0.25);
      check(label(kit, rate, "the wanted attitude is the preference"),
            nearly_equal(cast<double>(result.trace.back().out.wanted_deg), preferred, 0.05));
      check(label(kit, rate, "held at the preference"), result.steady_residual_deg <= 0.5);
      check(label(kit, rate, "the grade break costs no more with the change than without"),
            most_off_deg <= 0.7);
      check(label(kit, rate, "the rider moved, and no faster than the tilt policy allows"),
            result.max_true_rate_deg_per_sec >= 1.0 && result.max_true_rate_deg_per_sec <= 3.5);
      check(label(kit, rate, "inside the legs' reach"), result.seconds_at_reach == 0.0);
    }
    expect_rates_agree(kit, "preference change over a grade break", steadies,
                       kit.tuning.deadband_deg);
  }
}

// Catches: a preference chosen while the level assist was off that is
// snapped to when it is switched on (the wanted attitude must start where
// the base is and walk), or forgotten (levelled to the horizontal).
TEST_CASE("Level.DryRun.PreferenceSetBeforeSwitchingOn") {

  for (const Kit &kit : kits()) {
    // Parked on a grade with a cross fall, off, the preference already
    // chosen; switched on at 2 s.
    const Vec2d ground_deg(kit.grade_deg, 0.5 * kit.cross_deg);
    const Ground course = plane(ground_deg.x(), ground_deg.y());
    const Vec2d preferred = preferred_tilt(kit);
    const double on_at = 2.0;
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.tuning.level_reference_deg = reference_for(preferred);
      options.speed_cm_s = 0.0;
      options.max_seconds = 12.0;
      options.enabled_at_start = false;
      options.keep_trace = true;
      options.events.push_back(make_event(on_at, Event::ENABLE));
      const Result result = sim::run(kit.robot, course, options);
      report(kit, "preference set before switching on", rate, result);
      expect_sound(kit, rate, result);
      const Sample *off = sample_at(result, on_at - 0.2);
      if (!check_there(label(kit, rate, "a frame while off"), off) ||
          !check(label(kit, rate, "a trace"), count(result.trace) > 0)) {
        continue;
      }
      const Vec2d stood = off->true_attitude_deg;
      check(label(kit, rate, "off: the base lies as the ground has it, nothing on the legs"),
            off->out.state == State::OFF && length(stood - ground_deg) <= 0.3 &&
                count(result.trace[0].out.dz) > 0);
      // The first frame it is levelling on: the wanted attitude is where
      // the base is, not where the rider prefers.
      const Sample *first = nullptr;
      for (const Sample &sample : result.trace) {
        if (sample.out.state == State::ACTIVE) {
          first = &sample;
          break;
        }
      }
      const Vec2d end = result.trace.back().true_attitude_deg;
      note(text("%s | preference set before switching on | %s | stood at (%.2f, "
                "%.2f), prefers (%.1f, %.1f): first wanted (%.2f, %.2f), ends "
                "at (%.2f, %.2f); largest leg step in a frame %.3f cm",
                kit.name, kFrameNames[rate], stood.x(), stood.y(), preferred.x(), preferred.y(),
                first ? first->out.wanted_deg.x() : 0.0, first ? first->out.wanted_deg.y() : 0.0,
                end.x(), end.y(), result.max_leg_step_cm));
      if (check_there(label(kit, rate, "it came on"), first)) {
        check(label(kit, rate, "switched on: the wanted attitude starts where the base is"),
              length(cast<double>(first->out.wanted_deg) - stood) <= 0.3);
        check(label(kit, rate, "(which is not the preference)"), length(stood - preferred) >= 2.0);
      }
      check(label(kit, rate, "walked to the preference, not snapped"),
            result.max_true_rate_deg_per_sec >= 1.0 && result.max_true_rate_deg_per_sec <= 3.5);
      // A frame of the policy's rate at the farthest leg, and a little.
      check(label(kit, rate, "no leg stepped"), result.max_leg_step_cm <= 0.6);
      check_equal(label(kit, rate, "the preferred pitch"), end.x(), preferred.x(), 0.25);
      check_equal(label(kit, rate, "the preferred roll"), end.y(), preferred.y(), 0.25);
      check(label(kit, rate, "held at the preference"), result.steady_residual_deg <= 0.4);
    }
  }
}

// Catches: a preference that, with the ground's slope, asks more of the legs
// than they have, taken for a fault or answered by legs past their margin;
// the wanted tilt's allowance and the past-reach status measured from the
// horizontal rather than from what the rider asked for; and the base not
// brought as near the preference as the law plans to.
//
// What the rider gets, by the law's own rule (wanted_tilt_goal): the part of
// the asked correction the legs' PLANNED reach (their travel less the margin
// and the soft zone) cannot give is kept as tilt off the preference, up to
// max_tilt_deg; resting there the base is held off the preference by the legs'
// reach, and the status says so ("at reach", with what stops the legs) for
// as long as it is. Asked for more than that, the legs go to their margin,
// the base keeps the rest, and the status is "slope past levelling reach".
TEST_CASE("Level.DryRun.PreferencePastTheLegsReach") {

  // The six-wheeled robot with its legs cut to 4 cm either way, parked nose
  // up. At the corners' 45 cm the legs plan on 1.5 cm (0.5 margin and 2
  // soft zone off): 1.91 deg; to the margin they have 3.5 cm: 4.45 deg.
  Kit kit = six_wheel();
  kit.name = "six wheels, shorter legs";
  for (RobotLeg &leg : kit.robot.legs) {
    leg.min_z = leg.stance_z - 4.0;
    leg.max_z = leg.stance_z + 4.0;
  }
  const double planned_deg = rad_to_deg(atan(1.5 / 45.0));
  const double hard_deg = rad_to_deg(atan(3.5 / 45.0));
  struct Trial {
    const char *name;
    double ground_deg;
    double preferred_deg;
    /** Where the base ends (deg, pitch), and whether that is past the
     *  tilt policy's allowance off the preference. */
    double ends_at_deg;
    bool past;
  };
  const Trial cases[2] = {
      // 3 deg nose up, 3 deg nose down asked: 6 asked of a planned 1.91.
      // The other 4.09 is kept, inside the 5 deg allowance.
      {"preference a little past the legs' planned reach", 3.0, -3.0, 3.0 - planned_deg, false},
      // 6 deg nose up, 4 deg nose down asked: 10 asked. The wanted tilt
      // stops 5 deg off the preference, which asks 5 of the legs' 4.45: the
      // legs sit on their margin and the base is 5.55 deg off the
      // preference. Off the horizontal it is only 1.55 deg, well inside the
      // allowance: measured from there nothing would be said.
      {"preference far past the legs' reach", 6.0, -4.0, 6.0 - hard_deg, true},
  };
  for (const Trial &trial : cases) {
    const Vec2d preferred(trial.preferred_deg, 0.0);
    const double short_deg = trial.ends_at_deg - trial.preferred_deg;
    const Ground course = plane(trial.ground_deg, 0.0);
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.tuning.level_reference_deg = reference_for(preferred);
      options.speed_cm_s = 0.0;
      options.max_seconds = 14.0;
      options.keep_trace = true;
      const Result result = sim::run(kit.robot, course, options);
      report(kit, trial.name, rate, result);
      expect_sound(kit, rate, result);
      if (!check(label(kit, rate, "a trace"), count(result.trace) > 0)) {
        continue;
      }
      const Sample &last = result.trace.back();
      note(text("%s | %s | %s | %.1f deg ground, prefers %.1f: ends at (%.2f, "
                "%.2f), %.2f deg off the preference; wanted (%.2f, %.2f); "
                "status %d; at reach %.2f s; largest offset %.2f cm",
                kit.name, trial.name, kFrameNames[rate], trial.ground_deg, trial.preferred_deg,
                last.true_attitude_deg.x(), last.true_attitude_deg.y(), result.steady_residual_deg,
                last.out.wanted_deg.x(), last.out.wanted_deg.y(), static_cast<int>(last.out.status),
                result.seconds_at_reach, result.max_offset_cm));
      check_equal(label(kit, rate, text("%s: where the base ends", trial.name)),
                  last.true_attitude_deg.x(), trial.ends_at_deg, 0.3);
      check_equal(label(kit, rate, text("%s: no roll comes of it", trial.name)),
                  last.true_attitude_deg.y(), 0.0, 0.2);
      // (Off the horizontal it would read ends_at_deg, 2.5 deg and more away.)
      check_equal(label(kit, rate,
                        text("%s: the shortfall is measured against the preference", trial.name)),
                  result.steady_residual_deg, short_deg, 0.3);
      check_equal(label(kit, rate, text("%s: still levelling", trial.name)),
                  static_cast<int>(result.final_state), static_cast<int>(State::ACTIVE));
      if (trial.past) {
        check(label(kit, rate,
                    text("%s: the wanted tilt stops at the policy's allowance "
                         "off the preference",
                         trial.name)),
              nearly_equal(last.out.wanted_deg.x(), trial.preferred_deg + kit.tuning.max_tilt_deg,
                           0.05));
        check(label(kit, rate, text("%s: the allocation was cut back", trial.name)),
              result.seconds_at_reach > 1.0);
        check(label(kit, rate, text("%s: no leg past its margin", trial.name)),
              result.max_offset_cm <= 3.5 + 0.01);
        check(label(kit, rate, text("%s: it says the slope is past reach", trial.name)),
              last.out.status == Status::PAST_REACH);
      } else {
        check(label(kit, rate,
                    text("%s: the wanted tilt takes what the legs do not plan to", trial.name)),
              nearly_equal(last.out.wanted_deg.x(), trial.ends_at_deg, 0.1));
        check(label(kit, rate, text("%s: the legs stay out of their soft zone", trial.name)),
              result.max_offset_cm <= 1.5 + 0.15 && result.seconds_at_reach == 0.0);
        // Held off the preference by the legs' reach: said, steadily,
        // for the whole of the last two seconds, with what stops them.
        int not_said = 0;
        for (const Sample &sample : result.trace) {
          not_said += sample.seconds >= last.seconds - 2.0 &&
                              !(sample.out.status == Status::AT_REACH &&
                                sample.out.reach_limit == ReachLimit::LEG_TRAVEL)
                          ? 1
                          : 0;
        }
        check_equal(label(kit, rate,
                          text("%s: resting there is said: at reach, at a "
                               "leg's travel, on every frame",
                               trial.name)),
                    not_said, 0);
        check(label(kit, rate, text("%s: level.reach reads none left", trial.name)),
              last.out.reach_left <= 0.1);
      }
    }
  }
}

namespace {
/**
 * The six-wheeled robot standing on its centre and rear legs, as a stance
 * for driving on two axles does: the front pair carried 12 cm clear of the
 * ground and 0.3 cm short of its retract stop. Its centre of mass is moved
 * aft to sit well inside the four that stand.
 */
Kit raised_fronts() {
  Kit kit = six_wheel();
  kit.name = "raised fronts";
  for (int index = 0; index < 2; ++index) {
    kit.robot.legs[index].stance_z = -18.0;
    kit.robot.legs[index].max_z = -17.7;
  }
  kit.robot.centre_of_mass = Vec3d(-18.0, 0.0, 10.0);
  return kit;
}

/**
 * The six-wheeled robot with legs that can make a centimetre inside one
 * frame (60 cm/s), and that do not all answer alike: the rear pair picks
 * up speed a tenth as fast as the others.
 */
Kit quick_legs() {
  Kit kit = six_wheel();
  kit.name = "quick legs";
  for (int index = 0; index < count(kit.robot.legs); ++index) {
    kit.robot.legs[index].max_rate_cm_s = 60.0;
    kit.robot.legs[index].max_accel_cm_s2 = index >= 4 ? 60.0 : 600.0;
  }
  kit.robot.centre_of_mass = Vec3d(-18.0, 0.0, 10.0);
  return kit;
}

/** When the law's state first was State at or after from_seconds (s); -1 if never. */
double first_time_in(const Result &result, State state, double from_seconds) {
  for (const Sample &sample : result.trace) {
    if (sample.seconds >= from_seconds && sample.out.state == state) {
      return sample.seconds;
    }
  }
  return -1.0;
}
} // namespace

// Catches: a ground estimate bent by legs that do not carry the robot. A
// raised leg asked to retract with the plane stops on its retract stop; fitted
// with the rest it makes the correction read short, the base settles short of
// level and never reads at rest, and a release walks to the wrong ground and
// waits out its time limit.
TEST_CASE("Level.DryRun.RaisedLegsOnTheirStop") {

  const Kit kit = raised_fronts();
  struct Trial {
    const char *name;
    Vec2d ground_deg;
  };
  // Nose up and the +Y side up are the ways that ask a raised front leg to
  // retract; nose down is the control, where both extend freely.
  const Trial cases[4] = {{"nose up", Vec2d(6.0, 0.0)},
                          {"cross", Vec2d(0.0, 6.0)},
                          {"both", Vec2d(4.0, -4.0)},
                          {"nose down", Vec2d(-6.0, 0.0)}};
  for (const Trial &trial : cases) {
    const Ground course = plane(trial.ground_deg.x(), trial.ground_deg.y());
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(kit, rate);
      options.speed_cm_s = 0.0;
      options.enabled_at_start = false;
      options.max_seconds = 24.0;
      options.keep_trace = true;
      options.events.push_back(make_event(1.0, Event::ENABLE));
      options.events.push_back(make_event(12.0, Event::DISABLE));
      const Result result = sim::run(kit.robot, course, options);
      report(kit, trial.name, rate, result);
      expect_sound(kit, rate, result);
      if (count(result.trace) == 0) {
        fail("no trace");
        continue;
      }
      const auto say = [&](const std::string &what) {
        return text("%s, %s, %s: %s", kit.name, trial.name, kFrameNames[rate], what);
      };

      const Vec2d start_deg = result.trace[0].true_attitude_deg;
      check(say("parked on the slope, on four legs"),
            length(start_deg - trial.ground_deg) <= 0.3 && result.trace[0].touching == 4);

      const Sample *levelled = nullptr;
      bool stopped = false;
      for (const Sample &sample : result.trace) {
        if (sample.seconds <= 11.9) {
          levelled = &sample;
          // (At 0.3 cm from the stop; the command may ask past it.)
          stopped = stopped || sample.command_z[0] > kit.robot.legs[0].max_z - 1.0e-6 ||
                    sample.command_z[1] > kit.robot.legs[1].max_z - 1.0e-6;
        }
      }
      if (!levelled) {
        continue;
      }
      if (trial.ground_deg.x() > 0.0 || trial.ground_deg.y() != 0.0) {
        check(say("a raised leg was sent to its stop"), stopped);
      }
      const double level_deg = peak_tilt_between(result, kit.tuning, 9.0, 11.9);
      note(text("%s | %s | %s | level to %.2f deg; ground read as (%.2f, %.2f) "
                "of (%.2f, %.2f); off %.2f s after the switch",
                kit.name, trial.name, kFrameNames[rate], level_deg, levelled->out.ground_deg.x(),
                levelled->out.ground_deg.y(), start_deg.x(), start_deg.y(),
                first_time_in(result, State::OFF, 12.0) - 12.0));
      check(say("level, to the deadband"), level_deg <= 0.3);
      check_equal(say("... and at rest"), static_cast<int>(levelled->out.status),
                  static_cast<int>(Status::SETTLED));
      // What the release walks back to.
      check(say("the ground is read as it is"),
            length(cast<double>(levelled->out.ground_deg) - start_deg) <= 0.25);

      // Switched off: the tilt policy's walk back (6 deg at 3 deg/s, and
      // 0.75 s to pick the rate up and lose it), not the 6 s time limit.
      const double off_at = first_time_in(result, State::OFF, 12.0);
      check(say("switched off: back on the stance in the walk's own time"),
            off_at >= 12.0 && off_at - 12.0 <= 4.5);
      check(say("... within the tilt policy"), result.max_true_rate_deg_per_sec <= 3.5);
      check(say("... every offset exactly zero"), result.final_max_offset_cm == 0.0);
      check_equal(say("... as it started"), result.final_tilt_deg, inclination(start_deg), 0.02);
    }
  }
}

// Catches: every standing leg's offset stepping in one frame when a drive
// mode's stance ramp lifts legs off the ground, or sets them down, under a
// levelled base (the mean the offsets are taken about jumps with the support
// set): on legs quick enough to make the step inside a frame, and not all
// alike, the base pitches with it.
TEST_CASE("Level.DryRun.StanceRampLiftsLegsWhileLevelling") {

  const Kit kit = quick_legs();
  const Ground course = plane(-6.0, 0.0);
  for (int rate = 0; rate < 3; ++rate) {
    Options options = make_options(kit, rate);
    options.speed_cm_s = 0.0;
    options.max_seconds = 20.0;
    options.keep_trace = true;
    // A switch to a drive mode it levels in, 3 s in: levelling starts at
    // once, and 1.1 s later the mode's stance ramp draws the front pair
    // up 10 cm. They leave the support set with some 3 deg of the slope
    // taken out. Then the switch back, at 12 s: the release starts, and
    // the front pair is set down again under it.
    options.events.push_back(make_event(0.0, Event::MODE_RELEASE, 3.0));
    options.events.push_back(make_event(4.1, Event::STANCE_RAMP, 1.25, 10.0, 0));
    options.events.push_back(make_event(4.1, Event::STANCE_RAMP, 1.25, 10.0, 1));
    options.events.push_back(make_event(12.0, Event::MODE_RELEASE, 100.0));
    options.events.push_back(make_event(12.0, Event::STANCE_RAMP, 1.25, -10.0, 0));
    options.events.push_back(make_event(12.0, Event::STANCE_RAMP, 1.25, -10.0, 1));
    const Result result = sim::run(kit.robot, course, options);
    report(kit, "stance ramp lifts the fronts", rate, result);
    expect_sound(kit, rate, result);

    // The legs the ramp does not move: how fast their commands went, and
    // the base with them, frame to frame.
    double most_leg_rate[2] = {0.0, 0.0};
    double most_base_rate[2] = {0.0, 0.0};
    double most_common[2] = {0.0, 0.0};
    for (int index = 1; index < count(result.trace); ++index) {
      const Sample &now = result.trace[index];
      const Sample &was = result.trace[index - 1];
      const int part = now.seconds < 11.0 ? 0 : 1;
      double common = 0.0;
      for (int leg = 2; leg < 6; ++leg) {
        const double move = now.command_z[leg] - was.command_z[leg];
        most_leg_rate[part] = max(most_leg_rate[part], abs(move) / options.frame_seconds);
        common += 0.25 * move;
      }
      most_common[part] = max(most_common[part], abs(common) / options.frame_seconds);
      most_base_rate[part] =
          max(most_base_rate[part],
              length(now.true_attitude_deg - was.true_attitude_deg) / options.frame_seconds);
    }
    note(text("%s | stance ramp lifts the fronts | %s | lifting: legs %.1f "
              "cm/s, their mean %.1f cm/s, base %.1f deg/s a frame; setting "
              "down: %.1f, %.1f, %.1f; over 0.3 s %.2f deg/s",
              kit.name, kFrameNames[rate], most_leg_rate[0], most_common[0], most_base_rate[0],
              most_leg_rate[1], most_common[1], most_base_rate[1],
              result.max_true_rate_deg_per_sec));
    for (int part = 0; part < 2; ++part) {
      const char *what = part == 0 ? "lifting" : "setting down";
      // The ride height's 3 cm/s, and a hair.
      check(label(kit, rate,
                  text("%s: the standing legs' common height moves at the ride "
                       "height's rate (%.2f cm/s)",
                       what, most_common[part])),
            most_common[part] <= kit.tuning.ride_height_rate_cm_per_sec + 0.1);
      // ... and the plane's own part on top: 3 deg/s on a 45 cm arm.
      check(label(kit, rate,
                  text("%s: no standing leg is stepped (%.2f cm/s)", what, most_leg_rate[part])),
            most_leg_rate[part] <= 7.0);
      check(label(kit, rate,
                  text("%s: the base is not jolted (%.2f deg/s in a frame)", what,
                       most_base_rate[part])),
            most_base_rate[part] <= 4.5);
    }
    check(label(kit, rate, "within the tilt policy throughout"),
          result.max_true_rate_deg_per_sec <= 3.5);
    check(label(kit, rate, "level on four legs before the switch back"),
          peak_tilt_between(result, kit.tuning, 9.5, 11.9) <= 0.5);
    check(label(kit, rate, "the fronts did leave the ground"),
          count(result.trace) > 0 && result.trace.back().touching == 6 &&
              result.trace[count(result.trace) / 2].touching == 4);
    check_equal(label(kit, rate, "waiting at the end"), static_cast<int>(result.final_state),
                static_cast<int>(State::SUSPENDED));
    check(label(kit, rate, "... every offset exactly zero"), result.final_max_offset_cm == 0.0);
  }
}

// Catches: the pitch of a body being braked taken for ground. Letting go of
// the stick at speed pitches the base nose down for a few tenths of a second
// whatever the legs do; legs sent after that reading arrive as the base
// comes back by itself, and the knock is answered by a swing the other way.
// Measured against the same stop with the switch off, and against the law
// with the reading taken for the ground at once (which is how it was).
TEST_CASE("Level.DryRun.StopFromSpeed") {

  for (const Kit &kit : kits()) {
    for (const double grade_deg : {0.0, kit.grade_deg}) {
      const Ground course = plane(grade_deg, 0.0);
      for (int rate = 0; rate < 3; ++rate) {
        // 60 cm/s, the stick let go 5 s in: the drive is down to a
        // third in a tenth of a second (6 m/s^2 at first), and the
        // body pitches 1.3 deg with it.
        Options options = make_options(kit, rate);
        options.speed_cm_s = 60.0;
        options.drive_lag_seconds = 0.1;
        options.pitch_per_accel_deg = kBodyPitchPerAccel;
        options.max_seconds = 9.0;
        options.keep_trace = true;
        options.events.push_back(make_event(5.0, Event::SET_SPEED, 0.0, 0.0));

        Options off_options = options;
        off_options.enabled_at_start = false;
        Options before_options = options;
        before_options.ground = no_gate();
        const Result off = sim::run(kit.robot, course, off_options);
        const Result before = sim::run(kit.robot, course, before_options);
        const Result result = sim::run(kit.robot, course, options);
        const Swing off_swing = swing_between(off, 5.0, 8.0, options.frame_seconds);
        const Swing before_swing = swing_between(before, 5.0, 8.0, options.frame_seconds);
        const Swing swing = swing_between(result, 5.0, 8.0, options.frame_seconds);
        const std::string trial = text("stop from 60 cm/s on %.0f deg", grade_deg);
        report(kit, trial, rate, result);
        note(text("%s | %s | %s | swing %.2f deg at %.1f deg/s; switched off %.2f at "
                  "%.1f; with the reading taken for the ground at once %.2f at %.1f",
                  kit.name, trial, kFrameNames[rate], swing.range_deg, swing.rate_deg_per_sec,
                  off_swing.range_deg, off_swing.rate_deg_per_sec, before_swing.range_deg,
                  before_swing.rate_deg_per_sec));
        expect_sound(kit, rate, result);
        check(label(kit, rate,
                    text("%s: (the stop knocks the base over a degree, "
                         "switched off)",
                         trial)),
              off_swing.range_deg >= 1.0);
        check(label(kit, rate,
                    text("%s: (taken for the ground, the knock is answered by "
                         "a swing the other way: %.2f against %.2f deg)",
                         trial, before_swing.range_deg, off_swing.range_deg)),
              before_swing.range_deg >= 1.3 * off_swing.range_deg);
        check(label(kit, rate,
                    text("%s: the knock is left to pass (%.2f against %.2f deg "
                         "switched off)",
                         trial, swing.range_deg, off_swing.range_deg)),
              swing.range_deg <= 1.2 * off_swing.range_deg);
        check(label(kit, rate,
                    text("%s: ... and the base moves no faster for the legs "
                         "(%.1f against %.1f deg/s)",
                         trial, swing.rate_deg_per_sec, off_swing.rate_deg_per_sec)),
              swing.rate_deg_per_sec <= 1.2 * off_swing.rate_deg_per_sec);
        check(label(kit, rate, text("%s: level before the stop", trial)),
              peak_tilt_between(result, kit.tuning, 4.0, 5.0) <= 0.5);
        check(label(kit, rate, text("%s: level after it", trial)),
              result.steady_residual_deg <= 0.3);
        check(label(kit, rate, text("%s: no rocking after it", trial)),
              result.steady_tilt_range_deg <= 0.2);
      }
    }
  }
}

// Catches: a knock on a robot that stands, or crawls, followed as ground
// would be. (On a robot at cruising speed a knock cannot be told from ground
// by how far it has travelled: the ground could have turned as fast. That
// one is reported, and held to being no worse than it was.)
TEST_CASE("Level.DryRun.KnockStandingAndOnTheMove") {

  const Ground flat = plane(0.0, 0.0);
  // The most the swing may be of the same knock with the switch off:
  // standing, crawling, cruising (not asked of it there).
  const double speeds[3] = {0.0, 10.0, 40.0};
  const double allowed[3] = {1.2, 1.25, 0.0};
  for (const Kit &kit : kits()) {
    for (int speed_index = 0; speed_index < 3; ++speed_index) {
      for (int rate = 0; rate < 3; ++rate) {
        // 1.5 deg nose down, gone in a fraction of a second.
        Options options = make_options(kit, rate);
        options.speed_cm_s = speeds[speed_index];
        options.max_seconds = 8.0;
        options.keep_trace = true;
        DryEvent kick = make_event(3.0, Event::ATTITUDE_KICK, 0.15);
        kick.plane_deg = Vec2d(-1.5, 0.0);
        options.events.push_back(kick);

        Options off_options = options;
        off_options.enabled_at_start = false;
        Options before_options = options;
        before_options.ground = no_gate();
        const Swing off =
            swing_between(sim::run(kit.robot, flat, off_options), 3.0, 6.0, options.frame_seconds);
        const Swing before = swing_between(sim::run(kit.robot, flat, before_options), 3.0, 6.0,
                                           options.frame_seconds);
        const Result result = sim::run(kit.robot, flat, options);
        const Swing swing = swing_between(result, 3.0, 6.0, options.frame_seconds);
        const std::string trial = text("a 1.5 deg knock at %.0f cm/s", speeds[speed_index]);
        note(text("%s | %s | %s | swing %.2f deg at %.1f deg/s; switched off %.2f at "
                  "%.1f; with the reading taken for the ground at once %.2f at %.1f",
                  kit.name, trial, kFrameNames[rate], swing.range_deg, swing.rate_deg_per_sec,
                  off.range_deg, off.rate_deg_per_sec, before.range_deg, before.rate_deg_per_sec));
        expect_sound(kit, rate, result);
        check(label(kit, rate, text("%s: level after it", trial)),
              result.steady_residual_deg <= 0.3);
        if (allowed[speed_index] > 0.0) {
          check(label(kit, rate,
                      text("%s: (taken for the ground, it is answered by a "
                           "swing the other way: %.2f against %.2f deg)",
                           trial, before.range_deg, off.range_deg)),
                before.range_deg >= 1.25 * off.range_deg);
          check(label(kit, rate,
                      text("%s: left to pass (%.2f against %.2f deg switched off)", trial,
                           swing.range_deg, off.range_deg)),
                swing.range_deg <= allowed[speed_index] * off.range_deg);
        } else {
          check(label(kit, rate,
                      text("%s: no worse than with no gate (%.2f against %.2f deg)", trial,
                           swing.range_deg, before.range_deg)),
                swing.range_deg <= before.range_deg + 0.05);
        }
      }
    }
  }
}

// Catches: a body that pitches under the drive's own changes of speed
// spoiling a grade break at speed (the speed cap slows the drive through the
// break, the body pitches with that, and a law that reads the pitch for
// ground slows the drive further for it).
TEST_CASE("Level.DryRun.GradeBreakAtSpeedWithABodyThatPitches") {

  const double speeds[3] = {40.0, 80.0, 120.0};
  for (const Kit &each : kits()) {
    const Kit kit = following_only(each);
    const Ground course = ramp_up(kit.grade_deg, 900.0);
    for (int rate = 0; rate < 3; ++rate) {
      for (const double speed : speeds) {
        Options options = make_options(kit, rate);
        options.speed_cm_s = speed;
        options.distance_cm = 800.0;
        options.pitch_per_accel_deg = kBodyPitchPerAccel;
        options.keep_trace = true;
        Options before_options = options;
        before_options.ground = no_gate();
        const Result result = sim::run(kit.robot, course, options);
        const Result before = sim::run(kit.robot, course, before_options);
        // (From a second in: the start's own pitch is the body's, not the break's.)
        const double peak = peak_tilt_between(result, kit.tuning, 1.0, 1000.0);
        const double was = peak_tilt_between(before, kit.tuning, 1.0, 1000.0);
        note(text("%s | grade break at %.0f cm/s, the body pitching with the "
                  "drive | %s | peak %.2f deg, least speed scale %.2f; with "
                  "the reading taken for the ground at once %.2f deg, %.2f",
                  kit.name, speed, kFrameNames[rate], peak, result.min_speed_scale, was,
                  before.min_speed_scale));
        expect_sound(kit, rate, result);
        check(label(kit, rate, "it got there"), result.travel_cm >= 800.0);
        check(label(kit, rate,
                    text("at %.0f cm/s the break is followed as well as with "
                         "no gate (%.2f against %.2f deg)",
                         speed, peak, was)),
              peak <= was + 0.2);
        check(label(kit, rate,
                    text("at %.0f cm/s the drive is slowed hardly more for it "
                         "(%.2f against %.2f)",
                         speed, result.min_speed_scale, before.min_speed_scale)),
              result.min_speed_scale >= before.min_speed_scale - 0.1);
        check(label(kit, rate, "level on the grade"), result.steady_residual_deg <= 0.5);
      }
    }
  }
}

// Catches: "at rest" declared, or kept, while a drive mode's stance ramp is
// still moving the baselines: nothing is written at rest, so the base goes
// where the ramp carries it (under the wake error) and stays there reading
// "Level, at rest". And a quick stance change under a standing robot taken
// for a knock: what the baselines turn the stance by is the stance's, and is
// followed.
TEST_CASE("Level.DryRun.StanceRampUnderABaseAtRest") {

  const Ground flat = plane(0.0, 0.0);
  // A part of each kit's stance change that tilts its base by 0.38 deg:
  // between the settle error and the wake error.
  const double small_share[2] = {0.2, 0.33};
  const std::vector<Kit> all_kits = kits();
  for (int kit_index = 0; kit_index < count(all_kits); ++kit_index) {
    const Kit &kit = all_kits[kit_index];
    const double small_cm = small_share[min(kit_index, 1)] * kit.ramp_cm;
    for (int rate = 0; rate < 3; ++rate) {
      {
        // Parked, level and at rest; then the ramp, over three seconds.
        Options options = make_options(kit, rate);
        options.speed_cm_s = 0.0;
        options.max_seconds = 12.0;
        options.keep_trace = true;
        for (const int leg : kit.ramp_legs) {
          options.events.push_back(make_event(4.0, Event::STANCE_RAMP, 3.0, small_cm, leg));
        }
        Options off_options = options;
        off_options.enabled_at_start = false;
        const Result off = sim::run(kit.robot, flat, off_options);
        const Result result = sim::run(kit.robot, flat, options);
        report(kit, "stance ramp under a base at rest", rate, result);
        expect_sound(kit, rate, result);
        bool rest_before = false;
        int rest_during = 0;
        int written_during = 0;
        for (const Sample &sample : result.trace) {
          rest_before =
              rest_before || (sample.seconds > 3.5 && sample.seconds < 3.95 && sample.out.quiet);
          // (From half a second in: a baseline has moved once it is
          // kBaselineStillCm from where it stood, which this slow a
          // ramp takes a quarter of a second to do.)
          if (sample.seconds > 4.5 && sample.seconds < 6.95) {
            rest_during += sample.out.quiet || sample.out.status == Status::SETTLED ? 1 : 0;
            written_during += sample.out.write ? 1 : 0;
          }
        }
        note(text("%s | stance ramp under a base at rest | %s | switched off "
                  "the ramp leaves the base %.2f deg off level; on, %.2f deg; "
                  "frames at rest while it ran %d, written %d",
                  kit.name, kFrameNames[rate], off.final_tilt_deg, result.final_tilt_deg,
                  rest_during, written_during));
        check(label(kit, rate, "at rest before the ramp"), rest_before);
        check(label(kit, rate,
                    "(the ramp alone tilts the base: past the settle error, "
                    "and by less than would wake it)"),
              off.final_tilt_deg > kit.tuning.settle_error_deg + 0.03 &&
                  off.final_tilt_deg < kit.tuning.wake_error_deg - 0.05);
        check_equal(label(kit, rate, "no frame at rest while the baselines move"), rest_during, 0);
        check(label(kit, rate, "... and the offsets are written through it"), written_during > 0);
        check(label(kit, rate,
                    text("the base is not left where the ramp carried it (%.2f "
                         "deg; the ramp alone %.2f)",
                         result.final_tilt_deg, off.final_tilt_deg)),
              result.final_tilt_deg <= 0.2);
        check_equal(label(kit, rate, "at rest again once the ramp is done"),
                    static_cast<int>(result.final_status), static_cast<int>(Status::SETTLED));
        check_equal(label(kit, rate, "... with nothing written"), result.steady_writes, 0);
      }
      {
        // The ramp already under way when the base would settle: no
        // rest until it is done and the settle time has passed.
        Options options = make_options(kit, rate);
        options.speed_cm_s = 0.0;
        options.max_seconds = 9.0;
        options.keep_trace = true;
        for (const int leg : kit.ramp_legs) {
          options.events.push_back(make_event(0.5, Event::STANCE_RAMP, 4.0, small_cm, leg));
        }
        const Result result = sim::run(kit.robot, flat, options);
        double first_rest = -1.0;
        for (const Sample &sample : result.trace) {
          if (sample.seconds > 0.8 && sample.out.quiet && first_rest < 0.0) {
            first_rest = sample.seconds;
          }
        }
        note(text("%s | stance ramp from 0.5 to 4.5 s | %s | first at rest "
                  "%.2f s in; ends %.2f deg off level",
                  kit.name, kFrameNames[rate], first_rest, result.final_tilt_deg));
        // (The settle time from the last time a baseline was found
        // moved, which may be up to a third of a second before the
        // ramp's end.)
        check(label(kit, rate,
                    "no rest is declared while the stance is still being "
                    "ramped in"),
              first_rest >= 4.5 + kit.tuning.settle_seconds - 0.5);
        check(label(kit, rate, "... and the base ends level"), result.final_tilt_deg <= 0.2);
      }
      {
        // A quick stance change, standing: the kit's whole ramp in half
        // a second turns the stance at two to four deg/s, far over what
        // a standing robot's attitude is otherwise followed at.
        Options options = make_options(kit, rate);
        options.speed_cm_s = 0.0;
        options.max_seconds = 9.0;
        options.keep_trace = true;
        for (const int leg : kit.ramp_legs) {
          options.events.push_back(make_event(4.0, Event::STANCE_RAMP, 0.5, kit.ramp_cm, leg));
        }
        Options off_options = options;
        off_options.enabled_at_start = false;
        Options before_options = options;
        before_options.ground = no_gate();
        const Result off = sim::run(kit.robot, flat, off_options);
        const Result before = sim::run(kit.robot, flat, before_options);
        const Result result = sim::run(kit.robot, flat, options);
        const double peak = peak_tilt_between(result, kit.tuning, 4.0, 100.0);
        const double peak_before = peak_tilt_between(before, kit.tuning, 4.0, 100.0);
        // How far the law's ground estimate is behind the stance's own
        // turn half a second after the ramp ended.
        double behind_deg = 0.0;
        for (const Sample &sample : result.trace) {
          if (sample.seconds >= 4.95 && sample.seconds <= 5.05) {
            behind_deg = max(behind_deg, length(cast<double>(sample.out.ground_deg) -
                                                cast<double>(result.trace.back().out.ground_deg)));
          }
        }
        note(text("%s | quick stance change standing | %s | switched off it leaves "
                  "the base %.2f deg off level; on, the peak through it %.2f deg "
                  "(%.2f with the reading taken for the ground at once), and the "
                  "ground estimate %.2f deg behind half a second after",
                  kit.name, kFrameNames[rate], off.final_tilt_deg, peak, peak_before, behind_deg));
        expect_sound(kit, rate, result);
        check(label(kit, rate, "(the stance change alone tilts the base a degree or more)"),
              off.final_tilt_deg >= 1.0);
        check(label(kit, rate,
                    text("the stance's own turn is followed as it is made (the "
                         "estimate %.2f deg behind half a second after)",
                         behind_deg)),
              behind_deg <= 0.25);
        check(label(kit, rate, text("level through it (%.2f deg at most)", peak)),
              peak <= 0.6 * off.final_tilt_deg);
        // (The six-wheeler sits back onto the pair that is drawn up, a
        // rock of its own on top of the stance's turn: that part is
        // followed at the settling allowance, a quarter of a degree
        // behind for a moment.)
        check(label(kit, rate,
                    text("... nearly as well as with no gate (%.2f against "
                         "%.2f deg)",
                         peak, peak_before)),
              peak <= peak_before + 0.3);
        check(label(kit, rate, "level after it"), result.final_tilt_deg <= 0.3);
      }
    }
  }
}

// Catches: a correction stopped by the clearance of wheels carried off the
// ground (the ground ahead rising towards them as the base is levelled nose
// down) with the status reading "Levelling" and level.reach reading most of
// the legs' travel left; and the status dropped a moment after the limit is
// met, with the base still held off level.
TEST_CASE("Level.DryRun.RaisedWheelsClearanceIsSaid") {

  // The front pair carried 12 cm clear and 0.3 cm short of its stop may be
  // asked 0.3 + (12 - 2.5) = 9.8 cm; it is 67.5 cm ahead of the middle of
  // the four that stand: 8.26 deg. The standing legs' own travel would
  // give more than twice that.
  const Kit kit = raised_fronts();
  const double clearance_reach_deg = rad_to_deg(atan(9.8 / 67.5));
  for (int rate = 0; rate < 3; ++rate) {
    {
      // Parked nose up on 10 deg: 1.74 deg past that.
      Options options = make_options(kit, rate);
      options.speed_cm_s = 0.0;
      options.enabled_at_start = false;
      options.max_seconds = 16.0;
      options.keep_trace = true;
      options.events.push_back(make_event(1.0, Event::ENABLE));
      const Result result = sim::run(kit.robot, plane(10.0, 0.0), options);
      report(kit, "10 deg nose up, past the raised wheels' clearance", rate, result);
      expect_sound(kit, rate, result);
      if (!check(label(kit, rate, "a trace"), count(result.trace) > 0)) {
        continue;
      }
      const Sample &last = result.trace.back();
      int not_said = 0;
      int counted = 0;
      double first_said = -1.0;
      for (const Sample &sample : result.trace) {
        const bool said =
            (sample.out.status == Status::AT_REACH || sample.out.status == Status::PAST_REACH) &&
            sample.out.reach_limit == ReachLimit::LIFTED_CLEARANCE;
        if (said && first_said < 0.0) {
          first_said = sample.seconds;
        }
        if (sample.seconds >= 8.0) {
          ++counted;
          not_said += said ? 0 : 1;
        }
      }
      note(text("%s | 10 deg nose up, parked | %s | ends at %.2f deg (the clearance "
                "gives %.2f of the 10); first said %.2f s in; status %d, limit %d, "
                "level.reach %.2f, room %.2f cm, at rest %d, touching %d",
                kit.name, kFrameNames[rate], last.true_attitude_deg.x(), clearance_reach_deg,
                first_said, static_cast<int>(last.out.status),
                static_cast<int>(last.out.reach_limit), last.out.reach_left, last.out.min_margin_cm,
                last.out.quiet ? 1 : 0, last.touching));
      check_equal(label(kit, rate, "the base is held where the raised wheels' clearance leaves it"),
                  last.true_attitude_deg.x(), 10.0 - clearance_reach_deg, 0.35);
      check(label(kit, rate, "(no standing leg is near the end of its 12 cm of travel)"),
            result.max_offset_cm < 6.0);
      check_equal(label(kit, rate,
                        "said on every frame of the last eight seconds: at "
                        "reach, a raised wheel's clearance"),
                  not_said, 0);
      check(label(kit, rate, "(eight seconds of frames)"), counted > 100);
      check(label(kit, rate, "level.reach reads none left"), last.out.reach_left <= 0.05);
      check(label(kit, rate, "the room the speed cap goes by is used up"),
            last.out.min_margin_cm <= 0.3);
      check(label(kit, rate, "at rest there all the same"), last.out.quiet);
      check_equal(label(kit, rate, "the raised wheels are still off the ground"), last.touching, 4);
    }
    {
      // 6 deg: inside it. Level, at rest, and level.reach says how much
      // of the clearance is left (6 of 8.26: a quarter and a bit).
      Options options = make_options(kit, rate);
      options.speed_cm_s = 0.0;
      options.max_seconds = 12.0;
      options.keep_trace = true;
      const Result result = sim::run(kit.robot, plane(6.0, 0.0), options);
      if (!check(label(kit, rate, "a trace"), count(result.trace) > 0)) {
        continue;
      }
      const Sample &last = result.trace.back();
      note(text("%s | 6 deg nose up, parked | %s | ends at %.2f deg; status "
                "%d, level.reach %.2f",
                kit.name, kFrameNames[rate], last.true_attitude_deg.x(),
                static_cast<int>(last.out.status), last.out.reach_left));
      check(label(kit, rate, "6 deg: level"), result.final_tilt_deg <= 0.3);
      check_equal(label(kit, rate, "6 deg: at rest, and nothing to say"),
                  static_cast<int>(last.out.status), static_cast<int>(Status::SETTLED));
      check_equal(label(kit, rate,
                        "6 deg: level.reach is what is left of the raised "
                        "wheels' clearance"),
                  last.out.reach_left, 1.0 - tan(deg_to_rad(6.0)) * 67.5 / 9.8, 0.06);
    }
  }
}

namespace {
/** How far the centre pair comes down, and the front pair goes up, when
 *  the two-stance robot changes from its corner stance to its centre one
 *  (cm, as baselines move: positive retracts). */
constexpr double kCentreDownCm = -4.3;
constexpr double kFrontUpCm = 12.0;

/**
 * The quick-legged six-wheeler in one of two made-up drive stances, as a
 * robot that changes the wheels it stands on with its drive mode has
 * them. On its corners: the centre pair carried 4 cm clear. On its
 * centre and rear legs: the front pair carried 12 cm clear, 0.3 cm short
 * of its retract stop, and the centre pair 0.3 cm below the corners' line
 * (so that the robot sits back onto centre and rear the moment the centre
 * pair is down, a rock of 0.4 deg that is the stance's own). The same
 * robot either way: only where it starts differs.
 */
Kit two_stances(bool on_centres) {
  Kit kit = quick_legs();
  kit.name = on_centres ? "on centre and rear" : "on its corners";
  for (int index = 0; index < 2; ++index) {
    kit.robot.legs[index].max_z = -17.7;
    kit.robot.legs[index].stance_z = on_centres ? -30.0 + kFrontUpCm : -30.0;
    kit.robot.legs[index + 2].stance_z = on_centres ? -30.3 : -30.3 - kCentreDownCm;
  }
  return kit;
}

/** The slopes the hand-over cases are parked on (deg; pitch, roll). */
struct ParkedSlope {
  const char *name;
  Vec2d deg;
};
const ParkedSlope kParkedSlopes[4] = {{"nose up", Vec2d(5.0, 0.0)},
                                      {"nose down", Vec2d(-5.0, 0.0)},
                                      {"cross", Vec2d(0.0, 5.0)},
                                      {"nose down and across", Vec2d(-4.0, -3.0)}};

/** The largest change of any leg's command from one frame to the next
 *  between two times (cm). */
double most_leg_step_between(const Result &result, double from_seconds, double to_seconds) {
  double most = 0.0;
  for (int index = 1; index < count(result.trace); ++index) {
    const Sample &now = result.trace[index];
    if (now.seconds < from_seconds || now.seconds > to_seconds) {
      continue;
    }
    for (int leg = 0; leg < count(now.command_z); ++leg) {
      most = max(most, abs(now.command_z[leg] - result.trace[index - 1].command_z[leg]));
    }
  }
  return most;
}
} // namespace

// Catches: a hand-back after a take-over that starts levelling again from
// nothing. The taker leaves the base level on the slope in a pose of its own
// (here 3 cm lower than the stance has it); the drive mode's stance ramp then
// turns the base to the ground's attitude, and levelling turns it back: the
// rider is taken a degree and more off level for seconds. With the pose's
// plane taken back out of the baselines the ramp is left a ride height to
// change, and the base stays level through it.
TEST_CASE("Level.DryRun.HandBackToAStance") {

  const Kit kit = two_stances(/*on_centres=*/true);
  for (const ParkedSlope &slope : kParkedSlopes) {
    const Ground course = plane(slope.deg.x(), slope.deg.y());
    for (int rate = 0; rate < 3; ++rate) {
      // Parked and level. At 6 s a take-over: for four seconds the taker
      // has the legs, and draws the four that stand 3 cm up (the base
      // 3 cm down). At 10 s it hands back, and the drive mode's stance
      // ramp takes two seconds to put the stance back.
      Options options = make_options(kit, rate);
      options.speed_cm_s = 0.0;
      options.max_seconds = 20.0;
      options.keep_trace = true;
      DryEvent taken = make_event(6.0, Event::FOLD_ADOPT, 4.0);
      taken.ramp_seconds = 2.0;
      options.events.push_back(taken);
      for (int leg = 2; leg < 6; ++leg) {
        options.events.push_back(make_event(6.5, Event::STANCE_RAMP, 1.5, 3.0, leg));
      }
      Options cold_options = options;
      cold_options.events[0].cold = true;
      const Result cold = sim::run(kit.robot, course, cold_options);
      const Result result = sim::run(kit.robot, course, options);
      report(kit, slope.name, rate, result);
      expect_sound(kit, rate, result);
      if (!check(label(kit, rate, "traces"), count(result.trace) > 0 && count(cold.trace) > 0)) {
        continue;
      }
      const auto say = [&](const std::string &what) {
        return text("%s, %s, %s: %s", kit.name, slope.name, kFrameNames[rate], what);
      };

      const double before = peak_tilt_between(result, kit.tuning, 5.0, 9.9);
      const double peak = peak_tilt_between(result, kit.tuning, 10.0, 20.0);
      const double cold_peak = peak_tilt_between(cold, kit.tuning, 10.0, 20.0);
      const Swing swing = swing_between(result, 10.0, 20.0, options.frame_seconds);
      const Swing cold_swing = swing_between(cold, 10.0, 20.0, options.frame_seconds);
      const double step = most_leg_step_between(result, 10.0 - 0.5 * options.frame_seconds,
                                                10.0 + 1.5 * options.frame_seconds);
      // The plane the legs carried before the take-over, the one the
      // hand-back gave the law, and the pose it was handed.
      Vec2d carried_deg = Vec2d{};
      Vec2d adopted_deg = Vec2d{};
      bool adopted = false;
      double lowest_cm = 0.0;
      for (const Sample &sample : result.trace) {
        if (sample.seconds < 6.0 - 0.5 * options.frame_seconds) {
          carried_deg = cast<double>(sample.out.applied_deg);
        }
        if (sample.out.action == Action::ADOPT) {
          adopted_deg = cast<double>(sample.out.applied_deg);
          adopted = true;
          lowest_cm = sample.command_z[4] - kit.robot.legs[4].stance_z + sample.command_z[5] -
                      kit.robot.legs[5].stance_z + sample.command_z[2] -
                      kit.robot.legs[2].stance_z + sample.command_z[3] - kit.robot.legs[3].stance_z;
          lowest_cm /= 4.0;
        }
      }
      note(text("%s | hand-back onto %s | %s | level to %.2f deg before; "
                "through the hand-back %.2f deg at most, %.2f deg/s (starting "
                "again from nothing: %.2f deg, %.2f deg/s); plane adopted "
                "(%.2f, %.2f); largest leg step at the hand-back %.3f cm",
                kit.name, slope.name, kFrameNames[rate], before, peak, swing.rate_deg_per_sec,
                cold_peak, cold_swing.rate_deg_per_sec, adopted_deg.x(), adopted_deg.y(), step));
      check(say("level before the hand-back, in the taker's pose"), before <= 0.3);
      check(say("(the pose handed back has the standing legs centimetres off "
                "the stance)"),
            adopted && lowest_cm >= 2.5);
      // (The slope's, and the stance's own lean over it: the centre pair
      // stands 0.3 cm below the rear pair's line.)
      check(say("the plane adopted is the one the legs carried before the "
                "take-over"),
            length(adopted_deg - carried_deg) <= 0.1 && length(carried_deg - slope.deg) <= 0.6);
      check(say(text("the base stays level through the hand-back and the "
                     "stance ramp (%.2f deg)",
                     peak)),
            peak <= 0.5);
      check(say("... and is not turned faster than the tilt policy"),
            swing.rate_deg_per_sec <= 3.5);
      // (The stance ramp begins on the same frame: 3 cm in 2 s is what a
      // standing leg's command may move by.)
      check(say(text("no leg is stepped by the hand-back (%.3f cm)", step)),
            step <= 1.5 * options.frame_seconds + 0.02);
      // Starting again from nothing: a degree or more wherever the
      // stance ramp turns the nose up or the +Y side up (the raised pair
      // then meets its stop); the easy way it is a few tenths, and no
      // case to tell the two hand-backs apart by.
      if (slope.deg.x() > 0.0 || slope.deg.y() > 0.0) {
        check(say(text("(starting again from nothing takes the base %.2f deg "
                       "off level)",
                       cold_peak)),
              cold_peak >= 1.0);
      }
      // The stance ramp did its part: the baselines are the stance's again.
      const Sample &last = result.trace.back();
      double off_stance = 0.0;
      for (int leg = 0; leg < count(kit.robot.legs); ++leg) {
        off_stance = max(off_stance, abs(last.baseline_z[leg] - kit.robot.legs[leg].stance_z));
      }
      check(say("the stance ramp ends on the stance"), off_stance <= slack(1.0e-6));
      check(say("level and at rest at the end"),
            result.final_tilt_deg <= 0.3 && result.final_status == Status::SETTLED);
    }
  }
}

// Catches: the wanted attitude walked on top of a drive mode's stance change.
// Switching, parked on a slope, into the mode it levels in: the centre pair
// comes down and the robot sits back onto it (the stance's own rock) while
// the levelling that began with the switch is turning the base the other
// way; the base stalls, and catches up faster than the tilt policy allows.
// And out of it: the base is given back to the ground while the stance
// changes under it. Either way the stance changes first, or the walk waits.
TEST_CASE("Level.DryRun.ModeSwitchOnASlope") {

  for (const ParkedSlope &slope : kParkedSlopes) {
    const Ground course = plane(slope.deg.x(), slope.deg.y());
    for (int rate = 0; rate < 3; ++rate) {
      const auto say = [&](const std::string &which, const std::string &what) {
        return text("%s, %s, %s: %s", which, slope.name, kFrameNames[rate], what);
      };
      {
        // Into the mode it levels in, 3 s in: the centre pair down in
        // the first second, the front pair up in the next.
        const Kit kit = two_stances(/*on_centres=*/false);
        Options options = make_options(kit, rate);
        options.speed_cm_s = 0.0;
        options.max_seconds = 14.0;
        options.keep_trace = true;
        options.events.push_back(make_event(0.0, Event::MODE_RELEASE, 3.0));
        options.events.push_back(make_event(3.0, Event::STANCE_CHANGING, 2.0));
        for (int side = 0; side < 2; ++side) {
          options.events.push_back(
              make_event(3.0, Event::STANCE_RAMP, 1.0, kCentreDownCm, 2 + side));
          options.events.push_back(make_event(4.0, Event::STANCE_RAMP, 1.0, kFrontUpCm, side));
        }
        Options off_options = options;
        off_options.enabled_at_start = false;
        const Result off = sim::run(kit.robot, course, off_options);
        const Result result = sim::run(kit.robot, course, options);
        report(kit, "switch into the levelled mode", rate, result);
        expect_sound(kit, rate, result);
        const Swing swing = swing_between(result, 3.0, 14.0, options.frame_seconds);
        const Swing off_swing = swing_between(off, 3.0, 14.0, options.frame_seconds);
        const double started = first_time_in(result, State::ACTIVE, 0.0);
        note(text("into the levelled mode | %s | %s | base turned at %.2f deg/s "
                  "at most over 0.3 s (the stance change alone, switched off: "
                  "%.2f); levelling began %.2f s in; ends %.2f deg off level",
                  slope.name, kFrameNames[rate], swing.rate_deg_per_sec, off_swing.rate_deg_per_sec,
                  started, result.final_tilt_deg));
        check(say("in", "(the stance change rocks the base by itself)"),
              off_swing.rate_deg_per_sec >= 0.5 && off_swing.rate_deg_per_sec <= 2.5);
        check(say("in", text("the base is turned within the tilt policy (%.2f deg/s)",
                             swing.rate_deg_per_sec)),
              swing.rate_deg_per_sec <= 3.5);
        check(say("in", "levelling begins once the stance has arrived, and no later"),
              started >= 5.0 - 1.0e-6 && started <= 5.0 + 2.0 * options.frame_seconds);
        check(say("in", "level and at rest at the end"),
              result.final_tilt_deg <= 0.3 && result.final_status == Status::SETTLED);
        // Not left on the edge of the loop's deadband by what the walk
        // wound into the integral (0.10 to 0.15 deg at 16 fps).
        check(say("in", text("the rest is on level, not on the deadband's edge "
                             "(%.3f deg)",
                             result.final_tilt_deg)),
              result.final_tilt_deg <= 0.08);
        check_equal(say("in", "on centre and rear"),
                    count(result.trace) > 0 ? result.trace.back().touching : 0, 4);
      }
      {
        // Out of it, 8 s in and level: the front pair down in the first
        // second, the centre pair up in the next.
        const Kit kit = two_stances(/*on_centres=*/true);
        Options options = make_options(kit, rate);
        options.speed_cm_s = 0.0;
        options.max_seconds = 18.0;
        options.keep_trace = true;
        options.events.push_back(make_event(8.0, Event::MODE_RELEASE, 100.0));
        options.events.push_back(make_event(8.0, Event::STANCE_CHANGING, 2.0));
        for (int side = 0; side < 2; ++side) {
          options.events.push_back(make_event(8.0, Event::STANCE_RAMP, 1.0, -kFrontUpCm, side));
          options.events.push_back(
              make_event(9.0, Event::STANCE_RAMP, 1.0, -kCentreDownCm, 2 + side));
        }
        Options off_options = options;
        off_options.enabled_at_start = false;
        const Result off = sim::run(kit.robot, course, off_options);
        const Result result = sim::run(kit.robot, course, options);
        report(kit, "switch out of the levelled mode", rate, result);
        expect_sound(kit, rate, result);
        const Swing swing = swing_between(result, 8.0, 18.0, options.frame_seconds);
        const Swing off_swing = swing_between(off, 8.0, 18.0, options.frame_seconds);
        const double during = peak_tilt_between(result, kit.tuning, 8.0, 10.0);
        note(text("out of the levelled mode | %s | %s | base turned at %.2f "
                  "deg/s at most over 0.3 s (the stance change alone, switched "
                  "off: %.2f); %.2f deg off level at most while the stance "
                  "changed; given back %.2f s after the switch",
                  slope.name, kFrameNames[rate], swing.rate_deg_per_sec, off_swing.rate_deg_per_sec,
                  during, first_time_in(result, State::SUSPENDED, 8.0) - 8.0));
        check(say("out", "level before the switch"),
              peak_tilt_between(result, kit.tuning, 7.0, 7.9) <= 0.3);
        check(say("out", text("the base is turned within the tilt policy (%.2f deg/s)",
                              swing.rate_deg_per_sec)),
              swing.rate_deg_per_sec <= 3.5);
        check(say("out", text("the base is held level while the stance changes "
                              "(%.2f deg)",
                              during)),
              during <= 0.6);
        check_equal(say("out", "waiting at the end"), static_cast<int>(result.final_state),
                    static_cast<int>(State::SUSPENDED));
        check(say("out", "... every offset exactly zero, on the ground's attitude"),
              result.final_max_offset_cm == 0.0 &&
                  abs(result.final_tilt_deg - off.final_tilt_deg) <= 0.02);
        check_equal(say("out", "on its corners"),
                    count(result.trace) > 0 ? result.trace.back().touching : 0, 4);
      }
    }
  }
}

namespace {
/** The rider's tilt-rate limit the courses are scored against (deg/s, the
 *  base's attitude over 0.3 s). */
constexpr double kRiderRateLimitDegPerSec = 4.0;
/** ... and what a slope's end taken at a robot's full speed, with nothing
 *  slowed for it beforehand, may turn the rider at (deg/s, over 0.3 s). */
constexpr double kSlopeEndRateDegPerSec = 5.5;

/**
 * The six-wheeled robot on its centre and rear legs (raised_fronts) as a
 * robot with a top speed has it: the legs it stands on quick, so that the
 * correction's own rate (tuning.max_correction_rate_deg_per_sec) is what binds
 * them; the raised front pair slow to change height (near the top of its
 * swing a leg's wheel hardly moves with its joint), and three times as far
 * from the middle of the standing legs as they are.
 */
Kit quick_on_four() {
  Kit kit = raised_fronts();
  kit.name = "quick on four";
  for (int index = 0; index < count(kit.robot.legs); ++index) {
    kit.robot.legs[index].max_rate_cm_s = index < 2 ? 10.0 : 60.0;
    kit.robot.legs[index].max_accel_cm_s2 = 600.0;
  }
  return kit;
}

/** How far apart the legs that robot stands on are, fore and aft (cm). */
constexpr double kOnFourSpanCm = 45.0;

/** The rider through a stretch of a course, from a trace. */
struct Passage {
  /** The most the base was off the wanted attitude (deg). */
  double peak_deg = 0.0;
  /** The fastest the base was turned over 0.3 s (deg/s). */
  double rate_deg_per_sec = 0.0;
  /** The least speed scale, and the mean speed (cm/s). */
  double least_scale = 1.0;
  double mean_speed_cm_s = 0.0;
  /** The most reach left and the least (Outputs::reach_left). */
  double least_reach_left = 1.0;
  int frames = 0;
};

/** The frames whose travel is from from_cm to to_cm. */
Passage passage_between(const Result &result, const Tuning &tuning, double from_cm, double to_cm,
                        double tick_seconds) {
  Passage out;
  double speed_sum = 0.0;
  const int window = max(1, round_to_int(0.3 / tick_seconds));
  for (int index = 0; index < count(result.trace); ++index) {
    const Sample &sample = result.trace[index];
    if (sample.travel_cm < from_cm || sample.travel_cm > to_cm) {
      continue;
    }
    out.peak_deg = max(out.peak_deg, inclination(sample.true_attitude_deg -
                                                 cast<double>(tuning.level_reference_deg)));
    if (index >= window) {
      out.rate_deg_per_sec =
          max(out.rate_deg_per_sec,
              length(sample.true_attitude_deg - result.trace[index - window].true_attitude_deg) /
                  (window * tick_seconds));
    }
    out.least_scale = min(out.least_scale, sample.out.speed_scale);
    out.least_reach_left = min(out.least_reach_left, sample.out.reach_left);
    speed_sum += sample.speed_cm_s;
    ++out.frames;
  }
  out.mean_speed_cm_s = out.frames > 0 ? speed_sum / out.frames : 0.0;
  return out;
}

/** A place on a course where the ground turns under the robot. */
struct Seam {
  const char *name;
  /** Where the leading standing wheels meet it (cm of travel), and how
   *  long the turn itself is (cm; 0: a sharp break). */
  double at_cm;
  double length_cm;
  /** The rider is to be kept inside the tilt-rate limit through it. */
  bool within_rate;
};

struct ReachCourse {
  const char *name;
  Ground ground;
  std::vector<Seam> seams;
  double distance_cm;
  /** A stretch of steady slope (cm of travel, from and to; none: 0, 0). */
  Vec2d steady_cm = Vec2d{};
};

std::vector<ReachCourse> reach_courses() {
  std::vector<ReachCourse> out;
  {
    // 6 deg up, 6 deg down: the ground turns 12 deg under the robot at the top.
    ReachCourse &course = out.emplace_back();
    const Vec2d knots[3] = {Vec2d(150.0, 0.0), Vec2d(650.0, rise(500.0, 6.0)), Vec2d(1150.0, 0.0)};
    course.name = "12 deg crest";
    course.ground = profile(knots);
    course.seams = {{"onto the grade", 150.0, 0.0, false},
                    {"the crest", 650.0, 0.0, false},
                    {"off the grade", 1150.0, 0.0, true}};
    course.distance_cm = 1450.0;
  }
  {
    // 6 deg up to a landing.
    ReachCourse &course = out.emplace_back();
    const Vec2d knots[2] = {Vec2d(150.0, 0.0), Vec2d(650.0, rise(500.0, 6.0))};
    course.name = "6 deg break";
    course.ground = profile(knots);
    course.seams = {{"onto the grade", 150.0, 0.0, false}, {"onto the landing", 650.0, 0.0, true}};
    course.distance_cm = 950.0;
  }
  {
    // A cross fall of 6 deg that changes sides within 40 cm.
    ReachCourse &course = out.emplace_back();
    course.name = "warp";
    course.ground = warp(6.0, 400.0, 200.0);
    course.seams = {{"the twist", 400.0, 200.0, true}};
    course.distance_cm = 900.0;
  }
  {
    // 8 deg up to a landing: nose up, the raised wheels' clearance
    // gives this robot 8.26 deg.
    ReachCourse &course = out.emplace_back();
    const Vec2d knots[2] = {Vec2d(150.0, 0.0), Vec2d(750.0, rise(600.0, 8.0))};
    course.name = "8 deg ramp at the end of reach";
    course.ground = profile(knots);
    course.seams = {{"onto the ramp", 150.0, 0.0, false}, {"onto the landing", 750.0, 0.0, true}};
    course.distance_cm = 1050.0;
    course.steady_cm = Vec2d(450.0, 740.0);
  }
  return out;
}
} // namespace

// Catches: a drive-speed cap that does not earn its keep, or that costs what
// it should not. With the cap applied to the drive (the dry run's plant takes
// the law's speed scale), with a body that pitches under its own changes of
// speed. At the robot's full speed: the rider through every seam no worse
// than with the switch off, a slope's end taken within a bound, and a steady
// slope -- at the very end of the legs' reach too -- driven at the speed the
// stick asks: it costs nothing. At twice that speed (no robot's own; kept for
// what it shows) the seams are reported and the same steady slope still costs
// nothing; nothing is promised of a crest there now that the drive is no
// longer slowed all the way up a slope for the slope's end.
TEST_CASE("Level.DryRun.SpeedCapThroughCrestBreakWarpAndRamp") {

  const Kit kit = following_only(quick_on_four());
  const std::vector<ReachCourse> courses = reach_courses();
  const int rates[2] = {0, 2};
  for (const ReachCourse &course : courses) {
    for (const double speed : {60.0, 120.0}) {
      for (const int rate : rates) {
        // Levelled where it stands for five seconds, then driven.
        Options options = make_options(kit, rate);
        options.speed_cm_s = 0.0;
        options.distance_cm = course.distance_cm;
        options.max_seconds = 90.0;
        options.pitch_per_accel_deg = kBodyPitchPerAccel;
        options.keep_trace = true;
        options.events.push_back(make_event(5.0, Event::SET_SPEED, 0.0, speed));
        Options off_options = options;
        off_options.enabled_at_start = false;
        const Result off = sim::run(kit.robot, course.ground, off_options);
        const Result result = sim::run(kit.robot, course.ground, options);
        const std::string trial = text("%s at %.0f cm/s", course.name, speed);
        report(kit, trial, rate, result);
        expect_sound(kit, rate, result);
        const auto say = [&](const std::string &where, const std::string &what) {
          return text("%s, %s, %s: %s", trial, where, kFrameNames[rate], what);
        };
        check(say("the course", "driven to its end"),
              result.travel_cm >= course.distance_cm && off.travel_cm >= course.distance_cm);

        // What it cost: the time from the stick to the end, against the
        // same switched off.
        const double kept =
            result.seconds > 5.0 ? (off.seconds - 5.0) / (result.seconds - 5.0) : 0.0;
        note(text("%s | %s | speed kept %.2f (%.1f s against %.1f switched "
                  "off), least speed scale %.2f, least speed %.1f cm/s",
                  trial, kFrameNames[rate], kept, result.seconds - 5.0, off.seconds - 5.0,
                  result.min_speed_scale, result.min_speed_cm_s));
        check(say("the course",
                  text("never slowed to a stop (%.1f cm/s at least)", result.min_speed_cm_s)),
              result.min_speed_cm_s >= 0.2 * speed * kit.tuning.min_speed_scale);
        const bool own_speed = speed <= 60.0;
        // The raised pair is let down behind the plane where it is slow,
        // never left low: it stays off the ground all the way.
        int most_touching = 0;
        for (const Sample &sample : result.trace) {
          most_touching = max(most_touching, sample.touching);
        }
        check_equal(say("the course", "the raised wheels never touch the ground"), most_touching,
                    4);

        for (const Seam &seam : course.seams) {
          // From just before the leading wheels meet it until the legs
          // have had a second and more to catch it up.
          const double from = seam.at_cm - 20.0;
          const double to = seam.at_cm + seam.length_cm + kOnFourSpanCm + 100.0;
          const Passage on = passage_between(result, kit.tuning, from, to, options.frame_seconds);
          const Passage was = passage_between(off, kit.tuning, from, to, options.frame_seconds);
          note(text("%s | %s | %s | rider %.2f deg at %.1f deg/s; switched off "
                    "%.2f at %.1f; through it at %.1f cm/s (off %.1f), least "
                    "speed scale %.2f",
                    trial, seam.name, kFrameNames[rate], on.peak_deg, on.rate_deg_per_sec,
                    was.peak_deg, was.rate_deg_per_sec, on.mean_speed_cm_s, was.mean_speed_cm_s,
                    on.least_scale));
          if (!own_speed) {
            continue;
          }
          check(say(seam.name, text("the rider no further off than switched "
                                    "off (%.2f against %.2f deg)",
                                    on.peak_deg, was.peak_deg)),
                on.peak_deg <= was.peak_deg + 0.1);
          check(say(seam.name, text("the rider turned no faster than switched "
                                    "off (%.1f against %.1f deg/s)",
                                    on.rate_deg_per_sec, was.rate_deg_per_sec)),
                on.rate_deg_per_sec <= was.rate_deg_per_sec + 0.1);
          if (seam.within_rate) {
            // A slope's end at full speed, nothing slowed for it beforehand: met as any turn of the
            // ground.
            check(say(seam.name, text("the rider turned gently through a "
                                      "slope's end (%.1f deg/s)",
                                      on.rate_deg_per_sec)),
                  on.rate_deg_per_sec <= kSlopeEndRateDegPerSec);
          }
        }

        if (course.steady_cm.y() > course.steady_cm.x()) {
          // A steady slope at the end of reach: the rider level, and
          // the drive not held on the cap's floor for standing at a limit.
          const Passage steady = passage_between(result, kit.tuning, course.steady_cm.x(),
                                                 course.steady_cm.y(), options.frame_seconds);
          note(text("%s | the steady slope | %s | rider %.2f deg, reach left "
                    "%.2f, speed scale %.2f at least, %.1f cm/s",
                    trial, kFrameNames[rate], steady.peak_deg, steady.least_reach_left,
                    steady.least_scale, steady.mean_speed_cm_s));
          check(say("the steady slope", "at the end of the legs' reach"),
                steady.least_reach_left <= 0.1);
          check(say("the steady slope", text("the rider level (%.2f deg)", steady.peak_deg)),
                steady.peak_deg <= 0.5);
          // Driven at the speed the stick asks: a steady slope costs
          // nothing, with the reach used up or not.
          check(say("the steady slope",
                    text("driven at the speed the stick asks (%.1f cm/s)", steady.mean_speed_cm_s)),
                steady.mean_speed_cm_s >= 0.98 * speed);
          check(say("the steady slope",
                    text("nothing asked of the drive (%.2f)", steady.least_scale)),
                steady.least_scale >= 0.99);
        }
      }
    }
  }

  // Standing on a slope near the end of reach, the switch thrown: nothing
  // is turning under the robot, and the drive is not slowed.
  for (const int rate : rates) {
    Options options = make_options(kit, rate);
    options.speed_cm_s = 0.0;
    options.enabled_at_start = false;
    options.max_seconds = 10.0;
    options.events.push_back(make_event(1.0, Event::ENABLE));
    const Result result = sim::run(kit.robot, plane(7.0, 0.0), options);
    report(kit, "switched on standing on 7 deg", rate, result);
    expect_sound(kit, rate, result);
    check(label(kit, rate, "switched on standing on 7 deg: level"), result.final_tilt_deg <= 0.3);
    check(label(kit, rate, "... near the end of reach"), result.min_reach_left <= 0.2);
    check(label(kit, rate,
                text("... and the drive never slowed for it (%.2f)", result.min_speed_scale)),
          result.min_speed_scale >= 0.99);
  }
}

// Catches: a ride-height allowance that buys no reach (the wanted tilt planned
// without it, or the shift never asked for), one that is taken in a step, one
// that is kept once the slope no longer needs it, and one that sets the wheels
// it was meant to keep clear on the ground.
TEST_CASE("Level.DryRun.RideHeightBuysReachPastTheRaisedWheels") {

  // As RaisedWheelsClearanceIsSaid: nose up, the raised front pair may be
  // asked 9.8 cm, 67.5 cm ahead of the middle of the four that stand: 8.26
  // deg. Every cm the chassis is raised is a cm more for that pair: with
  // 3 cm allowed, 12.8 cm, 10.74 deg. On 10 deg the plane asks the pair
  // 11.9 cm, so 2.1 cm of the allowance is used.
  const double needed_cm = 67.5 * tan(deg_to_rad(10.0)) - 9.8;
  // The most the base may be off level while the ramp's foot passes under it (deg): it was 0.77 to
  // 0.81 on the build this bound was set on (the look-ahead's take paid by the ride height, a
  // little by the correction).
  const double foot_peak_deg = 1.0;
  for (const int rate : {0, 2}) {
    Kit kit = quick_on_four();
    kit.tuning.ride_height_up_cm = 3.0;
    {
      // Parked on 10 deg, the switch thrown.
      Options options = make_options(kit, rate);
      options.speed_cm_s = 0.0;
      options.enabled_at_start = false;
      options.max_seconds = 16.0;
      options.keep_trace = true;
      options.events.push_back(make_event(1.0, Event::ENABLE));
      Options none_options = options;
      none_options.tuning.ride_height_up_cm = 0.0;
      const Result none = sim::run(kit.robot, plane(10.0, 0.0), none_options);
      const Result result = sim::run(kit.robot, plane(10.0, 0.0), options);
      report(kit, "10 deg nose up, 3 cm of ride height allowed", rate, result);
      expect_sound(kit, rate, result);
      if (!check(label(kit, rate, "a trace"), count(result.trace) > 1)) {
        continue;
      }
      double most_ride_step = 0.0;
      int most_touching = 0;
      for (int index = 1; index < count(result.trace); ++index) {
        most_ride_step = max(most_ride_step, abs(result.trace[index].out.ride_cm -
                                                 result.trace[index - 1].out.ride_cm));
        most_touching = max(most_touching, result.trace[index].touching);
      }
      const Sample &last = result.trace.back();
      note(text("%s | 10 deg nose up, parked | %s | with no allowance %.2f deg "
                "off level; with 3 cm %.2f, the chassis raised %.2f cm (%.2f "
                "needed), %.3f cm a frame at most, status %d, level.reach %.2f",
                kit.name, kFrameNames[rate], none.final_tilt_deg, result.final_tilt_deg,
                last.out.ride_cm, needed_cm, most_ride_step, static_cast<int>(last.out.status),
                last.out.reach_left));
      check(label(kit, rate,
                  text("(with no allowance the base is left %.2f deg off)", none.final_tilt_deg)),
            none.final_tilt_deg >= 1.4);
      check(label(kit, rate, text("with 3 cm allowed: level (%.2f deg)", result.final_tilt_deg)),
            result.final_tilt_deg <= 0.3);
      check_equal(label(kit, rate,
                        "... the chassis raised by what the raised wheels "
                        "needed, and no more"),
                  last.out.ride_cm, needed_cm, 0.25);
      check(label(kit, rate, "... at the ride height's rate, never in a step"),
            most_ride_step <=
                kit.tuning.ride_height_rate_cm_per_sec * options.frame_seconds + 1.0e-6);
      check(label(kit, rate, "... inside reach: nothing to say, and at rest"),
            last.out.status == Status::SETTLED);
      // (11.9 of the 12.8 cm the raised wheels may now be asked.)
      check_equal(label(kit, rate, "... level.reach reads the ride height still free"),
                  last.out.reach_left, 1.0 - (needed_cm + 9.8) / 12.8, 0.02);
      check_equal(label(kit, rate, "... the raised wheels off the ground all the way"),
                  most_touching, 4);
      // The legs that stand were all let out by it: the base is higher.
      check(label(kit, rate, "... the standing legs let out by it"),
            (last.command_z[2] + last.command_z[4]) * 0.5 - (-30.0) <= -needed_cm + 0.3);
    }
    {
      // Driven up a 10 deg ramp at a walk and onto its landing: level on
      // the ramp, and the ride height given back on the flat.
      const Vec2d knots[2] = {Vec2d(150.0, 0.0), Vec2d(650.0, rise(500.0, 10.0))};
      const Ground course = profile(knots);
      Options options = make_options(kit, rate);
      options.speed_cm_s = 30.0;
      options.distance_cm = 1000.0;
      options.max_seconds = 90.0;
      options.keep_trace = true;
      const Result result = sim::run(kit.robot, course, options);
      report(kit, "a 10 deg ramp, 3 cm of ride height allowed", rate, result);
      expect_sound(kit, rate, result);
      const Passage on_ramp =
          passage_between(result, kit.tuning, 400.0, 640.0, options.frame_seconds);
      double most_ride = 0.0;
      double most_ride_on_ramp = 0.0;
      double most_ride_past_foot = 0.0;
      int most_touching = 0;
      for (const Sample &sample : result.trace) {
        most_ride = max(most_ride, sample.out.ride_cm);
        most_ride_on_ramp = sample.travel_cm >= 400.0 && sample.travel_cm <= 640.0
                                ? max(most_ride_on_ramp, sample.out.ride_cm)
                                : most_ride_on_ramp;
        // (From where the whole robot is on the ramp: the foot at 150, the standing wheels' span
        // and the raised pair's lever beyond them, 135 in all.)
        most_ride_past_foot = sample.travel_cm >= 300.0 && sample.travel_cm <= 640.0
                                  ? max(most_ride_past_foot, sample.out.ride_cm)
                                  : most_ride_past_foot;
        most_touching = max(most_touching, sample.touching);
      }
      // Over the foot itself: how far off level the base was while the look-ahead had its say.
      const Passage over_foot =
          passage_between(result, kit.tuning, 150.0, 300.0, options.frame_seconds);
      note(text("%s | a 10 deg ramp at 30 cm/s | %s | over its foot: %.2f deg "
                "off at most, raised %.2f cm at most; from 150 cm past it "
                "raised %.2f cm at most (%.2f needed)",
                kit.name, kFrameNames[rate], over_foot.peak_deg, most_ride, most_ride_past_foot,
                needed_cm));
      note(text("%s | a 10 deg ramp at 30 cm/s | %s | on the ramp %.2f deg off "
                "at most, the chassis raised %.2f cm at most there (%.2f over "
                "its foot); at the end %.2f deg off, raised %.2f cm",
                kit.name, kFrameNames[rate], on_ramp.peak_deg, most_ride_on_ramp, most_ride,
                result.final_tilt_deg,
                count(result.trace) > 0 ? result.trace.back().out.ride_cm : 0.0));
      check(label(kit, rate, text("the ramp: level on it (%.2f deg)", on_ramp.peak_deg)),
            on_ramp.peak_deg <= 0.5);
      // (Over the ramp's foot the ground ahead of the standing wheels is
      // steeper than the ground under them, and the raised wheels need
      // more for as long as that lasts: all the allowance, and no more.)
      check_equal(label(kit, rate, "the ramp: the chassis raised by what it needed"),
                  most_ride_on_ramp, needed_cm, 0.4);
      // (What the look-ahead takes over the foot is given back once the foot is under the robot,
      // not a metre on: from 150 cm past it the chassis is raised by what the ramp needs. And it
      // costs the rider no more than foot_peak_deg while it lasts: where the ride height cannot buy
      // what it takes, the correction pays.)
      check_equal(label(kit, rate,
                        text("the ramp's foot: what it took is given back once the "
                             "foot is under the robot (%.2f cm from 150 cm past it)",
                             most_ride_past_foot)),
                  most_ride_past_foot, needed_cm, 0.4);
      check(label(kit, rate,
                  text("the ramp's foot: the base no more than %.1f deg off "
                       "while it passes (%.2f)",
                       foot_peak_deg, over_foot.peak_deg)),
            over_foot.peak_deg <= foot_peak_deg);
      check(label(kit, rate, "the landing: level"), result.steady_residual_deg <= 0.3);
      check(label(kit, rate, "the landing: the ride height given back"),
            count(result.trace) > 0 && abs(result.trace.back().out.ride_cm) <= 0.02);
      check_equal(label(kit, rate, "the raised wheels off the ground all the way"), most_touching,
                  4);
    }
  }
}

namespace {
/** How far the seat's tilt runs behind its command in the seat cases (s):
 *  a quick servo, and one three times as slow. */
const double kSeatLags[2] = {0.03, 0.1};

/** The rider between two times, from a trace: their pitch's peak-to-peak
 *  (deg), their attitude's largest rate over 0.3 s (deg/s), the most they
 *  were off what they asked for (deg), and how far the seat's tilt moved
 *  (deg, peak-to-peak). */
struct RiderSwing {
  double range_deg = 0.0;
  double rate_deg_per_sec = 0.0;
  double peak_off_deg = 0.0;
  double seat_range_deg = 0.0;
  int frames = 0;
};

RiderSwing rider_between(const Result &result, double from_seconds, double to_seconds,
                         double tick_seconds) {
  RiderSwing out;
  double low = 0.0;
  double high = 0.0;
  double seat_low = 0.0;
  double seat_high = 0.0;
  const int window = max(1, round_to_int(0.3 / tick_seconds));
  for (int index = 0; index < count(result.trace); ++index) {
    const Sample &sample = result.trace[index];
    if (sample.seconds < from_seconds || sample.seconds > to_seconds) {
      continue;
    }
    low = out.frames > 0 ? min(low, sample.rider_deg.x()) : sample.rider_deg.x();
    high = out.frames > 0 ? max(high, sample.rider_deg.x()) : sample.rider_deg.x();
    seat_low = out.frames > 0 ? min(seat_low, sample.seat_deg) : sample.seat_deg;
    seat_high = out.frames > 0 ? max(seat_high, sample.seat_deg) : sample.seat_deg;
    out.peak_off_deg =
        max(out.peak_off_deg, inclination(sample.rider_deg - sample.rider_reference_deg));
    if (index >= window) {
      out.rate_deg_per_sec = max(out.rate_deg_per_sec,
                                 length(sample.rider_deg - result.trace[index - window].rider_deg) /
                                     (window * tick_seconds));
    }
    ++out.frames;
  }
  out.range_deg = high - low;
  out.seat_range_deg = seat_high - seat_low;
  return out;
}

/** The rider through a stretch of a course (cm of travel), as rider_between. */
RiderSwing rider_over(const Result &result, double from_cm, double to_cm, double tick_seconds) {
  double from = -1.0;
  double to = -1.0;
  for (const Sample &sample : result.trace) {
    if (sample.travel_cm >= from_cm && sample.travel_cm <= to_cm) {
      from = from < 0.0 ? sample.seconds : from;
      to = sample.seconds;
    }
  }
  return from < 0.0 ? RiderSwing() : rider_between(result, from, to, tick_seconds);
}

/** The same run with the seat's trim switched off in the tuning: the
 *  rider then rides the base, and a preference is the base's to hold. */
Options without_seat(const Options &options) {
  Options out = options;
  out.tuning.seat_covers_transients = false;
  return out;
}
} // namespace

// Catches: a seat that answers what the BODY does. A base being braked, or
// knocked, pitches for a few tenths of a second and comes back by itself; a
// seat sent against that pitch arrives, a command interval and its own lag
// later, as the base is already on its way back, and the rider is swung the
// other way on top (the trap the legs fell into). The seat must leave both
// alone: the rider's swing with the seat no larger than the base's own. (A
// knock on a robot at cruising speed cannot be told from ground, by the seat
// any more than by the legs: there it is held to a twentieth more swing.)
// The same with the seat sent ahead by the ground's last turn
// (SeatCoverTuning::ground_ahead), which is what that costs.
TEST_CASE("Level.DryRun.SeatLeavesAStopAndAKnockToPass") {

  for (const Kit &kit : {six_wheel(), quick_on_four()}) {
    if (!check(text("%s: (the robot has a seat)", kit.name), kit.robot.seat)) {
      continue;
    }
    for (const double seat_lag : kSeatLags) {
      for (const int rate : {0, 2}) {
        const auto say = [&](const std::string &trial, const std::string &what) {
          return text("%s, seat lag %.2f s, %s, %s: %s", kit.name, seat_lag, kFrameNames[rate],
                      trial, what);
        };
        // The hard stop of StopFromSpeed, on the flat and on a grade.
        for (const double grade_deg : {0.0, kit.grade_deg}) {
          Options options = make_options(kit, rate);
          options.speed_cm_s = 60.0;
          options.drive_lag_seconds = 0.1;
          options.pitch_per_accel_deg = kBodyPitchPerAccel;
          options.seat_lag_seconds = seat_lag;
          options.max_seconds = 9.0;
          options.keep_trace = true;
          options.events.push_back(make_event(5.0, Event::SET_SPEED, 0.0, 0.0));
          Options off_options = options;
          off_options.enabled_at_start = false;
          const Result result = sim::run(kit.robot, plane(grade_deg, 0.0), options);
          const RiderSwing with = rider_between(result, 5.0, 8.0, options.frame_seconds);
          const RiderSwing without =
              rider_between(sim::run(kit.robot, plane(grade_deg, 0.0), without_seat(options)), 5.0,
                            8.0, options.frame_seconds);
          const RiderSwing off =
              rider_between(sim::run(kit.robot, plane(grade_deg, 0.0), off_options), 5.0, 8.0,
                            options.frame_seconds);
          const std::string trial = text("stop from 60 cm/s on %.0f deg", grade_deg);
          note(text("%s | seat lag %.2f s | %s | %s | rider swing %.2f deg at "
                    "%.1f deg/s, the seat moving %.2f deg; with no seat trim "
                    "%.2f at %.1f; switched off %.2f at %.1f",
                    kit.name, seat_lag, trial, kFrameNames[rate], with.range_deg,
                    with.rate_deg_per_sec, with.seat_range_deg, without.range_deg,
                    without.rate_deg_per_sec, off.range_deg, off.rate_deg_per_sec));
          expect_sound(kit, rate, result);
          check(say(trial, "(the stop knocks the rider over a degree)"), without.range_deg >= 1.0);
          check(say(trial, text("the rider swung no further for the seat (%.2f "
                                "against %.2f deg)",
                                with.range_deg, without.range_deg)),
                with.range_deg <= without.range_deg + 0.05);
          check(say(trial, text("... nor faster (%.1f against %.1f deg/s)", with.rate_deg_per_sec,
                                without.rate_deg_per_sec)),
                with.rate_deg_per_sec <= without.rate_deg_per_sec + 0.3);
          check(say(trial, text("the seat is not sent after the stop's pitch (%.2f deg)",
                                with.seat_range_deg)),
                with.seat_range_deg <= 0.15);
          check(say(trial, "the rider level after it"), result.steady_rider_residual_deg <= 0.3);

          // Sent ahead by the ground's last turn: a stop is still left
          // alone (the gate gives the reading up while the base brakes).
          Options ahead_options = options;
          ahead_options.seat_cover.ground_ahead = 1.0;
          const RiderSwing ahead =
              rider_between(sim::run(kit.robot, plane(grade_deg, 0.0), ahead_options), 5.0, 8.0,
                            options.frame_seconds);
          note(text("%s | seat lag %.2f s | %s, the seat sent ahead | %s | rider "
                    "swing %.2f deg at %.1f deg/s, the seat moving %.2f deg",
                    kit.name, seat_lag, trial, kFrameNames[rate], ahead.range_deg,
                    ahead.rate_deg_per_sec, ahead.seat_range_deg));
          check(say(trial, text("sent ahead: the rider swung no further (%.2f "
                                "against %.2f deg)",
                                ahead.range_deg, without.range_deg)),
                ahead.range_deg <= without.range_deg + 0.05);
        }
        // The knock of KnockStandingAndOnTheMove: standing, crawling,
        // cruising.
        for (const double speed : {0.0, 10.0, 40.0}) {
          Options options = make_options(kit, rate);
          options.speed_cm_s = speed;
          options.seat_lag_seconds = seat_lag;
          options.max_seconds = 8.0;
          options.keep_trace = true;
          DryEvent kick = make_event(3.0, Event::ATTITUDE_KICK, 0.15);
          kick.plane_deg = Vec2d(-1.5, 0.0);
          options.events.push_back(kick);
          const Result result = sim::run(kit.robot, plane(0.0, 0.0), options);
          const RiderSwing with = rider_between(result, 3.0, 6.0, options.frame_seconds);
          const RiderSwing without =
              rider_between(sim::run(kit.robot, plane(0.0, 0.0), without_seat(options)), 3.0, 6.0,
                            options.frame_seconds);
          const std::string trial = text("a 1.5 deg knock at %.0f cm/s", speed);
          note(text("%s | seat lag %.2f s | %s | %s | rider swing %.2f deg at %.1f "
                    "deg/s, the seat moving %.2f deg; with no seat trim %.2f at %.1f",
                    kit.name, seat_lag, trial, kFrameNames[rate], with.range_deg,
                    with.rate_deg_per_sec, with.seat_range_deg, without.range_deg,
                    without.rate_deg_per_sec));
          expect_sound(kit, rate, result);
          check(say(trial, text("... nor faster (%.1f against %.1f deg/s)", with.rate_deg_per_sec,
                                without.rate_deg_per_sec)),
                with.rate_deg_per_sec <= without.rate_deg_per_sec + 0.3);
          Options ahead_options = options;
          ahead_options.seat_cover.ground_ahead = 1.0;
          const RiderSwing ahead = rider_between(
              sim::run(kit.robot, plane(0.0, 0.0), ahead_options), 3.0, 6.0, options.frame_seconds);
          note(text("%s | seat lag %.2f s | %s, the seat sent ahead | %s | rider "
                    "swing %.2f deg at %.1f deg/s, the seat moving %.2f deg",
                    kit.name, seat_lag, trial, kFrameNames[rate], ahead.range_deg,
                    ahead.rate_deg_per_sec, ahead.seat_range_deg));
          if (speed < 20.0) {
            check(say(trial, text("the rider swung no further for the seat "
                                  "(%.2f against %.2f deg)",
                                  with.range_deg, without.range_deg)),
                  with.range_deg <= without.range_deg + 0.05);
            check(say(trial,
                      text("the seat is not sent after the knock (%.2f deg)", with.seat_range_deg)),
                  with.seat_range_deg <= 0.15);
          } else {
            check(say(trial, text("the rider swung hardly further for the seat "
                                  "(%.2f against %.2f deg)",
                                  with.range_deg, without.range_deg)),
                  with.range_deg <= 1.05 * without.range_deg);
          }
          if (speed > 0.0) {
            // What being sent ahead costs: a knock on the move reads
            // as the ground turning, and the seat goes after it.
            check(say(trial, text("sent ahead: the rider swung at most an "
                                  "eighth further (%.2f against %.2f deg)",
                                  ahead.range_deg, without.range_deg)),
                  ahead.range_deg <= 1.125 * without.range_deg);
          } else {
            check(say(trial, text("sent ahead: a knock standing is still left "
                                  "alone (%.2f against %.2f deg)",
                                  ahead.range_deg, without.range_deg)),
                  ahead.range_deg <= without.range_deg + 0.05);
          }
        }
      }
    }
  }
}

// Catches: a seat that levels the rider at its own rate when the switch is
// thrown (every deliberate change of the rider's attitude is the tilt
// policy's: 3 deg/s, not the seat's 10), a seat that moves at all for a walk
// of the wanted attitude (the legs are told to follow it; the seat has no part
// in it), a seat left tilted after the switch is thrown back, and a seat sent
// after the sensor's noise on a robot that stands (the reading of a standing
// robot is let move no faster than ground can).
TEST_CASE("Level.DryRun.SeatLeavesTheSwitchToTheTiltPolicy") {

  const Kit kit = six_wheel();
  for (const Vec2d &preferred : {Vec2d{}, Vec2d(3.0, -2.0), Vec2d(-3.0, 2.0)}) {
    for (const int rate : {0, 2}) {
      // Parked nose up on the grade; switched on, and off again.
      Options options = make_options(kit, rate);
      options.speed_cm_s = 0.0;
      options.enabled_at_start = false;
      options.preference_deg = preferred;
      options.max_seconds = 26.0;
      options.keep_trace = true;
      options.events.push_back(make_event(1.0, Event::ENABLE));
      options.events.push_back(make_event(14.0, Event::DISABLE));
      const Result result = sim::run(kit.robot, plane(kit.grade_deg, 0.0), options);
      const std::string trial = text("parked on %.0f deg, prefers (%.0f, %.0f)", kit.grade_deg,
                                     preferred.x(), preferred.y());
      report(kit, trial, rate, result);
      expect_sound(kit, rate, result);
      const auto say = [&](const std::string &what) {
        return text("%s, %s, %s: %s", kit.name, trial, kFrameNames[rate], what);
      };
      const Sample *levelled = sample_at(result, 13.9);
      if (!check(say("a trace"), levelled != nullptr)) {
        continue;
      }
      const RiderSwing on = rider_between(result, 1.0, 13.9, options.frame_seconds);
      const RiderSwing back = rider_between(result, 14.0, 26.0, options.frame_seconds);
      note(text("%s | %s | %s | switched on: rider turned at %.2f deg/s at "
                "most, ends (%.2f, %.2f) with the base at (%.2f, %.2f) and the "
                "seat at %.2f; switched off: %.2f deg/s, the seat left at %.4f",
                kit.name, trial, kFrameNames[rate], on.rate_deg_per_sec, levelled->rider_deg.x(),
                levelled->rider_deg.y(), levelled->true_attitude_deg.x(),
                levelled->true_attitude_deg.y(), levelled->seat_deg, back.rate_deg_per_sec,
                result.trace.back().seat_deg));
      check(say("switched on: the rider turned within the tilt policy"),
            on.rate_deg_per_sec <= 3.5);
      check(say("... to what they asked for"), inclination(levelled->rider_deg - preferred) <= 0.3);
      // The pitch they prefer is the seat's; the base is level in pitch
      // and holds the roll.
      check_equal(say("... the base's pitch level"), levelled->true_attitude_deg.x(), 0.0, 0.3);
      check_equal(say("... the base's roll the preferred one"), levelled->true_attitude_deg.y(),
                  preferred.y(), 0.3);
      check_equal(say("... the seat holding the preferred pitch"), levelled->seat_deg,
                  preferred.x(), 0.2);
      if ((preferred == Vec2d{})) {
        // With no preference the seat has no part in a switch at all.
        check(say("... and the seat hardly moved on the way"),
              on.seat_range_deg <= 0.1 && back.seat_range_deg <= 0.1);
      }
      check(say("switched off: the rider turned within the tilt policy"),
            back.rate_deg_per_sec <= 3.5);
      check_equal(say("... off"), static_cast<int>(result.final_state),
                  static_cast<int>(State::OFF));
      check(say("... every offset exactly zero"), result.final_max_offset_cm == 0.0);
      check(say("... the seat's trim exactly zero"), result.trace.back().out.seat_trim_deg == 0.0);
      check(say("... and the seat back where the rider has it"),
            abs(result.trace.back().seat_deg) <= 1.0e-3);
    }
  }

  // A noisy, biased sensor on a grade: the seat is not sent after the noise.
  for (const int rate : {0, 2}) {
    Options options = make_options(kit, rate);
    options.noise_deg = 0.2;
    options.bias_deg = Vec2d(0.5, -0.5);
    options.speed_cm_s = 0.0;
    options.max_seconds = 12.0;
    options.keep_trace = true;
    const Result result = sim::run(kit.robot, plane(kit.grade_deg, 0.0), options);
    const RiderSwing late = rider_between(result, 8.0, 12.0, options.frame_seconds);
    note(text("%s | parked on a grade, 0.2 deg of noise | %s | the seat moving "
              "%.3f deg over the last 4 s",
              kit.name, kFrameNames[rate], late.seat_range_deg));
    expect_sound(kit, rate, result);
    check(label(kit, rate,
                text("noise: the seat does not chatter with the sensor (%.3f deg)",
                     late.seat_range_deg)),
          late.seat_range_deg <= 0.05);
  }

  // The same sensor on the move, on flat ground: there the reading passes for
  // ground (the ground could be turning that fast), the legs are sent after
  // it, and so is the seat. What that does to the rider, with the seat as it
  // is and with it sent ahead by the ground's last turn (which takes the
  // noise twice over): reported, and held to bounds.
  for (const int rate : {0, 2}) {
    Options options = make_options(kit, rate);
    options.noise_deg = 0.2;
    options.max_seconds = 12.0;
    options.keep_trace = true;
    Options ahead_options = options;
    ahead_options.seat_cover.ground_ahead = 1.0;
    const Result result = sim::run(kit.robot, plane(0.0, 0.0), options);
    const RiderSwing with = rider_between(result, 6.0, 12.0, options.frame_seconds);
    const RiderSwing without =
        rider_between(sim::run(kit.robot, plane(0.0, 0.0), without_seat(options)), 6.0, 12.0,
                      options.frame_seconds);
    const RiderSwing ahead = rider_between(sim::run(kit.robot, plane(0.0, 0.0), ahead_options), 6.0,
                                           12.0, options.frame_seconds);
    note(text("%s | flat at 40 cm/s, 0.2 deg of noise | %s | rider within %.2f "
              "deg at %.2f deg/s, the seat moving %.2f deg; with no seat trim "
              "%.2f at %.2f; the seat sent ahead %.2f at %.2f, moving %.2f",
              kit.name, kFrameNames[rate], with.range_deg, with.rate_deg_per_sec,
              with.seat_range_deg, without.range_deg, without.rate_deg_per_sec, ahead.range_deg,
              ahead.rate_deg_per_sec, ahead.seat_range_deg));
    expect_sound(kit, rate, result);
    check(label(kit, rate,
                text("noise on the move: the rider no worse off for the seat "
                     "(%.2f against %.2f deg)",
                     with.range_deg, without.range_deg)),
          with.range_deg <= without.range_deg + 0.1);
    check(label(kit, rate,
                text("noise on the move: the seat sent ahead moves more for it "
                     "(%.2f against %.2f deg)",
                     ahead.seat_range_deg, with.seat_range_deg)),
          ahead.seat_range_deg >= with.seat_range_deg);
  }
}

// Catches: the rider's fore/aft preference spent out of the legs' reach (the
// base tilted to it) on a robot whose seat could hold it; the lateral one put
// in the seat, which has no such axis; a change of the preference that steps
// the rider or moves them faster than the tilt policy; and, on a robot with
// no seat, the pitch preference lost.
TEST_CASE("Level.DryRun.SeatHoldsTheForeAftPreference") {

  const Kit kit = six_wheel();
  // Leaning forward on an up-grade is what costs the legs most when the
  // base holds it: the grade and the preference add up.
  const Vec2d first(-3.0, 2.0);
  const Vec2d second(2.0, -1.0);
  for (const int rate : {0, 2}) {
    Options options = make_options(kit, rate);
    options.speed_cm_s = 0.0;
    options.preference_deg = first;
    options.max_seconds = 24.0;
    options.keep_trace = true;
    DryEvent change = make_event(12.0, Event::SET_PREFERENCE);
    change.plane_deg = second;
    options.events.push_back(change);
    Options plain_options = options;
    plain_options.preference_deg = Vec2d(0.0, first.y());
    plain_options.events.clear();
    plain_options.max_seconds = 11.5;
    Options base_options = without_seat(options);
    base_options.events.clear();
    base_options.max_seconds = 11.5;
    const Ground course = plane(kit.grade_deg, 0.0);
    const Result result = sim::run(kit.robot, course, options);
    const Result plain = sim::run(kit.robot, course, plain_options);
    const Result in_base = sim::run(kit.robot, course, base_options);
    report(kit, "a preference held in the seat, then changed", rate, result);
    expect_sound(kit, rate, result);
    const Sample *before = sample_at(result, 11.5);
    const Sample *after = count(result.trace) > 0 ? &result.trace.back() : nullptr;
    const Sample *plain_end = count(plain.trace) > 0 ? &plain.trace.back() : nullptr;
    const Sample *base_end = count(in_base.trace) > 0 ? &in_base.trace.back() : nullptr;
    if (!check(label(kit, rate, "traces"), before && after && plain_end && base_end)) {
      continue;
    }
    const RiderSwing changing = rider_between(result, 12.0, 24.0, options.frame_seconds);
    note(text("%s | prefers (%.0f, %.0f) on a %.0f deg grade | %s | rider "
              "(%.2f, %.2f), base (%.2f, %.2f), seat %.2f, reach left %.2f "
              "(%.2f with no fore/aft preference, %.2f with the base holding "
              "it); changed to (%.0f, %.0f): rider (%.2f, %.2f) at %.2f deg/s "
              "at most, base (%.2f, %.2f), seat %.2f",
              kit.name, first.x(), first.y(), kit.grade_deg, kFrameNames[rate],
              before->rider_deg.x(), before->rider_deg.y(), before->true_attitude_deg.x(),
              before->true_attitude_deg.y(), before->seat_deg, before->out.reach_left,
              plain_end->out.reach_left, base_end->out.reach_left, second.x(), second.y(),
              after->rider_deg.x(), after->rider_deg.y(), changing.rate_deg_per_sec,
              after->true_attitude_deg.x(), after->true_attitude_deg.y(), after->seat_deg));
    check(label(kit, rate, "the rider at what they asked for"),
          inclination(before->rider_deg - first) <= 0.3);
    check_equal(label(kit, rate, "the base level fore and aft"), before->true_attitude_deg.x(), 0.0,
                0.3);
    check_equal(label(kit, rate, "the base holding the lateral preference"),
                before->true_attitude_deg.y(), first.y(), 0.3);
    check_equal(label(kit, rate, "the seat holding the fore/aft preference"), before->seat_deg,
                first.x(), 0.2);
    // What it is for: the legs' reach is not spent on it.
    check_equal(label(kit, rate, "the fore/aft preference costs the legs no reach"),
                before->out.reach_left, plain_end->out.reach_left, 0.02);
    check(label(kit, rate,
                text("(held by the base it would: reach left %.2f against %.2f)",
                     base_end->out.reach_left, before->out.reach_left)),
          base_end->out.reach_left <= before->out.reach_left - 0.1);
    check(label(kit, rate,
                "(with the seat's trim off the base holds it, and the rider is "
                "where they asked all the same)"),
          abs(base_end->true_attitude_deg.x() - first.x()) <= 0.3 &&
              inclination(base_end->rider_deg - first) <= 0.3 && base_end->seat_deg == 0.0);

    check(label(kit, rate, "changed: the rider at the new preference"),
          inclination(after->rider_deg - second) <= 0.3);
    check_equal(label(kit, rate, "... the base still level fore and aft"),
                after->true_attitude_deg.x(), 0.0, 0.3);
    check_equal(label(kit, rate, "... the seat at the new fore/aft preference"), after->seat_deg,
                second.x(), 0.2);
    check(label(kit, rate,
                text("... moved within the tilt policy (%.2f deg/s)", changing.rate_deg_per_sec)),
          changing.rate_deg_per_sec <= 3.5);
    // (5 deg of pitch and 3 of roll together: 5.8 deg at 3 deg/s.)
    check(label(kit, rate, "... and it did move"), changing.rate_deg_per_sec >= 2.0);
  }

  // A robot with no seat: both go into the base, as before.
  const Kit pairs = drive_pairs();
  for (const int rate : {0, 2}) {
    const Vec2d preferred = preferred_tilt(pairs);
    Options options = make_options(pairs, rate);
    options.preference_deg = preferred;
    options.speed_cm_s = 0.0;
    options.max_seconds = 10.0;
    options.keep_trace = true;
    const Result result = sim::run(pairs.robot, plane(pairs.grade_deg, 0.0), options);
    expect_sound(pairs, rate, result);
    if (check(label(pairs, rate, "a trace"), count(result.trace) > 0)) {
      const Sample &end = result.trace.back();
      check(label(pairs, rate, "no seat: the base holds the whole preference"),
            length(end.true_attitude_deg - preferred) <= 0.3);
      check(label(pairs, rate, "... and there is no trim"),
            result.max_seat_deg == 0.0 && end.out.seat_trim_deg == 0.0);
    }
  }
}

// Catches: a slope past the legs' reach left at the rider when the seat could
// take it out; the seat taking it out at its own rate rather than as the base
// is let go (the two must cancel at the rider); a trim past its limit or the
// seat's own range; and a seat left tilted when the slope is behind.
TEST_CASE("Level.DryRun.SeatTakesOutWhatIsPastTheLegsReach") {

  // As RideHeightBuysReachPastTheRaisedWheels: nose up, the raised front
  // pair's clearance gives this robot 8.26 deg, so 10 deg leaves the base
  // about 1.7 deg nose up.
  const Kit kit = quick_on_four();
  for (const double seat_lag : kSeatLags) {
    for (const int rate : {0, 2}) {
      const auto say = [&](const std::string &what) {
        return text("%s, seat lag %.2f s, %s: %s", kit.name, seat_lag, kFrameNames[rate], what);
      };
      {
        // Parked on it, the switch thrown; then a take-over and its hand-back.
        Options options = make_options(kit, rate);
        options.speed_cm_s = 0.0;
        options.enabled_at_start = false;
        options.seat_lag_seconds = seat_lag;
        options.max_seconds = 30.0;
        options.keep_trace = true;
        options.events.push_back(make_event(1.0, Event::ENABLE));
        options.events.push_back(make_event(14.0, Event::FOLD_ADOPT, 3.0));
        const Result result = sim::run(kit.robot, plane(10.0, 0.0), options);
        const Sample *held = sample_at(result, 13.9);
        report(kit, "parked 10 deg nose up, past reach", rate, result);
        expect_sound(kit, rate, result);
        if (!check(say("a trace"), held != nullptr)) {
          continue;
        }
        const RiderSwing whole = rider_between(result, 1.0, 30.0, options.frame_seconds);
        const Sample &end = result.trace.back();
        note(text("%s | seat lag %.2f s | parked 10 deg nose up | %s | base left "
                  "%.2f deg nose up, seat %.2f, rider %.2f off; through the switch, "
                  "a take-over and its hand-back the rider turned at %.2f deg/s at "
                  "most; at the end base %.2f, seat %.2f, rider %.2f off",
                  kit.name, seat_lag, kFrameNames[rate], held->true_attitude_deg.x(),
                  held->seat_deg, inclination(held->rider_deg), whole.rate_deg_per_sec,
                  end.true_attitude_deg.x(), end.seat_deg, inclination(end.rider_deg)));
        check(say("the legs leave the base over a degree nose up"),
              held->true_attitude_deg.x() >= 1.4);
        check(say("the rider is level all the same"), inclination(held->rider_deg) <= 0.3);
        check_equal(say("the seat holds what the legs left"), held->seat_deg,
                    -held->true_attitude_deg.x(), 0.2);
        // (A seat three times as slow as the legs is a little out of step
        // with them while both are walked: held to the rider's own limit.)
        check(say("the rider turned within the tilt policy throughout"),
              whole.rate_deg_per_sec <= (seat_lag <= 0.05 ? 3.5 : kRiderRateLimitDegPerSec));
        // The take-over took the trim into the seat's own command (no
        // step), brought the rider to their own setting, and the
        // hand-back's levelling took the slope out of the seat again.
        check_equal(say("a take-over was folded for, and handed back"),
                    static_cast<int>(result.final_state), static_cast<int>(State::ACTIVE));
        check(say("after the hand-back: the rider level again"), inclination(end.rider_deg) <= 0.3);
        check_equal(say("... the seat holding what the legs leave"), end.seat_deg,
                    -end.true_attitude_deg.x(), 0.2);
      }
      {
        // Driven up a 10 deg ramp at a walk and onto its landing.
        const Vec2d knots[2] = {Vec2d(150.0, 0.0), Vec2d(650.0, rise(500.0, 10.0))};
        Options options = make_options(kit, rate);
        options.speed_cm_s = 30.0;
        options.seat_lag_seconds = seat_lag;
        options.distance_cm = 1000.0;
        options.max_seconds = 90.0;
        options.keep_trace = true;
        const Result result = sim::run(kit.robot, profile(knots), options);
        const Result no_seat = sim::run(kit.robot, profile(knots), without_seat(options));
        const RiderSwing on_ramp = rider_over(result, 420.0, 640.0, options.frame_seconds);
        const RiderSwing was = rider_over(no_seat, 420.0, 640.0, options.frame_seconds);
        const RiderSwing whole = rider_over(result, 0.0, 1000.0, options.frame_seconds);
        const RiderSwing whole_was = rider_over(no_seat, 0.0, 1000.0, options.frame_seconds);
        report(kit, "a 10 deg ramp, past reach", rate, result);
        expect_sound(kit, rate, result);
        note(text("%s | seat lag %.2f s | a 10 deg ramp at 30 cm/s | %s | on "
                  "the ramp the rider %.2f deg off at most (%.2f with no seat "
                  "trim); over the course %.2f deg at %.2f deg/s (%.2f at "
                  "%.2f); at the end seat %.3f, rider %.2f off",
                  kit.name, seat_lag, kFrameNames[rate], on_ramp.peak_off_deg, was.peak_off_deg,
                  whole.peak_off_deg, whole.rate_deg_per_sec, whole_was.peak_off_deg,
                  whole_was.rate_deg_per_sec,
                  count(result.trace) > 0 ? result.trace.back().seat_deg : 0.0,
                  result.final_rider_tilt_deg));
        check(say("(with no seat trim the ramp leaves the rider over a degree "
                  "off)"),
              was.peak_off_deg >= 1.4);
        check(say("the ramp: the rider level on it"), on_ramp.peak_off_deg <= 0.5);
        check(say("the course: the rider no further off than with no seat trim"),
              whole.peak_off_deg <= whole_was.peak_off_deg + 0.1);
        check(say("the course: the rider turned no faster than with no seat "
                  "trim"),
              whole.rate_deg_per_sec <= whole_was.rate_deg_per_sec + 0.2);
        check(say("the landing: the rider level"), result.steady_rider_residual_deg <= 0.3);
        // (All but its cover of what the legs' own deadband leaves.)
        check(say("the landing: the seat given back"),
              count(result.trace) > 0 &&
                  abs(result.trace.back().seat_deg) <= kit.tuning.deadband_deg);
      }
    }
  }

  // The trim's limits: the tuning's, and the seat's own range.
  for (const int limit : {0, 1}) {
    Options options = make_options(kit, 0);
    options.speed_cm_s = 0.0;
    options.max_seconds = 12.0;
    options.keep_trace = true;
    options.tuning.seat_trim_max_deg = limit == 0 ? 1.0 : 8.0;
    options.seat_room_deg = limit == 0 ? 1.0e6 : 0.5;
    const double most = limit == 0 ? 1.0 : 0.5;
    const Result result = sim::run(kit.robot, plane(10.0, 0.0), options);
    const char *name = limit == 0 ? "a 1 deg trim limit" : "a seat with half a degree of range";
    const Sample *end = count(result.trace) > 0 ? &result.trace.back() : nullptr;
    expect_sound(kit, 0, result);
    if (check(label(kit, 0, name), end != nullptr)) {
      note(text("%s | parked 10 deg nose up, %s | base %.2f, seat %.2f, rider "
                "%.2f off",
                kit.name, name, end->true_attitude_deg.x(), end->seat_deg,
                inclination(end->rider_deg)));
      check(label(kit, 0, text("%s: the seat never past it", name)),
            result.max_seat_deg <= most + 1.0e-6);
      check_equal(label(kit, 0, text("%s: the seat on it", name)), end->seat_deg, -most, 0.02);
      check_equal(label(kit, 0, text("%s: the rider left with the rest", name)), end->rider_deg.x(),
                  end->true_attitude_deg.x() - most, 0.02);
    }
  }
}

// Catches: a seat that does not earn its keep at a seam. Where the legs cannot
// turn the plane as fast as the ground turns under them the base is left
// behind its wanted attitude; that error is the seat's to take out while the
// legs catch up, and to give back as they do. And a seat that makes any seam
// of the speed cap's courses worse for the rider than leaving the seat alone,
// or that takes less off the seams when it is sent ahead by the ground's last
// turn than when it is not.
TEST_CASE("Level.DryRun.SeatCoversLegsThatCannotKeepUp") {

  const std::vector<ReachCourse> courses = reach_courses();
  // Legs that turn the plane at 4 deg/s, over the 12 deg crest: the drive is
  // held to the speed at which the slope's end turns the ground as fast as
  // they can follow, and the crest turns it twice as far.
  {
    Kit slow = following_only(quick_on_four());
    slow.name = "quick on four, a slow plane";
    slow.tuning.max_correction_rate_deg_per_sec = 4.0;
    const ReachCourse &crest = courses[0];
    for (const double seat_lag : kSeatLags) {
      for (const int rate : {0, 2}) {
        Options options = make_options(slow, rate);
        options.speed_cm_s = 0.0;
        options.seat_lag_seconds = seat_lag;
        options.distance_cm = crest.distance_cm;
        options.max_seconds = 120.0;
        options.pitch_per_accel_deg = kBodyPitchPerAccel;
        options.keep_trace = true;
        options.events.push_back(make_event(5.0, Event::SET_SPEED, 0.0, 60.0));
        const Result result = sim::run(slow.robot, crest.ground, options);
        const Result no_seat = sim::run(slow.robot, crest.ground, without_seat(options));
        const RiderSwing with =
            rider_over(result, 630.0, 650.0 + kOnFourSpanCm + 150.0, options.frame_seconds);
        const RiderSwing without =
            rider_over(no_seat, 630.0, 650.0 + kOnFourSpanCm + 150.0, options.frame_seconds);
        report(slow, "12 deg crest, the plane at 4 deg/s", rate, result);
        expect_sound(slow, rate, result);
        note(text("%s | seat lag %.2f s | the crest | %s | rider %.2f deg off "
                  "at %.1f deg/s, the seat moving %.2f deg; with no seat trim "
                  "%.2f at %.1f",
                  slow.name, seat_lag, kFrameNames[rate], with.peak_off_deg, with.rate_deg_per_sec,
                  with.seat_range_deg, without.peak_off_deg, without.rate_deg_per_sec));
        const auto say = [&](const std::string &what) {
          return text("%s, seat lag %.2f s, %s: %s", slow.name, seat_lag, kFrameNames[rate], what);
        };
        check(say(text("(the legs are left behind at the crest: %.2f deg with "
                       "no seat trim)",
                       without.peak_off_deg)),
              without.peak_off_deg >= 1.2);
        check(say(text("the seat takes out a third and more of what the legs "
                       "owe (%.2f against %.2f deg)",
                       with.peak_off_deg, without.peak_off_deg)),
              with.peak_off_deg <= 0.7 * without.peak_off_deg);
        check(say(text("... and the rider is turned no faster for it (%.1f "
                       "against %.1f deg/s)",
                       with.rate_deg_per_sec, without.rate_deg_per_sec)),
              with.rate_deg_per_sec <= without.rate_deg_per_sec + 0.2);
        check(say("the seat given back once the legs have caught up"),
              count(result.trace) > 0 &&
                  abs(result.trace.back().seat_deg) <= slow.tuning.deadband_deg &&
                  result.final_rider_tilt_deg <= 0.2);
      }
    }
  }

  // The speed cap's courses as they are: no seam worse for the seat, quick
  // or slow. And what sending the seat ahead by the ground's last turn buys
  // there (SeatCoverTuning::ground_ahead).
  const Kit kit = following_only(quick_on_four());
  double sum_without = 0.0;
  double sum_with = 0.0;
  double sum_ahead = 0.0;
  for (const ReachCourse &course : courses) {
    for (const double speed : {60.0, 120.0}) {
      for (const int rate : {0, 2}) {
        for (const double seat_lag : kSeatLags) {
          Options options = make_options(kit, rate);
          options.speed_cm_s = 0.0;
          options.seat_lag_seconds = seat_lag;
          options.distance_cm = course.distance_cm;
          options.max_seconds = 90.0;
          options.pitch_per_accel_deg = kBodyPitchPerAccel;
          options.keep_trace = true;
          options.events.push_back(make_event(5.0, Event::SET_SPEED, 0.0, speed));
          Options ahead_options = options;
          ahead_options.seat_cover.ground_ahead = 1.0;
          const Result result = sim::run(kit.robot, course.ground, options);
          const Result no_seat = sim::run(kit.robot, course.ground, without_seat(options));
          const Result sent = sim::run(kit.robot, course.ground, ahead_options);
          expect_sound(kit, rate, result);
          expect_sound(kit, rate, sent);
          for (const Seam &seam : course.seams) {
            const double from = seam.at_cm - 20.0;
            const double to = seam.at_cm + seam.length_cm + kOnFourSpanCm + 100.0;
            const RiderSwing with = rider_over(result, from, to, options.frame_seconds);
            const RiderSwing without = rider_over(no_seat, from, to, options.frame_seconds);
            const RiderSwing ahead = rider_over(sent, from, to, options.frame_seconds);
            note(text("%s at %.0f cm/s | %s | seat lag %.2f s | %s | rider %.2f deg "
                      "off at %.1f deg/s, the seat moving %.2f deg; with no seat "
                      "trim %.2f at %.1f; the seat sent ahead %.2f at %.1f",
                      course.name, speed, seam.name, seat_lag, kFrameNames[rate], with.peak_off_deg,
                      with.rate_deg_per_sec, with.seat_range_deg, without.peak_off_deg,
                      without.rate_deg_per_sec, ahead.peak_off_deg, ahead.rate_deg_per_sec));
            const auto say = [&](const std::string &what) {
              return text("%s at %.0f cm/s, %s, seat lag %.2f s, %s: %s", course.name, speed,
                          seam.name, seat_lag, kFrameNames[rate], what);
            };
            // (A seat three times as slow as the legs comes a little
            // late to the end of a turn: a tenth more rate at most.)
            const double rate_slack = seat_lag <= 0.05 ? 0.3 : 0.3 + 0.1 * without.rate_deg_per_sec;
            check(say(text("the rider no further off for the seat (%.2f "
                           "against %.2f deg)",
                           with.peak_off_deg, without.peak_off_deg)),
                  with.peak_off_deg <= without.peak_off_deg + 0.1);
            check(say(text("the rider turned no faster for the seat (%.1f "
                           "against %.1f deg/s)",
                           with.rate_deg_per_sec, without.rate_deg_per_sec)),
                  with.rate_deg_per_sec <= without.rate_deg_per_sec + rate_slack);
            check(say(text("sent ahead: the rider no further off (%.2f against "
                           "%.2f deg)",
                           ahead.peak_off_deg, without.peak_off_deg)),
                  ahead.peak_off_deg <= without.peak_off_deg + 0.1);
            sum_without += without.peak_off_deg;
            sum_with += with.peak_off_deg;
            sum_ahead += ahead.peak_off_deg;
          }
        }
      }
    }
  }
  note(text("every seam, both speeds, both rates, both seats: the rider's "
            "peaks add up to %.1f deg with no seat trim, %.1f with it, %.1f "
            "with the seat sent ahead",
            sum_without, sum_with, sum_ahead));
  check(text("over all the seams the seat takes a tenth and more off the "
             "rider's peaks (%.1f against %.1f deg)",
             sum_with, sum_without),
        sum_with <= 0.9 * sum_without);
  check(text("sent ahead it takes more (%.1f against %.1f deg)", sum_ahead, sum_with),
        sum_ahead <= 0.9 * sum_with);
}

// Catches: the law's seat trim not gone on from when a taker hands the legs back without ever
// having had the seat (Inputs::seat_trim_on_deg): begun again from nothing, the seat is stepped by
// the whole trim at the hand-back and walked back; begun again on top of what is there, the rider
// gets it twice. (The taker here is the harness's own, as in every dry run: this is the law's
// bookkeeping. What the curb controller, the mode selector's stance ramp and the seat's controller
// do with the seat is tried on the component: RammsCore's Ramms.Level.Assist tests.)
TEST_CASE("Level.DryRun.SeatTrimGoneOnFromWhereTheTakerNeverTookTheSeat") {
  // Parked 10 deg nose up, past the legs' reach: the seat holds what the legs leave. With a
  // preference on top.
  const Kit kit = quick_on_four();
  for (const int rate : {0, 2}) {
    for (const bool cold : {false, true}) {
      const auto say = [&](const std::string &what) {
        return text("%s, %s, %s: %s", kit.name, kFrameNames[rate],
                    cold ? "a cold hand-back" : "a hand-back with its plane", what);
      };
      Options options = make_options(kit, rate);
      options.speed_cm_s = 0.0;
      options.enabled_at_start = false;
      options.max_seconds = 26.0;
      options.keep_trace = true;
      options.preference_deg = Vec2d(-2.0, 0.0);
      options.events.push_back(make_event(1.0, Event::ENABLE));
      DryEvent take_over = make_event(14.0, Event::FOLD_ADOPT, 3.0);
      take_over.leave_seat = true;
      take_over.cold = cold;
      options.events.push_back(take_over);
      const Result result = sim::run(kit.robot, plane(10.0, 0.0), options);
      const Sample *held = sample_at(result, 13.9);
      const Sample *taken = sample_at(result, 16.0);
      if (!check(say("a trace"), held != nullptr && taken != nullptr && count(result.trace) > 0)) {
        continue;
      }
      const Sample &end = result.trace.back();
      // (A cold hand-back gives the legs' plane up: the base is let go to the ground's attitude and
      // levelled again, and the seat's share follows the base through that within the policy. The
      // seat itself must not be stepped either way: the window is the hand-back's own few frames.)
      const RiderSwing at_hand_back =
          rider_between(result, 16.9, 17.0 + 4.0 * options.frame_seconds, options.frame_seconds);
      const RiderSwing through = rider_between(result, 13.9, 26.0, options.frame_seconds);
      note(say(text("before the take-over the seat held %.2f deg, the rider %.2f; "
                    "taken, the seat %.2f; over the hand-back's frames the seat "
                    "moved %.3f deg; through it all the rider turned at %.2f deg/s "
                    "at most; at the end the seat %.2f, the rider %.2f",
                    held->seat_deg, held->rider_deg.x(), taken->seat_deg,
                    at_hand_back.seat_range_deg, through.rate_deg_per_sec, end.seat_deg,
                    end.rider_deg.x())));
      check(say("(the seat carries a trim: the preference and what the legs "
                "leave)"),
            abs(held->seat_deg) >= 0.2 && nearly_equal(held->rider_deg.x(), -2.0, 0.3));
      check_equal(say("while the taker has the legs and not the seat: the seat "
                      "stays as it was"),
                  taken->seat_deg, held->seat_deg, 0.02);
      check(say("the hand-back does not step the seat"), at_hand_back.seat_range_deg <= 0.25);
      check_equal(say("a take-over was folded for, and handed back"),
                  static_cast<int>(result.final_state), static_cast<int>(State::ACTIVE));
      check_equal(say("at the end the rider has their preference, once"), end.rider_deg.x(), -2.0,
                  0.3);
      if (!cold) {
        check(say("the rider is not turned by the take-over or its hand-back"),
              through.rate_deg_per_sec <= 1.0);
      }
    }
  }
}

// Catches: a fore/aft preference the seat has no room for dropped, where the legs could have held
// it (the seat's own room about where its rider has it; the trim's limit).
TEST_CASE("Level.DryRun.PreferenceTheSeatHasNoRoomForIsTheLegs") {
  const Kit kit = quick_on_four();
  for (const int limit : {0, 1}) {
    const char *const name = limit == 0 ? "a seat with 2 deg of room" : "a trim limit of 3 deg";
    Options options = make_options(kit, 0);
    options.speed_cm_s = 0.0;
    options.max_seconds = 14.0;
    options.keep_trace = true;
    options.preference_deg = Vec2d(5.0, 0.0);
    if (limit == 0) {
      options.seat_room_deg = 2.0;
    } else {
      options.tuning.seat_trim_max_deg = 3.0;
    }
    const double room = limit == 0 ? 2.0 : 3.0;
    const Result result = sim::run(kit.robot, plane(0.0, 0.0), options);
    if (!check(text("%s: a trace", name), count(result.trace) > 0)) {
      continue;
    }
    const Sample &end = result.trace.back();
    note(text("%s | parked on the flat, 5 deg nose up preferred | the seat "
              "holds %.2f deg, the base %.2f; the rider %.2f",
              name, end.seat_deg, end.true_attitude_deg.x(), end.rider_deg.x()));
    check_equal(text("%s: the seat holds what it has room for", name), end.seat_deg, room, 0.2);
    check_equal(text("%s: the base holds the rest", name), end.true_attitude_deg.x(), 5.0 - room,
                0.3);
    check_equal(text("%s: the rider has the whole preference", name), end.rider_deg.x(), 5.0, 0.3);
  }
}

namespace {
/** The frame rates the unlocked cases are run at (s), and their names. */
const double kUnlockedFrameSeconds[3] = {1.0 / 16.0, 1.0 / 30.0, 1.0 / 50.0};
const char *const kUnlockedFrameNames[3] = {"16 fps", "30 fps", "50 fps"};

} // namespace

// Catches: a law that is only right when every frame holds the same batch of physics. With the
// simulator stepping on its own thread (how the robot is really driven: Unlocked) frames come
// uneven, the pose a tick reads is most of a frame old, and the clock the tick reads is neither the
// frame's time nor the pose's. Run on that clock, the chassis' speed (a distance between two poses
// over the time between two looks at the clock) swings by a quarter from frame to frame, the ground
// gate takes that for a base being braked and stops believing the attitude, and a crest is not
// levelled at all: as far off as with the switch off, or further. Run on the time the poses were
// taken at, the crest and the break are levelled as they are frame-locked, at 16, 30 and 50 frames
// a second.
TEST_CASE("Level.DryRun.UnlockedSteppingCrestAndBreak") {

  const Kit kit = following_only(quick_on_four());
  const std::vector<ReachCourse> courses = reach_courses();
  // The 12 deg crest and the 6 deg break.
  for (int course_index = 0; course_index < 2 && course_index < count(courses); ++course_index) {
    const ReachCourse &course = courses[course_index];
    for (int rate = 0; rate < 3; ++rate) {
      // Levelled where it stands for five seconds, then driven at its full speed, the speed cap
      // applied.
      Options options = make_options(kit, 0);
      options.frame_seconds = kUnlockedFrameSeconds[rate];
      options.speed_cm_s = 0.0;
      options.distance_cm = course.distance_cm;
      options.max_seconds = 90.0;
      options.pitch_per_accel_deg = kBodyPitchPerAccel;
      options.keep_trace = true;
      options.events.push_back(make_event(5.0, Event::SET_SPEED, 0.0, 60.0));
      Options off_options = options;
      off_options.enabled_at_start = false;
      Options unlocked_options = options;
      unlocked_options.unlocked.on = true;
      Options tick_clock_options = unlocked_options;
      tick_clock_options.unlocked.on_tick_clock = true;
      const Result off = sim::run(kit.robot, course.ground, off_options);
      const Result locked = sim::run(kit.robot, course.ground, options);
      const Result unlocked = sim::run(kit.robot, course.ground, unlocked_options);
      const Result tick_clock = sim::run(kit.robot, course.ground, tick_clock_options);
      const auto say = [&](const std::string &where, const std::string &what) {
        return text("%s, %s, %s unlocked: %s", course.name, where, kUnlockedFrameNames[rate], what);
      };
      expect_sound(kit, 0, unlocked);
      check(say("the course", "driven to its end"), unlocked.travel_cm >= course.distance_cm);
      check(say("the course",
                text("never slowed to a stop (%.1f cm/s at least)", unlocked.min_speed_cm_s)),
            unlocked.min_speed_cm_s >= 0.2 * 60.0 * kit.tuning.min_speed_scale);
      double worst_unlocked = 0.0;
      double worst_tick_clock = 0.0;
      for (const Seam &seam : course.seams) {
        const double from = seam.at_cm - 20.0;
        const double to = seam.at_cm + seam.length_cm + kOnFourSpanCm + 100.0;
        const RiderSwing was = rider_over(off, from, to, options.frame_seconds);
        const RiderSwing even = rider_over(locked, from, to, options.frame_seconds);
        const RiderSwing uneven = rider_over(unlocked, from, to, options.frame_seconds);
        const RiderSwing old = rider_over(tick_clock, from, to, options.frame_seconds);
        worst_unlocked = max(worst_unlocked, uneven.peak_off_deg);
        worst_tick_clock = max(worst_tick_clock, old.peak_off_deg);
        note(text("%s | %s | %s | rider, switched off %.2f deg at %.1f deg/s; "
                  "frame-locked %.2f at %.1f; unlocked %.2f at %.1f; unlocked "
                  "on the tick's clock %.2f at %.1f",
                  course.name, seam.name, kUnlockedFrameNames[rate], was.peak_off_deg,
                  was.rate_deg_per_sec, even.peak_off_deg, even.rate_deg_per_sec,
                  uneven.peak_off_deg, uneven.rate_deg_per_sec, old.peak_off_deg,
                  old.rate_deg_per_sec));
        // The pose it steers by is most of a frame old: that much is lost, and no more.
        check(say(seam.name, text("the rider as level as frame-locked, but for "
                                  "the pose's age (%.2f against %.2f deg)",
                                  uneven.peak_off_deg, even.peak_off_deg)),
              uneven.peak_off_deg <= even.peak_off_deg + 0.7);
        // (Half a degree a second more than it was held to: frame-locked, the speed cap now slows
        // at a break's first sign, which a pose most of a frame old shows that much later.)
        check(say(seam.name, text("the rider turned as gently (%.1f against %.1f deg/s)",
                                  uneven.rate_deg_per_sec, even.rate_deg_per_sec)),
              uneven.rate_deg_per_sec <= even.rate_deg_per_sec + 2.5);
        check(say(seam.name, text("the rider far better off than with the "
                                  "switch off (%.2f against %.2f deg)",
                                  uneven.peak_off_deg, was.peak_off_deg)),
              uneven.peak_off_deg <= 0.4 * was.peak_off_deg);
      }
      // What the fault was, kept measured: the same frames and poses with the law on the tick's
      // clock.
      check(say("the course", text("(on the tick's clock the ground is not followed: the "
                                   "rider %.2f deg off against %.2f)",
                                   worst_tick_clock, worst_unlocked)),
            worst_tick_clock >= 2.5 * worst_unlocked);
    }
  }
}

// Catches: the same law unlocked losing what the ground gate is for. A base that is braked, or
// knocked, is still not taken for ground when the speed is measured from poses most of a frame old
// on their own uneven times: the stop from speed is left to pass as it is frame-locked (a speed
// between two poses shows a braking a pose late, which is why the gate takes its last step back
// when it stops believing), and so is a knock, but for the answer to what little of it is followed
// coming a frame later.
TEST_CASE("Level.DryRun.UnlockedSteppingStopAndKnock") {

  for (const Kit &kit : kits()) {
    for (int rate = 0; rate < 3; ++rate) {
      // A stop from 60 cm/s on the grade, the body pitching 1.3 deg with it (StopFromSpeed's).
      {
        Options options = make_options(kit, 0);
        options.frame_seconds = kUnlockedFrameSeconds[rate];
        options.speed_cm_s = 60.0;
        options.drive_lag_seconds = 0.1;
        options.pitch_per_accel_deg = kBodyPitchPerAccel;
        options.max_seconds = 9.0;
        options.keep_trace = true;
        options.unlocked.on = true;
        options.events.push_back(make_event(5.0, Event::SET_SPEED, 0.0, 0.0));
        Options off_options = options;
        off_options.enabled_at_start = false;
        Options locked_options = options;
        locked_options.unlocked.on = false;
        const Ground course = plane(kit.grade_deg, 0.0);
        const Result result = sim::run(kit.robot, course, options);
        const Swing off = swing_between(sim::run(kit.robot, course, off_options), 5.0, 8.0,
                                        options.frame_seconds);
        const Swing locked = swing_between(sim::run(kit.robot, course, locked_options), 5.0, 8.0,
                                           options.frame_seconds);
        const Swing swing = swing_between(result, 5.0, 8.0, options.frame_seconds);
        note(text("%s | stop from 60 cm/s on %.0f deg | %s unlocked | swing "
                  "%.2f deg at %.1f deg/s; frame-locked %.2f at %.1f; switched "
                  "off %.2f at %.1f",
                  kit.name, kit.grade_deg, kUnlockedFrameNames[rate], swing.range_deg,
                  swing.rate_deg_per_sec, locked.range_deg, locked.rate_deg_per_sec, off.range_deg,
                  off.rate_deg_per_sec));
        expect_sound(kit, 0, result);
        const std::string trial =
            text("%s, %s unlocked, a stop from speed", kit.name, kUnlockedFrameNames[rate]);
        check(text("%s: the knock is left to pass (%.2f against %.2f deg "
                   "switched off)",
                   trial, swing.range_deg, off.range_deg),
              swing.range_deg <= 1.2 * off.range_deg);
        check(text("%s: the base moves no faster for the legs (%.1f against "
                   "%.1f deg/s)",
                   trial, swing.rate_deg_per_sec, off.rate_deg_per_sec),
              swing.rate_deg_per_sec <= 1.2 * off.rate_deg_per_sec);
        check(text("%s: level before the stop", trial),
              peak_tilt_between(result, kit.tuning, 4.0, 5.0) <= 0.5);
        check(text("%s: level after it", trial), result.steady_residual_deg <= 0.3);
        check(text("%s: no rocking after it", trial), result.steady_tilt_range_deg <= 0.2);
      }
      // A 1.5 deg knock, standing and at a crawl (KnockStandingAndOnTheMove's).
      for (const double speed : {0.0, 10.0}) {
        Options options = make_options(kit, 0);
        options.frame_seconds = kUnlockedFrameSeconds[rate];
        options.speed_cm_s = speed;
        options.max_seconds = 8.0;
        options.keep_trace = true;
        options.unlocked.on = true;
        DryEvent kick = make_event(3.0, Event::ATTITUDE_KICK, 0.15);
        kick.plane_deg = Vec2d(-1.5, 0.0);
        options.events.push_back(kick);
        Options off_options = options;
        off_options.enabled_at_start = false;
        const Ground flat = plane(0.0, 0.0);
        const Result result = sim::run(kit.robot, flat, options);
        const Swing off =
            swing_between(sim::run(kit.robot, flat, off_options), 3.0, 6.0, options.frame_seconds);
        const Swing swing = swing_between(result, 3.0, 6.0, options.frame_seconds);
        note(text("%s | a 1.5 deg knock at %.0f cm/s | %s unlocked | swing "
                  "%.2f deg at %.1f deg/s; switched off %.2f at %.1f",
                  kit.name, speed, kUnlockedFrameNames[rate], swing.range_deg,
                  swing.rate_deg_per_sec, off.range_deg, off.rate_deg_per_sec));
        expect_sound(kit, 0, result);
        const std::string trial = text("%s, %s unlocked, a knock at %.0f cm/s", kit.name,
                                       kUnlockedFrameNames[rate], speed);
        check(text("%s: left to pass (%.2f against %.2f deg switched off)", trial, swing.range_deg,
                   off.range_deg),
              swing.range_deg <= 1.4 * off.range_deg);
        check(text("%s: level after it", trial), result.steady_residual_deg <= 0.3);
      }
    }
  }
}

namespace {
/** The drive-speed cap as it was: slowing all the way along a slope for the slope's end, falling
 *  straight to what it wanted however far under the robot's speed that was, taking the speed there
 *  is for the speed asked, and answering whatever the estimate did while its own braking pitched
 *  the body. Kept to measure against. */
Options with_the_cap_as_it_was(const Options &options) {
  Options out = options;
  out.drive_says_what_is_asked = false;
  out.speed_cap.slope_end = true;
  out.speed_cap.lead_cm_s = 0.0;
  out.speed_cap.lead_share = 0.0;
  out.speed_cap.overspeed_gain = 0.0;
  out.speed_cap.fall_seconds = 0.0;
  out.speed_cap.steady_ask_cm_s2 = 1.0e9;
  out.speed_cap.unsteady_ask_cm_s2 = 2.0e9;
  out.speed_cap.steady_speed_cm_s2 = 1.0e9;
  out.speed_cap.unsteady_speed_cm_s2 = 2.0e9;
  return out;
}

/** The least and the most speed (cm/s, as the robot went: forwards or back) over a stretch of
 * travel. */
Vec2d speeds_over(const Result &result, double from_cm, double to_cm) {
  Vec2d out(1.0e9, 0.0);
  for (const Sample &sample : result.trace) {
    if (sample.travel_cm >= from_cm && sample.travel_cm <= to_cm) {
      out[0] = min(out.x(), abs(sample.speed_cm_s));
      out[1] = max(out.y(), abs(sample.speed_cm_s));
    }
  }
  return out;
}
} // namespace

// Catches: a speed cap that is only right on a drive that does as it is told. A real drive is a
// speed loop on a robot gravity pulls (DriveLoop): over a crest the robot runs away downhill by
// half its speed again while the loop still holds the climb, and asked for much less than the speed
// it has the loop brakes it through what was asked. On that drive, at half and at full stick, over
// a 12 deg crest and up an 8 deg ramp to a landing: the cap never brings the robot near a stand (as
// it was it all but stopped it at the crest); a steady slope costs nothing (as it was, a third of
// the pace all the way up); the run-away over the crest is held to a fifth over what the stick
// asks; the rider through every seam better off than with the switch off, and through the crest
// within a bound. And reversing downhill at full stick from a stand, the speed does not hunt (as it
// was it swung by half).
TEST_CASE("Level.DryRun.SpeedCapOnADriveThatIsALoop") {

  const Kit kit = following_only(quick_on_four());
  const std::vector<ReachCourse> courses = reach_courses();
  if (!check("the courses", count(courses) >= 4)) {
    return;
  }
  // The rider through the crest: at half stick inside the tilt-rate limit; at full stick, where the
  // robot still runs a little away before the drive answers, within these (deg, deg/s).
  const double crest_peak_deg[2] = {1.5, 2.6};
  const double crest_rate_deg_per_sec[2] = {kRiderRateLimitDegPerSec, 7.5};
  for (int stick_index = 0; stick_index < 2; ++stick_index) {
    const double stick = stick_index == 0 ? 30.0 : 60.0;
    for (const int course_index : {0, 3}) {
      const bool crest = course_index == 0;
      const ReachCourse &course = courses[course_index];
      // Levelled where it stands for five seconds, then driven.
      Options options = make_options(kit, 0);
      options.speed_cm_s = 0.0;
      options.distance_cm = course.distance_cm;
      options.max_seconds = 90.0;
      options.pitch_per_accel_deg = kBodyPitchPerAccel;
      options.drive.on = true;
      options.keep_trace = true;
      options.events.push_back(make_event(5.0, Event::SET_SPEED, 0.0, stick));
      Options off_options = options;
      off_options.enabled_at_start = false;
      const Result off = sim::run(kit.robot, course.ground, off_options);
      const Result was = sim::run(kit.robot, course.ground, with_the_cap_as_it_was(options));
      const Result result = sim::run(kit.robot, course.ground, options);
      const std::string trial =
          text("%s at %.0f cm/s on a drive that is a loop", course.name, stick);
      const auto say = [&trial](const std::string &where, const std::string &what) {
        return text("%s, %s: %s", trial, where, what);
      };
      expect_sound(kit, 0, result);
      check(say("the course", "driven to its end"),
            result.travel_cm >= course.distance_cm && off.travel_cm >= course.distance_cm);

      // From the first seam on (the start from a stand is the drive's own).
      const double from = course.seams[0].at_cm - 20.0;
      const Vec2d speeds = speeds_over(result, from, course.distance_cm);
      const Vec2d was_speeds = speeds_over(was, from, course.distance_cm);
      const Vec2d off_speeds = speeds_over(off, from, course.distance_cm);
      note(text("%s | speed %.0f to %.0f cm/s; as the cap was %.0f to %.0f; switched "
                "off %.0f to %.0f | %.1f s, as it was %.1f, switched off %.1f",
                trial, speeds.x(), speeds.y(), was_speeds.x(), was_speeds.y(), off_speeds.x(),
                off_speeds.y(), result.seconds - 5.0, was.seconds - 5.0, off.seconds - 5.0));
      check(say("the course", text("the robot is never brought near a stand "
                                   "(%.1f cm/s at least)",
                                   speeds.x())),
            speeds.x() >= 0.35 * stick);
      if (crest && stick_index == 0) {
        check(say("the course", text("(as the cap was, the robot was all but "
                                     "stopped past the crest: %.1f cm/s)",
                                     was_speeds.x())),
              was_speeds.x() <= 0.25 * stick);
      }

      // The steady climb, clear of the breaks at either end of it:
      // nothing asked of the drive.
      const Vec2d climb = crest ? Vec2d(350.0, 600.0) : Vec2d(500.0, 700.0);
      const Passage steady =
          passage_between(result, kit.tuning, climb.x(), climb.y(), options.frame_seconds);
      const Passage was_steady =
          passage_between(was, kit.tuning, climb.x(), climb.y(), options.frame_seconds);
      check(say("the steady climb", text("costs nothing: %.1f cm/s, the scale %.2f at least",
                                         steady.mean_speed_cm_s, steady.least_scale)),
            steady.mean_speed_cm_s >= 0.98 * stick && steady.least_scale >= 0.99);
      check(say("the steady climb", text("the rider level (%.2f deg)", steady.peak_deg)),
            steady.peak_deg <= 0.6);
      if (stick_index == 1) {
        check(say("the steady climb", text("(as the cap was, it cost a good "
                                           "part of the pace: %.1f cm/s)",
                                           was_steady.mean_speed_cm_s)),
              was_steady.mean_speed_cm_s <= 0.8 * stick);
      }

      for (const Seam &seam : course.seams) {
        const double seam_from = seam.at_cm - 20.0;
        const double seam_to = seam.at_cm + seam.length_cm + kOnFourSpanCm + 100.0;
        const RiderSwing on = rider_over(result, seam_from, seam_to, options.frame_seconds);
        const RiderSwing before = rider_over(was, seam_from, seam_to, options.frame_seconds);
        const RiderSwing none = rider_over(off, seam_from, seam_to, options.frame_seconds);
        note(text("%s | %s | rider %.2f deg at %.1f deg/s; as the cap was %.2f "
                  "at %.1f; switched off %.2f at %.1f",
                  trial, seam.name, on.peak_off_deg, on.rate_deg_per_sec, before.peak_off_deg,
                  before.rate_deg_per_sec, none.peak_off_deg, none.rate_deg_per_sec));
        check(say(seam.name, text("the rider far better off than with the "
                                  "switch off (%.2f against %.2f deg)",
                                  on.peak_off_deg, none.peak_off_deg)),
              on.peak_off_deg <= 0.4 * none.peak_off_deg);
        check(say(seam.name, text("the rider turned more gently than with the "
                                  "switch off (%.1f against %.1f deg/s)",
                                  on.rate_deg_per_sec, none.rate_deg_per_sec)),
              on.rate_deg_per_sec <= 0.8 * none.rate_deg_per_sec);
      }
      if (crest) {
        // Over the crest the robot runs away by gravity; the cap asks less of the drive by as much
        // again as it is past what the stick asks, and the run-away is held.
        const Vec2d over = speeds_over(result, 600.0, 900.0);
        const Vec2d off_over = speeds_over(off, 600.0, 900.0);
        const RiderSwing at_crest =
            rider_over(result, 630.0, 650.0 + kOnFourSpanCm + 100.0, options.frame_seconds);
        check(say("the crest", text("(switched off the robot runs away down "
                                    "the far side: %.0f cm/s)",
                                    off_over.y())),
              off_over.y() >= 1.4 * stick);
        check(say("the crest", text("the run-away is held (%.0f cm/s)", over.y())),
              over.y() <= 1.2 * stick);
        check(say("the crest", text("the rider within %.1f deg (%.2f)", crest_peak_deg[stick_index],
                                    at_crest.peak_off_deg)),
              at_crest.peak_off_deg <= crest_peak_deg[stick_index]);
        check(
            say("the crest", text("the rider turned within %.1f deg/s (%.1f)",
                                  crest_rate_deg_per_sec[stick_index], at_crest.rate_deg_per_sec)),
            at_crest.rate_deg_per_sec <= crest_rate_deg_per_sec[stick_index]);
      }
    }
  }

  // Reverse, downhill, at full stick, from standing levelled on 6 deg. The drive's own start
  // overshoots (it does switched off as well); after that the speed is the stick's, and steady.
  {
    Options options = make_options(kit, 0);
    options.speed_cm_s = 0.0;
    options.start_xy = Vec2d(2000.0, 0.0);
    options.max_seconds = 13.0;
    options.pitch_per_accel_deg = kBodyPitchPerAccel;
    options.drive.on = true;
    options.keep_trace = true;
    options.events.push_back(make_event(5.0, Event::SET_SPEED, 0.0, -60.0));
    Options off_options = options;
    off_options.enabled_at_start = false;
    const Ground slope = plane(6.0, 0.0);
    const Result off = sim::run(kit.robot, slope, off_options);
    const Result was = sim::run(kit.robot, slope, with_the_cap_as_it_was(options));
    const Result result = sim::run(kit.robot, slope, options);
    // Least and most speed from a second after the stick, and from three seconds after it.
    const auto range = [](const Result &run, double from_seconds) {
      Vec2d out(1.0e9, 0.0);
      for (const Sample &sample : run.trace) {
        if (sample.seconds >= from_seconds) {
          out[0] = min(out.x(), abs(sample.speed_cm_s));
          out[1] = max(out.y(), abs(sample.speed_cm_s));
        }
      }
      return out;
    };
    const Vec2d early = range(result, 6.0), late = range(result, 8.0);
    const Vec2d was_early = range(was, 6.0), was_late = range(was, 8.0);
    const Vec2d off_early = range(off, 6.0);
    note(text("reverse downhill at full stick | speed %.0f to %.0f cm/s from a "
              "second after the stick, %.0f to %.0f from three; as the cap was "
              "%.0f to %.0f, %.0f to %.0f; switched off %.0f to %.0f",
              early.x(), early.y(), late.x(), late.y(), was_early.x(), was_early.y(), was_late.x(),
              was_late.y(), off_early.x(), off_early.y()));
    expect_sound(kit, 0, result);
    check(text("reverse downhill: the speed does not hunt after the start "
               "(%.0f to %.0f cm/s)",
               early.x(), early.y()),
          early.x() >= 0.85 * 60.0);
    check(text("reverse downhill: ... no faster than the drive's own start, "
               "switched off (%.0f against %.0f cm/s)",
               early.y(), off_early.y()),
          early.y() <= off_early.y() + 2.0);
    check(text("reverse downhill: steady at the stick's speed three seconds on "
               "(%.0f to %.0f cm/s)",
               late.x(), late.y()),
          late.x() >= 57.0 && late.y() <= 63.0);
    check(text("reverse downhill: (as the cap was, the speed swung by half: "
               "down to %.0f cm/s)",
               was_early.x()),
          was_early.x() <= 0.6 * 60.0);
    check("reverse downhill: the rider level", result.steady_rider_residual_deg <= 0.3);
  }
}

namespace {
/**
 * A made-up robot of the drive-pairs kind with slow lifts and a top speed: two drive legs each on
 * its own lift (roll reaches them), a rear pair on one slow lift 70 cm aft, the front pair carried
 * 8 cm clear. Its lifts turn a pitch correction at under 6 deg/s; it is driven at 60 and at 120
 * cm/s. Roll is capped at 6 deg.
 */
Kit slow_lifts() {
  Kit kit;
  kit.name = "slow lifts";
  const auto leg = [](double x, double y, double half, double radius, double z, double rate,
                      bool roll) {
    RobotLeg out;
    out.xy = Vec2d(x, y);
    out.pair_half_track_cm = half;
    out.radius_cm = radius;
    out.stance_z = z;
    out.min_z = z - 12.0;
    out.max_z = z + 12.0;
    out.max_rate_cm_s = rate;
    out.max_accel_cm_s2 = 200.0;
    out.roll = roll;
    return out;
  };
  kit.robot.legs.push_back(leg(0.0, -30.0, 0.0, 17.0, -15.0, 9.0, true));
  kit.robot.legs.push_back(leg(0.0, 30.0, 0.0, 17.0, -15.0, 9.0, true));
  kit.robot.legs.push_back(leg(-70.0, 0.0, 11.0, 7.5, -24.5, 6.0, false));
  kit.robot.legs.push_back(leg(30.0, 0.0, 18.0, 7.5, -16.5, 10.0, false));
  kit.robot.centre_of_mass = Vec3d(-17.0, 0.0, 20.0);
  kit.tuning.max_correction_deg = Vec2(10.0, 6.0);
  kit.tuning.max_correction_rate_deg_per_sec = 8.0;
  kit.speed_cm_s = 120.0;
  kit.span_cm = 60.0;
  return kit;
}

/** Up Grade for 6 m from 300 cm, down again for 6 m: a crest of twice Grade at 900 cm. */
Ground crest_of(double grade_deg) {
  const Vec2d knots[3] = {Vec2d(300.0, 0.0), Vec2d(900.0, rise(600.0, grade_deg)),
                          Vec2d(1500.0, 0.0)};
  return profile(knots);
}

/** Levelled where it stands for three seconds, then driven at Stick over a course 19 m long, on a
 *  drive that is a speed loop and with a body that pitches as it is pushed. */
Options driven_over(const Kit &kit, double stick) {
  Options options = make_options(kit, 0);
  options.speed_cm_s = 0.0;
  options.distance_cm = 1900.0;
  options.max_seconds = 90.0;
  options.pitch_per_accel_deg = kBodyPitchPerAccel;
  options.drive.on = true;
  options.keep_trace = true;
  options.events.push_back(make_event(3.0, Event::SET_SPEED, 0.0, stick));
  return options;
}
} // namespace

// Catches: a robot levelled on a slope it takes fast being thrown further over the crest than one
// that was never levelled. The correction it carries up the slope is wrong by twice the slope on
// the far side, and legs that cannot take it back out while the crest passes under them leave the
// rider with the difference (a robot on slow lifts at full stick over a 12 deg crest: half as far
// again as switched off). With the crest rule (CarryTuning) the robot carries no more correction
// than its legs can take back out in that time, slowed as the speed cap will slow it: over every
// crest it is then thrown no further than switched off, at the price of a slope taken at full speed
// being left partly in the base; at half that speed, where the cap can slow the robot on the break,
// the rule asks nothing and the slope is held level as before. No look-ahead: the tilt RATE over a
// sharp crest at full stick stays far over the rider's limit, as it is switched off (reported, not
// bounded). (The rule is OFF as built, CarryTuning::crest: it cannot tell a slope that ends in a
// crest from a ramp that ends on a landing, and what it leaves in the base on every fast slope cost
// more in the simulator than it saved at a crest. It is switched on here: this is what it does,
// kept to be measured against.)
TEST_CASE("Level.DryRun.CarriedAtSpeed") {
  for (int which = 0; which < 2; ++which) {
    // The slow lifts at their full speed; the quick legs at twice theirs (where the rule first
    // binds on them).
    const Kit kit = which == 0 ? slow_lifts() : quick_on_four();
    const double span = which == 0 ? 70.0 : kOnFourSpanCm;
    for (const double grade_deg : {2.5, 4.0, 6.0}) {
      const Ground ground = crest_of(grade_deg);
      Options options = driven_over(kit, 120.0);
      options.carry.crest = true;
      Options off_options = options;
      off_options.enabled_at_start = false;
      Options no_rule = options;
      no_rule.carry.crest = false;
      const Result result = sim::run(kit.robot, ground, options);
      const Result without = sim::run(kit.robot, ground, no_rule);
      const Result off = sim::run(kit.robot, ground, off_options);
      const double from = 880.0, to = 900.0 + span + 120.0;
      const RiderSwing on = rider_over(result, from, to, options.frame_seconds);
      const RiderSwing was = rider_over(without, from, to, options.frame_seconds);
      const RiderSwing none = rider_over(off, from, to, options.frame_seconds);
      const Passage climb =
          passage_between(result, kit.tuning, 550.0, 850.0, options.frame_seconds);
      const std::string trial =
          text("%s at 120 cm/s over a %.0f deg crest", kit.name, 2.0 * grade_deg);
      note(text("%s | rider %.2f deg at %.1f deg/s; without the rule %.2f at %.1f; "
                "switched off %.2f at %.1f | on the climb the base %.2f deg off at "
                "%.0f cm/s | %.1f s, without the rule %.1f, switched off %.1f",
                trial, on.peak_off_deg, on.rate_deg_per_sec, was.peak_off_deg, was.rate_deg_per_sec,
                none.peak_off_deg, none.rate_deg_per_sec, climb.peak_deg, climb.mean_speed_cm_s,
                result.seconds - 3.0, without.seconds - 3.0, off.seconds - 3.0));
      expect_sound(kit, 0, result);
      check(trial + ": driven to its end",
            result.travel_cm >= options.distance_cm && off.travel_cm >= options.distance_cm);
      check(trial + text(": the rider thrown no further than switched off (%.2f "
                         "against %.2f deg)",
                         on.peak_off_deg, none.peak_off_deg),
            on.peak_off_deg <= none.peak_off_deg + 0.1);
      check(trial + text(": ... nor turned faster (%.1f against %.1f deg/s)", on.rate_deg_per_sec,
                         none.rate_deg_per_sec),
            on.rate_deg_per_sec <= none.rate_deg_per_sec + 0.5);
      check(trial + text(": the slope is never left whole in the base (%.2f of "
                         "%.1f deg)",
                         climb.peak_deg, grade_deg),
            climb.peak_deg <= grade_deg - 0.5);
      if (grade_deg >= (which == 0 ? 4.0 : 6.0)) {
        check(trial + text(": (without the rule the rider is thrown further "
                           "than switched off: %.2f against %.2f deg)",
                           was.peak_off_deg, none.peak_off_deg),
              was.peak_off_deg >= none.peak_off_deg + 0.3);
        check(trial + ": the correction is held back for the speed on the "
                      "climb, and that is not being at reach",
              any_of(result.trace, [](const Sample &sample) {
                return sample.travel_cm > 600.0 && sample.travel_cm < 850.0 && sample.out.eased &&
                       sample.out.status == Status::LEVELLING;
              }));
      }
      check(trial + text(": the pace kept (%.1f s against %.1f switched off)", result.seconds - 3.0,
                         off.seconds - 3.0),
            result.seconds - 3.0 <= 1.25 * (off.seconds - 3.0));
    }
  }
  // At half the slow lifts' speed the cap can slow the robot on the break: nothing is held back,
  // the 6 deg slope is level all the way up, and the crest is no worse than switched off all the
  // same.
  {
    const Kit kit = slow_lifts();
    const Ground ground = crest_of(6.0);
    Options options = driven_over(kit, 60.0);
    options.carry.crest = true;
    Options off_options = options;
    off_options.enabled_at_start = false;
    const Result result = sim::run(kit.robot, ground, options);
    const Result off = sim::run(kit.robot, ground, off_options);
    const Passage climb = passage_between(result, kit.tuning, 550.0, 850.0, options.frame_seconds);
    const RiderSwing on = rider_over(result, 880.0, 1090.0, options.frame_seconds);
    const RiderSwing none = rider_over(off, 880.0, 1090.0, options.frame_seconds);
    note(text("slow lifts at 60 cm/s over a 12 deg crest | on the climb the "
              "base %.2f deg off | rider over the crest %.2f deg at %.1f "
              "deg/s; switched off %.2f at %.1f",
              climb.peak_deg, on.peak_off_deg, on.rate_deg_per_sec, none.peak_off_deg,
              none.rate_deg_per_sec));
    check(text("at 60 cm/s: the 6 deg slope held level (%.2f deg)", climb.peak_deg),
          climb.peak_deg <= 0.4);
    check("at 60 cm/s: nothing held back for the speed on the climb",
          !any_of(result.trace, [](const Sample &sample) {
            return sample.travel_cm > 600.0 && sample.travel_cm < 850.0 && sample.out.eased;
          }));
    check(text("at 60 cm/s: the crest no worse than switched off (%.2f against "
               "%.2f deg)",
               on.peak_off_deg, none.peak_off_deg),
          on.peak_off_deg <= none.peak_off_deg + 0.1);
  }
}

// Catches: a speed cap that hears of a grade break only through two low-passes (a third of a
// second, half a span at full speed), and one that answers things that are not ground. The first
// sign of a break is read where it shows first and the drive slowed from then: the rider is turned
// more gently onto a grade than with that term off, at no lower a speed than a first sign is
// trusted with. And a start from rest, whose drive overshoots what its stick asks as it arrives,
// costs nothing (it took the scale to two thirds for a third of a second), nor does a speed that
// wanders about what is asked at a steady pace.
TEST_CASE("Level.DryRun.SpeedCapFirstSignAndStarts") {
  for (int which = 0; which < 2; ++which) {
    // (The crest rule off: the base is levelled all the way, and what the cap does for a break is
    // all there is.)
    const Kit kit = following_only(which == 0 ? slow_lifts() : quick_on_four());
    const double span = which == 0 ? 70.0 : kOnFourSpanCm;
    const Ground ground = crest_of(4.0);
    const Options options = driven_over(kit, 120.0);
    Options late = options;
    late.speed_cap.early_held_spans = 0.0;
    const Result result = sim::run(kit.robot, ground, options);
    const Result before = sim::run(kit.robot, ground, late);
    const RiderSwing on = rider_over(result, 280.0, 300.0 + span + 120.0, options.frame_seconds);
    const RiderSwing was = rider_over(before, 280.0, 300.0 + span + 120.0, options.frame_seconds);
    const Vec2d speeds = speeds_over(result, 280.0, 300.0 + span + 120.0);
    note(text("%s at 120 cm/s onto 4 deg | rider %.2f deg at %.1f deg/s; "
              "without the first sign %.2f at %.1f | least speed %.0f cm/s",
              kit.name, on.peak_off_deg, on.rate_deg_per_sec, was.peak_off_deg,
              was.rate_deg_per_sec, speeds.x()));
    check(text("%s onto 4 deg: the rider turned more gently for the first sign "
               "(%.1f against %.1f deg/s)",
               kit.name, on.rate_deg_per_sec, was.rate_deg_per_sec),
          on.rate_deg_per_sec <= was.rate_deg_per_sec - 0.3);
    check(text("%s onto 4 deg: ... and left no further off (%.2f against %.2f "
               "deg)",
               kit.name, on.peak_off_deg, was.peak_off_deg),
          on.peak_off_deg <= was.peak_off_deg + 0.02);
    check(text("%s onto 4 deg: never brought near a stand (%.0f cm/s)", kit.name, speeds.x()),
          speeds.x() >= 0.45 * 120.0);

    // Starts from rest on the flat, and the cruise after, with a little noise on the attitude.
    for (const double stick : {30.0, 60.0, 120.0}) {
      Options start = make_options(kit, 0);
      start.speed_cm_s = 0.0;
      start.max_seconds = 12.0;
      start.pitch_per_accel_deg = kBodyPitchPerAccel;
      start.drive.on = true;
      start.noise_deg = 0.02;
      start.keep_trace = true;
      start.events.push_back(make_event(3.0, Event::SET_SPEED, 0.0, stick));
      Options as_it_was = start;
      as_it_was.speed_cap.overspeed_settle_seconds = 0.0;
      as_it_was.speed_cap.overspeed_band_share = 0.0;
      as_it_was.speed_cap.overspeed_band_cm_s = 0.0;
      as_it_was.speed_cap.overspeed_gain = 2.0;
      const Result run = sim::run(kit.robot, plane(0.0, 0.0), start);
      const Result old = sim::run(kit.robot, plane(0.0, 0.0), as_it_was);
      note(text("%s, a start to %.0f cm/s | least scale %.3f; as the "
                "over-speed term was %.3f",
                kit.name, stick, run.min_speed_scale, old.min_speed_scale));
      check(text("%s, a start to %.0f cm/s and the cruise after: nothing asked "
                 "of the drive (%.3f)",
                 kit.name, stick, run.min_speed_scale),
            run.min_speed_scale >= 0.999);
      check(text("%s, a start to %.0f cm/s: (as it was, the start's overshoot "
                 "took the scale to %.2f)",
                 kit.name, stick, old.min_speed_scale),
            old.min_speed_scale <= 0.85);
    }
  }
}

// Catches: roll carried at speed by a robot that a roll correction stands on three points. Both
// drive wheels and one wheel of the rear pair on the ground, the drive wheels unequally loaded:
// braked hard there, such a robot swings about its heavier wheel (a simulator's finding; this dry
// run has no yaw and cannot show the swing, only which wheels are down when). So on this kind of
// robot roll is levelled standing and at a crawl and eased out as the speed rises: driven off
// across a 5 deg fall the roll correction is walked out within the tilt policy while the drive is
// held to the speed the roll still carried allows, from 40 cm/s on the robot is on all four wheels,
// it is on all four through a hard stop and for as long as the base is settling after, and it
// levels again standing. Roll reaches every leg of a six-wheeler: it carries roll at any speed, as
// before.
TEST_CASE("Level.DryRun.RollCarriedAtACrawlOnly") {
  const Kit kit = slow_lifts();
  const Ground fall = plane(0.0, 5.0);
  for (const bool rule : {true, false}) {
    // Levelled standing for 5 s; full stick for 7 s; the stick let go; 6 s standing.
    Options options = make_options(kit, 0);
    options.carry.three_point = rule;
    // (Roll carried up to 15 cm/s and out from 40: this case's own speeds, so that its figures do
    // not move with the rule's as built.)
    options.carry.three_point_full_cm_s = 15.0;
    options.carry.three_point_none_cm_s = 40.0;
    options.speed_cm_s = 0.0;
    options.max_seconds = 18.0;
    options.pitch_per_accel_deg = kBodyPitchPerAccel;
    options.drive.on = true;
    options.keep_trace = true;
    options.events.push_back(make_event(5.0, Event::SET_SPEED, 0.0, 120.0));
    options.events.push_back(make_event(12.0, Event::SET_SPEED, 0.0, 0.0));
    const Result result = sim::run(kit.robot, fall, options);
    expect_sound(kit, 0, result);
    // Standing before the stick; while faster than 40 cm/s; from the stick let go until half a
    // second after the robot stands; at the end.
    double standing_roll = 0.0, standing_off = 0.0, fast_roll = 0.0, stop_roll = 0.0,
           walk_rate = 0.0, fastest_with_roll = 0.0, stood_at = -1.0;
    int fast_floating = 0, stop_floating = 0;
    for (int index = 1; index < count(result.trace); ++index) {
      const Sample &sample = result.trace[index];
      const double roll = abs(sample.out.applied_deg.y());
      if (sample.seconds > 4.0 && sample.seconds < 5.0) {
        standing_roll = max(standing_roll, roll);
        standing_off = max(standing_off, inclination(sample.true_attitude_deg));
      }
      if (sample.seconds > 5.0 && sample.seconds < 12.0) {
        walk_rate = max(walk_rate, length(sample.out.rider_wanted_deg -
                                          result.trace[index - 1].out.rider_wanted_deg) /
                                       options.frame_seconds);
        if (roll > 0.5) {
          fastest_with_roll = max(fastest_with_roll, abs(sample.speed_cm_s));
        }
        if (abs(sample.speed_cm_s) > 45.0) {
          fast_roll = max(fast_roll, roll);
          fast_floating = max(fast_floating, sample.floating);
        }
      }
      if (sample.seconds >= 12.0) {
        if (stood_at < 0.0 && abs(sample.speed_cm_s) < 2.0) {
          stood_at = sample.seconds;
        }
        if (stood_at < 0.0 || sample.seconds <= stood_at + 0.2) {
          stop_roll = max(stop_roll, roll);
          stop_floating = max(stop_floating, sample.floating);
        }
      }
    }
    const char *name = rule ? "roll at a crawl only" : "(the rule off)";
    note(text("%s | standing: roll carried %.2f deg, %.2f deg off | moving "
              "over 45 cm/s: roll carried %.2f deg, %d wheels in the air; "
              "fastest with half a degree of roll carried %.0f cm/s; the "
              "wanted attitude walked at %.2f deg/s | through the stop (stood "
              "at %.2f s): roll carried %.2f deg, %d wheels in the air | at "
              "the end %.2f deg off, roll carried %.2f",
              name, standing_roll, standing_off, fast_roll, fast_floating, fastest_with_roll,
              walk_rate, stood_at, stop_roll, stop_floating, result.final_tilt_deg,
              result.trace.empty() ? 0.0 : abs(result.trace.back().out.applied_deg.y())));
    check(text("%s: standing, the fall is levelled (%.2f deg off, %.2f carried)", name,
               standing_off, standing_roll),
          standing_off <= 0.3 && standing_roll >= 4.5);
    check(text("%s: standing again at the end, levelled again (%.2f deg off)", name,
               result.final_tilt_deg),
          result.final_tilt_deg <= 0.3);
    if (rule) {
      check(text("moving faster than 45 cm/s no roll is carried (%.3f deg)", fast_roll),
            fast_roll <= 0.05);
      check_equal("... and no wheel of a pair that stands is in the air", fast_floating, 0);
      check(text("the drive is held while roll is still carried (%.0f cm/s at "
                 "most with half a degree on)",
                 fastest_with_roll),
            fastest_with_roll <= 45.0);
      check(text("the roll is walked out within the tilt policy (%.2f deg/s)", walk_rate),
            walk_rate <= kit.tuning.tilt_rate_deg_per_sec + 0.05);
      check(text("through the stop next to no roll comes back before the robot "
                 "stands (%.3f deg, from a crawl on)",
                 stop_roll),
            stop_roll <= 0.35);
      check_equal("... the robot on all its wheels throughout", stop_floating, 0);
      check("the robot reached its speed once the roll was out",
            speeds_over(result, 0.0, 1.0e6).y() >= 110.0);
      check("the roll left in the base at speed is not called being at reach",
            any_of(result.trace, [](const Sample &sample) {
              return sample.seconds > 10.0 && sample.seconds < 12.0 && sample.out.eased &&
                     sample.out.status == Status::LEVELLING;
            }));
    } else {
      check(text("(with the rule off the roll is carried at full speed: %.2f "
                 "deg, a wheel in the air)",
                 fast_roll),
            fast_roll >= 4.5 && fast_floating >= 1);
    }
  }
  // A six-wheeler, every leg of which roll reaches: nothing eased, at its full speed across the
  // fall.
  {
    const Kit six = quick_on_four();
    Options options = make_options(six, 0);
    options.speed_cm_s = 60.0;
    options.max_seconds = 10.0;
    options.keep_trace = true;
    const Result result = sim::run(six.robot, fall, options);
    check(text("quick on four at 60 cm/s across the fall: levelled (%.2f deg off)",
               result.steady_residual_deg),
          result.steady_residual_deg <= 0.3);
    check("... nothing held back for the speed",
          !any_of(result.trace, [](const Sample &sample) { return sample.out.eased; }));
  }
}

// Catches: a release that walks to the ground's attitude as the JOINTS read it. Joints that stand
// off their commands under the load make a plane of their own with no offset on at all; taken for
// ground, the walk back goes past the stance by that plane and the open-loop ramp then brings the
// base back. The release goes to the stance as the joints will stand in it: read while there were
// no offsets, at the start.
TEST_CASE("Level.DryRun.ReleaseEndsOnTheStanceOfSaggingJoints") {
  for (const Kit &kit : {slow_lifts(), drive_pairs(), six_wheel()}) {
    // Switched on where it has been standing a while (its joints settled under the load), off again
    // at 10 s.
    Options options = make_options(kit, 0);
    options.speed_cm_s = 0.0;
    options.max_seconds = 18.0;
    options.sag_cm = 0.6;
    options.keep_trace = true;
    options.enabled_at_start = false;
    Options off_options = options;
    options.events.push_back(make_event(2.0, Event::ENABLE));
    options.events.push_back(make_event(10.0, Event::DISABLE));
    const Ground ground = plane(3.0, 0.0);
    const Result result = sim::run(kit.robot, ground, options);
    const Result off = sim::run(kit.robot, ground, off_options);
    if (!check("the runs", !result.trace.empty() && !off.trace.empty())) {
      return;
    }
    const double stance = off.trace.back().true_attitude_deg.x();
    double past = 0.0, sag_deg = 0.0;
    for (const Sample &sample : result.trace) {
      sag_deg = max(sag_deg, abs(sample.out.sag_deg.x()));
      if (sample.seconds > 10.0) {
        past = max(past, abs(sample.true_attitude_deg.x()) - abs(stance));
      }
    }
    note(text("%s | the stance stands at %.2f deg on 3 deg (its joints make %.2f deg "
              "of their own); the release went %.3f deg past it and ended at %.2f",
              kit.name, stance, sag_deg, past, result.trace.back().true_attitude_deg.x()));
    expect_sound(kit, 0, result);
    check(text("%s: levelled before the release", kit.name),
          peak_tilt_between(result, kit.tuning, 8.0, 10.0) <= 0.3);
    check(text("%s: the release ends off, on the stance", kit.name),
          result.final_state == State::OFF &&
              abs(result.trace.back().true_attitude_deg.x() - stance) <= 0.02 &&
              result.final_max_offset_cm == 0.0);
    // (The drive-pairs robot's joints stand off their commands one way with no offsets on and the
    // other way levelled, the load having moved onto other legs: nothing is taken off its walk, and
    // it goes as far past as it did.)
    check(text("%s: ... without going past it (%.3f deg)", kit.name, past),
          past <= (count(kit.robot.legs) == 4 && kit.span_cm == 40.0 ? 0.15 : 0.04));
  }
}

// Catches: a carried wheel that has come down on the ground, its leg with travel left, never drawn
// up: the drive then kept at its floor for as long as the slope lasts.
TEST_CASE("Level.DryRun.CarriedWheelsAreDrawnUp") {
  const Kit kit = drive_pairs();
  for (const double cross : {5.0, 7.0}) {
    for (const double speed : {40.0, 58.0}) {
      Options options = make_options(kit, 0);
      options.speed_cm_s = speed;
      options.max_seconds = 20.0;
      options.leg_loads = true;
      options.keep_trace = true;
      const Result result = sim::run(kit.robot, sim::warp(cross, 200.0, 150.0), options);
      double scale = 0.0, floating = 0.0;
      int seen = 0;
      for (const Sample &sample : result.trace) {
        if (sample.seconds > 15.0) {
          scale += sample.out.speed_scale;
          floating += sample.floating > 1 ? 1.0 : 0.0;
          ++seen;
        }
      }
      const std::string what = text("across %.0f deg at %.0f cm/s", cross, speed);
      check(text("%s: at %.2f of its speed in the end", what, scale / max(1, seen)),
            scale >= 0.75 * seen);
      check(text("%s: on its own wheels (%.0f %% of the time not)", what,
                 100.0 * floating / max(1, seen)),
            floating <= 0.05 * seen);
    }
  }
}

// Catches: an attitude lost on the way up a crest, the correction for that slope held on the way
// down the other side, at full speed: twice as far off level as with levelling switched off.
TEST_CASE("Level.DryRun.LosesItsAttitudeOverACrest") {
  const double top = 400.0 * tan(deg_to_rad(8.0));
  const std::vector<Vec2d> crest = {Vec2d(100.0, 0.0), Vec2d(500.0, top), Vec2d(900.0, 0.0)};
  const Kit kit = six_wheel();
  const auto peak_down = [&](bool on, bool lost) {
    Options options = make_options(kit, 0);
    options.speed_cm_s = 100.0;
    options.distance_cm = 800.0;
    options.max_seconds = 20.0;
    options.keep_trace = true;
    options.enabled_at_start = on;
    if (lost) {
      options.events.push_back(make_event(3.5, Event::ATTITUDE_LOSS, 20.0));
    }
    const Result result = sim::run(kit.robot, sim::profile(crest), options);
    double peak = 0.0;
    bool said = false;
    for (const Sample &sample : result.trace) {
      if (sample.travel_cm > 560.0 && sample.travel_cm < 700.0) {
        peak = max(peak, inclination(cast<double>(sample.true_attitude_deg)));
      }
      said = said || sample.out.status == Status::ATTITUDE_LOST;
    }
    check(text("on %d, lost %d: said so %d", on, lost, said), said == (on && lost));
    return peak;
  };
  const double off = peak_down(false, false), lost = peak_down(true, true);
  check(text("on the way down %.1f deg off level at most, %.1f switched off", lost, off),
        lost <= off + 0.5);
}

// Catches: a carried wheel drawn up at the foot of a ramp, faster than its leg goes, taken out of
// the standing legs' rate: they stood nearly still, and the base went as far off as the ramp.
TEST_CASE("Level.DryRun.DrawnUpAtTheFootOfARamp") {
  const Kit kit = drive_pairs();
  for (const double hz : {16.0, 60.0, 240.0}) {
    const auto peak_at = [&](double up_deg) {
      Options options = make_options(kit, 0);
      options.frame_seconds = 1.0 / hz;
      options.speed_cm_s = 40.0;
      options.max_seconds = 16.0;
      options.leg_loads = true;
      options.keep_trace = true;
      const double foot = -200.0 * tan(deg_to_rad(5.0));
      const std::vector<Vec2d> ramp = {Vec2d(100.0, 0.0), Vec2d(300.0, foot),
                                       Vec2d(1100.0, foot + 800.0 * tan(deg_to_rad(up_deg)))};
      const Result result = sim::run(kit.robot, sim::profile(ramp), options);
      double peak = 0.0;
      for (const Sample &sample : result.trace) {
        peak = max(peak, sample.seconds > 2.0 ? inclination(cast<double>(sample.true_attitude_deg))
                                              : 0.0);
      }
      return peak;
    };
    const double peak = peak_at(8.0);
    check(text("5 deg down, then 8 up, %.0f Hz: %.1f deg off level at most", hz, peak), peak < 4.0);
  }
}

// Catches: a leg the robot stands on from the start, higher than the others, taken for a carried
// one that bears, and drawn up from under it.
TEST_CASE("Level.DryRun.StandsOnWhatBearsFromTheStart") {
  for (const double step : {5.0, -8.0}) {
    for (const double edge : {22.0, -22.0}) {
      Kit kit = six_wheel();
      for (int leg = 0; leg < count(kit.robot.legs); ++leg) {
        const bool past = kit.robot.legs[leg].xy.x() > edge;
        kit.robot.legs[leg].stance_z += 0.5 * (past ? step : -step);
      }
      Options options = make_options(kit, 0);
      options.speed_cm_s = 0.0;
      options.max_seconds = 8.0;
      options.leg_loads = true;
      options.enabled_at_start = false;
      options.events.push_back(make_event(1.0, Event::ENABLE));
      options.keep_trace = true;
      const Result result = sim::run(
          kit.robot, [&](double x, double) { return step * clamp((x - edge) / 3.0, 0.0, 1.0); },
          options);
      double peak = 0.0;
      for (const Sample &sample : result.trace) {
        peak = max(peak, sample.seconds > 1.0 ? inclination(cast<double>(sample.true_attitude_deg))
                                              : 0.0);
      }
      check(text("astride %+.0f cm at %+.0f: switched on, %.2f deg off level at most", step, edge,
                 peak),
            peak < 0.3);
    }
  }
}

// Catches: those wheels taken for carried ones as the robot drives off, its load not believed while
// it rocks: drawn up from under it, over 1 deg of tilt for the rest of the run and the drive at its
// slowest.
TEST_CASE("Level.DryRun.StandsOnThemAsItDrivesOff") {
  for (const double cross : {3.0, -7.0}) {
    for (const double grade : {0.0, 5.0}) {
      Options options;
      options.frame_seconds = 1.0 / 60.0;
      options.speed_cm_s = 0.0;
      options.max_seconds = 22.0;
      options.leg_loads = true;
      options.sag_cm = 0.2;
      options.keep_trace = true;
      DryEvent back = make_event(5.0, Event::FOLD_ADOPT, 0.5);
      back.cold = true;
      options.events.push_back(back);
      DryEvent off = make_event(8.0, Event::SET_SPEED);
      off.value = 60.0;
      options.events.push_back(off);
      options.pitch_per_accel_deg = 0.0026;
      const Result result =
          sim::run(sim::make_six_wheel_robot(), sim::plane(grade, cross), options);
      double peak = 0.0;
      for (const Sample &sample : result.trace) {
        peak = max(peak, sample.seconds > 8.0 ? inclination(cast<double>(sample.true_attitude_deg))
                                              : 0.0);
      }
      check(text("grade %+.0f, cross fall %+.0f: driven off from a cold hand-back, %.2f deg off "
                 "level at most",
                 grade, cross, peak),
            peak < 1.0);
    }
  }
}

// Catches: a carried pair kept clear on a cross fall by its own half track alone: the pair that
// stands is on one wheel too, and what that takes for pitch lowers the carried one as much again.
TEST_CASE("Level.DryRun.CarriedPairOnACrossFall") {
  for (const double cross : {-5.0, 7.0}) {
    for (const double grade : {-6.0, 0.0, 6.0}) {
      sim::Robot robot = sim::make_two_drive_pairs_robot();
      robot.stance_rests = true;
      Options options;
      options.frame_seconds = 1.0 / 30.0;
      options.speed_cm_s = 50.0;
      options.max_seconds = 20.0;
      const Result result = sim::run(robot, sim::plane(grade, cross), options);
      check(text("grade %+.0f, cross fall %+.0f: the carried pair touched for %.1f s at a time",
                 grade, cross, result.longest_carried_touch_seconds),
            result.longest_carried_touch_seconds < 1.0);
    }
  }
}

// Catches: an attitude that comes back while the correction is given up for want of it, the ground
// steered for the one from before: read as a divergence, and the base given up for good.
TEST_CASE("Level.DryRun.AttitudeBackOnItsWayOut") {
  const double top = 400.0 * tan(deg_to_rad(8.0));
  const std::vector<Vec2d> crest = {Vec2d(100.0, 0.0), Vec2d(500.0, top), Vec2d(900.0, 0.0),
                                    Vec2d(1500.0, 0.0)};
  const Kit kit = six_wheel();
  for (const double lost_at : {6.0, 7.0, 8.0}) {
    for (const double lost_for : {2.5, 3.0, 3.5, 4.0}) {
      Options options = make_options(kit, 0);
      options.speed_cm_s = 60.0;
      options.max_seconds = 25.0;
      options.events.push_back(make_event(lost_at, Event::ATTITUDE_LOSS, lost_for));
      const Result result = sim::run(kit.robot, sim::profile(crest), options);
      check_not(text("lost at %.0f s for %.1f: no divergence", lost_at, lost_for),
                result.ever_faulted);
    }
  }
}

// Catches: a jogged linkage read as ground by the law. The centre legs' height jogged up and down
// under a robot levelled on a 6 deg grade, standing on its centre and rear legs: with who stands
// judged from the ground the stance rests on (as a plant gives it by the robot's centre of mass)
// the base stays within a quarter of a degree and the rider with it; judged from the lowest wheels
// in the chassis' frame the centre legs read as lifted, the base goes two degrees off and the seat
// adds as much again at the rider.
TEST_CASE("Level.DryRun.JoggedLegsAreNotGround") {
  for (const double cm : {3.0, -3.0}) {
    double rider[2] = {0.0, 0.0}, base[2] = {0.0, 0.0};
    for (int which = 0; which < 2; ++which) {
      Kit kit = quick_on_four();
      kit.robot.stance_rests = which == 0;
      Options options = make_options(kit, 0);
      options.speed_cm_s = 0.0;
      options.max_seconds = 14.0;
      options.keep_trace = true;
      for (const int leg : {2, 3}) {
        options.events.push_back(make_event(6.0, Event::STANCE_RAMP, 1.5, cm, leg));
        options.events.push_back(make_event(7.5, Event::STANCE_RAMP, 1.5, -cm, leg));
      }
      const Result result = sim::run(kit.robot, plane(6.0, 0.0), options);
      for (const Sample &sample : result.trace) {
        if (sample.seconds >= 5.9 && sample.seconds <= 11.0) {
          rider[which] = max(rider[which], abs(sample.rider_deg.x()));
          base[which] = max(base[which], abs(sample.true_attitude_deg.x()));
        }
      }
      if (which == 0) {
        expect_sound(kit, 0, result);
        check(text("centre legs jogged %+.0f cm on 6 deg: level again after", cm),
              result.final_rider_tilt_deg <= 0.3);
      }
    }
    note(text("centre legs jogged %+.0f cm on 6 deg | the base %.2f deg off, "
              "the rider %.2f; with the lowest wheels taken for the ground: "
              "%.2f and %.2f",
              cm, base[0], rider[0], base[1], rider[1]));
    check(text("centre legs jogged %+.0f cm: the base stays level (%.2f deg)", cm, base[0]),
          base[0] <= 0.5);
    check(text("centre legs jogged %+.0f cm: the rider no further off than the "
               "base (%.2f against %.2f deg)",
               cm, rider[0], base[0]),
          rider[0] <= base[0] + 0.1);
    check(text("centre legs jogged %+.0f cm: (with the lowest wheels taken for "
               "the ground the rider goes %.2f deg off)",
               cm, rider[1]),
          rider[1] >= 2.0);
  }
}

// Catches: carried wheels brought down onto the ground by a jog of the legs the robot stands on. A
// robot levelled across a 6 deg fall (and on a 6 deg grade), standing on its centre and rear legs
// with its front pair carried 12 cm clear, its centre legs' height jogged up 9 cm at a jog's real
// rate (6 cm/s) and back. The correction that holds the base level against the lean of the jogged
// stance is a plane, and a carried leg given that plane with the rest is let down by twice what the
// centre legs were raised: from 6 cm of the jog on the front wheels are on the ground, the robot
// stands on its front and rear pairs, every leg counts as standing through the change, the centre
// legs (jogged to the top of their travel) cannot follow the plane, the allocation cuts the WHOLE
// correction to what they can, and the base goes off by degrees of the cross fall it was holding (a
// simulator's finding, at a jog's real rate; at a slower jog, 3 cm, nothing). A carried leg is held
// clear by what the ground of the stance has risen under it: it stays carried, and the robot on the
// legs it stood on. And the jog itself is followed on the frame it moves: what a baseline turned
// the stance's own lean by is known, and left to the ground estimate's low-pass the base swung at
// the turn of the jog by twice the filter's lag (0.7 to 1.1 deg here).
TEST_CASE("Level.DryRun.JoggedFarCarriedLegsStayCarried") {
  struct Trial {
    const char *name;
    Vec2d ground_deg;
    double jog_cm;
  };
  // (Nose up on the grade the carried pair, at the top of its travel, has 5 cm over the ground to
  // begin with and the chassis comes down by half the jog: the jog there is one that leaves it
  // clear.)
  const Trial cases[3] = {{"across a 6 deg fall", Vec2d(0.0, 6.0), 9.0},
                          {"nose down on a 6 deg grade", Vec2d(-6.0, 0.0), 9.0},
                          {"nose up on a 6 deg grade", Vec2d(6.0, 0.0), 5.0}};
  for (const Trial &trial : cases) {
    for (int rate = 0; rate < 3; ++rate) {
      Kit kit = quick_on_four();
      kit.robot.stance_rests = true;
      Options options = make_options(kit, rate);
      options.speed_cm_s = 0.0;
      options.max_seconds = 16.0;
      options.keep_trace = true;
      for (const int leg : {2, 3}) {
        options.events.push_back(
            make_event(6.0, Event::STANCE_RAMP, trial.jog_cm / 6.0, trial.jog_cm, leg));
        options.events.push_back(
            make_event(7.5, Event::STANCE_RAMP, trial.jog_cm / 6.0, -trial.jog_cm, leg));
      }
      const Result result =
          sim::run(kit.robot, plane(trial.ground_deg.x(), trial.ground_deg.y()), options);
      double base = 0.0, rider = 0.0, least_share = 1.0, let_down_cm = 0.0;
      double front_before[2] = {0.0, 0.0};
      int front_down = 0;
      for (const Sample &sample : result.trace) {
        if (sample.seconds < 5.9) {
          front_before[0] = sample.command_z[0];
          front_before[1] = sample.command_z[1];
        }
        if (sample.seconds >= 5.9 && sample.seconds <= 11.0) {
          base = max(base, inclination(sample.true_attitude_deg));
          rider = max(rider, inclination(sample.rider_deg - sample.rider_reference_deg));
          least_share = min(least_share, sample.out.fraction);
          // How far under where it was carried either front wheel is told to be.
          let_down_cm = max3(let_down_cm, front_before[0] - sample.command_z[0],
                             front_before[1] - sample.command_z[1]);
          front_down += sample.touching > 4 ? 1 : 0;
        }
      }
      const std::string say = text("%s, %s, centre legs jogged +%.0f cm at 6 cm/s and back",
                                   trial.name, kFrameNames[rate], trial.jog_cm);
      note(text("%s | the base %.2f deg off, the rider %.2f; the least share of the "
                "correction given %.2f; the carried pair let down %.2f cm at most; "
                "frames with more than four wheels down %d; residual %.2f deg",
                say, base, rider, least_share, let_down_cm, front_down,
                result.final_rider_tilt_deg));
      check(text("%s: the run is sound", say), result.completed && result.unstable_frames == 0);
      check(text("%s: the base stays level (%.2f deg)", say, base), base <= 0.6);
      check(text("%s: the rider with it (%.2f deg)", say, rider), rider <= 0.7);
      check(text("%s: the carried pair is not let down with the plane (%.2f cm)", say, let_down_cm),
            let_down_cm <= 1.0);
      check(text("%s: the carried pair is never set down (%d frames)", say, front_down),
            front_down == 0);
      check(text("%s: the correction is never cut (%.2f of it at least)", say, least_share),
            least_share >= 1.0);
      check(text("%s: level again after (%.2f deg)", say, result.final_rider_tilt_deg),
            result.final_rider_tilt_deg <= 0.3);
    }
  }
}

// Catches: a roll the robot has DECIDED not to carry held against the tilt policy's bound. Across a
// 5 deg fall with a roll preferred the other way, 7.5 deg of roll correction would hold the
// reference and the roll limit is 6: standing, the robot is at reach, 1.5 deg short. Driven off at
// a speed at which a three-point robot carries no roll, all 7.5 deg is left in the base. Where the
// base is wanted was bounded to the policy's 5 deg off the reference, as it is for what the LEGS
// leave; the base then stood 2.5 deg from where it was wanted for as long as the fall lasted, an
// error no leg may close, and the speed cap slowed for it (a simulator's finding, on 6 deg with 8
// wanted: a quarter of the stick across the whole cross fall, and the course timed out). What the
// speed leaves in the base is added whole to where the legs' reach has it wanted, and is not called
// being past reach.
TEST_CASE("Level.DryRun.RollEasedForTheSpeedIsNotPastReach") {
  const Kit kit = slow_lifts();
  const Ground fall = plane(0.0, 5.0);
  // Which way the fall rolls the base, standing with the assist's reference level.
  Vec2d ground_deg = Vec2d{};
  {
    Options options = make_options(kit, 0);
    options.speed_cm_s = 0.0;
    options.max_seconds = 4.0;
    options.keep_trace = true;
    const Result result = sim::run(kit.robot, fall, options);
    if (!check("(a standing run with a trace)", !result.trace.empty())) {
      return;
    }
    ground_deg = cast<double>(result.trace.back().out.ground_deg);
  }
  if (!check(text("(the fall reads as 5 deg of roll: %.2f)", ground_deg.y()),
             abs(abs(ground_deg.y()) - 5.0) <= 0.3)) {
    return;
  }
  // A roll preferred 2.5 deg the other way: 7.5 deg of correction wanted, 6 to be had.
  Options options = make_options(kit, 0);
  options.tuning.level_reference_deg = Vec2(0.0, -2.5 * sign(ground_deg.y()));
  options.speed_cm_s = 0.0;
  options.max_seconds = 17.0;
  options.pitch_per_accel_deg = kBodyPitchPerAccel;
  options.drive.on = true;
  options.keep_trace = true;
  options.events.push_back(make_event(5.0, Event::SET_SPEED, 0.0, 120.0));
  const Result result = sim::run(kit.robot, fall, options);
  double standing_roll = 0.0, cruise_scale = 1.0, cruise_speed = 0.0, cruise_roll = 0.0,
         cruise_error = 0.0;
  bool standing_at_reach = false, cruise_past_reach = false;
  for (const Sample &sample : result.trace) {
    if (sample.seconds > 4.0 && sample.seconds < 5.0) {
      standing_roll = max(standing_roll, abs(sample.out.applied_deg.y()));
      standing_at_reach = standing_at_reach || sample.out.status == Status::AT_REACH;
    }
    if (sample.seconds > 12.0) {
      cruise_scale = min(cruise_scale, sample.out.speed_scale);
      cruise_speed = max(cruise_speed, abs(sample.speed_cm_s));
      cruise_roll = max(cruise_roll, abs(sample.out.applied_deg.y()));
      cruise_error = max(cruise_error, sample.out.error_deg);
      cruise_past_reach = cruise_past_reach || sample.out.status == Status::PAST_REACH;
    }
  }
  note(text("standing: roll carried %.2f deg, at reach %d | from 7 s after the "
            "stick: least scale %.3f, top speed %.0f cm/s, roll carried %.2f "
            "deg, past reach %d",
            standing_roll, standing_at_reach ? 1 : 0, cruise_scale, cruise_speed, cruise_roll,
            cruise_past_reach ? 1 : 0));
  check(text("standing: all of the roll limit is carried and the robot is at "
             "reach (%.2f deg)",
             standing_roll),
        standing_roll >= 5.8 && standing_at_reach);
  check(text("at speed the roll is out (%.2f deg carried)", cruise_roll), cruise_roll <= 0.05);
  check(text("... the drive is not held for it (least scale %.3f)", cruise_scale),
        cruise_scale >= 0.95);
  check(text("... the robot at its speed (%.0f cm/s)", cruise_speed), cruise_speed >= 110.0);
  check_not("... and that is not called being past reach", cruise_past_reach);
  // (Where the base is wanted is where the roll left in it has it: a wanted attitude held to the
  // tilt policy's bound would stand 2.5 deg from the base for as long as the fall lasts, an error
  // no leg may close.)
  check(text("... the base is where it is wanted (%.2f deg from it at most)", cruise_error),
        cruise_error <= 0.5);
}

// Catches: a drive slowed for a turn of the ground that no leg is answering. At a speed at which a
// three-point robot carries no roll, a cross fall that comes on under it turns the ground in roll
// faster than its lifts could follow; the speed cap, which slows the robot to the speed at which
// the legs can follow the ground, slowed it to a crawl for a roll it had decided not to follow at
// all (the simulator: full stick over a course whose cross fall comes and goes, down to a fifth of
// the stick for ten seconds). With the roll out, neither the ground's turning in roll nor the roll
// it leaves between the base and where it is wanted asks anything of the drive; nor is a fall of
// more than the tilt policy's bound, left in the base that way, counted as past reach on a tick the
// allocation is cut (the drive put on the scale's floor). At a walk the roll is carried onto the
// fall as before.
TEST_CASE("Level.DryRun.NoSpeedCapForARollThatIsNotCarried") {
  const Kit kit = slow_lifts();
  // Flat for 6 m; then a 6 deg cross fall comes on over 60 cm (faster than these lifts turn the
  // roll at any speed over a crawl) and stays.
  const Ground course = [](double x, double y) {
    const double share = x < 600.0 ? 0.0 : x < 660.0 ? (x - 600.0) / 60.0 : 1.0;
    return y * tan(deg_to_rad(6.0)) * share;
  };
  double least_scale[2] = {1.0, 1.0};
  double roll_carried[2] = {0.0, 0.0};
  const double sticks[2] = {120.0, 40.0};
  for (int which = 0; which < 2; ++which) {
    Options options = make_options(kit, 0);
    options.speed_cm_s = 0.0;
    options.max_seconds = 40.0;
    options.distance_cm = 1200.0;
    options.pitch_per_accel_deg = kBodyPitchPerAccel;
    options.drive.on = true;
    options.keep_trace = true;
    options.events.push_back(make_event(2.0, Event::SET_SPEED, 0.0, sticks[which]));
    const Result result = sim::run(kit.robot, course, options);
    check(text("at %.0f cm/s: driven to its end", sticks[which]),
          result.travel_cm >= options.distance_cm);
    for (const Sample &sample : result.trace) {
      // From a span before the fall to two after it is whole.
      if (sample.travel_cm > 540.0 && sample.travel_cm < 800.0) {
        least_scale[which] = min(least_scale[which], sample.out.speed_scale);
        roll_carried[which] = max(roll_carried[which], abs(sample.out.applied_deg.y()));
      }
    }
  }
  note(text("a 6 deg cross fall coming on over 60 cm | at 120 cm/s: least "
            "scale %.3f, roll carried %.2f deg | at 40 cm/s: least scale %.3f, "
            "roll carried %.2f deg",
            least_scale[0], roll_carried[0], least_scale[1], roll_carried[1]));
  check(text("at 120 cm/s no roll is carried onto the fall (%.2f deg)", roll_carried[0]),
        roll_carried[0] <= 0.05);
  check(text("... and the drive is not slowed for the fall's coming on (least "
             "scale %.3f)",
             least_scale[0]),
        least_scale[0] >= 0.95);
  check(text("at 40 cm/s the roll is carried onto the fall (%.2f deg)", roll_carried[1]),
        roll_carried[1] >= 5.0);
}
