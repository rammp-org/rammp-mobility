// The level assist's kinematic dry run (rammp_level_sim/dry_run.hpp) on a robot of the RAMMP Gen1's
// SHAPE, at its own rates: two drive wheels that each move alone, a rear pair and a front pair that
// each move as one and that roll does not reach, a centre of mass between the drive wheels and the
// rear pair, and stances that do not stand level in the chassis' own frame. What the six-wheeled
// robot's dry runs settled is tried again here for this shape before anything is built on it: which
// legs carry (in the stance that carries the front pair clear, with every wheel down, and with
// every wheel down but the front pair raised), the three-point stance a roll correction leaves it
// on (one wheel of the rear pair off the ground), the slower rear lift, the frame's clearance, a
// take-over and its hand-back, and a simulator that steps on its own thread.
//
// The figures are the public robot's (mujoco/rammp_gen1 in the simulator's repository), rounded:
// where its wheels are, how far and how fast each lift moves them, where its frame is. Heights are
// from the ground it stands on with every lift at zero.
//
// Beside each test is what it must catch. Each run also logs one line of its figures.

#include "check.hpp"

#include "rammp_level/allocate.hpp"
#include "rammp_level/law.hpp"
#include "rammp_level/types.hpp"
#include "rammp_level_sim/dry_run.hpp"

using namespace rammp;
using namespace rammp::test;

namespace {
using namespace rammp::level;
using namespace rammp::level::sim;

/** The stances the robot is driven in. */
enum class Stance : std::uint8_t {
  /** The front pair carried clear, the drive wheels let down for ground clearance: it stands on its
   *  drive wheels and its rear pair, a degree and a half nose up. */
  OUTDOOR,
  /** Every lift at zero: every wheel down, the rear pair lowest. */
  ALL_DOWN,
  /** Every lift at zero but the front pair's, which is raised. */
  ALL_DOWN_FRONT_UP
};

const char *stance_name(Stance stance) {
  switch (stance) {
  case Stance::OUTDOOR:
    return "outdoor stance";
  case Stance::ALL_DOWN:
    return "every wheel down";
  default:
    return "every wheel down, the front raised";
  }
}

/** Legs: 0 drive -Y, 1 drive +Y, 2 the rear pair, 3 the front pair. */
constexpr int kDriveMinusY = 0;
constexpr int kDrivePlusY = 1;
constexpr int kRearPair = 2;
constexpr int kFrontPair = 3;

constexpr double kDriveX = 48.6;
constexpr double kDriveHalfTrack = 30.4;
constexpr double kDriveRadius = 18.4;
constexpr double kRearX = -24.1;
constexpr double kRearHalfTrack = 10.9;
constexpr double kRearRadius = 10.1;
constexpr double kFrontX = 78.7;
constexpr double kFrontHalfTrack = 17.9;
constexpr double kFrontRadius = 7.7;
/** With its lift at zero the rear pair's wheels are this far below the others' (cm). */
constexpr double kRearAtZero = -3.26;
/** The frame's underside over the ground with every lift at zero (cm). */
constexpr double kFrameUnderside = 4.97;

Robot make_robot(Stance stance) {
  // How far each support's wheels are from where its lift's zero has them (cm, up positive).
  const double drive = stance == Stance::OUTDOOR ? -4.97 : 0.0;
  const double front = stance == Stance::ALL_DOWN ? 0.0 : 5.03;
  Robot robot;
  for (const double side : {-1.0, 1.0}) {
    RobotLeg &leg = robot.legs.emplace_back();
    leg.xy = Vec2d(kDriveX, side * kDriveHalfTrack);
    leg.radius_cm = kDriveRadius;
    leg.stance_z = kDriveRadius + drive;
    leg.min_z = kDriveRadius - 22.1;
    leg.max_z = kDriveRadius + 22.9;
    // 18 deg/s on a 32 cm swing arm.
    leg.max_rate_cm_s = 10.0;
    leg.max_accel_cm_s2 = 60.0;
  }
  {
    RobotLeg &leg = robot.legs.emplace_back();
    leg.xy = Vec2d(kRearX, 0.0);
    leg.pair_half_track_cm = kRearHalfTrack;
    leg.radius_cm = kRearRadius;
    leg.stance_z = kRearRadius + kRearAtZero;
    leg.min_z = kRearRadius - 14.9;
    leg.max_z = kRearRadius + 4.9;
    // 26 deg/s through a linkage that gives about a quarter of a centimetre a degree.
    leg.max_rate_cm_s = 6.0;
    leg.max_accel_cm_s2 = 60.0;
    leg.roll = false;
  }
  {
    RobotLeg &leg = robot.legs.emplace_back();
    leg.xy = Vec2d(kFrontX, 0.0);
    leg.pair_half_track_cm = kFrontHalfTrack;
    leg.radius_cm = kFrontRadius;
    leg.stance_z = kFrontRadius + front;
    leg.min_z = kFrontRadius - 15.2;
    leg.max_z = kFrontRadius + 14.4;
    // 30 deg/s on a 21 cm arm.
    leg.max_rate_cm_s = 11.0;
    leg.max_accel_cm_s2 = 60.0;
    leg.roll = false;
  }
  robot.centre_of_mass = Vec3d(30.8, 0.0, 39.0);
  for (const double x : {-5.0, 59.6}) {
    for (const double y : {-16.5, 16.5}) {
      ClearancePoint &point = robot.points.emplace_back();
      point.xy = Vec2(x, y);
      point.underside_z = kFrameUnderside;
      point.min_cm = 4.0;
    }
  }
  // Its stance does not stand level in its own frame: who stands is judged from the ground it rests
  // on.
  robot.stance_rests = true;
  return robot;
}

/** The tuning the public pawn is authored with. */
Tuning make_tuning() {
  Tuning tuning;
  tuning.max_correction_deg = Vec2(10.0, 6.0);
  tuning.max_correction_rate_deg_per_sec = 8.0;
  tuning.integral_max_deg = 4.0;
  tuning.min_belly_clearance_cm = 4.0;
  return tuning;
}

const double kFrameSeconds[3] = {1.0 / 16.0, 1.0 / 30.0, 1.0 / 60.0};
const char *const kFrameNames[3] = {"16 fps", "30 fps", "60 fps"};

Options make_options(int rate) {
  Options options;
  options.tuning = make_tuning();
  options.frame_seconds = kFrameSeconds[rate];
  options.speed_cm_s = 0.0;
  options.max_seconds = 40.0;
  options.keep_trace = true;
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

double rise(double length_cm, double deg) { return length_cm * tan(deg_to_rad(deg)); }

/** One line of a run's figures. */
void report(const std::string &trial, int rate, const Result &result) {
  note(text("%s | %s | steady %.2f deg | peak %.2f deg | lag %.2f s | wanted %.2f "
            "deg/s %.2f deg/s2 | true %.2f deg/s | floating %.2f s | at reach %.2f "
            "s, reach left %.2f | correction %.2f deg | scale >= %.2f | least %.1f "
            "mean %.1f cm/s | %.1f s",
            trial, kFrameNames[rate], result.steady_residual_deg, result.peak_tilt_deg,
            result.longest_off_level_seconds, result.max_wanted_rate_deg_per_sec,
            result.max_wanted_accel_deg_per_sec2, result.max_true_rate_deg_per_sec,
            result.floating_seconds, result.seconds_at_reach, result.min_reach_left,
            result.max_correction_deg, result.min_speed_scale, result.min_speed_cm_s,
            result.mean_speed_cm_s, result.seconds));
}

/** What holds for every run that goes well. */
void expect_sound(const std::string &trial, const Result &result, const Tuning &tuning) {
  check_equal(trial + ": every pose a stable rest", result.unstable_frames, 0);
  check_not(trial + ": no fault", result.ever_faulted);
  check(trial + ": the wanted attitude within its rate",
        result.max_wanted_rate_deg_per_sec <= tuning.tilt_rate_deg_per_sec + 1.0e-3);
  check(trial + ": the wanted attitude within its acceleration",
        result.max_wanted_accel_deg_per_sec2 <=
            tuning.tilt_accel_deg_per_sec2 + slack(1.0e-3, kCoarseAccel));
  check(trial + ": the speed scale never under its floor",
        result.min_speed_scale >= tuning.min_speed_scale - 1.0e-9);
}

/** The most the base was off level (deg), and the most bottoms that touched, between two travels
 * (cm). */
struct Passage {
  double peak_deg = 0.0;
  double rate_deg_per_sec = 0.0;
  double least_scale = 1.0;
  double mean_speed_cm_s = 0.0;
  double least_speed_cm_s = 1.0e6;
  int most_touching = 0;
  int least_touching = 100;
};

Passage passage_between(const Result &result, const Tuning &tuning, double from_cm, double to_cm,
                        double tick_seconds) {
  Passage out;
  int total = 0;
  const int window = max(1, round_to_int(0.3 / tick_seconds));
  for (int index = 0; index < count(result.trace); ++index) {
    const Sample &sample = result.trace[index];
    if (sample.travel_cm < from_cm || sample.travel_cm > to_cm) {
      continue;
    }
    out.peak_deg = max(out.peak_deg, inclination(sample.true_attitude_deg -
                                                 cast<double>(tuning.level_reference_deg)));
    out.least_scale = min(out.least_scale, sample.out.speed_scale);
    out.mean_speed_cm_s += sample.speed_cm_s;
    out.least_speed_cm_s = min(out.least_speed_cm_s, sample.speed_cm_s);
    out.most_touching = max(out.most_touching, sample.touching);
    out.least_touching = min(out.least_touching, sample.touching);
    ++total;
    if (index >= window) {
      out.rate_deg_per_sec =
          max(out.rate_deg_per_sec,
              length(sample.true_attitude_deg - result.trace[index - window].true_attitude_deg) /
                  (window * tick_seconds));
    }
  }
  out.mean_speed_cm_s = total > 0 ? out.mean_speed_cm_s / total : 0.0;
  return out;
}

/** The same between two times (s). */
double peak_between(const Result &result, const Tuning &tuning, double from_seconds,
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

/** Each wheel's contact point at the stance (chassis frame, cm), the pairs' two wheels each. */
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
} // namespace

// Catches: who stands judged from the lowest wheel in the chassis' own frame (this robot's stances
// do not stand level in it: the rear pair then reads as off the ground in the one, and as the only
// leg down in the other), so that the integral never runs and what the joints sag by under the load
// is left in the rider's attitude; and a stance that stands a degree and a half nose up on the flat
// left so with the switch on.
TEST_CASE("Level.Gen1Shape.LevelOnTheLegsThatCarry") {

  for (const Stance stance : {Stance::OUTDOOR, Stance::ALL_DOWN, Stance::ALL_DOWN_FRONT_UP}) {
    const Robot robot = make_robot(stance);
    // Where it rests on the flat, by the rest solve: which wheels touch, and how far off level its
    // stance stands.
    RestPose rest;
    check(text("%s: a rest on the flat", stance_name(stance)),
          solve_rest(stance_bottoms(robot), plane(0.0, 0.0), Vec2d{}, 0.0, robot.centre_of_mass,
                     nullptr, rest));
    note(text("%s | on the flat it stands %.2f deg nose up; gaps (cm): drive "
              "%.2f %.2f, rear %.2f %.2f, front %.2f %.2f",
              stance_name(stance), rest.attitude_deg.x(), rest.gap_cm[0], rest.gap_cm[1],
              rest.gap_cm[2], rest.gap_cm[3], rest.gap_cm[4], rest.gap_cm[5]));

    // The law's own count of who stands, from the flat ground the stance rests on, is the rest
    // solve's.
    {
      FixedVector<LegReach, 8> legs;
      for (const RobotLeg &leg : robot.legs) {
        LegReach &reach = legs.emplace_back();
        reach.xy = cast<Real>(leg.xy);
        reach.base_z = reach.measured_z = leg.stance_z;
        reach.min_z = leg.min_z;
        reach.max_z = leg.max_z;
        reach.radius_cm = leg.radius_cm;
        reach.roll = leg.roll;
      }
      const Real half_tracks[4] = {0.0, 0.0, kRearHalfTrack, kFrontHalfTrack};
      check(text("%s: the ground it rests on is found", stance_name(stance)),
            stance_ground(legs, half_tracks, cast<Real>(xy(robot.centre_of_mass))));
      support_mask(legs, std::span<const bool>(), make_tuning());
      for (int leg = 0; leg < 4; ++leg) {
        const double gap_cm = leg == kDriveMinusY  ? rest.gap_cm[0]
                              : leg == kDrivePlusY ? rest.gap_cm[1]
                              : leg == kRearPair   ? rest.gap_cm[2]
                                                   : rest.gap_cm[4];
        check_equal(text("%s: leg %d's clearance over the ground it rests on "
                         "is the rest solve's gap",
                         stance_name(stance), leg),
                    legs[leg].baseline_clearance_cm, gap_cm, 0.02);
        check_equal(text("%s: leg %d carries when it touches", stance_name(stance), leg),
                    legs[leg].carry_share >= 0.99, gap_cm <= 0.01);
      }
      int standing = 0;
      for (const LegReach &leg : legs) {
        standing += leg.support ? 1 : 0;
      }
      check(text("%s: three legs or more stand, so the integral may run (%d)", stance_name(stance),
                 standing),
            standing >= kMinSupportForIntegral);
    }

    // The outdoor stance is the one it is driven in on slopes: its frame is 10 cm off the ground.
    // The others carry the frame at 5 cm, which is all but what must be kept: they are tried on
    // what they can level, and on a slope past it, where the base must be left the rest without
    // hunting or a fault.
    const bool outdoor = stance == Stance::OUTDOOR;
    const std::vector<Vec2d> grounds =
        outdoor ? std::vector<Vec2d>{Vec2d(0.0, 0.0), Vec2d(4.0, 0.0), Vec2d(-4.0, 0.0),
                                     Vec2d(0.0, 4.0), Vec2d(3.0, -3.0)}
                : std::vector<Vec2d>{Vec2d(0.0, 0.0), Vec2d(1.0, 0.0), Vec2d(-1.0, 0.0),
                                     Vec2d(0.0, 1.0), Vec2d(4.0, 0.0), Vec2d(-4.0, 0.0),
                                     Vec2d(0.0, 4.0)};
    for (const Vec2d &ground_deg : grounds) {
      for (int rate = 0; rate < 3; ++rate) {
        // Parked, the switch thrown after a second; in the outdoor stance, with joints that give
        // under the load.
        Options options = make_options(rate);
        options.enabled_at_start = false;
        options.sag_cm = outdoor ? 0.8 : 0.0;
        options.max_seconds = 20.0;
        options.events.push_back(make_event(1.0, Event::ENABLE));
        Options off_options = options;
        off_options.events.clear();
        const Result off = sim::run(robot, plane(ground_deg.x(), ground_deg.y()), off_options);
        const Result result = sim::run(robot, plane(ground_deg.x(), ground_deg.y()), options);
        const std::string trial = text("%s, parked on (%.0f, %.0f) deg, %s", stance_name(stance),
                                       ground_deg.x(), ground_deg.y(), kFrameNames[rate]);
        report(trial, rate, result);
        expect_sound(trial, result, options.tuning);
        const bool at_reach =
            result.final_status == Status::AT_REACH || result.final_status == Status::PAST_REACH;
        check(trial + text(": still at the end (%.2f deg, legs %.3f cm)",
                           result.steady_tilt_range_deg, result.steady_leg_range_cm),
              result.steady_tilt_range_deg <= 0.05 && result.steady_leg_range_cm <= 0.05);
        check(trial + text(": brought there within the rider's tilt rate (%.2f deg/s)",
                           result.max_true_rate_deg_per_sec),
              result.max_true_rate_deg_per_sec <= 4.0);
        if (outdoor || !at_reach) {
          check(trial + text(": level, what the joints sag by trimmed out (%.2f deg)",
                             result.steady_residual_deg),
                result.steady_residual_deg <= 0.2);
          check_equal(trial + ": at rest at the end", static_cast<int>(result.final_status),
                      static_cast<int>(Status::SETTLED));
        } else {
          // Past what the low frame allows: said, and the base no further off than with the switch
          // off.
          check(trial + text(": at reach, the base no further off than switched "
                             "off (%.2f against %.2f deg)",
                             result.final_tilt_deg, off.final_tilt_deg),
                result.final_tilt_deg <= off.final_tilt_deg + 0.05);
          check(trial + ": and what stops it is named",
                !result.trace.empty() && result.trace.back().out.reach_limit != ReachLimit::NONE);
        }
      }
    }
  }
}

// Catches: a roll correction given to a pair that roll does not reach; a base left tilted, or
// hunting, on the three points a roll correction puts it on (both drive wheels and one wheel of the
// rear pair, the other in the air); a drive wheel off the ground there; and a cross slope past the
// roll allowed taken for a fault. And roll carried at speed: on three points this kind of robot
// swings about its heavier drive wheel when it is braked, the further the faster it was going, so
// roll is levelled up to a walk (CarryTuning's three-point rule) and driven faster than that the
// robot is on all four wheels along the fall, the fall left in the base.
TEST_CASE("Level.Gen1Shape.CrossSlopeOnThreePoints") {

  const Robot robot = make_robot(Stance::OUTDOOR);
  for (int rate = 0; rate < 3; ++rate) {
    // Driven from the flat onto a cross fall that comes on over a metre and a half, along it, and
    // off again.
    for (const double cross_deg : {2.0, 5.0}) {
      for (const double speed : {12.0, 60.0, 110.0}) {
        const bool crawl = speed <= CarryTuning().three_point_full_cm_s;
        Options options = make_options(rate);
        options.speed_cm_s = speed;
        options.max_seconds = 120.0;
        options.distance_cm = 1100.0;
        // (A warp from a cross fall one way to the other is twice the roll: two of them make on and
        // off.)
        const Ground on = warp(cross_deg / 2.0, 150.0, 150.0);
        const Ground course = [on, cross_deg](double x, double y) {
          // Level, falling to -Y by cross_deg from 300 to 700, level again from 850.
          const double fall = tan(deg_to_rad(cross_deg));
          const double share = x < 150.0   ? 0.0
                               : x < 300.0 ? (x - 150.0) / 150.0
                               : x < 700.0 ? 1.0
                               : x < 850.0 ? 1.0 - (x - 700.0) / 150.0
                                           : 0.0;
          return y * fall * share;
        };
        const Result result = sim::run(robot, course, options);
        const std::string trial =
            text("a %.0f deg cross fall at %.0f cm/s, %s", cross_deg, speed, kFrameNames[rate]);
        report(trial, rate, result);
        expect_sound(trial, result, options.tuning);
        check(trial + ": driven to its end", result.travel_cm >= options.distance_cm);
        const Passage along =
            passage_between(result, options.tuning, 450.0, 650.0, options.frame_seconds);
        const Passage whole =
            passage_between(result, options.tuning, 0.0, 1100.0, options.frame_seconds);
        note(text("%s | along the fall %.2f deg, %d to %d wheels down; over "
                  "the whole course %.2f deg at %.1f deg/s",
                  trial, along.peak_deg, along.least_touching, along.most_touching, whole.peak_deg,
                  whole.rate_deg_per_sec));
        if (crawl) {
          check(trial + text(": level along the fall (%.2f deg)", along.peak_deg),
                along.peak_deg <= 0.3);
          // Three points: both drive wheels and the rear wheel on the high side.
          check_equal(trial + ": on three wheels along the fall", along.most_touching, 3);
          check_equal(trial + ": never on fewer", along.least_touching, 3);
          // (At a walk the fall comes on in two and a half seconds: a little further behind it than
          // at a crawl.)
          check(trial + text(": the rider turned gently coming on and off it "
                             "(%.1f deg/s, %.2f deg)",
                             whole.rate_deg_per_sec, whole.peak_deg),
                whole.rate_deg_per_sec <= 4.0 && whole.peak_deg <= (speed < 15.0 ? 1.5 : 1.8));
        } else {
          // Faster than a walk no roll is carried: all four wheels down along the fall, which is
          // left in the base.
          check_equal(trial + ": on all four wheels along the fall", along.least_touching, 4);
          check(trial + text(": the fall left in the base (%.2f deg)", along.peak_deg),
                along.peak_deg >= cross_deg - 0.3 && along.peak_deg <= cross_deg + 0.3);
          check(trial + text(": the rider turned no faster than the ground "
                             "turns (%.1f deg/s)",
                             whole.rate_deg_per_sec),
                whole.rate_deg_per_sec <= 4.0);
          double most_roll = 0.0;
          for (const Sample &sample : result.trace) {
            most_roll = max(most_roll, abs(sample.out.applied_deg.y()));
          }
          check(trial + text(": no roll correction carried at any time (%.3f deg)", most_roll),
                most_roll <= 0.05);
        }
        check(trial + text(": level again on the flat (%.2f deg)", result.final_tilt_deg),
              result.final_tilt_deg <= 0.3);
      }
    }

    // Parked across a fall past what roll is allowed (6 deg): held at the limit, the rest taken as
    // tilt, no fault.
    Options options = make_options(rate);
    options.enabled_at_start = false;
    options.max_seconds = 14.0;
    options.events.push_back(make_event(1.0, Event::ENABLE));
    const Result result = sim::run(robot, plane(0.0, -9.0), options);
    const std::string trial = text("parked across 9 deg, %s", kFrameNames[rate]);
    report(trial, rate, result);
    expect_sound(trial, result, options.tuning);
    check(trial +
              text(": the roll correction held at its limit (%.2f deg)", result.max_correction_deg),
          result.max_correction_deg <= 6.0 + 0.1 && result.max_correction_deg >= 5.8);
    check(trial + text(": left 3 deg off (%.2f)", result.final_tilt_deg),
          result.final_tilt_deg >= 2.7 && result.final_tilt_deg <= 3.4);
    check(trial + ": and said so",
          result.final_status == Status::AT_REACH && !result.trace.empty() &&
              result.trace.back().out.reach_limit == ReachLimit::AXIS_LIMIT);
  }
}

// Catches: a 1:12 ramp met faster than this robot's lifts can follow with nothing asked of the
// drive (its rear lift is the slow one, and does two thirds of a pitch correction); the drive
// stopped for it; the raised front pair set on the ground at the ramp's foot; and a ramp's end at
// full speed left to turn the rider faster than switched off.
TEST_CASE("Level.Gen1Shape.RampAtAWalkAndAtFullSpeed") {

  const Robot robot = make_robot(Stance::OUTDOOR);
  // Flat, a 1:12 ramp up for 4 m, a 3 m landing, down for 4 m, flat.
  const double grade_deg = rad_to_deg(atan(1.0 / 12.0));
  const double top = rise(400.0, grade_deg);
  const Vec2d knots[4] = {Vec2d(200.0, 0.0), Vec2d(600.0, top), Vec2d(900.0, top),
                          Vec2d(1300.0, 0.0)};
  const Ground course = profile(knots);
  for (const double speed : {60.0, 120.0}) {
    for (int rate = 0; rate < 3; ++rate) {
      // Levelled where it stands for five seconds, then driven: a drive that is a speed loop on a
      // robot gravity pulls, and a body that pitches as it is pushed.
      Options options = make_options(rate);
      options.distance_cm = 1600.0;
      options.max_seconds = 90.0;
      options.pitch_per_accel_deg = 0.006;
      options.drive.on = true;
      options.events.push_back(make_event(5.0, Event::SET_SPEED, 0.0, speed));
      Options off_options = options;
      off_options.enabled_at_start = false;
      const Result off = sim::run(robot, course, off_options);
      const Result result = sim::run(robot, course, options);
      const std::string trial = text("a 1:12 ramp at %.0f cm/s, %s", speed, kFrameNames[rate]);
      report(trial, rate, result);
      expect_sound(trial, result, options.tuning);
      check(trial + ": driven to its end",
            result.travel_cm >= options.distance_cm && off.travel_cm >= options.distance_cm);
      const double kept = result.seconds > 5.0 ? (off.seconds - 5.0) / (result.seconds - 5.0) : 0.0;
      // (From the stick on: the first five seconds are the walk to level from the stance's own
      // pitch.)
      const Passage on =
          passage_between(result, options.tuning, 50.0, 1600.0, options.frame_seconds);
      const Passage was = passage_between(off, options.tuning, 50.0, 1600.0, options.frame_seconds);
      const Passage steady =
          passage_between(result, options.tuning, 400.0, 550.0, options.frame_seconds);
      note(text("%s | rider %.2f deg at %.1f deg/s (switched off %.2f at "
                "%.1f); speed kept %.2f, least scale %.2f, least speed %.1f "
                "cm/s; on the ramp %.2f deg at %.1f cm/s; most wheels down %d",
                trial, on.peak_deg, on.rate_deg_per_sec, was.peak_deg, was.rate_deg_per_sec, kept,
                result.min_speed_scale, on.least_speed_cm_s, steady.peak_deg,
                steady.mean_speed_cm_s, on.most_touching));
      check(trial + text(": never slowed to a stop (%.1f cm/s)", on.least_speed_cm_s),
            on.least_speed_cm_s >= speed * options.tuning.min_speed_scale);
      if (speed <= 60.0) {
        check(trial + text(": level on the ramp (%.2f deg)", steady.peak_deg),
              steady.peak_deg <= 0.4);
      }
      check(trial + text(": driven up it at the speed the stick asks (%.1f cm/s)",
                         steady.mean_speed_cm_s),
            steady.mean_speed_cm_s >= 0.95 * speed);
      check(trial + text(": the rider turned no faster than switched off (%.1f "
                         "against %.1f deg/s)",
                         on.rate_deg_per_sec, was.rate_deg_per_sec),
            on.rate_deg_per_sec <= was.rate_deg_per_sec + 0.1);
      check(trial + text(": level again at the end (%.2f deg)", result.final_tilt_deg),
            result.final_tilt_deg <= 0.3);
      // The raised front pair stays off the ground all the way: the drive wheels and the rear
      // pair's two.
      check(trial + text(": the raised front pair never set down (%d wheels "
                         "down at most)",
                         on.most_touching),
            on.most_touching <= 4);
      if (speed <= 60.0) {
        // At a walk the lifts follow the ramp's breaks: the rider well under the ramp's own 4.8
        // deg.
        check(trial + text(": the rider within 1.5 deg through the breaks "
                           "(%.2f), turned within 4 deg/s (%.1f)",
                           on.peak_deg, on.rate_deg_per_sec),
              on.peak_deg <= 1.5 && on.rate_deg_per_sec <= 4.0);
        check(trial + text(": little of the pace lost (%.2f)", kept), kept >= 0.9);
      } else {
        // At full speed the ramp's foot turns the ground faster than the rear lift can follow: the
        // drive is led down for the breaks, and what is left is far under switched off.
        check(trial +
                  text(": the drive slowed for the breaks (scale %.2f)", result.min_speed_scale),
              result.min_speed_scale <= 0.9);
        // (At full speed this robot carries only the correction its slow rear lift can take back
        // out while a break passes under it, CarryTuning's crest rule: most of the ramp is left in
        // the base on the way up, and the ramp's ends then throw the rider no further than they do
        // switched off. Before the rule the ramp was held level and the rider was within 2.5 deg
        // here; a crest twice as sharp threw the levelled rider half as far again as the one
        // switched off.)
        check(trial + text(": the rider no worse than the ramp's own grade "
                           "(%.2f; switched off %.2f)",
                           on.peak_deg, was.peak_deg),
              on.peak_deg <= grade_deg + 0.5 && on.peak_deg <= 0.8 * was.peak_deg);
        check(trial + text(": most of the pace kept (%.2f)", kept), kept >= 0.6);
      }
    }
  }
}

// Catches: a reach that is not the one the frame, the rear lift's travel and the raised front pair
// allow (the law then promises level where the frame would be on the ground, or gives up short); a
// slope past it taken for a fault or left with the rider turned faster than the tilt policy; and a
// ride-height allowance that buys nothing.
TEST_CASE("Level.Gen1Shape.ReachNoseUpAndNoseDown") {

  const Robot robot = make_robot(Stance::OUTDOOR);
  // The steepest slope each way it is still held level on, parked, to half a degree: with no
  // ride-height allowance, and with the chassis allowed 3 cm up.
  for (const double ride_up_cm : {0.0, 3.0}) {
    for (const double sign : {1.0, -1.0}) {
      double reach_deg = 0.0;
      ReachLimit limit = ReachLimit::NONE;
      for (double deg = 4.0; deg <= 14.0; deg += 0.5) {
        Options options = make_options(0);
        options.tuning.ride_height_up_cm = ride_up_cm;
        // (Past the public pawn's 10 deg per axis, to find what the robot's shape allows.)
        options.tuning.max_correction_deg[0] = 15.0;
        options.enabled_at_start = false;
        options.max_seconds = 16.0;
        options.events.push_back(make_event(1.0, Event::ENABLE));
        const Result result = sim::run(robot, plane(sign * deg, 0.0), options);
        const std::string trial =
            text("parked on %.1f deg, ride %.0f cm up", sign * deg, ride_up_cm);
        expect_sound(trial, result, options.tuning);
        if (result.final_tilt_deg > 0.3) {
          limit = result.trace.empty() ? ReachLimit::NONE : result.trace.back().out.reach_limit;
          check(trial + text(": past reach the base is left the rest, and no "
                             "more (%.2f deg)",
                             result.final_tilt_deg),
                result.final_tilt_deg <= deg - reach_deg + 0.3);
          check(trial + text(": and says it is at reach (status %d, %.2f deg off)",
                             static_cast<int>(result.final_status), result.final_tilt_deg),
                result.final_status == Status::AT_REACH ||
                    result.final_status == Status::PAST_REACH);
          break;
        }
        reach_deg = deg;
      }
      note(text("reach, %s, ride height %.0f cm up: %.1f deg (then: limit %d)",
                sign > 0.0 ? "nose up" : "nose down", ride_up_cm, reach_deg,
                static_cast<int>(limit)));
      // Nose up it is the frame that comes down on the slope rising ahead; nose down, the rear lift
      // at the top of its short travel (its wheels come up only a third as far as they go down).
      check_equal(text("what stops a %s correction, ride height %.0f cm up",
                       sign > 0.0 ? "nose-up" : "nose-down", ride_up_cm),
                  static_cast<int>(limit),
                  static_cast<int>(sign > 0.0 ? ReachLimit::UNDERSIDE : ReachLimit::LEG_TRAVEL));
      if (sign < 0.0 && ride_up_cm > 0.0) {
        // The chassis let up 3 cm takes the rear lift off its stop: three degrees and more of
        // nose-down reach.
        check(text("3 cm of ride height buys nose-down reach (%.1f deg)", reach_deg),
              reach_deg >= 10.5);
      }
      // A 1:12 ramp both ways with room to spare, with or without the allowance.
      check(text("%s reach with %.0f cm of ride height covers a 1:12 ramp and "
                 "a 6 deg one (%.1f deg)",
                 sign > 0.0 ? "nose up" : "nose down", ride_up_cm, reach_deg),
            reach_deg >= 6.0);
    }
  }
}

// Catches: a take-over (a curb crossing) that steps a lift at its fold or at its hand-back; a
// hand-back that leaves the levelling plane in the lifts' own commands (switching off would then
// not give the stance back); and the switch thrown on a slope moving the rider faster than the tilt
// policy.
TEST_CASE("Level.Gen1Shape.TakeOverHandBackAndSwitchOff") {

  const Robot robot = make_robot(Stance::OUTDOOR);
  for (int rate = 0; rate < 3; ++rate) {
    // Parked on a grade with a cross fall, levelled; taken over for two seconds by something that
    // leaves the lifts as it found them (a crossing puts every lift back); handed back; then
    // switched off.
    Options options = make_options(rate);
    options.max_seconds = 24.0;
    DryEvent take = make_event(8.0, Event::FOLD_ADOPT, 2.0);
    options.events.push_back(take);
    options.events.push_back(make_event(14.0, Event::DISABLE));
    const Result result = sim::run(robot, plane(3.0, -4.0), options);
    const std::string trial = text("a take-over parked on (3, -4) deg, %s", kFrameNames[rate]);
    report(trial, rate, result);
    expect_sound(trial, result, options.tuning);
    check(trial + text(": no lift stepped at the fold or the hand-back (%.3f cm)",
                       result.max_event_leg_step_cm),
          result.max_event_leg_step_cm <= 0.05);
    const double through = peak_between(result, options.tuning, 7.5, 13.5);
    check(trial + text(": level before, through and after it (%.2f deg)", through), through <= 0.3);
    // After the hand-back the plane is the law's again: the lifts' own commands are the stance's.
    for (const Sample &sample : result.trace) {
      if (sample.seconds >= 11.0 && sample.seconds <= 13.5) {
        for (int leg = 0; leg < count(robot.legs); ++leg) {
          if (abs(sample.baseline_z[leg] - robot.legs[leg].stance_z) > 0.05) {
            fail(trial + text(": after the hand-back leg %d's own command is "
                              "%.2f cm, not the stance's %.2f",
                              leg, sample.baseline_z[leg], robot.legs[leg].stance_z));
            return;
          }
        }
      }
    }
    check_equal(trial + ": off at the end", static_cast<int>(result.final_state),
                static_cast<int>(State::OFF));
    check(trial + ": ended exactly on the stance", result.final_max_offset_cm == 0.0);
    check(trial + text(": the rider given back to the ground within the tilt "
                       "policy (%.2f deg/s)",
                       result.max_true_rate_deg_per_sec),
          result.max_true_rate_deg_per_sec <= 3.6);
  }
}

// Catches: the law run on the tick's clock where the simulator steps on its own thread (the speed
// between two poses then swings from frame to frame, reads as braking, and the ground is not
// followed), on this robot's shape and rates.
TEST_CASE("Level.Gen1Shape.UnlockedStepping") {

  const Robot robot = make_robot(Stance::OUTDOOR);
  const double grade_deg = rad_to_deg(atan(1.0 / 12.0));
  const double top = rise(300.0, grade_deg);
  const Vec2d knots[3] = {Vec2d(200.0, 0.0), Vec2d(500.0, top), Vec2d(800.0, 0.0)};
  const Ground course = profile(knots);
  const double unlocked_frames[3] = {1.0 / 16.0, 1.0 / 30.0, 1.0 / 50.0};
  const char *unlocked_names[3] = {"16 fps", "30 fps", "50 fps"};
  for (int rate = 0; rate < 3; ++rate) {
    Options options = make_options(0);
    options.frame_seconds = unlocked_frames[rate];
    options.distance_cm = 1100.0;
    options.max_seconds = 90.0;
    options.pitch_per_accel_deg = 0.006;
    options.events.push_back(make_event(5.0, Event::SET_SPEED, 0.0, 60.0));
    Options unlocked_options = options;
    unlocked_options.unlocked.on = true;
    Options off_options = options;
    off_options.enabled_at_start = false;
    const Result off = sim::run(robot, course, off_options);
    const Result locked = sim::run(robot, course, options);
    const Result unlocked = sim::run(robot, course, unlocked_options);
    const std::string trial = text("a 1:12 crest at 60 cm/s, %s unlocked", unlocked_names[rate]);
    const Passage was = passage_between(off, options.tuning, 50.0, 1100.0, options.frame_seconds);
    const Passage even =
        passage_between(locked, options.tuning, 50.0, 1100.0, options.frame_seconds);
    const Passage uneven =
        passage_between(unlocked, options.tuning, 50.0, 1100.0, options.frame_seconds);
    note(text("%s | rider, switched off %.2f deg at %.1f deg/s; frame-locked "
              "%.2f at %.1f; unlocked %.2f at %.1f",
              trial, was.peak_deg, was.rate_deg_per_sec, even.peak_deg, even.rate_deg_per_sec,
              uneven.peak_deg, uneven.rate_deg_per_sec));
    expect_sound(trial, unlocked, options.tuning);
    check(trial + ": driven to its end", unlocked.travel_cm >= options.distance_cm);
    check(trial + text(": as level as frame-locked, but for the pose's age "
                       "(%.2f against %.2f deg)",
                       uneven.peak_deg, even.peak_deg),
          uneven.peak_deg <= even.peak_deg + 0.7);
    check(trial + text(": the rider turned as gently (%.1f against %.1f deg/s)",
                       uneven.rate_deg_per_sec, even.rate_deg_per_sec),
          uneven.rate_deg_per_sec <= even.rate_deg_per_sec + 2.0);
    check(trial + text(": far better off than switched off (%.2f against %.2f deg)",
                       uneven.peak_deg, was.peak_deg),
          uneven.peak_deg <= 0.5 * was.peak_deg);
  }
}

// Catches: a rear pair whose wheels do not move as its table says (the table is of the lift with no
// load on it, and the pair hangs on a spring) left in the rider's attitude: the feed-forward
// believes a height the wheels did not go to, and only the integral takes the rest out -- which it
// may do only while the legs that carry count as standing. And that error turned into hunting,
// parked or on a ramp.
TEST_CASE("Level.Gen1Shape.RearPairThatIsNotItsTable") {

  const double grade_deg = rad_to_deg(atan(1.0 / 12.0));
  const double top = rise(400.0, grade_deg);
  for (const double gain : {0.8, 1.2}) {
    // The rear pair's wheels move a fifth less, or more, than the law is told they do.
    Robot robot = make_robot(Stance::OUTDOOR);
    robot.legs[kRearPair].gain = gain;
    for (const Vec2d &ground_deg : {Vec2d(4.0, 0.0), Vec2d(-4.0, 0.0), Vec2d(3.0, -3.0)}) {
      for (int rate = 0; rate < 3; ++rate) {
        Options options = make_options(rate);
        options.enabled_at_start = false;
        options.sag_cm = 0.8;
        options.max_seconds = 20.0;
        options.events.push_back(make_event(1.0, Event::ENABLE));
        const Result result = sim::run(robot, plane(ground_deg.x(), ground_deg.y()), options);
        const std::string trial = text("rear travel x %.1f, parked on (%.0f, %.0f) deg, %s", gain,
                                       ground_deg.x(), ground_deg.y(), kFrameNames[rate]);
        report(trial, rate, result);
        expect_sound(trial, result, options.tuning);
        check(trial + text(": level all the same (%.2f deg)", result.steady_residual_deg),
              result.steady_residual_deg <= 0.2);
        check(trial + text(": still at the end (%.2f deg, legs %.3f cm)",
                           result.steady_tilt_range_deg, result.steady_leg_range_cm),
              result.steady_tilt_range_deg <= 0.05 && result.steady_leg_range_cm <= 0.05);
        check_equal(trial + ": at rest at the end", static_cast<int>(result.final_status),
                    static_cast<int>(Status::SETTLED));
      }
    }
    // Up and down a 1:12 ramp at a walk: the breaks are met with a rear pair that answers wrongly,
    // too.
    const Vec2d knots[4] = {Vec2d(200.0, 0.0), Vec2d(600.0, top), Vec2d(900.0, top),
                            Vec2d(1300.0, 0.0)};
    const Ground course = profile(knots);
    for (int rate = 0; rate < 3; ++rate) {
      Options options = make_options(rate);
      options.distance_cm = 1600.0;
      options.max_seconds = 90.0;
      options.pitch_per_accel_deg = 0.006;
      options.drive.on = true;
      options.events.push_back(make_event(5.0, Event::SET_SPEED, 0.0, 60.0));
      const Result result = sim::run(robot, course, options);
      const std::string trial =
          text("rear travel x %.1f, a 1:12 ramp at 60 cm/s, %s", gain, kFrameNames[rate]);
      const Passage on =
          passage_between(result, options.tuning, 50.0, 1600.0, options.frame_seconds);
      const Passage steady =
          passage_between(result, options.tuning, 450.0, 550.0, options.frame_seconds);
      report(trial, rate, result);
      note(text("%s | rider %.2f deg at %.1f deg/s; on the ramp %.2f deg", trial, on.peak_deg,
                on.rate_deg_per_sec, steady.peak_deg));
      expect_sound(trial, result, options.tuning);
      check(trial + ": driven to its end", result.travel_cm >= options.distance_cm);
      check(trial + text(": the rider within 2 deg through the breaks (%.2f), "
                         "turned within 4 deg/s (%.1f)",
                         on.peak_deg, on.rate_deg_per_sec),
            on.peak_deg <= 2.0 && on.rate_deg_per_sec <= 4.0);
      check(trial + text(": level on the ramp (%.2f deg)", steady.peak_deg),
            steady.peak_deg <= 0.5);
      check(trial + text(": level again at the end (%.2f deg)", result.final_tilt_deg),
            result.final_tilt_deg <= 0.3);
    }
  }
}

// Catches: a lift moved by its rider while the robot is levelled (the lift controller ramps the
// lift's own command; the plane rides on top) tilting the rider, stepping a lift, or leaving the
// base off level -- the front pair let down and drawn up again, and both elevators let down to
// raise the chassis; and the tilt the rider prefers, fore and aft and to one side, not held in the
// chassis on a robot whose seat is fixed to it.
TEST_CASE("Level.Gen1Shape.LiftsJoggedAndATiltPreferred") {

  const Robot robot = make_robot(Stance::OUTDOOR);
  for (int rate = 0; rate < 3; ++rate) {
    {
      // Parked on a grade with a cross fall, levelled. The front pair is let down 4 cm in a second
      // and a half (it stays clear of the ground) and drawn up again; then both elevators let their
      // wheels down 3 cm, raising the chassis, at the elevators' own pace.
      Options options = make_options(rate);
      options.max_seconds = 26.0;
      options.events.push_back(make_event(8.0, Event::STANCE_RAMP, 1.5, -4.0, kFrontPair));
      options.events.push_back(make_event(11.0, Event::STANCE_RAMP, 1.5, 4.0, kFrontPair));
      options.events.push_back(make_event(14.0, Event::STANCE_RAMP, 1.0, -3.0, kDriveMinusY));
      options.events.push_back(make_event(14.0, Event::STANCE_RAMP, 1.0, -3.0, kDrivePlusY));
      const Result result = sim::run(robot, plane(3.0, -3.0), options);
      const std::string trial = text("lifts jogged parked on (3, -3) deg, %s", kFrameNames[rate]);
      report(trial, rate, result);
      expect_sound(trial, result, options.tuning);
      const double front = peak_between(result, options.tuning, 7.5, 13.5);
      const double raised = peak_between(result, options.tuning, 13.5, 19.0);
      note(text("%s | off level: %.2f deg while the front pair moved, %.2f deg while "
                "the chassis was raised; largest step of a lift's command %.3f cm",
                trial, front, raised, result.max_leg_step_cm));
      // A lifted pair moved is nothing to the base: it carries nothing.
      check(trial + text(": the front pair let down and drawn up leaves the "
                         "base level (%.2f deg)",
                         front),
            front <= 0.3);
      // The elevators raise the chassis at the drive wheels alone: the base is turned nose up as
      // they go, and the plane takes that back out behind them. What is left is what the legs' pace
      // leaves.
      check(trial + text(": the chassis raised on its elevators stays within "
                         "1.5 deg (%.2f)",
                         raised),
            raised <= 1.5);
      check(trial + text(": no lift's command stepped by more than its pace "
                         "allows (%.3f cm)",
                         result.max_leg_step_cm),
            result.max_leg_step_cm <= 11.0 * options.frame_seconds + 0.6);
      check(trial + text(": level at the end (%.2f deg), on the stance as jogged",
                         result.final_tilt_deg),
            result.final_tilt_deg <= 0.2);
      if (!result.trace.empty()) {
        const Sample &last = result.trace.back();
        check_equal(trial + ": the drive wheels' own command is 3 cm lower, the "
                            "rider's doing",
                    last.baseline_z[kDriveMinusY], robot.legs[kDriveMinusY].stance_z - 3.0, 0.02);
        check_equal(trial + ": the front pair's own command is back where it was",
                    last.baseline_z[kFrontPair], robot.legs[kFrontPair].stance_z, 0.02);
      }
      check_equal(trial + ": at rest at the end", static_cast<int>(result.final_status),
                  static_cast<int>(Status::SETTLED));
    }
    {
      // The rider prefers to sit 2 deg back and 1.5 deg to one side: with no seat to tilt, both are
      // the chassis'.
      Options options = make_options(rate);
      options.max_seconds = 22.0;
      DryEvent prefer = make_event(8.0, Event::SET_PREFERENCE);
      prefer.plane_deg = Vec2d(2.0, -1.5);
      options.events.push_back(prefer);
      const Result result = sim::run(robot, plane(3.0, -3.0), options);
      const std::string trial =
          text("a tilt of (2, -1.5) deg preferred, parked on (3, -3) deg, %s", kFrameNames[rate]);
      report(trial, rate, result);
      expect_sound(trial, result, options.tuning);
      if (!result.trace.empty()) {
        const Sample &last = result.trace.back();
        check(trial + text(": the chassis is at the preferred tilt (%.2f, %.2f deg)",
                           last.true_attitude_deg.x(), last.true_attitude_deg.y()),
              nearly_equal(last.true_attitude_deg, Vec2d(2.0, -1.5), 0.2));
        check(trial + ": the rider's attitude is the chassis' (no seat to tilt)",
              nearly_equal(last.rider_deg, last.true_attitude_deg, 1.0e-9) && last.seat_deg == 0.0);
      }
      check(trial + text(": the rider turned to it within the tilt policy (%.2f "
                         "deg/s)",
                         result.max_rider_rate_deg_per_sec),
            result.max_rider_rate_deg_per_sec <= 3.6);
      check(trial + text(": the rider is where they asked to be (%.2f deg off)",
                         result.final_rider_tilt_deg),
            result.final_rider_tilt_deg <= 0.2);
    }
  }
}
