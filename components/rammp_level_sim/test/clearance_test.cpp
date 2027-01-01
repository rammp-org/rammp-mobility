// Tests for the level assist's keeping of carried wheels off the ground
// (rammp::level::Clearance and ClearTuning; Law::step's CLEARANCE step and
// the last word on the legs' rate; Allocate's limit for a lifted leg).
//
// A robot that drives on two axles carries its third pair of wheels off the
// ground. Levelled on a slope those wheels cannot follow the plane (they are
// at the top of their travel already), so they are kept clear by the ride
// height and, where that is not enough, by cutting the correction. These
// tests are of what goes wrong when the plane through the standing wheels is
// taken for the ground under the carried ones: a ride height that never
// arrives because a stopped leg is counted as moving; joints that sag; the
// foot of a ramp, where the ground ahead is steeper than the ground under the
// robot; and a model that is simply wrong, which a wheel that bears shows.
// Every number is made up -- the made-up six-wheeled robot of the curb's
// tests (corners 90 cm apart fore/aft and 50 across, the middle pair 54
// across), on 9 cm wheels -- no robot's own.
//
// Beside each test is the one change to the law it must catch. Each dry run
// is made twice where it can be: with the rule under test switched off, where
// the fault must show, and with it on.

#include "check.hpp"

#include "rammp_level/allocate.hpp"
#include "rammp_level/law.hpp"
#include "rammp_level/loop.hpp"
#include "rammp_level/types.hpp"
#include "rammp_level_sim/dry_run.hpp"

using namespace rammp;
using namespace rammp::test;

namespace {
using namespace rammp::level;

/** The made-up robot's wheels (chassis x, y): front, centre, rear, each side. */
const Vec2 kWheelXy[6] = {Vec2(45.0, -25.0), Vec2(45.0, 25.0),   Vec2(0.0, -27.0),
                          Vec2(0.0, 27.0),   Vec2(-45.0, -25.0), Vec2(-45.0, 25.0)};

/** How far the front pair is ahead of the middle of the four that stand,
 *  and of the nearest of them (cm). */
constexpr double kFrontArmCm = 67.5;
constexpr double kFrontLeverCm = 45.0;
constexpr double kSpanCm = 45.0;

double tan_deg(double deg) { return tan(deg_to_rad(deg)); }

/**
 * The six legs with the pair at raised_x (45: the front; -45: the rear)
 * carried clear_cm clear of the ground and up_cm short of its retract stop,
 * moving at raised_rate_cm_s; the other four standing with 12 cm of travel
 * either way at 60 cm/s. Through support_mask: who stands is filled in.
 */
std::vector<LegReach> raised_pair_legs(double clear_cm, double up_cm,
                                       double raised_rate_cm_s = 60.0, double raised_x = 45.0) {
  std::vector<LegReach> out;
  for (const Vec2 &p : kWheelXy) {
    LegReach &l = out.emplace_back();
    const bool raised = p.x() == raised_x;
    l.xy = p;
    l.base_z = raised ? -30.0 + clear_cm : -30.0;
    l.measured_z = l.base_z;
    l.min_z = -42.0;
    l.max_z = raised ? l.base_z + up_cm : -18.0;
    l.max_rate_cm_s = raised ? raised_rate_cm_s : 60.0;
    l.radius_cm = 9.0;
  }
  support_mask(out, std::span<const bool>(), Tuning());
  return out;
}

/** The ground's pitch (deg) under legs standing span_cm apart, the leading
 *  one D cm past a break of break_deg from level ground. */
double pitch_past(double d, double break_deg) {
  return rad_to_deg(atan(clamp(d, 0.0, kSpanCm) * tan_deg(break_deg) / kSpanCm));
}

/** One tick of the clearance keeper on Legs: the ground at pitch_deg (and
 *  roll_deg), the chassis going forward_cm_s and turning yaw_deg_per_sec. */
void feed(Clearance &clear, const std::vector<LegReach> &legs, double pitch_deg,
          double forward_cm_s, double dt, double roll_deg = 0.0, double yaw_deg_per_sec = 0.0) {
  ClearInputs in;
  in.ground_deg = Vec2(pitch_deg, roll_deg);
  in.ground_known = true;
  in.forward_cm_s = forward_cm_s;
  in.forward_known = true;
  in.yaw_rate_deg_per_sec = yaw_deg_per_sec;
  in.max_break_deg = 12.0;
  clear.tick(legs, in, 2.5, dt);
}

/** A carried leg's rise as Apply gives it, on a copy of the legs. */
double rise_of(const Clearance &clear, const std::vector<LegReach> &legs, int index) {
  std::vector<LegReach> copy = legs;
  clear.apply(copy);
  return copy[index].ground_rise_cm;
}

/** Every rule off: the law as it was. */
ClearTuning as_it_was() {
  ClearTuning out;
  out.real_moves = false;
  out.sag = false;
  out.ahead = false;
  out.bearing = false;
  return out;
}

/**
 * A toy base for Law::step: the ground under it has the attitude
 * ground_deg; each leg's joint follows its command (baseline + offset, kept
 * within its travel) with a first-order lag, and stands sag_cm off it; the
 * base reads the ground less the plane the standing joints make.
 */
struct Rig {
  std::vector<LegReach> legs;
  LegValues offset;
  LegValues sag_cm;
  Vec2 ground_deg = Vec2{};
  /** The share of each offset the joints make (a leg model that is off). */
  double joint_share = 1.0;
  Tuning tuning;
  LawState state;
  Inputs in;

  explicit Rig(const std::vector<LegReach> &in_legs)
      : legs(in_legs) {
    offset.assign(count(legs), 0.0);
    sag_cm.assign(count(legs), 0.0);
    in.enable = true;
    // (The rig's ground is changed under a base that stands where it
    // is: its law takes the reading for the ground at once.)
    state.ground.tuning.break_deg = 0.0;
  }

  Vec2 attitude() const { return ground_deg - measured_correction(legs); }

  /** The offsets' own ride height (cm): how far the legs that stand have been let out together. */
  double ride_of_offsets() const {
    double sum = 0.0;
    int total = 0;
    for (int index = 0; index < count(legs); ++index) {
      if (legs[index].support) {
        sum += offset[index];
        ++total;
      }
    }
    return total > 0 ? -sum / total : 0.0;
  }

  /** How far the carried leg Index is over the plane the standing legs' COMMANDS make (cm). */
  double clearance_by_commands(int index) const {
    FixedVector<Vec2, 8> xy;
    LegValues bottoms;
    FixedVector<bool, 8> use;
    for (int leg = 0; leg < count(legs); ++leg) {
      xy.push_back(legs[leg].xy);
      bottoms.push_back(legs[leg].base_z + offset[leg] + sag_cm[leg] - legs[leg].radius_cm);
      use.push_back(legs[leg].support);
    }
    Vec2 plane_deg = Vec2{};
    Real height_cm = 0.0;
    fit_plane(xy, bottoms, use, std::span<const bool>(), plane_deg, height_cm);
    return bottoms[index] - (height_cm + plane_rise(xy[index], true, plane_deg));
  }

  Outputs step(double dt) {
    const double share = clamp(dt / 0.05, 0.0, 1.0);
    for (int index = 0; index < count(legs); ++index) {
      const double target = clamp(legs[index].base_z + offset[index] * joint_share,
                                  legs[index].min_z, legs[index].max_z) +
                            sag_cm[index];
      legs[index].measured_z += (target - legs[index].measured_z) * share;
    }
    in.legs = legs;
    in.attitude_deg = attitude();
    in.attitude_valid = true;
    const Outputs out = Law::step(in, dt, tuning, state);
    if (out.write && count(out.dz) == count(legs)) {
      offset = out.dz;
    }
    return out;
  }
};

constexpr double kFrame = 1.0 / 16.0;

// ---- the dry run's robots and courses ----

/** The six-wheeled robot on its centre and rear legs, the front pair
 *  carried clear_cm clear, up_cm short of its retract stop and slow
 *  (front_rate_cm_s); the legs it stands on quick. */
sim::Robot raised_front_robot(double clear_cm, double up_cm, double front_rate_cm_s) {
  sim::Robot robot = sim::make_six_wheel_robot();
  for (int index = 0; index < count(robot.legs); ++index) {
    sim::RobotLeg &leg = robot.legs[index];
    leg.max_rate_cm_s = index < 2 ? front_rate_cm_s : 60.0;
    leg.max_accel_cm_s2 = 600.0;
    if (index < 2) {
      leg.stance_z = -30.0 + clear_cm;
      leg.max_z = leg.stance_z + up_cm;
    }
  }
  robot.centre_of_mass = Vec3d(-18.0, 0.0, 10.0);
  robot.seat = false;
  return robot;
}

/** Flat, then a grade of Deg from X = 150 for length_cm, then flat. */
sim::Ground ramp(double deg, double length_cm) {
  const Vec2d knots[2] = {Vec2d(150.0, 0.0), Vec2d(150.0 + length_cm, length_cm * tan_deg(deg))};
  return sim::profile(knots);
}

sim::Options run_options(double speed_cm_s, double distance_cm, const ClearTuning &clear,
                         bool on = true) {
  sim::Options options;
  options.frame_seconds = 1.0 / 30.0;
  options.speed_cm_s = speed_cm_s;
  options.distance_cm = distance_cm;
  options.max_seconds = 120.0;
  options.clear = clear;
  options.enabled_at_start = on;
  options.keep_trace = true;
  return options;
}

std::string figures(const std::string &what, const sim::Result &r) {
  return text("%s | the carried wheels: least %.2f cm over the ground, on it %.2f s in "
              "all (%.2f s at a stretch), said for %.2f s | base %.2f deg off at most, "
              "%.2f at the end | least scale %.2f, mean %.1f cm/s | status %d",
              what, r.min_carried_gap_cm, r.carried_touch_seconds, r.longest_carried_touch_seconds,
              r.carried_bears_said_seconds, r.peak_tilt_deg, r.final_tilt_deg, r.min_speed_scale,
              r.mean_speed_cm_s, static_cast<int>(r.final_status));
}
} // namespace

// Catches: the ground ahead read with the wrong sign (a crest taken for a
// foot), from the wrong side (the wheels behind held clear instead of the
// ones ahead), as the whole break for as long as it lasts (rather than the
// part still to come), from a robot that is not travelling, or from the
// chassis' own turning on a cross fall.
TEST_CASE("Level.Clear.TheGroundAheadIsThePartOfABreakStillToCome") {

  const std::vector<LegReach> legs = raised_pair_legs(12.0, 0.0);
  const double dt = 1.0 / 30.0;
  const double speed = 30.0;

  // The foot of an 8 deg ramp met from level ground at 30 cm/s.
  {
    Clearance clear;
    double d = -30.0;
    double found_at_cm = -1.0;
    double most_ahead = 0.0;
    double worst_error_deg = 0.0;
    double at_half = -1.0;
    double most_past = 0.0;
    for (; d < 90.0; d += speed * dt) {
      // (A reading with a tenth of a degree of noise on it: the largest
      // it reads the break as is then more than the break.)
      feed(clear, legs, pitch_past(d, 8.0) + ((round_to_int(d / (speed * dt)) & 1) ? 0.05 : -0.05),
           speed, dt);
      most_past = d >= kSpanCm + 2.0 ? max(most_past, clear.get_ahead_deg()) : most_past;
      if (found_at_cm < 0.0 && clear.is_in_break()) {
        found_at_cm = d;
      }
      most_ahead = max(most_ahead, clear.get_ahead_deg());
      if (d >= 20.0 && d <= 45.0) {
        worst_error_deg =
            max(worst_error_deg, abs(clear.get_ahead_deg() - (8.0 - pitch_past(d, 8.0))));
      }
      if (at_half < 0.0 && d >= 22.5) {
        at_half = clear.get_ahead_deg();
        check_equal("A foot, half way over it: the front pair's ground is "
                    "nearer by its lever times what is still to come",
                    rise_of(clear, legs, 0), kFrontLeverCm * tan_deg(at_half), 1.0e-6);
        check_equal("... the legs that stand have none",
                    rise_of(clear, legs, 2) + rise_of(clear, legs, 4), 0.0);
      }
    }
    note(text("the foot of 8 deg at 30 cm/s | a break from %.1f cm past it; "
              "half way %.2f deg still to come (4.0 true); most %.2f; off the "
              "true remainder by %.2f deg at most from 20 cm on",
              found_at_cm, at_half, most_ahead, worst_error_deg));
    check(text("A foot: read as a break within a hand's breadth of travel "
               "(%.1f cm)",
               found_at_cm),
          found_at_cm >= 0.0 && found_at_cm <= 8.0);
    check(text("... half way over it, half of it still to come (%.2f deg)", at_half),
          at_half >= 3.5 && at_half <= 5.2);
    check(text("... never more than the break (%.2f deg)", most_ahead), most_ahead <= 8.0 + 0.3);
    check(text("... most of it read while most of it is still to come (%.2f "
               "deg at most)",
               most_ahead),
          most_ahead >= 4.5);
    check(text("... the part still to come all the way over it (%.2f deg off "
               "at most)",
               worst_error_deg),
          worst_error_deg <= 1.3);
    check(text("... none of it left to come once the whole of it is under the "
               "robot, whatever the reading's noise made of its size (%.2f deg)",
               most_past),
          most_past <= 0.3);
    check("... and nothing once it is behind",
          !clear.is_in_break() && clear.get_ahead_deg() == 0.0);
    check_equal("... which way: forward", clear.get_way(), 1.0);
  }

  // A crest: the ground falls away from the plane on both sides.
  {
    Clearance clear;
    double most = 0.0;
    for (double d = -30.0; d < 90.0; d += speed * dt) {
      feed(clear, legs, -pitch_past(d, 8.0), speed, dt);
      most = max(most, clear.get_ahead_deg());
    }
    check("A crest: nothing is ahead", most == 0.0 && !clear.is_in_break());
  }

  // Backing: the same foot met rear first by a robot that carries its REAR
  // pair. The ground's pitch falls as the rear climbs; the slope dP/dx is
  // the same sign, and the wheels ahead are the ones behind the chassis.
  {
    const std::vector<LegReach> rear_raised = raised_pair_legs(12.0, 0.0, 60.0, -45.0);
    Clearance clear;
    double at_half = -1.0;
    for (double d = -30.0; d < 90.0; d += speed * dt) {
      feed(clear, rear_raised, -pitch_past(d, 8.0), -speed, dt);
      if (at_half < 0.0 && d >= 22.5) {
        at_half = clear.get_ahead_deg();
        check_equal("Backing onto a foot: the rear pair, which leads, has the "
                    "ground nearer",
                    rise_of(clear, rear_raised, 4), kFrontLeverCm * tan_deg(at_half), 1.0e-6);
      }
    }
    check(text("Backing onto a foot: half of it still to come half way (%.2f deg)", at_half),
          at_half >= 3.5 && at_half <= 5.2);
    check_equal("... which way: backing", clear.get_way(), -1.0);

    // A ground whose pitch turns 8 deg within 20 cm and then no more (not a
    // single break under a span of 45: the reading is of a 12 deg one, the
    // sharpest it may be). What has turned is then what says how much is
    // left: 12 - 8 = 4 deg, where the distance alone would say 6.7. Driven
    // forward and backed over alike.
    for (const double sense : {1.0, -1.0}) {
      const std::vector<LegReach> &robot = sense > 0.0 ? legs : rear_raised;
      Clearance quick;
      double at_end = -1.0;
      for (double d = -30.0; d < 21.0; d += speed * dt) {
        feed(quick, robot, sense * 8.0 * clamp(d / 20.0, 0.0, 1.0), sense * speed, dt);
        at_end = quick.get_ahead_deg();
      }
      check(text("%s: a turn made within less than a span: what is left is the "
                 "break less what has turned (%.2f deg)",
                 sense > 0.0 ? "Forward" : "Backing", at_end),
            at_end >= 3.0 && at_end <= 5.0);
    }

    // ... and the same robot going FORWARD off that ramp (its carried pair
    // behind it, the pitch rising as the front comes down onto the flat):
    // a foot all the same, and the wheels behind it are not ahead.
    Clearance forward;
    double most_rise = 0.0;
    bool grade_break = false;
    for (double d = 90.0; d > -30.0; d -= speed * dt) {
      // (The chassis frame turned end for end: +x is down the ramp.)
      feed(forward, rear_raised, -pitch_past(d, 8.0), speed, dt);
      most_rise = max(most_rise, rise_of(forward, rear_raised, 4));
      grade_break = grade_break || forward.is_in_break();
    }
    check("(coming off the ramp reads as a break: the pass is not empty)", grade_break);
    check("Wheels carried behind the standing legs are not ahead of them", most_rise == 0.0);
  }

  // Stopped half way over the foot: what was read stands. Turned back: gone.
  {
    Clearance clear;
    double d = -30.0;
    for (; d < 22.5; d += speed * dt) {
      feed(clear, legs, pitch_past(d, 8.0), speed, dt);
    }
    const double held = clear.get_ahead_deg();
    for (int index = 0; index < 60; ++index) {
      // (A base that is not travelling, its reading rocking a little.)
      feed(clear, legs, pitch_past(d, 8.0) + ((index & 1) ? 0.2 : -0.2), 0.0, dt);
    }
    check(text("Stopped on a break: what was read stands (%.2f deg, was %.2f)",
               clear.get_ahead_deg(), held),
          held > 3.0 && clear.get_ahead_deg() == held);
    // (A crawl under the speed it is read at changes nothing either.)
    for (int index = 0; index < 30; ++index) {
      d += 2.0 * dt;
      feed(clear, legs, pitch_past(d, 8.0), 2.0, dt);
    }
    check("... nor is it read at a crawl", clear.get_ahead_deg() == held);
    feed(clear, legs, pitch_past(d, 8.0), -speed, dt);
    feed(clear, legs, pitch_past(d - speed * dt, 8.0), -speed, dt);
    check("Turned back: what is ahead now is ground it came over",
          clear.get_ahead_deg() == 0.0 && !clear.is_in_break());
  }

  // Turning on a 6 deg cross fall at 20 deg/s while driving: the chassis'
  // own turning swings 2 deg/s of the fall into its pitch. Not a break.
  {
    Clearance clear;
    const double swing_deg_per_sec = 6.0 * deg_to_rad(20.0);
    bool grade_break = false;
    for (int index = 0; index < 90; ++index) {
      feed(clear, legs, swing_deg_per_sec * index * dt, speed, dt, 6.0, 20.0);
      grade_break = grade_break || clear.is_in_break();
    }
    check_not("The chassis' own turning on a cross fall is not a break", grade_break);
    // (The same pitch with no turning to explain it is one.)
    Clearance straight;
    for (int index = 0; index < 90; ++index) {
      feed(straight, legs, swing_deg_per_sec * index * dt, speed, dt, 6.0, 0.0);
      grade_break = grade_break || straight.is_in_break();
    }
    check("... which the same pitch, driven straight, would be", grade_break);
  }

  // Switched off: nothing.
  {
    Clearance clear;
    clear.tuning.ahead = false;
    double most = 0.0;
    for (double d = -30.0; d < 60.0; d += speed * dt) {
      feed(clear, legs, pitch_past(d, 8.0), speed, dt);
      most = max(most, rise_of(clear, legs, 0));
    }
    check_equal("Switched off: no ground is ahead", most, 0.0);
  }
}

// Catches: a lip, a seam or a paving joint under one pair of the standing
// wheels read as the foot of a ramp (the plane turns as sharply over its
// first centimetres, and by no more than the lip's own height), and what it
// reads as taken from the carried wheels' clearance in one step; and a real
// foot no longer read in time for it.
TEST_CASE("Level.Clear.ALipUnderOnePairOfWheelsIsNotABreak") {

  const std::vector<LegReach> legs = raised_pair_legs(12.0, 0.0);
  // How high a wheel of 9 cm rides D cm past where it first touches a lip of
  // lip_cm (it climbs the lip's corner on its own round), and the ground's
  // pitch with the leading standing pair that far on and the trailing pair
  // a span behind.
  const auto rides = [](double d, double lip_cm) {
    const double radius = 9.0;
    const double reach = sqrt(max(0.0, 2.0 * radius * lip_cm - lip_cm * lip_cm));
    if (d <= 0.0) {
      return 0.0;
    }
    if (d >= reach) {
      return lip_cm;
    }
    return sqrt(radius * radius - square(reach - d)) - (radius - lip_cm);
  };
  const auto pitch_over = [&rides](double d, double lip_cm) {
    return rad_to_deg(atan((rides(d, lip_cm) - rides(d - kSpanCm, lip_cm)) / kSpanCm));
  };
  struct Read {
    bool grade_break = false;
    double most_ahead_deg = 0.0;
    double most_rise_cm = 0.0;
    double most_step_cm = 0.0; // the most the front pair's ground was taken higher in one tick
  };
  const auto drive = [&](double lip_cm, double speed_cm_s, double dt, double min_rise_cm) {
    Clearance clear;
    clear.tuning.ahead_min_rise_cm = min_rise_cm;
    Read out;
    double was = 0.0;
    for (double d = -20.0; d < 120.0; d += speed_cm_s * dt) {
      feed(clear, legs, pitch_over(d, lip_cm), speed_cm_s, dt);
      const double rise = rise_of(clear, legs, 0);
      out.grade_break = out.grade_break || clear.is_in_break();
      out.most_ahead_deg = max(out.most_ahead_deg, clear.get_ahead_deg());
      out.most_rise_cm = max(out.most_rise_cm, rise);
      out.most_step_cm = max(out.most_step_cm, rise - was);
      was = rise;
    }
    return out;
  };
  const double speeds[2] = {30.0, 60.0};
  const double ticks[2] = {1.0 / 30.0, 1.0 / 16.0};
  bool was_read = false;
  for (const double lip_cm : {0.3, 0.5}) {
    for (int trial = 0; trial < 2; ++trial) {
      const Read now = drive(lip_cm, speeds[trial], ticks[trial], ClearTuning().ahead_min_rise_cm);
      const Read was = drive(lip_cm, speeds[trial], ticks[trial], 0.0);
      note(text("a lip of %.0f mm at %.0f cm/s, %.0f fps | read as a break %d (as it "
                "was %d) | still ahead %.2f deg (%.2f) | the carried wheels' ground "
                "taken %.2f cm higher (%.2f), %.2f cm in one tick (%.2f)",
                lip_cm * 10.0, speeds[trial], 1.0 / ticks[trial], now.grade_break ? 1 : 0,
                was.grade_break ? 1 : 0, now.most_ahead_deg, was.most_ahead_deg, now.most_rise_cm,
                was.most_rise_cm, now.most_step_cm, was.most_step_cm));
      check(text("A lip of %.0f mm under the leading wheels, then the trailing "
                 "ones, at %.0f cm/s: no break, nothing taken (%.2f cm)",
                 lip_cm * 10.0, speeds[trial], now.most_rise_cm),
            !now.grade_break && now.most_rise_cm == 0.0);
      was_read = was_read || (was.grade_break && was.most_step_cm >= 0.8);
    }
  }
  check("(As it was, such a lip read as a break and took most of a centimetre "
        "in one tick)",
        was_read);
  // (What a 1 cm threshold reads as: said, not asserted -- the plane really turns by a centimetre's
  // rise there.)
  {
    const Read now = drive(1.0, 30.0, 1.0 / 30.0, ClearTuning().ahead_min_rise_cm);
    const Read was = drive(1.0, 30.0, 1.0 / 30.0, 0.0);
    note(text("a threshold of 10 mm at 30 cm/s | read as a break %d (as it was "
              "%d) | still ahead %.2f deg (%.2f) | taken %.2f cm (%.2f), %.2f "
              "cm in one tick (%.2f)",
              now.grade_break ? 1 : 0, was.grade_break ? 1 : 0, now.most_ahead_deg,
              was.most_ahead_deg, now.most_rise_cm, was.most_rise_cm, now.most_step_cm,
              was.most_step_cm));
    check(text("A 10 mm threshold: no more is taken for it than was (%.2f cm "
               "against %.2f)",
               now.most_rise_cm, was.most_rise_cm),
          now.most_rise_cm <= was.most_rise_cm + 1.0e-9);
  }
  // What is taken for a break (a threshold, a short ramp up to a landing: the plane turns and turns
  // back within a span) is believed no further than it still reads: never more still to come than
  // the reading stands at, and what it may be off by before the break is taken for over.
  {
    const auto landing = [](double d, double rise_cm, double run_cm) {
      return clamp(d / run_cm, 0.0, 1.0) * rise_cm;
    };
    int believed = 0;
    double worst_over_deg = 0.0;
    double most_ahead_deg = 0.0;
    for (const double rise_cm : {1.0, 2.0, 3.0}) {
      for (int trial = 0; trial < 2; ++trial) {
        for (const bool ramp : {false, true}) {
          Clearance clear;
          for (double d = -20.0; d < 140.0; d += speeds[trial] * ticks[trial]) {
            const double pitch_deg = ramp ? rad_to_deg(atan((landing(d, rise_cm, 12.0) -
                                                             landing(d - kSpanCm, rise_cm, 12.0)) /
                                                            kSpanCm))
                                          : pitch_over(d, rise_cm);
            feed(clear, legs, pitch_deg, speeds[trial], ticks[trial]);
            if (clear.is_in_break()) {
              ++believed;
              most_ahead_deg = max(most_ahead_deg, clear.get_ahead_deg());
              worst_over_deg =
                  max(worst_over_deg, clear.get_ahead_deg() -
                                          (clear.get_break_now_deg() + clear.tuning.ahead_end_deg));
            }
          }
        }
      }
    }
    note(text("thresholds and landings of 1 to 3 cm | read as a break on %d ticks | "
              "most still ahead %.2f deg | most over what it reads as %.4f deg",
              believed, most_ahead_deg, worst_over_deg));
    check("(some of those are read as breaks)", believed > 0 && most_ahead_deg > 0.0);
    check(text("A break is believed no further than it still reads (%.4f deg "
               "over)",
               worst_over_deg),
          worst_over_deg <= 1.0e-9);
  }
  // A real foot is still read in time: of 12 deg, of 8 and of 5, at a walk
  // and at speed. How far past the foot, and how much of the break is read
  // as still to come half the span on.
  for (const double break_deg : {12.0, 8.0, 5.0}) {
    for (int trial = 0; trial < 2; ++trial) {
      Clearance clear;
      double found_at_cm = -1.0;
      double at_half = -1.0;
      for (double d = -20.0; d < 60.0; d += speeds[trial] * ticks[trial]) {
        feed(clear, legs, pitch_past(d, break_deg), speeds[trial], ticks[trial]);
        if (found_at_cm < 0.0 && clear.is_in_break()) {
          found_at_cm = d;
        }
        if (at_half < 0.0 && d >= 0.5 * kSpanCm) {
          at_half = clear.get_ahead_deg();
        }
      }
      const double true_left = break_deg - pitch_past(0.5 * kSpanCm, break_deg);
      note(text("a foot of %.0f deg at %.0f cm/s, %.0f fps | read as a break %.1f cm "
                "past it | half the span on, %.2f deg still to come (%.2f true)",
                break_deg, speeds[trial], 1.0 / ticks[trial], found_at_cm, at_half, true_left));
      // (Believed once the plane has turned 0.6 cm of rise more than when it first read as one, a
      // tick late at most: within 0.6 / tan(break), the 2.5 cm a gentle break takes to read as one
      // at all, and two ticks.)
      const double latest = 2.5 + 0.6 / tan_deg(break_deg) + 2.0 * speeds[trial] * ticks[trial];
      check(text("A foot of %.0f deg at %.0f cm/s: read within %.1f cm of it "
                 "(%.1f)",
                 break_deg, speeds[trial], latest, found_at_cm),
            found_at_cm >= 0.0 && found_at_cm <= latest);
      check(text("... half the span on, most of what is still to come is read, "
                 "and no more than there is (%.2f deg of %.2f)",
                 at_half, true_left),
            at_half >= 0.6 * true_left && at_half <= true_left + 0.8);
    }
  }
}

// Catches: a carried wheel's load not acted on (or acted on only once the
// model agrees), a standing leg or a leg being set down taken for one, a
// load too small to be a wheel on the ground, and what was found kept for
// good or dropped at once.
TEST_CASE("Level.Clear.ACarriedWheelThatBearsIsOnTheGround") {

  const double dt = 1.0 / 30.0;
  // Levelled on 6 deg: the plane asks the front pair 7.09 cm, it has 0.3 cm
  // of travel, so by the law's count it has 12 - 6.79 = 5.21 cm of
  // clearance: 2.71 over the least it is kept at.
  const double law_has_cm = 12.0 - (kFrontArmCm * tan_deg(6.0) - 0.3);
  std::vector<LegReach> legs = raised_pair_legs(12.0, 0.3);
  const auto loads = [&legs](double front_left, double others) {
    for (int index = 0; index < count(legs); ++index) {
      legs[index].load_n = index == 0 ? front_left : (index == 1 ? 0.0 : others);
    }
  };
  ClearInputs in;
  in.correction_deg = Vec2(6.0, 0.0);
  in.forward_cm_s = 30.0;
  in.forward_known = true;

  Clearance clear;
  loads(0.0, 500.0);
  clear.tick(legs, in, 2.5, dt);
  check("Nothing bears that should not: nothing found",
        !clear.is_bearing() && clear.get_found_cm(0) == 0.0);

  // Too little to be a wheel on the ground: 50 of 2050 N.
  loads(50.0, 500.0);
  clear.tick(legs, in, 2.5, dt);
  check("A carried wheel that bears a fortieth of the load is not on the ground",
        !clear.is_bearing() && clear.get_found_cm(0) == 0.0);

  // 300 of 2300 N: it is on the ground. At once the ground is taken as high
  // as leaves the leg its least clearance by the law's own count, and then
  // higher at 4 cm/s.
  loads(300.0, 500.0);
  clear.tick(legs, in, 2.5, dt);
  check("A carried wheel that bears is said to", clear.is_bearing());
  check_equal("... the ground under it found where the law's own limit binds, "
              "and a tick's rise",
              clear.get_found_cm(0), law_has_cm - 2.5 + 4.0 * dt, 1.0e-6);
  check_equal("... under that wheel alone", clear.get_found_cm(1), 0.0);
  check_equal("... and given with the leg", rise_of(clear, legs, 0), clear.get_found_cm(0), 1.0e-9);
  for (int index = 0; index < 30; ++index) {
    clear.tick(legs, in, 2.5, dt);
  }
  check_equal("... 4 cm/s higher for as long as it bears", clear.get_found_cm(0),
              law_has_cm - 2.5 + 4.0 * 31 * dt, 1.0e-6);
  for (int index = 0; index < 200; ++index) {
    clear.tick(legs, in, 2.5, dt);
  }
  check_equal("... and no higher than all the clearance its stance gave it", clear.get_found_cm(0),
              12.0, 1.0e-9);

  // Clear again: forgotten as the robot moves on -- to nothing over the travel
  // that brings the legs it stands on onto that ground and past it (the 45 cm
  // the wheel is carried beyond them, and their span of 45).
  loads(0.0, 500.0);
  clear.tick(legs, in, 2.5, dt);
  check("Clear of the ground: not bearing", !clear.is_bearing());
  for (int index = 0; index < 49; ++index) {
    clear.tick(legs, in, 2.5, dt);
  }
  check_equal("... what was found is forgotten with the distance travelled: "
              "half way there after 50 of the 90 cm",
              clear.get_found_cm(0), 12.0 - (12.0 / (kFrontLeverCm + kSpanCm)) * 30.0 * 50 * dt,
              1.0e-6);
  {
    // (As it was: 0.02 cm a cm, which keeps 12 cm of clearance written off for six metres.)
    Clearance slow;
    slow.tuning.bear_forget_spans = 0.0;
    // (Clear of the ground once: one that bears from the start is one the robot stands on.)
    loads(0.0, 500.0);
    slow.tick(legs, in, 2.5, dt);
    loads(300.0, 500.0);
    for (int index = 0; index < 300; ++index) {
      slow.tick(legs, in, 2.5, dt);
    }
    loads(0.0, 500.0);
    for (int index = 0; index < 50; ++index) {
      slow.tick(legs, in, 2.5, dt);
    }
    check_equal("... (with the span's rule off: 0.02 cm a cm, as it was)", slow.get_found_cm(0),
                12.0 - 0.02 * 30.0 * 50 * dt, 1.0e-6);
    // A body transient is not ground: with the attitude not believed to be the ground's (a base
    // braked hard, pitching onto the wheels it carries) a load finds nothing.
    Clearance braked;
    loads(0.0, 500.0);
    braked.tick(legs, in, 2.5, dt); // (clear once: carried, not stood on)
    ClearInputs hard = in;
    hard.body_trust = 0.2;
    loads(300.0, 500.0);
    for (int index = 0; index < 30; ++index) {
      braked.tick(legs, hard, 2.5, dt);
    }
    check("A base braked hard, pitched onto a wheel it carries: that is the "
          "body, nothing is found",
          !braked.is_bearing() && braked.get_found_cm(0) == 0.0);
    braked.tuning.bear_min_trust = 0.0;
    braked.tick(legs, hard, 2.5, dt);
    check("... (with that rule off the same load is taken for ground, as it was)",
          braked.is_bearing() && braked.get_found_cm(0) > 0.0);
    loads(0.0, 500.0);
  }
  in.forward_cm_s = 0.0;
  const double standing = clear.get_found_cm(0);
  for (int index = 0; index < 50; ++index) {
    clear.tick(legs, in, 2.5, dt);
  }
  check_equal("... and kept by a robot that stands where it found it", clear.get_found_cm(0),
              standing);

  // A stance being changed sets wheels down on purpose.
  loads(300.0, 500.0);
  in.stance_moving = true;
  clear.tick(legs, in, 2.5, dt);
  check("A wheel being set down by a stance change is not one that has met the "
        "ground",
        !clear.is_bearing() && clear.get_found_cm(0) == 0.0);
  in.stance_moving = false;

  // A leg that stands bears, of course.
  clear.tick(legs, in, 2.5, dt);
  check("(bearing again)", clear.is_bearing() && clear.get_found_cm(0) > 0.0);
  legs[0].support = true;
  clear.tick(legs, in, 2.5, dt);
  check("A leg that stands has nothing found under it",
        !clear.is_bearing() && clear.get_found_cm(0) == 0.0);
  legs[0].support = false;

  // A plant that cannot say; and the rule switched off.
  for (LegReach &leg : legs) {
    leg.load_n = -1.0;
  }
  clear.tick(legs, in, 2.5, dt);
  check("Loads not known: nothing bears", !clear.is_bearing());
  loads(300.0, 500.0);
  Clearance off;
  off.tuning.bearing = false;
  off.tick(legs, in, 2.5, dt);
  check("Switched off: nothing bears, nothing found",
        !off.is_bearing() && off.get_found_cm(0) == 0.0 && rise_of(off, legs, 0) == 0.0);
}

// Catches: the chassis' speed along its heading taken unsigned, or along the
// world's axis rather than its own, or made up where no heading is known.
TEST_CASE("Level.Clear.MotionSenseSaysWhichWayTheChassisIsGoing") {
  using namespace rammp::level;

  MotionSense motion;
  motion.tick(Vec3d(0.0, 0.0, 5.0), Vec2(1.0, 0.0), 0.0);
  check_not("One reading: no way known yet", motion.has_forward());
  motion.tick(Vec3d(3.0, 0.0, 5.0), Vec2(1.0, 0.0), 0.1);
  check("Going forward: known", motion.has_forward());
  check_equal("Going forward: +30 cm/s", motion.get_forward_cm_s(), 30.0, 1.0e-9);
  motion.tick(Vec3d(1.0, 0.0, 5.0), Vec2(1.0, 0.0), 0.2);
  check_equal("Backing: -20 cm/s", motion.get_forward_cm_s(), -20.0, 1.0e-9);
  check_equal("... with the speed still 20", motion.get_speed_cm_s(), 20.0, 1.0e-9);
  // Heading +Y, moving +Y: forward; moving -X: sideways, no forward speed.
  motion.tick(Vec3d(1.0, 4.0, 5.0), Vec2(0.0, 1.0), 0.3);
  motion.tick(Vec3d(1.0, 8.0, 5.0), Vec2(0.0, 1.0), 0.4);
  check_equal("Along its own heading, wherever that points", motion.get_forward_cm_s(), 40.0,
              1.0e-9);
  motion.tick(Vec3d(-2.0, 8.0, 5.0), Vec2(0.0, 1.0), 0.5);
  check_equal("Carried sideways: no forward speed", motion.get_forward_cm_s(), 0.0, 1.0e-9);
  check_equal("... though it moves", motion.get_speed_cm_s(), 30.0, 1.0e-9);
  motion.tick(Vec3d(-2.0, 12.0, 5.0), Vec2{}, 0.6);
  check("No heading: the way is not known",
        !motion.has_forward() && motion.get_forward_cm_s() == 0.0);
}

// Catches: a carried leg's clearance counted as its stance gave it where the
// ground is known to lie higher under it; and that rise not bought back by
// the ride height.
TEST_CASE("Level.Clear.AllocateCountsAGroundThatLiesHigherUnderACarriedLeg") {

  Tuning tuning;
  tuning.max_correction_deg = Vec2(20.0, 20.0);
  // 0.3 cm of travel and 12 - 2.5 cm of clearance to lose: 9.8 cm, and 8 deg
  // asks the front pair 9.49.
  std::vector<LegReach> legs = raised_pair_legs(12.0, 0.3);
  Allocation whole =
      allocate(legs, std::span<const ClearancePoint>(), Vec2(8.0, 0.0), tuning, 0.0, 0.0);
  check_equal("8 deg nose up fits the front pair's clearance", whole.fraction, 1.0);

  // The ground 3 cm higher under the front pair: 6.8 cm to lose, 5.75 deg.
  legs[0].ground_rise_cm = 3.0;
  legs[1].ground_rise_cm = 3.0;
  const Allocation cut =
      allocate(legs, std::span<const ClearancePoint>(), Vec2(8.0, 0.0), tuning, 0.0, 0.0);
  const double fits_deg = rad_to_deg(atan(6.8 / kFrontArmCm));
  check_equal("With the ground 3 cm higher under it: the correction cut to "
              "what leaves its clearance",
              cut.applied_deg.x(), fits_deg, 0.01);
  check("... said as a raised wheel's clearance",
        cut.limit == ReachLimit::LIFTED_CLEARANCE &&
            (cut.limiting_leg == 0 || cut.limiting_leg == 1));
  const TiltGoal goal =
      wanted_tilt_goal_with_limit(Vec2(8.0, 0.0), legs, std::span<const ClearancePoint>(), tuning);
  check(text("... and the base's wanted tilt takes the rest (%.2f deg)", goal.goal_deg.x()),
        goal.goal_deg.x() >= 8.0 - fits_deg - 0.05 && goal.limit == ReachLimit::LIFTED_CLEARANCE);

  // With 3 cm of ride height allowed: the chassis is raised by what is short.
  tuning.ride_height_up_cm = 3.0;
  const Allocation raised =
      allocate(legs, std::span<const ClearancePoint>(), Vec2(8.0, 0.0), tuning, 0.0, 10.0);
  check_equal("With ride height allowed: all of it fits", raised.fraction, 1.0);
  check_equal("... the chassis raised by what the front pair is short", raised.height_cm,
              kFrontArmCm * tan_deg(8.0) - 6.8, 0.01);

  // A rise that is not one.
  legs[0].ground_rise_cm = -5.0;
  legs[1].ground_rise_cm = -5.0;
  tuning.ride_height_up_cm = 0.0;
  const Allocation same =
      allocate(legs, std::span<const ClearancePoint>(), Vec2(9.0, 0.0), tuning, 0.0, 0.0);
  check_equal("A ground taken LOWER under a carried leg buys no clearance", same.applied_deg.x(),
              rad_to_deg(atan(9.8 / kFrontArmCm)), 0.01);
}

// Catches: a leg stopped at the end of its travel counted, in the last word
// on the legs' rate, as moving by the ride height still held back. On a
// carried pair that is slow and on its retract stop -- the pair the ride
// height is raised for -- that holds every step to a crawl, the ride height
// falls further behind the allocation with every step while the plane does
// not, and the pair is set down on the slope.
TEST_CASE("Level.Clear.AStoppedLegDoesNotHoldTheRideHeightBack") {

  // The front pair 12 cm clear, on its stop, and slow (3 cm/s). 11 deg nose
  // up asks it 13.1 cm; it may lose 9.5: the chassis must come up 3.6 cm.
  const double needed_cm = kFrontArmCm * tan_deg(11.0) - 9.5;
  double lag_cm[2] = {0.0, 0.0};
  double least_clear_cm[2] = {1.0e6, 1.0e6};
  double end_clear_cm[2] = {0.0, 0.0};
  double end_off_deg[2] = {0.0, 0.0};
  for (int pass = 0; pass < 2; ++pass) {
    Rig rig(raised_pair_legs(12.0, 0.0, 3.0));
    rig.tuning.max_correction_deg = Vec2(20.0, 20.0);
    rig.tuning.ride_height_up_cm = 4.0;
    rig.state.clear.tuning = as_it_was();
    rig.state.clear.tuning.real_moves = pass == 1;
    rig.in.speed_cm_s = 30.0;
    rig.in.stick = true;
    // The ground comes up 11 deg at 4 deg/s, and stays.
    for (int index = 0; index < 16 * 9; ++index) {
      rig.ground_deg[0] = min(11.0, 4.0 * index * kFrame);
      const Outputs out = rig.step(kFrame);
      // (Reset by the law's own start: the test's switches go back on.)
      rig.state.clear.tuning = as_it_was();
      rig.state.clear.tuning.real_moves = pass == 1;
      lag_cm[pass] = max(lag_cm[pass], out.ride_cm - rig.ride_of_offsets());
      least_clear_cm[pass] = min(least_clear_cm[pass], rig.clearance_by_commands(0));
    }
    end_clear_cm[pass] = rig.clearance_by_commands(0);
    end_off_deg[pass] = inclination(rig.attitude());
  }
  note(text("11 deg nose up coming on at 4 deg/s, the front pair on its stop, %.2f "
            "cm of ride height needed | as it was: the offsets' ride height %.2f cm "
            "behind the allocation's at most, the pair %.2f cm over the standing "
            "legs' plane at least (%.2f at the end), base %.2f deg off | now: %.2f "
            "cm behind, %.2f cm at least (%.2f at the end), %.2f deg off",
            needed_cm, lag_cm[0], least_clear_cm[0], end_clear_cm[0], end_off_deg[0], lag_cm[1],
            least_clear_cm[1], end_clear_cm[1], end_off_deg[1]));
  check(text("As it was: the ride height falls far behind the allocation's "
             "(%.2f cm)",
             lag_cm[0]),
        lag_cm[0] >= 1.5);
  check(text("As it was: the front pair is brought down to the standing legs' "
             "plane (%.2f cm over it)",
             least_clear_cm[0]),
        least_clear_cm[0] <= 1.0);
  check(text("Now: the ride height keeps pace with the allocation's (%.2f cm "
             "behind at most)",
             lag_cm[1]),
        lag_cm[1] <= 0.6);
  check(text("Now: the front pair keeps its clearance (%.2f cm at least)", least_clear_cm[1]),
        least_clear_cm[1] >= 2.5 - 0.6);
  check_equal("Now: ... and rests on it", end_clear_cm[1], 2.5, 0.15);
  check(text("Now: level (%.2f deg off)", end_off_deg[1]), end_off_deg[1] <= 0.3);
}

// Catches: a ride height that follows a correction still being trimmed
// counted as "held back" for the hair of it left over every step: the
// integral is then held on every step the correction moves at all, and a
// base that needs a trim (a leg model a little off, what a grade break wound
// into the integral) rests off level instead of being trimmed.
TEST_CASE("Level.Clear.ARideHeightInUseDoesNotHoldTheIntegral") {

  // On 10 deg nose up with the front pair on its stop: 2.4 cm of ride height
  // in use, and more or less of it with every hundredth of a degree the
  // correction moves. The joints make nine tenths of their offsets: the
  // integral has a degree to find.
  double off_deg[2] = {0.0, 0.0};
  double trim_deg[2] = {0.0, 0.0};
  int held[2] = {0, 0};
  for (int pass = 0; pass < 2; ++pass) {
    Rig rig(raised_pair_legs(12.0, 0.0));
    rig.tuning.max_correction_deg = Vec2(20.0, 20.0);
    rig.tuning.ride_height_up_cm = 6.0;
    rig.joint_share = 0.9;
    rig.ground_deg = Vec2(10.0, 0.0);
    rig.in.speed_cm_s = 30.0;
    rig.in.stick = true;
    Outputs out;
    for (int index = 0; index < 16 * 12; ++index) {
      rig.state.clear.tuning = as_it_was();
      rig.state.clear.tuning.real_moves = pass == 1;
      out = rig.step(kFrame);
      held[pass] += index >= 16 * 10 && out.rate_limited ? 1 : 0;
    }
    off_deg[pass] = inclination(rig.attitude());
    trim_deg[pass] = rig.state.loop.get_integral().x();
  }
  note(text("10 deg nose up, 2.4 cm of ride height in use, joints that make "
            "0.9 of their offsets, after 12 s | as it was: %.2f deg off level, "
            "the integral at %.2f deg, the legs said to be outrun on %d of the "
            "last 32 frames | now: %.2f deg off, %.2f deg, %d frames",
            off_deg[0], trim_deg[0], held[0], off_deg[1], trim_deg[1], held[1]));
  check(text("As it was: the base rests off level, outside the loop's dead "
             "band (%.2f deg)",
             off_deg[0]),
        off_deg[0] >= (kSinglePrecision ? 0.2 : 0.3));
  check(text("As it was: ... the legs said to be outrun while they all but "
             "stand still (%d frames of 32)",
             held[0]),
        held[0] >= 16);
  check(text("Now: trimmed to the dead band (%.2f deg off)", off_deg[1]), off_deg[1] <= 0.2);
  check(text("Now: ... by the integral (%.2f deg)", trim_deg[1]), trim_deg[1] >= 0.6);
  check_equal("Now: ... and nothing said of the legs being outrun", held[1], 0);
}

// Catches: a carried leg's clearance counted from the standing legs'
// commands where their joints stand off them under the load (the chassis is
// then lower, and the ground nearer the carried wheel, than the baselines
// say).
TEST_CASE("Level.Clear.ACarriedLegsClearanceIsCountedFromWhereTheJointsSag") {

  // The four legs it stands on have joints that stand 0.8 cm retracted under
  // the load: the chassis sits 0.8 cm lower than its commands say, and so
  // does the front pair over the ground. Parked 9 deg nose up, the front pair
  // on its stop and 12 cm clear by its baseline: 9.5 cm to lose by the
  // commands (8.01 deg), 8.7 by the joints (7.34 deg).
  double applied_deg[2] = {0.0, 0.0};
  double true_clear_cm[2] = {0.0, 0.0};
  for (int pass = 0; pass < 2; ++pass) {
    Rig rig(raised_pair_legs(12.0, 0.0));
    rig.sag_cm[2] = rig.sag_cm[3] = rig.sag_cm[4] = rig.sag_cm[5] = 0.8;
    for (int index = 0; index < count(rig.legs); ++index) {
      rig.legs[index].measured_z = rig.legs[index].base_z + rig.sag_cm[index];
    }
    rig.tuning.max_correction_deg = Vec2(20.0, 20.0);
    rig.ground_deg = Vec2(9.0, 0.0);
    Outputs out;
    for (int index = 0; index < 16 * 12; ++index) {
      rig.state.clear.tuning = as_it_was();
      rig.state.clear.tuning.sag = pass == 1;
      out = rig.step(kFrame);
    }
    applied_deg[pass] = out.applied_deg.x();
    true_clear_cm[pass] = rig.clearance_by_commands(0);
    if (pass == 1) {
      check("With the sag counted: said as being at reach, on a raised wheel's "
            "clearance",
            out.status == Status::AT_REACH && out.reach_limit == ReachLimit::LIFTED_CLEARANCE);
    }
  }
  note(text("parked 9 deg nose up, the standing legs' joints 0.8 cm retracted "
            "under the load | by the commands: %.2f deg corrected, the front "
            "pair really %.2f cm clear | by the joints: %.2f deg, %.2f cm",
            applied_deg[0], true_clear_cm[0], applied_deg[1], true_clear_cm[1]));
  check_equal("By the commands alone: 8.0 deg corrected", applied_deg[0],
              rad_to_deg(atan(9.5 / kFrontArmCm)), 0.15);
  check(
      text("... which leaves the front pair under its least clearance (%.2f cm)", true_clear_cm[0]),
      true_clear_cm[0] <= 2.5 - 0.6);
  check_equal("By the joints: 7.3 deg corrected", applied_deg[1],
              rad_to_deg(atan(8.7 / kFrontArmCm)), 0.15);
  check_equal("... and the front pair really at its least clearance", true_clear_cm[1], 2.5, 0.25);
}

// Catches: a carried wheel on the ground left there (the correction that
// holds it down kept, the drive at full speed, a rest declared, nothing
// said), and what it took to lift it kept for good.
TEST_CASE("Level.Clear.TheLawDoesNotTakeABrakedBodyForGround") {

  // The law itself: braked hard, the base pitches onto a wheel it carries. While the ground's
  // reading is not believed for that (the body's transient), the load on that wheel is the body's
  // too: nothing bears. Once the reading is believed again and the wheel still bears, it does.
  Rig rig(raised_pair_legs(12.0, 0.3));
  rig.tuning.max_correction_deg = Vec2(20.0, 20.0);
  rig.ground_deg = Vec2(6.0, 0.0);
  rig.in.speed_cm_s = 30.0;
  rig.in.forward_cm_s = 30.0;
  rig.in.forward_known = true;
  rig.in.asked_speed_cm_s = 30.0;
  rig.in.stick = true;
  const auto switches = [&rig]() {
    rig.state.clear.tuning = as_it_was();
    rig.state.clear.tuning.bearing = true;
  };
  const auto loads = [&rig](double front_left) {
    for (int index = 0; index < count(rig.legs); ++index) {
      rig.legs[index].load_n = index == 0 ? front_left : (index == 1 ? 0.0 : 500.0);
    }
  };
  loads(0.0);
  Outputs out;
  for (int index = 0; index < 16 * 6; ++index) {
    switches();
    out = rig.step(kFrame);
  }
  check("levelled on 6 deg, nothing bears", out.status == Status::LEVELLING && !out.carried_bears);
  check("(the rule is on: a body's transient is not taken for ground)",
        rig.state.clear.tuning.bear_min_trust > 0.0);
  // 30 to 5 cm/s in a tick (400 cm/s^2): not believed at all, then an eighth more a tick.
  rig.in.speed_cm_s = rig.in.forward_cm_s = 5.0;
  loads(300.0);
  int first_said = -1;
  for (int index = 0; index < 16; ++index) {
    switches();
    out = rig.step(kFrame);
    if (first_said < 0 && out.carried_bears) {
      first_said = index;
    }
  }
  note(text("braked from 30 to 5 cm/s in a tick with 300 N on a carried wheel: "
            "said to bear on tick %d after it",
            first_said));
  check(text("While the body's transient lasts the wheel is not taken to bear "
             "(first said on tick %d)",
             first_said),
        first_said >= 3);
  check("... and once the reading is believed again, it is", first_said >= 0 && first_said <= 8);
}

TEST_CASE("Level.Clear.TheLawGivesABearingWheelItsClearanceBack") {

  for (int pass = 0; pass < 2; ++pass) {
    const bool rule = pass == 1;
    const char *trial = rule ? "the rule on" : "the rule off";
    Rig rig(raised_pair_legs(12.0, 0.3));
    rig.tuning.max_correction_deg = Vec2(20.0, 20.0);
    rig.ground_deg = Vec2(6.0, 0.0);
    rig.in.speed_cm_s = 30.0;
    rig.in.forward_cm_s = 30.0;
    rig.in.forward_known = true;
    rig.in.asked_speed_cm_s = 30.0;
    rig.in.stick = true;
    const auto switches = [&rig, rule]() {
      rig.state.clear.tuning = as_it_was();
      rig.state.clear.tuning.bearing = rule;
    };
    const auto loads = [&rig](double front_left) {
      for (int index = 0; index < count(rig.legs); ++index) {
        rig.legs[index].load_n = index == 0 ? front_left : (index == 1 ? 0.0 : 500.0);
      }
    };
    loads(0.0);
    Outputs out;
    for (int index = 0; index < 16 * 6; ++index) {
      switches();
      out = rig.step(kFrame);
    }
    check(text("%s: levelled on 6 deg, inside reach, nothing said", trial),
          inclination(rig.attitude()) <= 0.3 && out.status == Status::LEVELLING &&
              !out.carried_bears && out.speed_scale >= 0.99);

    // The front left wheel is on the ground all the same (the model is wrong).
    loads(300.0);
    double least_scale = 1.0;
    bool said = false;
    // (The rig's drive answers the scale: a drive is led down, never asked
    // for much less than the speed there is.)
    const auto drive = [&rig](const Outputs &last) {
      rig.in.speed_cm_s = rig.in.forward_cm_s = 30.0 * last.speed_scale;
    };
    for (int index = 0; index < 16 * 2; ++index) {
      switches();
      out = rig.step(kFrame);
      drive(out);
      least_scale = min(least_scale, out.speed_scale);
      said = said || out.carried_bears;
    }
    note(text("%s | a carried wheel bearing 300 N for 2 s on 6 deg | corrected "
              "%.2f deg, base %.2f deg off, least scale %.2f, said %d, status "
              "%d (limit %d)",
              trial, out.applied_deg.x(), inclination(rig.attitude()), least_scale, said ? 1 : 0,
              static_cast<int>(out.status), static_cast<int>(out.reach_limit)));
    if (!rule) {
      check("The rule off: the wheel is left on the ground, the correction as "
            "it was",
            out.applied_deg.x() >= 5.8 && !said && least_scale >= 0.99);
      continue;
    }
    check("A carried wheel bears: said", said && out.carried_bears);
    // 2 s at 4 cm/s, from the 2.71 cm the law's count had over: all of the
    // clearance its stance gave it. The correction is what its travel alone follows.
    check(text("... the correction given back (%.2f deg left)", out.applied_deg.x()),
          out.applied_deg.x() <= 1.5);
    check("... as a raised wheel's clearance, at reach",
          (out.status == Status::AT_REACH || out.status == Status::PAST_REACH) &&
              out.reach_limit == ReachLimit::LIFTED_CLEARANCE);
    check(text("... the drive asked for its slowest (%.2f)", least_scale),
          least_scale <= rig.tuning.min_speed_scale + 0.01);

    // It comes clear, and the robot drives on: what was found is forgotten
    // with the distance, and the base comes back to level.
    loads(0.0);
    double driven_cm = 0.0;
    for (int index = 0;
         index < 16 * 90 && !(inclination(rig.attitude()) <= 0.3 && out.speed_scale >= 0.99);
         ++index) {
      switches();
      out = rig.step(kFrame);
      drive(out);
      driven_cm += rig.in.speed_cm_s * kFrame;
    }
    note(text("%s | clear again: level and at full speed %.0f cm on", trial, driven_cm));
    check(text("Clear again and driven on (%.0f cm): level again (%.2f deg "
               "off, %.2f corrected)",
               driven_cm, inclination(rig.attitude()), out.applied_deg.x()),
          inclination(rig.attitude()) <= 0.3 && !out.carried_bears);
    check(text("... and the drive let go (%.2f)", out.speed_scale), out.speed_scale >= 0.99);
  }

  // Standing at rest, levelled, nothing being written: a carried wheel that
  // comes to bear (the ground under it rises, something is pushed under it)
  // ends the rest, and is given its clearance back all the same.
  {
    Rig rig(raised_pair_legs(12.0, 0.3));
    rig.tuning.max_correction_deg = Vec2(20.0, 20.0);
    rig.ground_deg = Vec2(6.0, 0.0);
    for (int index = 0; index < count(rig.legs); ++index) {
      rig.legs[index].load_n = index < 2 ? 0.0 : 500.0;
    }
    Outputs out;
    for (int index = 0; index < 16 * 8; ++index) {
      out = rig.step(kFrame);
    }
    check("At rest on 6 deg: settled, nothing written",
          out.status == Status::SETTLED && out.quiet && !out.write);
    rig.legs[0].load_n = 300.0;
    out = rig.step(kFrame);
    out = rig.step(kFrame);
    check("A carried wheel comes to bear: the rest is over, and it is said",
          !out.quiet && out.write && out.carried_bears);
    for (int index = 0; index < 16 * 2; ++index) {
      out = rig.step(kFrame);
    }
    check(text("... and the correction is given back (%.2f deg left)", out.applied_deg.x()),
          out.applied_deg.x() <= 1.5);
  }
}

// Catches, on a made-up robot driven up a ramp its raised front wheels could
// not clear if it were levelled all the way: the ride height that never
// arrives (the stopped pair counted as moving), on the ramp itself.
TEST_CASE("Level.Clear.DryRun.RaisedWheelsStayOffARampTheRideHeightIsRaisedFor") {

  // The front pair 12 cm clear, 0.3 cm short of its stop, 3 cm/s. An 11 deg
  // ramp asks it 13.1 cm, it may lose 9.8: 3.3 cm of ride height, of 4 allowed.
  const sim::Robot robot = raised_front_robot(12.0, 0.3, 3.0);
  const sim::Ground course = ramp(11.0, 500.0);
  sim::Options was = run_options(30.0, 560.0, as_it_was());
  was.tuning.ride_height_up_cm = 4.0;
  was.tuning.max_correction_deg = Vec2(20.0, 20.0);
  sim::Options now = was;
  now.clear = ClearTuning();
  sim::Options off_options = was;
  off_options.enabled_at_start = false;
  const sim::Result before = sim::run(robot, course, was);
  const sim::Result after = sim::run(robot, course, now);
  const sim::Result off = sim::run(robot, course, off_options);
  note(figures("an 11 deg ramp at 30 cm/s, 4 cm of ride height allowed, the assist off", off));
  note(figures("... on, as it was", before));
  note(figures("... on, now", after));
  double most_ride[2] = {0.0, 0.0};
  double end_tilt[2] = {0.0, 0.0};
  for (int which = 0; which < 2; ++which) {
    for (const sim::Sample &sample : (which == 0 ? before : after).trace) {
      most_ride[which] = max(most_ride[which], sample.out.ride_cm);
      if (sample.travel_cm >= 450.0) {
        end_tilt[which] = max(end_tilt[which], inclination(sample.true_attitude_deg));
      }
    }
  }
  check("Off: the raised wheels clear this ramp",
        off.carried_touch_seconds == 0.0 && off.min_carried_gap_cm >= 2.0);
  check(text("As it was: the levelled robot sets its raised wheels down on the "
             "ramp (%.2f s on it)",
             before.carried_touch_seconds),
        before.carried_touch_seconds >= 1.0);
  check(text("... while its allocation believes the chassis raised (%.2f cm)", most_ride[0]),
        most_ride[0] >= 3.0);
  check(text("Now: never on the ground (%.2f s), %.2f cm over it at least",
             after.carried_touch_seconds, after.min_carried_gap_cm),
        after.carried_touch_seconds == 0.0 && after.min_carried_gap_cm >= 1.5);
  check(text("Now: level on the ramp (%.2f deg off at most from 3 m up it)", end_tilt[1]),
        end_tilt[1] <= 0.5);
  check("Now: every pose a stable rest, no fault",
        after.unstable_frames == 0 && !after.ever_faulted);
}

// Catches, on a made-up robot whose raised front wheels clear the foot of a
// ramp by half a centimetre when it is NOT levelled: the levelled robot
// setting them down on the ramp's foot (the plane through the standing wheels
// taken for the ground ahead of them), on a slope its legs level in full once
// the whole robot is on it; and, with that rule off, a wheel that has come
// down left there for want of the load being acted on.
TEST_CASE("Level.Clear.DryRun.TheFootOfARampIsNoWorseLevelledThanNot") {

  // The front pair 6 cm clear and on its stop. At the foot of 7 deg the
  // ground 45 cm ahead of the centre wheels is 5.5 cm up: not levelled, the
  // pair clears it by half a centimetre. Levelled, it may lose 3.5 cm to the
  // plane (2.97 deg), and has none to lose while the foot passes.
  const sim::Robot robot = raised_front_robot(6.0, 0.0, 3.0);
  const sim::Ground course = ramp(7.0, 400.0);
  for (const double speed : {20.0, 60.0}) {
    sim::Options was = run_options(speed, 420.0, as_it_was());
    was.tuning.max_correction_deg = Vec2(20.0, 20.0);
    was.leg_loads = true;
    sim::Options off_options = was;
    off_options.enabled_at_start = false;
    sim::Options ahead = was;
    ahead.clear.real_moves = true;
    ahead.clear.ahead = true;
    sim::Options bearing = was;
    bearing.clear.real_moves = true;
    bearing.clear.bearing = true;
    sim::Options all = was;
    all.clear = ClearTuning();
    const sim::Result off = sim::run(robot, course, off_options);
    const sim::Result before = sim::run(robot, course, was);
    const sim::Result with_ahead = sim::run(robot, course, ahead);
    const sim::Result with_bearing = sim::run(robot, course, bearing);
    const sim::Result whole = sim::run(robot, course, all);
    const std::string trial = text("the foot of 7 deg at %.0f cm/s", speed);
    note(figures(trial + ", the assist off", off));
    note(figures(trial + ", on, as it was", before));
    note(figures(trial + ", on, the ground ahead counted", with_ahead));
    note(figures(trial + ", on, a bearing wheel acted on (alone)", with_bearing));
    note(figures(trial + ", on, now", whole));

    check(text("%s, off: the raised wheels clear the foot, just (%.2f cm)", trial,
               off.min_carried_gap_cm),
          off.carried_touch_seconds == 0.0 && off.min_carried_gap_cm >= 0.3 &&
              off.min_carried_gap_cm <= 0.8);
    // (How far under the unlevelled robot's the clearance may come: what
    // the legs take off it in the first centimetres of a break, before any
    // turning of the plane can have been read.)
    const double first_sign_cm = 0.25;
    if (speed <= 20.0) {
      // At a walk the legs keep the base level through the foot, and as
      // it was that sets the raised wheels down on it. (At speed the
      // legs lag the ground, and the lag is what kept them off.)
      check(text("%s, as it was: levelled, they are set down on it (%.2f s)", trial,
                 before.carried_touch_seconds),
            before.carried_touch_seconds >= 0.3);
      // A bearing wheel acted on, with nothing looking ahead: a touch, and no more.
      check(text("%s, a bearing wheel acted on: said (%.2f s)", trial,
                 with_bearing.carried_bears_said_seconds),
            with_bearing.carried_bears_said_seconds > 0.0);
      check(text("%s, ... and on the ground for a touch only (%.2f s at a "
                 "stretch; %.2f as it was)",
                 trial, with_bearing.longest_carried_touch_seconds,
                 before.longest_carried_touch_seconds),
            with_bearing.longest_carried_touch_seconds <= 0.35 &&
                with_bearing.longest_carried_touch_seconds <=
                    0.5 * before.longest_carried_touch_seconds);
    }
    // The ground ahead counted: no worse than not levelled.
    check(text("%s, the ground ahead counted: never on the ground (%.2f s)", trial,
               with_ahead.carried_touch_seconds),
          with_ahead.carried_touch_seconds == 0.0);
    check(text("%s, ... and as clear of the foot as not levelled (%.2f cm, "
               "%.2f off)",
               trial, with_ahead.min_carried_gap_cm, off.min_carried_gap_cm),
          with_ahead.min_carried_gap_cm >= off.min_carried_gap_cm - first_sign_cm);
    // All of it: as the ground ahead alone, and on the slope the legs level what their reach
    // allows.
    check(text("%s, now: never on the ground (%.2f s), %.2f cm clear at least", trial,
               whole.carried_touch_seconds, whole.min_carried_gap_cm),
          whole.carried_touch_seconds == 0.0 &&
              whole.min_carried_gap_cm >= off.min_carried_gap_cm - first_sign_cm);
    check(text("%s, now: nothing said of a wheel on the ground (%.2f s)", trial,
               whole.carried_bears_said_seconds),
          whole.carried_bears_said_seconds == 0.0);
    double on_slope_deg = 0.0;
    double on_slope_correction = 0.0;
    for (const sim::Sample &sample : whole.trace) {
      if (sample.travel_cm >= 330.0) {
        on_slope_deg = max(on_slope_deg, inclination(sample.true_attitude_deg));
        on_slope_correction = sample.out.applied_deg.x();
      }
    }
    // (2.97 of the 7 deg is what the pair's clearance allows on the steady slope.)
    check(text("%s, now: on the slope the legs level what the raised wheels' "
               "clearance allows again (%.2f deg corrected, %.2f off)",
               trial, on_slope_correction, on_slope_deg),
          on_slope_correction >= 2.7 && on_slope_deg <= 7.0 - 2.7 + 0.3);
    check(text("%s, now: every pose a stable rest, no fault", trial),
          whole.unstable_frames == 0 && !whole.ever_faulted);
  }
}
