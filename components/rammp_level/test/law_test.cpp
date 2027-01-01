// Tests for the level assist's whole per-tick law (rammp_level/law.hpp):
// Law::step run once a frame round a toy base.
//
// Switching on with no bump and off onto the baseline exactly; a fold and an
// adopt that move nothing; the terrain estimate fed what the joints did, not
// what they were told; the hold while the attitude is missing; the rest at
// standstill; a base wired backwards caught and latched off; a slope past the
// legs' reach; a step in which no time passes; and the rules a review found
// unguarded or wrong (the seat trim, the integral's gates, each limit on the
// legs' rate, the level reference, a leg that is not a number, a release
// taken back, a correction held at its per-axis limit); a knock, and the pitch
// of a base being braked, left to pass where ground on the move is followed;
// no rest while a stance moves under the base; a release that ends without a
// step; the wanted attitude kept waiting while a drive mode's stance changes;
// a hand-back's plane taken up with the offsets left on the legs; and a rest
// that is on level, not on the deadband's edge. Every number is made up -- the
// made-up six-wheeled robot of the curb's tests (corners 90 cm apart fore/aft
// and 50 across, the middle pair 54 across), on 9 cm wheels -- no robot's own.
//
// Beside each test is the one change to the law it must catch.

#include "check.hpp"

#include "rammp_level/allocate.hpp"
#include "rammp_level/law.hpp"
#include "rammp_level/types.hpp"

#include <limits>

using namespace rammp;
using namespace rammp::test;

namespace {
using namespace rammp::level;

/** The law's tick in these tests (s): a slow editor's. */
constexpr Real kFrame = 1.0 / 16.0;

/**
 * A toy base. The ground under it has the attitude ground_deg; the legs'
 * joints follow their commands (baseline + offset) with a first-order lag,
 * reaching joint_share of each offset; and the base reads the ground less
 * the plane the joints have made -- plus it, with Sense -1, for a base
 * wired backwards. It also does the shell's part of a fold and of an
 * adopt.
 */
struct Toy {
  std::vector<LegReach> legs;
  LegValues offset;
  Vec2 ground_deg = Vec2{};
  Real sense = 1.0;
  Real joint_share = 1.0;
  Real lag_seconds = 0.05;
  /** The attitude can be read; and reads as a number. */
  bool readable = true;
  bool number = true;
  /** Added to the attitude as read (a spike, a sensor's error); the base
   *  itself is not moved by it. */
  Vec2 reading_offset_deg = Vec2{};
  /** Underside points the law is given; none unless a test adds some. */
  std::vector<ClearancePoint> points;
  /** Spoils the legs or the points as the law is GIVEN them (the toy's
   *  own stay good), for a plant that hands over something that is not
   *  a number. */
  std::function<void(std::vector<LegReach> &, std::vector<ClearancePoint> &)> spoil;
  std::vector<LegReach> given_legs;
  std::vector<ClearancePoint> given_points;
  /** Spoils anything else the law is given. */
  std::function<void(Inputs &)> spoil_inputs;

  Tuning tuning;
  LawState state;
  /** The switch, the mode, the speed and the stick are the test's to
   *  set; the legs and the attitude are filled in by Step. */
  Inputs in;

  /** travel_cm of travel either side of the stance on every leg. */
  explicit Toy(Real travel_cm) {
    const Vec2 wheel_xy[6] = {Vec2(45.0, -25.0), Vec2(45.0, 25.0),   Vec2(0.0, -27.0),
                              Vec2(0.0, 27.0),   Vec2(-45.0, -25.0), Vec2(-45.0, 25.0)};
    for (const Vec2 &wheel : wheel_xy) {
      LegReach &leg = legs.emplace_back();
      leg.xy = wheel;
      leg.base_z = -30.0;
      leg.measured_z = leg.base_z;
      leg.min_z = leg.base_z - travel_cm;
      leg.max_z = leg.base_z + travel_cm;
      leg.max_rate_cm_s = 12.0;
      leg.radius_cm = 9.0;
      offset.push_back(0.0);
    }
    in.enable = true;
    // The toy's ground is changed under a base that stands where it
    // is, which no ground does: the law would (rightly) take a step of
    // it for a knock and follow it only slowly. These tests are of the
    // rules that come after, so the toy's law takes its reading for
    // the ground at once; the gate has its own tests, which switch it
    // on (gate_on).
    state.ground.tuning.break_deg = 0.0;
  }

  /** The law's own ground gate, as the robots run it. */
  void gate_on() { state.ground.tuning = GroundTuning(); }

  Vec2 attitude() const { return ground_deg - measured_correction(legs) * sense; }

  /** Each leg's command: its baseline plus its offset (cm). */
  LegValues commands() const {
    LegValues out;
    for (int index = 0; index < count(legs); ++index) {
      out.push_back(legs[index].base_z + offset[index]);
    }
    return out;
  }

  /** One frame: the joints move, the law steps, the shell obeys. The
   *  one-shot inputs (yield, resume, cold reset) are cleared after. */
  Outputs step(Real dt) {
    const Real share =
        lag_seconds > 0.0 ? clamp(dt / lag_seconds, 0.0, 1.0) : (dt > 0.0 ? 1.0 : 0.0);
    for (int index = 0; index < count(legs); ++index) {
      const Real target = legs[index].base_z + offset[index] * joint_share;
      legs[index].measured_z += (target - legs[index].measured_z) * share;
    }
    given_legs = legs;
    given_points = points;
    if (spoil) {
      spoil(given_legs, given_points);
    }
    in.legs = given_legs;
    in.points = given_points;
    in.attitude_deg = number ? attitude() + reading_offset_deg : Vec2(nan_reading<Real>(), 0.0);
    in.attitude_valid = readable;
    if (spoil_inputs) {
      spoil_inputs(in);
    }
    const Outputs out = Law::step(in, dt, tuning, state);
    if (out.action == Action::FOLD) {
      for (int index = 0; index < count(legs); ++index) {
        legs[index].base_z += offset[index];
        offset[index] = 0.0;
      }
    }
    if (out.write && count(out.dz) == count(legs)) {
      offset = out.dz;
    }
    in.yield = false;
    in.resume = false;
    in.resume_has_plane = false;
    in.resume_dz = std::span<const Real>();
    in.cold_reset = false;
    return out;
  }

  /** Seconds of frames; returns the last frame's outputs. */
  Outputs run(Real seconds) {
    Outputs out;
    const int frames = max(1, round_to_int(seconds / kFrame));
    for (int index = 0; index < frames; ++index) {
      out = step(kFrame);
    }
    return out;
  }

  /**
   * The plant's part of a hand-back: the plane the baselines carry over
   * the stance (every leg at stance_z) is taken back out of them and
   * becomes the offsets, and the law is told so on the next Step.
   */
  void hand_back(Real stance_z) {
    std::vector<LegReach> carried = legs;
    for (LegReach &leg : carried) {
      leg.measured_z = leg.base_z;
      leg.base_z = stance_z;
    }
    const Vec2 plane_deg = measured_correction(carried);
    LegValues rebase;
    rigid_offsets(carried, plane_deg, rebase);
    for (int index = 0; index < count(legs); ++index) {
      legs[index].base_z -= rebase[index];
      offset[index] = rebase[index];
    }
    in.resume = true;
    in.resume_has_plane = true;
    in.resume_plane_deg = plane_deg;
    in.mode = Mode::ALLOWED;
  }
};

/** The largest difference between two sets of leg values (cm). */
Real max_difference(const LegValues &a, const LegValues &b) {
  Real most = count(a) == count(b) ? 0.0 : 1.0e6;
  const int num = min(count(a), count(b));
  for (int index = 0; index < num; ++index) {
    most = max(most, abs(a[index] - b[index]));
  }
  return most;
}

Real max_size(const LegValues &values) {
  Real most = 0.0;
  for (const Real value : values) {
    most = max(most, abs(value));
  }
  return most;
}

/**
 * Watches a correction being ramped out open loop: its rate, and how fast
 * that changes from one frame to the next, the ramp starting from rest.
 */
struct RampWatch {
  Vec2 last_applied = Vec2{};
  Vec2 last_rate = Vec2{};
  bool have = false;
  bool was_open = false;
  Real most_rate = 0.0;
  Real most_accel = 0.0;
  int frames = 0;

  void feed(const Outputs &out, Real dt) {
    if (out.open_loop && have) {
      const Vec2 rate = (out.applied_deg - last_applied) / dt;
      if (!was_open) {
        last_rate = Vec2{};
      }
      most_rate = max(most_rate, length(rate));
      most_accel = max(most_accel, length(rate - last_rate) / dt);
      last_rate = rate;
      ++frames;
    }
    was_open = out.open_loop;
    last_applied = out.applied_deg;
    have = true;
  }
};

void expect_state(const std::string &what, const Outputs &out, State state) {
  check_equal(text("%s: state", what), static_cast<int>(out.state), static_cast<int>(state));
}

void expect_action(const std::string &what, const Outputs &out, Action action) {
  check_equal(text("%s: action", what), static_cast<int>(out.action), static_cast<int>(action));
}

void expect_status(const std::string &what, const Outputs &out, Status status) {
  check_equal(text("%s: status", what), static_cast<int>(out.status), static_cast<int>(status));
}
} // namespace

// Catches: the wanted attitude starting at level rather than at the attitude
// as found (the whole slope asked of the legs on the first frame), the wanted
// attitude moved on the very step that set it, or a start that keeps an old
// correction.
TEST_CASE("Level.Law.EnableIsBumpless") {

  Toy toy(12.0);
  toy.ground_deg = Vec2(6.0, -3.0);
  toy.in.enable = false;

  Outputs out = toy.step(kFrame);
  expect_state("switched off", out, State::OFF);
  check_not("Off: the motors are not claimed", out.claim);
  check("Off: no offsets", max_size(out.dz) == 0.0);
  out = toy.step(kFrame);
  check_not("Off: nothing is written", out.write);

  toy.in.enable = true;
  out = toy.step(kFrame);
  expect_state("switched on", out, State::ACTIVE);
  expect_action("switched on", out, Action::START_FROM_ATTITUDE);
  check("On: the motors are claimed", out.claim);
  check_equal("On: an offset for every leg", count(out.dz), 6);
  check("On: the first offsets are zero", max_size(out.dz) <= 1.0e-9);
  check_equal("On: the wanted pitch is the pitch as found", out.wanted_deg.x(), 6.0, 1.0e-9);
  check_equal("On: the wanted roll is the roll as found", out.wanted_deg.y(), -3.0, 1.0e-9);
  check_equal("On: the ground is read as it is", out.ground_deg.x(), 6.0, 1.0e-9);

  // From there the base is walked to level on the tilt policy: the wanted
  // attitude within its rate and acceleration, the legs with no step.
  Vec2 last_wanted = out.wanted_deg;
  Vec2 last_rate = Vec2{};
  LegValues last_dz = out.dz;
  Real most_rate = 0.0;
  Real most_accel = 0.0;
  Real most_leg_step = 0.0;
  for (int index = 0; index < 96; ++index) {
    out = toy.step(kFrame);
    const Vec2 rate = (out.wanted_deg - last_wanted) / kFrame;
    most_rate = max(most_rate, length(rate));
    most_accel = max(most_accel, length(rate - last_rate) / kFrame);
    most_leg_step = max(most_leg_step, max_difference(out.dz, last_dz));
    last_wanted = out.wanted_deg;
    last_rate = rate;
    last_dz = out.dz;
  }
  check("The wanted attitude moves within its rate",
        most_rate <= toy.tuning.tilt_rate_deg_per_sec + slack(1.0e-6));
  check("... and within its acceleration",
        most_accel <= toy.tuning.tilt_accel_deg_per_sec2 + slack(1.0e-6, kCoarseAccel));
  // 3 deg/s at a 45 cm arm is 2.4 cm/s: 0.15 cm a frame. Twice that is a step.
  check("No leg steps on the way", most_leg_step <= 0.3);
  check("The wanted attitude ends level", length(out.wanted_deg) <= 1.0e-6);
  check("The base ends level", inclination(toy.attitude()) <= 0.2);
  expect_state("levelled", out, State::ACTIVE);
}

// Catches: a release that drops the offsets at once, one that ends before
// the correction is out or never ends (the integral's trim left in), a Clear
// that leaves a last offset on the motors, a release that skips the walk of
// the wanted attitude and ramps the correction straight out, and a ramp-out
// that starts or stops at full rate (the policy's acceleration not kept).
TEST_CASE("Level.Law.DisableEndsOnBaselineExactly") {

  Toy toy(12.0);
  toy.ground_deg = Vec2(6.0, -3.0);
  // Joints that come up a little short leave the integral holding a trim:
  // the part of the correction no ground explains, which a release that
  // only walked the wanted attitude back would never take out.
  toy.joint_share = 0.9;
  Outputs out = toy.run(8.0);
  check("Levelled first", inclination(toy.attitude()) <= 0.25);
  check("... with offsets on the legs", max_size(toy.offset) > 3.0);

  const Vec2 wanted_levelled = out.wanted_deg;
  toy.in.enable = false;
  out = toy.step(kFrame);
  expect_state("switched off", out, State::RELEASING);
  expect_action("switched off", out, Action::BEGIN_RELEASE);
  check("Releasing: still claimed", out.claim);

  Vec2 last_attitude = toy.attitude();
  Vec2 last_wanted = out.wanted_deg;
  // The wanted attitude was at rest on level; the step just taken is the
  // first of its walk.
  Vec2 last_wanted_rate = (out.wanted_deg - wanted_levelled) / kFrame;
  RampWatch ramp;
  ramp.feed(out, kFrame);
  Real most_rate = 0.0;
  Real most_wanted_rate = length(last_wanted_rate);
  Real most_wanted_accel = length(last_wanted_rate) / kFrame;
  bool cleared = false;
  bool clear_wrote = false;
  bool opened_early = out.open_loop;
  int closed_frames = 1;
  int frames = 0;
  for (; frames < 320 && out.state != State::OFF; ++frames) {
    out = toy.step(kFrame);
    most_rate = max(most_rate, length(toy.attitude() - last_attitude) / kFrame);
    last_attitude = toy.attitude();
    ramp.feed(out, kFrame);
    if (out.state == State::RELEASING && !out.open_loop) {
      // The closed-loop part: the wanted attitude walked to the ground's.
      const Vec2 rate = (out.wanted_deg - last_wanted) / kFrame;
      most_wanted_rate = max(most_wanted_rate, length(rate));
      most_wanted_accel = max(most_wanted_accel, length(rate - last_wanted_rate) / kFrame);
      last_wanted_rate = rate;
      ++closed_frames;
    }
    // 6.7 deg at 3 deg/s and 4 deg/s^2 is 2.98 s: for the first two
    // seconds the release has no business ramping anything out.
    opened_early = opened_early || (out.open_loop && frames * kFrame < 2.0);
    last_wanted = out.wanted_deg;
    if (out.action == Action::CLEAR) {
      cleared = true;
      clear_wrote = out.write;
    }
  }
  expect_state("released", out, State::OFF);
  check_not("The release walks the wanted attitude first: not open loop while "
            "it does",
            opened_early);
  check("... for the 2.98 s the policy takes over 6.7 deg",
        closed_frames * kFrame >= 2.9 && closed_frames * kFrame <= 3.4);
  check("... within the policy's rate",
        most_wanted_rate <= toy.tuning.tilt_rate_deg_per_sec + slack(1.0e-6));
  check("... and its acceleration",
        most_wanted_accel <= toy.tuning.tilt_accel_deg_per_sec2 + slack(1.0e-6, kCoarseAccel));
  // What is left then (the integral's trim) is ramped out open loop, and
  // that ramp starts and stops within the policy's acceleration too.
  check("The trim was ramped out open loop", ramp.frames >= 2);
  check("... within the policy's rate",
        ramp.most_rate <= toy.tuning.tilt_rate_deg_per_sec + slack(1.0e-6));
  check("... and its acceleration, from rest",
        ramp.most_accel <= toy.tuning.tilt_accel_deg_per_sec2 + slack(1.0e-6, kCoarseAccel));
  check("The release took its time: 6.7 deg at 3 deg/s", frames * kFrame > 2.0);
  check("... and ended", frames * kFrame < 12.0);
  // The policy's 3 deg/s, and a little for the joints catching up.
  check("The base was given back within the tilt policy", most_rate <= 3.6);
  check("It ended with a Clear", cleared);
  check("... which was written", clear_wrote);
  check_not("Off: the motors are let go", out.claim);
  for (int index = 0; index < count(out.dz); ++index) {
    check("Off: every offset is exactly zero", out.dz[index] == 0.0);
    check("... on the motors too", toy.offset[index] == 0.0);
    check("The baseline was never touched", toy.legs[index].base_z == -30.0);
  }
  toy.run(0.5);
  check_equal("The base is back on its stance (pitch)", toy.attitude().x(), 6.0, 1.0e-3);
  check_equal("... (roll)", toy.attitude().y(), -3.0, 1.0e-3);
}

// Catches: an adopt that puts the whole plane in the integral as well as in
// the feed-forward (twice the plane on the next frame), a fold that leaves
// the correction standing (the plane in the baselines and in the offsets),
// and either of them moving a leg.
TEST_CASE("Level.Law.FoldThenAdoptIsMotionless") {

  // Once with whole frames, once with the yield and the resume carried out
  // in the middle of a frame (a step in which no time passes).
  const Real event_dts[2] = {kFrame, 0.0};
  for (const Real event_dt : event_dts) {
    const char *which = event_dt > 0.0 ? "whole frames" : "mid-frame";
    Toy toy(12.0);
    toy.ground_deg = Vec2(5.0, 2.0);
    Outputs out = toy.run(6.0);
    check(text("%s: levelled first", which), inclination(toy.attitude()) <= 0.2);
    const LegValues before = toy.commands();
    const Vec2 plane_before = out.applied_deg;
    check(text("%s: with a plane on the legs", which), length(plane_before) > 4.0);

    // The take-over.
    toy.in.yield = true;
    toy.in.mode = Mode::TAKEN;
    out = toy.step(event_dt);
    expect_state(which, out, State::YIELDED);
    expect_action(which, out, Action::FOLD);
    check(text("%s: folded, the offsets are zero", which), max_size(out.dz) == 0.0);
    check(text("%s: ... and the correction", which), length(out.applied_deg) == 0.0);
    check(text("%s: the fold moves no command", which),
          max_difference(toy.commands(), before) == 0.0);
    for (int index = 0; index < 8; ++index) {
      out = toy.step(kFrame);
      check_not(text("%s: nothing is written while the taker has the legs", which), out.write);
    }
    expect_state(which, out, State::YIELDED);
    check(text("%s: nothing moved meanwhile", which),
          max_difference(toy.commands(), before) == 0.0);

    // The hand-back.
    toy.hand_back(-30.0);
    out = toy.step(event_dt);
    expect_state(which, out, State::ACTIVE);
    expect_action(which, out, Action::ADOPT);
    check_equal(text("%s: the adopted plane is the one that was folded (pitch)", which),
                out.applied_deg.x(), plane_before.x(), 1.0e-6);
    check_equal(text("%s: ... (roll)", which), out.applied_deg.y(), plane_before.y(), 1.0e-6);
    check(text("%s: the adopt's offsets are the ones on the motors", which),
          max_difference(out.dz, toy.offset) <= 1.0e-9);
    check(text("%s: the adopt moves no command", which),
          max_difference(toy.commands(), before) <= slack(1.0e-9));

    // And on from there with no step: the plan allows 0.05 cm.
    Real most_step = 0.0;
    LegValues last = toy.commands();
    for (int index = 0; index < 48; ++index) {
      out = toy.step(kFrame);
      most_step = max(most_step, max_difference(toy.commands(), last));
      last = toy.commands();
    }
    check(text("%s: no leg steps after the adopt", which), most_step <= 0.05);
    check(text("%s: the base is still level", which), inclination(toy.attitude()) <= 0.2);
    expect_state(which, out, State::ACTIVE);
  }
}

// Catches: the terrain estimate fed the correction commanded rather than the
// one the joints measure (joints that fall short would then read as steeper
// ground, and the estimate would move with the correction).
TEST_CASE("Level.Law.TerrainUsesMeasuredJoints") {

  Toy toy(12.0);
  toy.ground_deg = Vec2(5.0, 0.0);
  // The joints reach four fifths of what they are told.
  toy.joint_share = 0.8;
  // Driving, so the rest at standstill does not stop the integral early.
  toy.in.speed_cm_s = 40.0;
  toy.in.stick = true;
  const Outputs out = toy.run(10.0);
  check_equal("The ground is read as 5 deg whatever the joints do", out.ground_deg.x(), 5.0, 0.02);
  // What the feed-forward cannot know, the integral trims: to the deadband.
  check("The base is level to the deadband",
        abs(toy.attitude().x()) <= toy.tuning.deadband_deg + 0.05);
  check("... by commanding more than the ground's 5 deg", out.applied_deg.x() > 5.5);
}

// Catches: a ninth leg, or a ninth point, for which there is no room: left out, and the robot
// levelled on the others; or read past the end of what is kept.
TEST_CASE("Level.Law.MoreLegsThanThereIsRoomForAreNotLevelled") {
  const auto grow = [](int legs, int points) {
    return [legs, points](std::vector<LegReach> &given, std::vector<ClearancePoint> &under) {
      given.resize(static_cast<std::size_t>(legs), given.front());
      under.resize(static_cast<std::size_t>(points));
    };
  };
  struct Trial {
    int legs, points;
    bool levels;
  };
  for (const Trial &trial : {Trial{kMaxLegs, kMaxPoints, true}, Trial{kMaxLegs + 1, 0, false},
                             Trial{40, 0, false}, Trial{6, kMaxPoints + 1, false}}) {
    const std::string which = text("%d legs, %d points", trial.legs, trial.points);
    Toy toy(12.0);
    toy.ground_deg = Vec2(3.0, 1.0);
    toy.spoil = grow(trial.legs, trial.points);
    Outputs out;
    for (int frame = 0; frame < 120; ++frame) {
      out = toy.step(kFrame);
      check(text("%s: no more offsets than there is room for", which), count(out.dz) <= kMaxLegs);
    }
    check(text("%s: levelled, or off and claiming nothing", which),
          trial.levels ? out.state == State::ACTIVE
                       : out.state == State::OFF && !out.claim && !out.write && out.dz.empty());
  }
  // One that is levelling and is then given more: everything let go at once, not held on some.
  Toy toy(12.0);
  toy.ground_deg = Vec2(3.0, 1.0);
  toy.run(3.0);
  toy.spoil = grow(kMaxLegs + 1, 0);
  const Outputs out = toy.step(kFrame);
  check("grown while levelling: cleared", out.action == Action::CLEAR && out.state == State::OFF);
}

// Catches: levelling on against a missing or not-a-number attitude, offsets
// dropped or moved while it is missing, the loss never reported, and a
// recovery that steps.
TEST_CASE("Level.Law.HoldsWhenAttitudeLost") {

  Toy toy(12.0);
  toy.ground_deg = Vec2(4.0, 3.0);
  toy.in.speed_cm_s = 40.0;
  toy.in.stick = true;
  Outputs out = toy.run(6.0);
  const LegValues held = out.dz;
  check("Levelled first", inclination(toy.attitude()) <= 0.2);

  toy.readable = false;
  out = toy.step(kFrame);
  expect_state("attitude lost", out, State::HOLDING);
  expect_action("attitude lost", out, Action::FREEZE);
  expect_status("attitude lost", out, Status::HOLDING);
  check("Holding: the offsets are as they were", max_difference(out.dz, held) == 0.0);
  check_not("Holding: nothing is written", out.write);
  check("Holding: still claimed", out.claim);
  out = toy.run(1.0);
  expect_status("lost for a second", out, Status::ATTITUDE_LOST);
  check("Still held", max_difference(out.dz, held) == 0.0);

  toy.readable = true;
  out = toy.step(kFrame);
  expect_state("attitude back", out, State::ACTIVE);
  expect_action("attitude back", out, Action::COLD_RESUME);
  check("The recovery does not step", max_difference(out.dz, held) <= 1.0e-6);
  out = toy.run(1.0);
  check("... nor after", max_difference(out.dz, held) <= 0.05);

  // A reading that is not a number is no reading.
  toy.number = false;
  out = toy.step(kFrame);
  expect_state("not a number", out, State::HOLDING);
  // A new loss starts its own count: the second and more of the first one
  // is not held against it.
  expect_status("not a number, a frame in", out, Status::HOLDING);
  check("Not a number: the offsets stay numbers", is_finite(max_size(out.dz)));
  check("... the ones held", max_difference(out.dz, held) <= 0.05);
  toy.number = true;
  out = toy.run(1.0);
  expect_state("a number again", out, State::ACTIVE);
  check("The base is level at the end", inclination(toy.attitude()) <= 0.2);
}

// Catches: writing on at standstill (the servos never left to hold), a rest
// that begins while the base is still being walked to level, and a rest that
// does not end when the ground changes or the stick moves.
TEST_CASE("Level.Law.QuietStopsWritingAndWakes") {

  Toy toy(12.0);
  toy.ground_deg = Vec2(6.0, 0.0);
  toy.in.speed_cm_s = 0.0;
  toy.in.stick = false;

  // 6 deg takes 2.75 s on the policy: no rest before that.
  Outputs out = toy.run(2.0);
  check_not("Not at rest while the base is being levelled", out.quiet);
  check("... and writing", out.write);

  out = toy.run(4.0);
  check("At rest once level and still", out.quiet);
  check_not("At rest: nothing is written", out.write);
  expect_status("at rest", out, Status::SETTLED);
  expect_state("at rest", out, State::ACTIVE);
  const LegValues held = out.dz;
  check("At rest: the offsets are still there", max_size(held) > 3.0);
  int writes = 0;
  for (int index = 0; index < 32; ++index) {
    out = toy.step(kFrame);
    writes += out.write ? 1 : 0;
  }
  check_equal("At rest: no command changes", writes, 0);
  check("At rest: the offsets hold", max_difference(out.dz, held) == 0.0);

  // The ground moves under it by a degree: more than the wake error.
  toy.ground_deg = Vec2(7.0, 0.0);
  out = toy.step(kFrame);
  out = toy.step(kFrame);
  check_not("A degree of error wakes it", out.quiet);
  check("... and it writes again", out.write);
  out = toy.run(4.0);
  check("Level again", inclination(toy.attitude()) <= 0.2);
  check("... and at rest again", out.quiet);

  // The stick wakes it too, with no error at all.
  toy.in.stick = true;
  out = toy.step(kFrame);
  check_not("The stick wakes it", out.quiet);
  check("... and it writes", out.write);
}

// Catches: a divergence watch that is never consulted or never trips, a
// fault that drops the offsets at once rather than ramping them out, a latch
// that lets levelling start again by itself, and one that cannot be cleared
// by switching off and on.
TEST_CASE("Level.Law.DivergenceLatches") {

  // Plenty of travel, so nothing but the sign is wrong: a correction that
  // stops at the legs' reach is a slope past reach, not a fault.
  {
    // The control: the same base wired the right way never faults.
    Toy good(40.0);
    good.ground_deg = Vec2(2.0, 0.0);
    good.in.speed_cm_s = 40.0;
    good.in.stick = true;
    const Outputs out = good.run(12.0);
    expect_state("wired right", out, State::ACTIVE);
    check("Wired right: level", inclination(good.attitude()) <= 0.2);
  }

  Toy toy(40.0);
  toy.ground_deg = Vec2(2.0, 0.0);
  toy.sense = -1.0;
  toy.in.speed_cm_s = 40.0;
  toy.in.stick = true;

  Outputs out;
  bool faulted = false;
  bool ramped_open = false;
  Real most_tilt = 0.0;
  Real most_step_after_fault = 0.0;
  Real least_scale = 1.0;
  LegValues last = toy.commands();
  RampWatch ramp;
  int frames = 0;
  for (; frames < 16 * 40 && !(out.state == State::FAULTED && !out.claim); ++frames) {
    out = toy.step(kFrame);
    ramp.feed(out, kFrame);
    most_tilt = max(most_tilt, inclination(toy.attitude()));
    least_scale = min(least_scale, out.speed_scale);
    if (faulted) {
      most_step_after_fault = max(most_step_after_fault, max_difference(toy.commands(), last));
      ramped_open = ramped_open || out.open_loop;
    }
    faulted = faulted || out.state == State::FAULTED;
    last = toy.commands();
  }
  check("Wired backwards: it ran away", most_tilt > 10.0);
  check("... and was caught", faulted);
  expect_state("caught", out, State::FAULTED);
  expect_status("caught", out, Status::DIVERGED);
  check("The correction was ramped out open loop", ramped_open);
  // 15 deg at the policy's 3 deg/s, started and stopped at its 4 deg/s^2.
  check("... over the 5.75 s the policy takes",
        ramp.frames * kFrame >= 5.5 && ramp.frames * kFrame <= 6.2);
  check("... within the policy's rate",
        ramp.most_rate <= toy.tuning.tilt_rate_deg_per_sec + slack(1.0e-6));
  check("... and its acceleration, from rest",
        ramp.most_accel <= toy.tuning.tilt_accel_deg_per_sec2 + slack(1.0e-6, kCoarseAccel));
  // 3 deg/s at a 45 cm arm is 0.15 cm a frame: no leg was snapped back.
  check("... with no leg snapped", most_step_after_fault <= 0.3);
  check("The drive was slowed, never stopped",
        least_scale >= toy.tuning.min_speed_scale - 1.0e-9 && least_scale < 0.5);
  check_not("Latched: the motors are let go", out.claim);
  check("Latched: every offset is zero", max_size(out.dz) == 0.0);
  check("... on the motors too", max_size(toy.offset) == 0.0);

  out = toy.run(3.0);
  expect_state("it stays latched", out, State::FAULTED);
  check("... with no offsets", max_size(out.dz) == 0.0);
  check_equal("The base is back on its stance", toy.attitude().x(), 2.0, 1.0e-3);

  // Off and on again is what clears it.
  toy.in.enable = false;
  out = toy.step(kFrame);
  expect_state("switched off", out, State::OFF);
  toy.in.enable = true;
  out = toy.step(kFrame);
  expect_state("switched on again", out, State::ACTIVE);
  expect_action("switched on again", out, Action::START_FROM_ATTITUDE);
}

// Catches: a wanted attitude that stays level on a slope the legs cannot
// take out (the error then never closes), a tilt past the policy's limit
// planned for, a slope past reach read as a divergence, a loop not told what
// the legs gave at the limit, and a speed scale that reaches zero.
TEST_CASE("Level.Law.PastReachIsBoundedAndReported") {

  // 4 cm of travel either way. Planned with (0.5 margin and 2 soft zone
  // off): 1.5 cm at the 45 cm corners, 1.91 deg. Hard, to the margin:
  // 3.5 cm, 4.45 deg.
  const Real planned_reach_deg = rad_to_deg(atan(1.5 / 45.0));
  const Real hard_reach_deg = rad_to_deg(atan(3.5 / 45.0));

  Toy toy(4.0);
  toy.in.speed_cm_s = 40.0;
  toy.in.stick = true;

  // A slope a little past reach: the base keeps what the legs cannot take
  // out and the legs sit short of their margin, the whole correction asked
  // of them fitting. The base is held off level all the same, and that is
  // said for as long as it is so, with what stops the legs.
  toy.ground_deg = Vec2(6.0, 0.0);
  Outputs out;
  int not_said = 0;
  int said_past = 0;
  for (int index = 0; index < 16 * 8; ++index) {
    out = toy.step(kFrame);
    // (Switched on 6 deg off level, further than the tilt policy's 5:
    // the base is on its way in, the legs are not stopped, and "slope
    // past reach" is not yet anything to say.)
    said_past += out.status == Status::PAST_REACH ? 1 : 0;
    not_said += index >= 16 * 6 && !(out.status == Status::AT_REACH &&
                                     out.reach_limit == ReachLimit::LEG_TRAVEL)
                    ? 1
                    : 0;
  }
  check_equal("6 deg: never said to be past reach, not even while the base is "
              "still walking in from 6 deg off",
              said_past, 0);
  expect_state("6 deg", out, State::ACTIVE);
  expect_status("6 deg", out, Status::AT_REACH);
  check_equal("6 deg: at reach, at a leg's travel, on every frame of two "
              "seconds resting there",
              not_said, 0);
  check("6 deg: level.reach reads none left", out.reach_left <= 0.05);
  check_equal("6 deg: the wanted tilt is the slope less the planned reach", out.wanted_deg.x(),
              6.0 - planned_reach_deg, 0.05);
  check_equal("6 deg: the base rests on it", toy.attitude().x(), 6.0 - planned_reach_deg, 0.25);
  check("6 deg: the whole correction fits", out.fraction >= 1.0);
  check("6 deg: the speed comes back", out.speed_scale > 0.9);

  // Far past reach: the planned tilt stops at the policy's 5 deg, the legs
  // stop at their margin, and the base takes the rest.
  toy.ground_deg = Vec2(12.0, 0.0);
  Real least_scale = 1.0;
  bool faulted = false;
  for (int index = 0; index < 16 * 10; ++index) {
    out = toy.step(kFrame);
    least_scale = min(least_scale, out.speed_scale);
    faulted = faulted || out.state == State::FAULTED;
  }
  check_not("12 deg: a slope past reach is not a divergence", faulted);
  expect_state("12 deg", out, State::ACTIVE);
  expect_status("12 deg", out, Status::PAST_REACH);
  check_equal("12 deg: the wanted tilt stops at the policy's limit", out.wanted_deg.x(),
              toy.tuning.max_tilt_deg, 0.05);
  check("12 deg: the correction is cut back", out.fraction < 1.0);
  check_equal("12 deg: the legs give their hard reach", out.applied_deg.x(), hard_reach_deg, 0.1);
  check_equal("12 deg: the base takes the rest", toy.attitude().x(), 12.0 - hard_reach_deg, 0.2);
  check("12 deg: no leg past its margin", max_size(out.dz) <= 3.5 + 0.01);
  // The feed-forward asks 12 - 5 = 7 deg and the error's share 0.3 (2.55 -
  // 0.15) more; the legs give 4.45. That excess is the feed-forward's, not
  // the integral's: an integral driven negative to cancel it (-3, its
  // limit) would hold the correction that far short when the slope eases.
  check("12 deg: the integral is not made to cancel the feed-forward's excess",
        abs(toy.state.loop.get_integral().x()) <= 0.05);
  check("12 deg: the drive is slowed to the floor",
        out.speed_scale <= toy.tuning.min_speed_scale + 1.0e-6);
  check("... and never stopped", least_scale >= toy.tuning.min_speed_scale - 1.0e-9);

  // Steeper still: reported as a tilt fault, and levelling goes on.
  toy.ground_deg = Vec2(18.0, 0.0);
  out = toy.run(4.0);
  expect_state("18 deg", out, State::ACTIVE);
  expect_status("18 deg", out, Status::TILT_FAULT);

  // Back on a slope inside reach: level again, and the speed let go.
  toy.ground_deg = Vec2(1.0, 0.0);
  out = toy.run(10.0);
  expect_state("1 deg", out, State::ACTIVE);
  expect_status("1 deg", out, Status::LEVELLING);
  check("1 deg: level again", inclination(toy.attitude()) <= 0.2);
  check("1 deg: the wanted tilt is level again", length(out.wanted_deg) <= 1.0e-6);
  check("1 deg: full speed again", out.speed_scale > 0.99);

  // What the integral itself asked for IS given up at the limit. Joints
  // that reach four fifths of their commands leave it holding a trim; when
  // the slope then goes far past reach, that trim is part of what the legs
  // could not give. Left in (the integral only frozen), it would still be
  // there, pushing into the limit, when the slope eases. (Joints that reach
  // three fifths of their commands, so the trim is well over the deadband.)
  {
    Toy short_one(4.0);
    short_one.joint_share = 0.6;
    short_one.in.speed_cm_s = 40.0;
    short_one.in.stick = true;
    short_one.ground_deg = Vec2(6.0, 0.0);
    short_one.run(8.0);
    check("Short joints: the integral holds a trim", short_one.state.loop.get_integral().x() > 0.5);
    short_one.ground_deg = Vec2(12.0, 0.0);
    out = short_one.run(8.0);
    check("Short joints, 12 deg: the correction is cut back", out.fraction < 1.0);
    check("... and the integral has given its trim up",
          abs(short_one.state.loop.get_integral().x()) <= 0.02);
  }
}

// Catches: a step in which no time passes advancing a filter, the wanted
// attitude or the correction, or writing.
TEST_CASE("Level.Law.ZeroDtAdvancesNothing") {

  Toy toy(12.0);
  toy.ground_deg = Vec2(6.0, -3.0);
  toy.in.speed_cm_s = 40.0;
  toy.in.stick = true;
  // Part way through being walked to level: everything is moving.
  const Outputs before = toy.run(1.0);
  for (int index = 0; index < 3; ++index) {
    const Outputs out = toy.step(0.0);
    expect_state("no time", out, State::ACTIVE);
    expect_action("no time", out, Action::NONE);
    check_not("No time: nothing is written", out.write);
    check("No time: the offsets hold", max_difference(out.dz, before.dz) == 0.0);
    check("No time: the wanted attitude holds", length(out.wanted_deg - before.wanted_deg) == 0.0);
    check("No time: the attitude filter holds",
          length(out.attitude_deg - before.attitude_deg) == 0.0);
    check("No time: the terrain estimate holds", length(out.ground_deg - before.ground_deg) == 0.0);
    check("No time: the correction holds", length(out.applied_deg - before.applied_deg) == 0.0);
    check("No time: the speed scale holds", out.speed_scale == before.speed_scale);
  }
  // And time goes on from there as if they had not happened.
  const Outputs after = toy.step(kFrame);
  check("Time again: it writes", after.write);
  check("... and the wanted attitude moves on",
        length(after.wanted_deg - before.wanted_deg) > 0.01);
}

// Catches: a hitch integrated whole (a one-second frame taken as a second of
// walking and winding), and a change in the number of legs carried on from
// (what was kept per leg then belongs to other legs).
TEST_CASE("Level.Law.LongStepIsClampedAndNewLegsStartCold") {

  // Two bases alike, part way through being walked to level. One then
  // sees a hitch of a whole second, the other the 0.1 s it is clamped to.
  Toy hitch(12.0);
  Toy clamped(12.0);
  for (Toy *toy : {&hitch, &clamped}) {
    toy->ground_deg = Vec2(6.0, -3.0);
    toy->in.speed_cm_s = 40.0;
    toy->in.stick = true;
    toy->run(1.0);
  }
  const Vec2 wanted_before = hitch.state.tilt.get();
  const Outputs long_one = hitch.step(1.0);
  const Outputs short_one = clamped.step(kMaxStepSeconds);
  check("A second's hitch moves the wanted attitude as 0.1 s does",
        length(long_one.wanted_deg - short_one.wanted_deg) == 0.0);
  check("... and the correction", length(long_one.applied_deg - short_one.applied_deg) == 0.0);
  check("... and the legs", max_difference(long_one.dz, short_one.dz) == 0.0);
  check("... which is not nothing", length(long_one.wanted_deg - wanted_before) > 0.05);
  // A second at the rate it had reached would be well over a degree.
  check("... nor a second's worth",
        length(long_one.wanted_deg - wanted_before) <=
            hitch.tuning.tilt_rate_deg_per_sec * kMaxStepSeconds + 1.0e-6);

  // One leg fewer than last step: a cold start.
  check("Offsets on the legs before the change", max_size(long_one.dz) > 0.2);
  hitch.legs.pop_back();
  hitch.offset.pop_back();
  const Outputs fewer = hitch.step(kFrame);
  expect_state("one leg fewer", fewer, State::ACTIVE);
  expect_action("one leg fewer", fewer, Action::START_FROM_ATTITUDE);
  check_equal("One leg fewer: an offset for each leg there is", count(fewer.dz), 5);
  check("... all zero", max_size(fewer.dz) <= 1.0e-9);
  check("... and no correction carried over", length(fewer.applied_deg) <= 1.0e-9);
}

// Catches: a seat that races the tilt policy when the switch is thrown (the
// rider is moved by the wanted attitude, the seat only covers what the base is
// behind it by); the cover's sign; a cover that runs out while the attitude is
// missing (it holds with the offsets); a trim that ramps out after a fold (it
// went into the seat's own command with the offsets, at once) or is carried
// over an adopt; the rider's fore/aft preference put into the base's wanted
// attitude, or moved faster than the tilt policy; what is past the legs' reach
// left at the rider, or taken out past the seat's room; a release that ends
// with the seat still trimmed; and any of it on a robot with no seat.
TEST_CASE("Level.Law.SeatTrimThroughTheLaw") {

  const auto make_toy = [](Toy &toy) {
    toy.ground_deg = Vec2(6.0, 0.0);
    toy.in.seat = true;
    toy.in.speed_cm_s = 40.0;
    toy.in.stick = true;
  };
  // The fastest the rider's wanted attitude moved over some frames (deg/s).
  const auto run_watching = [](Toy &toy, Real seconds, Real &in_out_most_rate,
                               Real &in_out_most_trim) {
    Outputs out;
    const int frames = max(1, round_to_int(seconds / kFrame));
    for (int index = 0; index < frames; ++index) {
      const Vec2 was = toy.state.tilt.get();
      out = toy.step(kFrame);
      // (Where it is walked: not on a step that set it afresh, nor while a
      // correction is ramped out open loop, when it is the attitude as read.)
      if (!out.open_loop && out.action == Action::NONE &&
          (out.state == State::ACTIVE || out.state == State::RELEASING)) {
        in_out_most_rate = max(in_out_most_rate, length(out.rider_wanted_deg - was) / kFrame);
      }
      in_out_most_trim = max(in_out_most_trim, abs(out.seat_trim_deg));
    }
    return out;
  };

  // Switched on nose up by 6 deg. The rider is walked level at 3 deg/s with
  // the base; the seat has no part in it but to cover what the base is
  // behind its wanted attitude by, which on legs that keep up is next to
  // nothing.
  {
    Toy toy(12.0);
    make_toy(toy);
    Outputs out = toy.step(kFrame);
    check("The first frame: the rider is wanted where they are",
          length(out.rider_wanted_deg - Vec2(6.0, 0.0)) <= 1.0e-9 &&
              length(out.wanted_deg - out.rider_wanted_deg) == 0.0);
    check("... and the seat is not moved", out.seat_trim_deg == 0.0 && out.seat_share_deg == 0.0);
    Real most_rate = 0.0;
    Real most_trim = 0.0;
    out = run_watching(toy, 8.0, most_rate, most_trim);
    check(text("Walked level: the rider's wanted attitude within the tilt "
               "policy (%.3f deg/s)",
               most_rate),
          most_rate <= toy.tuning.tilt_rate_deg_per_sec + slack(1.0e-6) && most_rate >= 2.5);
    check(text("... the seat not moving on the way (%.3f deg)", most_trim), most_trim <= 0.05);
    check(text("Level: the base (%.3f deg; carried %.2f of %.2f, eased %d, "
               "wanted %.3f, ground %.3f)",
               inclination(toy.attitude()), out.applied_deg.x(), out.carry_deg.x(),
               out.eased ? 1 : 0, out.wanted_deg.x(), out.ground_deg.x()),
          inclination(toy.attitude()) <= 0.2);
    check("Level: no trim left but the cover of the loop's own deadband",
          abs(out.seat_trim_deg) <= 0.15 && out.seat_share_deg == 0.0);
  }

  // Legs too slow for the ground: it steps 4 deg nose up under a levelled
  // base whose legs turn the plane at 1 deg/s. The seat answers nose DOWN,
  // at its own 10 deg/s, and gives the cover back as the legs catch up.
  {
    Toy toy(12.0);
    make_toy(toy);
    toy.ground_deg = Vec2{};
    toy.tuning.max_correction_rate_deg_per_sec = 1.0;
    // (Legs this slow may not carry 4 deg at this speed, by the crest rule:
    // off here, where the seat's cover of slow legs is the subject.)
    toy.state.carry.tuning.crest = false;
    toy.run(2.0);
    toy.ground_deg = Vec2(4.0, 0.0);
    Outputs out = toy.step(kFrame);
    const Real first = out.seat_trim_deg;
    check("The ground steps: the seat sets off nose down, at its rate",
          first < 0.0 && first >= -toy.tuning.seat_trim_rate_deg_per_sec * kFrame - 1.0e-9);
    out = toy.run(0.75);
    // Three quarters of a second in the legs have taken out under a degree.
    const Real base_off = toy.attitude().x() - out.wanted_deg.x();
    check(text("... and covers what the legs owe (base %.2f deg off, trim %.2f)", base_off,
               out.seat_trim_deg),
          base_off >= 2.5 && abs(out.seat_trim_deg + base_off) <= 0.5);
    check("... all of it cover: the seat holds none of the rider's wanted pitch",
          out.seat_share_deg == 0.0 && nearly_equal(out.rider_wanted_deg, out.wanted_deg, 0.0));

    // The attitude is lost: the trim holds where it is, with the offsets.
    const Real held_deg = out.seat_trim_deg;
    toy.readable = false;
    for (int index = 0; index < 8; ++index) {
      out = toy.step(kFrame);
      expect_state("attitude lost", out, State::HOLDING);
      check("Holding: the trim holds", out.seat_trim_deg == held_deg);
    }
    toy.readable = true;
    // Read again: the base is wanted where it is and the rider where they
    // are, the seat's trim with them, so that nothing steps; what the
    // seat carries is the rider's to be walked from.
    out = toy.step(kFrame);
    expect_action("attitude back", out, Action::COLD_RESUME);
    check("Read again: the base is wanted where it is",
          length(out.wanted_deg - toy.attitude()) <= slack(1.0e-9));
    check("... the seat's trim as it was held",
          abs(out.seat_trim_deg - held_deg) <= 1.0e-9 &&
              abs(out.seat_share_deg - held_deg) <= slack(1.0e-9));
    check("... and the rider wanted where they are, trim and all",
          abs(out.rider_wanted_deg.x() - (toy.attitude().x() + held_deg)) <= slack(1.0e-9));

    // Levelled: the legs have taken the pitch out, so the cover has gone.
    out = toy.run(10.0);
    check("Level: the base", inclination(toy.attitude()) <= 0.2);
    check("Level: no trim left but the cover of the loop's own deadband",
          abs(out.seat_trim_deg) <= 0.15);
  }

  // The rider's fore/aft preference is the seat's: the base's wanted attitude
  // stays on the reference. A take-over while it is out: it goes into the
  // seat's own command with the offsets, so it is zero at once, not ramped;
  // and the hand-back starts it from zero again, on the tilt policy.
  {
    Toy toy(12.0);
    make_toy(toy);
    toy.in.seat_preference_deg = 3.0;
    Real most_rate = 0.0;
    Real most_trim = 0.0;
    Outputs out = run_watching(toy, 8.0, most_rate, most_trim);
    check("A preference of 3 deg: the seat holds it",
          abs(out.seat_share_deg - 3.0) <= 1.0e-6 && abs(out.seat_trim_deg - 3.0) <= 0.15);
    check("... the rider wanted at it", abs(out.rider_wanted_deg.x() - 3.0) <= 1.0e-6);
    check("... the base wanted level, and level",
          abs(out.wanted_deg.x()) <= 1.0e-6 && inclination(toy.attitude()) <= 0.2);
    check(text("... reached within the tilt policy (%.3f deg/s)", most_rate),
          most_rate <= toy.tuning.tilt_rate_deg_per_sec + slack(1.0e-6));

    // Changed to 2 deg the other way: 5 deg of travel, at the policy's rate.
    toy.in.seat_preference_deg = -2.0;
    most_rate = 0.0;
    out = run_watching(toy, 1.0, most_rate, most_trim);
    check("Changed: a second in, still on the way",
          out.rider_wanted_deg.x() > -1.9 && out.rider_wanted_deg.x() < 2.5);
    out = run_watching(toy, 3.0, most_rate, most_trim);
    check("... there",
          abs(out.rider_wanted_deg.x() + 2.0) <= 1.0e-6 && abs(out.seat_trim_deg + 2.0) <= 0.15);
    check(text("... within the tilt policy (%.3f deg/s)", most_rate),
          most_rate <= toy.tuning.tilt_rate_deg_per_sec + slack(1.0e-6) && most_rate >= 2.5);
    check("... the base's wanted attitude never moved", abs(out.wanted_deg.x()) <= 1.0e-6);

    toy.in.yield = true;
    toy.in.mode = Mode::TAKEN;
    out = toy.step(kFrame);
    expect_action("take-over", out, Action::FOLD);
    check("Folded: the trim is zero on that step",
          out.seat_trim_deg == 0.0 && out.seat_share_deg == 0.0);
    out = toy.run(0.5);
    check("... and stays zero while the taker has the seat", out.seat_trim_deg == 0.0);

    toy.hand_back(-30.0);
    out = toy.step(kFrame);
    expect_action("hand-back", out, Action::ADOPT);
    check("Adopted: the trim starts again from zero",
          out.seat_trim_deg == 0.0 && out.seat_share_deg == 0.0);
    out = toy.step(kFrame);
    check("... and sets off for the preference no faster than the tilt policy",
          out.seat_share_deg < 0.0 &&
              out.seat_share_deg >= -toy.tuning.tilt_accel_deg_per_sec2 * kFrame * kFrame - 1.0e-9);
  }

  // A slope past the legs' reach: the base is wanted tilted by what they
  // cannot take out, and the seat takes that back out for the rider -- as
  // far as its own room goes.
  for (const Real room_deg : {1.0e6, 1.0}) {
    Toy toy(5.0);
    make_toy(toy);
    toy.in.seat_trim_low_deg = -room_deg;
    const Outputs out = toy.run(10.0);
    const Real excess = out.wanted_deg.x();
    check(text("Past reach: the base is wanted nose up by what the legs must "
               "leave (%.2f deg)",
               excess),
          excess >= 1.5 && excess <= 5.0 + 1.0e-9);
    const Real taken = min(excess, room_deg);
    check_equal("... the seat holds it for the rider, within its room", out.seat_share_deg, -taken,
                1.0e-6);
    check_equal("... the rider is wanted on the reference but for what the "
                "seat cannot take",
                out.rider_wanted_deg.x(), excess - taken, 1.0e-6);
    check("... and the trim is that share (the base is where it is wanted)",
          abs(out.seat_trim_deg - out.seat_share_deg) <= 0.2);
  }

  // Switched off with the seat holding a preference: the release walks the
  // rider back to the stance's attitude and the seat back to nothing, and
  // only then is it off.
  {
    Toy toy(12.0);
    make_toy(toy);
    toy.in.seat_preference_deg = 3.0;
    toy.run(8.0);
    toy.in.enable = false;
    Real most_rate = 0.0;
    Real most_trim = 0.0;
    Outputs out = run_watching(toy, 0.5, most_rate, most_trim);
    expect_state("switched off, half a second in", out, State::RELEASING);
    check("... the seat still on its way out", out.seat_trim_deg > 0.5);
    out = run_watching(toy, 12.0, most_rate, most_trim);
    expect_state("released", out, State::OFF);
    check("Off: the seat's trim exactly zero",
          out.seat_trim_deg == 0.0 && out.seat_share_deg == 0.0);
    check(text("... the rider walked back within the tilt policy (%.3f deg/s)", most_rate),
          most_rate <= toy.tuning.tilt_rate_deg_per_sec + slack(1.0e-6));
  }

  // Switched off with the attitude gone: the correction is ramped out open
  // loop, and what the seat holds goes out with it.
  {
    Toy toy(12.0);
    make_toy(toy);
    toy.in.seat_preference_deg = 3.0;
    toy.run(8.0);
    toy.readable = false;
    toy.in.enable = false;
    Outputs out = toy.run(0.5);
    expect_state("switched off blind, half a second in", out, State::RELEASING);
    check("... ramping out open loop, the seat still on its way",
          out.open_loop && out.seat_trim_deg > 0.5 && out.seat_trim_deg < 3.0);
    out = toy.run(12.0);
    expect_state("released blind", out, State::OFF);
    check("Off: the seat's trim exactly zero",
          out.seat_trim_deg == 0.0 && out.seat_share_deg == 0.0);
  }

  // With no seat, or the trim switched off, there is none of it: no trim,
  // no share, and the rider's wanted attitude is the base's.
  for (const int which : {0, 1}) {
    Toy toy(5.0);
    make_toy(toy);
    toy.in.seat_preference_deg = 3.0;
    if (which == 0) {
      toy.in.seat = false;
    } else {
      toy.tuning.seat_covers_transients = false;
    }
    const char *name = which == 0 ? "No seat" : "Switched off in the tuning";
    bool none = true;
    for (int index = 0; index < 96; ++index) {
      const Outputs out = toy.step(kFrame);
      none = none && out.seat_trim_deg == 0.0 && out.seat_share_deg == 0.0 &&
             length(out.rider_wanted_deg - out.wanted_deg) == 0.0;
    }
    check(text("%s: no trim, no share, the rider's wanted attitude the base's", name), none);
  }
}

// Catches: the integral winding while the legs are already going as fast as
// they may (it would arrive with a wound-up integral to unwind as an
// overshoot), and winding on a stance of fewer than three standing legs.
TEST_CASE("Level.Law.IntegralHeldWhileRateLimitedOrOnTwoLegs") {

  // Slow legs (3 cm/s: 3 deg/s of pitch at 0.8 of it) and a ground that
  // goes to 9 deg at once: three seconds of legs flat out, with degrees of
  // error all the while.
  {
    Toy toy(12.0);
    for (LegReach &leg : toy.legs) {
      leg.max_rate_cm_s = 3.0;
    }
    toy.in.speed_cm_s = 40.0;
    toy.in.stick = true;
    Outputs out = toy.run(1.0);
    toy.ground_deg = Vec2(9.0, 0.0);
    Vec2 last_integral = toy.state.loop.get_integral();
    bool was_limited = false;
    int held_frames = 0;
    int moved_while_held = 0;
    for (int index = 0; index < 16 * 3; ++index) {
      out = toy.step(kFrame);
      const Vec2 integral = toy.state.loop.get_integral();
      // This step's gate is the limit the step before reported.
      if (was_limited && out.error_deg > 1.0) {
        ++held_frames;
        moved_while_held += length(integral - last_integral) > 0.0 ? 1 : 0;
      }
      last_integral = integral;
      was_limited = out.rate_limited;
      check("Slow legs: never at reach (this is about rate)", out.fraction >= 1.0);
    }
    check("Slow legs: rate-limited with a large error for two seconds or more", held_frames >= 32);
    check_equal("... and the integral did not move on any such frame", moved_while_held, 0);
    out = toy.run(6.0);
    check("Slow legs: level in the end", inclination(toy.attitude()) <= 0.2);
  }

  // Two standing legs cannot hold an attitude, so there is nothing for an
  // integral to trim against: with joints that come up short the base is
  // left short. The same base on six legs is trimmed level.
  const auto run = [](int standing_legs, Vec2 &out_integral, Real &out_error_deg) {
    Toy toy(12.0);
    toy.ground_deg = Vec2(4.0, 0.0);
    toy.joint_share = 0.8;
    toy.in.speed_cm_s = 40.0;
    toy.in.stick = true;
    toy.in.support_given = true;
    for (int index = 0; index < count(toy.legs); ++index) {
      // The two centre legs stand; the rest too, or carried 5 cm clear.
      const bool stands = standing_legs == 6 || index == 2 || index == 3;
      toy.legs[index].support = stands;
      toy.legs[index].baseline_clearance_cm = stands ? 0.0 : 5.0;
    }
    const Outputs out = toy.run(5.0);
    out_integral = toy.state.loop.get_integral();
    out_error_deg = out.error_deg;
  };
  Vec2 integral = Vec2{};
  Real error_deg = 0.0;
  run(2, integral, error_deg);
  check("Two standing legs: the integral never moved", length(integral) == 0.0);
  check("... so the base is left short", error_deg > 0.4);
  run(6, integral, error_deg);
  check("Six standing legs: the integral holds the trim", integral.x() > 0.5);
  check("... and the base is level to the deadband", error_deg <= 0.2);
}

// Catches: a drive slowed for how little of the legs' travel is left (a robot
// on a steady ramp at the end of its reach would crawl for good); and the
// cap's own terms not fed from the law -- the terrain estimate's turning
// rate, and the slope with the standing legs' span and their rate.
TEST_CASE("Level.Law.SpeedCapGoesByTheGroundsTurnNotTheReachLeft") {

  {
    // 5 cm of travel either way: planned reach (0.5 margin and 2 soft zone
    // off) 2.5 cm at 45 cm, 3.18 deg. The ground steepens at 1 deg/s to
    // 3.1 deg: inside reach, level all the way, and at the end the legs
    // have 2.56 cm of their 5 left. That is no reason to slow.
    Toy toy(5.0);
    toy.in.speed_cm_s = 40.0;
    toy.in.stick = true;
    Outputs out = toy.run(1.0);
    Real least_scale = 1.0;
    Real most_error = 0.0;
    while (toy.ground_deg.x() < Real(3.1)) {
      toy.ground_deg[0] = min(Real(3.1), toy.ground_deg.x() + kFrame);
      out = toy.step(kFrame);
      least_scale = min(least_scale, out.speed_scale);
      most_error = max(most_error, out.error_deg);
    }
    out = toy.run(4.0);
    least_scale = min(least_scale, out.speed_scale);
    check("Near a limit: level all the way", most_error < 0.5 && out.fraction >= 1.0);
    check("Near a limit: the legs are within 3 cm of their travel",
          out.min_margin_cm < 3.0 && out.min_margin_cm > 2.0 && out.reach_left < 0.1);
    check(text("Near a limit: the drive is not slowed for it (%.3f)", least_scale),
          least_scale >= 1.0 - 1.0e-9);
  }
  {
    // Legs with travel to spare, and a ground that turns under the robot:
    // at 4.5 deg/s the legs follow (the ground may turn at 6), at 7.5 it
    // outruns what they are asked, with the base still inside a degree.
    for (const Real turn_deg_per_sec : {4.5, 7.5}) {
      Toy toy(20.0);
      toy.in.speed_cm_s = 40.0;
      toy.in.stick = true;
      Outputs out = toy.run(1.0);
      Real least_scale = 1.0;
      Real most_error = 0.0;
      for (int index = 0; index < 20; ++index) {
        toy.ground_deg[0] += turn_deg_per_sec * kFrame;
        out = toy.step(kFrame);
        least_scale = min(least_scale, out.speed_scale);
        most_error = max(most_error, out.error_deg);
      }
      check(text("The ground turning at %.1f deg/s: the error under where its "
                 "own term binds (%.2f deg)",
                 turn_deg_per_sec, most_error),
            most_error < toy.tuning.speed_cap_error_deg);
      check_equal(text("The ground turning at %.1f deg/s: the cap has its rate", turn_deg_per_sec),
                  toy.state.speed_scale.get_turn_deg_per_sec().x(), turn_deg_per_sec, 0.3);
      check_equal(
          text("The ground turning at %.1f deg/s: what the legs can follow", turn_deg_per_sec),
          toy.state.speed_scale.get_follow_deg_per_sec(), 6.0, 1.0e-6);
      if (turn_deg_per_sec < 6.0) {
        check(text("... which the legs can follow: full speed (%.3f)", least_scale),
              least_scale >= 1.0 - 1.0e-9);
      } else {
        check(text("... which outruns the legs: the drive is slowed (%.3f)", least_scale),
              least_scale < 0.9 && least_scale >= toy.tuning.min_speed_scale - 1.0e-9);
      }
    }
  }
  {
    // What turns the estimate without the ground turning is not the cap's
    // business: a stance being changed under the legs, and an estimate
    // seeded afresh. (The cap here takes one tick's turn whole, and the
    // legs to follow only half a degree a second, so that a single frame
    // of either would show; the robot stands, its stick held, so that no
    // slope's end is in it.)
    Toy toy(20.0);
    toy.state.speed_scale.cap.turn_filter_seconds = 0.0;
    toy.state.speed_scale.cap.follow_max_deg_per_sec = 0.5;
    toy.in.speed_cm_s = 0.0;
    toy.in.stick = true;
    Outputs out = toy.run(2.0);
    check("(level ground, standing steady: full speed)", out.speed_scale >= 1.0 - 1.0e-9);
    // The rear pair's baselines drawn up a quarter of a centimetre a frame:
    // the stance turns nose up under the robot, 2.5 deg/s, the ground
    // standing still. (The toy's base reads what its ground says, so the
    // stance's turn is put there.)
    const Vec2 before = out.ground_deg;
    Real least_scale = 1.0;
    for (int index = 0; index < 6; ++index) {
      for (int leg = 4; leg < 6; ++leg) {
        toy.legs[leg].base_z += 0.25;
        toy.legs[leg].measured_z += 0.25;
      }
      toy.ground_deg[0] += rad_to_deg(atan(0.25 / 90.0));
      out = toy.step(kFrame);
      least_scale = min(least_scale, out.speed_scale);
    }
    check("A stance being changed: the estimate turns with it",
          length(out.ground_deg - before) > 0.4);
    check(text("... and the drive is not slowed for it (%.3f)", least_scale),
          least_scale >= 1.0 - 1.0e-9);
    // Put somewhere else, on ground 4 deg steeper across: the estimate is
    // seeded there in one frame, which is no turn of the ground.
    toy.run(3.0);
    toy.ground_deg[1] += 4.0;
    toy.in.cold_reset = true;
    out = toy.step(kFrame);
    check("Put somewhere else: the estimate is seeded there at once",
          abs(out.ground_deg.y() - toy.ground_deg.y()) < 0.5);
    check(text("... and the drive is not slowed for that (%.3f)", out.speed_scale),
          out.speed_scale >= 1.0 - 1.0e-9);
  }
  {
    // A steady 9 deg under legs 54 cm apart (the lesser of the stance's two
    // extents) that turn the correction at 10 deg/s: where it ends the
    // ground turns 9 deg in 54 cm, which can be followed (at 6 deg/s) at
    // 36 cm/s. The toy's drive answers the scale as the cap takes a drive to.
    const auto settle = [](Toy &toy, Real stick_cm_s) {
      Real driven = toy.state.speed_scale.get();
      Outputs out;
      for (int index = 0; index < 160; ++index) {
        driven += (toy.state.speed_scale.get() - driven) *
                  min(1.0, kFrame / toy.state.speed_scale.cap.drive_lag_seconds);
        toy.in.speed_cm_s = stick_cm_s * driven;
        out = toy.step(kFrame);
      }
      return out;
    };
    // (With the slope's-end term switched on: as the cap comes, a steady
    // slope costs nothing -- checked last.)
    const auto slope_end_on = [](Toy &toy) {
      toy.state.speed_scale.cap.slope_end = true;
      toy.state.speed_scale.cap.lead_cm_s = 0.0;
      toy.state.speed_scale.cap.overspeed_gain = 0.0;
      toy.state.speed_scale.cap.steady_ask_cm_s2 = 1.0e9;
      toy.state.speed_scale.cap.unsteady_ask_cm_s2 = 2.0e9;
      toy.state.speed_scale.cap.steady_speed_cm_s2 = 1.0e9;
      toy.state.speed_scale.cap.unsteady_speed_cm_s2 = 2.0e9;
    };
    Toy toy(20.0);
    slope_end_on(toy);
    toy.ground_deg = Vec2(9.0, 0.0);
    toy.in.stick = true;
    Outputs out = settle(toy, 30.0);
    check("9 deg: level", out.error_deg < 0.3 && out.fraction >= 1.0);
    check_equal("9 deg: the speed its end can be taken at",
                toy.state.speed_scale.get_exit_speed_cm_s(), 36.0, 0.5);
    check("9 deg at 30 cm/s: full speed", out.speed_scale >= 1.0 - 1.0e-9);
    out = settle(toy, 72.0);
    check_equal("9 deg, the stick asking 72 cm/s: half", out.speed_scale, 0.5, 0.02);
    // Standing on it: nothing turns, nothing will.
    out = settle(toy, 0.0);
    check("9 deg, standing: full speed", out.speed_scale >= 1.0 - 1.0e-9);

    // Slow legs: 2 cm/s, of which the law asks 1.6, 45 cm from the middle
    // of the stance in pitch. The ground may turn at 0.8 of what that
    // turns the correction at, and a 4 deg grade's end is taken slower
    // for it.
    Toy slow(20.0);
    slope_end_on(slow);
    for (LegReach &leg : slow.legs) {
      leg.max_rate_cm_s = 2.0;
    }
    slow.ground_deg = Vec2(4.0, 0.0);
    slow.in.stick = true;
    settle(slow, 10.0);
    const Real legs_deg_per_sec = 0.8 * 2.0 / (45.0 * tan(deg_to_rad(1.0)));
    check_equal("Slow legs: the ground may turn at 0.8 of what they turn the "
                "correction at",
                slow.state.speed_scale.get_follow_deg_per_sec(), 0.8 * legs_deg_per_sec, 1.0e-3);
    check_equal("Slow legs: the speed a 4 deg grade's end can be taken at",
                slow.state.speed_scale.get_exit_speed_cm_s(), 0.8 * legs_deg_per_sec * 54.0 / 4.0,
                0.5);

    // As the cap comes: the same steady 9 deg, the stick asking 72 cm/s,
    // costs nothing.
    Toy free(20.0);
    free.ground_deg = Vec2(9.0, 0.0);
    free.in.stick = true;
    free.in.asked_speed_cm_s = 72.0;
    out = settle(free, 72.0);
    check(text("9 deg, levelled, the stick asking 72 cm/s: a steady slope "
               "costs nothing (%.3f)",
               out.speed_scale),
          out.error_deg < 0.3 && out.speed_scale >= 1.0 - 1.0e-9);

    // What the stick asks reaches the cap: going half as fast again as
    // asked (run away downhill), the drive is asked for less at once; with
    // the drive not saying what is asked, the speed there is, is all the
    // cap has, and it is not taken for a run-away.
    // (The stick's own ask stands: one that has just changed is a drive
    // arriving at a new speed, whose overshoot is left to pass.)
    free.in.speed_cm_s = 108.0;
    out = free.step(kFrame);
    check_equal("Half as fast again as its stick asks: asked for the floor", out.speed_scale,
                free.tuning.min_speed_scale, 1.0e-9);
    free.in.asked_speed_cm_s = -1.0;
    out = free.step(kFrame);
    check(text("A drive that does not say what is asked: no run-away is read "
               "into its speed (%.3f)",
               out.speed_scale),
          out.speed_scale >= 0.95);
  }
}

// Catches: legs carried off the ground holding the whole plane to their pace
// while they are let down (the correction then unwinds at a fraction of what
// the legs that stand can do, and at a crest the base falls further forward
// than with no levelling at all); such a leg told to go faster than it can;
// its catching up taken for the legs being outrun (the integral held all the
// while); and a release that ends, and steps it, before it is back.
TEST_CASE("Level.Law.LiftedLegsAreLetDownAtTheirOwnPace") {

  // On centre and rear legs, quick ones; the front pair carried 12 cm clear
  // with travel both ways, and slow: 2 cm/s, of which the law asks 1.6.
  Toy toy(12.0);
  for (int index = 0; index < count(toy.legs); ++index) {
    LegReach &leg = toy.legs[index];
    leg.max_rate_cm_s = index < 2 ? 2.0 : 60.0;
    if (index < 2) {
      leg.base_z = leg.measured_z = -18.0;
      leg.max_z = -10.0;
      // (For the toy's own attitude: the law finds who stands itself.)
      leg.support = false;
      leg.carry_share = 0.0;
    }
  }
  const Real own_step_cm = toy.tuning.leg_rate_fraction * 2.0 * kFrame;
  const Real front_arm_cm = 67.5; // ahead of the middle of the four that stand
  const auto front_at = [front_arm_cm](Real deg) { return front_arm_cm * tan(deg_to_rad(deg)); };

  // Nose up 6 deg: the front pair must come UP 7.1 cm to keep clear, and
  // while it does the plane waits for it (4.4 s at its pace).
  toy.ground_deg = Vec2(6.0, 0.0);
  Outputs out = toy.run(2.0);
  check("Brought up: the plane is held to the front pair's pace",
        out.applied_deg.x() < 4.5 && out.rate_limited);
  out = toy.run(8.0);
  check("Nose up: level", inclination(toy.attitude()) <= 0.25);
  check_equal("Nose up: the front pair where the plane has it", out.dz[0],
              front_at(out.applied_deg.x()), 0.05);

  // The ground turns to 6 deg nose down. The legs that stand unwind the
  // correction at the plane's own 10 deg/s; the front pair is let down
  // 14 cm behind them, at its own pace.
  toy.ground_deg = Vec2(-6.0, 0.0);
  Real most_fall = 0.0;
  Real last = out.dz[0];
  bool free_while_behind = false;
  for (int index = 0; index < 32; ++index) {
    out = toy.step(kFrame);
    most_fall = max(most_fall, last - out.dz[0]);
    last = out.dz[0];
    if (index == 23) {
      check(text("Let down: 1.5 s on the correction is unwound (%.2f deg)", out.applied_deg.x()),
            out.applied_deg.x() <= -5.0);
      check("... with the front pair still far behind",
            out.dz[0] > front_at(out.applied_deg.x()) + 3.0);
    }
    // The plane has arrived and only the front pair is on its way: that is
    // not the legs being outrun.
    free_while_behind = free_while_behind || (index >= 26 && !out.rate_limited &&
                                              out.dz[0] > front_at(out.applied_deg.x()) + 1.0);
  }
  check(text("Let down: the front pair never asked faster than its own pace "
             "(%.3f of %.3f cm a frame)",
             most_fall, own_step_cm),
        most_fall <= own_step_cm * 1.001);
  check("... and at that pace", most_fall >= own_step_cm * 0.99);
  check("Its catching up is not the legs being outrun", free_while_behind);
  check(text("Let down: 2 s on the base is all but level (%.2f deg)", inclination(toy.attitude())),
        inclination(toy.attitude()) <= 1.0);
  // (Standing still and level all the while: no rest is declared on a leg
  // that is still on its way.)
  out = toy.run(10.0);
  check_equal("Nose down: the front pair has caught the plane up", out.dz[0],
              front_at(out.applied_deg.x()), 0.05);
  check("Nose down: level", inclination(toy.attitude()) <= 0.25);

  // Nose up again, then switched off: the correction goes out within the
  // tilt policy, faster than the front pair can be let down, and the
  // release waits for it rather than stepping it home.
  toy.ground_deg = Vec2(6.0, 0.0);
  out = toy.run(14.0);
  check_equal("Nose up again: the front pair where the plane has it", out.dz[0],
              front_at(out.applied_deg.x()), 0.05);
  toy.in.enable = false;
  most_fall = 0.0;
  last = out.dz[0];
  Real plane_out_at = -1.0;
  Real off_at = -1.0;
  for (int index = 0; index < 16 * 12 && off_at < 0.0; ++index) {
    out = toy.step(kFrame);
    most_fall = max(most_fall, last - out.dz[0]);
    last = out.dz[0];
    if (plane_out_at < 0.0 && length(out.applied_deg) < 0.01) {
      plane_out_at = index * kFrame;
    }
    if (out.state == State::OFF) {
      off_at = index * kFrame;
    }
  }
  check(text("Switched off: the correction is out in the tilt policy's time "
             "(%.2f s)",
             plane_out_at),
        plane_out_at > 0.0 && plane_out_at <= 3.5);
  check(text("... the front pair let down at its own pace all the way (%.3f cm "
             "a frame at most)",
             most_fall),
        most_fall <= own_step_cm * 1.001);
  check(text("... and off only once it is back (%.2f s)", off_at), off_at >= plane_out_at + 0.5);
  check("... every offset exactly zero", max_size(out.dz) == 0.0);
}

// Catches: "level" taken as the horizontal where a reference is set -- in
// what the base is walked to, in what counts as past reach and as a tilt
// fault, and in the speed floor that goes with them.
TEST_CASE("Level.Law.LevelReferenceIsWhatLevelMeans") {

  // Standing on the reference: nothing to do.
  {
    Toy toy(12.0);
    toy.tuning.level_reference_deg = Vec2(2.0, -1.0);
    toy.ground_deg = Vec2(2.0, -1.0);
    toy.in.speed_cm_s = 40.0;
    toy.in.stick = true;
    const Outputs out = toy.run(3.0);
    expect_status("on the reference", out, Status::LEVELLING);
    check("On the reference: no offsets", max_size(out.dz) <= 1.0e-6);
    check("On the reference: the wanted attitude is the reference",
          length(out.wanted_deg - toy.tuning.level_reference_deg) <= 1.0e-6);
  }
  // On flat ground the base is walked TO the reference.
  {
    Toy toy(12.0);
    toy.tuning.level_reference_deg = Vec2(2.0, -1.0);
    toy.in.speed_cm_s = 40.0;
    toy.in.stick = true;
    const Outputs out = toy.run(6.0);
    check("Flat ground: the base ends on the reference",
          length(toy.attitude() - toy.tuning.level_reference_deg) <= 0.25);
    check("... by a correction the other way",
          out.applied_deg.x() < -1.5 && out.applied_deg.y() > 0.5);
  }
  // 4 cm of travel (hard reach 4.45 deg), reference 4 deg nose DOWN, ground
  // 8 deg nose up: the legs leave the base at 3.55 deg. That is under the
  // 5 deg policy off the horizontal, but 7.55 off the reference: past reach.
  {
    Toy toy(4.0);
    toy.tuning.level_reference_deg = Vec2(-4.0, 0.0);
    toy.ground_deg = Vec2(8.0, 0.0);
    toy.in.speed_cm_s = 40.0;
    toy.in.stick = true;
    const Outputs out = toy.run(10.0);
    check("Reference nose down: the base is under 5 deg off the horizontal", out.tilt_deg < 4.0);
    expect_status("reference nose down", out, Status::PAST_REACH);
    check_equal("... the wanted attitude is the policy's 5 deg off the reference",
                out.wanted_deg.x(), -4.0 + toy.tuning.max_tilt_deg, 0.05);
    check("... and the drive is at its floor",
          out.speed_scale <= toy.tuning.min_speed_scale + 1.0e-6);
  }
  // Reference 4 deg nose UP, ground 17: the base is left at 12.55 deg, over
  // the 12 deg fault off the horizontal but 8.55 off the reference: past
  // reach, and no tilt fault.
  {
    Toy toy(4.0);
    toy.tuning.level_reference_deg = Vec2(4.0, 0.0);
    toy.ground_deg = Vec2(17.0, 0.0);
    toy.in.speed_cm_s = 40.0;
    toy.in.stick = true;
    const Outputs out = toy.run(10.0);
    check("Reference nose up: the base is over 12 deg off the horizontal",
          out.tilt_deg > toy.tuning.fault_tilt_deg);
    expect_status("reference nose up", out, Status::PAST_REACH);
  }
}

// Catches: the correction's own rate limit left out of the closed loop (only
// the legs' rates would then bound it, and legs with none would be snapped).
TEST_CASE("Level.Law.CorrectionRateBinds") {

  // Legs with no rate limit of their own and room to spare; the ground
  // goes to 8 deg at once.
  Toy toy(40.0);
  for (LegReach &leg : toy.legs) {
    leg.max_rate_cm_s = 0.0;
  }
  toy.in.speed_cm_s = 40.0;
  toy.in.stick = true;
  Outputs out = toy.run(1.0);
  toy.ground_deg = Vec2(8.0, 0.0);
  Vec2 last = out.applied_deg;
  Real most_step = 0.0;
  int limited_frames = 0;
  for (int index = 0; index < 32; ++index) {
    out = toy.step(kFrame);
    most_step = max(most_step, length(out.applied_deg - last));
    limited_frames += out.rate_limited ? 1 : 0;
    last = out.applied_deg;
  }
  const Real max_step = toy.tuning.max_correction_rate_deg_per_sec * kFrame;
  check("The correction never moves faster than its rate", most_step <= max_step + 1.0e-9);
  check("... and did move at it", most_step >= max_step - 1.0e-9);
  // 8 deg at 10 deg/s: most of a second on the limit.
  check("... for most of a second, and said so", limited_frames >= 8);
  check("The base is level two seconds on", inclination(toy.attitude()) <= 0.3);
}

// Catches: the terrain estimate fed the attitude as read where the law's
// low-passed one is meant (one bad reading would go into the feed-forward at
// five times the weight).
TEST_CASE("Level.Law.TerrainEstimateUsesTheFilteredAttitude") {

  // A tick short enough for the attitude filter to do something: 0.01 s is
  // a fifth of its 0.05 s and a fifteenth of the terrain's 0.15 s.
  const Real tick = 0.01;
  Toy toy(12.0);
  toy.in.speed_cm_s = 40.0;
  toy.in.stick = true;
  Outputs out;
  for (int index = 0; index < 100; ++index) {
    out = toy.step(tick);
  }
  check("Flat ground: everything at zero", length(out.ground_deg) == 0.0 &&
                                               length(out.attitude_deg) == 0.0 &&
                                               max_size(out.dz) == 0.0);

  // One reading 5 deg out. The legs have not moved, so the achieved
  // correction is nothing: A = 5 / 5, G = A / 15.
  toy.reading_offset_deg = Vec2(5.0, 0.0);
  out = toy.step(tick);
  check_equal("The filtered attitude takes a fifth of the spike", out.attitude_deg.x(), 1.0,
              1.0e-9);
  check_equal("... and the terrain estimate a fifteenth of that", out.ground_deg.x(), 1.0 / 15.0,
              1.0e-9);
}

// Catches: a per-axis limit not seen as a limit -- a correction held on its
// roll cap by a steep cross fall taken for a divergence and latched off, not
// reported as past reach, the drive not slowed, the integral wound up
// against the cap.
TEST_CASE("Level.Law.AxisLimitIsReachNotADivergence") {

  // Plenty of travel; roll capped at 6 deg. (At a pace the ends of these
  // slopes could be taken at: the speed cap has no business here but for
  // the slope past reach.)
  Toy toy(40.0);
  toy.tuning.max_correction_deg = Vec2(15.0, 6.0);
  toy.in.speed_cm_s = 15.0;
  toy.in.stick = true;

  // 9 deg of cross fall: the cap takes 6 and the base is planned to keep 3,
  // inside the policy. That is levelling as far as it goes -- and the base
  // is 3 deg off level, so it is said: at reach, at the most correction
  // allowed.
  toy.ground_deg = Vec2(0.0, 9.0);
  Outputs out = toy.run(8.0);
  expect_state("9 deg", out, State::ACTIVE);
  expect_status("9 deg", out, Status::AT_REACH);
  check("9 deg: what stops it is the per-axis limit", out.reach_limit == ReachLimit::AXIS_LIMIT);
  check("9 deg: level.reach reads none left", out.reach_left <= 0.01);
  check_equal("9 deg: the wanted roll is what the cap leaves", out.wanted_deg.y(), 3.0, 0.05);
  check_equal("9 deg: the roll correction rests on its cap", out.applied_deg.y(), 6.0, 0.05);
  check("9 deg: full speed", out.speed_scale > 0.99);

  // 15 deg: the cap takes 6, the policy lets the wanted roll go to 5, and
  // 4 deg of error stay for good -- large, steady, with every leg in reach.
  toy.ground_deg = Vec2(0.0, 15.0);
  bool faulted = false;
  for (int index = 0; index < 16 * 12; ++index) {
    out = toy.step(kFrame);
    faulted = faulted || out.state == State::FAULTED;
  }
  check_not("15 deg: a correction held on its cap is not a divergence", faulted);
  expect_state("15 deg", out, State::ACTIVE);
  check("15 deg: every leg has room (it is the cap that holds)", out.fraction >= 1.0);
  check("15 deg: the error is over the divergence watch's 3 deg",
        out.error_deg > kDivergenceErrorDeg + 0.5);
  expect_status("15 deg", out, Status::PAST_REACH);
  check_equal("15 deg: the wanted roll stops at the policy's limit", out.wanted_deg.y(),
              toy.tuning.max_tilt_deg, 0.05);
  check("15 deg: the roll correction is on its cap, not past it",
        out.applied_deg.y() <= 6.0 + 1.0e-9 && out.applied_deg.y() >= 5.99);
  check("15 deg: the drive is slowed to the floor",
        out.speed_scale <= toy.tuning.min_speed_scale + 1.0e-6);
  check("15 deg: the roll integral is not wound up against the cap",
        abs(toy.state.loop.get_integral().y()) <= 0.05);

  // Back inside: level again, and at full speed in the end.
  toy.ground_deg = Vec2(0.0, 3.0);
  out = toy.run(10.0);
  expect_status("3 deg", out, Status::LEVELLING);
  check("3 deg: level again", inclination(toy.attitude()) <= 0.2);
  check("3 deg: full speed again", out.speed_scale > 0.99);
}

// Catches: a leg or a clearance point that is not a number let through to
// the plane fit (the terrain estimate would then keep it for good, and the
// offsets of that step would be neither rate-limited nor a plane).
TEST_CASE("Level.Law.LegThatIsNotANumberHolds") {

  const Real bad = nan_reading<Real>();
  const Real huge = infinite_reading<Real>();
  const char *const names[8] = {"a leg's x",
                                "a leg's y",
                                "a leg's travel",
                                "a leg's rate",
                                "a leg's radius",
                                "a leg's measured height",
                                "the ground under a leg's stance",
                                "a point's height"};
  for (int which = 0; which < 8; ++which) {
    Toy toy(12.0);
    toy.ground_deg = Vec2(4.0, 3.0);
    toy.in.speed_cm_s = 40.0;
    toy.in.stick = true;
    ClearancePoint &point = toy.points.emplace_back();
    point.xy = Vec2(30.0, 0.0);
    point.underside_z = -20.0;
    point.min_cm = 3.0;
    Outputs out = toy.run(6.0);
    const LegValues held = out.dz;
    check(text("%s: levelled first", names[which]),
          inclination(toy.attitude()) <= 0.2 && max_size(held) > 2.0);

    // One step with one number that is not one.
    toy.spoil = [which, bad, huge](std::vector<LegReach> &legs,
                                   std::vector<ClearancePoint> &points) {
      switch (which) {
      case 0:
        legs[2].xy[0] = bad;
        break;
      case 1:
        legs[5].xy[1] = huge;
        break;
      case 2:
        legs[0].max_z = bad;
        break;
      case 3:
        legs[1].max_rate_cm_s = bad;
        break;
      case 4:
        legs[3].radius_cm = bad;
        break;
      case 5:
        legs[4].measured_z = bad;
        break;
      case 6:
        legs[2].stance_ground_z = bad;
        break;
      default:
        points[0].underside_z = bad;
        break;
      }
    };
    out = toy.step(kFrame);
    expect_state(names[which], out, State::HOLDING);
    check(text("%s: the offsets are the ones held, to the last bit", names[which]),
          max_difference(out.dz, held) == 0.0);
    check_not(text("%s: nothing is written", names[which]), out.write);
    check(text("%s: the terrain estimate is still a number", names[which]),
          is_finite(out.ground_deg.x()) && is_finite(out.ground_deg.y()));

    // Good again: on from there with no step, and still the right ground.
    toy.spoil = nullptr;
    out = toy.step(kFrame);
    expect_state(names[which], out, State::ACTIVE);
    expect_action(names[which], out, Action::COLD_RESUME);
    check(text("%s: the recovery does not step", names[which]),
          max_difference(out.dz, held) <= 1.0e-6);
    out = toy.run(2.0);
    check(text("%s: the ground is read as it is", names[which]),
          length(out.ground_deg - toy.ground_deg) <= 0.05);
    check(text("%s: the base is level", names[which]), inclination(toy.attitude()) <= 0.2);
    check(text("%s: the offsets are numbers", names[which]),
          is_finite(max_size(out.dz)) && max_difference(out.dz, held) <= 0.05);
  }
}

// Catches: the soft zone's taper taken for a rate limit (the integral, held
// while rate-limited, could then hardly trim a leg that works inside the
// zone -- which is where a slope past the planned reach leaves it).
TEST_CASE("Level.Law.IntegralTrimsInsideTheSoftZone") {

  // 4 cm of travel on 6 deg: the wanted tilt is planned to leave the corner
  // legs 1.5 cm out, on the edge of the soft zone (2 cm short of the 3.5
  // the margin allows). Joints that reach three quarters of their commands
  // need a third more command than that: every bit of the trim is made
  // inside the zone.
  Toy toy(4.0);
  toy.ground_deg = Vec2(6.0, 0.0);
  toy.joint_share = 0.75;
  toy.in.speed_cm_s = 40.0;
  toy.in.stick = true;

  Outputs out;
  Vec2 last_integral = Vec2{};
  int in_zone_with_error = 0;
  int trimmed = 0;
  for (int index = 0; index < 16 * 6; ++index) {
    out = toy.step(kFrame);
    const Vec2 integral = toy.state.loop.get_integral();
    const Real pitch_error = abs(out.attitude_deg.x() - out.wanted_deg.x());
    // A leg more than 1.5 cm out has under 2.5 cm of its 4 left.
    if (out.min_margin_cm < 2.5 && pitch_error > toy.tuning.deadband_deg + 0.02 &&
        out.fraction >= 1.0) {
      ++in_zone_with_error;
      trimmed += integral.x() > last_integral.x() ? 1 : 0;
    }
    last_integral = integral;
  }
  check("There was trimming to do inside the soft zone", in_zone_with_error >= 8);
  check(text("The integral moved on every such frame but the odd one (%d of %d)", trimmed,
             in_zone_with_error),
        trimmed >= in_zone_with_error - 2);
  // (The base is held 4 deg off level: at reach, whatever fits.)
  expect_status("at the end", out, Status::AT_REACH);
  check("The base rests on the wanted tilt, to the deadband",
        abs(toy.attitude().x() - out.wanted_deg.x()) <= toy.tuning.deadband_deg + 0.05);
  check("... by a correction past the planned reach, inside the zone",
        out.applied_deg.x() > 2.3 && out.min_margin_cm < 2.5);
}

// Catches: offsets that move faster than the legs may when it is not the
// plane that moves them -- the height term stepping as a leg leaves the
// support set, and the cut at reach falling in one step.
TEST_CASE("Level.Law.LegRateHoldsThroughASupportChangeAndACut") {

  // 0.8 of 12 cm/s, a frame of it.
  const Real max_step_cm = 0.8 * 12.0 * kFrame;

  // Levelled on 6 deg: the front legs 4.73 cm in, the rear 4.73 out. A
  // front leg's baseline is then drawn up 3 cm (a stance that lifts it):
  // it leaves the support set, the mean over the five that stand moves by
  // 4.73 / 5, and every leg's offset wants to step 0.95 cm with it.
  {
    Toy toy(12.0);
    toy.ground_deg = Vec2(6.0, 0.0);
    toy.in.speed_cm_s = 40.0;
    toy.in.stick = true;
    Outputs out = toy.run(6.0);
    const LegValues before = out.dz;
    toy.legs[0].base_z += 3.0;
    toy.legs[0].measured_z += 3.0;
    LegValues last = before;
    Real most_step = 0.0;
    Real least_scale = 1.0;
    bool said = false;
    for (int index = 0; index < 16; ++index) {
      out = toy.step(kFrame);
      most_step = max(most_step, max_difference(out.dz, last));
      least_scale = min(least_scale, out.speed_scale);
      said = said || (index == 0 && out.rate_limited && out.rate_use > 1.0);
      last = out.dz;
    }
    check("A leg left the support set: the height term did move", abs(out.dz[5] - before[5]) > 0.9);
    check(text("... and no leg moved faster than 0.8 of its rate (%.3f cm a "
               "frame at most, %.3f allowed)",
               most_step, max_step_cm),
          most_step <= max_step_cm + slack(1.0e-9));
    check("... which the step said, with the rate the jump asked", said);
    // Offsets catching up with a height term are not the ground asking
    // more than the legs can give: nothing for the drive to slow for.
    check("... and the drive was not slowed for it", least_scale >= 1.0 - 1.0e-9);
    check("The base is still level", inclination(toy.attitude()) <= 0.3);
  }

  // Levelled on 6 deg again; then the reach is cut under the legs in one
  // step (the margin widened, as a stand-in for a limit that moves): the
  // share that fits falls to 2.5 of the 4.73 cm at once.
  {
    Toy toy(12.0);
    toy.ground_deg = Vec2(6.0, 0.0);
    toy.in.speed_cm_s = 40.0;
    toy.in.stick = true;
    Outputs out = toy.run(6.0);
    toy.tuning.leg_range_margin_cm = 9.5;
    LegValues last = out.dz;
    Real most_step = 0.0;
    for (int index = 0; index < 16; ++index) {
      out = toy.step(kFrame);
      most_step = max(most_step, max_difference(out.dz, last));
      last = out.dz;
    }
    check("The reach was cut: the legs came back to it",
          out.fraction < 1.0 && max_size(out.dz) <= 2.5 + 0.01);
    check(text("... and no leg faster than 0.8 of its rate (%.3f cm a frame at "
               "most, %.3f allowed)",
               most_step, max_step_cm),
          most_step <= max_step_cm + slack(1.0e-9));
  }
}

// Catches: levelling taken up again part way through a release's open-loop
// ramp (the switch thrown back on; the attitude lost and found) with the
// loop as it was before the ramp -- its integral would ask again, at once,
// for what was just ramped out.
TEST_CASE("Level.Law.ReleaseTakenBackGoesOnWithoutAStep") {

  // Joints that reach 0.7 of their commands: the integral holds 2.6 deg of
  // trim, which a release's walk leaves to be ramped out open loop.
  const auto make_toy = [](Toy &toy) {
    toy.ground_deg = Vec2(6.0, 0.0);
    toy.joint_share = 0.7;
    toy.in.speed_cm_s = 40.0;
    toy.in.stick = true;
    toy.run(8.0);
  };
  // The most any leg's command moves in a frame over the next Frames.
  const auto most_step_over = [](Toy &toy, int frames, Outputs &out) {
    Real most = 0.0;
    LegValues last = toy.commands();
    for (int index = 0; index < frames; ++index) {
      out = toy.step(kFrame);
      most = max(most, max_difference(toy.commands(), last));
      last = toy.commands();
    }
    return most;
  };

  // Switched off, and on again three frames into the open-loop ramp.
  {
    Toy toy(12.0);
    make_toy(toy);
    check("Levelled, with a trim in the integral",
          inclination(toy.attitude()) <= 0.25 && toy.state.loop.get_integral().x() > 1.5);
    toy.in.enable = false;
    Outputs out;
    int open_frames = 0;
    for (int index = 0; index < 200 && open_frames < 3; ++index) {
      out = toy.step(kFrame);
      open_frames += out.open_loop ? 1 : 0;
    }
    check_equal("The release reached its open-loop ramp", open_frames, 3);
    expect_state("ramping out", out, State::RELEASING);
    check("... with correction still to go", out.applied_deg.x() > 1.0);

    toy.in.enable = true;
    const Vec2 applied_before = out.applied_deg;
    out = toy.step(kFrame);
    expect_state("switched back on", out, State::ACTIVE);
    expect_action("switched back on", out, Action::NONE);
    check_not("Switched back on: closed loop again", out.open_loop);
    check("... from the correction as it stood", length(out.applied_deg - applied_before) <= 0.02);
    // The stale integral would ask for some 2 deg back at 10 deg/s: half
    // a centimetre a frame at the corners. (Four frames: after that the
    // walk back to level is itself up to a tenth of a centimetre a frame.)
    const Real most_step = most_step_over(toy, 4, out);
    check(text("... and no leg steps (%.3f cm a frame at most)", most_step), most_step <= 0.1);
    out = toy.run(8.0);
    expect_state("levelling again", out, State::ACTIVE);
    check("Level again", inclination(toy.attitude()) <= 0.25);
  }

  // Switched off; the attitude is lost for 12 frames of the release (the
  // correction ramped out open loop meanwhile) and then read again, while
  // the wanted attitude is still on its way: the walk goes on.
  {
    Toy toy(12.0);
    make_toy(toy);
    toy.in.enable = false;
    Outputs out = toy.step(kFrame);
    out = toy.step(kFrame);
    check_not("A release starts closed loop", out.open_loop);
    toy.readable = false;
    const Vec2 applied_before = out.applied_deg;
    for (int index = 0; index < 12; ++index) {
      out = toy.step(kFrame);
      expect_state("released blind", out, State::RELEASING);
      check("Released blind: open loop", out.open_loop);
    }
    check("Released blind: the ramp took a degree out",
          length(out.applied_deg - applied_before) > 0.9);
    toy.readable = true;
    const Real most_step = most_step_over(toy, 4, out);
    expect_state("reading again", out, State::RELEASING);
    check_not("Reading again: closed loop again", out.open_loop);
    check(text("... and no leg steps (%.3f cm a frame at most)", most_step), most_step <= 0.1);
    for (int index = 0; index < 320 && out.state != State::OFF; ++index) {
      out = toy.step(kFrame);
    }
    expect_state("released in the end", out, State::OFF);
    check("... onto the stance", max_size(toy.offset) == 0.0);
  }
}

// Catches: the offsets' common height stepping as fast as the legs can go
// when a leg leaves or joins the support set. On legs fast enough to make the
// whole step inside one frame the leg-rate limit never binds, every standing
// leg is told the step at once, and legs that do not answer alike pitch the
// base with it: the ride height has its own, gentler rate.
TEST_CASE("Level.Law.RideHeightSlewsThroughASupportChange") {

  // Legs that move 60 cm/s: 0.8 of that is 3 cm a frame, more than any
  // height term here.
  Toy toy(12.0);
  for (LegReach &leg : toy.legs) {
    leg.max_rate_cm_s = 60.0;
  }
  toy.ground_deg = Vec2(6.0, 0.0);
  toy.in.speed_cm_s = 40.0;
  toy.in.stick = true;
  Outputs out = toy.run(6.0);
  check("Levelled on 6 deg", inclination(toy.attitude()) <= 0.3);

  // The ride height's rate, a frame of it; and a hair for the plane, which
  // stands still here. It is picked up over kRideHeightRampSeconds: the
  // first frame's move is a frame's worth of that rise in speed.
  const Real max_step_cm = toy.tuning.ride_height_rate_cm_per_sec * kFrame + 0.01;
  const Real max_first_cm =
      toy.tuning.ride_height_rate_cm_per_sec * (kFrame / kRideHeightRampSeconds) * kFrame + 0.01;
  // A front leg's baseline drawn up 3 cm leaves the support set, and let
  // down again joins it: either way the mean over the legs that stand
  // moves by 4.73 / 5 = 0.95 cm.
  for (int pass = 0; pass < 2; ++pass) {
    const char *what = pass == 0 ? "a leg leaves the support set" : "a leg joins the support set";
    const LegValues before = out.dz;
    const Real lift = pass == 0 ? 3.0 : -3.0;
    toy.legs[0].base_z += lift;
    toy.legs[0].measured_z += lift;
    LegValues last = before;
    Real most_step = 0.0;
    Real first_step = 0.0;
    Real last_step = 0.0;
    bool said = false;
    for (int index = 0; index < 16; ++index) {
      out = toy.step(kFrame);
      last_step = max_difference(out.dz, last);
      most_step = max(most_step, last_step);
      first_step = index == 0 ? last_step : first_step;
      said = said || (index == 0 && out.rate_limited);
      last = out.dz;
    }
    check(text("%s: the height term did move", what), abs(out.dz[5] - before[5]) > 0.9);
    check(text("%s: ... at the ride height's rate, not the legs' (%.3f cm a "
               "frame at most, %.3f allowed)",
               what, most_step, max_step_cm),
          most_step <= max_step_cm);
    check(text("%s: ... picking that rate up from rest (%.3f cm in the first "
               "frame, %.3f allowed)",
               what, first_step, max_first_cm),
          first_step <= max_first_cm && first_step > 0.0);
    check(text("%s: ... and at rest again within the second (%.4f cm in the "
               "last frame)",
               what, last_step),
          last_step <= 0.01 && !out.rate_limited);
    check(text("%s: ... which the step said", what), said);
    check(text("%s: the base is still level", what), inclination(toy.attitude()) <= 0.3);
    out = toy.run(2.0);
  }

  // With no ride-height rate the legs' own rate is the only limit, as it
  // was: the step is made at once.
  {
    toy.tuning.ride_height_rate_cm_per_sec = 0.0;
    const LegValues before = out.dz;
    toy.legs[0].base_z += 3.0;
    toy.legs[0].measured_z += 3.0;
    out = toy.step(kFrame);
    check("No ride-height rate: the legs' rate alone limits the step",
          abs(out.dz[5] - before[5]) > 0.9);
  }
}

// Catches: a release that waits out its time limit whenever the integral
// holds a trim and the ground estimate is not perfectly still. The walk back
// ends when the wanted attitude has reached the ground's; "reached" asked of a
// live estimate as "exactly on it and not moving" never comes true on a real
// base, whose attitude always moves in its last digits.
TEST_CASE("Level.Law.ReleaseArrivesOnAGroundEstimateThatIsNeverStill") {

  // Joints that reach 0.7 of their commands: the integral holds 2.6 deg of
  // trim. The attitude reads 0.003 deg high and low by turns, as a
  // simulator's does.
  Toy toy(12.0);
  toy.ground_deg = Vec2(6.0, 0.0);
  toy.joint_share = 0.7;
  toy.in.speed_cm_s = 40.0;
  toy.in.stick = true;
  toy.run(8.0);
  check("Levelled, with a trim in the integral",
        inclination(toy.attitude()) <= 0.25 && toy.state.loop.get_integral().x() > 1.5);

  toy.in.enable = false;
  Outputs out;
  Real open_at = -1.0;
  Real off_at = -1.0;
  RampWatch watch;
  for (int index = 0; index < 160 && off_at < 0.0; ++index) {
    toy.reading_offset_deg =
        Vec2((index % 2 == 0) ? 0.003 : -0.003, (index % 3 == 0) ? -0.002 : 0.002);
    out = toy.step(kFrame);
    watch.feed(out, kFrame);
    if (open_at < 0.0 && out.open_loop) {
      open_at = (index + 1) * kFrame;
    }
    if (out.state == State::OFF) {
      off_at = (index + 1) * kFrame;
    }
  }
  // 6 deg back at 3 deg/s and 4 deg/s^2 is 2.75 s; then the trim, 2.6 deg
  // of it, ramped out on the same policy in some 1.7 s.
  check(text("The walk back ended when the wanted attitude reached the "
             "ground's (%.2f s), not at the time limit",
             open_at),
        open_at > 2.0 && open_at <= 3.5);
  check(text("... and the trim was ramped out after it (off %.2f s after the "
             "switch)",
             off_at),
        off_at > open_at && off_at <= 5.5);
  check(text("... within the tilt policy (%.2f deg/s, %.2f deg/s2)", watch.most_rate,
             watch.most_accel),
        watch.most_rate <= 3.0 + 1.0e-6 && watch.most_accel <= 4.0 + 1.0e-6);
  check("... onto the stance", max_size(toy.offset) == 0.0);
}

// Catches: a robot parked on a slope past its legs' reach that is written to
// for ever. There the wanted tilt's goal is worked out from the ground
// estimate, which on a real base never stands quite still; the rest must not
// wait for a goal that does.
TEST_CASE("Level.Law.RestsPastReachOnAGroundEstimateThatIsNeverStill") {

  // 4 cm of travel: 6 deg is 4.09 deg past what is planned of the legs,
  // and the base keeps that. Parked; the attitude reads 0.003 deg high and
  // low by turns.
  Toy toy(4.0);
  toy.ground_deg = Vec2(6.0, 0.0);
  Outputs out;
  int writes = 0;
  bool goal_moved = false;
  Real last_ground = 0.0;
  for (int index = 0; index < 16 * 9; ++index) {
    toy.reading_offset_deg = Vec2((index % 2 == 0) ? 0.003 : -0.003, 0.0);
    out = toy.step(kFrame);
    if (index >= 16 * 7) {
      writes += out.write ? 1 : 0;
      goal_moved = goal_moved || (index > 16 * 7 && out.ground_deg.x() != last_ground);
      last_ground = out.ground_deg.x();
    }
  }
  expect_state("parked past reach", out, State::ACTIVE);
  check("The base keeps what the legs cannot take out",
        out.wanted_deg.x() > 3.5 && abs(toy.attitude().x() - out.wanted_deg.x()) <= 0.3);
  check("The ground estimate does go on moving in its last digits", goal_moved);
  check("... and the robot rests all the same", out.quiet);
  // (At rest, and held off level by the legs' reach: the second is what
  // the rider is told.)
  expect_status("parked past reach", out, Status::AT_REACH);
  check("... at a leg's travel", out.reach_limit == ReachLimit::LEG_TRAVEL);
  check_equal("... with nothing written in its last two seconds", writes, 0);
}

// Catches: the terrain estimate taking legs that do not carry the robot into
// the correction it believes was made -- found from the baselines, or told by
// the plant -- so that a raised leg's position reads as ground.
TEST_CASE("Level.Law.TerrainIsReadOffTheCarryingLegs") {

  // The base reads 1 deg nose up; the four legs it stands on have made a
  // correction of (2, -1): the ground is (3, -1). The front pair is
  // somewhere else altogether.
  const Vec2 made(2.0, -1.0);
  const Vec2 reads(1.0, 0.0);
  for (int pass = 0; pass < 2; ++pass) {
    const char *what = pass == 0 ? "raised by its baseline" : "said not to stand";
    Toy toy(12.0);
    for (int index = 0; index < count(toy.legs); ++index) {
      LegReach &leg = toy.legs[index];
      leg.measured_z = leg.base_z + plane_rise(leg.xy, true, made);
      if (index < 2) {
        if (pass == 0) {
          leg.base_z += 6.0;
        } else {
          leg.support = false;
        }
        leg.measured_z = leg.base_z + (index == 0 ? 0.3 : -2.0);
      }
    }
    Inputs in;
    in.enable = true;
    in.legs = toy.legs;
    in.support_given = pass == 1;
    in.attitude_deg = reads;
    in.attitude_valid = true;
    LawState state;
    const Outputs out = Law::step(in, kFrame, toy.tuning, state);
    expect_action(what, out, Action::START_FROM_ATTITUDE);
    check(text("%s: the ground is the attitude and the standing legs' plane "
               "(%.3f, %.3f)",
               what, out.ground_deg.x(), out.ground_deg.y()),
          length(out.ground_deg - (reads + made)) <= slack(1.0e-6));
  }
}

namespace {
/**
 * How far the legs' offsets went from where they stood (cm, the most over
 * the legs and the frames) through Frames frames in which the attitude
 * READS knock_pitch_deg[i] off what the base is doing (0 past the end), with
 * the base's speed speeds_cm_s[i] (the last one held; left alone when empty).
 */
Real offsets_moved_through(Toy &toy, std::span<const Real> knock_pitch_deg,
                           std::span<const Real> speeds_cm_s, int frames) {
  const LegValues before = toy.offset;
  Real most = 0.0;
  for (int index = 0; index < frames; ++index) {
    toy.reading_offset_deg = Vec2(has(knock_pitch_deg, index) ? knock_pitch_deg[index] : 0.0, 0.0);
    if (count(speeds_cm_s) > 0) {
      toy.in.speed_cm_s = speeds_cm_s[min(index, count(speeds_cm_s) - 1)];
    }
    toy.step(kFrame);
    most = max(most, max_difference(toy.offset, before));
  }
  toy.reading_offset_deg = Vec2{};
  return most;
}
} // namespace

// Catches: a knock taken for ground (the legs sent after an attitude that
// comes back by itself, so the knock is answered by a swing the other way),
// and, the other way about, ground that turns under a robot on the move
// followed any differently for the gate.
TEST_CASE("Level.Law.AKnockAtStandstillIsLeftToPass") {

  // Level and at rest on 4 deg; then the base reads 1.5 deg nose down for a
  // quarter of a second, and is back.
  const Real knock[4] = {-1.5, -1.5, -1.5, -1.5};
  Real moved[2] = {0.0, 0.0};
  for (int pass = 0; pass < 2; ++pass) {
    Toy toy(12.0);
    if (pass == 1) {
      toy.gate_on();
    }
    toy.ground_deg = Vec2(4.0, 0.0);
    Outputs out = toy.run(8.0);
    expect_status(pass == 0 ? "no gate, before the knock" : "before the knock", out,
                  Status::SETTLED);
    moved[pass] = offsets_moved_through(toy, knock, std::span<const Real>(), 32);
    out = toy.run(3.0);
    check(pass == 0 ? "no gate: level again after it" : "level again after it",
          inclination(toy.attitude()) <= 0.25);
  }
  note(text("a 1.5 deg knock of 0.25 s at standstill: the legs' offsets moved %.2f "
            "cm with the reading taken for the ground, %.2f cm as the law is",
            moved[0], moved[1]));
  // (A degree at the corners' 45 cm is 0.79 cm.)
  check("(taken for the ground, the knock is chased: most of a centimetre at a "
        "leg)",
        moved[0] >= 0.6);
  check("left to pass: the legs hardly move", moved[1] <= 0.3);
  check("... a third of the chase or less", moved[1] <= moved[0] / 3.0);

  // Ground that really turns under a robot on the move: 3 deg in half a
  // second at 40 cm/s, well inside what a grade break does there. Followed
  // with the gate exactly as without: the same offsets on every frame.
  Toy with(12.0);
  Toy without(12.0);
  with.gate_on();
  Real differ = 0.0;
  Real turned = 0.0;
  for (Toy *toy : {&with, &without}) {
    toy->ground_deg = Vec2(4.0, 0.0);
    toy->in.speed_cm_s = 40.0;
    toy->in.stick = true;
    toy->run(6.0);
  }
  for (int index = 0; index < 48; ++index) {
    const Vec2 ground(4.0 + 6.0 * kFrame * min(index + 1, 8), 0.0);
    with.ground_deg = ground;
    without.ground_deg = ground;
    const Outputs a = with.step(kFrame);
    const Outputs b = without.step(kFrame);
    differ = max(differ, max_difference(a.dz, b.dz));
    turned = max(turned, max_size(a.dz));
  }
  check("(the ground did turn, and the legs went with it)", turned > 4.0);
  check(text("ground turning under a robot on the move is followed as if there "
             "were no gate (%.3g cm apart at most)",
             differ),
        differ <= 1.0e-9);
}

// Catches: the pitch of a base being braked taken for the ground (a hard
// stop from speed chased as it is at standstill), the travel's allowance kept
// while it is braked, or the settling one.
TEST_CASE("Level.Law.ABaseBeingBrakedIsNotReadForTheGround") {

  // Cruising level at 60 cm/s on 4 deg; the stick is let go, the speed
  // falls away in a quarter of a second and the base pitches nose down
  // with it and comes back. The first frame is still at speed: by travel
  // alone the ground could have turned as far as the base read.
  const Real speeds[12] = {60.0, 32.0, 17.0, 9.0, 5.0, 2.6, 1.4, 0.7, 0.4, 0.2, 0.1, 0.0};
  const Real knock[7] = {0.0, -1.2, -1.27, -1.0, -0.6, -0.3, -0.1};
  Real moved[2] = {0.0, 0.0};
  for (int pass = 0; pass < 2; ++pass) {
    Toy toy(12.0);
    if (pass == 1) {
      toy.gate_on();
    }
    toy.ground_deg = Vec2(4.0, 0.0);
    toy.in.speed_cm_s = 60.0;
    toy.in.stick = true;
    toy.run(6.0);
    check("level at speed before the stop", inclination(toy.attitude()) <= 0.2);
    toy.in.stick = false;
    moved[pass] = offsets_moved_through(toy, knock, speeds, 32);
    toy.run(3.0);
    check("level again after the stop", inclination(toy.attitude()) <= 0.25);
  }
  note(text("a stop from 60 cm/s that pitches the base 1.3 deg: the legs' "
            "offsets moved %.2f cm with the reading taken for the ground, %.2f "
            "cm as the law is",
            moved[0], moved[1]));
  check("(taken for the ground, the stop's pitch is chased)", moved[0] >= 0.5);
  check("a base being braked is not read: the legs hardly move", moved[1] <= 0.2);
  check("... a quarter of the chase or less", moved[1] <= moved[0] / 4.0);
}

// Catches: rest entered, or kept, while something moves the stance under the
// offsets (nothing is then written, and the base goes off level with the
// baselines while the status reads "at rest"); a leg that was only let go
// taken for a stance being moved.
TEST_CASE("Level.Law.NoRestWhileTheBaselinesMove") {

  Toy toy(12.0);
  toy.gate_on();
  toy.ground_deg = Vec2(3.0, -2.0);
  Outputs out = toy.run(8.0);
  expect_status("parked and level", out, Status::SETTLED);
  check("parked and level: at rest, nothing written", out.quiet && !out.write);
  const auto move_all = [&toy](Real cm) {
    for (LegReach &leg : toy.legs) {
      leg.base_z += cm;
      leg.min_z += cm;
      leg.max_z += cm;
    }
  };
  // How long until it is at rest again, in frames (-1: not within three seconds).
  const auto frames_to_rest = [&toy]() {
    for (int index = 1; index <= 48; ++index) {
      if (toy.step(kFrame).quiet) {
        return index;
      }
    }
    return -1;
  };

  // A ride height being ramped under it, 0.05 cm a frame. (In the toy that
  // turns nothing: the error stays far under the wake error, so it is the
  // baselines' moving that must end the rest.)
  int quiet_frames = 0;
  int not_written = 0;
  Real most_error = 0.0;
  for (int index = 0; index < 16; ++index) {
    move_all(0.05);
    out = toy.step(kFrame);
    quiet_frames += out.quiet ? 1 : 0;
    not_written += out.write ? 0 : 1;
    most_error = max(most_error, out.error_deg);
  }
  check("(the error stayed far under the wake error)",
        most_error < toy.tuning.wake_error_deg - 0.2);
  check_equal("a baseline moving under a resting base ends the rest: no frame at rest",
              quiet_frames, 0);
  check_equal("... and every frame is written", not_written, 0);
  int frames = frames_to_rest();
  check(text("still again: at rest after the settle time, not before (%d frames)", frames),
        frames >= 15 && frames <= 18);

  // Less than the last digits of a joint: no move.
  move_all(0.5 * kBaselineStillCm);
  out = toy.step(kFrame);
  check("a baseline moved by less than counts: still at rest", out.quiet);
  // ... but a creep adds up: 0.6 of that a frame for three seconds.
  quiet_frames = 0;
  for (int index = 0; index < 48; ++index) {
    move_all(0.6 * kBaselineStillCm);
    quiet_frames += toy.step(kFrame).quiet ? 1 : 0;
  }
  check(text("a slow creep of the baselines: no rest once it has begun (%d "
             "frames at rest of 48)",
             quiet_frames),
        quiet_frames <= 1);
  frames = frames_to_rest();
  check("still again: at rest after the settle time", frames >= 15 && frames <= 18);

  // The drive mode says its stance is being changed, before a baseline has moved.
  toy.in.stance_changing = true;
  quiet_frames = 0;
  for (int index = 0; index < 24; ++index) {
    quiet_frames += toy.step(kFrame).quiet ? 1 : 0;
  }
  check_equal("a stance change under way: no rest, whether or not a baseline "
              "has moved yet",
              quiet_frames, 0);
  toy.in.stance_changing = false;
  frames = frames_to_rest();
  check("the stance change done: at rest after the settle time", frames >= 15 && frames <= 18);

  // A leg let go (nothing commands it): where its joint is, is not a
  // baseline, and its coming and going is not a stance being moved.
  toy.spoil = [](std::vector<LegReach> &legs, std::vector<ClearancePoint> &) {
    legs[2].has_baseline = false;
    legs[2].base_z += 0.3;
    legs[2].measured_z += 0.3;
  };
  quiet_frames = 0;
  for (int index = 0; index < 8; ++index) {
    quiet_frames += toy.step(kFrame).quiet ? 1 : 0;
  }
  check_equal("a leg let go: the rest goes on", quiet_frames, 8);
  toy.spoil = nullptr;
  out = toy.step(kFrame);
  check("taken back where it was: the rest goes on", out.quiet);
  // (The same move of a leg that IS commanded ends it.)
  toy.spoil = [](std::vector<LegReach> &legs, std::vector<ClearancePoint> &) {
    legs[2].base_z += 0.3;
    legs[2].measured_z += 0.3;
  };
  out = toy.step(kFrame);
  check_not("a commanded leg's baseline moved as far: the rest ends", out.quiet);
}

// Catches: a release that ends by dropping what is left of the offsets in one
// frame (a tenth of a degree's worth: a step at every leg, largest on the
// crank of a leg carried off the ground), or one kept waiting for an exact
// zero that never comes.
TEST_CASE("Level.Law.AReleaseEndsWithoutAStep") {

  for (const Real joint_share : {1.0, 0.8}) {
    Toy toy(12.0);
    toy.ground_deg = Vec2(5.0, -3.0);
    // (Joints that fall short leave the integral a trim to give back.)
    toy.joint_share = joint_share;
    toy.run(8.0);
    check("levelled", max_size(toy.offset) > 3.0);

    toy.in.enable = false;
    LegValues last = toy.offset;
    Real last_step = 0.0;
    Real step_before = 0.0;
    Real most_step = 0.0;
    int frames = 0;
    bool off = false;
    while (!off && frames < 16 * 12) {
      const Outputs out = toy.step(kFrame);
      const Real step = max_difference(toy.offset, last);
      last = toy.offset;
      ++frames;
      off = out.state == State::OFF;
      most_step = max(most_step, step);
      if (off) {
        last_step = step;
      } else {
        step_before = step;
      }
    }
    note(text("release (joints reach %.1f of their commands): off after %.2f "
              "s; the last frame moved a leg %.4f cm, the one before %.4f cm; "
              "the most in a frame %.3f cm",
              joint_share, frames * kFrame, last_step, step_before, most_step));
    if (!check("the release ended", off)) {
      continue;
    }
    check("every offset exactly zero", max_size(toy.offset) == 0.0);
    // A thousandth of a degree at the corners' 45 cm is under 0.001 cm.
    check("the last frame is no step: the ramp had brought the offsets in", last_step <= 0.002);
    // 3 deg/s at the corners is 0.15 cm a frame; the legs' own rate 0.6.
    check("no frame steps a leg", most_step <= 0.25);
    // 5.8 deg at 3 deg/s, the rate picked up and lost, and the last of
    // the ramp: not kept waiting.
    check("the release is not kept waiting for its end", frames * kFrame <= 5.0);
  }
}

// Catches: "at reach" said one tick and not the next on a slope at the very
// end of the reach (no gap between where it is said and where it is taken
// back), and what stops the legs not named until the correction has grown.
TEST_CASE("Level.Law.AtReachIsSaidSteadilyAndFromTheFirstFrame") {

  // 4 cm of travel: 1.5 cm planned at the corners' 45 cm, 1.909 deg.
  const Real planned_deg = rad_to_deg(atan(1.5 / 45.0));
  Toy toy(4.0);
  toy.in.speed_cm_s = 40.0;
  toy.in.stick = true;

  // 0.09 deg past the planned reach: under where it is said.
  toy.ground_deg = Vec2(planned_deg + 0.09, 0.0);
  Outputs out = toy.run(4.0);
  expect_status("0.09 deg past the planned reach", out, Status::LEVELLING);
  check("0.09 deg past: no limit named", out.reach_limit == ReachLimit::NONE);
  // 0.19 past: said.
  toy.ground_deg = Vec2(planned_deg + 0.19, 0.0);
  out = toy.run(4.0);
  expect_status("0.19 deg past the planned reach", out, Status::AT_REACH);
  check("0.19 deg past: a leg's travel", out.reach_limit == ReachLimit::LEG_TRAVEL);
  // Back to 0.09 past: between the two, and it stays said.
  toy.ground_deg = Vec2(planned_deg + 0.09, 0.0);
  int not_said = 0;
  for (int index = 0; index < 16 * 4; ++index) {
    not_said += toy.step(kFrame).status == Status::AT_REACH ? 0 : 1;
  }
  check_equal("back to 0.09 deg past: said on every frame still", not_said, 0);
  // 0.02 past: taken back.
  toy.ground_deg = Vec2(planned_deg + 0.02, 0.0);
  out = toy.run(4.0);
  expect_status("0.02 deg past the planned reach", out, Status::LEVELLING);

  // Switched on far past reach: what stops the legs is named on the very
  // first frame, with the correction still nothing.
  Toy fresh(4.0);
  fresh.ground_deg = Vec2(6.0, 0.0);
  out = fresh.step(kFrame);
  expect_state("switched on past reach, first frame", out, State::ACTIVE);
  expect_status("switched on past reach, first frame", out, Status::AT_REACH);
  check("switched on past reach, first frame: a leg's travel is named",
        out.reach_limit == ReachLimit::LEG_TRAVEL);
  check("... with no offset given yet", max_size(out.dz) == 0.0);
}

// Catches: the wanted attitude walked while a drive mode's stance is being
// changed under the legs (the rider is then turned by the walk and by the
// stance's own rock at once); the walk stopped dead rather than within the
// tilt policy's acceleration; a release that runs its time out while it
// waits, and finishes open loop.
TEST_CASE("Level.Law.WantedHeldWhileTheStanceChanges") {

  // The largest change of the wanted attitude's rate from one frame to the
  // next over Frames frames (deg/s^2), and where the rate ends (deg/s).
  struct Walk {
    Real most_accel = 0.0;
    Real most_rate = 0.0;
    Real end_rate = 0.0;
  };
  const auto watch = [](Toy &toy, int frames, Vec2 &in_out_wanted, Vec2 &in_out_rate) {
    Walk walk;
    for (int index = 0; index < frames; ++index) {
      const Outputs out = toy.step(kFrame);
      const Vec2 rate = (out.wanted_deg - in_out_wanted) / kFrame;
      walk.most_accel = max(walk.most_accel, length(rate - in_out_rate) / kFrame);
      walk.most_rate = max(walk.most_rate, length(rate));
      in_out_wanted = out.wanted_deg;
      in_out_rate = rate;
    }
    walk.end_rate = length(in_out_rate);
    return walk;
  };

  {
    // Switched on on a slope, a second and a half into the walk to level:
    // the wanted attitude is moving at the policy's rate.
    Toy toy(12.0);
    toy.ground_deg = Vec2(6.0, 3.0);
    Outputs out = toy.run(1.5 - kFrame);
    Vec2 wanted = out.wanted_deg;
    Vec2 rate = Vec2{};
    out = toy.step(kFrame);
    rate = (out.wanted_deg - wanted) / kFrame;
    wanted = out.wanted_deg;
    check("(walking to level at the policy's rate)",
          length(rate) >= toy.tuning.tilt_rate_deg_per_sec - 0.05 && length(wanted) > 2.0);

    // A drive mode's stance begins to change: the walk stops, within the
    // policy's acceleration, and waits.
    toy.in.stance_changing = true;
    const Walk stopping = watch(toy, 16, wanted, rate);
    note(text("stance change during the walk: the wanted attitude's rate changed by "
              "%.2f deg/s^2 at most, ended at %.3f deg/s, held at (%.2f, %.2f)",
              stopping.most_accel, stopping.end_rate, wanted.x(), wanted.y()));
    check("the walk stops within the policy's acceleration",
          stopping.most_accel <= toy.tuning.tilt_accel_deg_per_sec2 + slack(1.0e-6, kCoarseAccel));
    check_equal("... and has stopped within a second", stopping.end_rate, 0.0, 1.0e-9);
    const Vec2 held = wanted;
    check("(short of level: there is a walk left to wait with)", length(held) > 0.5);
    const Walk waiting = watch(toy, 32, wanted, rate);
    check("held for as long as the stance changes",
          waiting.most_rate <= 1.0e-9 && length(wanted - held) <= 1.0e-9);
    expect_state("levelling still, on the attitude held", toy.step(kFrame), State::ACTIVE);
    check("... the base held there", length(toy.attitude() - held) <= 0.3);

    // The stance has arrived: the walk goes on, again within the policy.
    toy.in.stance_changing = false;
    const Walk again = watch(toy, 64, wanted, rate);
    check("the walk goes on once the stance has arrived", again.most_rate >= 1.0);
    check("... within the policy's rate and acceleration",
          again.most_rate <= toy.tuning.tilt_rate_deg_per_sec + slack(1.0e-6) &&
              again.most_accel <= toy.tuning.tilt_accel_deg_per_sec2 + slack(1.0e-6, kCoarseAccel));
    check("... to level", length(wanted) <= 0.05 && inclination(toy.attitude()) <= 0.25);
  }
  {
    // Level on a slope, and the mode becomes one it does not level in, its
    // stance change beginning with it: the base is given back only once
    // the stance has arrived, however long that takes.
    Toy toy(12.0);
    toy.ground_deg = Vec2(-5.0, 2.0);
    Outputs out = toy.run(8.0);
    check("(level on the slope)", inclination(toy.attitude()) <= 0.25);
    toy.in.mode = Mode::RELEASE;
    toy.in.stance_changing = true;
    Vec2 wanted = out.wanted_deg;
    Vec2 rate = Vec2{};
    // Longer than a release may run closed loop (kReleaseMaxSeconds).
    const Walk waiting =
        watch(toy, round_to_int((kReleaseMaxSeconds + 2.0) / kFrame), wanted, rate);
    out = toy.step(kFrame);
    expect_state("a release that waits for the stance", out, State::RELEASING);
    check("the wanted attitude did not move while the stance changed", waiting.most_rate <= 1.0e-9);
    check("the base stayed level meanwhile", inclination(toy.attitude()) <= 0.25);
    check_not("the wait does not count against the release's time: still closed loop",
              out.open_loop);
    toy.in.stance_changing = false;
    wanted = out.wanted_deg;
    rate = Vec2{};
    const Walk back = watch(toy, 80, wanted, rate);
    check("then it walks back to the ground's attitude",
          back.most_rate >= 1.0 &&
              back.most_rate <= toy.tuning.tilt_rate_deg_per_sec + slack(1.0e-6));
    out = toy.run(2.0);
    expect_state("given back", out, State::SUSPENDED);
    check("... on its stance",
          length(toy.attitude() - toy.ground_deg) <= 1.0e-6 && max_size(toy.offset) == 0.0);
  }
}

// Catches: a hand-back whose plane is taken up with the offsets the allocation
// would give rather than the ones the plant could leave on the legs: a leg it
// could not leave the plane on (a raised leg on its stop) is then stepped to
// the allocation's offset on the first frame after.
TEST_CASE("Level.Law.AdoptKeepsTheOffsetsLeft") {

  // The front pair carried 8 cm off the ground, 0.3 cm short of its stop.
  Toy toy(12.0);
  for (int index = 0; index < 2; ++index) {
    toy.legs[index].base_z = -22.0;
    toy.legs[index].measured_z = -22.0;
    toy.legs[index].max_z = -21.7;
    // (The toy's own base stands on the other four: where this pair is says nothing of its
    // attitude.)
    toy.legs[index].carry_share = 0.0;
  }
  LegValues stance_z;
  for (const LegReach &leg : toy.legs) {
    stance_z.push_back(leg.base_z);
  }
  toy.ground_deg = Vec2(-5.0, 0.0);
  Outputs out = toy.run(8.0);
  check("(level nose down, the raised pair let out with the plane)",
        inclination(toy.attitude()) <= 0.25 && toy.offset[0] < -3.0);

  // A take-over: folded, and the taker draws the raised pair back up onto
  // its stance height (the rest it leaves as they were, level).
  toy.in.yield = true;
  toy.in.mode = Mode::TAKEN;
  out = toy.step(0.0);
  expect_action("the yield", out, Action::FOLD);
  for (int index = 0; index < 2; ++index) {
    toy.legs[index].base_z = -22.0;
  }
  toy.run(1.0);

  // The hand-back: the plane out of the baselines, but for the raised pair,
  // whose baselines cannot go past their stop.
  Adoption adoption;
  if (!check("a plan", plan_adoption(toy.legs, stance_z, std::span<const ClearancePoint>(),
                                     toy.tuning, adoption))) {
    return;
  }
  for (int index = 0; index < count(toy.legs); ++index) {
    toy.legs[index].base_z = adoption.base_z[index];
    toy.offset[index] = adoption.dz[index];
  }
  check("(the raised pair could keep only what its stop allows)",
        adoption.dz[0] > -0.31 && adoption.dz[0] <= 0.0 && adoption.dz[4] > 1.0);
  toy.in.resume = true;
  toy.in.resume_has_plane = true;
  toy.in.resume_plane_deg = adoption.plane_deg;
  toy.in.resume_dz = adoption.dz;
  toy.in.mode = Mode::ALLOWED;
  const LegValues left = toy.offset;
  out = toy.step(0.0);
  expect_action("the hand-back", out, Action::ADOPT);
  expect_state("the hand-back", out, State::ACTIVE);
  check("the offsets the law goes on from are the ones left on the legs",
        max_difference(out.dz, left) <= 1.0e-9);

  // The first frame after: the raised pair is on its way to the plane's
  // offset at the legs' rate, not there in one step; the legs that stand
  // have not moved.
  out = toy.step(kFrame);
  const Real most = toy.tuning.leg_rate_fraction * toy.legs[0].max_rate_cm_s * kFrame;
  note(text("hand-back with a raised pair on its stop: left with %.2f cm, the "
            "plane asks %.2f; first frame after it carries %.2f (the legs' "
            "rate allows %.2f a frame)",
            left[0], toy.legs[0].xy.x() * tan(deg_to_rad(adoption.plane_deg.x())), out.dz[0],
            most));
  check("the raised pair moves towards the plane", out.dz[0] < left[0] - 0.05);
  check("... no faster than a leg may",
        abs(out.dz[0] - left[0]) <= most + 1.0e-6 && abs(out.dz[1] - left[1]) <= most + 1.0e-6);
  for (int index = 2; index < 6; ++index) {
    check(text("leg %d, which stands, is not moved by it", index),
          abs(out.dz[index] - left[index]) <= 0.02);
  }
  out = toy.run(4.0);
  check("in the end the raised pair carries the plane's offset", out.dz[0] < -3.0);
  check("... the base level throughout", inclination(toy.attitude()) <= 0.25);

  // The ground the law goes on from is read off the legs as the hand-back left them: who carries,
  // and how far each is behind its offset, by the offsets LEFT. (By the offsets from before the
  // take-over, none, every leg the plane has retracted would read as still on its way down and be
  // left out of the plane.)
  {
    Toy six(12.0);
    six.ground_deg = Vec2(4.0, -2.0);
    six.run(8.0);
    six.in.yield = true;
    six.in.mode = Mode::TAKEN;
    six.step(0.0);
    six.run(0.5);
    LegValues stance;
    stance.assign(count(six.legs), -30.0);
    Adoption plan;
    if (!check(
            "six standing legs: a plan",
            plan_adoption(six.legs, stance, std::span<const ClearancePoint>(), six.tuning, plan))) {
      return;
    }
    // One standing leg left half a centimetre less than the plane (the pose is the same).
    plan.base_z[1] += 0.5;
    plan.dz[1] -= 0.5;
    for (int index = 0; index < count(six.legs); ++index) {
      six.legs[index].base_z = plan.base_z[index];
      six.offset[index] = plan.dz[index];
    }
    std::vector<LegReach> as_left = six.legs;
    support_mask(as_left, std::span<const bool>(), six.tuning);
    discount_late_legs(as_left, plan.dz, six.tuning);
    const Vec2 expected = six.attitude() + measured_correction(as_left);
    six.in.resume = true;
    six.in.resume_has_plane = true;
    six.in.resume_plane_deg = plan.plane_deg;
    six.in.resume_dz = plan.dz;
    six.in.mode = Mode::ALLOWED;
    const Outputs adopted = six.step(0.0);
    expect_action("six standing legs: the hand-back", adopted, Action::ADOPT);
    note(text("hand-back with one standing leg left 0.5 cm short: ground read "
              "as (%.4f, %.4f); off the legs as left (%.4f, %.4f)",
              adopted.ground_deg.x(), adopted.ground_deg.y(), expected.x(), expected.y()));
    check("six standing legs: the ground is read off the legs as the hand-back "
          "left them",
          length(adopted.ground_deg - expected) <= 1.0e-9);
  }
}

// Catches: a base left resting on the edge of the loop's deadband. Legs that
// give less than the law believes leave an error the integral trims only
// until it is back inside the deadband, where nothing acts: the rest is then
// declared 0.15 deg off, and stays. Standing still, the integral trims on to a
// narrower band before the rest; on the move it must not (the deadband is
// there to keep the legs from hunting over ground that moves under them).
TEST_CASE("Level.Law.RestIsOnLevelNotOnTheDeadbandEdge") {

  for (const Vec2 &ground_deg : {Vec2(6.0, 0.0), Vec2(-4.0, 3.0)}) {
    {
      // Parked, the legs giving 15 % less than the law believes.
      Toy toy(12.0);
      toy.joint_share = 0.85;
      toy.ground_deg = ground_deg;
      const Outputs out = toy.run(10.0);
      const Vec2 off = toy.attitude();
      note(text("parked on (%.0f, %.0f) deg, legs giving 0.85: rests (%.3f, "
                "%.3f) deg off level; integral (%.2f, %.2f)",
                ground_deg.x(), ground_deg.y(), off.x(), off.y(), toy.state.loop.get_integral().x(),
                toy.state.loop.get_integral().y()));
      expect_status("parked: at rest", out, Status::SETTLED);
      check("(the integral had work to do)", length(toy.state.loop.get_integral()) > 0.5);
      // (The trim has the settle time to work in, and the rest is declared
      // at its end whether or not the error is at the trim's band yet:
      // here it has come two thirds of the way from the deadband's edge.
      // A rest that waited for the band itself would never come on a base
      // whose attitude is not perfectly still.)
      check(text("parked: the rest is well inside the deadband, per axis "
                 "nearer the rest trim's band than the edge (%.3f, %.3f)",
                 off.x(), off.y()),
            abs(off.x()) <= kRestTrimDeadbandDeg + 0.045 &&
                abs(off.y()) <= kRestTrimDeadbandDeg + 0.045);
      int writes = 0;
      for (int index = 0; index < 32; ++index) {
        writes += toy.step(kFrame).write ? 1 : 0;
      }
      check_equal("parked: at rest nothing is written", writes, 0);
    }
    {
      // The same, driving: the loop's own deadband, no narrower.
      Toy toy(12.0);
      toy.joint_share = 0.85;
      toy.ground_deg = ground_deg;
      toy.in.speed_cm_s = 30.0;
      toy.in.stick = true;
      toy.run(10.0);
      const Vec2 off = toy.attitude();
      note(text("driving on (%.0f, %.0f) deg, legs giving 0.85: (%.3f, %.3f) "
                "deg off level",
                ground_deg.x(), ground_deg.y(), off.x(), off.y()));
      check("driving: inside the loop's deadband",
            abs(off.x()) <= toy.tuning.deadband_deg + 0.02 &&
                abs(off.y()) <= toy.tuning.deadband_deg + 0.02);
      check("driving: and not trimmed further (the deadband's edge on the axis "
            "with the slope)",
            abs(off.x()) >= toy.tuning.deadband_deg - 0.03);
    }
  }
}

// Catches: the most correction per axis counted from the chassis' own frame on a robot whose stance
// leans. A stance that stands 2 deg nose up on the flat spends 2 deg of its pitch correction before
// any ground has turned: with a limit of 3 deg, ground rising 2.5 deg asked for 4.5 and was refused
// 1.5 of it ("at reach", the base left tilted), though the limit was meant for how much GROUND is
// taken out. Counted from the stance the limit is the tuning's plus the lean: that ground is
// levelled, and ground rising past the limit itself is still held at it.
TEST_CASE("Level.Law.AxisLimitCountedFromAStanceThatLeans") {
  using namespace rammp::level;
  const Real lean_deg = 2.0;
  const Real frame = 1.0 / 16.0;
  for (const Real rise_deg : {2.5, 4.0}) {
    // Four legs at (+-40, +-25); the front pair let down and the rear drawn up so that the stance
    // stands lean_deg nose up on the flat, every wheel on the ground it rests on.
    std::vector<LegReach> legs;
    for (const Real x : {40.0, -40.0}) {
      for (const Real y : {-25.0, 25.0}) {
        LegReach &leg = legs.emplace_back();
        leg.xy = Vec2(x, y);
        leg.radius_cm = 9.0;
        leg.base_z = -30.0 - x * tan(deg_to_rad(lean_deg));
        leg.measured_z = leg.base_z;
        leg.min_z = leg.base_z - 12.0;
        leg.max_z = leg.base_z + 12.0;
        leg.stance_ground_z = leg.base_z - leg.radius_cm;
      }
    }
    Tuning tuning;
    tuning.max_correction_deg = Vec2(3.0, 3.0);
    LawState state;
    Outputs out;
    // The base reads the stance's lean and the ground's rise, less the plane its legs have made.
    for (int index = 0; index < 480; ++index) {
      Inputs in;
      in.legs = legs;
      in.enable = true;
      const Vec2 made = measured_correction(legs);
      in.attitude_deg = Vec2(lean_deg + rise_deg, 0.0) - made;
      in.attitude_valid = true;
      out = Law::step(in, frame, tuning, state);
      for (int leg = 0; leg < count(legs) && leg < count(out.dz); ++leg) {
        legs[leg].measured_z = legs[leg].base_z + out.dz[leg];
      }
    }
    const Real off_deg = lean_deg + rise_deg - measured_correction(legs).x();
    note(text("a stance leaning %.0f deg on ground rising %.1f deg, a limit of "
              "3 deg | the base %.2f deg off, %.2f deg corrected, status %d",
              lean_deg, rise_deg, off_deg, out.applied_deg.x(), static_cast<int>(out.status)));
    if (rise_deg <= 3.0) {
      check(text("ground rising %.1f deg, inside the limit: levelled (%.2f deg "
                 "off)",
                 rise_deg, off_deg),
            abs(off_deg) <= 0.3);
      check("... and not at reach",
            out.status != Status::AT_REACH && out.status != Status::PAST_REACH);
      check(text("... with more correction than the limit read from the "
                 "chassis' frame (%.2f deg)",
                 out.applied_deg.x()),
            out.applied_deg.x() >= 4.2);
    } else {
      check(text("ground rising %.1f deg, past the limit: 3 deg of it taken "
                 "out and the rest left (%.2f deg off)",
                 rise_deg, off_deg),
            abs(off_deg - (rise_deg - 3.0)) <= 0.3);
      check("... said as being at reach, on the axis' limit",
            out.status == Status::AT_REACH && out.reach_limit == ReachLimit::AXIS_LIMIT);
    }
  }
}

// Catches: what the joints sag by taken for clearance gained: the chassis hangs lower by it, and
// the underside would be let down that much too far.
TEST_CASE("Level.Law.SagIsTakenOffTheUndersidesRoom") {
  Real applied[3] = {};
  for (int trial = 0; trial < 3; ++trial) {
    Toy toy(12.0);
    toy.ground_deg = Vec2(4.0, 0.0);
    // 1.5 cm of room under the nose: the plane takes 2.1 there.
    ClearancePoint &point = toy.points.emplace_back();
    point.xy = Vec2(30.0, 0.0);
    point.underside_z = -20.0;
    point.min_cm = 17.5;
    const Real sag_cm = Real(0.5) * Real(trial);
    toy.spoil = [sag_cm](std::vector<LegReach> &legs, std::vector<ClearancePoint> &) {
      for (LegReach &leg : legs) {
        leg.measured_z += sag_cm;
      }
    };
    const Outputs out = toy.run(8.0);
    applied[trial] = out.applied_deg.x();
    check(text("%.1f cm of sag: the underside is what limits it", sag_cm),
          out.reach_limit == ReachLimit::UNDERSIDE);
  }
  check(text("no sag: up to the room there is (%.2f deg)", applied[0]),
        applied[0] > 2.5 && applied[0] < 3.2);
  for (int trial = 1; trial < 3; ++trial) {
    check(text("half a centimetre more of sag, a degree less (%.2f deg, from %.2f)", applied[trial],
               applied[trial - 1]),
          abs(applied[trial - 1] - applied[trial] - rad_to_deg(Real(0.5 / 30.0))) <= 0.1);
  }
}

// Catches: the speed scale kept through a take-over: whoever takes the legs sets its own pace, and
// a hand-back a moment later would ask a drive at full speed for a part of it in one go.
TEST_CASE("Level.Law.ATakeOverLetsTheDriveGo") {
  Toy toy(12.0);
  toy.in.speed_cm_s = 80.0;
  toy.in.stick = true;
  toy.run(2.0);
  toy.ground_deg = Vec2(9.0, 0.0);
  Real least = 1.0;
  Outputs out;
  for (int frame = 0; frame < 60 && least > 0.7; ++frame) {
    out = toy.step(kFrame);
    least = out.speed_scale;
  }
  check(text("(the drive is asked to slow down: %.2f)", least), least <= 0.7);
  toy.in.yield = true;
  out = toy.step(kFrame);
  expect_action("the yield", out, Action::FOLD);
  check_equal("the yield: the drive has all of its speed at once", out.speed_scale, Real(1));
  check_equal("... and so it stays", toy.run(0.5).speed_scale, Real(1));
}

// Catches: an attitude that stays away said to be lost later than the tuning has it, or at once.
TEST_CASE("Level.Law.AnAttitudeThatStaysAwayIsSaidInTime") {
  for (const Real after : {0.2, 0.5, 1.5}) {
    Toy toy(12.0);
    toy.tuning.measurement_loss_seconds = after;
    toy.ground_deg = Vec2(3.0, 0.0);
    toy.run(3.0);
    toy.readable = false;
    int frames = 0;
    while (frames < 1000 && toy.step(kFrame).status != Status::ATTITUDE_LOST) {
      ++frames;
    }
    check(text("asked to be said after %.1f s: said after %.2f", after, frames * kFrame),
          abs(frames * kFrame - after) <= 2.0 * kFrame);
  }
  // To be said at once: when it is gone, not while it is there.
  Toy toy(12.0);
  toy.tuning.measurement_loss_seconds = 0.0;
  toy.ground_deg = Vec2(3.0, 0.0);
  bool lost = false;
  for (int frame = 0; frame < 300; ++frame) {
    lost = lost || toy.step(kFrame).status == Status::ATTITUDE_LOST;
  }
  check_not("with no time to wait: lost while it is read", lost);
  check(text("... levelled on it (%+.2f deg left)", toy.attitude().x()),
        abs(toy.attitude().x()) < 0.5);
  toy.readable = false;
  toy.step(kFrame);
  check("... and lost as soon as it is not", toy.step(kFrame).status == Status::ATTITUDE_LOST);
}

// Catches: an attitude nobody has given taken for level: a robot whose sensor was never connected
// would be told that it stands level, whatever it stands on.
TEST_CASE("Level.Law.AnAttitudeNeverGivenIsNotLevel") {
  const Toy toy(12.0);
  Inputs in;
  in.legs = toy.legs;
  in.enable = true;
  LawState state;
  for (int frame = 0; frame < 300; ++frame) {
    const Outputs out = Law::step(in, kFrame, toy.tuning, state);
    if (!check("it waits, and moves no leg",
               out.status == Status::WAITING && max_size(out.dz) == 0.0)) {
      return;
    }
  }
}

// Catches: a number that is none, from any sensor, that comes out again as a leg's height, the
// seat's or the drive's, or that stays in a filter: once it is gone the robot must level as before.
// (What Unreal is compiled with, fast math, takes it that there are no such numbers: the law may
// not lean on how they compare.)
TEST_CASE("Level.Law.ABadNumberFromAnywhereNeverComesOut") {
  using Spoil = void (*)(Inputs &, Real);
  struct Field {
    const char *name;
    Spoil spoil;
  };
  static Real bad_values[6] = {};
  const Field fields[] = {
      {"pitch", [](Inputs &in, Real bad) { in.attitude_deg[0] = bad; }},
      {"roll", [](Inputs &in, Real bad) { in.attitude_deg[1] = bad; }},
      {"speed", [](Inputs &in, Real bad) { in.speed_cm_s = bad; }},
      {"asked speed", [](Inputs &in, Real bad) { in.asked_speed_cm_s = bad; }},
      {"yaw rate", [](Inputs &in, Real bad) { in.yaw_rate_deg_per_sec = bad; }},
      {"forward speed", [](Inputs &in, Real bad) { in.forward_cm_s = bad; }},
      {"the seat's preference", [](Inputs &in, Real bad) { in.seat_preference_deg = bad; }},
      {"the seat's lowest", [](Inputs &in, Real bad) { in.seat_trim_low_deg = bad; }},
      {"the seat's highest", [](Inputs &in, Real bad) { in.seat_trim_high_deg = bad; }},
      {"the trim on the seat", [](Inputs &in, Real bad) { in.seat_trim_on_deg = bad; }},
      {"the weight's place",
       [](Inputs &in, Real bad) {
         in.stance_centre = true;
         in.stance_centre_xy = Vec2(bad, 0.0);
       }},
      {"a pair's half track",
       [](Inputs &in, Real bad) {
         std::fill(std::begin(bad_values), std::end(bad_values), bad);
         in.stance_centre = true;
         in.stance_pair_half_track_cm = bad_values;
       }},
  };
  const Real nan = nan_reading<Real>();
  const Real infinite = infinite_reading<Real>();
  for (const Field &field : fields) {
    for (const Real bad : {nan, infinite, -infinite}) {
      for (const int steps : {1, 40}) {
        const std::string which = text("%s %f for %d steps", field.name, bad, steps);
        Toy toy(12.0);
        toy.ground_deg = Vec2(4.0, 3.0);
        const auto give = [](Inputs &in) {
          in.speed_cm_s = 40.0;
          in.asked_speed_cm_s = 40.0;
          in.stick = true;
          in.forward_cm_s = 40.0;
          in.forward_known = true;
          in.seat = true;
          in.seat_preference_deg = 0.5;
          in.seat_trim_low_deg = -5.0;
          in.seat_trim_high_deg = 5.0;
          in.stance_centre = false;
          in.stance_centre_xy = Vec2{};
          in.stance_pair_half_track_cm = {};
        };
        give(toy.in);
        toy.run(4.0);
        bool finite = true;
        Real most_step = 0.0;
        LegValues before = toy.offset;
        for (int index = 0; index < 240 && finite; ++index) {
          give(toy.in);
          if (index < steps) {
            toy.spoil_inputs = [&field, bad](Inputs &in) { field.spoil(in, bad); };
          } else {
            toy.spoil_inputs = {};
          }
          const Outputs out = toy.step(kFrame);
          finite = is_finite(max_size(out.dz)) && is_finite(out.speed_scale) &&
                   is_finite(out.seat_trim_deg) && is_finite(out.applied_deg) &&
                   is_finite(out.wanted_deg) && is_finite(out.ground_deg) &&
                   is_finite(out.ride_cm) && out.speed_scale >= 0.0 && out.speed_scale <= 1.0;
          for (const Real dz : out.dz) {
            finite = finite && is_finite(dz);
          }
          most_step = max(most_step, max_difference(out.dz, before));
          before = out.dz;
        }
        check(which + ": every number that comes out is one", finite);
        check(which + text(": no leg jumps (%.3f cm in a step)", most_step), most_step <= 0.25);
        check(which + text(": level again after (%.2f deg)", inclination(toy.attitude())),
              inclination(toy.attitude()) <= 0.6);
      }
    }
  }
}
