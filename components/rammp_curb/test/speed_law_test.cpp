// Tests for the curb controller's speed law.
//
// The ramp, the deadline cap, the leg-move time model behind it, the stall watch, braking a lagging
// chassis to rest at a stop and watching it come to rest there, and the rates the wheels are driven
// with, each fed made-up numbers: what speeds the law asks for, and that only a hard braking cap
// ever asks for a standstill.

#include <limits>
#include <numbers>
#include <string>
#include <vector>

#include "check.hpp"

#include "rammp_curb/speed_law.hpp"
#include "rammp_linkage/five_bar_spec.hpp"
#include "rammp_math/math.hpp"
#include "rammp_motion/follower.hpp"
#include "rammp_support/text.hpp"

using namespace rammp;
using namespace rammp::test;
using namespace rammp::curb;

namespace {
using rammp::curb::CarrierFit;
using rammp::curb::DeadlineChain;
using rammp::curb::StallWatch;

constexpr float kDriveSpeed = 35.0f;
// Named for this file, like kSpeedLawTolerance below: a unity build puts these anonymous namespaces
// in one translation unit, where a bare Accel/Decel/Tau shadows a parameter of that name in another
// file and -Wshadow fails the build.
constexpr float kSpeedLawAccel = 60.0f;
constexpr float kSpeedLawDecel = 60.0f;
constexpr float kSpeedLawTau = 0.1f;
constexpr float kSpeedLawTolerance = 1.0f;

/** Seconds for a ramp to take Speed from From to To on ticks of Dt. */
float ramp_seconds(float from, float to, float acceleration, float deceleration, float dt) {
  float speed = from;
  float t = 0.0f;
  for (int i = 0; i < 100000 && !nearly_equal(speed, to, 1e-4f); ++i) {
    speed = rammp::curb::ramp_speed(speed, to, acceleration, deceleration, dt);
    t += dt;
  }
  return t;
}
} // namespace

TEST_CASE("Curb.SpeedLaw.Ramp") {
  // The ramp alone, on explicit limits; DriveSpeedFromTuning checks the
  // controller's per-tick law takes them from its tuning.
  const float dt = 0.001f;
  const float up = ramp_seconds(0.0f, kDriveSpeed, kSpeedLawAccel, kSpeedLawDecel, dt);
  const float down = ramp_seconds(kDriveSpeed, 0.0f, kSpeedLawAccel, kSpeedLawDecel, dt);
  check_equal("0 to 35 cm/s at 60 cm/s^2 takes 35/60 s", up, kDriveSpeed / kSpeedLawAccel, 0.002f);
  check_equal("35 to 0 cm/s takes as long at a deceleration of 60: no 2x ramp-down", down, up,
              0.002f);
  check_equal("the deceleration is its own limit, not the acceleration's",
              ramp_seconds(kDriveSpeed, 0.0f, kSpeedLawAccel, 2.0f * kSpeedLawDecel, dt),
              0.5f * kDriveSpeed / kSpeedLawDecel, 0.002f);
  check_equal("one tick slows by Deceleration * dt",
              rammp::curb::ramp_speed(30.0f, 0.0f, kSpeedLawAccel, kSpeedLawDecel, 0.1f), 24.0f,
              1e-4f);
  check_equal("one tick speeds up by Acceleration * dt",
              rammp::curb::ramp_speed(10.0f, 35.0f, kSpeedLawAccel, kSpeedLawDecel, 0.1f), 16.0f,
              1e-4f);
  check_equal("a ramp stops at its target",
              rammp::curb::ramp_speed(10.0f, 12.0f, kSpeedLawAccel, kSpeedLawDecel, 0.1f), 12.0f,
              1e-4f);
  check_equal("a ramp never goes below 0",
              rammp::curb::ramp_speed(2.0f, -5.0f, kSpeedLawAccel, kSpeedLawDecel, 0.1f), 0.0f);
}

TEST_CASE("Curb.SpeedLaw.DriveSpeedFromTuning") {
  // The per-tick law a controller runs (which hands it its tuning), with an
  // acceleration and a deceleration that differ, so taking one for the other shows.
  Tuning tuning;
  tuning.drive_speed = 30.0f;
  tuning.acceleration = 60.0f;
  tuning.deceleration = 25.0f;
  const float no_deadline = std::numeric_limits<float>::max();
  const std::vector<float> no_stop;
  const float dt = 0.1f;
  check_equal("speeding up at Tuning.Acceleration",
              rammp::curb::next_drive_speed(tuning, 10.0f, 1.0f, no_deadline, no_stop, dt), 16.0f,
              1e-4f);
  check_equal("towards Tuning.DriveSpeed, not past it",
              rammp::curb::next_drive_speed(tuning, 29.0f, 1.0f, no_deadline, no_stop, dt), 30.0f,
              1e-4f);
  check_equal("slowing for a step's speed at Tuning.Deceleration, not Acceleration",
              rammp::curb::next_drive_speed(tuning, 30.0f, 0.5f, no_deadline, no_stop, dt), 27.5f,
              1e-4f);
  check_equal("slowing for the deadline at Tuning.Deceleration",
              rammp::curb::next_drive_speed(tuning, 30.0f, 1.0f, 12.0f, no_stop, dt), 27.5f, 1e-4f);
  check_equal("a planned stop is ramped down to, at Tuning.Deceleration",
              rammp::curb::next_drive_speed(tuning, 1.0f, 0.0f, no_deadline, no_stop, dt), 0.0f);
  {
    // A hard stop 3 cm ahead: its braking curve at Tuning.deceleration
    // (sqrt(2 * 25 * 3)), which cuts below the ramp at once.
    const std::vector<float> stops = {40.0f, 3.0f};
    check_equal("the nearest braking cap binds, shaped at Tuning.Deceleration",
                rammp::curb::next_drive_speed(tuning, 30.0f, 1.0f, no_deadline, stops, dt),
                sqrt(150.0f), 1e-4f);
    const std::vector<float> at_stop = {0.0f};
    check_equal("and only a braking cap reaches 0 at once",
                rammp::curb::next_drive_speed(tuning, 30.0f, 1.0f, no_deadline, at_stop, dt), 0.0f);
    const std::vector<float> past = {-2.0f};
    check_equal("as it does past its stop",
                rammp::curb::next_drive_speed(tuning, 30.0f, 1.0f, no_deadline, past, dt), 0.0f);
  }
  {
    // From 30 to a standstill at 25 cm/s^2: 1.2 s, not the 0.5 s at the
    // acceleration, nor the 0.25 s of the old 2x ramp-down.
    float speed = 30.0f;
    float t = 0.0f;
    for (int i = 0; i < 10000 && speed > 0.0f; ++i) {
      speed = rammp::curb::next_drive_speed(tuning, speed, 0.0f, no_deadline, no_stop, 0.001f);
      t += 0.001f;
    }
    check_equal("the ramp down takes DriveSpeed / Tuning.Deceleration", t, 30.0f / 25.0f, 0.002f);
  }
}

TEST_CASE("Curb.SpeedLaw.EntrySpeed") {
  using rammp::curb::EntryWheel;
  // Made-up wheels, 10 cm in radius: what a controller measures as it
  // starts a crossing.
  auto wheel = [](bool main, bool on_ground, float ground_cm_s, float roll_deg = 0.0f) {
    EntryWheel w;
    w.main = main;
    w.on_ground = on_ground;
    w.radius_cm = 10.0f;
    w.roll_forward = cos(deg_to_rad(roll_deg));
    // A wheel rolling at roll_deg off the heading turns at the chassis
    // speed's part along its rolling direction.
    w.joint_rate = ground_cm_s * w.roll_forward / w.radius_cm;
    return w;
  };
  {
    // Two main wheels planted, one a little faster (turning), a fallback wheel spinning fast and a
    // main wheel in the air: the planted main wheels' mean.
    const std::vector<EntryWheel> wheels = {wheel(true, true, 20.0f), wheel(true, true, 22.0f),
                                            wheel(false, true, 50.0f), wheel(true, false, 80.0f)};
    check_equal("the planted main wheels' mean ground speed",
                rammp::curb::entry_speed(wheels, true, 5.0f), 21.0f, 1e-4f);
  }
  {
    const std::vector<EntryWheel> wheels = {wheel(true, true, 21.0f, 30.0f),
                                            wheel(true, true, 21.0f, -30.0f)};
    check_equal("wheels rolling 30 deg off the heading: the chassis speed along it",
                rammp::curb::entry_speed(wheels, true, 5.0f), 21.0f, 1e-3f);
    const std::vector<EntryWheel> across = {wheel(true, true, 21.0f, 80.0f)};
    check_equal("a wheel rolling across the heading does not count",
                rammp::curb::entry_speed(across, true, 17.0f), 17.0f);
  }
  {
    const std::vector<EntryWheel> lifted = {wheel(true, false, 21.0f), wheel(false, true, 21.0f)};
    check_equal("no main wheel on the ground: the chassis' measured speed",
                rammp::curb::entry_speed(lifted, true, 17.0f), 17.0f);
    check_equal("and with no valid measurement, a standstill",
                rammp::curb::entry_speed(lifted, false, 17.0f), 0.0f);
    const std::vector<EntryWheel> backing = {wheel(true, true, -6.0f)};
    check_equal("never below 0", rammp::curb::entry_speed(backing, true, -6.0f), 0.0f);
  }
  {
    // A crossing begun at 21 cm/s carries on from there: towards the drive
    // speed it only rises, and never from a standstill.
    Tuning tuning;
    const std::vector<float> no_stop;
    const std::vector<EntryWheel> wheels = {wheel(true, true, 21.0f), wheel(true, true, 21.0f)};
    float speed = rammp::curb::entry_speed(wheels, true, 21.0f);
    float least = speed;
    for (int i = 0; i < 100; ++i) {
      speed = rammp::curb::next_drive_speed(tuning, speed, 1.0f, std::numeric_limits<float>::max(),
                                            no_stop, 0.016f);
      least = min(least, speed);
    }
    check_equal("rising from the entry speed, it never dips", least, 21.0f, 1e-4f);
    check_equal("and reaches the drive speed", speed, tuning.drive_speed);
  }
}

TEST_CASE("Curb.SpeedLaw.CarrierRate") {
  // A wheel whose link turns at -1.2 rad/s while the wheel turns at 3 rad/s
  // relative to it: 1.8 rad/s in the world, over a 20 ms tick.
  const float dt = 0.02f, link = -1.2f, joint = 3.0f;
  const double world = (link + joint) * dt;
  {
    // A backend that reports the joint, angle and rate, relative to the
    // link (MuJoCo's hinge): the link's turn.
    check_equal("joint angle reported: world less joint",
                rammp::curb::carrier_rate(world, 0.4f, 0.4f + joint * dt, joint, joint, dt), link,
                1e-3f);
    check_equal("across the angle's wrap",
                rammp::curb::carrier_rate(
                    world, static_cast<float>(std::numbers::pi - 0.01f),
                    static_cast<float>(-std::numbers::pi - 0.01f + joint * dt), joint, joint, dt),
                link, 1e-3f);
    check_equal("leaving its zero",
                rammp::curb::carrier_rate(world, 0.0f, joint * dt, joint, joint, dt), link, 1e-3f);
    // The angle is exact where the rates read at the ends of a tick are
    // not: here they read 2 and 5 rad/s while the joint turned 3 * dt.
    check_equal("the angle wins over the end rates",
                rammp::curb::carrier_rate(world, 0.4f, 0.4f + joint * dt, 2.0f, 5.0f, dt), link,
                1e-3f);
  }
  {
    // The same joint on a backend that reports its rate but no angle.
    check_equal("no angle: world less the joint's rate over the tick",
                rammp::curb::carrier_rate(world, 0.0f, 0.0f, 2.0f, 4.0f, dt), link, 1e-3f);
  }
  {
    // A backend whose wheel rate is the wheel's own spin in the world (Chaos, for a torque-driven
    // wheel on a bone): no angle, and the rate is 1.7 then 1.9 rad/s across the tick. Its speed
    // loop holds that spin, which already rolls the wheel over the ground at the commanded rate, so
    // nothing is to come off the command: near 0, not the whole spin.
    const float carrier = rammp::curb::carrier_rate(world, 0.0f, 0.0f, 1.7f, 1.9f, dt);
    check_equal("world-frame rate: the link's turn comes out near 0", carrier, 0.0f, 1e-3f);
    check("where taking the missing angle for 0 would call the wheel's whole spin the link's",
          abs(static_cast<float>(world / dt) - carrier) > 1.7f);
  }
  check_equal("a tick of no length measures nothing",
              rammp::curb::carrier_rate(world, 0.4f, 0.5f, 3.0f, 3.0f, 0.0f), 0.0f);
}

TEST_CASE("Curb.SpeedLaw.LegMoveSeconds") {
  // A command 9 cm from its goal at 18 cm/s arrives in 0.5 s, the leg a lag (1.8 cm) behind it,
  // which a first-order servo closes to 1 cm in tau * ln(1.8).
  check_equal("ramp, then the lag's tail",
              rammp::curb::leg_move_seconds(9.0f, 18.0f, 0.0f, kSpeedLawTau, kSpeedLawTolerance),
              0.5f + kSpeedLawTau * log(1.8f), 1e-5f);
  check_equal("the sign of the move does not matter",
              rammp::curb::leg_move_seconds(-9.0f, 18.0f, 0.0f, kSpeedLawTau, kSpeedLawTolerance),
              rammp::curb::leg_move_seconds(9.0f, 18.0f, 0.0f, kSpeedLawTau, kSpeedLawTolerance),
              1e-6f);
  check_equal("a leg lagging more than the model trails by its own error",
              rammp::curb::leg_move_seconds(9.0f, 18.0f, 4.0f, kSpeedLawTau, kSpeedLawTolerance),
              0.5f + kSpeedLawTau * log(4.0f), 1e-5f);
  check_equal("a command already there: only the leg's own error to close",
              rammp::curb::leg_move_seconds(0.0f, 18.0f, 3.0f, kSpeedLawTau, kSpeedLawTolerance),
              kSpeedLawTau * log(3.0f), 1e-5f);
  check_equal("a settled leg is done",
              rammp::curb::leg_move_seconds(0.0f, 18.0f, 0.6f, kSpeedLawTau, kSpeedLawTolerance),
              0.0f);
  check_equal("a slow ramp inside the tolerance has no tail",
              rammp::curb::leg_move_seconds(2.0f, 5.0f, 0.0f, kSpeedLawTau, kSpeedLawTolerance),
              0.4f, 1e-5f);

  // A lift from 0 towards 15 cm at 30 cm/s: the command gets there in 0.5 s, the leg a lag later;
  // with the command already past it, the leg closes on it exponentially.
  check_equal("reach behind a ramping command",
              rammp::curb::leg_reach_seconds(0.0f, 0.0f, 30.0f, 15.0f, kSpeedLawTau),
              0.5f + kSpeedLawTau, 1e-5f);
  check_equal("reach behind a command past the target",
              rammp::curb::leg_reach_seconds(10.0f, 20.0f, 30.0f, 15.0f, kSpeedLawTau),
              kSpeedLawTau * log(2.0f), 1e-5f);
  check_equal("already there",
              rammp::curb::leg_reach_seconds(16.0f, 20.0f, 30.0f, 15.0f, kSpeedLawTau), 0.0f);
}

TEST_CASE("Curb.SpeedLaw.DeadlineCap") {
  const float m = rammp::curb::kDeadlineMarginCm;
  const float s = rammp::curb::kDeadlineMarginSeconds;

  // The deadline speed: held for the work, it leaves just the braking distance to the hard stop --
  // v T + v^2 / 2a = room -- and with no work left it is the stop's own braking curve.
  {
    const float v = rammp::curb::deadline_speed(29.0f, 1.1f, kSpeedLawDecel);
    check_equal("v T + v^2 / 2a = room", v * 1.1f + v * v / (2.0f * kSpeedLawDecel), 29.0f, 1e-3f);
    check_equal("with no braking limit, room over time",
                rammp::curb::deadline_speed(29.0f, 1.1f, 0.0f), 29.0f / 1.1f, 1e-4f);
    check_equal(
        "with no time, the braking curve", rammp::curb::deadline_speed(29.0f, 0.0f, kSpeedLawDecel),
        rammp::curb::deadline_speed(29.0f, rammp::curb::kMinDeadlineSeconds, kSpeedLawDecel),
        1e-6f);
    check("at the least time, close to the braking curve",
          abs(rammp::curb::deadline_speed(29.0f, 0.0f, kSpeedLawDecel) -
              rammp::curb::braking_speed(29.0f, kSpeedLawDecel)) < 4.0f);
    check_equal("no room: stop", rammp::curb::deadline_speed(0.0f, 1.0f, kSpeedLawDecel), 0.0f);
  }

  // Time only: the deadline speed of the room over all the work.
  {
    DeadlineChain chain;
    chain.add_time(0.6f);
    chain.add_time(0.4f);
    check_equal("time-gated work: the room over its time", chain.speed(30.0f, kSpeedLawDecel),
                rammp::curb::deadline_speed(30.0f - m, 1.0f + s, kSpeedLawDecel), 1e-4f);
    check_equal("no work: the least time is divided by, not 0",
                DeadlineChain().speed(30.0f, kSpeedLawDecel),
                rammp::curb::deadline_speed(30.0f - m, max(s, rammp::curb::kMinDeadlineSeconds),
                                            kSpeedLawDecel),
                1e-3f);
  }

  // A gate: the work after it cannot start before the chassis gets there, so behind it only the
  // room beyond the gate is left -- a speed the law brakes down to from now, at Deceleration.
  {
    DeadlineChain chain;
    chain.add_time(0.2f);
    chain.add_gate(25.0f);
    chain.add_time(1.0f);
    const float after = rammp::curb::deadline_speed(30.0f - m - 25.0f, 1.0f + s, kSpeedLawDecel);
    const float braked = sqrt(after * after + 2.0f * kSpeedLawDecel * 25.0f);
    const float constant = rammp::curb::deadline_speed(30.0f - m, 1.2f + s, kSpeedLawDecel);
    check_equal("far from the gate the bound over all the work binds",
                chain.speed(30.0f, kSpeedLawDecel), min(braked, constant), 1e-3f);
    DeadlineChain at_gate;
    at_gate.add_gate(0.0f);
    at_gate.add_time(1.0f);
    check_equal("at the gate, what is left of the room over the work after it",
                at_gate.speed(5.0f + m, kSpeedLawDecel),
                rammp::curb::deadline_speed(5.0f, 1.0f + s, kSpeedLawDecel), 1e-4f);
    DeadlineChain near_side;
    near_side.add_gate(20.0f);
    near_side.add_time(1.0f);
    const float near_after =
        rammp::curb::deadline_speed(80.0f - m - 20.0f, 1.0f + s, kSpeedLawDecel);
    check_equal("ahead of a gate it may go faster, and brake to the gate's speed at Deceleration",
                near_side.speed(80.0f, kSpeedLawDecel),
                min(rammp::curb::deadline_speed(80.0f - m, 1.0f + s, kSpeedLawDecel),
                    sqrt(near_after * near_after + 2.0f * kSpeedLawDecel * 20.0f)),
                1e-3f);
  }

  // Driving at the cap: the robot reaches the point it must be clear by no
  // sooner than the work ends, and slows smoothly without stopping.
  {
    float room = 30.0f;
    float work = 1.0f;
    float speed = kDriveSpeed;
    float least = speed;
    float largest_drop = 0.0f;
    float last_cap = -1.0f;
    const float dt = 0.016f;
    while (work > 0.0f) {
      DeadlineChain chain;
      chain.add_time(work);
      const float cap = chain.speed(room, kSpeedLawDecel);
      if (last_cap >= 0.0f) {
        largest_drop = max(largest_drop, last_cap - cap);
      }
      last_cap = cap;
      speed =
          rammp::curb::ramp_speed(speed, min(kDriveSpeed, cap), kSpeedLawAccel, kSpeedLawDecel, dt);
      least = min(least, speed);
      room -= speed * dt;
      work -= dt;
    }
    check("the work ends before the chassis uses up its room", room > 0.0f);
    check("the deadline never stops the robot", least > 15.0f);
    check("the cap moves continuously (no jump between ticks)", largest_drop < 1.0f);
  }

  // Only a used-up room reaches zero.
  {
    DeadlineChain chain;
    chain.add_time(3.0f);
    check("a long wait with room left is slow, not a stop",
          chain.speed(4.0f, kSpeedLawDecel) > 0.0f);
    check_equal("no room left: stop", chain.speed(m, kSpeedLawDecel), 0.0f);
  }
}

TEST_CASE("Curb.SpeedLaw.OnlyBrakingCapReachesZero") {
  // A robot heads for a hard stop 30 cm ahead (a wheel short of the face) while 0.9 s of leg work
  // clears that wheel: at its drive speed it would get there first. The deadline slows it so the
  // work ends with the robot still able to brake short of the stop; the braking cap -- the only
  // term allowed to reach 0 -- never has to act, and the robot never stops.
  float stop = 30.0f;
  float work = 0.9f;
  float speed = kDriveSpeed;
  float least = speed;
  bool braking_bound = false;
  const float dt = 0.01f;
  while (work > 0.0f) {
    DeadlineChain chain;
    chain.add_time(work);
    const float deadline = chain.speed(stop, kSpeedLawDecel);
    const float ramped = rammp::curb::ramp_speed(speed, min(kDriveSpeed, deadline), kSpeedLawAccel,
                                                 kSpeedLawDecel, dt);
    const float braking = rammp::curb::braking_speed(stop, kSpeedLawDecel);
    braking_bound |= braking < ramped;
    speed = min(ramped, braking);
    least = min(least, speed);
    stop -= speed * dt;
    work -= dt;
  }
  check_not("the braking cap never had to act", braking_bound);
  check("the robot slowed for the work, but kept rolling", least > 20.0f && least < 30.0f);
  check("and could still brake short of the hard stop as the work ended",
        stop > speed * speed / (2.0f * kSpeedLawDecel));

  // The deadline is zero only where the hard stop's own braking curve is.
  check_equal("the braking cap is zero at its stop",
              rammp::curb::braking_speed(0.0f, kSpeedLawDecel), 0.0f);
  check_equal("and past it", rammp::curb::braking_speed(-3.0f, kSpeedLawDecel), 0.0f);
  check_equal("braking curve sqrt(2 a d)", rammp::curb::braking_speed(10.0f, kSpeedLawDecel),
              sqrt(1200.0f), 1e-4f);
  for (float room = rammp::curb::kDeadlineMarginCm + 0.5f; room < 100.0f; room += 7.3f) {
    for (float seconds = 0.0f; seconds < 5.0f; seconds += 0.7f) {
      DeadlineChain chain;
      chain.add_time(seconds);
      if (!check(text("room %.1f cm, %.1f s of work: slower, never stopped", room, seconds),
                 chain.speed(room, kSpeedLawDecel) > 0.0f)) {
        return;
      }
    }
  }
}

TEST_CASE("Curb.SpeedLaw.NoLagStepFactor") {
  // The old rule cut the speed to 0.4 of itself the moment any leg lagged 2 cm. Here a lagging leg
  // only lengthens the predicted work, and the cap falls with it continuously: no jump anywhere as
  // the lag grows.
  float last = -1.0f;
  float largest_ratio = 1.0f;
  for (float error = 0.0f; error <= 6.0f; error += 0.01f) {
    DeadlineChain chain;
    chain.add_time(
        rammp::curb::leg_move_seconds(10.0f, 30.0f, error, kSpeedLawTau, kSpeedLawTolerance));
    const float cap = chain.speed(25.0f, kSpeedLawDecel);
    if (last > 0.0f) {
      largest_ratio = max(largest_ratio, last / cap);
    }
    last = cap;
  }
  check("no step between neighbouring lags (under 2% per 0.1 mm)", largest_ratio < 1.02f);
  check("and a 6 cm lag still leaves the robot rolling", last > 0.0f);
}

TEST_CASE("Curb.SpeedLaw.Stall") {
  const float dt = 0.02f;
  auto run = [dt](StallWatch &watch, float seconds, float commanded, float measured,
                  bool valid = true) {
    bool stalled = false;
    for (int i = 0; i < round_to_int(seconds / dt); ++i) {
      stalled |= watch.tick(commanded, measured, valid, dt, 2.0f);
    }
    return stalled;
  };
  {
    StallWatch watch;
    check_not("1.9 s commanded 14 cm/s without moving is not yet a stall",
              run(watch, 1.9f, 14.0f, 0.5f));
    check("2 s is", run(watch, 0.12f, 14.0f, 0.5f));
  }
  {
    StallWatch watch;
    run(watch, 1.9f, 14.0f, 0.5f);
    run(watch, 0.1f, 14.0f, 3.0f);
    check_not("moving again starts the count over", run(watch, 1.9f, 14.0f, 0.5f));
  }
  {
    StallWatch watch;
    check_not("a speed of 5 cm/s or less commanded is never a stall", run(watch, 5.0f, 5.0f, 0.0f));
    check_not("nor is a robot moving at 1 cm/s", run(watch, 5.0f, 14.0f, 1.0f));
    check_not("nor rolling backwards with nothing commanded", run(watch, 5.0f, 0.0f, -3.0f));
    check("rolling back while commanded forwards is", run(watch, 2.1f, 14.0f, -3.0f));
  }
  {
    StallWatch watch;
    run(watch, 1.5f, 14.0f, 0.5f);
    check_not("a measurement not yet valid neither counts", run(watch, 3.0f, 14.0f, 0.5f, false));
    check_equal("nor clears the count", watch.get_seconds(), 1.5f, 1e-3f);
  }
  {
    StallWatch watch;
    bool stalled = false;
    for (int i = 0; i < 500; ++i) {
      stalled |= watch.tick(14.0f, 0.0f, true, dt, 0.0f);
    }
    check_not("StallSeconds 0 turns the check off", stalled);
  }
}

namespace {
/** Where a braked chassis came to rest, and how hard it and its command slowed on the way. */
struct StopRun {
  /** Past the stop (cm); negative short of it. */
  double overrun_cm = 0.0;
  double final_speed = 0.0;
  /** The chassis' largest deceleration (cm/s^2). */
  double max_decel = 0.0;
  /** The command's largest fall (cm/s^2) while it was above 2 cm/s. */
  float max_command_fall = 0.0f;
};

/**
 * A chassis following its drive command as a first-order lag of plant_lag (s), at 30 cm/s with a
 * stop 50 cm ahead, driven by the per-tick law on ticks of Dt: braked on the stop's lag-aware
 * distance for a lag of model_lag, or on the raw distance (lag_aware false).
 */
StopRun brake_to_stop(float model_lag, float plant_lag, float dt, bool lag_aware) {
  Tuning tuning;
  tuning.drive_speed = 30.0f;
  tuning.acceleration = kSpeedLawAccel;
  tuning.deceleration = kSpeedLawDecel;
  const float no_deadline = std::numeric_limits<float>::max();
  const float stop = 50.0f;
  double x = 0.0;
  double v = tuning.drive_speed;
  float command = tuning.drive_speed;
  StopRun out;
  for (int i = 0; i < round_to_int(6.0f / dt); ++i) {
    const float distance = static_cast<float>(stop - x);
    const std::vector<float> braking = {
        lag_aware ? rammp::curb::lag_braking_distance(distance, static_cast<float>(v), model_lag)
                  : distance};
    const float next =
        rammp::curb::next_drive_speed(tuning, command, 1.0f, no_deadline, braking, dt);
    if (next > 2.0f) {
      out.max_command_fall = max(out.max_command_fall, (command - next) / dt);
    }
    command = next;
    // Over the tick, its command held: the first order's exact step.
    const double e = exp(-static_cast<double>(dt) / plant_lag);
    const double v_next = command + (v - command) * e;
    x += command * dt + (v - command) * plant_lag * (1.0 - e);
    out.max_decel = max(out.max_decel, (v - v_next) / dt);
    v = v_next;
  }
  out.overrun_cm = x - stop;
  out.final_speed = v;
  return out;
}
} // namespace

TEST_CASE("Curb.SpeedLaw.LagAwareStop") {
  check_equal("the lag's run-on comes off the distance",
              rammp::curb::lag_braking_distance(10.0f, 20.0f, 0.15f), 7.0f, 1e-5f);
  check_equal("a chassis rolling back adds no distance",
              rammp::curb::lag_braking_distance(10.0f, -5.0f, 0.15f), 10.0f);
  check_equal("no lag, no change", rammp::curb::lag_braking_distance(10.0f, 20.0f, 0.0f), 10.0f);

  const float lag = 0.12f;
  for (const float dt : {1.0f / 120.0f, 1.0f / 60.0f, 1.0f / 30.0f}) {
    const std::string at = text("ticks of %.1f ms", 1000.0f * dt);
    const StopRun run = brake_to_stop(lag, lag, dt, true);
    check(text("%s: the chassis comes to rest on the stop (%+.2f cm, %.3f cm/s)", at,
               run.overrun_cm, run.final_speed),
          abs(run.overrun_cm) <= 0.25 && run.final_speed < 0.05);
    check(text("%s: slowing at about Deceleration (chassis %.0f, command %.0f cm/s^2)", at,
               run.max_decel, run.max_command_fall),
          run.max_decel <= 1.35 * kSpeedLawDecel && run.max_command_fall <= 1.3f * kSpeedLawDecel);

    // The same stop braked on the raw distance: the reason for the lag term.
    const StopRun raw = brake_to_stop(lag, lag, dt, false);
    check(text("%s: on the raw distance the chassis overruns (%+.2f cm) and slows about twice as "
               "hard (%.0f)",
               at, raw.overrun_cm, raw.max_decel),
          raw.overrun_cm > 1.5 && raw.max_decel > 1.6 * kSpeedLawDecel);

    // A chassis lagging more than allowed for stops a little past, by the difference times its
    // speed as the command reaches 0; one lagging less stops short and creeps on to the stop.
    const StopRun slow = brake_to_stop(lag, 0.16f, dt, true);
    check(text("%s: a slower chassis rests just past the stop (%+.2f cm)", at, slow.overrun_cm),
          slow.overrun_cm >= 0.0 && slow.overrun_cm <= 1.0);
    const StopRun quick = brake_to_stop(lag, 0.08f, dt, true);
    check(text("%s: a quicker one rests on it (%+.2f cm)", at, quick.overrun_cm),
          abs(quick.overrun_cm) <= 0.25 && quick.final_speed < 0.05);
  }
}

TEST_CASE("Curb.SpeedLaw.RestWatch") {
  using rammp::curb::Rest;
  using rammp::curb::RestWatch;
  const float dt = 0.02f;
  const float stopped = 1.0f;
  const float limit = 2.0f;
  auto hold = [&](RestWatch &watch, float seconds, float measured, bool valid = true) {
    Rest last = Rest::MOVING;
    for (int i = 0; i < round_to_int(seconds / dt); ++i) {
      last = watch.tick(true, measured, valid, dt, stopped, limit);
    }
    return last;
  };
  {
    RestWatch watch;
    check("held with the command at 0 but the chassis still at 17 cm/s: not at rest",
          hold(watch, 0.04f, 17.0f) == Rest::MOVING);
    check("at rest once measured under 1 cm/s", hold(watch, 0.02f, 0.4f) == Rest::RESTED);
  }
  {
    RestWatch watch;
    check("a measurement not yet valid is not rest",
          hold(watch, 0.5f, 0.0f, false) == Rest::MOVING);
    check("rolling back at 0.5 cm/s counts as at rest", hold(watch, 0.02f, -0.5f) == Rest::RESTED);
  }
  {
    RestWatch watch;
    check("rolling back at 3 cm/s is not", hold(watch, 1.9f, -3.0f) == Rest::MOVING);
    check("held as long as allowed without coming to rest: timed out",
          hold(watch, 0.12f, 3.0f) == Rest::TIMED_OUT);
    check("released, the count starts over",
          watch.tick(false, 3.0f, true, dt, stopped, limit) == Rest::MOVING);
    check_equal("from 0", watch.get_seconds(), 0.0f);
    check("and held again, it waits again", hold(watch, 1.9f, 3.0f) == Rest::MOVING);
  }
  {
    RestWatch watch;
    check("no limit: it waits for rest however long", [&] {
      Rest last = Rest::MOVING;
      for (int i = 0; i < 1000; ++i) {
        last = watch.tick(true, 3.0f, true, dt, stopped, 0.0f);
      }
      return last == Rest::MOVING;
    }());
  }
}

TEST_CASE("Curb.SpeedLaw.CarrierFit") {
  // A made-up carrier that turns 0.06 rad per cm the leg walks and -0.02
  // per cm it rises: walks one way and the other, then a rise and a fall.
  CarrierFit fit;
  check_equal("before any motion it predicts nothing", fit.predict(20.0f, 18.0f), 0.0f);
  const float dt = 0.016f;
  auto feed = [&fit, dt](float seconds, float x_rate, float z_rate, float kx, float kz) {
    for (int i = 0; i < round_to_int(seconds / dt); ++i) {
      fit.add(x_rate, z_rate, kx * x_rate + kz * z_rate, dt);
    }
  };
  feed(0.4f, 20.0f, 0.0f, 0.06f, -0.02f);
  feed(0.4f, -20.0f, 0.0f, 0.06f, -0.02f);
  check_equal("walking alone teaches the fore/aft gain", static_cast<float>(fit.get_gains().x()),
              0.06f, 0.003f);
  check_equal("and leaves the vertical one at 0, never having seen it",
              static_cast<float>(fit.get_gains().y()), 0.0f, 1e-4f);
  feed(0.25f, 0.0f, 18.0f, 0.06f, -0.02f);
  feed(0.25f, 0.0f, -18.0f, 0.06f, -0.02f);
  check_equal("rising and falling teach the vertical gain", static_cast<float>(fit.get_gains().y()),
              -0.02f, 0.001f);
  check_equal("and keep the fore/aft one", static_cast<float>(fit.get_gains().x()), 0.06f, 0.003f);
  check_equal("the prediction is the fitted line", fit.predict(10.0f, 5.0f),
              0.06f * 10.0f - 0.02f * 5.0f, 0.04f);
  // The gain changes as the pose does: the fit follows within its memory.
  feed(1.0f, 20.0f, 0.0f, 0.03f, -0.02f);
  feed(1.0f, -20.0f, 0.0f, 0.03f, -0.02f);
  check_equal("a new gain is learnt within two memories", static_cast<float>(fit.get_gains().x()),
              0.03f, 0.003f);
}

TEST_CASE("Curb.SpeedLaw.WheelFeed") {
  // A 5-bar walks its wheel 8 cm at 20 cm/s and back, three times, its servo a first-order lag of
  // 0.1 s on the command, and the link the wheel hangs from turning -0.12 rad per cm walked. The
  // controller ticks every 37 ms and needs each rate over the tick to come. Measured alone, the
  // rates are a tick late, worst as a walk starts and ends; with the change the lag model predicts,
  // they are on time once the fit has seen a walk.
  const double tick = 0.037, kc = -0.12;
  double x = 0.0, cmd = 0.0, lag_x = 0.0, last_lag_x = 0.0;
  double last_true_x = 0.0;
  rammp::curb::WheelFeed feed;
  float worst_fed = 0.0f, worst_measured = 0.0f, worst_carrier_fed = 0.0f,
        worst_carrier_measured = 0.0f;
  float last_measured_x = 0.0f, last_measured_rate = 0.0f;
  double target = 8.0;
  int walks = 0;
  for (int k = 0; k < 400 && walks < 6; ++k) {
    // Measure the tick just gone: where the wheel is, how fast the link
    // turned over it, and what the model did over it.
    const double true_rate = (x - last_true_x) / tick;
    feed.measure(static_cast<float>(tick), Vec2d(x, 0.0), static_cast<float>(kc * true_rate),
                 Vec2d((lag_x - last_lag_x) / tick, 0.0));
    last_measured_rate = k > 0 ? static_cast<float>((x - last_measured_x) / tick) : 0.0f;
    last_measured_x = static_cast<float>(x);
    last_true_x = x;
    last_lag_x = lag_x;

    // Send this tick's command: walk at 20 cm/s, and turn round once the
    // wheel has arrived.
    if (nearly_equal(cmd, target, 1e-6) && abs(x - target) < 0.01) {
      target = target > 0.0 ? 0.0 : 8.0;
      ++walks;
    }
    cmd += clamp(target - cmd, -20.0 * tick, 20.0 * tick);
    const double next_lag = rammp::curb::lag_step(
        static_cast<float>(lag_x), static_cast<float>(cmd), static_cast<float>(tick), 0.1f);
    feed.predict(Vec2d((next_lag - lag_x) / tick, 0.0));
    lag_x = next_lag;

    // The servo over the tick to come, in fine steps.
    const double from = x;
    for (int s = 0; s < 37; ++s) {
      x += (cmd - x) * (1.0 - exp(-0.001 / 0.1));
    }
    const double rate = (x - from) / tick;
    if (walks >= 2) // once the fit has seen a walk both ways
    {
      worst_fed = max(worst_fed, abs(feed.get_leg_x_rate() - static_cast<float>(rate)));
      worst_measured = max(worst_measured, abs(last_measured_rate - static_cast<float>(rate)));
      worst_carrier_fed =
          max(worst_carrier_fed, abs(feed.get_carrier_rate() - static_cast<float>(kc * rate)));
      worst_carrier_measured =
          max(worst_carrier_measured, abs(static_cast<float>(kc * last_measured_rate - kc * rate)));
    }
  }
  check("the walks ran", walks >= 4);
  check(text("measured alone, the walk rate is up to %.1f cm/s off", worst_measured),
        worst_measured > 4.0f);
  check(text("fed forward, %.2f cm/s", worst_fed), worst_fed < 0.1f * worst_measured);
  check(text("and the carrier %.3f rad/s, against %.3f measured alone", worst_carrier_fed,
             worst_carrier_measured),
        worst_carrier_fed < 0.15f * worst_carrier_measured);
}

TEST_CASE("Curb.SpeedLaw.CarrierLink") {
  // A leg with two links its wheel could hang from, as a 5-bar's distal links: both turn as the leg
  // moves, by amounts per cm that change with where the leg is and differ between the two (here the
  // second's, per cm fore/aft, half again as much 6 cm aft). The wheel hangs from the second, and
  // turns the opposite way to it. The leg lifts, rests long enough for the fit to forget, then
  // walks aft from rest -- a centre wheel set down on the far side and walked under the chassis.
  const double tick = 0.0625, lag = 0.03;
  const auto link_a = [](double x, double z) {
    return 0.6 - 0.047 * x - 0.0010 * x * z + 0.030 * z;
  };
  const auto link_b = [](double x, double z) {
    return 2.4 - 0.047 * x + 0.0020 * x * x + 0.020 * z;
  };
  const double sense = -1.0;

  rammp::curb::WheelFeed feed;
  double x = 0.0, z = 0.0, cmd_x = 0.0, cmd_z = 0.0, lag_x = 0.0, lag_z = 0.0;
  double prev_x = 0.0, prev_z = 0.0;
  Vec2d model_rate = Vec2d{};
  float worst_link = 0.0f, worst_fit = 0.0f;
  int walk_ticks = 0;
  bool told_by_the_walk = false;
  for (int k = 0; k < 120; ++k) {
    const double t = k * tick;
    // Measured at the tick's end: where the leg is, how the carrier turned.
    const float carrier =
        k > 0 ? static_cast<float>(sense * (link_b(x, z) - link_b(prev_x, prev_z)) / tick) : 0.0f;
    feed.measure(static_cast<float>(tick), Vec2d(x, z), carrier, model_rate);
    feed.measure_links(static_cast<float>(tick), Vec2d(link_a(x, z), link_b(x, z)), true);
    prev_x = x;
    prev_z = z;

    // This tick's commands: up 8 cm over the first half second, a rest,
    // then aft at 30 cm/s from 4 s on.
    const bool walk = t >= 4.0 && cmd_x > -12.0;
    cmd_z = min(8.0, cmd_z + (t < 0.5 ? 16.0 * tick : 0.0));
    cmd_x -= walk ? 30.0 * tick : 0.0;
    const double next_x =
        rammp::curb::lag_step(static_cast<float>(lag_x), static_cast<float>(cmd_x),
                              static_cast<float>(tick), static_cast<float>(lag));
    const double next_z =
        rammp::curb::lag_step(static_cast<float>(lag_z), static_cast<float>(cmd_z),
                              static_cast<float>(tick), static_cast<float>(lag));
    model_rate = Vec2d((next_x - lag_x) / tick, (next_z - lag_z) / tick);
    feed.predict(model_rate);
    feed.predict_links(Vec2d((link_a(next_x, next_z) - link_a(lag_x, lag_z)) / tick,
                             (link_b(next_x, next_z) - link_b(lag_x, lag_z)) / tick),
                       true);
    lag_x = next_x;
    lag_z = next_z;
    if (t >= 4.0 - 1e-9 && !told_by_the_walk) {
      // Told from the lift alone, before the walk it is needed for.
      float told = 0.0f;
      const int link = feed.get_carrier_link(told);
      check_equal("the wheel's link, told from the lift: the second", link, 1);
      check_equal("and its sense: the opposite", told, -1.0f);
      told_by_the_walk = true;
    }

    // The servo over the tick to come, in fine steps.
    for (int s = 0; s < 50; ++s) {
      x += (cmd_x - x) * (1.0 - exp(-(tick / 50.0) / lag));
      z += (cmd_z - z) * (1.0 - exp(-(tick / 50.0) / lag));
    }
    const float True = static_cast<float>(sense * (link_b(x, z) - link_b(prev_x, prev_z)) / tick);
    if (walk && walk_ticks < 3) {
      // The walk's first ticks, from rest.
      ++walk_ticks;
      check("the link feed is on", feed.has_link_feed());
      worst_link = max(worst_link, abs(feed.get_link_carrier_rate() - True));
      worst_fit = max(worst_fit, abs(feed.get_carrier_rate() - True));
    }
  }
  check_equal("the walk's first ticks were seen", walk_ticks, 3);
  check(text("the fit, having forgotten, is up to %.2f rad/s off over a walk's first ticks",
             worst_fit),
        worst_fit > 0.5f);
  check(text("the link's own kinematics %.3f rad/s", worst_link), worst_link < 0.1f * worst_fit);

  // The leg's motion over the coming tick given outright (its motors' own profiles, run by the
  // controller): the leg's rate as given, the carrier's by the link that was told and its sense.
  check_not("no motion given yet", feed.has_motion_feed());
  feed.predict_motion(Vec2d(-12.0, 0.5), Vec2d(0.3, 0.7), true);
  check("the motion feed is on", feed.has_motion_feed());
  check_equal("the leg's fore/aft rate as given", feed.get_motion_leg_x_rate(), -12.0f);
  check_equal("the carrier's: the second link's turn, the opposite way",
              feed.get_motion_carrier_rate(), -0.7f, 2e-3f);
  feed.predict_motion(Vec2d{}, Vec2d{}, false);
  check_not("none given: off again", feed.has_motion_feed());
  // The motors' own profiles, run again on the commands they are sent (follow_motors): two motors
  // commanded along a line at 16 Hz, one at 1 rad/s and one the other way at half that. The copies
  // start where the motors are and at rest, run behind the commands, and settle to the commands'
  // rate; and nothing measured after the first tick is in what they give -- a second feed told the
  // motors are somewhere else, shaking, gives the same.
  {
    rammp::curb::WheelFeed told, shaken;
    const double step = 0.0625;
    const Vec2d start(0.4, -0.2), line_rate(1.0, -0.5), max_rate(3.77, 3.77), max_accel(40.0, 40.0);
    Vec2d now, next, now2, next2;
    check_not("no tick: nothing",
              told.follow_motors(0.0, 0.0, start, start, max_rate, max_accel, now, next));
    bool same = true, behind = true;
    double last_rate = 0.0;
    for (int k = 0; k < 40; ++k) {
      const double t = 10.0 + step * k;
      const Vec2d command = start + line_rate * (step * k);
      check("a tick: followed",
            told.follow_motors(t, step, command, start, max_rate, max_accel, now, next));
      const Vec2d elsewhere =
          k == 0 ? start : command + Vec2d(0.3 * sin(7.0 * k), -0.2 * cos(5.0 * k));
      shaken.follow_motors(t, step, command, elsewhere, max_rate, max_accel, now2, next2);
      same &= nearly_equal(now, now2, 1e-12) && nearly_equal(next, next2, 1e-12);
      if (k == 0) {
        check("the first tick: from where the motors are", nearly_equal(now, start, 1e-9));
      }
      // (Never ahead of the commands on a line they keep to.)
      behind &= next.x() <= command.x() + line_rate.x() * step + 1e-6 &&
                next.y() >= command.y() + line_rate.y() * step - 1e-6;
      last_rate = (next.x() - now.x()) / step;
    }
    check("what the motors are measured to do after the first tick changes nothing", same);
    check("the setpoints run behind the commands", behind);
    check_equal("settled: at the commands' rate", last_rate, 1.0, 0.02);
    check_equal("settled: the other motor at its own", (next.y() - now.y()) / step, -0.5, 0.02);
    check("settled: a command interval or so behind",
          start.x() + line_rate.x() * step * 39 - now.x() > 0.5 * step &&
              start.x() + line_rate.x() * step * 39 - now.x() < 2.5 * step);
    // A silence, a clock run back, or forget_motors: afresh from where the
    // motors are.
    const Vec2d moved(1.5, 0.9);
    told.follow_motors(10.0 + step * 40 + 2.0, step, moved, moved, max_rate, max_accel, now, next);
    check("after a silence: from where the motors are",
          nearly_equal(now, moved, 1e-9) && nearly_equal(next, moved, 1e-6));
    told.follow_motors(5.0, step, start, start, max_rate, max_accel, now, next);
    check("the clock run back: from where the motors are", nearly_equal(now, start, 1e-9));
    told.follow_motors(5.0 + step, step, start + line_rate * step, moved, max_rate, max_accel, now,
                       next);
    check_not("the next tick: not from the measurement", nearly_equal(now, moved, 1e-3));
    told.forget_motors();
    told.follow_motors(5.0 + 2.0 * step, step, moved, moved, max_rate, max_accel, now, next);
    check("forgotten: from where the motors are", nearly_equal(now, moved, 1e-9));
  }
  // Copies begun in the middle of a command stream, at a frame twice as long as the rest (a
  // crossing's first frames, the plan taken): given the stream's cadence as its long-lived reader
  // has it, they run with a motor's own follower, as old as the stream; left to find their own,
  // they take the long frame for the interval and run a good way behind it.
  {
    const double step = 0.0625, max_rate = 3.77, max_accel = 40.0;
    rammp::motion::Follower motor;
    rammp::motion::CommandInterval cadence;
    rammp::curb::WheelFeed seeded, unseeded;
    motor.reset(0.0);
    double t = 0.0, last = 0.0;
    Vec2d now_s = Vec2d{}, next_s = Vec2d{}, now_u = Vec2d{}, next_u = Vec2d{};
    const auto run_motor = [&](double to) {
      const int steps = max(1, ceil_to_int((to - last) / 0.002));
      for (int i = 0; i < steps; ++i) {
        motor.step(last + (to - last) * i / steps, (to - last) / steps, max_rate, max_accel);
      }
    };
    for (int k = 0; k < 60; ++k) {
      const double gap = k == 0 ? 0.0 : (k == 41 ? 2.0 * step : step);
      t += gap;
      if (k > 0) {
        run_motor(t);
        cadence.note(gap);
        cadence.advance(gap);
      }
      last = t;
      const Vec2d command(t, -0.5 * t), stands(motor.setpoint, -0.5 * motor.setpoint);
      motor.command(command.x(), t);
      if (k >= 40) {
        seeded.follow_motors(t, step, command, stands, Vec2d(max_rate, max_rate),
                             Vec2d(max_accel, max_accel), now_s, next_s, &cadence);
        unseeded.follow_motors(t, step, command, stands, Vec2d(max_rate, max_rate),
                               Vec2d(max_accel, max_accel), now_u, next_u);
      }
    }
    const double off_seeded = abs(now_s.x() - motor.setpoint),
                 off_unseeded = abs(now_u.x() - motor.setpoint);
    note(text("copies begun at a long frame, 19 ticks on: %.4f rad off the motor's follower with "
              "the stream's cadence, %.4f without",
              off_seeded, off_unseeded));
    check("with the stream's cadence: with the motor's own follower", off_seeded < 0.01);
    check("without: a good way off it", off_unseeded > 0.02 && off_unseeded > 3.0 * off_seeded);
    // The motors' followers set to run further behind, their copies along: with them still.
    cadence.delay_intervals = 1.6;
    motor.set_delay(1.6, 0.0);
    const double was = t - motor.setpoint;
    for (int k = 0; k < 60; ++k) {
      t += step;
      run_motor(t);
      cadence.note(step);
      cadence.advance(step);
      last = t;
      motor.command(t, t);
      seeded.follow_motors(t, step, Vec2d(t, -0.5 * t), Vec2d(0.0, 0.0), Vec2d(max_rate, max_rate),
                           Vec2d(max_accel, max_accel), now_s, next_s, &cadence);
    }
    check("the motor's follower further behind", t - motor.setpoint > was + 0.4 * step);
    check_equal("its copy as far", now_s.x(), motor.setpoint, 0.01);
  }

  // A 5-bar (made-up, its hips either side of the wheel), by the same kinematics
  // the controller gives the feed (five_bar_links_at). Its two distal links turn opposite ways as
  // the leg lifts and alike as it walks, so with the wheel mid-way a lift alone does not tell the
  // wheel's link from the other taken the other way round: the link is not told until the walk has
  // shown which, and never told wrong -- not at the stance a robot crosses from either (the wheel
  // ahead of mid-way), nor with the base pitching through the lift, its own turn given. The
  // carrier's turn is measured a little off (0.02 rad/s, as a wheel's angle and its body's rotation
  // read a tick apart are): without that the thousandth of a centimetre its hips
  // differ by would tell its links apart.
  {
    linkage::FiveBarSpec spec;
    spec.pivot_a = Vec2d(6.0, 21.0);
    spec.pivot_b = Vec2d(-6.0, 20.999);
    spec.proximal_length_a = spec.proximal_length_b = 15.0f;
    spec.distal_length_a = spec.distal_length_b = 22.0f;
    spec.zero_dir_a = -0.25f;
    spec.zero_dir_b = -2.9f;
    const int true_link = 1;
    const float true_sense = -1.0f;
    const double z0 = -6.0;
    for (const double stance_x : {0.0, 6.0}) {
      // (Pitching fast enough that, its turn left in the carrier's, the wrong
      // link is told or none is.)
      for (const double pitch_rate : {0.0, 0.2, -0.2}) {
        rammp::curb::WheelFeed real;
        Vec2d prev;
        if (!check("the 5-bar solves at its stance",
                   rammp::curb::five_bar_links_at(spec, Vec2d(stance_x, z0), prev))) {
          continue;
        }
        bool wrong = false, told_by_lift_alone = false, solved = true;
        int told = kNone;
        float told_sense = 1.0f;
        // A lift of 8 cm in a second, a rest of half a second, a walk of 6 cm
        // aft in half a second.
        for (int k = 1; k <= 32; ++k) {
          const bool lift = k <= 16, walk = k > 24;
          const double at_z = z0 + 8.0 * min(k, 16) / 16.0;
          const double at_x = stance_x - (walk ? 6.0 * (k - 24) / 8.0 : 0.0);
          Vec2d now;
          solved &= rammp::curb::five_bar_links_at(spec, Vec2d(at_x, at_z), now);
          const Vec2d rate(unwind_radians(now.x() - prev.x()) / tick,
                           unwind_radians(now.y() - prev.y()) / tick);
          const double chassis = lift ? pitch_rate : 0.0;
          const double off = 0.02 * sin(2.3 * k + 0.7 * stance_x + 14.0 * pitch_rate);
          real.measure(static_cast<float>(tick), Vec2d(at_x, at_z),
                       static_cast<float>(true_sense * rate.y() + chassis + off), Vec2d{});
          real.measure_links(static_cast<float>(tick), now, true, static_cast<float>(chassis));
          told = real.get_carrier_link(told_sense);
          wrong |= told != kNone && (told != true_link || told_sense != true_sense);
          told_by_lift_alone |= k <= 24 && told != kNone;
          prev = now;
        }
        const std::string what =
            text("a 5-bar, stance %+.0f cm, the base pitching %+.2f rad/s through the lift",
                 stance_x, pitch_rate);
        check(text("%s: every pose solved", what), solved);
        check_not(text("%s: never the wrong link or sense", what), wrong);
        check(text("%s: the wheel's link told once it has walked", what),
              told == true_link && told_sense == true_sense);
        // A tick too long to measure a turn across starts the rates again,
        // the link still told; a feed begun again has it to tell anew.
        real.forget_rates();
        check(text("%s: the link stays told over a long tick", what),
              real.get_carrier_link(told_sense) == true_link && told_sense == true_sense);
        check_not(text("%s: no link feed until rates are measured again", what),
                  real.has_link_feed());
        real.reset();
        check_equal(text("%s: begun again, not told", what), real.get_carrier_link(told_sense),
                    static_cast<int>(kNone));
        if (stance_x == 0.0) {
          check_not(text("%s: a lift alone does not tell the links apart", what),
                    told_by_lift_alone);
        } else {
          check(text("%s: off mid-way the lift alone tells the link", what), told_by_lift_alone);
        }
      }
    }
  }

  // No links given (a leg without them, a pose its kinematics do not solve):
  // the fit's, as before.
  rammp::curb::WheelFeed plain;
  plain.measure(static_cast<float>(tick), Vec2d(0.0, 0.0), 0.0f, Vec2d{});
  plain.measure(static_cast<float>(tick), Vec2d(1.0, 0.0), 0.5f, Vec2d(16.0, 0.0));
  plain.predict(Vec2d(16.0, 0.0));
  float sense0 = 0.0f;
  check_equal("no links: none told", plain.get_carrier_link(sense0), static_cast<int>(kNone));
  check_not("no links: no link feed", plain.has_link_feed());
  check_equal("no links: the link rate asked for is the fit's", plain.get_link_carrier_rate(),
              plain.get_carrier_rate());
}

TEST_CASE("Curb.SpeedLaw.CarrierTurn") {
  // The sense: a wheel rolling forward (+X) turns its top towards +X, which
  // in the quaternion algebra is a positive turn about Up x Forward.
  const Vec3d forward = Vec3d(1.0, 0.0, 0.0);
  const Vec3d axle = cross(Vec3d(0.0, 0.0, 1.0), forward);
  check("a positive turn about Up x Forward rolls the wheel forward",
        Quat::from_axis_angle(axle, 0.1).rotate(Vec3d(0.0, 0.0, 1.0)).x() > 0.0);

  // A wheel on a chassis yawed 30 deg, hanging from a link that turns at
  // -1.2 rad/s (a 5-bar walking its wheel forward) while its joint turns at
  // 3 rad/s: its world turn about the axle is the sum, so the world turn less
  // the joint's is the link's.
  for (const double roll_deg : {0.0, 150.0}) {
    const Quat yaw = Quat::from_axis_angle(Vec3d(0.0, 0.0, 1.0), deg_to_rad(30.0));
    const Vec3d f = yaw.rotate(forward);
    const Vec3d r = cross(Vec3d(0.0, 0.0, 1.0), f);
    const double theta = deg_to_rad(roll_deg);
    const Vec3d a = unit((r * cos(theta) - f * sin(theta)));
    const double dt = 0.02, link = -1.2, joint = 3.0;
    const Vec3d axle_in_body = yaw.conjugate().rotate(a);
    auto at = [&](double t) {
      return yaw * Quat::from_axis_angle(axle_in_body, link * t) *
             Quat::from_axis_angle(axle_in_body, 0.4 + joint * t);
    };
    const double turn = rammp::curb::turn_about(at(1.0), at(1.0 + dt), a);
    check_equal(text("roll direction %.0f deg: world turn = link + joint", roll_deg), turn,
                (link + joint) * dt, 1e-6);
    check_equal(text("roll direction %.0f deg: the link's rate", roll_deg), turn / dt - joint, link,
                1e-4);
    check_equal(
        "a turn about another axis does not count",
        rammp::curb::turn_about(Quat{}, Quat::from_axis_angle(Vec3d(0.0, 0.0, 1.0), 0.3), a), 0.0,
        1e-9);
  }
}

namespace {
/** What a made-up robot on a grade did under the speed trim. */
struct TrimRun {
  double min_speed = 1e9;
  double max_speed = -1e9;
  double speed_at_end = 0.0;
  double trim_at_end = 0.0;
  double most_trim = 0.0;
  /** The largest |speed - command| over the last 2 s. */
  double late_error = 0.0;
};

/**
 * A made-up robot whose wheels' speed loops carry load only with a speed error: its speed follows
 * the wheel command plus grade_cm_s (the speed error its weight along the slope needs, positive
 * downhill) as a first-order lag of 0.3 s (the controller takes 0.15: the trim must not need its
 * model to be right). The speed is measured through 0.15 s of lag (half a 0.3 s window); the
 * command as the chassis can follow it is speed_follow_step's. The command brakes from From to To
 * at 60 cm/s^2 and holds; the trim (when trim) is added to the wheels, kept under cap_cm_s (a hard
 * braking cap) as the controller keeps it. The robot starts at From (signed: a robot rolling back),
 * the command at no less than 0 (the controller's drive speed is never below 0), the follower at
 * the robot's speed.
 */
TrimRun run_trim(double grade_cm_s, double from, double to, double seconds, bool trim,
                 double plant_lag = 0.3, double cap_cm_s = std::numeric_limits<double>::max()) {
  TrimRun r;
  const double dt = 0.002;
  double speed = from, measured = from, follow_a = from, follow_b = from, command = max(0.0, from),
         trim_cm_s = 0.0;
  for (double t = 0.0; t < seconds; t += dt) {
    command = rammp::curb::ramp_speed(static_cast<float>(command), static_cast<float>(to),
                                      kSpeedLawAccel, kSpeedLawDecel, static_cast<float>(dt));
    const double followed = rammp::curb::speed_follow_step(follow_a, follow_b, command, dt);
    if (trim) {
      trim_cm_s = rammp::curb::speed_trim_step(trim_cm_s, command, followed, measured, true,
                                               /* on_grade= */ true, dt);
      trim_cm_s = rammp::curb::speed_trim_under_cap(trim_cm_s, measured, command, cap_cm_s);
    }
    speed += (command + trim_cm_s + grade_cm_s - speed) * dt / plant_lag;
    measured += (speed - measured) * dt / 0.15;
    if (t > 1.0) {
      r.min_speed = min(r.min_speed, speed);
    }
    r.max_speed = max(r.max_speed, speed);
    if (t > seconds - 2.0) {
      r.late_error = max(r.late_error, abs(speed - command));
    }
    r.most_trim = max(r.most_trim, abs(trim_cm_s));
  }
  r.speed_at_end = speed;
  r.trim_at_end = trim_cm_s;
  return r;
}
} // namespace

TEST_CASE("Curb.SpeedLaw.SpeedTrim") {
  // Down a grade whose weight needs 30 cm/s of speed error in the wheels' loops: asked to stop, the
  // robot without the trim rolls on at 30 cm/s; with it, it comes to rest and stays there, the trim
  // carrying the grade.
  const TrimRun bare = run_trim(30.0, 30.0, 0.0, 8.0, false);
  check_equal("without the trim the robot asked to stop rolls on at the grade's error",
              bare.speed_at_end, 30.0, 0.5);
  const TrimRun held = run_trim(30.0, 30.0, 0.0, 8.0, true);
  check(text("with it, at rest within 1 cm/s over the last 2 s (%.2f)", held.late_error),
        held.late_error <= 1.0);
  check_equal("the trim ends carrying the grade", held.trim_at_end, -30.0, 1.0);
  check(text("and it does not drive the robot back up the grade much on the way (least %.2f cm/s)",
             held.min_speed),
        held.min_speed >= -6.0);
  // Up the grade, asked to hold 20 cm/s: it holds it.
  const TrimRun climb = run_trim(-25.0, 20.0, 20.0, 8.0, true);
  check(text("up a grade at 20 cm/s within 1 cm/s over the last 2 s (%.2f)", climb.late_error),
        climb.late_error <= 1.0);
  // Rolling back up a grade at 50 cm/s when the crossing takes the wheels (the command 0, never
  // below), its weight along the grade needing 5 to 25 cm/s of speed error: the chassis comes to
  // rest without the trim winding up on its recovery and then driving it forward -- about 1 cm/s at
  // most forward with the chassis lagging as the follower takes it, and no more than 2 with a lag
  // two thirds longer than that.
  for (const double grade : {-5.0, -13.0, -25.0}) {
    const TrimRun back = run_trim(grade, -50.0, 0.0, 8.0, true, 0.3);
    check(text("from a roll back at 50 cm/s, grade error %.0f: at most %.2f cm/s forward", grade,
               back.max_speed),
          back.max_speed <= 1.0);
    check(text("and held at rest over the last 2 s (%.2f)", back.late_error),
          back.late_error <= 1.0);
    const TrimRun slower = run_trim(grade, -50.0, 0.0, 8.0, true, 0.5);
    check(text("a slower chassis (0.5 s), grade error %.0f: at most %.2f cm/s forward", grade,
               slower.max_speed),
          slower.max_speed <= 2.0);
  }
  // Under a hard braking cap of 0 (a wheel at its window), the trim never takes the chassis
  // forward: it holds the robot against the grade while it rolls back, and goes as soon as the
  // chassis runs forward.
  for (const double grade : {-5.0, -13.0, -25.0}) {
    const TrimRun capped = run_trim(grade, -50.0, 0.0, 8.0, true, 0.3, /*cap_cm_s=*/0.0);
    check(text("under a cap of 0, grade error %.0f: at most %.3f cm/s forward", grade,
               capped.max_speed),
          capped.max_speed <= 0.25);
  }
  check_equal("over the cap: the trim forward cut to the room under it",
              rammp::curb::speed_trim_under_cap(12.0, 16.0, 10.0, 15.0), 5.0, 1e-12);
  check_equal("over a cap of 0: none forward",
              rammp::curb::speed_trim_under_cap(12.0, 1.0, 0.0, 0.0), 0.0, 1e-12);
  check_equal("under the cap: left alone",
              rammp::curb::speed_trim_under_cap(12.0, 14.0, 10.0, 15.0), 12.0, 1e-12);
  check_equal("rolling back under a cap of 0: left alone",
              rammp::curb::speed_trim_under_cap(12.0, -3.0, 0.0, 0.0), 12.0, 1e-12);
  check_equal("backward trim left alone", rammp::curb::speed_trim_under_cap(-8.0, 20.0, 10.0, 10.0),
              -8.0, 1e-12);
  // One tick integrates no more than kSpeedTrimMaxErrorCmS of shortfall.
  check_equal("a large shortfall integrated at most SpeedTrimMaxErrorCmS a tick",
              rammp::curb::speed_trim_step(0.0, 0.0, 0.0, -50.0, true, true, 0.1),
              rammp::curb::kSpeedTrimGain * rammp::curb::kSpeedTrimMaxErrorCmS * 0.1, 1e-12);
  // On flat ground, speeding up to 20 cm/s: the trim only takes up the
  // difference between the chassis' lag and its model, and goes again.
  const TrimRun flat = run_trim(0.0, 0.0, 20.0, 6.0, true);
  check(text("on flat ground the trim stays small (most %.2f cm/s)", flat.most_trim),
        flat.most_trim <= 4.0);
  check(text("and goes again (%.3f cm/s at the end)", flat.trim_at_end),
        abs(flat.trim_at_end) <= 0.2);
  // Bounded; held while the speed is not measured.
  check_equal("bounded", rammp::curb::speed_trim_step(0.0, 1000.0, 1000.0, 0.0, true, true, 10.0),
              rammp::curb::kSpeedTrimMaxCmS, 1e-9);
  check_equal("bounded the other way",
              rammp::curb::speed_trim_step(0.0, -1000.0, -1000.0, 0.0, true, true, 10.0),
              -rammp::curb::kSpeedTrimMaxCmS, 1e-9);
  check_equal("held while the speed is not measured",
              rammp::curb::speed_trim_step(-7.0, 20.0, 20.0, 0.0, false, true, 0.1), -7.0, 1e-12);
  check_equal("held while the command ramps (the chassis' own lag)",
              rammp::curb::speed_trim_step(-7.0, 20.0, 25.0, 0.0, true, true, 0.1), -7.0, 1e-12);
  // Off a grade it never grows -- a shortfall there is a wheel held back,
  // which more drive would only fight -- and fades.
  check_equal("off a grade: no integral",
              rammp::curb::speed_trim_step(0.0, 20.0, 20.0, 5.0, true, false, 0.1), 0.0, 1e-12);
  check_equal("off a grade: it fades over SpeedTrimFadeSeconds",
              rammp::curb::speed_trim_step(-20.0, 20.0, 20.0, 20.0, true, false,
                                           rammp::curb::kSpeedTrimFadeSeconds),
              -20.0 / std::numbers::e, 1e-6);
  // A dip of the command on flat ground (35 to 13 cm/s and back to 17, as a lift's deadline asks):
  // the trim does not deepen the dip the chassis' lag makes on its own by more than 0.5 cm/s.
  {
    auto dip = [](bool trim) {
      const double dt = 0.002;
      double speed = 35.0, measured = 35.0, a = 35.0, b = 35.0, command = 35.0, trim_cm_s = 0.0,
             least = 1e9;
      for (double t = 0.0; t < 6.0; t += dt) {
        const double to = t < 2.0 ? 35.0 : (t < 3.5 ? 13.0 : 17.0);
        command = rammp::curb::ramp_speed(static_cast<float>(command), static_cast<float>(to),
                                          kSpeedLawAccel, kSpeedLawDecel, static_cast<float>(dt));
        const double followed = rammp::curb::speed_follow_step(a, b, command, dt);
        if (trim) {
          trim_cm_s = rammp::curb::speed_trim_step(trim_cm_s, command, followed, measured, true,
                                                   /* on_grade= */ true, dt);
        }
        speed += (command + trim_cm_s - speed) * dt / 0.3;
        measured += (speed - measured) * dt / 0.15;
        least = min(least, measured);
      }
      return least;
    };
    const double plain = dip(false), trimmed = dip(true);
    check(text("a dip: least measured %.2f cm/s with the trim, %.2f without", trimmed, plain),
          trimmed >= plain - 0.5);
  }
}

TEST_CASE("Curb.SpeedLaw.CrossTrack") {
  // The heading correction: back towards the line, 0.1 deg per cm, at most
  // 3 deg; none with no gain.
  check_equal("5 cm to +Y: turn 0.5 deg towards -Y", rammp::curb::cross_track_steer(5.0, 0.1, 3.0),
              deg_to_rad(-0.5), 1e-9);
  check_equal("8 cm to -Y: turn 0.8 deg towards +Y", rammp::curb::cross_track_steer(-8.0, 0.1, 3.0),
              deg_to_rad(0.8), 1e-9);
  check_equal("at most 3 deg", rammp::curb::cross_track_steer(100.0, 0.1, 3.0), deg_to_rad(-3.0),
              1e-9);
  check_equal("no gain, no turn", rammp::curb::cross_track_steer(100.0, 0.0, 3.0), 0.0, 1e-12);

  // The sideways speed: a chassis pushed sideways at 8 cm/s (a cross slope on omni wheels) from on
  // its line, its sideways speed following the command through 0.3 s of lag: it stays within a few
  // cm of the line and comes back onto it, the integral carrying the push.
  {
    const double dt = 0.002, push = 8.0;
    double y = 0.0, vy = 0.0, trim = 0.0, most = 0.0;
    for (double t = 0.0; t < 15.0; t += dt) {
      const double cmd = rammp::curb::lateral_speed(trim, y, true, dt);
      vy += (cmd + push - vy) * dt / 0.3;
      y += vy * dt;
      most = max(most, abs(y));
    }
    check(text("pushed sideways at 8 cm/s it strays at most 6 cm (%.2f)", most), most <= 6.0);
    check(text("and comes back onto its line (%.3f cm)", y), abs(y) <= 0.5);
    check_equal("the integral carries the push", trim, -push, 0.5);
  }
  // Without wheels to roll it sideways the integral holds; bounded.
  {
    double trim = 3.0;
    check_equal("no authority: only the offset's term",
                rammp::curb::lateral_speed(trim, 2.0, false, 0.1),
                3.0 - rammp::curb::kLateralGain * 2.0, 1e-9);
    check_equal("and the integral held", trim, 3.0, 1e-12);
    check_equal("bounded", rammp::curb::lateral_speed(trim, -1000.0, true, 0.1),
                rammp::curb::kLateralMaxCmS, 1e-9);
  }
}

TEST_CASE("Curb.SpeedLaw.AwaitingPlanCap") {
  // While a plan made on the move is pending the robot rolls on in its drive stance, braked short
  // of the line its level-in must be done by (here 30 cm short of the nearest window), allowing for
  // the chassis' lag behind its command: at the line, no speed; far from it, no cap below the speed
  // the robot has; and a robot rolling at 30 cm/s 80 cm short of the window, whose plan never
  // comes, comes to rest at the line -- not past it, so the level-in has the room it needs -- where
  // the window's own cap alone would have let it roll on to the window.
  const float level_in = 30.0f;
  const float deceleration = 40.0f;
  check_equal("at the line: no speed",
              rammp::curb::awaiting_plan_cap(level_in, level_in, 0.0f, deceleration), 0.0f, 1e-6f);
  check_equal("past the line: no speed",
              rammp::curb::awaiting_plan_cap(level_in - 5.0f, level_in, 0.0f, deceleration), 0.0f,
              1e-6f);
  check("far from it: no cap below 30 cm/s",
        rammp::curb::awaiting_plan_cap(200.0f, level_in, 30.0f, deceleration) > 30.0f);
  check("never above the window's own braking cap",
        rammp::curb::awaiting_plan_cap(60.0f, level_in, 20.0f, deceleration) <=
            rammp::curb::braking_speed(
                rammp::curb::lag_braking_distance(60.0f, 20.0f, rammp::curb::kDriveLagSeconds),
                deceleration));
  check("nor with no level-in to do",
        nearly_equal(rammp::curb::awaiting_plan_cap(60.0f, 0.0f, 20.0f, deceleration),
                     rammp::curb::braking_speed(rammp::curb::lag_braking_distance(
                                                    60.0f, 20.0f, rammp::curb::kDriveLagSeconds),
                                                deceleration),
                     1e-4f));
  // The robot: its command the cap whenever the cap is below the 30 cm/s it rolls at (a hard
  // braking cap: it acts directly, falling along its own braking curve), the chassis following the
  // command as a first-order lag of the controller's kDriveLagSeconds.
  for (const bool line : {true, false}) {
    const float dt = 0.01f;
    float command = 30.0f, speed = 30.0f, to_window = 80.0f, closest = to_window;
    for (int i = 0; i < 1000; ++i) {
      const float cap =
          rammp::curb::awaiting_plan_cap(to_window, line ? level_in : 0.0f, speed, deceleration);
      command = min(30.0f, cap);
      speed += (command - speed) * dt / rammp::curb::kDriveLagSeconds;
      to_window -= speed * dt;
      closest = min(closest, to_window);
    }
    if (line) {
      check(text("braked for the level-in: at rest %.2f cm short of the window (the line 30 cm "
                 "short, within 1.5 cm)",
                 closest),
            closest >= level_in - 1.5f && speed < 0.5f);
    } else {
      check(text("the window's cap alone: on to %.2f cm short of it, past where the level-in had "
                 "to be done",
                 closest),
            closest < level_in - 10.0f);
    }
  }
}

TEST_CASE("Curb.SpeedLaw.AwaitingLevelInRoom") {
  // A robot rolling at 60 cm/s down a slope, 90 cm short of the line its level-in must be done by,
  // its stance 7 deg off level (a 3 s level-in at 3 deg/s and 4 deg/s^2, the corners set down
  // first), its plan coming 0.8 s after the ask. Slowed from the ask on towards the speed that does
  // the level-in in the room left, it has that room in hand when the plan comes: the level-in can
  // then be made at more than the 8.75 cm/s floor. Braked only on the line's own curve
  // (awaiting_plan_cap), it reaches the plan's arrival with too little room to level in on the move
  // at that speed -- it would stop to.
  const float dec = 60.0f, floor = 8.75f, lag = 0.1f;
  const float level_in = rammp::curb::awaiting_level_in_seconds(
      7.0f, 3.0f, 4.0f, lag, rammp::curb::kLevelInCornersDownSeconds);
  check(text("the level-in's time from a 7 deg stance is the S-curve's 3.08 s and more (%.2f s)",
             level_in),
        level_in > 3.08f + lag + 0.3f &&
            level_in < 3.08f + lag + 0.3f + rammp::curb::kLevelInCornersDownSeconds + 0.01f);
  check_equal("level already: the lag, the spare and the corners only",
              rammp::curb::awaiting_level_in_seconds(0.0f, 3.0f, 4.0f, lag, 0.0f), lag + 0.3f,
              1e-4f);
  check_equal("never faster than it goes",
              rammp::curb::awaiting_level_in_step(10.0f, 200.0f, 1.0f, dec, 0.01f), 10.0f, 1e-6f);
  check_equal("slowed no faster than Deceleration",
              rammp::curb::awaiting_level_in_step(60.0f, 10.0f, 3.0f, dec, 0.01f), 59.4f, 1e-4f);
  for (const bool room : {true, false}) {
    const float dt = 0.01f;
    float command = 60.0f, speed = 60.0f, to_line = 90.0f;
    for (float t = 0.0f; t < 0.8f; t += dt) {
      if (room) {
        command = rammp::curb::awaiting_level_in_step(command, to_line, level_in, dec, dt);
      }
      command = min(command, rammp::curb::awaiting_plan_cap(to_line + 30.0f, 30.0f, speed, dec));
      speed += (command - speed) * dt / rammp::curb::kDriveLagSeconds;
      to_line -= speed * dt;
    }
    // What the level-in then has: to cover no more than the room left in its
    // time, it goes at most to_line / level_in, braked there from where it is.
    const float braking = max(0.0f, speed * speed - square(to_line / level_in)) / (2.0f * dec);
    const float steady = max(0.0f, to_line - braking) / level_in;
    if (room) {
      check(text("slowed from the ask: %.1f cm/s with %.1f cm left, a level-in at %.1f cm/s, over "
                 "the floor",
                 speed, to_line, steady),
            steady > floor);
    } else {
      check(text("the line's curve alone: %.1f cm/s with %.1f cm left, a level-in at %.1f cm/s, "
                 "under the floor",
                 speed, to_line, steady),
            steady < floor);
    }
  }
}

TEST_CASE("Curb.SpeedLaw.RestHold") {
  // A robot held still in a crossing on a slope: its wheels' speed loops let it creep downhill at 4
  // cm/s, fading over a second (they hold no load without an error), then its legs move the base
  // over the wheels (a level-in: the chassis carried back at 3 cm/s for 1.5 s). Driven at 0 it
  // creeps 3 cm away and then back past where it was; held with rest_hold_speed it stays within a
  // centimetre of where it was, and its speed (over a 0.3 s window) stays under a made-up 5 cm/s --
  // at a slow tick (62.5 ms) and a fast one (20 ms), without ringing.
  check_equal("held where it was: no speed", rammp::curb::rest_hold_speed(0.0), 0.0, 1e-12);
  check("past where it was: back",
        rammp::curb::rest_hold_speed(1.0) < 0.0 && rammp::curb::rest_hold_speed(-1.0) > 0.0);
  check_equal("bounded", rammp::curb::rest_hold_speed(100.0), -rammp::curb::kRestHoldMaxCmS, 1e-12);
  for (const double dt : {0.0625, 0.02}) {
    for (const bool hold : {true, false}) {
      double x = 0.0, v = 0.0, max_off = 0.0, max_window = 0.0;
      std::vector<double> xs;
      int reversals = 0;
      double last_v = 0.0;
      for (double t = 0.0; t < 4.0; t += dt) {
        const double command = hold ? rammp::curb::rest_hold_speed(x) : 0.0;
        // The wheels follow the command a lag behind; the creep fades as the speed loops wind up (1
        // s), the legs carry the chassis back over 0.5..2 s.
        v += (command - v) * (1.0 - exp(-dt / rammp::curb::kDriveLagSeconds));
        const double creep = 4.0 * exp(-t / 1.0);
        const double legs = (t > 2.0 && t < 3.5) ? -3.0 : 0.0;
        x += (v + creep + legs) * dt;
        max_off = max(max_off, abs(x));
        xs.push_back(x);
        const int back = round_to_int(0.3 / dt);
        if (count(xs) > back) {
          max_window = max(max_window, abs(x - xs[count(xs) - 1 - back]) / (back * dt));
        }
        reversals += (v > 0.05 && last_v < -0.05) || (v < -0.05 && last_v > 0.05) ? 1 : 0;
        last_v = abs(v) > 0.05 ? v : last_v;
      }
      if (hold) {
        check(
            text(
                "held at %.1f ms ticks: within %.2f cm (1 at most), %.2f cm/s over 0.3 s (under 5)",
                1000.0 * dt, max_off, max_window),
            max_off <= 1.0 && max_window < 5.0);
        check(text("held at %.1f ms ticks: no ringing (%d reversals)", 1000.0 * dt, reversals),
              reversals <= 3);
      } else {
        check(
            text("driven at 0 at %.1f ms ticks: %.2f cm away (more than 2)", 1000.0 * dt, max_off),
            max_off > 2.0);
      }
    }
  }
}
