// Tests for the curb controller's run statistics.
//
// The speed window and the stats tracker are fed made-up motion, one tick at a time, the way the
// controller feeds them: what counts as under way, as a stop, as the least speed, and what is kept
// once a crossing ends.

#include <optional>

#include "check.hpp"

#include "rammp_curb/run_stats.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/text.hpp"

using namespace rammp;
using namespace rammp::test;
using namespace rammp::curb;

namespace {
using rammp::curb::MotionWindow;
using rammp::curb::RunStatsTracker;
using rammp::curb::RunTick;

// Named for this file: a unity build puts these anonymous namespaces in one
// translation unit, where a bare TickSeconds shadows any parameter of that name.
constexpr float kCurbTickSeconds = 0.01f;
/** A made-up drive speed of 30 cm/s: the speed minima start at 7.5. */
constexpr float kCruiseFloor = 0.25f * 30.0f;

/** Feeds a tracker ticks of kCurbTickSeconds, keeping the clock. */
struct TickFeeder {
  RunStatsTracker &tracker;
  double elapsed = 0.0;

  /** Seconds of ticks at these speeds, everything else at rest. */
  void run(float seconds, float commanded, float measured, bool legs_moved = false) {
    const int n = round_to_int(seconds / kCurbTickSeconds);
    for (int i = 0; i < n; ++i) {
      elapsed += kCurbTickSeconds;
      RunTick t;
      t.delta_seconds = kCurbTickSeconds;
      t.elapsed = elapsed;
      t.commanded_speed = commanded;
      t.measured_speed = measured;
      t.measured_speed_valid = true;
      t.legs_moved = legs_moved;
      tracker.tick(t);
    }
  }
};

/**
 * Drives a tracker the way the controller does: a speed that ramps at a set acceleration,
 * integrated into chassis positions and measured through MotionWindow, on ticks of a typical editor
 * frame.
 */
struct RobotFeeder {
  static constexpr double kDt = 0.038;

  RunStatsTracker &tracker;
  MotionWindow window;
  double time = 0.0;
  double x = 0.0;
  double speed = 0.0;

  /**
   * Seconds of ticks, the commanded speed ramping towards Target at
   * Accel (cm/s^2) and the chassis moving at it.
   */
  void drive(double seconds, double target, double accel = 60.0) {
    const int n = round_to_int(seconds / kDt);
    for (int i = 0; i < n; ++i) {
      time += kDt;
      speed = speed < target ? min(speed + accel * kDt, target) : max(speed - accel * kDt, target);
      x += speed * kDt;
      window.add(time, Vec2d(x, 0.0), Vec2d(1.0, 0.0));
      RunTick t;
      t.delta_seconds = static_cast<float>(kDt);
      t.elapsed = time;
      t.commanded_speed = static_cast<float>(speed);
      t.measured_speed = window.get_speed();
      t.measured_speed_valid = window.is_full();
      tracker.tick(t);
    }
  }
};
} // namespace

TEST_CASE("Curb.RunStats.MotionWindow.Speed") {
  // 20 cm/s along a heading 30 deg off X, sampled every 16 ms.
  const Vec2d forward(cos(deg_to_rad(30.0)), sin(deg_to_rad(30.0)));
  MotionWindow window;
  check_not("an empty window is not full", window.is_full());
  check_equal("an empty window reads 0", window.get_speed(), 0.0f);
  double t = 10.0;
  for (int i = 0; i < 15; ++i, t += 0.016) {
    window.add(t, Vec2d(100.0, 50.0) + forward * 20.0 * (t - 10.0), forward);
  }
  check_not("0.22 s of samples do not fill a 0.3 s window", window.is_full());
  for (int i = 0; i < 60; ++i, t += 0.016) {
    window.add(t, Vec2d(100.0, 50.0) + forward * 20.0 * (t - 10.0), forward);
  }
  check("a second of samples fills it", window.is_full());
  check_equal("steady motion along the heading reads its speed", window.get_speed(), 20.0f, 0.01f);

  // Sideways to the heading is no progress; backwards is negative.
  MotionWindow sideways, backwards;
  const Vec2d side(-forward.y(), forward.x());
  for (int i = 0; i < 40; ++i) {
    sideways.add(0.016 * i, side * 20.0 * 0.016 * i, forward);
    backwards.add(0.016 * i, -forward * 15.0 * 0.016 * i, forward);
  }
  check_equal("motion across the heading reads 0", sideways.get_speed(), 0.0f, 0.01f);
  check_equal("rolling back reads negative", backwards.get_speed(), -15.0f, 0.01f);

  // The window keeps only the last 0.3 s or so: a stop shows within it.
  MotionWindow stopping;
  double x = 0.0;
  for (int i = 0; i < 100; ++i) {
    x += (i < 60 ? 30.0 : 0.0) * 0.016;
    stopping.add(0.016 * i, Vec2d(x, 0.0), Vec2d(1.0, 0.0));
  }
  check_equal("0.6 s after stopping the window reads 0", stopping.get_speed(), 0.0f, 0.01f);
}

TEST_CASE("Curb.RunStats.MotionWindow.ClockReset") {
  MotionWindow window;
  for (int i = 0; i < 40; ++i) {
    window.add(5.0 + 0.016 * i, Vec2d(10.0 * 0.016 * i, 0.0), Vec2d(1.0, 0.0));
  }
  check("full before the reset", window.is_full());
  // The simulation restarts: the clock goes back and the robot is elsewhere.
  window.add(0.0, Vec2d(-500.0, 0.0), Vec2d(1.0, 0.0));
  check_not("a clock going back starts the window again", window.is_full());
  check_equal("one sample reads 0, not the jump", window.get_speed(), 0.0f);
  // A repeated time replaces the last sample rather than dividing by zero.
  window.add(0.0, Vec2d(-400.0, 0.0), Vec2d(1.0, 0.0));
  check_equal("a repeated time is no motion", window.get_speed(), 0.0f);
  check("and keeps the latest position",
        nearly_equal(window.get_position(), Vec2d(-400.0, 0.0), 1e-4));
}

TEST_CASE("Curb.RunStats.WaitsForFirstMotion") {
  RunStatsTracker tracker;
  tracker.begin(14.0f, 0.0f, 0.0f, std::optional<float>(), kCruiseFloor);
  TickFeeder feed{tracker};
  // Standing, then accelerating but not yet at 5 cm/s measured: none of it
  // is a stop or a minimum.
  feed.run(0.5f, 0.0f, 0.0f);
  feed.run(0.2f, 10.0f, 3.0f);
  check_not("not under way below 5 cm/s", tracker.is_under_way());
  check_equal("no stop before first motion", tracker.get().stops, 0);
  check_equal("no time stopped before first motion", tracker.get().seconds_below_stop_speed, 0.0f);

  // A tick whose window is not full does not start it either.
  RunTick partial;
  partial.delta_seconds = kCurbTickSeconds;
  partial.elapsed = feed.elapsed += kCurbTickSeconds;
  partial.commanded_speed = 30.0f;
  partial.measured_speed = 30.0f;
  partial.measured_speed_valid = false;
  tracker.tick(partial);
  check_not("a partial window does not start it", tracker.is_under_way());

  // Straight to 18 cm/s, past the floor on its first tick under way, as a
  // robot already rolling is: its rise is over at once.
  feed.run(1.0f, 20.0f, 18.0f);
  check("under way at 18 cm/s", tracker.is_under_way());
  check("and done rising, above the floor", tracker.has_risen());
  check_equal("the least commanded speed is from first motion on",
              tracker.get().min_commanded_speed, 20.0f);
  check_equal("the least measured speed is from first motion on", tracker.get().min_measured_speed,
              18.0f);
  check_equal("the plan's slowest step is kept", tracker.get().planned_min_speed, 14.0f);
}

TEST_CASE("Curb.RunStats.StandingStart") {
  // From rest to a steady 30 cm/s at 60 cm/s^2, measured over the 0.3 s window every 38 ms: the
  // speed passes every value below the floor on its way up, and none of them is the robot slowing.
  RunStatsTracker tracker;
  tracker.begin(14.0f, 0.0f, 0.0f, std::optional<float>(), kCruiseFloor);
  RobotFeeder robot{tracker, {}};
  robot.drive(0.5, 0.0);
  check_not("standing is not under way", tracker.is_under_way());
  robot.drive(3.0, 30.0);
  const RunStats &s = tracker.get();
  check("under way", tracker.is_under_way());
  check("and done rising", tracker.has_risen());
  check(text("a standing start's least measured speed (%.2f) is at or above the floor",
             s.min_measured_speed),
        s.min_measured_speed >= kCruiseFloor);
  check(text("and within a tick's acceleration of it (%.2f)", s.min_measured_speed),
        s.min_measured_speed <= kCruiseFloor + 60.0f * RobotFeeder::kDt + 0.01f);
  check(text("its least command (%.2f) too", s.min_commanded_speed),
        s.min_commanded_speed >= kCruiseFloor);
  check_equal("no stop", s.stops, 0);
  check_equal("no time stopped", s.seconds_below_stop_speed, 0.0f);

  // Slowing to 4 cm/s once rolling is the least speed, though no stop.
  robot.drive(1.5, 4.0);
  robot.drive(1.5, 30.0);
  check_equal("slowing once rolling is the least speed", tracker.get().min_measured_speed, 4.0f,
              0.05f);
  check_equal("and the least command", tracker.get().min_commanded_speed, 4.0f, 1e-3f);
  check_equal("slowing is no stop", tracker.get().stops, 0);
}

TEST_CASE("Curb.RunStats.RiseShortOfFloor") {
  // Up to 6.5 cm/s, under way but short of the floor, then back down to
  // 2.5 and up to 30: the turn back ends the rise, so the dip counts.
  {
    RunStatsTracker tracker;
    tracker.begin(14.0f, 0.0f, 0.0f, std::optional<float>(), kCruiseFloor);
    RobotFeeder robot{tracker, {}};
    robot.drive(0.5, 0.0);
    robot.drive(1.0, 6.5);
    check("under way at 6.5 cm/s", tracker.is_under_way());
    check_not("but still rising", tracker.has_risen());
    robot.drive(1.0, 2.5);
    check("turning back ends the rise", tracker.has_risen());
    robot.drive(2.0, 30.0);
    check_equal("the dip short of the floor is the least speed", tracker.get().min_measured_speed,
                2.5f, 0.05f);
    check_equal("and the least command", tracker.get().min_commanded_speed, 2.5f, 1e-3f);
  }
  // Up to 6.5 cm/s and held there to the end: it never finished rising, so
  // its minima run from first motion and stay below the floor.
  {
    RunStatsTracker tracker;
    tracker.begin(14.0f, 0.0f, 0.0f, std::optional<float>(), kCruiseFloor);
    RobotFeeder robot{tracker, {}};
    robot.drive(0.5, 0.0);
    robot.drive(2.0, 6.5);
    tracker.end(robot.time, 0.0f, 0.0f);
    check_not("never done rising", tracker.has_risen());
    const float least = tracker.get().min_measured_speed;
    check(text("the least speed (%.2f) is from first motion", least),
          least >= rammp::curb::kFirstMotionSpeedCmS &&
              least < rammp::curb::kFirstMotionSpeedCmS + 1.0f);
  }
}

TEST_CASE("Curb.RunStats.Stops") {
  RunStatsTracker tracker;
  tracker.begin(14.0f, 0.0f, 0.0f, std::optional<float>(), kCruiseFloor);
  TickFeeder feed{tracker};
  feed.run(1.0f, 30.0f, 30.0f);

  // A dip below 2 cm/s for 0.15 s: slow, not a stop.
  feed.run(0.15f, 1.0f, 1.5f);
  feed.run(0.5f, 30.0f, 30.0f);
  check_equal("0.15 s below 2 cm/s is not a stop", tracker.get().stops, 0);
  check_equal("but its time is counted", tracker.get().seconds_below_stop_speed, 0.15f, 1e-4f);
  check_equal("and its speed is the least", tracker.get().min_measured_speed, 1.5f);
  check_equal("as is its command", tracker.get().min_commanded_speed, 1.0f);

  // 0.3 s at 0.5 cm/s is one stop, counted once however long it lasts.
  feed.run(0.3f, 0.0f, 0.5f);
  check_equal("0.3 s below 2 cm/s is a stop", tracker.get().stops, 1);
  feed.run(1.0f, 0.0f, 0.0f);
  check_equal("one stop however long", tracker.get().stops, 1);
  feed.run(0.5f, 30.0f, 30.0f);
  feed.run(0.25f, 0.0f, -1.0f);
  check_equal("a second spell is a second stop", tracker.get().stops, 2);
  check_equal("rolling back is the least speed", tracker.get().min_measured_speed, -1.0f);
  check_equal("time below 2 cm/s adds up", tracker.get().seconds_below_stop_speed,
              0.15f + 0.3f + 1.0f + 0.25f, 1e-3f);

  tracker.add_planned_stop();
  tracker.add_hold();
  tracker.add_replan();
  check_equal("planned stops are counted", tracker.get().planned_stops, 1);
  check_equal("holds are counted", tracker.get().holds, 1);
  check_equal("re-plans are counted", tracker.get().replans, 1);
}

TEST_CASE("Curb.RunStats.AttitudeAndEnd") {
  RunStatsTracker tracker;
  tracker.begin(14.0f, 0.5f, 9.0f, std::optional<float>(4.0f), kCruiseFloor);
  check_equal("the planned margin is kept", tracker.get().min_planned_margin_cm, 4.0f);
  check_equal("the planned tilt is kept", tracker.get().planned_max_tilt_deg, 0.5f);
  check_equal("the planned time is kept", tracker.get().planned_crossing_seconds, 9.0f);

  TickFeeder feed{tracker};
  feed.run(1.0f, 30.0f, 30.0f);
  // The legs start moving 1 s in.
  feed.run(0.5f, 30.0f, 30.0f, /*legs_moved=*/true);

  auto tick = [&](float pitch, float roll, bool planned, std::optional<float> swing,
                  std::optional<float> margin, float leg_error) {
    RunTick t;
    t.delta_seconds = kCurbTickSeconds;
    t.elapsed = feed.elapsed += kCurbTickSeconds;
    t.commanded_speed = 30.0f;
    t.measured_speed = 30.0f;
    t.measured_speed_valid = true;
    t.legs_moved = true;
    t.pitch_deg = pitch;
    t.roll_deg = roll;
    t.attitude_planned = planned;
    t.swing_clearance_cm = swing;
    t.measured_margin_cm = margin;
    t.leg_error_cm = leg_error;
    t.lateral_drift_cm = 1.5f;
    t.yaw_change_deg = -0.4f;
    tracker.tick(t);
  };
  // Pitched 2.8 deg in a stance the gait does not plan: tilt, not error.
  tick(2.8f, 0.1f, false, {}, {}, 0.2f);
  tick(-1.2f, -3.1f, true, 6.0f, 9.0f, 1.3f);
  tick(0.4f, 0.2f, true, 2.5f, {}, 0.4f);
  tick(0.1f, 0.0f, true, {}, 12.0f, 0.1f);
  const RunStats &s = tracker.get();
  check_equal("largest |pitch|", s.max_abs_pitch_deg, 2.8f);
  check_equal("largest |roll|", s.max_abs_roll_deg, 3.1f);
  // The largest inclination is the most inclined tick's (-1.2 pitch, -3.1 roll: 3.32 deg), not the
  // larger axis of either tick, nor the largest pitch and roll taken together (2.8 and 3.1: 4.18).
  check_equal("largest inclination, of the most inclined tick", s.max_inclination_deg,
              static_cast<float>(rammp::curb::inclination_deg(-1.2, -3.1)), 1e-5f);
  check("more than its larger axis", s.max_inclination_deg > 3.3f && s.max_inclination_deg < 3.35f);
  check_equal("attitude error only where an attitude is planned", s.max_attitude_error_deg, 3.1f);
  check_equal("least swing clearance, from the ticks that measured one", s.min_swing_clearance_cm,
              2.5f);
  check_equal("least measured margin, from the ticks that measured one", s.min_measured_margin_cm,
              9.0f);
  check_equal("largest leg error", s.max_leg_error_cm, 1.3f);
  check_equal("drift as of the last tick", s.lateral_drift_cm, 1.5f);
  check_equal("yaw change as of the last tick", s.yaw_change_deg, -0.4f);

  tracker.end(feed.elapsed, 0.3f, -0.1f);
  check_equal("final pitch at the end", tracker.get().final_pitch_deg, 0.3f);
  check_equal("final roll at the end", tracker.get().final_roll_deg, -0.1f);
  check_equal("crossing time from the first leg move", tracker.get().crossing_seconds, 0.53f,
              1e-3f);

  // Nothing after the end counts: the hand-back re-tilts and stops the robot.
  tick(8.0f, 8.0f, true, -1.0f, -1.0f, 9.0f);
  feed.run(1.0f, 0.0f, 0.0f, true);
  tracker.add_planned_stop();
  tracker.end(feed.elapsed, 5.0f, 5.0f);
  check_equal("no tilt after the end", tracker.get().max_abs_pitch_deg, 2.8f);
  check("nor inclination", tracker.get().max_inclination_deg < 3.35f);
  check_equal("no stop after the end", tracker.get().stops, 0);
  check_equal("no planned stop after the end", tracker.get().planned_stops, 0);
  check_equal("the first end stands", tracker.get().final_pitch_deg, 0.3f);
  check_equal("and so does its time", tracker.get().crossing_seconds, 0.53f, 1e-3f);

  // The next crossing starts clean.
  tracker.begin(10.0f, 0.0f, 0.0f, std::optional<float>(), kCruiseFloor);
  check_equal("Begin clears the stats", tracker.get().max_abs_pitch_deg, 0.0f);
  check_equal("Begin clears an unplanned margin to 0", tracker.get().min_planned_margin_cm, 0.0f);
  check_not("Begin clears the end", tracker.has_ended());
  check_not("and first motion", tracker.is_under_way());

  // A tilt fault ends the crossing on a tick the stats never saw: the tilt
  // that stopped it is still the largest.
  TickFeeder again{tracker};
  again.run(0.5f, 30.0f, 30.0f);
  tracker.end(again.elapsed, -12.5f, 4.0f);
  check_equal("the faulting pitch is the largest", tracker.get().max_abs_pitch_deg, 12.5f);
  check_equal("and the faulting roll", tracker.get().max_abs_roll_deg, 4.0f);
  check_equal("and the faulting inclination", tracker.get().max_inclination_deg,
              static_cast<float>(rammp::curb::inclination_deg(-12.5, 4.0)), 1e-5f);

  // Standing still is no reason to miss a tilt, a lagging leg or a poor
  // margin: those count from Begin, only the speeds wait for motion.
  RunStatsTracker standing;
  standing.begin(10.0f, 0.0f, 0.0f, std::optional<float>(), kCruiseFloor);
  RunTick still;
  still.delta_seconds = kCurbTickSeconds;
  still.elapsed = kCurbTickSeconds;
  still.measured_speed_valid = true;
  still.pitch_deg = 9.5f;
  still.roll_deg = -2.0f;
  still.leg_error_cm = 1.7f;
  still.measured_margin_cm = 4.5f;
  standing.tick(still);
  check_not("standing is not under way", standing.is_under_way());
  check_equal("a tilt before first motion counts", standing.get().max_abs_pitch_deg, 9.5f);
  check_equal("as does its roll", standing.get().max_abs_roll_deg, 2.0f);
  check_equal("and its inclination", standing.get().max_inclination_deg,
              static_cast<float>(rammp::curb::inclination_deg(9.5, -2.0)), 1e-5f);
  check_equal("a leg error before first motion counts", standing.get().max_leg_error_cm, 1.7f);
  check_equal("a margin before first motion counts", standing.get().min_measured_margin_cm, 4.5f);
  check_equal("but no speed is counted", standing.get().min_measured_speed, 0.0f);
  check_equal("nor time stopped", standing.get().seconds_below_stop_speed, 0.0f);
  standing.end(0.1, -11.0f, 1.0f);
  check_equal("an end before first motion keeps its attitude as final",
              standing.get().final_pitch_deg, -11.0f);
  check_equal("and as the largest tilt", standing.get().max_abs_pitch_deg, 11.0f);
}
