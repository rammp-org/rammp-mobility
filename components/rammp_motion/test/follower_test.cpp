// Tests for rammp::motion::step_toward, the easing the robot base puts every
// profiled position command through (a motor's
// max velocity and acceleration): a setpoint that never moves faster than the actuator it
// stands for, never changes its rate faster, and still arrives.

#include "check.hpp"

#include "rammp_motion/follower.hpp"

using namespace rammp;
using namespace rammp::test;

namespace {
/** Run the profile to Target from rest at 0 and report the worst rate and
 *  acceleration seen and the time it took (seconds; -1 never arrived). */
struct Run {
  double max_rate = 0.0;
  double max_accel = 0.0;
  double seconds = -1.0;
  double final = 0.0;
  bool overshot = false;
};

Run run(double target, double max_rate, double max_accel, double dt, double limit = 30.0) {
  Run out;
  double x = 0.0, v = 0.0, prev_v = 0.0, prev_x = 0.0;
  for (double t = 0.0; t < limit; t += dt) {
    rammp::motion::step_toward(x, v, target, max_rate, max_accel, dt);
    out.max_rate = max(out.max_rate, abs(x - prev_x) / dt);
    out.max_accel = max(out.max_accel, abs(v - prev_v) / dt);
    out.overshot = out.overshot || (target >= 0.0 ? x > target + 1e-9 : x < target - 1e-9);
    prev_v = v;
    prev_x = x;
    if (nearly_equal(x, target, 1e-9) && out.seconds < 0.0) {
      out.seconds = t + dt;
    }
  }
  out.final = x;
  return out;
}
} // namespace

TEST_CASE("Motion.Profile.RateLimit") {
  // A rate limit alone: 3.14 rad/s to a 1.57 rad target takes 0.5 s, never
  // faster than the limit, lands exactly.
  const Run r = run(1.57, 3.14, 0.0, 0.01);
  check("arrives", r.seconds > 0.0);
  check("in about half a second", abs(r.seconds - 0.5) < 0.02);
  check("never over the rate", r.max_rate <= 3.14 + 1e-9);
  check_not("never past the target", r.overshot);
  check_equal("lands on the target", r.final, 1.57, 1e-9);
  // The other way too.
  const Run l = run(-1.0, 2.0, 0.0, 0.02);
  check("arrives (negative)", l.seconds > 0.0 && abs(l.seconds - 0.5) < 0.03);
  check_equal("lands on a negative target", l.final, -1.0, 1e-9);
}

TEST_CASE("Motion.Profile.Trapezoid") {
  // Rate and acceleration: a trapezoid. 3.14 rad/s at 12 rad/s^2 over 2 rad:
  // ramps of 0.26 s, a cruise, 2 / 3.14 + 3.14 / 12 = 0.90 s in all.
  const Run r = run(2.0, 3.14, 12.0, 0.005);
  check("arrives", r.seconds > 0.0);
  check("in the trapezoid's time", abs(r.seconds - 0.90) < 0.03);
  check("never over the rate", r.max_rate <= 3.14 + 1e-6);
  check("never over the acceleration", r.max_accel <= 12.0 + 1e-6);
  check_not("never past the target", r.overshot);
  check_equal("lands on the target", r.final, 2.0, 1e-9);
  // Too short to cruise: a triangle, sqrt(d / a) each way = 2 * 0.0913 s.
  const Run t = run(0.1, 3.14, 12.0, 0.002);
  check("a short move arrives", t.seconds > 0.0 && abs(t.seconds - 0.183) < 0.02);
  check("a short move never over the acceleration", t.max_accel <= 12.0 + 1e-6);
  check_not("a short move never past the target", t.overshot);
  // Coarse ticks (the editor's 60 Hz) still land without overshoot.
  const Run c = run(-1.5, 3.14, 12.0, 1.0 / 60.0);
  check_not("coarse ticks never past the target", c.overshot);
  check_equal("coarse ticks land", c.final, -1.5, 1e-9);
}

TEST_CASE("Motion.Profile.Retarget") {
  // Turned round mid-move, the rate changes no faster than the limit and the
  // setpoint comes back to the new target without a step.
  double x = 0.0, v = 0.0, prev_v = 0.0, prev_x = 0.0, max_accel = 0.0, max_rate = 0.0;
  const double dt = 0.005;
  double target = 2.0;
  for (int i = 0; i < 400; ++i) {
    if (i == 60) {
      target = -0.5;
    }
    rammp::motion::step_toward(x, v, target, 3.14, 12.0, dt);
    max_accel = max(max_accel, abs(v - prev_v) / dt);
    max_rate = max(max_rate, abs(x - prev_x) / dt);
    prev_v = v;
    prev_x = x;
  }
  check("never over the acceleration", max_accel <= 12.0 + 1e-6);
  check("never over the rate", max_rate <= 3.14 + 1e-6);
  check_equal("settles on the new target", x, -0.5, 1e-9);
  // No limits: the setpoint is the target.
  double y = 1.0, w = 0.0;
  rammp::motion::step_toward(y, w, 5.0, 0.0, 0.0, dt);
  check_equal("unlimited jumps", y, 5.0, 1e-12);
}

TEST_CASE("Motion.Profile.MovingTarget") {
  const double dt = 0.001;
  // A still target: exactly step_toward.
  double a = 0.0, va = 0.0, b = 0.0, vb = 0.0;
  for (int i = 0; i < 500; ++i) {
    rammp::motion::step_toward(a, va, 0.7, 3.14, 12.0, dt);
    rammp::motion::step_toward_moving(b, vb, 0.7, 0.0, 3.14, 12.0, dt);
  }
  check_equal("a still target moves it as StepToward does", b, a, 1e-12);

  // A target moving at 1/s from 0.2 ahead: caught, then followed with no lag,
  // never over the rate or the acceleration.
  double x = 0.0, v = 0.0, prev_v = 0.0, worst_rate = 0.0, worst_accel = 0.0;
  for (int i = 0; i < 2000; ++i) {
    const double t = i * dt;
    rammp::motion::step_toward_moving(x, v, 0.2 + t, 1.0, 3.14, 12.0, dt);
    worst_rate = max(worst_rate, abs(v));
    worst_accel = max(worst_accel, abs(v - prev_v) / dt);
    prev_v = v;
  }
  check_equal("follows a moving target with no lag", x, 0.2 + 2000 * dt, 1e-6);
  check_equal("at its rate", v, 1.0, 1e-6);
  check("never over the rate (moving)", worst_rate <= 3.14 + 1e-9);
  check("never over the acceleration (moving)", worst_accel <= 12.0 + 1e-6);

  // A target faster than the servo: chased at the servo's rate.
  double y = 0.0, w = 0.0;
  for (int i = 0; i < 1000; ++i) {
    rammp::motion::step_toward_moving(y, w, 5.0 * i * dt, 5.0, 3.14, 0.0, dt);
  }
  check_equal("chases a faster target at the rate limit", w, 3.14, 1e-9);
}

namespace {
/** A ramp at Speed from 0 to End, commanded every Frame seconds of sim time
 *  (uneven by +-Jitter: 1 - j, 1, 1 + j in turn) and stepped every 1 ms,
 *  through Follower or (staircase) through step_toward on the last command,
 *  as the base once did each frame. */
struct Stream {
  double ripple = 0.0;    // worst |rate - Speed| while the ramp runs, past its start
  double lag_error = 0.0; // worst |setpoint - the ramp its delay ago| over the same span
  double delay = 0.0;     // the follower's delay at the end (s)
  double overshoot = 0.0; // furthest past End
  double worst_rate = 0.0;
  double worst_accel = 0.0;
  double final = 0.0;
};

Stream stream(double speed, double end, double frame, bool staircase, double jitter = 0.0,
              double jitter_margin = 0.0) {
  const double dt = 0.001, max_rate = 3.77, max_accel = 40.0;
  Stream out;
  rammp::motion::Follower f;
  f.reset(0.0);
  rammp::motion::CommandInterval cadence;
  cadence.jitter_margin = jitter_margin;
  f.seed_cadence(cadence);
  double last = 0.0, setpoint = 0.0, rate = 0.0, prev_rate = 0.0, next_frame = 0.0;
  int frame_no = 0;
  for (int i = 0; i * dt < end / speed + 2.0; ++i) {
    const double t = i * dt;
    if (t >= next_frame - 1e-9) {
      last = min(end, speed * t);
      f.command(last, t);
      ++frame_no;
      next_frame += frame * (1.0 + jitter * ((frame_no % 3) - 1));
    }
    if (staircase) {
      rammp::motion::step_toward(setpoint, rate, last, max_rate, max_accel, dt);
    } else {
      setpoint = f.step(t, dt, max_rate, max_accel);
      rate = f.rate;
    }
    if (t > 0.4 && t < end / speed - 0.15) {
      out.ripple = max(out.ripple, abs(rate - speed));
      out.lag_error = max(out.lag_error, abs(setpoint - speed * (t + dt - f.delay())));
    }
    out.overshoot = max(out.overshoot, setpoint - end);
    out.worst_rate = max(out.worst_rate, abs(rate));
    out.worst_accel = max(out.worst_accel, abs(rate - prev_rate) / dt);
    prev_rate = rate;
  }
  out.final = setpoint;
  out.delay = f.delay();
  return out;
}
} // namespace

TEST_CASE("Motion.Profile.Follower") {
  // A crank commanded along a 1 rad/s ramp at 16 Hz (the curb runner's frame
  // rate) and stepped at 1 kHz: the follower moves at the ramp's rate, its
  // delay behind; easing to each command as it came moved in a staircase,
  // stopping and starting every frame.
  const Stream smooth = stream(1.0, 1.0, 0.062, false);
  const Stream stairs = stream(1.0, 1.0, 0.062, true);
  check(text("a smooth rate (within %.3f of the ramp's)", smooth.ripple), smooth.ripple < 0.01);
  check(text("the staircase it replaces stops and starts (%.3f)", stairs.ripple),
        stairs.ripple > 0.5);
  check(text("its delay behind the ramp (%.4f)", smooth.lag_error), smooth.lag_error < 0.002);
  // About one period behind (no jitter margin by default), never under one:
  // the line to each command is drawn by the time the target gets there.
  check(text("about one period behind (%.3f s)", smooth.delay),
        smooth.delay >= 0.061 && smooth.delay < 1.05 * 0.063);
  const Stream long_run = stream(1.0, 6.0, 0.062, false);
  check(text("even frames: about one period behind after a few seconds (%.3f s)", long_run.delay),
        long_run.delay < 1.05 * 0.062);
  check(text("even frames, still smooth (%.3f)", long_run.ripple), long_run.ripple < 0.01);
  check(text("hardly past where the ramp stopped (%.4f; v^2/2a = 0.0125)", smooth.overshoot),
        smooth.overshoot < 0.0125 + 1e-3);
  check_equal("settles on the last command", smooth.final, 1.0, 1e-9);
  check("never over the rate", smooth.worst_rate <= 3.77 + 1e-9);
  check("never over the acceleration", smooth.worst_accel <= 40.0 + 1e-6);

  // Frames of uneven length (62 ms +-25%): the line's slopes come from the
  // commands' stamps, and the delay grows with the jitter it measures, so
  // the late ones still find their line and the motion stays all but smooth.
  // (With a jitter margin: none by default, which stutters here.)
  const Stream uneven = stream(1.0, 1.0, 0.062, false, 0.25, 2.0);
  check(text("uneven frames, still smooth (%.3f)", uneven.ripple), uneven.ripple < 0.25);
  const Stream uneven_long = stream(1.0, 6.0, 0.062, false, 0.25, 2.0);
  check(text("uneven frames, a longer delay than even ones (%.3f s against %.3f)",
             uneven_long.delay, long_run.delay),
        uneven_long.delay > long_run.delay + 0.1 * 0.062);
  check(text("uneven frames, smooth on a long ramp too (%.3f)", uneven_long.ripple),
        uneven_long.ripple < 0.25);
  check("uneven frames, never over the acceleration", uneven.worst_accel <= 40.0 + 1e-6);
  check_equal("uneven frames settle", uneven.final, 1.0, 1e-9);

  // Stopped half way: settles on the last command.
  const Stream half = stream(1.0, 0.5, 0.062, false);
  check_equal("stopped half way, settles there", half.final, 0.5, 1e-9);
  check("stopped half way, hardly past", half.overshoot < 0.0125 + 1e-3);

  // A jump faster than the servo is chased at its rate, never passed.
  rammp::motion::Follower j;
  j.reset(0.0);
  double worst = 0.0;
  for (int i = 0; i < 3000; ++i) {
    const double t = i * 0.001;
    if (i % 62 == 0) {
      j.command(t < 0.5 ? 0.0 : 1.0, t);
    }
    worst = max(worst, j.step(t, 0.001, 3.77, 40.0));
  }
  check("a jump is never passed", worst <= 1.0 + 1e-9);
  check_equal("a jump lands", j.setpoint, 1.0, 1e-9);

  // A command after a silence starts a new line and lands.
  rammp::motion::Follower q;
  q.reset(0.0);
  for (int i = 0; i < 4000; ++i) {
    const double t = i * 0.001;
    if (i == 0 || i == 62 || i == 124 || i == 2000) {
      q.command(i < 2000 ? 0.0 : 0.3, t);
    }
    q.step(t, 0.001, 3.77, 40.0);
  }
  check_equal("a command after a silence lands", q.setpoint, 0.3, 1e-9);

  // No command yet: it holds where it was reset.
  rammp::motion::Follower h;
  h.reset(0.4);
  check_equal("holds with no command", h.step(0.0, 0.001, 3.77, 40.0), 0.4, 1e-12);
}
