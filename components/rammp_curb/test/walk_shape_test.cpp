// A leg's fore/aft command and the two motors that make it. A made-up leg: its wheel's fore/aft and
// height each a blend of two hip angles (as a 5-bar's are, about one pose), each hip a position
// motor that follows its own command a command interval behind, within a speed and an acceleration
// (rammp::motion::Follower, stepped at a physics rate). The walk is commanded once a tick as the
// curb executor commands a centre wheel's: a target that stands, walks aft, turns back in one tick
// and stops in one tick.
//
// What it shows: a walk that changes its rate in one tick asks each hip for more acceleration than
// its motor has; each falls behind its command by its own time, and for that long the wheel is off
// the line the two commands describe together -- off its commanded height, though the height was
// never asked to move. A walk whose rate changes no harder than the hips can follow
// (rammp::curb::shaped_step at rammp::curb::hip_walk_accel_cm_s2) keeps the wheel at its height.

#include "check.hpp"

#include "rammp_curb/executor.hpp"
#include "rammp_math/math.hpp"
#include "rammp_motion/follower.hpp"
#include "rammp_support/text.hpp"

using namespace rammp;
using namespace rammp::test;
using namespace rammp::curb;

namespace {
/**
 * The made-up leg: how far each hip (A, B) turns per cm of the wheel's fore/aft and per cm of its
 * height (rad/cm).
 */
const Vec2d kPerCmX(0.1, -0.04);
const Vec2d kPerCmZ(0.02, 0.09);
/** Its hips' motors (rad/s, rad/s^2). */
constexpr double kHipMaxRate = 5.0;
constexpr double kHipMaxAccel = 50.0;

Vec2d hips_for(double x, double z) {
  return Vec2d(kPerCmX.x() * x + kPerCmZ.x() * z, kPerCmX.y() * x + kPerCmZ.y() * z);
}

/** Where the wheel is (cm: fore/aft, height) with the hips at A and B. */
Vec2d wheel_at(double a, double b) {
  const double det = kPerCmX.x() * kPerCmZ.y() - kPerCmZ.x() * kPerCmX.y();
  return Vec2d((kPerCmZ.y() * a - kPerCmZ.x() * b) / det,
               (kPerCmX.x() * b - kPerCmX.y() * a) / det);
}

rammp::curb::ExecLeg leg() {
  rammp::curb::ExecLeg l;
  l.hip_turn_per_cm_x = kPerCmX;
  l.hip_turn_per_cm_z = kPerCmZ;
  l.hip_max_rate = Vec2d(kHipMaxRate, kHipMaxRate);
  l.hip_max_accel = Vec2d(kHipMaxAccel, kHipMaxAccel);
  return l;
}

/**
 * Where the plan has the wheel's fore/aft at time T (cm): it stands, walks aft at 30 cm/s, turns
 * back at once at 45 cm/s, and stops at once where it began.
 */
double plan_at(double t) {
  if (t < 0.5) {
    return 0.0;
  }
  if (t < 1.0) {
    return -30.0 * (t - 0.5);
  }
  return min(0.0, -15.0 + 45.0 * (t - 1.0));
}

struct Run {
  /**
   * The most the wheel stood off its commanded height (cm), and off its commanded fore/aft a
   * command interval before.
   */
  double most_height_off = 0.0;
  /** The hardest either hip's command changed its rate from one tick to the next (rad/s^2). */
  double most_hip_ask = 0.0;
  /**
   * The most the command stood off the plan, and past its two ends (cm); the most the plan as it
   * was read (its mean about the place) stood off the plan's own.
   */
  double most_behind = 0.0;
  double most_past = 0.0;
  double most_off_plan = 0.0;
  /** The hardest the command's rate changed (cm/s^2), and its largest step (cm). */
  double most_accel = 0.0;
  double most_step = 0.0;
  /** Where the command and the wheel ended (cm). */
  double end_command = 0.0;
  double end_wheel = 0.0;
  /** When the wheel was last further than 0.5 cm from where the plan ends (s). */
  double settled_at = 0.0;
};

/**
 * Where the plan's walk next stops or turns back, seen from time T with the command at Cmd: the end
 * of the way the plan goes on from its target now, as the executor reads it off its plan's samples.
 */
double stop_after(double t, double cmd) {
  double stop = plan_at(t);
  const double way = stop >= cmd ? 1.0 : -1.0;
  for (int k = 1; k <= 400; ++k) {
    const double x = plan_at(t + 0.01 * k);
    if ((x - stop) * way <= 1e-3) {
      break;
    }
    stop = x;
  }
  return stop;
}

/**
 * The walk at Tick seconds a tick, the walk's command within Share of the hips' acceleration (0: as
 * the plan has it, one step a tick within max_step); see_stop: told where the plan's walk next
 * stops or turns back; smooth_seconds: the plan read as its mean over that long either side.
 */
Run walk(double tick, double share, bool see_stop = true, double smooth_seconds = 0.0,
         double height_cm = 6.0, double max_rate_cm_s = 50.0) {
  Run run;
  const rammp::curb::ExecLeg l = leg();
  const double accel = rammp::curb::hip_walk_accel_cm_s2(l, share);
  rammp::motion::Follower hip[2];
  const Vec2d rest = hips_for(0.0, height_cm);
  hip[0].reset(rest.x());
  hip[1].reset(rest.y());
  double cmd = 0.0, rate = 0.0, target_was = 0.0;
  Vec2d last_ask = rest, last_ask_rate = Vec2d{};
  constexpr double kPhysics = 0.001;
  const int steps = round_to_int(tick / kPhysics);
  for (int k = 0; k * tick < 2.6; ++k) {
    // (Each tick's time from its count: the commands come exactly a tick apart.)
    double now = k * tick;
    // (The plan against time here: the robot travels at a steady speed.)
    const double target =
        rammp::curb::mean_about([](double at) { return plan_at(at); }, now, smooth_seconds, 0.005);
    run.most_off_plan = max(run.most_off_plan, abs(target - plan_at(now)));
    const double was = cmd;
    const double rate_was = rate;
    const double stop = stop_after(now, cmd);
    rammp::curb::shaped_step(cmd, rate, target_was, target, max_rate_cm_s * tick, accel, tick,
                             see_stop ? &stop : nullptr);
    target_was = target;
    run.most_step = max(run.most_step, abs(cmd - was));
    run.most_accel = max(run.most_accel, abs(rate - rate_was) / tick);
    run.most_behind = max(run.most_behind, abs(cmd - plan_at(now)));
    run.most_past = max(run.most_past, max(cmd - 0.0, -15.0 - cmd));
    const Vec2d ask = hips_for(cmd, height_cm);
    const Vec2d ask_rate = (ask - last_ask) / tick;
    if (k > 0) {
      run.most_hip_ask = max(
          run.most_hip_ask,
          max(abs(ask_rate.x() - last_ask_rate.x()), abs(ask_rate.y() - last_ask_rate.y())) / tick);
    }
    last_ask = ask;
    last_ask_rate = ask_rate;
    hip[0].command(ask.x(), now);
    hip[1].command(ask.y(), now);
    for (int s = 0; s < steps; ++s) {
      const double a = hip[0].step(now, tick / steps, kHipMaxRate, kHipMaxAccel);
      const double b = hip[1].step(now, tick / steps, kHipMaxRate, kHipMaxAccel);
      now = k * tick + (s + 1) * tick / steps;
      const Vec2d wheel = wheel_at(a, b);
      run.most_height_off = max(run.most_height_off, abs(wheel.y() - height_cm));
      run.end_wheel = wheel.x();
      if (abs(wheel.x()) > 0.5 && now > 1.0) {
        run.settled_at = now;
      }
    }
  }
  run.end_command = cmd;
  return run;
}
} // namespace

TEST_CASE("Curb.WalkShape.Step") {
  // How hard the walk may change its rate: the hip a cm of walk turns most bounds it.
  const rammp::curb::ExecLeg l = leg();
  check("the hip that turns most per cm bounds the walk: 50 rad/s^2 over 0.1 rad/cm",
        nearly_equal(rammp::curb::hip_walk_accel_cm_s2(l, 1.0), 500.0, 1e-9));
  check("at half the motors' acceleration, half",
        nearly_equal(rammp::curb::hip_walk_accel_cm_s2(l, 0.5), 250.0, 1e-9));
  check("no share, no bound", rammp::curb::hip_walk_accel_cm_s2(l, 0.0) == 0.0 &&
                                  rammp::curb::hip_walk_accel_cm_s2(l, -1.0) == 0.0);
  {
    rammp::curb::ExecLeg one = l;
    one.hip_max_accel = Vec2d(0.0, 50.0);
    check("one hip unbounded: the other's alone (50 over 0.04)",
          nearly_equal(rammp::curb::hip_walk_accel_cm_s2(one, 1.0), 50.0 / 0.04, 1e-6));
    one.hip_max_accel = Vec2d{};
    check("neither bounded (or any other leg): no bound",
          rammp::curb::hip_walk_accel_cm_s2(one, 1.0) == 0.0 &&
              rammp::curb::hip_walk_accel_cm_s2(rammp::curb::ExecLeg(), 1.0) == 0.0);
  }

  // With no bound the step is the old one: toward the target within the tick's most.
  {
    double cmd = 2.0, rate = 7.0;
    rammp::curb::shaped_step(cmd, rate, 0.0, 10.0, 1.5, 0.0, 0.05);
    check("no bound: the tick's most toward the target, whatever its rate was",
          cmd == 3.5 && nearly_equal(rate, 30.0, 1e-9));
    rammp::curb::shaped_step(cmd, rate, 10.0, 4.0, 1.5, 0.0, 0.05);
    check("...onto it when it is nearer than that", cmd == 4.0 && nearly_equal(rate, 10.0, 1e-9));
    rammp::curb::shaped_step(cmd, rate, 4.0, 9.0, 0.0, 0.0, 0.05);
    check("...and held, it stays, at once", cmd == 4.0 && rate == 0.0);
    rammp::curb::shaped_step(cmd, rate, 4.0, 9.0, 1.5, 0.0, 0.0);
    check("a tick of no time moves nothing", cmd == 4.0 && rate == 0.0);
  }
  // Bounded: from rest toward a target that moves away at 20 cm/s, the rate changes by no more than
  // the bound a tick; it closes on the target and then moves with it.
  {
    const double dt = 0.0625, accel = 160.0;
    double cmd = 0.0, rate = 0.0, target = 0.0, most = 0.0;
    for (int k = 0; k < 40; ++k) {
      const double was = target;
      target += 20.0 * dt;
      const double rate_was = rate;
      rammp::curb::shaped_step(cmd, rate, was, target, 50.0 * dt, accel, dt);
      most = max(most, abs(rate - rate_was) / dt);
    }
    check(text("its rate changes no harder than the bound (%.1f of 160 cm/s^2)", most),
          most <= accel + 1e-6);
    check(text("it comes to move with the target, on it (%.4f cm off, at %.2f cm/s)", cmd - target,
               rate),
          nearly_equal(cmd, target, 1e-6) && nearly_equal(rate, 20.0, 1e-6));
    // The target stops dead: passed by no more than the stopping distance, and come back to.
    double past = 0.0;
    for (int k = 0; k < 40; ++k) {
      rammp::curb::shaped_step(cmd, rate, target, target, 50.0 * dt, accel, dt);
      past = max(past, cmd - target);
    }
    check(text("a target that stops is passed by its stopping distance (%.2f cm; 20^2 / (2 x 160) "
               "= 1.25) and come back to (%.4f off)",
               past, cmd - target),
          past > 0.3 && past <= 1.25 + 1e-6 && nearly_equal(cmd, target, 1e-6) && rate == 0.0);
    // Held while it moves: brought to rest at the bound, not stopped in a tick.
    cmd = 0.0;
    rate = 30.0;
    rammp::curb::shaped_step(cmd, rate, 5.0, 6.0, 0.0, accel, dt);
    check(
        text("held at 30 cm/s it slows by the bound (to %.1f cm/s), moving on meanwhile (%.3f cm)",
             rate, cmd),
        nearly_equal(rate, 20.0, 1e-9) && nearly_equal(cmd, 25.0 * dt, 1e-9));
    for (int k = 0; k < 4; ++k) {
      rammp::curb::shaped_step(cmd, rate, 5.0, 6.0, 0.0, accel, dt);
    }
    check("...and stays once at rest",
          rate == 0.0 && nearly_equal(cmd, (25.0 + 15.0 + 5.0) * dt, 1e-9));
    // Told where the target's way ends, it slows in time and arrives at rest: not past it.
    {
      double c = 0.0, v = 0.0, to = 0.0, furthest = 0.0, hardest = 0.0;
      const double end = 12.0;
      for (int k = 0; k < 60; ++k) {
        const double was = to;
        to = min(end, to + 30.0 * dt);
        const double v_was = v;
        rammp::curb::shaped_step(c, v, was, to, 50.0 * dt, accel, dt, &end);
        furthest = max(furthest, c);
        hardest = max(hardest, abs(v - v_was) / dt);
      }
      check(text("told where its target's way ends it arrives there at rest, not past it (furthest "
                 "%.4f of 12 cm, %.0f cm/s^2 at most)",
                 furthest, hardest),
            furthest <= end && c == end && v == 0.0 && hardest <= 1.5 * accel);
    }
    // No faster than the tick's most, when the target runs away faster.
    cmd = rate = 0.0;
    target = 0.0;
    double fastest = 0.0;
    for (int k = 0; k < 40; ++k) {
      const double was = target;
      target += 80.0 * dt;
      const double before = cmd;
      rammp::curb::shaped_step(cmd, rate, was, target, 50.0 * dt, accel, dt);
      fastest = max(fastest, (cmd - before) / dt);
    }
    check(text("a target faster than the walk's most is chased at the most (%.2f of 50 cm/s)",
               fastest),
          fastest <= 50.0 + 1e-6 && fastest > 49.0);
  }
}

TEST_CASE("Curb.WalkShape.Hips") {
  for (const double tick : {0.0625, 1.0 / 30.0}) {
    const Run plain = walk(tick, 0.0);
    const Run shaped = walk(tick, 0.5);
    const Run blind = walk(tick, 0.5, /*see_stop=*/false);
    note(text("%.0f ticks/s: as the plan has it the hips are asked %.0f rad/s^2 (their motors have "
              "%.0f) and the wheel leaves its height by %.2f cm; within half the motors' "
              "acceleration, %.0f rad/s^2 and %.2f cm, the command %.1f cm behind the plan at most "
              "and %.2f cm past its ends, settled %.2f s against %.2f s",
              1.0 / tick, plain.most_hip_ask, kHipMaxAccel, plain.most_height_off,
              shaped.most_hip_ask, shaped.most_height_off, shaped.most_behind, shaped.most_past,
              shaped.settled_at, plain.settled_at));
    // The fault: a walk that turns back in one tick asks the hips for more than their motors have,
    // and the wheel leaves the height it was never asked to leave.
    check(text("%.0f ticks/s: the plan's walk asks a hip for %.0f rad/s^2, its motor has %.0f",
               1.0 / tick, plain.most_hip_ask, kHipMaxAccel),
          plain.most_hip_ask > 1.5 * kHipMaxAccel);
    check(text("%.0f ticks/s: ...and the wheel is off its height by %.2f cm meanwhile", 1.0 / tick,
               plain.most_height_off),
          plain.most_height_off > 0.8);
    // The walk's command within what the hips follow.
    check(text("%.0f ticks/s: shaped, no hip is asked more than half its motor's acceleration "
               "(%.1f rad/s^2)",
               1.0 / tick, shaped.most_hip_ask),
          shaped.most_hip_ask <= 0.5 * kHipMaxAccel + 1e-6);
    check(text("%.0f ticks/s: the walk's own rate changes no harder than its bound (%.0f of 250 "
               "cm/s^2), a tick's step no more than its most (%.2f cm)",
               1.0 / tick, shaped.most_accel, shaped.most_step),
          shaped.most_accel <= 250.0 + 1e-6 && shaped.most_step <= 50.0 * tick + 1e-9);
    check(text("%.0f ticks/s: the wheel stays at its height (%.2f cm off, against %.2f)",
               1.0 / tick, shaped.most_height_off, plain.most_height_off),
          shaped.most_height_off < 0.25 * plain.most_height_off && shaped.most_height_off < 0.3);
    // What it costs: the command runs behind the plan where the plan turns in one tick, and passes
    // the plan's ends by its stopping distance; it arrives where the plan ends, a little later.
    check(text("%.0f ticks/s: told where the plan's walk stops and turns, the command does not "
               "pass the plan's ends (%.3f cm)",
               1.0 / tick, shaped.most_past),
          shaped.most_past <= 1e-9);
    check(text("%.0f ticks/s: not told, it passes them by its stopping distances at most (%.2f "
               "cm), the wheel still at its height (%.2f cm off)",
               1.0 / tick, blind.most_past, blind.most_height_off),
          blind.most_past > 0.5 && blind.most_past <= 45.0 * 45.0 / (2.0 * 250.0) + 1e-6 &&
              blind.most_height_off < 0.5 * plain.most_height_off &&
              blind.most_hip_ask <= 0.5 * kHipMaxAccel + 1e-6);
    check(text("%.0f ticks/s: both arrive where the plan ends (%.3f and %.3f cm; the wheel %.3f "
               "and %.3f)",
               1.0 / tick, plain.end_command, shaped.end_command, plain.end_wheel,
               shaped.end_wheel),
          abs(plain.end_command) < 0.01 && abs(shaped.end_command) < 0.01 &&
              abs(plain.end_wheel) < 0.05 && abs(shaped.end_wheel) < 0.05);
    check(text("%.0f ticks/s: the shaped walk is home within 0.35 s of the plain one (%.2f s "
               "against %.2f s)",
               1.0 / tick, shaped.settled_at, plain.settled_at),
          shaped.settled_at < plain.settled_at + 0.35);
  }
  // The plan's mean about a place: the plan's own along a straight stretch, inside a corner by a
  // quarter of the half width times the change of slope, never outside the plan's range.
  {
    auto mean = [](double at, double half) {
      return rammp::curb::mean_about([](double s) { return plan_at(s); }, at, half, 0.005);
    };
    check("along a straight stretch the mean is the plan's own",
          nearly_equal(mean(0.75, 0.1), plan_at(0.75), 1e-9) &&
              nearly_equal(mean(0.2, 0.1), 0.0, 1e-12));
    check(text("about the corner where the walk turns back (30 cm/s aft to 45 ahead) it lies "
               "inside it by 0.1 x 75 / 4 (%.4f cm)",
               mean(1.0, 0.1) - plan_at(1.0)),
          nearly_equal(mean(1.0, 0.1) - plan_at(1.0), 0.1 * 75.0 / 4.0, 1e-6));
    check("no width: the plan's own",
          mean(1.0, 0.0) == plan_at(1.0) && mean(1.0, -1.0) == plan_at(1.0));
    double least = 0.0, most = -100.0;
    for (int k = 0; k <= 300; ++k) {
      const double x = mean(0.01 * k, 0.1);
      least = min(least, x);
      most = max(most, x);
    }
    check(text("the mean stays within what the plan spans (%.3f .. %.3f of -15 .. 0 cm)", least,
               most),
          least >= -15.0 - 1e-9 && most <= 1e-9);
  }
  // Read so, the command need not fall behind the plan at each corner to keep the hips within their
  // means.
  for (const double tick : {0.0625, 1.0 / 30.0}) {
    const Run shaped = walk(tick, 0.5);
    const Run rounded = walk(tick, 0.5, /*see_stop=*/true, /*smooth_seconds=*/0.1);
    note(text(
        "%.0f ticks/s: the plan read as its mean over 0.1 s either side: the command %.2f cm off "
        "the plan at most (%.2f read as planned), the plan as read %.2f cm off its own, the wheel "
        "%.2f cm off its height, hips asked %.1f rad/s^2, settled at %.2f s (%.2f s)",
        1.0 / tick, rounded.most_behind, shaped.most_behind, rounded.most_off_plan,
        rounded.most_height_off, rounded.most_hip_ask, rounded.settled_at, shaped.settled_at));
    check(text("%.0f ticks/s: rounded, the command stays nearer the plan (%.2f cm against %.2f)",
               1.0 / tick, rounded.most_behind, shaped.most_behind),
          rounded.most_behind < 0.6 * shaped.most_behind);
    check(text("%.0f ticks/s: ...the hips still within half their motors' acceleration (%.1f "
               "rad/s^2), the wheel at its height (%.2f cm off)",
               1.0 / tick, rounded.most_hip_ask, rounded.most_height_off),
          rounded.most_hip_ask <= 0.5 * kHipMaxAccel + 1e-6 && rounded.most_height_off < 0.3);
    check(text("%.0f ticks/s: ...and it is home no later than the plan read as planned (%.2f s "
               "against %.2f s)",
               1.0 / tick, rounded.settled_at, shaped.settled_at),
          rounded.settled_at <= shaped.settled_at + 0.02);
  }
  // A walk the hips can follow as planned is left as it is: slow enough, the shaped command is the
  // plan's.
  {
    // (The same plan at a tenth of the speeds: 3 and 4.5 cm/s, turned in one tick: 7.5 cm/s in a
    // sixteenth of a second is 120 cm/s^2, under the 250.)
    const rammp::curb::ExecLeg l = leg();
    const double accel = rammp::curb::hip_walk_accel_cm_s2(l, 0.5);
    double cmd = 0.0, rate = 0.0, was = 0.0, most = 0.0;
    for (int k = 0; k < 40; ++k) {
      const double target = 0.1 * plan_at(0.0625 * k);
      rammp::curb::shaped_step(cmd, rate, was, target, 50.0 * 0.0625, accel, 0.0625);
      was = target;
      most = max(most, abs(cmd - target));
    }
    check(text("a walk within the hips' means is followed as planned (%.4f cm off at most)", most),
          most < 0.3);
  }
}

TEST_CASE("Curb.Executor.CommandStopsOnItsTarget") {
  // A height command goes to where it is sent and stops there, however slow the ticks: planned as
  // if there were none, it went a centimetre past at 16 a second and came back.
  for (const double fps : {15.0, 16.0, 30.0, 60.0, 240.0}) {
    for (const double target : {0.3, 2.0, 7.7, 20.0}) {
      constexpr double speed = 30.0, accel = 250.0;
      const double dt = 1.0 / fps;
      double at = 0.0, rate = 0.0, past = 0.0, hardest = 0.0, time = 0.0;
      while (time < 5.0 && !(at == target && rate == 0.0)) {
        const double was = rate;
        track_trapezoid(at, rate, target, speed, accel, dt);
        past = max(past, at - target);
        hardest = max(hardest, abs(rate - was) / dt);
        time += dt;
      }
      const std::string what = text("%.1f cm at %.0f a second", target, fps);
      check(text("%s: not past it (%.3f cm)", what, past), past < 1e-9);
      // (The last tick both stops short of the target and is on it.)
      check(text("%s: no harder than told (%.0f)", what, hardest), hardest <= 2.02 * accel);
      const double ideal = target >= speed * speed / accel ? target / speed + speed / accel
                                                           : 2.0 * sqrt(target / accel);
      check(text("%s: there in %.3f s, %.3f at the least", what, time, ideal),
            time < ideal + 4.0 * dt);
    }
  }
}
