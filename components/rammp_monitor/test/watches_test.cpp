// Tests for what is watched while a robot crosses a curb: the time a condition has held, the base
// against a planned attitude, the terrain against the one detected, the margin, a leg, a lifted
// wheel's rim, a landing wheel that presses, readings that are lost, a chassis that runs away, and
// what takes too long -- each fed made-up numbers.

#include <algorithm>
#include <functional>
#include <utility>
#include <vector>

#include "check.hpp"

#include "rammp_math/math.hpp"
#include "rammp_monitor/terrain_check.hpp"
#include "rammp_monitor/watches.hpp"
#include "rammp_support/text.hpp"

using namespace rammp;
using namespace rammp::test;
using namespace rammp::monitor;

namespace {
constexpr double kDt = 0.01;

/** A chassis' total tilt (deg): pitch and roll each the elevation of an axis of it. */
double inclination(const Vec2d &deg) {
  return rad_to_deg(atan(length(Vec2d(tan(deg_to_rad(deg.x())), tan(deg_to_rad(deg.y()))))));
}

/** A chassis' up axis, from the elevations of its forward and +Y axes. */
Vec3d up_axis(const Vec2d &deg) {
  const Vec3d x(cos(deg_to_rad(deg.x())), 0.0, sin(deg_to_rad(deg.x())));
  const Vec3d y(0.0, cos(deg_to_rad(deg.y())), sin(deg_to_rad(deg.y())));
  return unit(cross(x, y));
}

/** The tick (from 1) at which a watch first says it; 0: not within a thousand. */
template <typename Tick> double first(Verdict what, const Tick &tick) {
  for (int k = 1; k <= 1000; ++k) {
    if (tick() == what) {
      return k;
    }
  }
  return 0;
}

/** As many ticks of kDt as last this long; their sum may take one more. */
double ticks_of(double seconds) { return seconds / kDt; }
} // namespace

TEST_CASE("Monitor.Persist") {
  // True once the condition has held the time asked, without a break; any
  // break starts it again.
  Persist p;
  int ticks = 0;
  while (!p.tick(true, 0.01, 0.25) && ticks < 1000) {
    ++ticks;
  }
  check_equal("held 0.25 s at 0.01 s a tick: true on the 25th", ticks + 1, 25);
  check_not("a break: false", p.tick(false, 0.01, 0.25));
  check_equal("a break: from 0 again", p.seconds, 0.0);
  check_not("after the break, not yet", p.tick(true, 0.2, 0.25));
  check("held long enough again", p.tick(true, 0.06, 0.25));
  // However slow the ticks: of a fault, once is none, twice is. What is not one comes with the tick
  // it has been so for long enough.
  for (const double dt : {1.0 / 240.0, 1.0 / 60.0, 1.0 / 20.0, 1.0 / 16.0, 0.3}) {
    p.reset();
    check_equal(text("one reading at %.3f s a tick", dt), p.tick(true, dt, kTerrainMismatchSeconds),
                dt >= kTerrainMismatchSeconds);
    p.reset();
    check_not(text("one off at %.3f s a tick", dt),
              p.tick_fault(true, dt, kTerrainMismatchSeconds));
    if (dt > 0.04) {
      check(text("two at %.3f s", dt), p.tick_fault(true, dt, kTerrainMismatchSeconds));
    }
  }
}

TEST_CASE("Monitor.AttitudeError") {
  // Against a level plan the error is the base's inclination; against itself 0; between two
  // attitudes the angle between the planes the chassis lies in -- the one its up axes make.
  for (const Vec2d &a : {Vec2d(4.0, 0.0), Vec2d(0.0, -3.0), Vec2d(3.0, 3.0), Vec2d(-2.5, 1.5)}) {
    check(text("(%+.1f, %+.1f) against level: its inclination", a.x(), a.y()),
          nearly_equal(attitude_error_deg(a, Vec2d{}), inclination(a), 1e-6));
    check(text("(%+.1f, %+.1f) against itself: 0", a.x(), a.y()), attitude_error_deg(a, a) < 1e-6);
  }
  struct Case {
    Vec2d measured;
    Vec2d planned;
  };
  for (const Case &c :
       {Case{Vec2d(3.0, 1.0), Vec2d(-1.0, 0.5)}, Case{Vec2d(0.0, 4.5), Vec2d(2.0, 2.0)},
        Case{Vec2d(-3.5, -2.0), Vec2d(1.25, 2.5)}}) {
    const double want =
        rad_to_deg(acos(clamp(dot(up_axis(c.measured), up_axis(c.planned)), -1.0, 1.0)));
    const double got = attitude_error_deg(c.measured, c.planned);
    check(text("(%+.2f, %+.2f) against (%+.2f, %+.2f): %.4f deg, their up axes %.4f",
               c.measured.x(), c.measured.y(), c.planned.x(), c.planned.y(), got, want),
          nearly_equal(got, want, 1e-4));
    check("either way round", nearly_equal(got, attitude_error_deg(c.planned, c.measured), 1e-9));
  }
}

TEST_CASE("Monitor.MarginWatch") {
  // Over the floor: carry on. Under it: hold, until back over it by kMarginReleaseCm. Under
  // kMarginFaultCm for kMarginFaultSeconds: fault, not before.
  MarginWatch w;
  const double live = 1.5;
  check("3 cm: ok", w.tick(3.0, live, 0.01) == Verdict::OK);
  check("1.4 cm: hold", w.tick(1.4, live, 0.01) == Verdict::HOLD);
  check("1.6 cm: still holding (under the release)", w.tick(1.6, live, 0.01) == Verdict::HOLD);
  check("1.8 cm: over the release, ok", w.tick(1.8, live, 0.01) == Verdict::OK);
  int ticks = 0;
  while (w.tick(0.3, live, 0.01) != Verdict::FAULT && ticks < 100) {
    ++ticks;
  }
  check(text("0.3 cm: a fault after %d ticks of 0.01 s (%.2f s)", ticks + 1, kMarginFaultSeconds),
        ticks + 1 >= round_to_int(kMarginFaultSeconds / 0.01) &&
            ticks + 1 <= round_to_int(kMarginFaultSeconds / 0.01) + 1);
  MarginWatch v;
  v.tick(0.3, live, 0.05);
  check("a dip under 0.5 for less than the fault time: a hold, no fault",
        v.tick(1.0, live, 0.05) == Verdict::HOLD);
}

TEST_CASE("Monitor.PressWatch") {
  // A landing leg going down with its wheel: not pressing. Its wheel held still while the leg goes
  // on down (lifting the robot): pressing, at the end of a window. A leg standing still, or one
  // going down less than kPressLegCm over a window, or a wheel moving more than kPressWheelCm: not.
  const double dt = 0.01;
  auto run = [dt](double wheel_rate, double leg_rate, double seconds, double jitter = 0.0) {
    PressWatch w;
    int presses = 0;
    double first_at = -1.0;
    for (int k = 0; k * dt <= seconds + 1e-9; ++k) {
      const double t = k * dt;
      const double wiggle = (k % 2 == 0 ? 1.0 : -1.0) * jitter;
      if (w.tick(100.0 + wheel_rate * t + wiggle, -5.0 + leg_rate * t, dt)) {
        first_at = first_at < 0.0 ? t : first_at;
        ++presses;
      }
    }
    return std::pair<int, double>(presses, first_at);
  };
  const std::pair<int, double> down = run(-20.0, -20.0, 1.0);
  check_equal("wheel and leg going down together (20 cm/s): never pressing", down.first, 0);
  const std::pair<int, double> press = run(0.0, -2.0, 1.0, 0.05);
  check(
      text("the wheel still (0.05 cm jitter), its leg going down 2 cm/s: pressing, first at %.2f s",
           press.second),
      press.first >= 2 && press.second >= kPressWindowSeconds - 1e-9 &&
          press.second <= kPressWindowSeconds + 2.0 * dt + 1e-9);
  check_equal("the wheel still, its leg still: not pressing", run(0.0, 0.0, 1.0).first, 0);
  check_equal("the wheel still, its leg going down 1 cm/s (0.3 cm a window): not pressing",
              run(0.0, -1.0, 1.0).first, 0);
  check_equal("the wheel going down 1 cm/s, its leg 3 cm/s: not pressing",
              run(-1.0, -3.0, 1.0).first, 0);
  check_equal("the wheel still, its leg going up (the robot settling onto it): not pressing",
              run(0.0, 2.0, 1.0).first, 0);
}

TEST_CASE("Monitor.RunawayWatch") {
  // The runaway watch, as a robot being braked to rest has it (both ways armed): braked from 30
  // cm/s at 60 or 120 cm/s^2, the chassis following its command 0.15 s behind -- never. The command
  // at rest but the chassis rolling on at 30 cm/s (its driven wheels not holding it): running away,
  // within a second and a half. Rolling back at 8 cm/s: within a tick or two of kRunawaySeconds; at
  // 4 cm/s (under kRollBackCmS), or with the way back not armed: never. A roll back broken for a
  // tick starts again.
  const double dt = 1.0 / 60.0;
  struct Run {
    Runaway found = Runaway::NONE;
    double at = -1.0;
  };
  auto run = [dt](const std::function<double(double)> &command,
                  const std::function<double(double, double, double)> &measured, double seconds,
                  bool ahead, bool back) {
    Run r;
    double followed = command(0.0), runaway = 0.0, chassis = command(0.0);
    for (int k = 1; k * dt <= seconds + 1e-9; ++k) {
      const double t = k * dt;
      const double cmd = command(t);
      chassis = measured(t, cmd, chassis);
      const Runaway found = runaway_step(followed, runaway, cmd, chassis, ahead, back, dt);
      if (found != Runaway::NONE && r.found == Runaway::NONE) {
        r.found = found;
        r.at = t;
      }
    }
    return r;
  };
  auto brake = [](double decel) {
    return [decel](double t) { return max(0.0, 30.0 - decel * t); };
  };
  auto follows = [dt](double, double cmd, double was) {
    return was + (cmd - was) * min(1.0, dt / 0.15);
  };
  check_equal("braked at 60 cm/s^2, the chassis following: never",
              static_cast<int>(run(brake(60.0), follows, 3.0, true, true).found), 0);
  check_equal("braked at 120 cm/s^2, the chassis following: never",
              static_cast<int>(run(brake(120.0), follows, 3.0, true, true).found), 0);
  const Run away = run(brake(60.0), [](double, double, double) { return 30.0; }, 3.0, true, true);
  check(text("the chassis rolling on at 30 cm/s as the command falls to 0: running away, at %.2f s",
             away.at),
        away.found == Runaway::AHEAD && away.at > kRunawaySeconds && away.at <= 1.5);
  auto rest = [](double) { return 0.0; };
  const Run back = run(rest, [](double, double, double) { return -8.0; }, 2.0, true, true);
  check(text("rolling back at 8 cm/s: rolling back, at %.3f s", back.at),
        back.found == Runaway::BACK && back.at > kRunawaySeconds &&
            back.at <= kRunawaySeconds + 2.0 * dt + 1e-9);
  check_equal(
      "rolling back at 4 cm/s (under RollBackCmS): never",
      static_cast<int>(run(
                           rest, [](double, double, double) { return -4.0; }, 2.0, true, true)
                           .found),
      0);
  check_equal(
      "rolling back at 8 cm/s, the way back not armed: never",
      static_cast<int>(run(
                           rest, [](double, double, double) { return -8.0; }, 2.0, true, false)
                           .found),
      0);
  // Back at 8 cm/s for 0.3 s, a tick at rest, then back again: from the tick
  // at rest on.
  const Run broken = run(
      rest, [dt](double t, double, double) { return abs(t - 0.3) < 0.5 * dt ? 0.0 : -8.0; }, 2.0,
      true, true);
  check(text("a roll back broken for a tick at 0.3 s: counted again from there, at %.3f s",
             broken.at),
        broken.found == Runaway::BACK && broken.at > 0.3 + kRunawaySeconds);
}

TEST_CASE("Monitor.RunawayWatch.Arms") {
  // Which ways are looked at is the caller's; and a chassis that lags its command as a drive does
  // (here 0.3 s behind one that stops at once from 1 m/s) does not run away.
  const auto after = [](double command, double measured, bool ahead, bool back) {
    double followed = command, seconds = 0.0;
    Runaway found = Runaway::NONE;
    for (int k = 0; k < 100 && found == Runaway::NONE; ++k) {
      found = runaway_step(followed, seconds, command, measured, ahead, back, kDt);
    }
    return found;
  };
  check("ahead", after(0.0, 30.0, true, false) == Runaway::AHEAD);
  check("ahead, not looked at", after(0.0, 30.0, false, true) == Runaway::NONE);
  check("back", after(0.0, -8.0, false, true) == Runaway::BACK);
  check("back, not looked at", after(0.0, -8.0, true, false) == Runaway::NONE);
  double followed = 100.0, seconds = 0.0, chassis = 100.0;
  bool ran = false;
  for (int k = 0; k < 300; ++k) {
    chassis *= 1.0 - kDt / 0.3;
    ran = ran || runaway_step(followed, seconds, 0.0, chassis, true, true, kDt) != Runaway::NONE;
  }
  check_not("stopped at once, and rolling out", ran);
}

TEST_CASE("Monitor.Reset") {
  // A watch that is reset remembers nothing: a tick short of a fault, then as if it were the first.
  const auto fresh = [](auto watch, auto tick, int short_of) {
    for (int k = 0; k < short_of; ++k) {
      tick(watch);
    }
    watch.reset();
    return first(Verdict::FAULT, [&] { return tick(watch); });
  };
  const auto attitude = [](AttitudeWatch &w) { return w.tick(9.0, 9.0, 4.0, kDt); };
  const auto margin = [](MarginWatch &w) { return w.tick(0.1, 1.5, kDt); };
  const auto leg = [](LegWatch &w) { return w.tick(9.0, kDt); };
  const auto swing = [](SwingWatch &w) { return w.tick(0.0, kDt); };
  const auto reading = [](ReadingWatch &w) { return w.tick(true, kDt); };
  check_equal("attitude", fresh(AttitudeWatch(), attitude, 20), ticks_of(0.25), 1.0);
  check_equal("margin", fresh(MarginWatch(), margin, 7), ticks_of(0.1), 1.0);
  check_equal("leg", fresh(LegWatch(), leg, 80), ticks_of(1.0), 1.0);
  check_equal("swing", fresh(SwingWatch(), swing, 40), ticks_of(0.5), 1.0);
  check_equal("reading", fresh(ReadingWatch(), reading, 7), ticks_of(0.1), 1.0);
  AttitudeWatch slow;
  first(Verdict::SLOW, [&] { return slow.tick(3.0, 3.0, 4.0, kDt); });
  slow.reset();
  check("no longer slow, nor about to be", slow.tick(3.0, 3.0, 4.0, 0.06) == Verdict::OK);
  MarginWatch held;
  held.tick(1.0, 1.5, kDt);
  held.reset();
  check("no longer held", held.tick(1.6, 1.5, kDt) == Verdict::OK);
  PressWatch press;
  press.tick(0.0, 0.0, kDt);
  press.tick(0.0, 0.0, 0.29);
  press.reset();
  check_not("no window half done", press.tick(0.0, -1.0, 0.02));
}

TEST_CASE("Monitor.AttitudeWatch") {
  // 4 deg stops it, after kAttitudeFaultSeconds; 2 deg, filtered, slows it, after
  // kAttitudeSlowSeconds, until it is kAttitudeReleaseDeg under them.
  const double fault = 4.0;
  AttitudeWatch w;
  check_equal("4.1 deg: a fault",
              first(Verdict::FAULT, [&] { return w.tick(4.1, 0.0, fault, kDt); }), ticks_of(0.25),
              1.0);
  w.reset();
  check_equal("3.9 deg: none", first(Verdict::FAULT, [&] { return w.tick(3.9, 1.9, fault, kDt); }),
              0);
  check_not("... nor slower: what slows is filtered", w.slow);
  check_equal("2.1 deg, filtered: slower",
              first(Verdict::SLOW, [&] { return w.tick(2.1, 2.1, fault, kDt); }), ticks_of(0.1),
              1.0);
  check("back to 1.8: slower still", w.tick(1.8, 1.8, fault, kDt) == Verdict::SLOW);
  check("1.7: on", w.tick(1.7, 1.7, fault, kDt) == Verdict::OK);
  check("2.1 again: not at once", w.tick(2.1, 2.1, fault, kDt) == Verdict::OK);
  w.reset();
  check_equal("4.1 the other way: a fault too",
              first(Verdict::FAULT, [&] { return w.tick(-4.1, 0.0, fault, kDt); }), ticks_of(0.25),
              1.0);
  w.reset();
  check_equal("... and slower", first(Verdict::SLOW, [&] { return w.tick(0.0, -2.1, fault, kDt); }),
              ticks_of(0.1), 1.0);
  check_equal("let go again at", AttitudeWatch::release_deg(4.0), 1.75);
  check_equal("... for less", AttitudeWatch::release_deg(0.6), 0.05);
  // A robot that may be off by little: it is let go again all the same.
  w.reset();
  check("0.4 deg allowed, 0.3 off: slower",
        first(Verdict::SLOW, [&] { return w.tick(0.3, 0.3, 0.4, kDt); }) > 0);
  check("level again: on", w.tick(0.0, 0.0, 0.4, kDt) == Verdict::OK);
}

TEST_CASE("Monitor.TerrainWatch") {
  // 2 cm allowed, and what traces are good to: over it for kTerrainMismatchSeconds, a fault, either
  // way off.
  TerrainCheck c;
  TerrainWatch w;
  const auto faults_at = [&](double off, bool any = true) {
    c.worst_cm = off;
    c.any = any;
    w.reset();
    return first(Verdict::FAULT, [&] { return w.tick(c, 2.0, kDt); });
  };
  check_equal("2.2 cm higher", faults_at(2.2), ticks_of(0.05), 1.0);
  check_equal("2.2 cm lower", faults_at(-2.2), ticks_of(0.05), 1.0);
  check_equal("2.05 cm: what they are good to", faults_at(2.05), 0.0);
  check_equal("no trace on either surface", faults_at(9.0, false), 0.0);
  check_equal("a height that is no number", faults_at(nan_reading<double>()), ticks_of(0.05), 1.0);
}

TEST_CASE("Monitor.LegWatch") {
  LegWatch w;
  check_equal("3.1 cm off: a fault", first(Verdict::FAULT, [&] { return w.tick(3.1, kDt); }),
              ticks_of(1.0), 1.0);
  w.reset();
  check_equal("2.9: none", first(Verdict::FAULT, [&] { return w.tick(2.9, kDt); }), 0);
  check_equal("3.1 the other way: a fault too",
              first(Verdict::FAULT, [&] { return w.tick(-3.1, kDt); }), ticks_of(1.0), 1.0);
}

TEST_CASE("Monitor.SwingWatch") {
  SwingWatch w;
  check("0.4 cm over it: stop at once", w.tick(0.4, kDt) == Verdict::HOLD);
  check("0.6: on", w.tick(0.6, kDt) == Verdict::OK);
  check_equal("into it for good: a fault", first(Verdict::FAULT, [&] { return w.tick(-1.0, kDt); }),
              ticks_of(0.5), 1.0);
  w.reset();
  check("nothing under it",
        w.tick(rim_gap(0, Vec3d{}, 9.0, Vec2d(1.0, 0.0), 5.0, {}), kDt) == Verdict::OK);
}

TEST_CASE("Monitor.ReadingWatch") {
  // Two lost are ridden out however long the ticks, a third is not; short ones for
  // kUnmeasuredSeconds. One in ten lost is what is forgotten as fast.
  for (const double dt : {0.01, 1.0 / 60.0, 0.05, 1.0}) {
    ReadingWatch w;
    check(text("ticks of %.3f s: the first", dt), w.tick(true, dt) == Verdict::OK && w.losing);
    check("the second", w.tick(true, dt) == Verdict::OK);
    const double more = first(Verdict::FAULT, [&] { return w.tick(true, dt); });
    // (No tick counts for more than 0.04 s: hence three.)
    check_equal("a fault", more + 2.0, 0.1 / min(dt, 0.04), 1.0);
  }
  const auto one_in = [](int n) {
    ReadingWatch w;
    int k = 0;
    return first(Verdict::FAULT, [&] { return w.tick(k++ % n == 0, 1.0 / 60.0); });
  };
  check("one in five: a fault in the end", one_in(5) > 0);
  check_equal("one in twenty: none", one_in(20), 0.0);
  ReadingWatch w;
  w.tick(true, 0.01);
  check("nothing lost any more", w.tick(false, 0.01) == Verdict::OK && w.losing);
  check("... and forgotten", w.tick(false, 0.2) == Verdict::OK && !w.losing);
}

TEST_CASE("Monitor.Overdue") {
  check_not("0.5 s of work in 2.5", is_overdue(2.5, 0.5));
  check("in 2.6", is_overdue(2.6, 0.5));
  check_not("with 0.3 s to spare", is_overdue(2.6, 0.5, 0.3));
}

TEST_CASE("Monitor.NoNumber") {
  // What is no number is past every limit, never fine; and a tick whose length is none lasts none.
  const double nan = nan_reading<double>();
  const double inf = infinite_reading<double>();
  AttitudeWatch attitude;
  check("an attitude",
        first(Verdict::FAULT, [&] { return attitude.tick(nan, 0.0, 4.0, kDt); }) > 0);
  attitude.reset();
  check("a filtered one",
        first(Verdict::SLOW, [&] { return attitude.tick(0.0, nan, 4.0, kDt); }) > 0);
  check("... which does not come right by itself",
        attitude.tick(0.0, nan, 4.0, kDt) == Verdict::SLOW);
  MarginWatch margin;
  check("a margin holds", margin.tick(nan, 1.5, kDt) == Verdict::HOLD);
  check("... and faults", first(Verdict::FAULT, [&] { return margin.tick(nan, 1.5, kDt); }) > 0);
  LegWatch leg;
  check("a leg", first(Verdict::FAULT, [&] { return leg.tick(nan, kDt); }) > 0);
  SwingWatch swing;
  check("a rim", swing.tick(nan, kDt) == Verdict::HOLD);
  check("... and in the end", first(Verdict::FAULT, [&] { return swing.tick(nan, kDt); }) > 0);
  check("... of a wheel over a height that is none",
        swing.tick(rim_gap(0, Vec3d(0.0, 0.0, 20.0), 9.0, Vec2d(1.0, 0.0), 5.0,
                           std::vector<TerrainProbe>{{.leg = 0, .z = nan, .hit = true}}),
                   0.0) != Verdict::OK);
  double followed = 0.0, seconds = 0.0;
  Runaway found = Runaway::NONE;
  for (int k = 0; k < 100 && found == Runaway::NONE; ++k) {
    found = runaway_step(followed, seconds, 0.0, nan, true, true, kDt);
  }
  check("a speed", found != Runaway::NONE);
  // A command that was none does not make a robot that follows run away ever after.
  followed = nan;
  seconds = 0.0;
  found = Runaway::NONE;
  for (int k = 0; k < 300 && found == Runaway::NONE; ++k) {
    found = runaway_step(followed, seconds, 20.0, 20.0, true, true, kDt);
  }
  check("a command that was none, once", found == Runaway::NONE && is_finite(followed));
  seconds = nan;
  for (int k = 0; k < 100 && found == Runaway::NONE; ++k) {
    found = runaway_step(followed, seconds, 0.0, 60.0, true, true, kDt);
  }
  check("a time that was none", found == Runaway::AHEAD);
  PressWatch press;
  press.tick(0.0, 0.0, kDt);
  press.tick(nan, 0.0, kDt);
  int presses = 0;
  for (int k = 0; k < 29; ++k) {
    presses += press.tick(0.0, -0.1 * k, kDt) ? 1 : 0;
  }
  check_equal("a wheel's height: its window begins again", presses, 0);
  press.reset();
  press.tick(0.0, 0.0, kDt);
  for (int k = 0; k < 12; ++k) {
    presses += press.tick(0.0, -0.1 * k, nan) ? 1 : 0;
  }
  check("... and a tick of no known length counts for some", presses > 0);
  ReadingWatch reading;
  check("a tick of no length, something lost: as long as one can count",
        reading.tick(true, nan) == Verdict::OK && reading.tick(true, nan) == Verdict::OK &&
            reading.tick(true, nan) == Verdict::FAULT);
  // A reading that is none, on its way through what makes an error or a margin of it.
  for (const Vec2d &none :
       {Vec2d(nan, 0.0), Vec2d(0.0, nan), Vec2d(nan, nan), Vec2d(inf, 0.0), Vec2d(0.0, -inf)}) {
    const double measured = attitude_error_deg(none, Vec2d{});
    const double planned = attitude_error_deg(Vec2d{}, none);
    attitude.reset();
    check("a pitch or a roll",
          first(Verdict::FAULT, [&] { return attitude.tick(measured, measured, 4.0, kDt); }) > 0);
    attitude.reset();
    check("a planned one",
          first(Verdict::FAULT, [&] { return attitude.tick(planned, planned, 4.0, kDt); }) > 0);
  }
  // A limit that is none.
  attitude.reset();
  check("no attitude to keep within",
        first(Verdict::FAULT, [&] { return attitude.tick(0.0, 0.0, nan, kDt); }) > 0);
  margin.reset();
  check("no margin to keep", margin.tick(9.0, nan, kDt) == Verdict::HOLD);
  check("... which it does not come out of", margin.tick(9.0, nan, kDt) == Verdict::HOLD);
  TerrainCheck fine;
  fine.any = true;
  TerrainWatch terrain;
  check("no terrain to be within",
        first(Verdict::FAULT, [&] { return terrain.tick(fine, nan, kDt); }) > 0);
  check("no time planned", is_overdue(0.1, nan) && is_overdue(nan, 0.1));
  // A tick of no length anyone knows counts for some; for one that went back, none.
  Persist p;
  p.tick(true, 0.1, 1.0);
  p.tick(true, nan, 1.0);
  check_equal("a tick of no known length", p.seconds, 0.1 + kUnknownTickSeconds);
  p.tick(true, -5.0, 1.0);
  check_equal("one back in time", p.seconds, 0.1 + kUnknownTickSeconds);
}

TEST_CASE("Monitor.TheWorstOfThem") {
  // Verdicts are in order: what several say together is the greatest.
  check("fault, hold, slow, on", Verdict::FAULT > Verdict::HOLD && Verdict::HOLD > Verdict::SLOW &&
                                     Verdict::SLOW > Verdict::OK);
  check("the greatest", std::max({Verdict::OK, Verdict::HOLD, Verdict::SLOW}) == Verdict::HOLD);
}
