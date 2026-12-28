// Tests for the per-wheel crossing's runtime checks:
// the time a condition has held, the base against a planned attitude, the
// terrain monitor's look at the traces ahead of and under each wheel, a lifted
// wheel's rim over the traced terrain, the live margin's watch, and the
// runaway watch that has a robot its driven wheels do not hold braked at once
// -- each fed made-up numbers on a made-up terrain.

#include <functional>
#include <limits>
#include <utility>
#include <vector>

#include "check.hpp"

#include "rammp_curb/executor.hpp"
#include "rammp_curb/robot_model.hpp"
#include "rammp_curb/run_stats.hpp"
#include "rammp_curb/safety.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/text.hpp"

using namespace rammp;
using namespace rammp::test;
using namespace rammp::curb;

namespace {
/**
 * A made-up curb: the near surface at height 0 sloping near_grad, an edge square to +X at x = 100,
 * the far surface Step above it there sloping far_grad, Depth deep.
 */
Terrain safety_terrain(double step, double depth, const Vec2d &near_grad = Vec2d{},
                       const Vec2d &far_grad = Vec2d{}) {
  Terrain t;
  t.valid = true;
  t.edge_normal = Vec2d(1.0, 0.0);
  t.edge_direction = Vec2d(0.0, 1.0);
  t.near_side.origin = Vec3d{};
  t.near_side.gradient = near_grad;
  t.edge_point = Vec3d(100.0, 0.0, t.near_side.height_at(Vec2d(100.0, 0.0)));
  t.far_side.origin = Vec3d(100.0, 0.0, t.edge_point.z() + step);
  t.far_side.gradient = far_grad;
  t.step_height_cm = static_cast<float>(step);
  t.far_depth_cm = static_cast<float>(depth);
  t.far_depth_observed = true;
  return t;
}

rammp::curb::TerrainProbe probe(int leg, double x, double y, double z, bool hit = true) {
  rammp::curb::TerrainProbe p;
  p.leg = leg;
  p.xy = Vec2d(x, y);
  p.z = z;
  p.hit = hit;
  p.above_z = z + 40.0;
  p.below_z = z - 60.0;
  return p;
}
} // namespace

TEST_CASE("Curb.Safety.Persist") {
  // True once the condition has held the time asked, without a break; any
  // break starts it again.
  rammp::curb::Persist p;
  int ticks = 0;
  while (!p.tick(true, 0.01, 0.25) && ticks < 1000) {
    ++ticks;
  }
  check_equal("held 0.25 s at 0.01 s a tick: true on the 25th", ticks + 1, 25);
  check_not("a break: false", p.tick(false, 0.01, 0.25));
  check_equal("a break: from 0 again", p.seconds, 0.0);
  check_not("after the break, not yet", p.tick(true, 0.2, 0.25));
  check("held long enough again", p.tick(true, 0.06, 0.25));
}

TEST_CASE("Curb.Safety.AttitudeError") {
  // Against a level plan the error is the base's inclination; against itself 0; between two
  // attitudes the angle between the planes the chassis lies in -- the one its up axes make, checked
  // against chassis frames.
  using rammp::curb::attitude_error_deg;
  for (const Vec2d &a : {Vec2d(4.0, 0.0), Vec2d(0.0, -3.0), Vec2d(3.0, 3.0), Vec2d(-2.5, 1.5)}) {
    check(text("(%+.1f, %+.1f) against level: its inclination", a.x(), a.y()),
          nearly_equal(attitude_error_deg(a, Vec2d{}), rammp::curb::inclination_deg(a.x(), a.y()),
                       1e-6));
    check(text("(%+.1f, %+.1f) against itself: 0", a.x(), a.y()), attitude_error_deg(a, a) < 1e-6);
  }
  struct Case {
    Vec2d measured;
    Vec2d planned;
  };
  for (const Case &c :
       {Case{Vec2d(3.0, 1.0), Vec2d(-1.0, 0.5)}, Case{Vec2d(0.0, 4.5), Vec2d(2.0, 2.0)},
        Case{Vec2d(-3.5, -2.0), Vec2d(1.25, 2.5)}}) {
    const rammp::curb::ChassisFrame fm =
        rammp::curb::chassis_frame_from(Vec3d(1.0, 0.0, 0.0), deg_to_rad(c.measured.x()),
                                        deg_to_rad(c.measured.y()), Vec3d{}, Vec3d{});
    const rammp::curb::ChassisFrame fp =
        rammp::curb::chassis_frame_from(Vec3d(1.0, 0.0, 0.0), deg_to_rad(c.planned.x()),
                                        deg_to_rad(c.planned.y()), Vec3d{}, Vec3d{});
    const double want = rad_to_deg(acos(clamp(dot(fm.z, fp.z), -1.0, 1.0)));
    const double got = attitude_error_deg(c.measured, c.planned);
    check(text("(%+.2f, %+.2f) against (%+.2f, %+.2f): %.4f deg, the frames' up axes %.4f",
               c.measured.x(), c.measured.y(), c.planned.x(), c.planned.y(), got, want),
          nearly_equal(got, want, 1e-4));
    check("either way round", nearly_equal(got, attitude_error_deg(c.planned, c.measured), 1e-9));
  }
}

TEST_CASE("Curb.Safety.OnBump") {
  using rammp::curb::TerrainProbe;
  // Two wheels on the far surface, 4 deg of slope along the edge, each traced under it and 10, 20
  // and 30 cm ahead: the ground there so far (cm) over the surface as it was detected.
  const Terrain t = safety_terrain(12.0, 300.0, Vec2d{}, Vec2d(0.0, -tan(deg_to_rad(4.0))));
  const auto on = [&](const std::vector<double> &off, int plane = 1, int hit = 8) {
    std::vector<TerrainProbe> p;
    for (int k = 0; k < count(off); ++k) {
      const Vec2d xy(130.0 + 10.0 * (k % 4), k < 4 ? -25.0 : 25.0);
      TerrainProbe one = probe(k / 4, xy.x(), xy.y(), t.far_side.height_at(xy) + off[k]);
      one.ahead_cm = 10.0 * (k % 4);
      one.hit = k < hit;
      p.push_back(one);
    }
    const rammp::curb::TerrainCheck c = rammp::curb::check_terrain(t, p, Vec2d{});
    return Vec2d(rammp::curb::is_on_bump(0, plane, t, p, c),
                 rammp::curb::is_on_bump(1, plane, t, p, c));
  };
  check_equal("on the surface: neither", on({0, 0, 0, 0, 0, 0, 0, 0}), Vec2d(0, 0));
  check_equal("the first on something 0.6 cm high: it", on({0.6, 0, 0, 0, 0, 0, 0, 0}),
              Vec2d(1, 0));
  check_equal("both, across a ridge", on({1.4, 1.4, 0, 0, 1.4, 0, 0, 0}), Vec2d(1, 1));
  check_equal("0.4 cm: no more than traces are off by", on({0.4, 0, 0, 0, 0, 0, 0, 0}),
              Vec2d(0, 0));
  check_equal("something ahead of it, not under it", on({0, 1.4, 1.4, 0, 0, 0, 0, 0}), Vec2d(0, 0));
  check_equal("in a hollow", on({-1.4, 0, 0, 0, 0, 0, 0, 0}), Vec2d(0, 0));
  check_equal("the whole surface 1 cm higher than detected: that is the surface",
              on({1, 1, 1, 1, 1, 1, 1, 1}), Vec2d(0, 0));
  check_equal("and on something on that", on({1.7, 1, 1, 1, 1, 1, 1, 1}), Vec2d(1, 0));
  check_equal("three traces say too little", on({1.4, 0, 0}), Vec2d(0, 0));
  check_equal("traces of the far surface say nothing of the near one",
              on({1.4, 0, 0, 0, 0, 0, 0, 0}, 0), Vec2d(0, 0));
}

TEST_CASE("Curb.Safety.CheckTerrain") {
  using rammp::curb::check_terrain;
  using rammp::curb::TerrainCheck;
  using rammp::curb::TerrainProbe;
  // A 12 cm curb, both surfaces sloping 4 deg in different ways, its far side
  // 80 cm deep.
  const double grad = tan(deg_to_rad(4.0));
  const Terrain t = safety_terrain(12.0, 80.0, Vec2d(grad, 0.0), Vec2d(0.0, -grad));
  auto on = [&](int leg, double x, double y, double off) {
    const Vec2d xy(x, y);
    const double z =
        (t.distance_past_edge(xy) >= 0.0 ? t.far_side : t.near_side).height_at(xy) + off;
    return probe(leg, x, y, z);
  };
  {
    // On the planes: nothing off; a probe per surface counted, the face band
    // and past the far depth left out.
    const std::vector<TerrainProbe> p = {on(0, 50.0, 10.0, 0.0),  on(1, 90.0, -20.0, 0.0),
                                         on(2, 98.0, 0.0, 6.0),   on(3, 103.0, 5.0, -4.0),
                                         on(4, 130.0, 15.0, 0.0), on(5, 179.0, 0.0, 9.0)};
    const TerrainCheck c = check_terrain(t, p, Vec2d{});
    check(text("on the planes: worst %.4f cm", c.worst_cm), abs(c.worst_cm) < 1e-9);
    check_equal("two probes on the near surface (one in the face band left out)", c.probes[0], 2);
    check_equal("one on the far (one in the band, one past its depth left out)", c.probes[1], 1);
  }
  {
    // The far surface 2.6 cm lower than detected: the worst, signed, its leg
    // and surface; the medians by surface.
    std::vector<TerrainProbe> p = {on(0, 60.0, 0.0, 0.1), on(1, 70.0, 5.0, -0.1),
                                   on(2, 110.0, 0.0, -2.6), on(3, 120.0, 10.0, -2.6),
                                   on(4, 140.0, -10.0, -2.6)};
    p[3].ahead_cm = 20.0;
    const TerrainCheck c = check_terrain(t, p, Vec2d{});
    check(text("the worst %.3f cm, leg %d, surface %d", c.worst_cm, c.worst_leg, c.worst_plane),
          nearly_equal(c.worst_cm, -2.6, 1e-6) && c.worst_plane == 1 && c.worst_leg >= 2);
    check(text("the near median %.3f", c.median_cm[0]), abs(c.median_cm[0]) < 1e-6);
    check(text("the far median %.3f", c.median_cm[1]), nearly_equal(c.median_cm[1], -2.6, 1e-6));
    // Against a far bias of -1.5 the same probes are 1.1 cm off.
    const TerrainCheck b = check_terrain(t, p, Vec2d(0.0, -1.5));
    check(text("against the bias: %.3f", b.worst_cm), nearly_equal(b.worst_cm, -1.1, 1e-6));
  }
  {
    // A ridge 2.5 cm high on the far surface under one probe: the worst, the
    // median of the rest not moved by one.
    const std::vector<TerrainProbe> p = {on(0, 110.0, 0.0, 0.0), on(1, 125.0, 0.0, 2.5),
                                         on(2, 140.0, 0.0, 0.0)};
    const TerrainCheck c = check_terrain(t, p, Vec2d{});
    check(text("the ridge: worst %+.2f from leg %d", c.worst_cm, c.worst_leg),
          nearly_equal(c.worst_cm, 2.5, 1e-6) && c.worst_leg == 1);
    check(text("the median %.2f", c.median_cm[1]), abs(c.median_cm[1]) < 1e-6);
  }
  {
    // A trace that hit nothing where its surface lies within the span traced: a drop at least down
    // to the span's bottom. One whose surface lies outside the span says nothing.
    TerrainProbe hole = on(0, 60.0, 0.0, 0.0);
    hole.hit = false;
    TerrainProbe far_side = on(1, 60.0, 30.0, 0.0);
    far_side.hit = false;
    far_side.above_z = far_side.z - 50.0;
    far_side.below_z = far_side.z - 100.0;
    const TerrainCheck c = check_terrain(t, std::vector<TerrainProbe>{hole, far_side}, Vec2d{});
    check(text("a drop: %.1f cm, leg %d", c.worst_cm, c.worst_leg),
          nearly_equal(c.worst_cm, -60.0, 1e-6) && c.worst_leg == 0);
    check_equal("the trace that could not have hit it left out", c.probes[0], 1);
  }
}

TEST_CASE("Curb.Safety.RimGap") {
  using rammp::curb::rim_gap;
  using rammp::curb::TerrainProbe;
  // A 10 cm wheel rolling along +X, 6 cm wide, its centre 12 cm over flat
  // ground at 0: 2 cm under its bottom.
  const Vec3d c(0.0, 0.0, 12.0);
  const Vec2d f(1.0, 0.0);
  const double r = 10.0;
  std::vector<TerrainProbe> p = {probe(3, -5.0, 0.0, 0.0), probe(3, 0.0, 0.0, 0.0),
                                 probe(3, 5.0, 0.0, 0.0)};
  check(text("flat ground: %.4f cm under its bottom", rim_gap(3, c, r, f, 6.0, p)),
        nearly_equal(rim_gap(3, c, r, f, 6.0, p), 2.0, 1e-9));
  // A step 8 cm up 5 cm ahead: the rim there is sqrt(100 - 25) under the
  // centre, 3.34 cm over the ground -- 4.66 cm into the step.
  p[2].z = 8.0;
  const double want = c.z() - sqrt(r * r - 25.0) - 8.0;
  check(text("a step ahead: %.4f against %.4f", rim_gap(3, c, r, f, 6.0, p), want),
        nearly_equal(rim_gap(3, c, r, f, 6.0, p), want, 1e-9));
  // Another leg's probes, ones off the tread or past the rim, do not count.
  std::vector<TerrainProbe> q = {probe(2, 0.0, 0.0, 11.0), probe(3, 0.0, 4.0, 11.0),
                                 probe(3, 10.0, 0.0, 11.0)};
  check_equal("nothing under it: the largest double", rim_gap(3, c, r, f, 6.0, q),
              std::numeric_limits<double>::max());
  // Turned 30 deg off the probes' line: a probe 5 cm along +X is 4.33 along
  // its rolling direction, 2.5 across -- inside a 6 cm tread.
  const Vec2d f30(cos(deg_to_rad(30.0)), sin(deg_to_rad(30.0)));
  std::vector<TerrainProbe> t30 = {probe(3, 5.0, 0.0, 4.0)};
  const double u = 5.0 * f30.x();
  check("turned 30 deg: the rim along its own rolling direction",
        nearly_equal(rim_gap(3, c, r, f30, 6.0, t30), c.z() - sqrt(r * r - u * u) - 4.0, 1e-9));
  check_equal("turned 30 deg on a 4 cm tread: off it", rim_gap(3, c, r, f30, 4.0, t30),
              std::numeric_limits<double>::max());
}

TEST_CASE("Curb.Safety.MarginWatch") {
  // Over the floor: carry on. Under it: hold, until back over it by kMarginReleaseCm. Under
  // kMarginFaultCm for kMarginFaultSeconds: fault, not before.
  using rammp::curb::MarginVerdict;
  rammp::curb::MarginWatch w;
  const double live = 1.5;
  check("3 cm: ok", w.tick(3.0, live, 0.01) == MarginVerdict::OK);
  check("1.4 cm: hold", w.tick(1.4, live, 0.01) == MarginVerdict::HOLD);
  check("1.6 cm: still holding (under the release)",
        w.tick(1.6, live, 0.01) == MarginVerdict::HOLD);
  check("1.8 cm: over the release, ok", w.tick(1.8, live, 0.01) == MarginVerdict::OK);
  int ticks = 0;
  while (w.tick(0.3, live, 0.01) != MarginVerdict::FAULT && ticks < 100) {
    ++ticks;
  }
  check(text("0.3 cm: a fault after %d ticks of 0.01 s (%.2f s)", ticks + 1,
             rammp::curb::kMarginFaultSeconds),
        ticks + 1 >= round_to_int(rammp::curb::kMarginFaultSeconds / 0.01) &&
            ticks + 1 <= round_to_int(rammp::curb::kMarginFaultSeconds / 0.01) + 1);
  rammp::curb::MarginWatch v;
  v.tick(0.3, live, 0.05);
  check("a dip under 0.5 for less than the fault time: a hold, no fault",
        v.tick(1.0, live, 0.05) == MarginVerdict::HOLD);
}

TEST_CASE("Curb.Safety.PressWatch") {
  // A landing leg going down with its wheel: not pressing. Its wheel held still while the leg goes
  // on down (lifting the robot): pressing, at the end of a window. A leg standing still, or one
  // going down less than kPressLegCm over a window, or a wheel moving more than kPressWheelCm: not.
  const double dt = 0.01;
  auto run = [dt](double wheel_rate, double leg_rate, double seconds, double jitter = 0.0) {
    rammp::curb::PressWatch w;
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
      press.first >= 2 && press.second >= rammp::curb::kPressWindowSeconds - 1e-9 &&
          press.second <= rammp::curb::kPressWindowSeconds + 2.0 * dt + 1e-9);
  check_equal("the wheel still, its leg still: not pressing", run(0.0, 0.0, 1.0).first, 0);
  check_equal("the wheel still, its leg going down 1 cm/s (0.3 cm a window): not pressing",
              run(0.0, -1.0, 1.0).first, 0);
  check_equal("the wheel going down 1 cm/s, its leg 3 cm/s: not pressing",
              run(-1.0, -3.0, 1.0).first, 0);
  check_equal("the wheel still, its leg going up (the robot settling onto it): not pressing",
              run(0.0, 2.0, 1.0).first, 0);
}

TEST_CASE("Curb.Safety.RunawayWatch") {
  // The runaway watch, as a robot being braked to rest has it (both ways armed): braked from 30
  // cm/s at 60 or 120 cm/s^2, the chassis following its command 0.15 s behind -- never. The command
  // at rest but the chassis rolling on at 30 cm/s (its driven wheels not holding it): running away,
  // within a second and a half. Rolling back at 8 cm/s: within a tick or two of kRunawaySeconds; at
  // 4 cm/s (under kRollBackCmS), or with the way back not armed: never. A roll back broken for a
  // tick starts again.
  const double dt = 1.0 / 60.0;
  struct Run {
    rammp::curb::Runaway found = rammp::curb::Runaway::NONE;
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
      const rammp::curb::Runaway found =
          rammp::curb::runaway_step(followed, runaway, cmd, chassis, ahead, back, dt);
      if (found != rammp::curb::Runaway::NONE && r.found == rammp::curb::Runaway::NONE) {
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
        away.found == rammp::curb::Runaway::AHEAD && away.at > rammp::curb::kRunawaySeconds &&
            away.at <= 1.5);
  auto rest = [](double) { return 0.0; };
  const Run back = run(rest, [](double, double, double) { return -8.0; }, 2.0, true, true);
  check(text("rolling back at 8 cm/s: rolling back, at %.3f s", back.at),
        back.found == rammp::curb::Runaway::BACK && back.at > rammp::curb::kRunawaySeconds &&
            back.at <= rammp::curb::kRunawaySeconds + 2.0 * dt + 1e-9);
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
        broken.found == rammp::curb::Runaway::BACK &&
            broken.at > 0.3 + rammp::curb::kRunawaySeconds);
}
