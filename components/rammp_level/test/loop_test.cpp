// Tests for the level assist's control pieces (rammp_level/loop.hpp).
//
// The attitude filter and the terrain estimate; the loop's terms, signs,
// deadband, freeze and back-calculation, alone and closed round a toy base;
// the correction's slew (plane rate, leg rate, soft zone); the wanted tilt's
// goal and its rate-and-acceleration limiter; the seat trim; the drive-speed
// cap; the rest detector; the divergence mark; the gate that lets the
// ground's attitude turn only as far as the robot has travelled; and the
// integral's own narrower band. Every number is made up -- the
// made-up six-wheeled robot of the curb's tests (corners 90 cm apart fore/aft
// and 50 across, the middle pair 54 across), on 9 cm wheels -- no robot's own.
//
// Beside each test is the one change to the implementation it must catch.

#include "check.hpp"

#include "rammp_level/allocate.hpp"
#include "rammp_level/loop.hpp"
#include "rammp_level/types.hpp"

using namespace rammp;
using namespace rammp::test;

namespace {
using namespace rammp::level;

void near(const std::string &what, Real actual, Real expected, Real tolerance) {
  check_equal(what, actual, expected, tolerance);
}

void near_both(const std::string &what, const Vec2 &actual, const Vec2 &expected, Real tolerance) {
  check_equal(what + " (pitch)", actual.x(), expected.x(), tolerance);
  check_equal(what + " (roll)", actual.y(), expected.y(), tolerance);
}

/** The made-up robot's wheels (chassis x, y): front, centre, rear, each side. */
const Vec2 kWheelXy[6] = {Vec2(45.0, -25.0), Vec2(45.0, 25.0),   Vec2(0.0, -27.0),
                          Vec2(0.0, 27.0),   Vec2(-45.0, -25.0), Vec2(-45.0, 25.0)};

/** The six legs, all standing, each with up_cm of travel above its baseline
 *  and down_cm below, and rate_cm_s of rate (0: not limited). */
std::vector<LegReach> six_legs(Real up_cm, Real down_cm, Real rate_cm_s) {
  std::vector<LegReach> out;
  for (const Vec2 &p : kWheelXy) {
    LegReach &l = out.emplace_back();
    l.xy = p;
    l.base_z = -30.0;
    l.measured_z = l.base_z;
    l.min_z = l.base_z - down_cm;
    l.max_z = l.base_z + up_cm;
    l.max_rate_cm_s = rate_cm_s;
    l.radius_cm = 9.0;
  }
  return out;
}

/** How a run of the toy base went (pitch only, deg). */
struct ToyRun {
  /** The base's pitch at the end, and its least and largest on the way. */
  Real final = 0.0;
  Real least = 0.0;
  Real most = 0.0;
  Vec2 integral = Vec2{};
};

/**
 * A toy base in pitch: the ground under it tilts by ground(t), the legs
 * take out what they have achieved, and what they have achieved follows
 * the loop's correction with a first-order lag (stepped at 1 ms; none for
 * lag_seconds 0). Gain is how much attitude a degree of achieved correction
 * really takes out, where the joints report a whole degree. The loop and
 * the terrain estimate run once a frame, the wanted attitude level.
 */
ToyRun run_toy(Real frame_seconds, Real seconds, const std::function<Real(Real)> &ground,
               Real lag_seconds, Real gain, const Tuning &tuning) {
  TerrainEstimate terrain;
  LevelLoop loop;
  ToyRun out;
  Real achieved = 0.0;
  Real time = 0.0;
  const int frames = static_cast<int>(rammp::round(seconds / frame_seconds));
  const int substeps = max(1, static_cast<int>(rammp::round(frame_seconds / 0.001)));
  for (int frame = 0; frame < frames; ++frame) {
    const Vec2 attitude(ground(time) - gain * achieved, 0.0);
    const Vec2 estimate =
        terrain.tick(attitude, Vec2(achieved, 0.0), frame_seconds, tuning.terrain_filter_seconds);
    const Vec2 correction =
        loop.tick(attitude, Vec2{}, estimate, frame_seconds, true, false, tuning);
    if (lag_seconds > 0.0) {
      const Real share = min(1.0, frame_seconds / substeps / lag_seconds);
      for (int sub = 0; sub < substeps; ++sub) {
        achieved += (correction.x() - achieved) * share;
      }
    } else {
      achieved = correction.x();
    }
    time += frame_seconds;
    const Real now = ground(time) - gain * achieved;
    out.final = now;
    out.least = frame == 0 ? now : min(out.least, now);
    out.most = frame == 0 ? now : max(out.most, now);
  }
  out.integral = loop.get_integral();
  return out;
}

/**
 * The speed scale after ten seconds of a robot driven with its stick
 * asking stick_cm_s: its speed is that times the scale as its drive has
 * answered it (the cap's own lag), and the ground turns under it at
 * turn_at_stick_deg_per_sec for that stick speed and in proportion at less.
 * In's speed_cm_s, ground_rate_deg_per_sec and ground_rate_known are filled here.
 */
Real driven_scale(SpeedScale &scale, SpeedCapInputs in, Real stick_cm_s,
                  const Vec2 &turn_at_stick_deg_per_sec, const Tuning &tuning) {
  const Real dt = 0.1;
  Real driven = scale.get();
  Real out = driven;
  for (int i = 0; i < 100; ++i) {
    driven += (scale.get() - driven) * min(1.0, dt / scale.cap.drive_lag_seconds);
    in.speed_cm_s = stick_cm_s * driven;
    in.ground_rate_deg_per_sec = turn_at_stick_deg_per_sec * driven;
    in.ground_rate_known = true;
    out = scale.tick(in, dt, tuning);
  }
  return out;
}

/** The speed scale after ten seconds of the same inputs. */
Real settled_scale(SpeedScale &scale, const SpeedCapInputs &in, const Tuning &tuning) {
  Real out = scale.get();
  for (int i = 0; i < 100; ++i) {
    out = scale.tick(in, 0.1, tuning);
  }
  return out;
}

/** The speed cap told of an error and nothing else. */
SpeedCapInputs cap_error(Real error_deg, bool past_reach = false) {
  SpeedCapInputs in;
  in.error_deg = error_deg;
  in.past_reach = past_reach;
  return in;
}

/** The speed cap told of a slope under legs span_cm apart that turn the
 *  correction at legs_deg_per_sec. */
SpeedCapInputs cap_slope(Real slope_deg, Real span_cm, Real legs_deg_per_sec) {
  SpeedCapInputs in;
  in.slope_deg = slope_deg;
  in.span_cm = span_cm;
  in.legs_deg_per_sec = legs_deg_per_sec;
  return in;
}

/** The speed cap as it was before it led the drive down and left a steady
 *  slope alone: slowing all along a slope for its end, a fall straight to
 *  its target, no word on how steadily the drive is asked. For the checks
 *  of the terms' own forms, which those would otherwise shape. */
SpeedScale plain_cap(bool slope_end) {
  SpeedScale scale;
  scale.cap.slope_end = slope_end;
  scale.cap.lead_cm_s = 0.0;
  scale.cap.lead_share = 0.0;
  scale.cap.overspeed_gain = 0.0;
  scale.cap.fall_seconds = 0.0;
  scale.cap.steady_ask_cm_s2 = 1.0e9;
  scale.cap.unsteady_ask_cm_s2 = 2.0e9;
  scale.cap.steady_speed_cm_s2 = 1.0e9;
  scale.cap.unsteady_speed_cm_s2 = 2.0e9;
  return scale;
}

/** Ticks of a base at rest with the given error; returns the last answer. */
bool rest_for(Quiet &quiet, int ticks, Real error_deg, const Tuning &tuning) {
  bool out = quiet.is_quiet();
  for (int i = 0; i < ticks; ++i) {
    out = quiet.tick(0.0, error_deg, false, true, 0.1, tuning);
  }
  return out;
}
} // namespace

// ---- the filter and the terrain estimate ----

// Catches: the first reading blended in from zero; the share not dt / Seconds;
// a dt of 0 moving the value.
TEST_CASE("Level.Terrain.FilterIsTheCurbsForm") {
  AttitudeFilter filter;
  check_not("not seeded before a reading", filter.is_seeded());
  // Even with no time passing, a filter with nothing in it takes the reading.
  near_both("the first reading is taken whole", filter.tick(Vec2(3.0, -2.0), 0.0, 0.15),
            Vec2(3.0, -2.0), 1e-12);
  check("seeded after it", filter.is_seeded());
  near_both("a third of the gap in a third of the time constant",
            filter.tick(Vec2(6.0, 1.0), 0.05, 0.15), Vec2(4.0, -1.0), 1e-9);
  near_both("no time, no change", filter.tick(Vec2(60.0, 60.0), 0.0, 0.15), Vec2(4.0, -1.0), 1e-12);
  near_both("a step longer than the time constant takes the reading, no more",
            filter.tick(Vec2(5.0, 0.0), 1.0, 0.15), Vec2(5.0, 0.0), 1e-12);
  near_both("no time constant: the reading", filter.tick(Vec2(1.0, 2.0), 0.01, 0.0), Vec2(1.0, 2.0),
            1e-12);
  filter.reset();
  check_not("Reset forgets", filter.is_seeded());

  // The terrain estimate is the same filter on A + c_meas.
  TerrainEstimate terrain;
  terrain.seed(Vec2{});
  near_both("the ground steps 3 deg: a third of it after a third of the time "
            "constant",
            terrain.tick(Vec2(1.0, 0.0), Vec2(2.0, 0.0), 0.05, 0.15), Vec2(1.0, 0.0), 1e-9);
}

// Catches: the sign of c_meas (G = A - c_meas), or c_meas left out.
TEST_CASE("Level.Terrain.InvariantToCorrection") {
  // The same ground under whatever plane the legs hold: the base reads the
  // ground less the plane, and the estimate must not move.
  const Vec2 ground(5.0, -3.0);
  const Vec2 planes[] = {Vec2(0.0, 0.0), Vec2(5.0, -3.0), Vec2(2.0, 4.0), Vec2(-6.0, 1.5)};
  TerrainEstimate terrain;
  for (const Vec2 &plane : planes) {
    const Vec2 g = terrain.tick(ground - plane, plane, 0.02, 0.15);
    near_both(text("plane (%.1f, %.1f): the ground as it is", plane.x(), plane.y()), g, ground,
              1e-9);
  }
}

// Catches: the estimate built from the correction asked for (the loop's C)
// in place of the one handed in as achieved.
TEST_CASE("Level.Terrain.InvariantToSag") {
  // The legs are asked for a plane that grows, and give 70 % of it (sag, a
  // rate limit, a stop). The base reads the ground less what they gave.
  const Vec2 ground(4.0, 2.0);
  TerrainEstimate terrain;
  for (int i = 0; i <= 20; ++i) {
    const Vec2 asked = Vec2(4.0, 2.0) * (i / 20.0);
    const Vec2 given = asked * 0.7;
    const Vec2 g = terrain.tick(ground - given, given, 0.02, 0.15);
    near_both(text("tick %d: the ground, however far the legs are behind", i), g, ground, 1e-9);
  }
}

// Catches: measured_correction reading the baseline or a command where it
// should read measured_z, or letting a common height into the slopes.
TEST_CASE("Level.Terrain.UsesMeasuredNotCommanded") {
  // The legs were told (4, -2) and stand at (2.5, -1.5), all 0.7 cm low
  // besides. The estimate is fed from the legs as they measure.
  const Vec2 ground(3.0, -1.0);
  const Vec2 given(2.5, -1.5);
  std::vector<LegReach> legs = six_legs(20.0, 20.0, 0.0);
  for (LegReach &l : legs) {
    l.measured_z = l.base_z + plane_rise(l.xy, true, given) - 0.7;
  }
  const Vec2 achieved = measured_correction(legs);
  near_both("the correction the joints achieved", achieved, given, 1e-6);
  TerrainEstimate terrain;
  near_both("the ground, from the measured legs",
            terrain.tick(ground - given, achieved, 0.02, 0.15), ground, 1e-6);
}

// ---- the loop ----

// Catches: a term's sign or gain (Kp, Ki dt, Kff (G - W)); the integral's
// clamp; integrating with integrate false; a dt of 0 integrating.
TEST_CASE("Level.Loop.TermsAndSigns") {
  const Tuning tuning;
  {
    // 1.15 deg nose up of the wanted, 0.1 s: the error past the deadband
    // is 1.0, the integral 2 * 1.0 * 0.1, the proportional term 0.3. Roll
    // the other way.
    LevelLoop loop;
    const Vec2 c =
        loop.tick(Vec2(1.65, -0.85), Vec2(0.5, 0.3), Vec2(0.5, 0.3), 0.1, true, false, tuning);
    near_both("nose up, +Y down: Ki e dt + Kp e, each its own sign", c, Vec2(0.5, -0.5), 1e-9);
    near_both("the integral", loop.get_integral(), Vec2(0.2, -0.2), 1e-9);
    near_both("GetCorrection is what Tick returned", loop.get_correction(), c, 1e-12);
    near_both("no time: the last answer",
              loop.tick(Vec2(9.0, 9.0), Vec2{}, Vec2(5.0, 5.0), 0.0, true, false, tuning), c,
              1e-12);
    near_both("no time: the integral where it was", loop.get_integral(), Vec2(0.2, -0.2), 1e-12);
  }
  {
    // The feed-forward alone: on the wanted attitude, the correction is
    // the ground's tilt off the wanted one.
    LevelLoop loop;
    const Vec2 c =
        loop.tick(Vec2(1.0, 0.0), Vec2(1.0, 0.0), Vec2(5.0, -2.0), 0.1, true, false, tuning);
    near_both("Kff (G - W)", c, Vec2(4.0, -2.0), 1e-9);
    Tuning half;
    half.feed_forward_gain = 0.5;
    LevelLoop other;
    near_both("at half the gain",
              other.tick(Vec2(1.0, 0.0), Vec2(1.0, 0.0), Vec2(5.0, -2.0), 0.1, true, false, half),
              Vec2(2.0, -1.0), 1e-9);
  }
  {
    // A long error: the integral stops at its limit, per axis.
    LevelLoop loop;
    for (int i = 0; i < 200; ++i) {
      loop.tick(Vec2(4.0, -0.65), Vec2{}, Vec2{}, 0.1, true, false, tuning);
    }
    near("the integral at its limit", loop.get_integral().x(), 3.0, 1e-9);
    check("roll's integral at its own limit, the other way",
          nearly_equal(loop.get_integral().y(), -3.0, 1e-9));
  }
  {
    // Not allowed to integrate: the proportional term only.
    LevelLoop loop;
    const Vec2 c = loop.tick(Vec2(1.15, 0.0), Vec2{}, Vec2{}, 0.1, false, false, tuning);
    near("integrate false: Kp e alone", c.x(), 0.3, 1e-9);
    near("integrate false: no integral", loop.get_integral().x(), 0.0, 1e-12);
  }
}

// Catches: the deadband left out of the error (the integral then creeps on
// noise and the legs never rest).
TEST_CASE("Level.Loop.DeadbandHolds") {
  const Tuning tuning;
  LevelLoop loop;
  Vec2 c = Vec2{};
  for (int i = 0; i < 100; ++i) {
    c = loop.tick(Vec2(0.1, -0.14), Vec2{}, Vec2(2.0, 1.0), 0.02, true, false, tuning);
  }
  near_both("inside the band for 2 s: the feed-forward and nothing else", c, Vec2(2.0, 1.0), 1e-12);
  near_both("inside the band: no integral", loop.get_integral(), Vec2{}, 1e-12);
  c = loop.tick(Vec2(0.25, 0.0), Vec2{}, Vec2(2.0, 1.0), 0.1, true, false, tuning);
  near("0.1 deg past the band: only that 0.1 counts", c.x(), 2.0 + 2.0 * 0.1 * 0.1 + 0.3 * 0.1,
       1e-9);
}

// Catches: saturated ignored (the integral winds into a limit); and, for the
// unwind, the freeze applied to both directions or decided from the error
// in place of the last correction's sign.
TEST_CASE("Level.Loop.FreezesIntoSaturationUnwindsAtOnce") {
  const Tuning tuning;
  const Vec2 zero = Vec2{};
  LevelLoop loop;
  // One free tick: the correction is (0.5, -0.5), the integral (0.2, -0.2).
  loop.tick(Vec2(1.15, -1.15), zero, zero, 0.1, true, false, tuning);
  for (int i = 0; i < 10; ++i) {
    loop.tick(Vec2(1.15, -1.15), zero, zero, 0.1, true, true, tuning);
  }
  near_both("saturated, the error pushing further in: the integral stays", loop.get_integral(),
            Vec2(0.2, -0.2), 1e-9);

  // Roll's error turns round while pitch's does not: each axis by itself.
  loop.tick(Vec2(1.15, 1.15), zero, zero, 0.1, true, true, tuning);
  near_both("saturated: pitch still frozen, roll unwinding the same tick", loop.get_integral(),
            Vec2(0.2, 0.0), 1e-9);

  // Pitch's turns round: it comes back on that very tick...
  const Vec2 c = loop.tick(Vec2(-1.15, 0.0), zero, zero, 0.1, true, true, tuning);
  near("saturated, the error coming back: the integral unwinds at once", loop.get_integral().x(),
       0.0, 1e-9);
  near("... and the correction is now the other way", c.x(), -0.3, 1e-9);
  // ... and is then pushing into the other limit, so it freezes again.
  loop.tick(Vec2(-1.15, 0.0), zero, zero, 0.1, true, true, tuning);
  near("then frozen the other way", loop.get_integral().x(), 0.0, 1e-9);

  // An axis' own limit holds that axis and no other. Roll may give 2 deg
  // and the ground asks 5 of it: roll's integral does not wind against the
  // limit (which no allocation reports), while pitch's goes on trimming.
  {
    Tuning capped;
    capped.max_correction_deg = Vec2(15.0, 2.0);
    const Vec2 ground(0.0, 5.0);
    LevelLoop axis;
    for (int i = 0; i < 10; ++i) {
      axis.tick(Vec2(1.15, 1.15), zero, ground, 0.1, true, false, capped);
    }
    // The first tick finds no last correction, so roll takes that one step.
    near_both("roll past its limit: its integral stays, pitch's winds on", axis.get_integral(),
              Vec2(2.0, 0.2), 1e-9);
    axis.tick(Vec2(1.15, -1.15), zero, ground, 0.1, true, false, capped);
    near("... and comes back at once when the error turns", axis.get_integral().y(), 0.0, 1e-9);
  }
}

// Catches: the back-calculation's sign, the integral taken past zero to
// make up for what the feed-forward asked beyond a limit (it would hold the
// correction short when the limit lets go), or C_raw not re-made from the
// new integral; start_from putting the whole plane in the integral (the plane
// applied twice at a feed-forward gain of 1).
TEST_CASE("Level.Loop.BackCalculateAndStartFrom") {
  const Tuning tuning;
  const Vec2 zero = Vec2{};
  {
    // Asked 4.5 (4 of feed-forward, 0.2 of integral, 0.3 proportional).
    // Given 4.45: the 0.05 cut is the integral's to give up.
    LevelLoop loop;
    near("asked", loop.tick(Vec2(1.15, 0.0), zero, Vec2(4.0, 0.0), 0.1, true, false, tuning).x(),
         4.5, 1e-9);
    loop.back_calculate(Vec2(4.5, 0.0), Vec2(4.45, 0.0), tuning);
    near("the integral moved by given - asked", loop.get_integral().x(), 0.15, 1e-9);
    near("the correction is now what was given", loop.get_correction().x(), 4.45, 1e-9);
    // Given 3 of 4.45: more was cut than the integral asked for. It gives
    // up all it had and stops at zero; the rest was the feed-forward's.
    loop.back_calculate(Vec2(4.45, 0.0), Vec2(3.0, 0.0), tuning);
    near("never past zero", loop.get_integral().x(), 0.0, 1e-12);
    near("the correction: the other two terms alone", loop.get_correction().x(), 4.3, 1e-9);
    // With nothing held there is nothing to give up, either way.
    loop.back_calculate(Vec2(3.0, 0.0), Vec2(5.0, 0.0), tuning);
    near("nothing held, nothing moved", loop.get_integral().x(), 0.0, 1e-12);
  }
  {
    // Each axis by itself, and each sign: the integral is (-0.2, 0.2).
    LevelLoop loop;
    loop.tick(Vec2(-1.15, 1.15), zero, Vec2(-4.0, 4.0), 0.1, true, false, tuning);
    near_both("the integral to start with", loop.get_integral(), Vec2(-0.2, 0.2), 1e-9);
    // Pitch asked -4.5 and was given -4.4: it comes back 0.1 towards zero.
    // Roll was GIVEN more than asked (a cut the other way): it does not
    // grow to meet it.
    loop.back_calculate(Vec2(-4.5, 4.5), Vec2(-4.4, 4.8), tuning);
    near_both("towards zero only, per axis", loop.get_integral(), Vec2(-0.1, 0.2), 1e-9);
  }
  {
    // A plane already applied, picked up with no step.
    const Vec2 plane(3.0, -1.0);
    const Vec2 wanted(0.5, 0.2);
    const Vec2 ground(2.5, -0.3);
    LevelLoop loop;
    loop.start_from(plane, wanted, ground, tuning);
    near_both("the integral holds only what the feed-forward does not", loop.get_integral(),
              Vec2(1.0, -0.5), 1e-9);
    near_both("the correction is the plane at once", loop.get_correction(), plane, 1e-9);
    near_both("and the next tick, on the wanted attitude, asks the same plane",
              loop.tick(wanted, wanted, ground, 0.05, true, false, tuning), plane, 1e-9);

    // With no feed-forward the integral holds it all, as far as it may.
    Tuning no_feed;
    no_feed.feed_forward_gain = 0.0;
    loop.start_from(Vec2(2.0, -5.0), wanted, ground, no_feed);
    near_both("no feed-forward: the plane, within the integral's limit", loop.get_integral(),
              Vec2(2.0, -3.0), 1e-9);
  }
}

// Catches: the feed-forward's sign (the integral, capped at 3 deg, cannot
// then hold a 4 deg slope), or the correction's sense against the base.
TEST_CASE("Level.Loop.StepConverges") {
  const Tuning tuning;
  // The ground is suddenly 4 deg nose up, the legs follow with a 0.1 s lag.
  const ToyRun run = run_toy(1.0 / 60.0, 3.0, [](Real) { return 4.0; }, 0.1, 1.0, tuning);
  check(text("level to within the deadband after 3 s (%.3f deg)", run.final),
        abs(run.final) <= tuning.deadband_deg + 0.02);
  check(text("and never more than a degree past level (%.3f deg)", run.least), run.least > -1.0);
}

// Catches: with the feed-forward, its term dropped from C_raw; without, the
// integral's gain or its dt (the error on a ramp is exactly rate / Ki).
TEST_CASE("Level.Loop.RampErrorSmallWithFeedForwardRateOverKiWithout") {
  // The ground tilts at 1 deg/s for 6 s under legs with no lag. The band is
  // taken out so the figures are the loop's own.
  Tuning tuning;
  tuning.deadband_deg = 0.0;
  tuning.integral_max_deg = 20.0;
  const auto ground = [](Real t) { return 1.0 * t; };

  Tuning no_feed = tuning;
  no_feed.feed_forward_gain = 0.0;
  const ToyRun without = run_toy(1.0 / 60.0, 6.0, ground, 0.0, 1.0, no_feed);
  near("no feed-forward: the error on a ramp is its rate over Ki", without.final,
       1.0 / no_feed.integral_gain, 0.01);

  const ToyRun with = run_toy(1.0 / 60.0, 6.0, ground, 0.0, 1.0, tuning);
  check(text("feed-forward: no steady error (%.4f deg)", with.final), abs(with.final) < 0.01);
  check(text("feed-forward: never over 0.15 deg on the way (%.4f deg)", with.most),
        with.most < 0.15 && with.least > -0.15);
}

// Catches: the integral not accumulating (the proportional term alone leaves
// over 3 deg of a 4 deg slope when the legs give 15 % less than modelled).
TEST_CASE("Level.Loop.ModelErrorTrimmedByIntegral") {
  const auto ground = [](Real) { return 4.0; };
  {
    // The default law. Each degree the joints report takes out 0.85.
    const Tuning tuning;
    const ToyRun run = run_toy(1.0 / 60.0, 8.0, ground, 0.1, 0.85, tuning);
    check(text("feed-forward and trim: the residual under the deadband (%.3f deg)", run.final),
          abs(run.final) <= tuning.deadband_deg + 0.01);
  }
  {
    // The configured fallback, integral only: it has to find all 4 / 0.85.
    Tuning tuning;
    tuning.feed_forward_gain = 0.0;
    tuning.integral_max_deg = 20.0;
    const ToyRun run = run_toy(1.0 / 60.0, 8.0, ground, 0.1, 0.85, tuning);
    check(text("integral only: the residual under the deadband (%.3f deg)", run.final),
          abs(run.final) <= tuning.deadband_deg + 0.01);
    check(text("integral only: the integral carries the correction (%.3f deg)", run.integral.x()),
          run.integral.x() > 4.0);
  }
}

// Catches: the integral stepped per tick and not per second (I += Ki e),
// which rings at either rate; anything that makes the answer depend on the
// frame rate.
TEST_CASE("Level.Loop.StableAt16And60Fps") {
  const Tuning tuning;
  const auto ground = [](Real) { return 5.0; };
  const ToyRun slow = run_toy(1.0 / 16.0, 6.0, ground, 0.1, 1.0, tuning);
  const ToyRun fast = run_toy(1.0 / 60.0, 6.0, ground, 0.1, 1.0, tuning);
  const ToyRun *runs[] = {&slow, &fast};
  for (const ToyRun *run : runs) {
    const char *which = run == &slow ? "16 fps" : "60 fps";
    check(text("%s: level to within the deadband after 6 s (%.3f deg)", which, run->final),
          abs(run->final) <= tuning.deadband_deg + 0.01);
    check(text("%s: at most a degree past level on the way (%.3f deg)", which, run->least),
          run->least > -1.0);
  }
  near("the two rates end in the same place", slow.final, fast.final, 0.01);
  near("and pass level by about as much", slow.least, fast.least, 0.25);
}

// Catches: the leg-rate cut applied leg by leg (the plane bends) or to one
// axis; the rate use reported after the cut and so never over 1; the deg/s
// cap applied per axis.
TEST_CASE("Level.Loop.RateLimitedByLegRate") {
  const Tuning tuning;
  const Vec2 zero = Vec2{};
  const Real dt = 0.1;
  Real use = -1.0;
  bool limited = false;
  {
    // Legs with no rate of their own: only the plane's 10 deg/s counts,
    // as a length over pitch and roll together.
    const std::vector<LegReach> legs = six_legs(20.0, 20.0, 0.0);
    const Vec2 c = slew_correction(legs, zero, Vec2(6.0, 8.0), dt, 10.0, tuning, use, limited);
    near_both("1 deg of the way, along the way", c, Vec2(0.6, 0.8), 1e-9);
    check("limited by the plane's rate", limited);
    near("no leg has a rate: no use", use, 0.0, 1e-12);
  }
  {
    // Legs at 2 cm/s: the same step would ask the busiest corner for
    // several times that.
    const std::vector<LegReach> legs = six_legs(20.0, 20.0, 2.0);
    const Vec2 whole(0.6, 0.8);
    Real busiest = 0.0;
    for (const LegReach &l : legs) {
      busiest = max(busiest, abs(plane_rise(l.xy, true, whole)));
    }
    const Vec2 c = slew_correction(legs, zero, Vec2(6.0, 8.0), dt, 10.0, tuning, use, limited);
    near("the use is measured before the cut, and passes 1", use, busiest / (dt * 2.0), 1e-6);
    check("(it does pass 1 here)", use > 3.0);
    check("limited", limited);
    near("the plane keeps its direction: rigid", c.x() * 0.8 - c.y() * 0.6, 0.0, 1e-9);
    Real moved = 0.0;
    for (const LegReach &l : legs) {
      moved = max(moved, abs(plane_rise(l.xy, true, c)));
    }
    near("the busiest leg moves 0.8 of its rate", moved, tuning.leg_rate_fraction * 2.0 * dt, 1e-4);

    // A step every leg can make is made whole.
    const Vec2 small = slew_correction(legs, zero, Vec2(0.05, 0.0), dt, 10.0, tuning, use, limited);
    near_both("a small step, whole", small, Vec2(0.05, 0.0), 1e-12);
    check_not("not limited", limited);
    near("its use", use, 45.0 * tan(deg_to_rad(0.05)) / (dt * 2.0), 1e-6);

    // No time: nothing moves.
    use = -1.0;
    limited = true;
    near_both(
        "no time: the plane it had",
        slew_correction(legs, Vec2(1.0, 2.0), Vec2(6.0, 8.0), 0.0, 10.0, tuning, use, limited),
        Vec2(1.0, 2.0), 1e-12);
    check_not("no time: not limited", limited);
    near("no time: no use", use, 0.0, 1e-12);
  }
}

// Catches: the taper applied to motion away from the limit, measured from the
// true stop and not the margin, or without its floor (the plane would stick
// at the limit, or meet it at full rate).
TEST_CASE("Level.Loop.SoftZoneTapers") {
  // The front legs can retract 1.5 cm, of which the margin keeps 0.5: their
  // limit is 1 cm up. Everything else has room to spare.
  const Tuning tuning;
  std::vector<LegReach> legs = six_legs(20.0, 20.0, 0.0);
  legs[0].max_z = legs[0].base_z + 1.5;
  legs[1].max_z = legs[1].base_z + 1.5;
  const Real dt = 0.1;
  Real use = 0.0;
  bool limited = false;
  {
    // From level, nose-up correction (the front legs retract): 1 cm to
    // go, half the soft zone, so 0.1 + 0.9 / 2 of the 1 deg step.
    const Vec2 c = slew_correction(legs, Vec2{}, Vec2(5.0, 0.0), dt, 10.0, tuning, use, limited);
    near_both("half way into the soft zone: 0.55 of the step", c, Vec2(0.55, 0.0), 1e-9);
    check("limited, by the plane's rate (5 deg asked, 1 deg a tick)", limited);
  }
  {
    // A step no rate cuts, tapered all the same: the taper is not a rate
    // limit, and must not read as one (the law holds its integral while
    // rate-limited, and the taper lasts the whole approach to a limit).
    const Vec2 c = slew_correction(legs, Vec2{}, Vec2(0.4, 0.0), dt, 10.0, tuning, use, limited);
    near_both("a small step in the soft zone: 0.55 of it", c, Vec2(0.22, 0.0), 1e-9);
    check_not("... and not reported as rate-limited", limited);
  }
  {
    // The other way the front legs extend and the rear ones have room.
    const Vec2 c = slew_correction(legs, Vec2{}, Vec2(-0.5, 0.0), dt, 10.0, tuning, use, limited);
    near_both("away from the limit: the whole step", c, Vec2(-0.5, 0.0), 1e-12);
    check_not("not limited", limited);
  }
  {
    // On the limit: a tenth, never nothing; and away from it freely.
    const Real on_limit_deg = rad_to_deg(atan(1.0 / 45.0));
    const Vec2 from(on_limit_deg, 0.0);
    const Vec2 in = slew_correction(legs, from, Vec2(5.0, 0.0), dt, 10.0, tuning, use, limited);
    near("on the limit: the floor, a tenth of the step", in.x() - on_limit_deg, 0.1, 1e-6);
    const Vec2 out =
        slew_correction(legs, from, Vec2(on_limit_deg - 0.5, 0.0), dt, 10.0, tuning, use, limited);
    near("on the limit, coming away: the whole step", out.x() - on_limit_deg, -0.5, 1e-9);
    check_not("coming away is not limited", limited);
  }
  {
    // A lifted leg near its stop slows nothing: it stops there quietly.
    legs[0].support = false;
    legs[1].support = false;
    const Vec2 c = slew_correction(legs, Vec2{}, Vec2(0.5, 0.0), dt, 10.0, tuning, use, limited);
    // (With the front pair lifted the standing legs' mean is no longer
    // zero, but they all have room, so the step is whole.)
    near_both("lifted legs do not taper the plane", c, Vec2(0.5, 0.0), 1e-12);
  }
}

// Catches: a large error that merely stays taken for a divergence (a
// correction held at its limit on a slope past it would fault for good), the
// evidence's sign turned (a working loop would fault and a backwards one
// not), the timer not starting again when the error comes back (a kick being
// taken out would fault), or not latching.
TEST_CASE("Level.Loop.DivergenceNeedsAnErrorThatStays") {
  const Tuning tuning; // 1.5 s
  const Vec2 zero = Vec2{};
  {
    // Wired backwards: the correction grows by 0.1 deg a tick and the
    // base goes with it, degree for degree.
    Divergence mark;
    for (int i = 0; i < 14; ++i) {
      mark.tick(4.0 + 0.1 * i, Vec2(4.0 + 0.1 * i, 0.0), Vec2(0.1 * i, 0.0), true, 0.1, tuning);
    }
    check_not("growing with the legs for 1.4 s: not yet", mark.has_diverged());
    check("for 1.5 s: diverged", mark.tick(5.4, Vec2(5.4, 0.0), Vec2(1.4, 0.0), true, 0.1, tuning));
    check("and it stays, whatever follows", mark.tick(0.0, zero, zero, false, 0.1, tuning));
    mark.reset();
    check_not("until Reset", mark.has_diverged());
  }
  {
    // The same, but it ran into a limit after 0.4 s and has stood there
    // since: the 0.4 deg it went with the legs is under the degree asked.
    // Then a second run of 0.7 deg makes it up.
    Divergence mark;
    for (int i = 0; i < 40; ++i) {
      const Real c = 0.1 * min(i, 4);
      mark.tick(4.0 + c, Vec2(4.0 + c, 0.0), Vec2(c, 0.0), true, 0.1, tuning);
    }
    check_not("under a degree with the legs: not a divergence, however long", mark.has_diverged());
    for (int i = 1; i <= 7; ++i) {
      const Real c = 0.4 + 0.1 * i;
      mark.tick(4.0 + c, Vec2(4.0 + c, 0.0), Vec2(c, 0.0), true, 0.1, tuning);
    }
    check("a degree with the legs, the timer long run: diverged", mark.has_diverged());
  }
  {
    // A correction held at its limit on a slope past it: the error grows
    // as the wanted attitude gives way, then stands. The legs never
    // move, so nothing says they are wired wrong.
    Divergence mark;
    for (int i = 0; i < 100; ++i) {
      mark.tick(min(3.5 + 0.1 * i, 6.0), Vec2(0.0, 9.0), Vec2(0.0, 6.0), true, 0.1, tuning);
    }
    check_not("large and steady with the legs still: not a divergence", mark.has_diverged());
  }
  {
    // Wired the right way and losing all the same (the ground turning
    // under it): the base moves AGAINST each move of the correction.
    Divergence mark;
    for (int i = 0; i < 40; ++i) {
      mark.tick(4.0 + 0.05 * i, Vec2(4.0 - 0.1 * i, 0.0), Vec2(0.1 * i, 0.0), true, 0.1, tuning);
    }
    check_not("the base moving against its correction: not a divergence", mark.has_diverged());
  }
  {
    // A roll runaway the other way round: the evidence is along the
    // correction's own direction, whatever its axis and sign.
    Divergence mark;
    for (int i = 0; i < 16; ++i) {
      mark.tick(4.0 + 0.1 * i, Vec2(0.0, -4.0 - 0.1 * i), Vec2(0.0, -0.1 * i), true, 0.1, tuning);
    }
    check("roll, negative: diverged", mark.has_diverged());
  }
  {
    // A kick being taken out: large for 3 s, but always coming back.
    Divergence mark;
    for (int i = 0; i < 30; ++i) {
      mark.tick(12.0 - 0.3 * i, Vec2(12.0 - 0.3 * i, 0.0), Vec2(0.3 * i, 0.0), true, 0.1, tuning);
    }
    check_not("an error on its way back is not a divergence", mark.has_diverged());
  }
  {
    // Going with the legs all the while, but the legs had no room on
    // some ticks: each of those ends the episode, evidence and all.
    Divergence mark;
    for (int i = 0; i < 100; ++i) {
      mark.tick(6.0, Vec2(0.1 * i, 0.0), Vec2(0.1 * i, 0.0), i % 10 != 0, 0.1, tuning);
    }
    check_not("ticks that do not count start it all again", mark.has_diverged());
    // Under the threshold it never counts.
    for (int i = 0; i < 100; ++i) {
      mark.tick(3.0, Vec2(0.1 * i, 0.0), Vec2(0.1 * i, 0.0), true, 0.1, tuning);
    }
    check_not("3 deg is not over 3 deg", mark.has_diverged());
    // No time passes: no count.
    for (int i = 0; i < 100; ++i) {
      mark.tick(6.0, Vec2(0.1 * i, 0.0), Vec2(0.1 * i, 0.0), true, 0.0, tuning);
    }
    check_not("no time, no count", mark.has_diverged());
  }
}

// ---- the wanted tilt ----

// Catches: the rate or the acceleration limited per axis (a diagonal move
// would then be 1.4 times too brisk), or the velocity set straight to the
// wanted one.
TEST_CASE("Level.TiltTarget.RateAndAccelBounded") {
  const Real max_rate = 3.0;
  const Real max_accel = 4.0;
  const Real frame_times[] = {1.0 / 16.0, 1.0 / 60.0};
  for (const Real dt : frame_times) {
    // A diagonal goal, moved somewhere else a second in.
    const Vec2 first(4.0, -3.0);
    const Vec2 second(-2.0, 2.0);
    TiltTarget target;
    target.reset(Vec2{});
    Real fastest = 0.0;
    Real briskest = 0.0;
    Real worst_step = 0.0;
    const int ticks = static_cast<int>(rammp::round(8.0 / dt));
    for (int i = 0; i < ticks; ++i) {
      const Vec2 was = target.get();
      const Vec2 rate_was = target.get_rate();
      const Vec2 now = target.tick(i * dt < 1.0 ? first : second, dt, max_rate, max_accel);
      fastest = max(fastest, length(target.get_rate()));
      briskest = max(briskest, length(target.get_rate() - rate_was) / dt);
      // What W moved by is its velocity: no step hides from the two limits.
      worst_step = max(worst_step, length((now - was) / dt));
    }
    const std::string at = text("%.0f fps: ", 1.0 / dt);
    check(at + text("never over 3 deg/s in total (%.6f)", fastest), fastest <= max_rate + 1e-9);
    check(at + text("W itself never steps faster (%.6f)", worst_step),
          worst_step <= max_rate + slack(1e-9));
    check(at + "and it does get up to its rate", fastest >= max_rate - slack(1e-6));
    check(at + text("never over 4 deg/s^2 in total (%.6f)", briskest),
          briskest <= max_accel + slack(1e-6, kCoarseAccel));
    check(at + "arrived on the second goal", target.has_arrived(second));
    near_both(at + "exactly on it", target.get(), second, 1e-12);
  }
}

// Catches: the continuous stopping speed sqrt(2 a d), which is a tick late
// and passes the goal; the goal never reached exactly.
TEST_CASE("Level.TiltTarget.NoOvershoot") {
  const Real frame_times[] = {0.1, 1.0 / 16.0, 1.0 / 60.0};
  for (const Real dt : frame_times) {
    // 6 deg off level, along a diagonal, back to level.
    const Vec2 start(4.8, -3.6);
    const Vec2 along = start / 6.0;
    TiltTarget target;
    target.reset(start);
    Real past = 0.0;
    Real aside = 0.0;
    Real arrived_at = -1.0;
    const int ticks = static_cast<int>(rammp::round(5.0 / dt));
    for (int i = 0; i < ticks; ++i) {
      const Vec2 w = target.tick(Vec2{}, dt, 3.0, 4.0);
      // How far past level along the line, and how far off the line.
      past = max(past, -(w.x() * along.x() + w.y() * along.y()));
      aside = max(aside, abs(w.x() * along.y() - w.y() * along.x()));
      if (arrived_at < 0.0 && target.has_arrived(Vec2{})) {
        arrived_at = (i + 1) * dt;
      }
    }
    const std::string at = text("%.0f fps: ", 1.0 / dt);
    check(at + text("never past the goal (%.9f deg)", past), past <= 1e-9);
    check(at + "along the straight line", aside <= slack(1e-9));
    near_both(at + "ends exactly on the goal", target.get(), Vec2{}, 1e-12);
    near_both(at + "at rest", target.get_rate(), Vec2{}, 1e-12);
    // 6 deg at 3 deg/s and 4 deg/s^2 is 2.75 s; whole ticks cost a little.
    check(at + text("in about 2.75 s (%.3f s)", arrived_at),
          arrived_at >= 2.75 - 1e-6 && arrived_at <= 2.75 + 8.0 * dt);
  }
}

// Catches: the first tick jumping (W leaving the measured attitude by more
// than the acceleration allows); the special cases of no limit; a dt of 0
// moving W.
TEST_CASE("Level.TiltTarget.StartsAtMeasured") {
  const Vec2 measured(5.0, -2.0);
  const Real dt = 1.0 / 60.0;
  {
    TiltTarget target;
    target.reset(measured);
    near_both("W is the measured attitude", target.get(), measured, 1e-12);
    near_both("no time: still there", target.tick(Vec2{}, 0.0, 3.0, 4.0), measured, 1e-12);
    const Vec2 w = target.tick(Vec2{}, dt, 3.0, 4.0);
    near("the first tick moves a Dt^2 of the way: from rest", length(w - measured), 4.0 * dt * dt,
         1e-9);
    check("towards level", w.x() < measured.x() && w.y() > measured.y());
    check_not("not arrived", target.has_arrived(Vec2{}));
    check("on its goal and still: arrived", TiltTarget().has_arrived(Vec2(0.01, 0.0)));
  }
  {
    // No acceleration limit: a pure rate limit.
    TiltTarget target;
    target.reset(Vec2(3.0, 4.0));
    near_both("rate only: 3 deg/s along the way from the first tick",
              target.tick(Vec2{}, 0.1, 3.0, 0.0), Vec2(3.0, 4.0) * (4.7 / 5.0), 1e-9);
    for (int i = 0; i < 30; ++i) {
      target.tick(Vec2{}, 0.1, 3.0, 0.0);
    }
    near_both("rate only: lands on the goal", target.get(), Vec2{}, 1e-12);
    check("rate only: arrived", target.has_arrived(Vec2{}));
  }
  {
    // No limit at all: there at once.
    TiltTarget target;
    target.reset(measured);
    near_both("no limits: the goal", target.tick(Vec2(1.0, 1.0), dt, 0.0, 0.0), Vec2(1.0, 1.0),
              1e-12);
    near_both("no limits: at rest", target.get_rate(), Vec2{}, 1e-12);
  }
}

// Catches: the goal not level when the legs can take the whole slope out (a
// share dropped, or the reference added twice).
TEST_CASE("Level.WantedTilt.ZeroInsideReach") {
  Tuning tuning;
  near_both("the whole share: level", wanted_tilt_goal_for_share(Vec2(6.0, -4.0), 1.0, tuning),
            Vec2{}, 1e-12);
  tuning.level_reference_deg = Vec2(1.0, -0.5);
  near_both("the whole share: the reference, where that is not level",
            wanted_tilt_goal_for_share(Vec2(6.0, -4.0), 1.0, tuning), Vec2(1.0, -0.5), 1e-12);
  near_both("ground at the reference: the reference at any share",
            wanted_tilt_goal_for_share(Vec2(1.0, -0.5), 0.0, tuning), Vec2(1.0, -0.5), 1e-12);

  // Through the legs: travel to spare, so the whole slope is in reach.
  const std::vector<LegReach> legs = six_legs(30.0, 30.0, 0.0);
  near_both("legs with travel to spare: the reference",
            wanted_tilt_goal(Vec2(6.0, -4.0), legs, std::span<const ClearancePoint>(), tuning),
            Vec2(1.0, -0.5), 1e-9);
}

// Catches: the excess not (1 - s0) of the ground's tilt, or not along it
// (say, the share applied to pitch only).
TEST_CASE("Level.WantedTilt.ExcessAlongGround") {
  Tuning tuning;
  near_both("three quarters in reach: a quarter kept, along the ground",
            wanted_tilt_goal_for_share(Vec2(8.0, -6.0), 0.75, tuning), Vec2(2.0, -1.5), 1e-12);
  tuning.level_reference_deg = Vec2(1.0, 0.0);
  near_both("measured off the reference", wanted_tilt_goal_for_share(Vec2(5.0, 2.0), 0.5, tuning),
            Vec2(3.0, 1.0), 1e-12);

  // A robot whose roll correction is capped keeps the roll it cannot take
  // out, even with all its travel: it does not want a level it cannot reach.
  Tuning capped;
  capped.max_correction_deg = Vec2(15.0, 2.0);
  near_both("roll capped at 2: 2 of 4 deg kept",
            wanted_tilt_goal_for_share(Vec2(3.0, 4.0), 1.0, capped), Vec2(0.0, 2.0), 1e-12);
}

// Catches: the cap left off, applied per axis (5 deg each way is 7 in all), or
// measured from level in place of the reference.
TEST_CASE("Level.WantedTilt.CappedAtMaxTilt") {
  const Tuning tuning; // 5 deg
  near_both("10 deg out of reach: 5 kept, along the ground",
            wanted_tilt_goal_for_share(Vec2(8.0, 6.0), 0.0, tuning), Vec2(4.0, 3.0), 1e-12);
  near_both("4 deg out of reach: all 4 kept",
            wanted_tilt_goal_for_share(Vec2(0.0, -4.0), 0.0, tuning), Vec2(0.0, -4.0), 1e-12);

  // Through the legs: no travel at all, so nothing is in reach.
  std::vector<LegReach> legs = six_legs(0.0, 0.0, 0.0);
  near_both("legs with no travel: the ground's tilt, capped",
            wanted_tilt_goal(Vec2(8.0, 6.0), legs, std::span<const ClearancePoint>(), tuning),
            Vec2(4.0, 3.0), 1e-9);

  Tuning off;
  off.level_reference_deg = Vec2(2.0, 0.0);
  near_both("the cap is off the reference", wanted_tilt_goal_for_share(Vec2(12.0, 0.0), 0.0, off),
            Vec2(7.0, 0.0), 1e-12);
}

// Catches: the goal made from anything the loop moves (W, C or A kept in a
// static or fed back), which is what would let the two chatter.
TEST_CASE("Level.WantedTilt.DoesNotDependOnW") {
  // The same ground and the same legs, asked again and again while the
  // wanted tilt chases the answer and the loop runs: the answer never moves.
  const Tuning tuning;
  const Vec2 ground(9.0, -3.0);
  const std::vector<LegReach> legs = six_legs(0.0, 0.0, 0.0);
  const Vec2 first = wanted_tilt_goal(ground, legs, std::span<const ClearancePoint>(), tuning);
  TiltTarget target;
  target.reset(ground);
  LevelLoop loop;
  Real moved = 0.0;
  for (int i = 0; i < 240; ++i) {
    const Vec2 goal = wanted_tilt_goal(ground, legs, std::span<const ClearancePoint>(), tuning);
    moved = max(moved, length(goal - first));
    const Vec2 w =
        target.tick(goal, 1.0 / 60.0, tuning.tilt_rate_deg_per_sec, tuning.tilt_accel_deg_per_sec2);
    loop.tick(ground, w, ground, 1.0 / 60.0, true, false, tuning);
  }
  check("the goal stands still while W and the loop move", moved == 0.0);
  check("and W comes to rest on it", target.has_arrived(first));
}

// ---- the seat trim ----

// Catches: the cover's sign (the seat pitching with the base), the deadband
// left out or as wide as it once was, the share left out of the trim or added
// with the wrong sign, and a cover that runs when told not to.
TEST_CASE("Level.SeatTrim.CancelsBasePitch") {
  const Tuning tuning;
  const Real dt = 1.0 / 60.0;
  const Real no_limit = 1.0e6;
  const Real errors[] = {3.0, -3.0};
  for (const Real error : errors) {
    // The base 3 deg off where it is wanted, nothing held in the seat.
    SeatTrim trim;
    for (int i = 0; i < 60; ++i) {
      trim.tick(0.0, error, true, -no_limit, no_limit, dt, tuning);
    }
    // The rider is left with the deadband, no more.
    near(text("base %.0f deg off: the seat the other way, less the deadband", error), trim.get(),
         -(error - sign(error) * kSeatTrimDeadbandDeg), 1e-9);
    near("base and trim together: the deadband", abs(error + trim.get()), kSeatTrimDeadbandDeg,
         1e-9);
    check("the deadband is a small one", kSeatTrimDeadbandDeg <= 0.1);

    // The same with 2 deg of the rider's wanted pitch held in the seat:
    // the share is added, whole and as it is.
    SeatTrim held;
    for (int i = 0; i < 60; ++i) {
      held.tick(2.0, error, true, -no_limit, no_limit, dt, tuning);
    }
    near("with a share: the share and the cover together", held.get(), 2.0 + trim.get(), 1e-9);

    // Told not to cover: the share alone, whatever the base does.
    SeatTrim bare;
    for (int i = 0; i < 60; ++i) {
      bare.tick(2.0, error, false, -no_limit, no_limit, dt, tuning);
    }
    near("not covering: the share alone", bare.get(), 2.0, 1e-12);
  }
  SeatTrim small;
  for (int i = 0; i < 60; ++i) {
    small.tick(0.0, 0.5 * kSeatTrimDeadbandDeg, true, -no_limit, no_limit, dt, tuning);
  }
  near("inside the deadband: no trim", small.get(), 0.0, 1e-12);
}

// Catches: the rate limit left off (the trim jumping to its target), the
// clamp at seat_trim_max_deg left off, the seat's own room not kept (either
// side), and "behind" not said while the rate holds the trim back.
TEST_CASE("Level.SeatTrim.RateAndClampHold") {
  const Tuning tuning; // 8 deg, 10 deg/s
  const Real dt = 1.0 / 60.0;
  const Real no_limit = 1.0e6;
  SeatTrim trim;
  Real fastest = 0.0;
  Real was = 0.0;
  bool behind_on_the_way = true;
  for (int i = 0; i < 120; ++i) {
    const Real now = trim.tick(0.0, 20.0, true, -no_limit, no_limit, dt, tuning);
    fastest = max(fastest, abs(now - was) / dt);
    behind_on_the_way = behind_on_the_way && (i >= 40 || trim.is_behind());
    was = now;
  }
  near("a base 20 deg off: the trim moves at its rate, no faster", fastest,
       tuning.seat_trim_rate_deg_per_sec, 1e-9);
  near("and stops at its limit", trim.get(), -tuning.seat_trim_max_deg, 1e-12);
  check("behind its target while the rate held it", behind_on_the_way);
  check_not("... and not once it is there", trim.is_behind());
  near("no time: the trim it had", trim.tick(0.0, 0.0, false, -no_limit, no_limit, 0.0, tuning),
       -tuning.seat_trim_max_deg, 1e-12);

  // A share past the limit is cut to it, the other way too.
  SeatTrim share;
  for (int i = 0; i < 120; ++i) {
    share.tick(20.0, 0.0, false, -no_limit, no_limit, dt, tuning);
  }
  near("a share of 20 deg: held at the limit", share.get(), tuning.seat_trim_max_deg, 1e-12);

  // The seat's own room, where that is the nearer: 1.5 deg down, 0.5 up.
  SeatTrim down;
  SeatTrim up;
  for (int i = 0; i < 120; ++i) {
    down.tick(0.0, 20.0, true, -1.5, 0.5, dt, tuning);
    up.tick(0.0, -20.0, true, -1.5, 0.5, dt, tuning);
  }
  near("the seat's own room, nose down", down.get(), -1.5, 1e-12);
  near("the seat's own room, nose up", up.get(), 0.5, 1e-12);
}

// Catches: the cover holding when the base is back where it is wanted or when
// it is told not to run, and a trim that does not start from nothing after
// Zero.
TEST_CASE("Level.SeatTrim.DecaysAsBaseLevels") {
  const Tuning tuning;
  const Real dt = 1.0 / 60.0;
  const Real no_limit = 1.0e6;
  const Real covered = 3.0 - kSeatTrimDeadbandDeg;
  {
    // The legs bring the base from 3 deg off to where it is wanted over a second.
    SeatTrim trim;
    for (int i = 0; i < 60; ++i) {
      trim.tick(0.0, 3.0, true, -no_limit, no_limit, dt, tuning);
    }
    Real largest = 0.0;
    for (int i = 0; i < 120; ++i) {
      const Real error = max(0.0, 3.0 - 3.0 * (i + 1) / 60.0);
      const Real now = trim.tick(0.0, error, true, -no_limit, no_limit, dt, tuning);
      // The cover goes as the error does: the two together are never
      // more than the deadband.
      largest = max(largest, abs(error + now));
    }
    near("base where it is wanted again: the cover is gone, exactly", trim.get(), 0.0, 1e-12);
    check(text("the rider within the deadband on the way (%.3f deg)", largest),
          largest <= kSeatTrimDeadbandDeg + slack(1e-9));
  }
  {
    // Told not to cover with the base still off: it runs out at its rate.
    SeatTrim trim;
    for (int i = 0; i < 60; ++i) {
      trim.tick(0.0, 3.0, true, -no_limit, no_limit, dt, tuning);
    }
    near("one tick of running out", trim.tick(0.0, 3.0, false, -no_limit, no_limit, dt, tuning),
         -covered + tuning.seat_trim_rate_deg_per_sec * dt, 1e-9);
    for (int i = 0; i < 30; ++i) {
      trim.tick(0.0, 3.0, false, -no_limit, no_limit, dt, tuning);
    }
    near("not covering: zero", trim.get(), 0.0, 1e-12);
    // The base has meanwhile gone to 3 deg off the other way: the cover
    // sets off against that at once.
    check("covering again: against the error as it now is",
          trim.tick(0.0, -3.0, true, -no_limit, no_limit, dt, tuning) > 0.0);
    for (int i = 0; i < 60; ++i) {
      trim.tick(0.0, -3.0, true, -no_limit, no_limit, dt, tuning);
    }
    // Folded into the seat's own command: zero with no motion, and from
    // there it is rate-limited as ever.
    trim.zero();
    near("Zero: zero", trim.get(), 0.0, 1e-12);
    near("after Zero: back out at its rate",
         trim.tick(0.0, -3.0, true, -no_limit, no_limit, dt, tuning),
         tuning.seat_trim_rate_deg_per_sec * dt, 1e-9);
  }
}

// ---- the speed cap ----

// Catches: a term multiplying the floor down (two floors make 0.06), or the
// floor taken as 0 when the tuning says 0: the rider must always be able to
// drive.
TEST_CASE("Level.SpeedScale.FloorNeverZero") {
  // Everything at its worst at once: far off, past reach, on a steep slope
  // over a short span with legs that hardly move, the ground spinning under
  // a robot at a run.
  SpeedCapInputs worst = cap_slope(30.0, 10.0, 0.1);
  worst.error_deg = 30.0;
  worst.past_reach = true;
  worst.ground_rate_deg_per_sec = Vec2(600.0, 800.0);
  worst.ground_rate_known = true;
  worst.speed_cm_s = 500.0;
  {
    const Tuning tuning;
    SpeedScale scale;
    Real least = 1.0;
    for (int i = 0; i < 300; ++i) {
      least = min(least, scale.tick(worst, 0.1, tuning));
    }
    near("every term at its worst: the floor, not under it", least, tuning.min_speed_scale, 1e-12);
  }
  {
    Tuning tuning;
    tuning.min_speed_scale = 0.0;
    SpeedScale scale;
    for (int i = 0; i < 300; ++i) {
      scale.tick(worst, 0.1, tuning);
    }
    check("a floor of 0 in the tuning still leaves a crawl", scale.get() > 0.0);
  }
}

// Catches: the error term's ends or slope (1 at 1 deg, the floor at 3), or
// past_reach not going to the floor outright.
TEST_CASE("Level.SpeedScale.ErrorRamp") {
  const Tuning tuning;
  const Real errors[] = {0.5, 1.0, 2.0, 2.5, 3.0, 9.0};
  const Real scales[] = {1.0, 1.0, 0.625, 0.4375, 0.25, 0.25};
  const int total = count(errors);
  for (int i = 0; i < total; ++i) {
    SpeedScale scale;
    near(text("%.1f deg of error", errors[i]), settled_scale(scale, cap_error(errors[i]), tuning),
         scales[i], 1e-9);
  }
  SpeedScale past;
  near("past reach: the floor, whatever the error",
       settled_scale(past, cap_error(0.0, true), tuning), tuning.min_speed_scale, 1e-9);
}

// Catches: a steady slope costing the rider speed with the term off (as the
// cap comes); and, switched on, the slope's-end term's form (the speed at
// which the ground would turn at what the legs can follow when the slope
// ends: Follow * span / slope), a robot slowed for standing on a slope, or
// for a speed its stick asks and it does not have; and anything that slows
// for how little reach is left (the cap is not told).
TEST_CASE("Level.SpeedScale.SlowsForTheSlopesEnd") {
  const Tuning tuning;
  const Vec2 still = Vec2{};
  // Legs that turn the correction at 10 deg/s could be asked 8; the ground
  // may turn at 6 (the cap's own most). 6 deg over legs 45 cm apart comes
  // back within 45 cm: 45 cm/s.
  const SpeedCapInputs six = cap_slope(6.0, 45.0, 10.0);
  {
    // The term is off as the cap comes: a steady slope the legs hold level
    // costs nothing, at any speed.
    SpeedScale scale;
    near("as it comes, 6 deg at 90 cm/s: full speed", driven_scale(scale, six, 90.0, still, tuning),
         1.0, 1e-12);
    near("as it comes, 12 deg at 600 cm/s: full speed",
         driven_scale(scale, cap_slope(12.0, 45.0, 10.0), 600.0, still, tuning), 1.0, 1e-12);
    near("... and no speed kept for a slope's end", scale.get_exit_speed_cm_s(), 0.0, 1e-12);
  }
  {
    SpeedScale scale = plain_cap(true);
    near("6 deg, the stick asking 45 cm/s: full speed",
         driven_scale(scale, six, 45.0, still, tuning), 1.0, 1e-9);
    near("... what the legs can follow", scale.get_follow_deg_per_sec(), 6.0, 1e-9);
    near("... the speed the slope's end can be taken at", scale.get_exit_speed_cm_s(), 45.0, 1e-9);
  }
  {
    SpeedScale scale = plain_cap(true);
    near("6 deg, the stick asking 90: half", driven_scale(scale, six, 90.0, still, tuning), 0.5,
         1e-6);
    near("... the speed the stick is taken to ask", scale.get_free_speed_cm_s(), 90.0, 1e-6);
    near("the stick let go to 45: full speed again", driven_scale(scale, six, 45.0, still, tuning),
         1.0, 1e-6);
  }
  {
    SpeedScale scale = plain_cap(true);
    near("6 deg, the stick asking 600: the floor", driven_scale(scale, six, 600.0, still, tuning),
         tuning.min_speed_scale, 1e-9);
  }
  {
    // Twice the slope is half the speed; twice the span twice it.
    SpeedScale steep = plain_cap(true), long_one = plain_cap(true);
    near("12 deg at 45: half",
         driven_scale(steep, cap_slope(12.0, 45.0, 10.0), 45.0, still, tuning), 0.5, 1e-6);
    near("12 deg over legs 90 cm apart, at 45: full speed",
         driven_scale(long_one, cap_slope(12.0, 90.0, 10.0), 45.0, still, tuning), 1.0, 1e-9);
  }
  {
    // Slower legs: 0.8 of 5 deg/s is 4, and 30 cm/s.
    SpeedScale slow = plain_cap(true), quick = plain_cap(true), no_rate = plain_cap(true);
    near("legs at 5 deg/s, 6 deg at 60: half",
         driven_scale(slow, cap_slope(6.0, 45.0, 5.0), 60.0, still, tuning), 0.5, 1e-6);
    // Legs however quick: the ground no faster than 6 deg/s all the same.
    near("legs at 100 deg/s, 6 deg at 90: half still",
         driven_scale(quick, cap_slope(6.0, 45.0, 100.0), 90.0, still, tuning), 0.5, 1e-6);
    near("legs of no known rate: the same",
         driven_scale(no_rate, cap_slope(6.0, 45.0, 0.0), 90.0, still, tuning), 0.5, 1e-6);
  }
  {
    // The slope begins to end. Half way through the break the slope left
    // is half -- and so is the way left to lose it in: the drive is not
    // let go into it. It keeps to the speed the whole slope's end is
    // taken at until the robot is a span and a half on.
    SpeedScale scale = plain_cap(true);
    driven_scale(scale, six, 90.0, still, tuning); // at half: 45 cm/s
    SpeedCapInputs ending = cap_slope(3.0, 45.0, 10.0);
    ending.speed_cm_s = 45.0;
    for (int i = 0; i < 10; ++i) {
      scale.tick(ending, 0.1, tuning);
    }
    near("a span on, half the slope gone: still the whole slope's speed",
         scale.get_exit_speed_cm_s(), 45.0, 1e-9);
    near("... and the drive still held to it", scale.get(), 0.5, 1e-6);
    for (int i = 0; i < 6; ++i) {
      scale.tick(ending, 0.1, tuning);
    }
    near("a span and a half on: the slope as it now is", scale.get_exit_speed_cm_s(), 90.0, 1e-9);
    check("... and the drive let go", scale.get() > 0.5);
    // A slope that steepens is taken at once.
    scale.tick(cap_slope(9.0, 45.0, 10.0), 0.1, tuning);
    near("steeper: at once", scale.get_exit_speed_cm_s(), 30.0, 1e-9);
  }
  {
    // Standing on the slope, and on level ground at any speed: nothing.
    SpeedScale standing = plain_cap(true), level = plain_cap(true), no_span = plain_cap(true);
    near("standing on 12 deg: full speed",
         driven_scale(standing, cap_slope(12.0, 45.0, 10.0), 0.0, still, tuning), 1.0, 1e-12);
    near("level ground at 600 cm/s: full speed",
         driven_scale(level, cap_slope(0.0, 45.0, 10.0), 600.0, still, tuning), 1.0, 1e-12);
    near("no span known: full speed",
         driven_scale(no_span, cap_slope(12.0, 0.0, 10.0), 600.0, still, tuning), 1.0, 1e-12);
  }
  {
    // A robot that is not getting the speed its stick asks (a drive at
    // its limit on the ramp) crawls at 20 cm/s whatever the scale: it is
    // not slowed for a speed it does not have.
    SpeedScale scale = plain_cap(true);
    SpeedCapInputs in = cap_slope(12.0, 45.0, 10.0);
    in.speed_cm_s = 20.0;
    near("12 deg at a crawl of 20 cm/s: full speed", settled_scale(scale, in, tuning), 1.0, 1e-12);
  }
}

// Catches: the turn term's form (the scale at which the ground would turn at
// what the legs can follow), it biting at or under that rate, a turn that is
// not the ground's counted, or one tick's reading taken whole (a noisy
// estimate would slow the drive).
TEST_CASE("Level.SpeedScale.SlowsForAGroundThatTurns") {
  const Tuning tuning;
  // Level ground that curves: no slope to end, legs at 10 deg/s (the ground
  // may turn at 6). The ground turns in proportion to the speed.
  const SpeedCapInputs curve = cap_slope(0.0, 45.0, 10.0);
  const Real at_stick[] = {3.0, 6.0, 12.0, 24.0, 240.0};
  const Real scales[] = {1.0, 1.0, 0.5, 0.25, 0.25};
  const int total = count(at_stick);
  for (int i = 0; i < total; ++i) {
    SpeedScale scale;
    near(text("the ground turning %.0f deg/s at the stick's speed", at_stick[i]),
         driven_scale(scale, curve, 60.0, Vec2(0.6, 0.8) * at_stick[i], tuning), scales[i], 1e-6);
  }
  {
    // A turn that is not the ground's (the estimate reseeded, a stance
    // being changed): not counted, and what was counted dies away.
    SpeedScale scale;
    SpeedCapInputs in = curve;
    in.ground_rate_deg_per_sec = Vec2(100.0, 0.0);
    in.ground_rate_known = false;
    near("a turn that is not the ground's: full speed", settled_scale(scale, in, tuning), 1.0,
         1e-12);
    near("... nothing kept of it", length(scale.get_turn_deg_per_sec()), 0.0, 1e-12);
  }
  {
    // One tick of 20 deg/s in a steady ground (a sensor's noise): it is
    // low-passed, and the drive is not slowed for it.
    SpeedScale scale;
    SpeedCapInputs in = curve;
    in.ground_rate_known = true;
    in.ground_rate_deg_per_sec = Vec2(20.0, 0.0);
    const Real once = scale.tick(in, 1.0 / 60.0, tuning);
    near("one tick of 20 deg/s: not slowed", once, 1.0, 1e-12);
    check("... a twelfth of it kept",
          scale.get_turn_deg_per_sec().x() > 1.0 && scale.get_turn_deg_per_sec().x() < 2.0);
  }
}

// Catches: the scale jumping to its target, the two rates swapped (slow to
// slow down, quick to speed up), or a cap that brakes a fast robot harder
// than the ground's estimate can see through.
TEST_CASE("Level.SpeedScale.FallsFastRisesSlow") {
  const Tuning tuning; // falls at 2 per s, rises at 0.5
  {
    SpeedScale scale = plain_cap(false);
    near("starts at full speed", scale.get(), 1.0, 1e-12);
    near("a large error: down 0.2 in 0.1 s", scale.tick(cap_error(9.0), 0.1, tuning), 0.8, 1e-9);
    near("and again", scale.tick(cap_error(9.0), 0.1, tuning), 0.6, 1e-9);
    near("no time: where it was", scale.tick(cap_error(0.0), 0.0, tuning), 0.6, 1e-12);
    near("the error gone: up 0.05 in 0.1 s", scale.tick(cap_error(0.0), 0.1, tuning), 0.65, 1e-9);
    near("Relax rises the same", scale.relax(0.1, tuning), 0.7, 1e-9);
    near("Relax with no time: where it was", scale.relax(0.0, tuning), 0.7, 1e-12);
    for (int i = 0; i < 100; ++i) {
      scale.relax(0.1, tuning);
    }
    near("Relax ends at 1, not over", scale.get(), 1.0, 1e-12);
  }
  {
    // At 300 cm/s a fall of 2 per s would brake at 600 cm/s^2: held to
    // 150, half a scale a second.
    SpeedScale scale = plain_cap(false);
    SpeedCapInputs in = cap_error(9.0);
    in.speed_cm_s = 300.0;
    near("a large error at 300 cm/s: down 0.05 in 0.1 s", scale.tick(in, 0.1, tuning), 0.95, 1e-9);
    scale.cap.brake_cm_s2 = 0.0;
    near("with no such limit: 0.2", scale.tick(in, 0.1, tuning), 0.75, 1e-9);
  }
}

// Catches: the legs' plane rate taken from a leg that does not carry the
// robot, without the fraction of a leg's rate the slew keeps to, along the
// wrong axis, or over the plane's own rate.
TEST_CASE("Level.Loop.PlaneRateOfTheStandingLegs") {
  Tuning tuning;
  tuning.max_correction_rate_deg_per_sec = 0.0; // the legs alone
  // All six standing at 4 cm/s: in pitch the corners, 45 cm from the middle,
  // are the busiest; in roll the centre legs, 27 cm out.
  std::vector<LegReach> legs = six_legs(20.0, 20.0, 4.0);
  const Real per_deg_pitch = 45.0 * tan(deg_to_rad(1.0));
  const Real per_deg_roll = 27.0 * tan(deg_to_rad(1.0));
  near("pitch: 0.8 of the corners' rate over their arm",
       plane_rate_deg_per_sec(legs, Vec2(3.0, 0.0), tuning), 0.8 * 4.0 / per_deg_pitch, 1e-6);
  near("nose down the same", plane_rate_deg_per_sec(legs, Vec2(-0.1, 0.0), tuning),
       0.8 * 4.0 / per_deg_pitch, 1e-6);
  near("roll: over the centre legs' arm", plane_rate_deg_per_sec(legs, Vec2(0.0, 2.0), tuning),
       0.8 * 4.0 / per_deg_roll, 1e-6);
  near("no direction: nothing to say", plane_rate_deg_per_sec(legs, Vec2{}, tuning), 0.0, 1e-12);

  // The front pair lifted: the four that stand have their middle at -22.5,
  // and are 22.5 cm from it. The lifted pair, 67.5 cm ahead and slow, does
  // not count.
  for (int i = 0; i < 2; ++i) {
    legs[i].support = false;
    legs[i].max_rate_cm_s = 0.5;
  }
  const Real per_deg_on_four = 22.5 * tan(deg_to_rad(1.0));
  near("on four: over the standing legs' arm, the lifted pair left out",
       plane_rate_deg_per_sec(legs, Vec2(1.0, 0.0), tuning), 0.8 * 4.0 / per_deg_on_four, 1e-6);

  tuning.max_correction_rate_deg_per_sec = 5.0;
  near("no faster than the plane's own rate", plane_rate_deg_per_sec(legs, Vec2(1.0, 0.0), tuning),
       5.0, 1e-12);
  tuning.max_correction_rate_deg_per_sec = 20.0;
  near("... which does not raise the legs'", plane_rate_deg_per_sec(legs, Vec2(1.0, 0.0), tuning),
       0.8 * 4.0 / per_deg_on_four, 1e-6);
  tuning.leg_rate_fraction = 0.0;
  near("with no leg-rate cut: the plane's rate alone",
       plane_rate_deg_per_sec(legs, Vec2(1.0, 0.0), tuning), 20.0, 1e-12);
  tuning.max_correction_rate_deg_per_sec = 0.0;
  near("with neither: nothing limits it", plane_rate_deg_per_sec(legs, Vec2(1.0, 0.0), tuning), 0.0,
       1e-12);

  // Nobody stands: every leg counts.
  tuning = Tuning();
  tuning.max_correction_rate_deg_per_sec = 0.0;
  std::vector<LegReach> lifted = six_legs(20.0, 20.0, 4.0);
  for (LegReach &leg : lifted) {
    leg.support = false;
  }
  near("no leg stands: all of them count", plane_rate_deg_per_sec(lifted, Vec2(1.0, 0.0), tuning),
       0.8 * 4.0 / per_deg_pitch, 1e-6);
}

// Catches: a leg carried off the ground holding the whole plane back while it
// is let down, or while it rests on its stop and is not moving at all (far
// ahead of the legs that stand, it is the busiest leg by far, and the
// correction then unwinds at a fraction of what the standing legs can do);
// and the other way, one that must come UP to keep its clearance not counted.
TEST_CASE("Level.Loop.LiftedLegHoldsThePlaneBackOnlyComingUp") {
  Tuning tuning;
  tuning.soft_zone_cm = 0.0; // the rates alone
  const Real dt = 0.1;
  Real use = -1.0;
  bool limited = false;

  // On centre and rear legs at 60 cm/s; the front pair lifted, 67.5 cm
  // ahead of their middle, at 5 cm/s, with travel both ways.
  std::vector<LegReach> legs = six_legs(20.0, 20.0, 60.0);
  for (int i = 0; i < 2; ++i) {
    legs[i].support = false;
    legs[i].max_rate_cm_s = 5.0;
  }
  const Real standing_use = 22.5 * tan(deg_to_rad(1.0)) / (dt * 60.0);
  const Real lifted_use = 67.5 * tan(deg_to_rad(1.0)) / (dt * 5.0);
  {
    // A degree nose down (the front legs let down): the plane's whole
    // step, at the standing legs' use.
    const Vec2 c = slew_correction(legs, Vec2{}, Vec2(-1.0, 0.0), dt, 10.0, tuning, use, limited);
    near_both("let down: the whole step", c, Vec2(-1.0, 0.0), 1e-12);
    check_not("let down: not limited", limited);
    near("let down: the standing legs' use alone", use, standing_use, 1e-6);
  }
  {
    // A degree nose up (the front legs brought up, to keep clear): they
    // count, and hold the plane to 0.8 of their rate.
    const Vec2 c = slew_correction(legs, Vec2{}, Vec2(1.0, 0.0), dt, 10.0, tuning, use, limited);
    near("brought up: the lifted legs' use, over 1", use, lifted_use, 1e-6);
    check("brought up: limited", limited);
    near("brought up: the plane held to 0.8 of their rate", 67.5 * tan(deg_to_rad(c.x())),
         0.8 * 5.0 * dt, 1e-4);
  }
  {
    // On its retract stop: asked up, it cannot move, and holds nothing.
    std::vector<LegReach> on_stop = legs;
    for (int i = 0; i < 2; ++i) {
      on_stop[i].max_z = on_stop[i].base_z;
    }
    const Vec2 c = slew_correction(on_stop, Vec2{}, Vec2(1.0, 0.0), dt, 10.0, tuning, use, limited);
    near_both("on its stop: the whole step", c, Vec2(1.0, 0.0), 1e-12);
    check_not("on its stop: not limited", limited);
    near("on its stop: the standing legs' use alone", use, standing_use, 1e-6);

    // A little short of its stop: only the bit it can still make counts.
    for (int i = 0; i < 2; ++i) {
      on_stop[i].max_z = on_stop[i].base_z + 0.2;
    }
    slew_correction(on_stop, Vec2{}, Vec2(1.0, 0.0), dt, 10.0, tuning, use, limited);
    near("0.2 cm short of its stop: that much of its move counts", use, 0.2 / (dt * 5.0), 1e-6);
  }
  {
    // A leg the robot stands on counts both ways, as ever.
    std::vector<LegReach> standing = legs;
    for (int i = 0; i < 2; ++i) {
      standing[i].support = true;
    }
    slew_correction(standing, Vec2{}, Vec2(-1.0, 0.0), dt, 10.0, tuning, use, limited);
    check("a standing leg let down: limited", limited);
    near("... by its own use", use, 45.0 * tan(deg_to_rad(1.0)) / (dt * 5.0), 1e-6);
  }
}

// ---- at rest ----

// Catches: quiet reached early or with the stick held; no wake at the wake
// error, on the stick, on motion or when the leave falls; the band between
// the two errors ending a quiet (or counting towards one).
TEST_CASE("Level.Quiet.StopsWritingAndWakes") {
  const Tuning tuning; // settled under 0.3 deg for 1 s; awake at 0.5
  Quiet quiet;
  check_not("0.9 s at rest: not yet", rest_for(quiet, 9, 0.1, tuning));
  for (int i = 0; i < 5; ++i) {
    quiet.tick(0.0, 0.1, false, true, 0.0, tuning);
  }
  check_not("ticks with no time do not count", quiet.is_quiet());
  check("1 s at rest: quiet", rest_for(quiet, 1, 0.1, tuning));
  check("0.4 deg: between the two, a quiet is kept", rest_for(quiet, 5, 0.4, tuning));
  check_not("0.5 deg: awake", rest_for(quiet, 1, 0.5, tuning));

  // A count under way is broken by the band between.
  rest_for(quiet, 5, 0.1, tuning);
  rest_for(quiet, 1, 0.4, tuning);
  check_not("0.5 s, a tick at 0.4 deg, 0.9 s: the count began again",
            rest_for(quiet, 9, 0.1, tuning));
  check("and runs out a tick later", rest_for(quiet, 1, 0.1, tuning));

  check_not("the stick moves: awake", quiet.tick(0.0, 0.1, true, true, 0.1, tuning));
  check_not("with the stick held it never settles", [&]() {
    bool out = false;
    for (int i = 0; i < 30; ++i) {
      out = quiet.tick(0.0, 0.1, true, true, 0.1, tuning);
    }
    return out;
  }());
  check("settles again", rest_for(quiet, 10, 0.1, tuning));
  check_not("the chassis moves at 2 cm/s: awake",
            quiet.tick(-kQuietSpeedCmS, 0.1, false, true, 0.1, tuning));
  check("settles again, creeping under 2 cm/s", [&]() {
    bool out = false;
    for (int i = 0; i < 10; ++i) {
      out = quiet.tick(1.5, 0.1, false, true, 0.1, tuning);
    }
    return out;
  }());
  check_not("the wanted tilt sets off (no leave to rest): awake",
            quiet.tick(0.0, 0.1, false, false, 0.1, tuning));
  check("settles again", rest_for(quiet, 10, 0.1, tuning));
  quiet.reset();
  check_not("Reset: awake", quiet.is_quiet());
}

// Catches: a reading followed at any rate while the robot stands (a knock
// taken for ground), the travel's allowance left out (a grade break at speed
// left behind), a bound on each axis by itself where it is on the two
// together, a reading inside the allowance not followed exactly, and a gate
// that cannot be switched off.
TEST_CASE("Level.Loop.GroundGateFollowsOnlyAsFarAsTravelled") {
  const Real dt = 0.05;
  // The ground may turn 0.2 deg for every cm travelled.
  const Real turn = 0.2;
  {
    // Standing: a reading that steps 2 deg is followed at the settling
    // allowance and no faster.
    GroundGate gate;
    const Real settle = gate.tuning.settle_deg_per_sec;
    near_both("the first reading is taken whole", gate.tick(Vec2(1.0, -0.5), 0.0, turn, 0.0, dt),
              Vec2(1.0, -0.5), 0.0);
    const Vec2 stepped = gate.tick(Vec2(3.0, -0.5), 0.0, turn, 0.0, dt);
    near_both("standing: a step is followed at the settling allowance", stepped,
              Vec2(1.0 + settle * dt, -0.5), 1.0e-12);
    near("... which is what it reports", gate.get_allowance_deg_per_sec(), settle, 1.0e-12);
    near_both("no time passes: nothing moves", gate.tick(Vec2(9.0, 9.0), 0.0, turn, 0.0, 0.0),
              stepped, 0.0);
    Vec2 seen = stepped;
    for (int index = 0; index < 40; ++index) {
      seen = gate.tick(Vec2(3.0, -0.5), 0.0, turn, 0.0, dt);
    }
    near_both("a reading that stays is caught up, and exactly", seen, Vec2(3.0, -0.5), 1.0e-12);
    gate.reset();
    check_not("Reset: nothing held", gate.is_seeded());
  }
  {
    // Travelling at 40 cm/s: 8 deg/s more, over pitch and roll together.
    GroundGate gate;
    gate.seed(Vec2{});
    const Real allowed = (gate.tuning.settle_deg_per_sec + turn * 40.0) * dt;
    const Vec2 seen = gate.tick(Vec2(3.0, 4.0), 40.0, turn, 0.0, dt);
    near_both("travelling: the settling allowance and the travel's, along the "
              "reading's own direction",
              seen, Vec2(0.6, 0.8) * allowed, 1.0e-12);
    // A reading that turns slower than that (6 deg/s) is the ground's:
    // followed with nothing held back.
    GroundGate ramp;
    ramp.seed(Vec2{});
    Real worst = 0.0;
    for (int index = 1; index <= 20; ++index) {
      const Vec2 reading(6.0 * index * dt, -3.0 * index * dt);
      worst = max(worst, length(ramp.tick(reading, 40.0, turn, 0.0, dt) - reading));
    }
    near("a reading inside the allowance is followed exactly", worst, 0.0, 1.0e-12);
    // Backwards counts as forwards: it is the distance that matters.
    GroundGate back;
    back.seed(Vec2{});
    near_both("a speed is a speed, whichever way", back.tick(Vec2(3.0, 4.0), -40.0, turn, 0.0, dt),
              seen, 1.0e-12);
  }
  {
    // No bound asked for: the reading is the ground, at once.
    GroundGate gate;
    gate.tuning.break_deg = 0.0;
    gate.seed(Vec2{});
    near_both("no bound: through at once", gate.tick(Vec2(5.0, -5.0), 0.0, turn, 0.0, dt),
              Vec2(5.0, -5.0), 0.0);
    gate.reset();
    near("Reset keeps the tuning", gate.tuning.break_deg, 0.0, 0.0);
  }
}

// Catches: a base being braked hard still read for the ground (the knock of
// a stop followed), the settling allowance left on meanwhile, the belief back
// at once (the rock after the stop followed), a driving-off not counted as
// braking is, and a gentle change of speed distrusted (a drive slowed by the
// speed cap, or meeting a grade, left behind).
TEST_CASE("Level.Loop.GroundGateDistrustsABaseBeingBraked") {
  const Real dt =
      kSpeedChangeSeconds; // (what the speed's change is read over: a tick of it is whole)
  const Real turn = 0.2;
  GroundGate gate;
  gate.seed(Vec2{});
  const GroundTuning &t = gate.tuning;
  check("(the made-up speeds below straddle the tuning's two accelerations)",
        t.body_accel_start_cm_s2 == 150.0 && t.body_accel_full_cm_s2 == 300.0 &&
            t.body_settle_seconds == 0.5);
  gate.tick(Vec2{}, 60.0, turn, 0.0, dt);
  near("cruising: believed", gate.get_trust(), 1.0, 0.0);

  // 60 to 40 cm/s in a tick: 320 cm/s^2. The reading dips 1.5 deg with it.
  const Vec2 knock(-1.5, 0.0);
  Vec2 seen = gate.tick(knock, 40.0, turn, 0.0, dt);
  near("braked hard: not believed at all", gate.get_trust(), 0.0, 0.0);
  near_both("... and nothing of the dip is taken, not even at the settling allowance", seen, Vec2{},
            0.0);

  // Steady again: the belief comes back an eighth a tick (0.0625 s of 0.5 s).
  seen = gate.tick(knock, 40.0, turn, 0.0, dt);
  near("steady again: an eighth believed after a tick", gate.get_trust(), 0.125, 1.0e-12);
  near("... and an eighth of the allowance given", seen.x(),
       -0.125 * (t.settle_deg_per_sec + turn * 40.0) * dt, 1.0e-12);
  for (int index = 0; index < 6; ++index) {
    gate.tick(seen, 40.0, turn, 0.0, dt);
  }
  near("seven ticks: seven eighths", gate.get_trust(), 0.875, 1.0e-9);
  gate.tick(seen, 40.0, turn, 0.0, dt);
  near("half a second: believed again", gate.get_trust(), 1.0, 1.0e-9);

  // 40 to 35 in a tick, 80 cm/s^2: a drive slowed gently is believed.
  gate.tick(seen, 35.0, turn, 0.0, dt);
  near("slowed gently: still believed", gate.get_trust(), 1.0, 0.0);
  // 35 to 20.9375, 225 cm/s^2: halfway between the two.
  gate.tick(seen, 20.9375, turn, 0.0, dt);
  near("halfway between the two accelerations: half believed", gate.get_trust(), 0.5, 1.0e-9);
  // Driving off is the same to a body as braking: 20.9375 to 43.75.
  gate.tick(seen, 43.75, turn, 0.0, dt);
  near("driven off hard: not believed", gate.get_trust(), 0.0, 0.0);

  // Seeding takes the reading whole and believes the base from there.
  gate.seed(Vec2(2.0, 1.0));
  near("Seed: believed", gate.get_trust(), 1.0, 0.0);
  near_both("Seed: the reading whole", gate.get(), Vec2(2.0, 1.0), 0.0);
  // ... and forgets the speed before it: no acceleration on the next tick.
  gate.tick(Vec2(2.0, 1.0), 0.0, turn, 0.0, dt);
  near("Seed: the speed before it is forgotten", gate.get_trust(), 1.0, 0.0);
}

// Catches: how hard the base is braked read from one tick's change of speed: at 240 ticks a second a
// ripple of 2 cm/s in the speed is then more than the gate believes, and the ground's own turning is
// taken for the body's -- the correction stops, and levelling faults on a ramp.
TEST_CASE("Level.Loop.GroundGateReadsTheSpeedOverATimeNotATick") {
  for (const Real rate : {16.0, 30.0, 60.0, 120.0, 240.0}) {
    const Real dt = 1.0 / rate;
    GroundGate gate;
    gate.seed(Vec2{});
    Real least = 1.0, time = 0.0;
    for (; time < 3.0; time += dt) {
      gate.tick(Vec2{}, 80.0 + 1.0 * sin(2.0 * std::numbers::pi * 25.0 * time), 0.2, 0.0, dt);
      least = min(least, gate.get_trust());
    }
    check(text("%.0f a second: a ripple in the speed is no braking (%.2f believed)", rate, least),
          least >= 0.95);
    // Braked at 400 cm/s^2 from there it is, and in time.
    Real speed = 80.0, braked = 0.0;
    while (gate.get_trust() > 0.0 && speed > 0.0) {
      speed -= 400.0 * dt;
      braked += dt;
      gate.tick(Vec2{}, max(0.0, speed), 0.2, 0.0, dt);
    }
    check(text("%.0f a second: braked hard, not believed after %.3f s", rate, braked),
          gate.get_trust() == 0.0 && braked <= 0.13);
  }
}

// Catches: a stance being ramped under a standing robot taken for a knock
// (what its own baselines turned it by not let through), and that let through
// only while the base is believed.
TEST_CASE("Level.Loop.GroundGateLetsTheStancesOwnTurnThrough") {
  const Real dt = 0.05;
  GroundGate gate;
  gate.seed(Vec2{});
  // Standing; the baselines turned the stance 0.3 deg this tick (6 deg/s,
  // far over the settling allowance), and the reading with it.
  Vec2 seen = gate.tick(Vec2(0.3, 0.0), 0.0, 0.2, 0.3, dt);
  near_both("the stance's own turn is followed whole", seen, Vec2(0.3, 0.0), 0.0);
  // A reading that moved further than the baselines explain: the rest at
  // the settling allowance.
  seen = gate.tick(Vec2(1.3, 0.0), 0.0, 0.2, 0.2, dt);
  near("more than explained: the rest at the settling allowance", seen.x(),
       0.3 + 0.2 + gate.tuning.settle_deg_per_sec * dt, 1.0e-12);
  // A base being braked is not believed, but what its baselines did is known.
  gate.seed(Vec2{});
  gate.tick(Vec2{}, 60.0, 0.2, 0.0, dt);
  seen = gate.tick(Vec2(0.25, 0.0), 20.0, 0.2, 0.25, dt);
  near("(braked: not believed)", gate.get_trust(), 0.0, 0.0);
  near_both("braked: the stance's own turn is followed all the same", seen, Vec2(0.25, 0.0),
            1.0e-12);
}

// Catches: the wanted tilt's goal not saying how much the legs must leave of
// the correction that would hold the reference, or why: a leg's travel, or an
// axis held at the most it may correct (the clamp's cut taken for the legs').
TEST_CASE("Level.Loop.WantedTiltGoalSaysWhatTheLegsLeaveAndWhy") {
  const std::span<const ClearancePoint> no_points;
  {
    // Inside reach: level, nothing left, nothing to name.
    const Tuning tuning;
    const std::vector<LegReach> legs = six_legs(12.0, 12.0, 0.0);
    const TiltGoal goal = wanted_tilt_goal_with_limit(Vec2(4.0, 2.0), legs, no_points, tuning);
    near_both("inside reach: the goal is level", goal.goal_deg, Vec2{}, 1.0e-12);
    near("inside reach: nothing left to the base", goal.short_deg, 0.0, 1.0e-12);
    check("inside reach: no limit", goal.limit == ReachLimit::NONE);
  }
  {
    // 4 cm of travel: 1.5 planned at the corners, 1.909 deg of the 6.
    const Tuning tuning;
    const std::vector<LegReach> legs = six_legs(4.0, 4.0, 0.0);
    const Real planned_deg = rad_to_deg(atan(1.5 / 45.0));
    const TiltGoal goal = wanted_tilt_goal_with_limit(Vec2(6.0, 0.0), legs, no_points, tuning);
    near_both("short legs: the goal is WantedTiltGoal's", goal.goal_deg,
              wanted_tilt_goal(Vec2(6.0, 0.0), legs, no_points, tuning), 0.0);
    near("short legs: what they leave", goal.short_deg, 6.0 - planned_deg, 0.01);
    check("short legs: a leg's travel", goal.limit == ReachLimit::LEG_TRAVEL);
    // Far past: the goal stops at the tilt policy's 5 deg; what the legs
    // leave is still all of it.
    const TiltGoal far = wanted_tilt_goal_with_limit(Vec2(12.0, 0.0), legs, no_points, tuning);
    near("far past: the goal stops at the tilt policy", far.goal_deg.x(), tuning.max_tilt_deg,
         1.0e-9);
    near("far past: what the legs leave is not cut with it", far.short_deg, 12.0 - planned_deg,
         0.01);
  }
  {
    // Plenty of travel, roll held to 3 deg: 5 deg of cross fall leaves 2.
    Tuning tuning;
    tuning.max_correction_deg = Vec2(15.0, 3.0);
    const std::vector<LegReach> legs = six_legs(12.0, 12.0, 0.0);
    const TiltGoal goal = wanted_tilt_goal_with_limit(Vec2(0.0, 5.0), legs, no_points, tuning);
    near_both("axis held: the goal keeps what the axis cannot take", goal.goal_deg, Vec2(0.0, 2.0),
              1.0e-9);
    near("axis held: what is left", goal.short_deg, 2.0, 1.0e-9);
    check("axis held: named as that", goal.limit == ReachLimit::AXIS_LIMIT);
    // With legs that run out first, it is the legs that are named.
    const std::vector<LegReach> short_one = six_legs(2.6, 2.6, 0.0);
    check("legs out of travel before the axis is: a leg's travel",
          wanted_tilt_goal_with_limit(Vec2(0.0, 5.0), short_one, no_points, tuning).limit ==
              ReachLimit::LEG_TRAVEL);
    // The reference counts: on ground that is the reference, nothing is left.
    tuning.level_reference_deg = Vec2(0.0, 5.0);
    const TiltGoal at_reference =
        wanted_tilt_goal_with_limit(Vec2(0.0, 5.0), legs, no_points, tuning);
    near("on ground that is the reference: nothing left", at_reference.short_deg, 0.0, 1.0e-12);
    check("... and no limit", at_reference.limit == ReachLimit::NONE);
  }
}

// Catches: the integral's narrower band (given while the base stands still
// before a rest) also narrowing the proportional term's deadband, applied
// when none is given, or allowed to be wider than the loop's own.
TEST_CASE("Level.Loop.IntegralTrimBand") {
  const Tuning tuning;
  const Vec2 ground(2.0, 1.0);
  // An error inside the loop's deadband (0.15) on both axes.
  const Vec2 attitude(0.10, -0.12);
  {
    LevelLoop loop;
    const Vec2 c = loop.tick(attitude, Vec2{}, ground, 0.1, true, false, tuning, 0.05);
    near_both("a trim band of 0.05: the integral takes the error past it", loop.get_integral(),
              Vec2(2.0 * 0.05 * 0.1, 2.0 * -0.07 * 0.1), 1e-12);
    // The proportional term still sees nothing inside the loop's deadband.
    near_both("... and the proportional term none of it", c, ground + loop.get_integral(), 1e-12);
  }
  {
    LevelLoop loop;
    loop.tick(attitude, Vec2{}, ground, 0.1, true, false, tuning);
    near_both("no trim band given: the loop's deadband, no integral", loop.get_integral(), Vec2{},
              1e-12);
    loop.tick(attitude, Vec2{}, ground, 0.1, true, false, tuning, 1.0);
    near_both("a trim band wider than the deadband: the deadband", loop.get_integral(), Vec2{},
              1e-12);
    loop.tick(attitude, Vec2{}, ground, 0.1, false, false, tuning, 0.05);
    near_both("not integrating: a trim band changes nothing", loop.get_integral(), Vec2{}, 1e-12);
  }
}

// Catches: a ground estimate that cannot follow the ground under a robot turning on the spot on a
// slope (the slope swings from pitch into roll in the chassis' own frame with nothing travelled, so
// an allowance by the distance alone leaves the reading a slope behind in a quarter turn), and one
// that lets a turn on LEVEL ground, or a knock while turning, through as ground.
TEST_CASE("Level.Ground.FollowsASlopeSwungByATurnOnTheSpot") {
  using namespace rammp::level;
  const Real dt = 1.0 / 30.0;
  const Real slope_deg = 6.0;
  const Real yaw_rate = 60.0;
  const auto ground = [slope_deg](Real yaw_deg) {
    const Real yaw = deg_to_rad(yaw_deg);
    return Vec2(slope_deg * cos(yaw), -slope_deg * sin(yaw));
  };
  for (const bool told_the_turn : {true, false}) {
    GroundGate gate;
    gate.seed(ground(0.0));
    Real behind = 0.0;
    // A quarter turn and a half, standing on the spot (no speed at all).
    for (int index = 1; index <= 68; ++index) {
      const Vec2 raw = ground(yaw_rate * dt * index);
      behind = max(behind,
                   length(gate.tick(raw, 0.0, 0.1, 0.0, dt, told_the_turn ? yaw_rate : 0.0) - raw));
    }
    note(text("turning at %.0f deg/s on %.0f deg, the turn %s: the gate's "
              "reading is %.2f deg behind the ground at most",
              yaw_rate, slope_deg, told_the_turn ? "told" : "not told", behind));
    if (told_the_turn) {
      check("told the turn: the reading keeps up with the ground", behind <= 0.05);
    } else {
      check("(not told, it falls degrees behind: the settling allowance is all "
            "it has)",
            behind >= 3.0);
    }
  }
  {
    // Level ground: a turn swings nothing, so it buys no allowance, and a knock while turning is
    // still left out.
    GroundGate gate;
    gate.seed(Vec2{});
    const Vec2 after = gate.tick(Vec2(2.0, 0.0), 0.0, 0.1, 0.0, dt, yaw_rate);
    check_equal("level ground, a 2 deg knock while turning: followed only as "
                "fast as a robot settling",
                length(after), gate.tuning.settle_deg_per_sec * dt, 1.0e-9);
    // The allowance is by the slope believed, which is small: a knock on a gentle slope is mostly
    // left out too.
    GroundGate gentle;
    gentle.seed(Vec2(1.0, 0.0));
    const Vec2 knocked = gentle.tick(Vec2(4.0, 0.0), 0.0, 0.1, 0.0, dt, yaw_rate);
    check_equal("a 1 deg slope, a 3 deg knock while turning: the settling allowance "
                "and the slope's swing, no more",
                knocked.x() - 1.0,
                (gentle.tuning.settle_deg_per_sec + 1.0 * deg_to_rad(yaw_rate)) * dt, 1.0e-9);
  }
}

// Catches: a speed taken over the wrong time (the tick's, not the readings'), a reading given twice
// taken for a stop, a clock that ran backwards taken for a huge speed, a turn's sign or size.
TEST_CASE("Level.Loop.MotionSenseIsOnTheReadingsOwnTime") {
  using namespace rammp::level;

  MotionSense motion;
  const Vec2 east(1.0, 0.0);
  check_equal("the first reading takes no time", motion.tick(Vec3d(0.0, 0.0, 0.0), east, 10.0),
              0.0);
  check_equal("... and gives no speed", motion.get_speed_cm_s(), 0.0);
  check("... but is a reading", motion.has_reading());

  // 50 cm/s, read at uneven moments: the speed is the same at every one.
  double at = 10.0;
  const double gaps[5] = {0.02, 0.07, 0.033, 0.014, 0.052};
  for (const double gap : gaps) {
    at += gap;
    const Real since = motion.tick(Vec3d(50.0 * (at - 10.0), 0.0, 0.0), east, at);
    check_equal("the time since the last reading is the readings' own", since, gap, 1.0e-12);
    check_equal("a steady pace reads steady, however unevenly it is read", motion.get_speed_cm_s(),
                50.0, 1.0e-6);
    check_equal("... the distance with it", motion.moved_cm(), 50.0 * gap, 1.0e-9);
  }

  // The same reading again: nothing new, and not a stop.
  check_equal("a reading given twice takes no time",
              motion.tick(Vec3d(50.0 * (at - 10.0), 0.0, 0.0), east, at), 0.0);
  check_equal("... and changes no speed", motion.get_speed_cm_s(), 50.0, 1.0e-6);
  check_equal("... nor moved anything", motion.moved_cm(), 0.0);

  // A turn of 9 deg in 0.1 s, going nowhere.
  const double was = motion.get_sample_seconds();
  motion.tick(Vec3d(50.0 * (at - 10.0), 0.0, 0.0), Vec2(cos(deg_to_rad(9.0)), sin(deg_to_rad(9.0))),
              was + 0.1);
  check_equal("a turn on the spot: no speed", motion.get_speed_cm_s(), 0.0, 1.0e-9);
  check_equal("... 90 deg/s", motion.get_yaw_rate_deg_per_sec(), 90.0, 1.0e-6);
  motion.tick(Vec3d(50.0 * (at - 10.0), 0.0, 0.0), Vec2{}, was + 0.2);
  check_equal("a heading that is not known: no turning rate", motion.get_yaw_rate_deg_per_sec(),
              0.0);

  // A reading that is not a number is no reading.
  check_equal("a time that is not a number takes none",
              motion.tick(Vec3d(1.0e6, 0.0, 0.0), east, NAN), 0.0);
  check_equal("... and is not kept", motion.get_sample_seconds(), was + 0.2, 1.0e-12);

  // Time ran backwards (a simulation reset): begun again, no speed made of it.
  check_equal("a reading from before the last takes no time",
              motion.tick(Vec3d(0.0, 0.0, 0.0), east, 1.0), 0.0);
  check("... says the clock ran backwards", motion.ran_backwards());
  check_equal("... and gives no speed", motion.get_speed_cm_s(), 0.0);
  motion.tick(Vec3d(3.0, 0.0, 0.0), east, 1.1);
  check_not("... once", motion.ran_backwards());
  check_equal("... and goes on from there", motion.get_speed_cm_s(), 30.0, 1.0e-6);
}

// Catches: the clock or the place kept as a float: after some hours a frame is only a few of the
// clock's last digits long, every speed jumps from one reading to the next, and the ground gate
// takes the jumps for a base being braked and stops following the ground.
TEST_CASE("Level.Loop.MotionSenseIsAsGoodAfterADay") {
  using namespace rammp::level;

  for (const double start : {0.0, 86400.0, 30.0 * 86400.0}) {
    for (const double frame : {1.0 / 1000.0, 1.0 / 60.0}) {
      MotionSense motion;
      const Vec2 way(Real(0.6), Real(0.8));
      double off_speed = 0.0, off_time = 0.0, off_forward = 0.0;
      for (int index = 0; index < 500; ++index) {
        const double at = start + index * frame;
        const double gone = 100.0 * at;
        const Real since = motion.tick(Vec3d(0.6 * gone, 0.8 * gone, 0.0), way, at);
        if (index > 0) {
          off_speed = max(off_speed, abs(motion.get_speed_cm_s() - 100.0));
          off_forward = max(off_forward, abs(motion.get_forward_cm_s() - 100.0));
          off_time = max(off_time, abs(since - frame) / frame);
        }
      }
      const std::string when = text("%.0f h in, %.0f a second", start / 3600.0, 1.0 / frame);
      check(text("%s: 100 cm/s reads as that (off by %.4f)", when, off_speed), off_speed <= 0.01);
      check(text("%s: ... along the heading too (off by %.4f)", when, off_forward),
            off_forward <= 0.01);
      check(text("%s: ... and the time between two readings (off by %.6f of it)", when, off_time),
            off_time <= 1.0e-4);
    }
  }
}

// Catches: the angle between two headings read off an arc cosine in float, where a frame's turn is
// lost in the rounding: a robot standing still, whichever way it looks, would read as turning by
// some degrees a second, and the ground gate would let that much of a knock through as ground.
TEST_CASE("Level.Loop.MotionSenseReadsASlowTurn") {
  using namespace rammp::level;

  for (const double frame : {1.0 / 1000.0, 1.0 / 100.0, 1.0 / 60.0}) {
    for (const double turning : {0.0, 5.0, -90.0}) {
      double most_off = 0.0;
      for (int way = 0; way < 360; way += 7) {
        MotionSense motion;
        for (int index = 0; index < 20; ++index) {
          const double angle = deg_to_rad(way + turning * index * frame);
          motion.tick(Vec3d{}, cast<Real>(Vec2d(std::cos(angle), std::sin(angle))), index * frame);
          if (index > 0) {
            most_off = max(most_off, abs(motion.get_yaw_rate_deg_per_sec() - abs(turning)));
          }
        }
      }
      check(text("%.0f a second, turning at %.0f deg/s: read to within %.4f", 1.0 / frame, turning,
                 most_off),
            most_off <= 0.05);
    }
  }
}

// Catches: a cap that stops the robot. The drive it asks is a speed loop: asked for much less than
// the speed the robot has, it brakes through what was asked. So the speed asked is led down from
// the speed there is (never more than a fifth of it and 5 cm/s under), the last of the way gently;
// and a robot going FASTER than its stick asks (run away down the far side of a crest) is asked for
// less in proportion to the excess, only while it is.
TEST_CASE("Level.SpeedScale.LedDownNeverThrough") {
  const Tuning tuning;
  const Real dt = 1.0 / 16.0;
  {
    // At 60 cm/s, its stick asking 60, the legs suddenly far behind (the cap wants its floor): a
    // drive that slows at 60 cm/s^2 whatever it is asked. The speed asked is never far under the
    // speed there is.
    SpeedScale scale;
    SpeedCapInputs in = cap_error(9.0);
    in.asked_speed_cm_s = 60.0;
    Real speed = 60.0;
    Real least_lead = 0.0;
    Real biggest = 0.0;
    Real was = 1.0;
    for (int i = 0; i < 64; ++i) {
      in.speed_cm_s = speed;
      const Real now = scale.tick(in, dt, tuning);
      least_lead = min(least_lead, now * 60.0 - (0.8 * speed - 5.0));
      biggest = max(biggest, was - now);
      was = now;
      speed = max(now * 60.0, speed - 60.0 * dt);
    }
    check(text("the speed asked is never more than a fifth of the speed there "
               "is, and 5 cm/s, under it (%.2f cm/s)",
               least_lead),
          least_lead >= -1.0e-6);
    near("... and the floor is reached once the robot has come down to it", scale.get(),
         tuning.min_speed_scale, 1e-6);
    check(text("... the scale never falling faster than its rate (%.3f a tick)", biggest),
          biggest <= 2.0 * dt + 1.0e-9);
  }
  {
    // A robot that does not slow at all (gravity has it): the scale waits a fifth under its speed,
    // for good.
    SpeedScale scale;
    SpeedCapInputs in = cap_error(9.0);
    in.asked_speed_cm_s = 60.0;
    in.speed_cm_s = 60.0;
    near("a robot that is not slowing is not asked for a crawl", settled_scale(scale, in, tuning),
         (0.8 * 60.0 - 5.0) / 60.0, 1e-6);
  }
  {
    // The last of the way down is gentle: closing on a target a tenth away, the step is the gap
    // over a quarter of a second, not the rate's.
    SpeedScale scale;
    SpeedCapInputs in = cap_error(1.2); // 0.925 of full speed
    near("a small way down: a quarter of the gap in a sixteenth of a second",
         scale.tick(in, dt, tuning), 1.0 - 0.075 * dt / 0.25, 1e-9);
  }
  {
    // Faster than its stick asks by more than a tenth: asked for less by four times what is past
    // that band, at once, and back at once.
    SpeedScale scale;
    SpeedCapInputs in;
    in.asked_speed_cm_s = 60.0;
    in.speed_cm_s = 60.0;
    near("at the speed asked: full", scale.tick(in, dt, tuning), 1.0, 1e-12);
    in.speed_cm_s = 66.0;
    near("a tenth over, the band's edge: nothing asked (a speed that wanders "
         "is not a run-away)",
         scale.tick(in, dt, tuning), 1.0, 1e-9);
    in.speed_cm_s = 75.0;
    near("a quarter over: asked for four times what is past the band less, at "
         "once",
         scale.tick(in, dt, tuning), 1.0 - 4.0 * (0.25 - 0.1), 1e-9);
    in.speed_cm_s = 120.0;
    near("twice the speed asked: the floor, never under it", scale.tick(in, dt, tuning),
         tuning.min_speed_scale, 1e-12);
    in.speed_cm_s = 69.0;
    near("nearly back: nearly full, at once (it fades as the robot comes back)",
         scale.tick(in, dt, tuning), 1.0 - 4.0 * (0.15 - 0.1), 1e-9);
    in.speed_cm_s = 55.0;
    near("under the speed asked: full", scale.tick(in, dt, tuning), 1.0, 1e-12);
    // A start: the stick's ask steps, and the drive overshoots it as it arrives. That is the
    // drive's own doing: nothing is asked for a second and a half after the stick moved, and then
    // it is.
    SpeedScale launch;
    SpeedCapInputs start;
    start.asked_speed_cm_s = 0.0;
    start.speed_cm_s = 0.0;
    launch.tick(start, dt, tuning);
    start.asked_speed_cm_s = 60.0;
    Real least_early = 1.0, least_late = 1.0;
    for (int index = 0; index < 48; ++index) {
      // (At the speed asked in half a second, and a fifth over it from there on.)
      start.speed_cm_s = min(72.0, 144.0 * (index + 1) * dt);
      const Real given = launch.tick(start, dt, tuning);
      (index < 20 ? least_early : least_late) = min(index < 20 ? least_early : least_late, given);
    }
    near("a start's overshoot, a fifth over the ask within a second of the "
         "stick: nothing asked of the drive",
         least_early, 1.0, 1e-9);
    near("... still a fifth over three seconds on: that is a robot running "
         "away, and it is asked for less",
         least_late, 1.0 - 4.0 * (0.2 - 0.1), 1e-9);
    // A drive that cannot say what its stick asks: no such term (the speed there is, is all that is
    // known).
    SpeedScale blind;
    SpeedCapInputs unknown;
    unknown.speed_cm_s = 60.0;
    blind.tick(unknown, dt, tuning);
    unknown.speed_cm_s = 90.0;
    check("a drive that cannot say what is asked is not taken to be running away",
          blind.tick(unknown, dt, tuning) > 0.95);
  }
}

// Catches: a cap that answers what its own braking does (a drive made to slow pitches the body nose
// down, the estimate follows some of it, and the cap slows for that: the speed hunts), or a start;
// and one that slows for the slope swinging round in the chassis' frame when the chassis is turned
// about the vertical, which going slower does nothing for.
TEST_CASE("Level.SpeedScale.DoesNotAnswerItsOwnBrakingNorATurnOnASlope") {
  const Tuning tuning;
  const Real dt = 1.0 / 16.0;
  const auto turning = [](Real asked_cm_s, Real speed_cm_s, const Vec2 &rate_deg_per_sec) {
    SpeedCapInputs in = cap_slope(0.0, 45.0, 10.0);
    in.asked_speed_cm_s = asked_cm_s;
    in.speed_cm_s = speed_cm_s;
    in.ground_rate_known = true;
    in.ground_rate_deg_per_sec = rate_deg_per_sec;
    return in;
  };
  {
    // A start: the stick goes from nothing to 60 cm/s, and for the next half second the estimate
    // turns at 20 deg/s (the body pitching back as the drive pushes off). Not the ground: not
    // answered.
    SpeedScale scale;
    scale.tick(turning(0.0, 0.0, Vec2{}), dt, tuning);
    Real least = 1.0;
    for (int i = 0; i < 8; ++i) {
      least = min(least, scale.tick(turning(60.0, 7.0 * (i + 1), Vec2(20.0, 0.0)), dt, tuning));
    }
    near("a start's pitch is not answered", least, 1.0, 1e-12);
    check("... nor kept", length(scale.get_turn_deg_per_sec()) < 0.5);
    // Driven steadily after, the same turning IS the ground's.
    for (int i = 0; i < 16; ++i) {
      least = min(least, scale.tick(turning(60.0, 60.0, Vec2(20.0, 0.0)), dt, tuning));
    }
    check(text("the same turning under a robot driven steadily is slowed for "
               "(%.2f)",
               least),
          least < 0.8);
  }
  {
    // Slowing for a ground that turns at 12 deg/s: while the cap itself is bringing the speed asked
    // down, a reading twice as large (the body pitching with the braking) is not taken up; what was
    // read stands.
    SpeedScale scale;
    for (int i = 0; i < 16; ++i) {
      scale.tick(turning(60.0, 60.0, Vec2{}), dt, tuning);
    }
    for (int i = 0; i < 4; ++i) {
      scale.tick(turning(60.0, 60.0, Vec2(12.0, 0.0)), dt, tuning);
    }
    const Real read = scale.get_turn_deg_per_sec().x();
    check(text("(the ground's turning read, %.1f deg/s, and the scale coming "
               "down, %.2f)",
               read, scale.get()),
          read > 6.0 && scale.get() < 1.0);
    check(text("(the drive is being asked to slow: the turning is not being "
               "taken up, %.2f)",
               scale.get_steady()),
          scale.get_steady() < 0.5);
    Real most = read;
    for (int i = 0; i < 3; ++i) {
      scale.tick(turning(60.0, 50.0 - 10.0 * i, Vec2(24.0, 0.0)), dt, tuning);
      most = max(most, scale.get_turn_deg_per_sec().x());
    }
    check(text("a reading made while the cap is braking is not taken for the "
               "ground's (%.1f against %.1f deg/s)",
               most, read),
          most <= read + 1.5);
  }
  {
    // On a 6 deg slope, turned about the vertical at 60 deg/s: the slope swings 6.3 deg/s in the
    // chassis' frame. That much of the estimate's turning is not a break in the ground.
    SpeedCapInputs in = turning(60.0, 60.0, Vec2(-3.0, 5.2)); // 6 deg/s
    in.slope_deg = 6.0;
    in.yaw_rate_deg_per_sec = 60.0;
    SpeedScale turned;
    near("a slope swung round by the chassis' own turning: full speed",
         settled_scale(turned, in, tuning), 1.0, 1e-12);
    near("... nothing of it kept as the ground's turning", length(turned.get_turn_deg_per_sec()),
         0.0, 1e-9);
    in.ground_rate_deg_per_sec = Vec2(-6.0, 10.4); // 12 deg/s: 5.7 of it is not the turn's
    SpeedScale both;
    settled_scale(both, in, tuning);
    near("what is over the swing is the ground's", length(both.get_turn_deg_per_sec()),
         12.0 - 6.0 * deg_to_rad(60.0), 0.05);
  }
}

namespace {
/** What a three-point robot's carry limit is told: the roll that reads as needed and the ground's
 *  roll as it reads (deg), the roll the legs carry (deg), the speed there is and the speed the
 *  stick asks (cm/s). */
CarryInputs three_point_in(Real needed_roll, Real ground_roll, Real carried_roll, Real speed_cm_s,
                           Real asked_cm_s) {
  CarryInputs in;
  in.full_deg = Vec2(10.0, 6.0);
  in.needed_deg = Vec2(0.0, needed_roll);
  in.ground_roll_deg = ground_roll;
  in.ground_roll_known = true;
  in.carried_deg = Vec2(0.0, carried_roll);
  in.speed_cm_s = speed_cm_s;
  in.asked_speed_cm_s = asked_cm_s;
  in.three_point = true;
  in.may_rise = true;
  return in;
}
} // namespace

// Catches: a roll dead band that goes by the ground's roll as it reads WITH roll carried. On a
// robot that a roll correction stands on three points the rigid pairs still bear on both wheels
// over the first of a roll correction and hold the body back: the legs' plane reads as more roll
// than the body has made, the rest is taken for ground, and the roll "needed" then reads larger
// than the roll asked for by about as much again. A roll preference stepped down under the let-go
// was held for good, one wheel of a rigid pair in the air (a simulator's finding: 0.44 deg held
// where the band lets go under 0.5). Standing, the ground is what it read as before any roll was
// carried.
TEST_CASE("Level.Loop.CarryLimit.RollLetGoByTheGroundAsItReadWithNoneCarried") {
  const Tuning tuning;
  const Real dt = 1.0 / 16.0;
  for (const bool moved : {false, true}) {
    CarryLimit carry;
    carry.tuning.crest = false;
    // Standing on the flat with nothing asked: no roll needed, none carried.
    for (int i = 0; i < 8; ++i) {
      carry.tick(three_point_in(0.0, 0.0, 0.0, 0.0, 0.0), dt, tuning);
    }
    check_not("nothing to correct: roll is not engaged", carry.is_roll_engaged());
    // A roll of 0.9 deg preferred (needed: the ground's roll less the reference's): engaged. The
    // legs then make 1.9 deg of plane for the 0.9 the body rolls, and the ground reads -1.0.
    carry.tick(three_point_in(-0.9, 0.0, 0.0, 0.0, 0.0), dt, tuning);
    check("0.9 deg asked: roll is engaged", carry.is_roll_engaged());
    for (int i = 0; i < 32; ++i) {
      carry.tick(three_point_in(-1.9, -1.0, 1.9, 0.0, 0.0), dt, tuning);
    }
    check("... and stays engaged while it is held", carry.is_roll_engaged());
    if (moved) {
      // Driven half a metre on at a crawl: the ground under it is no longer the ground it read.
      for (int i = 0; i < 40; ++i) {
        carry.tick(three_point_in(-1.9, -1.0, 1.9, 20.0, 20.0), dt, tuning);
      }
      for (int i = 0; i < 16; ++i) {
        carry.tick(three_point_in(-1.9, -1.0, 1.9, 0.0, 0.0), dt, tuning);
      }
    }
    // The preference stepped down to 0.4 deg: the body at 0.4 on 0.85 deg of plane, the ground
    // reading -0.45.
    for (int i = 0; i < 4; ++i) {
      carry.tick(three_point_in(-0.85, -0.45, 0.85, 0.0, 0.0), dt, tuning);
    }
    if (moved) {
      check("moved on since the ground was read free: the reading as it is "
            "decides (0.85 deg: engaged)",
            carry.is_roll_engaged());
    } else {
      check_not("standing where the ground read level: 0.4 deg asked is under "
                "the let-go, whatever the reading says",
                carry.is_roll_engaged());
      Real limit = carry.get().y();
      for (int i = 0; i < 80; ++i) {
        limit = carry.tick(three_point_in(-0.85, -0.45, 0.85, 0.0, 0.0), dt, tuning).y();
      }
      near("... and the roll limit walks to nothing: the split is wound out", limit, 0.0, 1.0e-6);
    }
  }
}

// Catches: roll that comes back while a three-point robot is being slowed. The roll is out at the
// speed the robot was driven at; the stick is let go, or eased; as the speed falls to where roll
// may be carried again the rule gives it back, in the middle of the braking it was taken out for (a
// simulator's finding: a stop that began with part of the roll out swung the heading further than
// one with all of it carried). The roll limit does not rise while the robot is faster than its
// stick asks, all the way down to a stand.
TEST_CASE("Level.Loop.CarryLimit.NoRollBackWhileBeingSlowed") {
  const Tuning tuning;
  const Real dt = 1.0 / 16.0;
  CarryLimit carry;
  carry.tuning.crest = false;
  carry.tuning.three_point_full_cm_s = 60.0;
  carry.tuning.three_point_none_cm_s = 70.0;
  // Standing levelled across a 5 deg fall, then driven at 100 cm/s: the roll is taken out.
  carry.tick(three_point_in(5.0, 5.0, 0.0, 0.0, 0.0), dt, tuning);
  near("standing: all of the roll limit", carry.get().y(), 6.0, 1.0e-9);
  Real limit = 0.0;
  for (int i = 0; i < 160; ++i) {
    limit = carry.tick(three_point_in(5.0, 5.0, 0.0, 100.0, 100.0), dt, tuning).y();
  }
  near("at 100 cm/s: no roll", limit, 0.0, 1.0e-3);
  // The stick let go: braked at 50 cm/s^2 to a stand. The ground reads steadily all the while
  // (may_rise).
  Real most = limit;
  for (Real speed = 100.0; speed > 0.0; speed -= 50.0 * dt) {
    most = max(most, carry.tick(three_point_in(5.0, 5.0, 0.0, speed, 0.0), dt, tuning).y());
  }
  check(text("no roll comes back while the robot is being stopped (limit %.3f "
             "deg at most)",
             most),
        most <= 1.0e-3);
  // Standing: it comes back, all of it.
  for (int i = 0; i < 160; ++i) {
    limit = carry.tick(three_point_in(5.0, 5.0, 3.0, 0.0, 0.0), dt, tuning).y();
  }
  near("standing again: all of the roll limit", limit, 6.0, 1.0e-3);
  // Out again at 100 cm/s; then slowed to a lower speed that the stick asks: back only once it is
  // there.
  for (int i = 0; i < 160; ++i) {
    carry.tick(three_point_in(5.0, 5.0, 0.0, 100.0, 100.0), dt, tuning);
  }
  near("at 100 cm/s again: no roll", carry.get().y(), 0.0, 1.0e-3);
  most = 0.0;
  for (Real speed = 100.0; speed > 46.0; speed -= 50.0 * dt) {
    most = max(most, carry.tick(three_point_in(5.0, 5.0, 0.0, speed, 40.0), dt, tuning).y());
  }
  check(text("none back while it slows to the 40 cm/s asked (%.3f deg)", most), most <= 1.0e-3);
  for (int i = 0; i < 160; ++i) {
    limit = carry.tick(three_point_in(5.0, 5.0, 0.0, 40.0, 40.0), dt, tuning).y();
  }
  near("steady at 40 cm/s: all of it back", limit, 6.0, 1.0e-3);
}

// Catches: a three-point rule that leaves PART of the roll on for good. With the roll limit a line
// between two speeds, a stick held between them carried part of the roll for as long as it was
// held: stopped there the robot swung further than with all of the roll carried (the simulator: 7
// to 9 deg from 70 to 88 cm/s with part of it out, 4 to 5.5 with all of it on, under 1.5 with
// none), and turned again as the rest came back. It is all or none: out from the one speed up, in
// from the other down, between them whichever it was; by the speed the stick asks, so that a
// start's overshoot of a speed at which roll is carried does not take it out.
TEST_CASE("Level.Loop.CarryLimit.RollAllOrNoneAtAnySteadySpeed") {
  const Tuning tuning;
  const Real dt = 1.0 / 16.0;
  const auto settle = [&](CarryLimit &carry, Real speed) {
    Real limit = 0.0;
    for (int i = 0; i < 160; ++i) {
      limit = carry.tick(three_point_in(5.0, 5.0, 0.0, speed, speed), dt, tuning).y();
    }
    return limit;
  };
  CarryLimit carry;
  carry.tuning.crest = false;
  carry.tuning.three_point_full_cm_s = 60.0;
  carry.tuning.three_point_none_cm_s = 70.0;
  carry.tick(three_point_in(5.0, 5.0, 0.0, 0.0, 0.0), dt, tuning);
  // Up through the speeds, steady at each: all of the roll under 70 cm/s, none from there.
  for (Real speed = 0.0; speed <= 120.0; speed += 5.0) {
    const Real limit = settle(carry, speed);
    near(text("rising, steady at %.0f cm/s", speed), limit, speed < 70.0 ? 6.0 : 0.0, 1.0e-3);
  }
  // Down again: none until 60 cm/s, all from there.
  for (Real speed = 120.0; speed >= 0.0; speed -= 5.0) {
    const Real limit = settle(carry, speed);
    near(text("falling, steady at %.0f cm/s", speed), limit, speed > 60.0 ? 0.0 : 6.0, 1.0e-3);
  }
  // A start to 60 cm/s that overshoots to 75 on its way: the roll stays on.
  Real least = 6.0;
  for (const Real speed : {20.0, 45.0, 65.0, 75.0, 72.0, 66.0, 62.0, 60.0, 60.0, 60.0}) {
    for (int i = 0; i < 4; ++i) {
      least = min(least, carry.tick(three_point_in(5.0, 5.0, 5.0, speed, 60.0), dt, tuning).y());
    }
  }
  near("a start to 60 cm/s that overshoots to 75: all of the roll throughout", least, 6.0, 1.0e-3);
  check_equal("... and the drive is not held for it", carry.hold_speed_cm_s(5.0, 6.0), 0.0);
  // A robot really going faster than its stick asks (run away down a slope: a third over and more):
  // out.
  settle(carry, 60.0);
  Real limit = 6.0;
  for (int i = 0; i < 160; ++i) {
    limit = carry.tick(three_point_in(5.0, 5.0, 5.0, 100.0, 60.0), dt, tuning).y();
  }
  near("at 100 cm/s with 60 asked: the roll out", limit, 0.0, 1.0e-3);
  // While the roll is being walked out for a stick that asks more, the drive is held to the speed
  // it may be carried at.
  CarryLimit held;
  held.tuning = carry.tuning;
  held.tick(three_point_in(5.0, 5.0, 5.0, 0.0, 0.0), dt, tuning);
  held.tick(three_point_in(5.0, 5.0, 5.0, 10.0, 120.0), dt, tuning);
  check_equal("full stick from a levelled stand: the drive held to the speed "
              "roll may be carried at while any is on",
              held.hold_speed_cm_s(5.0, 6.0), 60.0);
  check_equal("... and let go once the roll is out", held.hold_speed_cm_s(0.0, 6.0), 0.0);
}

// Catches: a roll limit walked up from nothing when roll comes out of the dead band. On the flat no
// roll is engaged and the limit rests at nothing; a cross fall then comes on under the robot as it
// drives. Walked up within the tilt policy from the moment the fall is worth correcting, the limit
// is behind the fall for a second and more, and the correction follows the limit, not the ground
// (the simulator: at a walk over courses whose cross fall comes and goes, the rider 2 to 3 deg off
// where the legs alone left him under 1). On the tick roll is engaged the limit is all there is.
TEST_CASE("Level.Loop.CarryLimit.RollLimitWholeOnceRollIsEngaged") {
  const Tuning tuning;
  const Real dt = 1.0 / 16.0;
  CarryLimit carry;
  carry.tuning.crest = false;
  // At a walk on the flat: nothing to correct, the roll limit at nothing.
  for (int i = 0; i < 80; ++i) {
    carry.tick(three_point_in(0.0, 0.0, 0.0, 50.0, 50.0), dt, tuning);
  }
  near("on the flat: roll not engaged, its limit at nothing", carry.get().y(), 0.0, 1.0e-9);
  // A cross fall comes on at 2.5 deg/s, to 5 deg.
  Real worst_short = 0.0;
  bool engaged = false;
  for (Real fall = 0.0; fall <= 5.0; fall += 2.5 * dt) {
    const Real limit = carry.tick(three_point_in(fall, fall, 0.0, 50.0, 50.0), dt, tuning).y();
    engaged = engaged || carry.is_roll_engaged();
    if (engaged) {
      worst_short = max(worst_short, fall - limit);
    }
  }
  check("the fall is taken up", engaged);
  check(text("from the tick roll is engaged the limit is never short of the "
             "fall (%.2f deg short at worst)",
             worst_short),
        worst_short <= 1.0e-6);
  near("... it is the whole roll limit", carry.get().y(), 6.0, 1.0e-6);
  // Not for a robot being stopped: roll engaged on the way down stays where its limit was until the
  // robot stands.
  CarryLimit stopped;
  stopped.tuning.crest = false;
  for (int i = 0; i < 80; ++i) {
    stopped.tick(three_point_in(0.0, 0.0, 0.0, 50.0, 50.0), dt, tuning);
  }
  Real most = 0.0;
  for (Real speed = 50.0; speed > 4.0; speed -= 50.0 * dt) {
    most = max(most, stopped.tick(three_point_in(3.0, 3.0, 0.0, speed, 0.0), dt, tuning).y());
  }
  check(text("a fall met while being stopped: no roll limit before the robot "
             "stands (%.3f deg)",
             most),
        stopped.is_roll_engaged() && most <= 1.0e-6);
}

// Catches: a robot that is a little over the speed its stick asks taken for one being slowed. The
// roll limit does not rise while a three-point robot is coming down to what its stick asks; "coming
// down" was any speed over the ask by more than a crawl. A robot at half stick (57 cm/s asked and
// made) whose path folds onto a cross fall gains a few cm/s as the ground tips under it: 62 cm/s on
// the very ticks the fall comes out of the dead band. The roll target was pinned to the limit's
// nothing, the one tick on which the limit is given whole was spent, and the fall stood in the base
// for two seconds, the speed cap slowing the robot for it meanwhile (a simulator's finding: the
// rider 3.3 deg off where 0.7 was left before the rule). A robot that has been at the speed asked
// is not coming down to it until its stick asks less, or it is faster than a start's overshoot of
// what is asked. In either direction of travel.
TEST_CASE("Level.Loop.CarryLimit.RollLimitWholeForARobotJustOverItsAsk") {
  const Tuning tuning;
  const Real dt = 1.0 / 16.0;
  // The speeds a fold onto a cross fall gave (cm/s), one a tick, and the fall as it came on (deg).
  const Real asked = 56.84;
  const Real speeds[] = {56.82, 57.5,  58.49, 60.2,  61.72, 62.1, 62.35,
                         61.5,  60.27, 59.0,  57.79, 56.2,  54.61};
  const Real falls[] = {0.04, 0.2, 0.37, 0.7, 0.99, 1.4, 1.76, 2.15, 2.52, 2.7, 2.89, 2.95, 3.02};
  for (const Real way : {1.0, -1.0}) {
    const std::string trial = way > 0.0 ? "forwards" : "backwards";
    CarryLimit carry;
    carry.tuning.crest = false;
    // Steady on the flat at half stick.
    for (int i = 0; i < 80; ++i) {
      carry.tick(three_point_in(0.0, 0.0, 0.0, way * 56.8, asked), dt, tuning);
    }
    near(trial + ": on the flat the roll limit rests at nothing", carry.get().y(), 0.0, 1.0e-9);
    Real worst_short = 0.0;
    bool engaged = false;
    for (int i = 0; i < count(speeds); ++i) {
      const Real limit =
          carry
              .tick(three_point_in(way * falls[i], way * falls[i], 0.0, way * speeds[i], asked), dt,
                    tuning)
              .y();
      engaged = engaged || carry.is_roll_engaged();
      if (engaged) {
        worst_short = max(worst_short, falls[i] - limit);
      }
    }
    check(trial + ": the fall is taken up", engaged);
    check(text("%s: a few cm/s over the ask as the fall comes on, the limit is "
               "never short of the fall (%.2f deg short at worst)",
               trial, worst_short),
          worst_short <= 1.0e-6);
    check_not(trial + ": ... and the roll is not out for the speed", carry.is_roll_out());

    // The same fall met with the stick eased to 40 cm/s on the way: the robot IS coming down, and
    // gets no roll limit until it is at the speed asked.
    CarryLimit eased;
    eased.tuning.crest = false;
    for (int i = 0; i < 80; ++i) {
      eased.tick(three_point_in(0.0, 0.0, 0.0, way * 56.8, asked), dt, tuning);
    }
    Real most = 0.0;
    for (Real speed = 56.8; speed > 44.0; speed -= 30.0 * dt) {
      most = max(
          most,
          eased.tick(three_point_in(way * 3.0, way * 3.0, 0.0, way * speed, 40.0), dt, tuning).y());
    }
    check(text("%s: the stick eased to 40 cm/s: no roll limit while the robot "
               "comes down to it (%.3f deg)",
               trial, most),
          eased.is_roll_engaged() && most <= 1.0e-6);
    Real limit = 0.0;
    for (int i = 0; i < 160; ++i) {
      limit =
          eased.tick(three_point_in(way * 3.0, way * 3.0, 0.0, way * 40.0, 40.0), dt, tuning).y();
    }
    near(trial + ": ... and all of it once it is there", limit, 6.0, 1.0e-3);

    // A stick eased slowly, a little a tick, under a robot that lags it, the fall met part of the
    // way down: coming down all the same.
    CarryLimit slowly;
    slowly.tuning.crest = false;
    for (int i = 0; i < 80; ++i) {
      slowly.tick(three_point_in(0.0, 0.0, 0.0, way * 56.8, asked), dt, tuning);
    }
    most = 0.0;
    for (Real less = asked; less > 30.0; less -= 0.5) {
      const Real fall = less < 50.0 ? way * 3.0 : 0.0;
      most = max(
          most,
          slowly.tick(three_point_in(fall, fall, 0.0, way * (less + 6.0), less), dt, tuning).y());
    }
    check(text("%s: a stick eased slowly under a robot 6 cm/s behind it: no "
               "roll limit on the way down (%.3f deg)",
               trial, most),
          most <= 1.0e-6);

    // A robot that was at its ask and has run away to twice it (down a slope, its stick as it was):
    // it is coming down again, and gets no roll limit until it is back at the speed asked.
    CarryLimit ran;
    ran.tuning.crest = false;
    for (int i = 0; i < 80; ++i) {
      ran.tick(three_point_in(0.0, 0.0, 0.0, way * 20.0, 20.0), dt, tuning);
    }
    for (int i = 0; i < 16; ++i) {
      ran.tick(three_point_in(0.0, 0.0, 0.0, way * 40.0, 20.0), dt, tuning);
    }
    most = 0.0;
    for (Real speed = 40.0; speed > 24.0; speed -= 10.0 * dt) {
      most = max(
          most,
          ran.tick(three_point_in(way * 3.0, way * 3.0, 0.0, way * speed, 20.0), dt, tuning).y());
    }
    check(text("%s: run away to twice the 20 cm/s asked: no roll limit while "
               "it comes back down (%.3f deg)",
               trial, most),
          ran.is_roll_engaged() && !ran.is_roll_out() && most <= 1.0e-6);
  }
}
