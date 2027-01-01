// Tests for the curb controller's per-wheel planner, its kinematic dry run and its executor, closed
// round a kinematic robot.
//
// On the made-up robot and curbs of made_up_robot.hpp: no robot's own.

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <initializer_list>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <random>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include "check.hpp"
#include "made_up_robot.hpp"

#include "rammp_curb/back_out.hpp"
#include "rammp_curb/executor.hpp"
#include "rammp_curb/plan_task.hpp"
#include "rammp_curb/planner.hpp"
#include "rammp_curb/robot_model.hpp"
#include "rammp_curb/schedule.hpp"
#include "rammp_curb/speed_law.hpp"
#include "rammp_curb/terrain_fit.hpp"
#include "rammp_curb_sim/dry_run.hpp"
#include "rammp_linkage/four_bar_spec.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/clock.hpp"
#include "rammp_support/lists.hpp"
#include "rammp_support/scope.hpp"
#include "rammp_support/setting.hpp"
#include "rammp_support/text.hpp"
#include "rammp_support/threads.hpp"

using namespace rammp;
using namespace rammp::test;
using namespace rammp::curb;
using namespace rammp::curb::made_up;

namespace {
/**
 * The chassis rising under each lift (Curb.RiseEarly 0) for the tests of what the executor does
 * when a landing is late or a lift stalls under a rising chassis; restored after.
 */
struct ScopedRiseEarlyOff {
  SettingFor not_early{"Curb.RiseEarly", 0};
};
/**
 * A plan's query at a sample: its sets off the ground and on the far side,
 * the centre wheels' fore/aft, its attitude.
 */
rammp::curb::InstantQuery plan_query_at(const rammp::curb::CurbSchedule &s,
                                        const rammp::curb::ScheduleSample &sm) {
  rammp::curb::InstantQuery q;
  q.s = sm.s;
  q.pitch_deg = sm.pitch_deg;
  q.roll_deg = sm.roll_deg;
  q.airborne = sm.airborne_mask;
  for (int i = 0; i < count(s.wheels); ++i) {
    if (!((sm.airborne_mask >> i) & 1u) && sm.s >= s.wheels[i].s_loaded) {
      q.on_far |= 1u << i;
    }
    // Off the ground from its touchdown until loaded (a sample stands for
    // half a sample either side): touching down.
    if (((sm.airborne_mask >> i) & 1u) && sm.s + 0.5 * s.sample_cm >= s.wheels[i].s_down) {
      q.touching |= 1u << i;
    }
  }
  q.x[kPlanCl] = sm.x[0];
  q.x[kPlanCr] = sm.x[1];
  // A planned seat is held where the plan has it; otherwise each instant
  // chooses, as the planner's did.
  if (s.seat_planned) {
    q.seat_x = sm.seat_x;
  }
  return q;
}

/**
 * A sample's wheels off the ground for the gait: its airborne set less the centre wheels down, not
 * yet loaded, its plan has carry for their rear's lift (WheelPlan::touch_suffices_mask).
 */
std::uint32_t gait_airborne(const rammp::curb::PlanModel &m, const rammp::curb::CurbSchedule &s,
                            const rammp::curb::ScheduleSample &sm) {
  rammp::curb::InstantQuery q;
  q.airborne = sm.airborne_mask;
  rammp::curb::carry_touching_centres(m, q, s.carried_at(sm.s, sm.airborne_mask));
  return q.airborne;
}

/**
 * Every sample from the level-in on, as the planner says it verified it:
 * re-evaluated with the per-instant model at the planned height.
 */
void plan_check_samples(const rammp::curb::PlannerInput &in, const rammp::curb::CurbSchedule &s,
                        const std::string &what) {
  rammp::curb::PlannerInput at = in;
  rammp::curb::at_plan_origin(at, s);
  const rammp::curb::PlanModel m(at);
  const Tuning &t = in.tuning;
  int bad = 0;
  for (const rammp::curb::ScheduleSample &sm : s.samples) {
    if (sm.approach) {
      continue;
    }
    rammp::curb::InstantQuery q = plan_query_at(s, sm);
    rammp::curb::carry_touching_centres(m, q, s.carried_at(sm.s, q.airborne));
    const rammp::curb::InstantResult r = m.evaluate(q, sm.b, true);
    std::string why;
    if (!r.reach) {
      why += " a leg cannot reach;";
    }
    if (r.margin < t.min_stability_margin - 1e-6) {
      why += text(" margin %.3f;", r.margin);
    }
    if (!nearly_equal(r.margin, sm.margin, 1e-6)) {
      why += text(" margin %.4f against the planned %.4f;", r.margin, sm.margin);
    }
    if (sm.b < r.lo - 1e-6 || sm.b > r.hi + 1e-6) {
      why += text(" chassis %.2f outside %.2f..%.2f;", sm.b, r.lo, r.hi);
    }
    if (sm.b_hi - sm.b_lo < t.min_corridor_cm - 1e-6) {
      why += text(" corridor %.2f;", sm.b_hi - sm.b_lo);
    }
    for (int i = 0; i < count(s.wheels); ++i) {
      const rammp::curb::WheelPlan &w = s.wheels[i];
      const double d = m.distance_past(i, sm.s, r.leg_x[i]);
      if (!((sm.airborne_mask >> i) & 1u) && d > w.d_up + 1e-6 && d < w.d_down - 1e-6) {
        why += text(" %s on the ground in its window (%.1f);", plan_leg_name[i], d);
      }
    }
    if (rammp::curb::is_forbidden_set(in.model, gait_airborne(m, s, sm),
                                      in.terrain.step_height_cm >= 0.0f)) {
      why += text(" forbidden set %x;", sm.airborne_mask);
    }
    if (!why.empty() && bad++ < 5) {
      fail(text("%s at %.0f cm:%s", what, sm.s, why));
    }
  }
  check_equal(text("%s: samples that fail re-evaluation", what), bad, 0);
}

/**
 * The rate limits, between samples in time at the planned speed (each sample-to-sample step taken
 * at its mean speed, as the planner times it; the walks, as the planner bounds them, at the faster
 * end's). The tilt everywhere, to the limits themselves (its S-curves are exact in time); the
 * chassis and the walks from the level-in on, but over a planned stop's dwell (a re-pose at rest,
 * through which the tilt holds).
 */
void plan_check_rates(const rammp::curb::PlannerInput &in, const rammp::curb::CurbSchedule &s,
                      const std::string &what) {
  const Tuning &t = in.tuning;
  const double floor = t.min_speed_fraction * t.drive_speed;
  int bad = 0;
  Vec2d last_rate = Vec2d{};
  double last_dt = 0.0;
  for (int k = 1; k < count(s.samples); ++k) {
    const rammp::curb::ScheduleSample &a = s.samples[k - 1];
    const rammp::curb::ScheduleSample &b = s.samples[k];
    const double v = max(0.5, max(a.v, b.v));
    const double dt = s.sample_cm / v;
    const double dt_mean = s.sample_cm / max(0.5, 0.5 * (a.v + b.v));
    std::string why;
    // The base's turn, pitch and roll together.
    const Vec2d rate((b.pitch_deg - a.pitch_deg) / dt_mean, (b.roll_deg - a.roll_deg) / dt_mean);
    if (length(rate) > t.tilt_rate_deg_per_sec * (1.0 + 1e-6) + 1e-6) {
      why += text(" tilt rate %+.3f / %+.3f deg/s;", rate.x(), rate.y());
    }
    // The rate's change between steps, over the time between their
    // middles.
    const double accel =
        last_dt > 0.0 ? length((rate - last_rate) / (0.5 * (dt_mean + last_dt))) : 0.0;
    if (accel > t.tilt_accel_deg_per_sec2 * (1.0 + 1e-6) + 1e-6) {
      why += text(" tilt acceleration %.3f deg/s^2;", accel);
    }
    if ((a.stop || b.stop) && length(rate) > 1e-9) {
      why += " tilt changing through a planned stop;";
    }
    last_rate = rate;
    last_dt = dt_mean;
    if (!a.approach && !a.stop) {
      if (abs(b.b - a.b) > t.base_height_speed * dt + 1e-6) {
        why += text(" chassis %.2f cm/s;", abs(b.b - a.b) / dt);
      }
      const bool near_rest = min(a.v, b.v) < 0.5 * floor && s.planned_stops > 0;
      for (int side = 0; side < 2; ++side) {
        const int leg = side == 0 ? kPlanCl : kPlanCr;
        const double dx = b.x[side] - a.x[side];
        const bool air = ((a.airborne_mask >> leg) & 1u) && ((b.airborne_mask >> leg) & 1u);
        // (A planted wheel's aft walk within the planner's own rule: up a
        // curb with the hand-off it may stand still on the ground.)
        const double aft_most =
            air || near_rest
                ? t.center_shift_speed * dt
                : min(t.center_shift_speed * dt, rammp::curb::max_aft_walk_per_cm_now(
                                                     in.terrain.step_height_cm >= 0.0f, in.model) *
                                                     s.sample_cm);
        if (dx > t.center_shift_speed * dt + 1e-6 || -dx > aft_most + 1e-6) {
          why += text(" %s walks %.2f cm in %.3f s;", plan_leg_name[leg], dx, dt);
        }
      }
    }
    if (!why.empty() && bad++ < 5) {
      fail(text("%s at %.0f cm:%s", what, b.s, why));
    }
  }
  check_equal(text("%s: samples over a rate limit", what), bad, 0);
}

/** Each wheel's crossing in order: lift, clear, land, down, loaded. */
void plan_check_wheels(const rammp::curb::CurbSchedule &s, const std::string &what) {
  for (int i = 0; i < count(s.wheels); ++i) {
    const rammp::curb::WheelPlan &w = s.wheels[i];
    check(text("%s: %s lifts (%.1f), is clear (%.1f), lands (%.1f), is down (%.1f) and loaded "
               "(%.1f) in order",
               what, plan_leg_name[i], w.s_lift_start, w.s_clear, w.s_land, w.s_down, w.s_loaded),
          w.s_lift_start <= w.s_clear && w.s_clear < w.s_land && w.s_land <= w.s_down &&
              w.s_down <= w.s_loaded);
  }
}

std::string plan_dump(const rammp::curb::CurbSchedule &s) {
  std::string out = text("class %s: %s\n", rammp::curb::plan_class_name(s.plan_class), s.summary);
  for (const std::string &l : s.lines) {
    out += l + "\n";
  }
  return out;
}

/** The plan, with its lines as test info. */
rammp::curb::CurbSchedule plan_and_log(const rammp::curb::PlannerInput &in,
                                       const std::string &what) {
  rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
  note(text("%s: %s", what, plan_dump(s)));
  return s;
}

/**
 * The highest centre-wheel fore/aft (each side) while both front corners
 * are off the ground; -inf where they never are together.
 */
Vec2d plan_centres_with_fronts_up(const rammp::curb::CurbSchedule &s) {
  Vec2d most(-std::numeric_limits<double>::max(), -std::numeric_limits<double>::max());
  for (const rammp::curb::ScheduleSample &sm : s.samples) {
    if (!sm.approach && ((sm.airborne_mask >> kPlanFl) & 1u) &&
        ((sm.airborne_mask >> kPlanFr) & 1u)) {
      most[0] = max(most.x(), sm.x[0]);
      most[1] = max(most.y(), sm.x[1]);
    }
  }
  return most;
}
/** A robot on the near side of a step (cm) between two graded sides, standing on it as on the flat. */
rammp::curb::PlannerInput plan_on_grades(double step, double approach, const Vec2d &near_deg,
                                         const Vec2d &far_deg) {
  const double a = deg_to_rad(approach);
  const Vec2d nrm(cos(a), sin(a)), edge(-nrm.y(), nrm.x());
  const auto graded = [&](const Vec2d &deg) { // (towards the curb and along it)
    return nrm * tan(deg_to_rad(deg.x())) + edge * tan(deg_to_rad(deg.y()));
  };
  rammp::curb::PlannerInput in = plan_robot();
  in.terrain = plan_terrain(step, approach, graded(near_deg), graded(far_deg));
  const Vec2d grade = in.terrain.near_side.gradient;
  in.attitude_deg = Vec2d(rad_to_deg(atan(grade.x())),
                          rad_to_deg(atan2(grade.y(), std::sqrt(1.0 + grade.x() * grade.x()))));
  in.origin_z = kPlanStandCm * std::sqrt(1.0 + dot(grade, grade));
  return in;
}

/** The made-up robot with a seat that is moved to keep it standing, on its near side of terrain. */
rammp::curb::PlannerInput plan_seated_on(const rammp::curb::Terrain &terrain) {
  rammp::curb::PlannerInput in = plan_on(terrain);
  in.tuning.leg_speed = 60.0f;
  in.tuning.leg_acceleration = 800.0f;
  in.tuning.center_shift_speed = 45.0f;
  rammp::curb::ModelSeat &seat = in.model.seat;
  seat.has = true;
  seat.zero_pivot = Vec2d(0.0, 30.0);
  seat.mechanism_mass_kg = 5.0;
  seat.payload_mass_kg = 40.0;
  seat.payload_offset = Vec2d(0.0, 40.0);
  seat.height_cm = 40.0;
  seat.x_range = Vec2d(-20.0, 27.0);
  seat.shift_speed_cm_s = 30.0;
  return in;
}

} // namespace

TEST_CASE("Curb.Planner.FlatSquareUp") {
  // The made-up legs are what the tests take them for.
  rammp::curb::FourBarTable front, rear;
  check("front 4-bar builds", front.build(plan_corner_leg(1.0)));
  check("rear 4-bar builds", rear.build(plan_corner_leg(-1.0)));
  check("front reaches -14..11",
        front.height_range().x() < -14.0 && front.height_range().y() > 11.0);
  check("rear mirrors front", nearly_equal(front.x_at(-2.0), -rear.x_at(-2.0), 1e-6));

  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  const rammp::curb::CurbSchedule s = plan_and_log(in, "Square up");
  check_equal("planned level", std::string(rammp::curb::plan_class_name(s.plan_class)),
              std::string("level"));
  check("at or above the floor",
        s.v_floor >= in.tuning.min_speed_fraction * in.tuning.drive_speed - 1e-6);
  check("margin at least MinStabilityMargin",
        s.min_margin >= in.tuning.min_stability_margin - 1e-6);
  check("corridor at least MinCorridorCm",
        s.narrowest_corridor_cm >= in.tuning.min_corridor_cm - 1e-6);
  check_equal("no tilt", s.planned_max_tilt_deg, 0.0);
  check_equal("no planned stop", s.planned_stops, 0);
  plan_check_wheels(s, "Square up");
  // Front, then centre, then rear, both sides together (square on).
  check("the front corners clear before the centre wheels, they before the rears",
        s.wheels[kPlanFl].s_clear < s.wheels[kPlanCl].s_clear &&
            s.wheels[kPlanCl].s_clear < s.wheels[kPlanRl].s_clear &&
            s.wheels[kPlanFr].s_clear < s.wheels[kPlanCr].s_clear &&
            s.wheels[kPlanCr].s_clear < s.wheels[kPlanRr].s_clear);
  check("square on, the two sides together",
        abs(s.wheels[kPlanFl].s_clear - s.wheels[kPlanFr].s_clear) <= 1.0);
  plan_check_samples(in, s, "Square up");
  plan_check_rates(in, s, "Square up");
}

TEST_CASE("Curb.Planner.FlatSquareDown") {
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", false));
  const rammp::curb::CurbSchedule s = plan_and_log(in, "Square down");
  check_equal("planned level", std::string(rammp::curb::plan_class_name(s.plan_class)),
              std::string("level"));
  check("at or above the floor",
        s.v_floor >= in.tuning.min_speed_fraction * in.tuning.drive_speed - 1e-6);
  plan_check_wheels(s, "Square down");
  // Descending, a wheel lifts off the high side just short of the lip and
  // lands a radius and drop_clearance past it: its window is the lip's.
  const rammp::curb::WheelPlan &f = s.wheels[kPlanFl];
  check_equal("descending, a wheel's window opens EdgeMargin short of the lip", f.d_up,
              -static_cast<double>(in.tuning.edge_margin), 1e-6);
  check_equal("and closes DropClearance plus its radius past it", f.d_down,
              in.tuning.drop_clearance + kPlanRadius, 1e-6);
  plan_check_samples(in, s, "Square down");
  plan_check_rates(in, s, "Square down");
}

TEST_CASE("Curb.Planner.Angle30") {
  for (const bool neg : {false, true}) {
    const char *id = neg ? "ObliqueNeg30" : "Oblique30";
    const rammp::curb::PlannerInput in = plan_on(plan_scenario(id, true));
    const rammp::curb::CurbSchedule s = plan_and_log(in, id);
    check_equal(text("%s: planned level", id),
                std::string(rammp::curb::plan_class_name(s.plan_class)), std::string("level"));
    check(text("%s: at or above the floor", id),
          s.v_floor >= in.tuning.min_speed_fraction * in.tuning.drive_speed - 1e-6);
    plan_check_wheels(s, id);
    // The side whose wheels meet the edge first leads on every axle: +Y at
    // +30 deg, -Y at -30.
    const int pairs[3][2] = {{kPlanFl, kPlanFr}, {kPlanCl, kPlanCr}, {kPlanRl, kPlanRr}};
    for (const auto &pair : pairs) {
      const int first = neg ? pair[0] : pair[1], second = neg ? pair[1] : pair[0];
      check(text("%s: %s crosses before %s", id, plan_leg_name[first], plan_leg_name[second]),
            s.wheels[first].s_clear < s.wheels[second].s_clear - 10.0);
    }
    // Each wheel's window from its own axle: (w_t / 2) |sin 30| = 1.5 cm wider
    // on the far side, and R cos 30 + 1.5 on the near one.
    const rammp::curb::WheelPlan &w = s.wheels[kPlanFr];
    check_equal(text("%s: lambda", id), w.lambda, 1.5, 1e-6);
    check_equal(text("%s: eps", id), w.eps, kPlanRadius * cos(deg_to_rad(30.0)) + 1.5, 1e-6);
    plan_check_samples(in, s, id);
    plan_check_rates(in, s, id);
  }
}

TEST_CASE("Curb.Planner.AngleNeg30") {
  // A -30 deg plan is the +30 deg one mirrored: the same timing, sides
  // swapped.
  const rammp::curb::CurbSchedule p =
      rammp::curb::plan_crossing(plan_on(plan_scenario("Oblique30", true)));
  const rammp::curb::CurbSchedule n =
      rammp::curb::plan_crossing(plan_on(plan_scenario("ObliqueNeg30", true)));
  check_equal("both level", std::string(rammp::curb::plan_class_name(n.plan_class)),
              std::string(rammp::curb::plan_class_name(p.plan_class)));
  const int mirror[6] = {kPlanFr, kPlanFl, kPlanCr, kPlanCl, kPlanRr, kPlanRl};
  for (int i = 0; i < 6; ++i) {
    check_equal(text("%s's window entry mirrors", plan_leg_name[i]), n.wheels[i].s_clear,
                p.wheels[mirror[i]].s_clear, 1.0);
    check_equal(text("%s's landing mirrors", plan_leg_name[i]), n.wheels[i].s_land,
                p.wheels[mirror[i]].s_land, 1.0);
  }
  check_equal("the same floor", n.v_floor, p.v_floor, 1.0);
}

TEST_CASE("Curb.Planner.NoForbiddenSets") {
  // The forbidden sets are the model's, not a table: standing still on flat ground, a same-side
  // corner and centre, both fronts and a centre, a centre and both rears leave the robot under the
  // margin, every single wheel and the centre pair do not ...
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  const rammp::curb::PlanModel m(in);
  auto margin = [&](std::uint32_t up) {
    rammp::curb::InstantQuery q;
    q.s = 0.0;
    q.airborne = up;
    return m.evaluate(q, kPlanStandCm).margin;
  };
  const std::uint32_t forbidden[] = {(1u << kPlanFl) | (1u << kPlanCl),
                                     (1u << kPlanFr) | (1u << kPlanCr),
                                     (1u << kPlanCl) | (1u << kPlanRl),
                                     (1u << kPlanCr) | (1u << kPlanRr),
                                     (1u << kPlanFl) | (1u << kPlanFr) | (1u << kPlanCl),
                                     (1u << kPlanCl) | (1u << kPlanRl) | (1u << kPlanRr)};
  for (const std::uint32_t up : forbidden) {
    check(text("set %x: the model forbids it (%.2f cm)", up, margin(up)),
          margin(up) < in.tuning.min_stability_margin);
    check(text("set %x: so does IsForbiddenSet", up),
          rammp::curb::is_forbidden_set(in.model, up, true));
  }
  for (int i = 0; i < 6; ++i) {
    check(text("%s alone is allowed (%.2f cm)", plan_leg_name[i], margin(1u << i)),
          margin(1u << i) >= in.tuning.min_stability_margin);
  }
  check("both centres are allowed",
        margin((1u << kPlanCl) | (1u << kPlanCr)) >= in.tuning.min_stability_margin);
  // ... and no plan ever lifts one.
  for (const char *id : {"Square", "Oblique30", "ObliqueNeg30"}) {
    for (const bool up : {true, false}) {
      const rammp::curb::CurbSchedule s =
          rammp::curb::plan_crossing(plan_on(plan_scenario(id, up)));
      int count = 0;
      for (const rammp::curb::ScheduleSample &sm : s.samples) {
        count += !sm.approach && rammp::curb::is_forbidden_set(in.model, sm.airborne_mask, up);
      }
      check_equal(text("%s %s: samples with a forbidden set up", id, up ? "up" : "down"), count, 0);
    }
  }
}

TEST_CASE("Curb.Planner.VerifyEveryCm") {
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Oblique30", false));
  const rammp::curb::CurbSchedule s = plan_and_log(in, "Oblique30 down");
  check("planned", s.is_valid());
  check_equal("one sample per cm", s.sample_cm, 1.0);
  bool spaced = count(s.samples) > 100;
  for (int k = 0; k < count(s.samples); ++k) {
    spaced = spaced && nearly_equal(s.samples[k].s, static_cast<double>(k), 1e-9);
  }
  check("every sample 1 cm on from the last", spaced);
  check("past the last landing", s.samples.back().s >= s.wheels[kPlanRl].s_loaded &&
                                     s.samples.back().s >= s.wheels[kPlanRr].s_loaded);
  plan_check_samples(in, s, "Oblique30 down");
}

TEST_CASE("Curb.Planner.FloorRespected") {
  // A floor the crossing cannot keep, no tilt and no stop: refused, saying so.
  rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  in.tuning.min_speed_fraction = 0.95f;
  in.tuning.max_planned_tilt_deg = 0.0f;
  in.tuning.allow_planned_stop = false;
  const rammp::curb::CurbSchedule s = plan_and_log(in, "Square up, floor 95 %");
  check_equal("refused", std::string(rammp::curb::plan_class_name(s.plan_class)),
              std::string("refused"));
  check("naming the floor", mentions(s.summary, "floor"));
  // A slow crossing allowed: planned level, under that floor.
  in.tuning.allow_slow_crossing = true;
  const rammp::curb::CurbSchedule slow = plan_and_log(in, "Square up, floor 95 %, slow allowed");
  check_equal("planned level when allowed slow",
              std::string(rammp::curb::plan_class_name(slow.plan_class)), std::string("level"));
  check("and slower than that floor", slow.v_floor < 0.95 * in.tuning.drive_speed);
  // Slow, never stopped: a cap that would bring it to rest is no plan (a stop
  // is planned, counted and said, or not made).
  bool risen_slow = false, moving = true;
  for (int k = 0; k + 1 < count(slow.samples); ++k) {
    risen_slow = risen_slow || slow.samples[k + 1].v <= slow.samples[k].v;
    moving = moving && (!risen_slow || slow.samples[k].stop ||
                        slow.samples[k].v > rammp::curb::kStopSpeedCmS);
  }
  check(text("never at rest but at a planned stop (floor %.2f cm/s, %d planned)", slow.v_floor,
             slow.planned_stops),
        moving);
  // The default floor holds every planned speed once risen.
  const rammp::curb::PlannerInput d = plan_on(plan_scenario("Square", true));
  const rammp::curb::CurbSchedule p = rammp::curb::plan_crossing(d);
  const double floor = d.tuning.min_speed_fraction * d.tuning.drive_speed;
  bool risen = false, ok = true;
  for (int k = 0; k + 1 < count(p.samples); ++k) {
    risen = risen || p.samples[k + 1].v <= p.samples[k].v;
    ok = ok && (!risen || p.samples[k].v >= floor - 1e-6);
  }
  check("never under the floor once risen", ok);
}

TEST_CASE("Curb.Planner.FloorHeadroom") {
  // The planner keeps headroom over the floor where the crossing has it: of level plans the one
  // with the most floor up to Curb.PreferFloor's share of it (the walking knots tried on while the
  // best is under that), then the widest corridor, then the most margin -- never a lower floor, nor
  // a class worse, than the first level plan found gives, on every test terrain both ways.
  AnySetting *prefer = AnySetting::find("Curb.PreferFloor");
  if (!check_there("Curb.PreferFloor", prefer)) {
    return;
  }
  const float prefer_was = static_cast<float>(prefer->number());
  int higher = 0;
  auto rank = [](rammp::curb::PlanClass c) {
    return c == rammp::curb::PlanClass::LEVEL
               ? 3
               : (c == rammp::curb::PlanClass::TILT
                      ? 2
                      : (c == rammp::curb::PlanClass::PLANNED_STOP ? 1 : 0));
  };
  for (const char *id :
       {"Square", "Oblique30", "ObliqueNeg30", "RoadFalls", "SidewalkRises", "SidewalkTwisted"}) {
    for (const bool up : {true, false}) {
      const std::string what = text("%s %s", id, up ? "up" : "down");
      const rammp::curb::PlannerInput in = plan_on(plan_scenario(id, up));
      prefer->set_number(0.0f);
      const rammp::curb::CurbSchedule before = rammp::curb::plan_crossing(in);
      prefer->set_number(prefer_was > 0.0f ? prefer_was : 1.3f);
      const rammp::curb::CurbSchedule after = rammp::curb::plan_crossing(in);
      check(text("%s: %s floor %.2f, then %s floor %.2f: no class worse", what,
                 rammp::curb::plan_class_name(before.plan_class), before.v_floor,
                 rammp::curb::plan_class_name(after.plan_class), after.v_floor),
            rank(after.plan_class) >= rank(before.plan_class));
      if (before.plan_class == rammp::curb::PlanClass::LEVEL &&
          after.plan_class == rammp::curb::PlanClass::LEVEL) {
        check(text("%s: level both, the floor no lower (%.2f, then %.2f)", what, before.v_floor,
                   after.v_floor),
              after.v_floor >= before.v_floor - 0.05);
        higher += after.v_floor > before.v_floor + 0.25 ? 1 : 0;
        plan_check_samples(in, after, what);
      }
    }
  }
  prefer->set_number(prefer_was);
  // Reported, not required: on this made-up robot the preference raises the floor on none of these
  // terrains (the count is 0), so nothing here would fail were the planner to stop reading
  // Curb.PreferFloor. A terrain on which it does raise the floor would let the count be required.
  note(text("a higher floor on %d of the level crossings", higher));
}

TEST_CASE("Curb.Planner.AnchorPlanOrigin") {
  // The plan's origin moved back along the heading, under a sample, so that the travel from it to
  // the edge is a whole number of samples and the phase's share of one -- on a road falling towards
  // the edge at an angle, the origin's height following the near surface -- and left as it is with
  // no terrain, heading away from the edge, past it, or already so.
  const Terrain terrain = plan_scenario("RoadFalls", true);
  for (const double phase : {0.0, 0.25, 0.5}) {
    for (const double start : {0.0, 0.1, 0.37, 0.5, 0.93}) {
      rammp::curb::PlannerInput in = plan_on(terrain);
      in.origin = Vec2d(-start, 0.0);
      in.origin_z = kPlanStandCm + terrain.near_side.height_at(in.origin);
      const rammp::curb::PlannerInput was = in;
      const bool moved = rammp::curb::anchor_plan_origin(in, 1.0, phase);
      const double to_edge = -in.terrain.distance_past_edge(in.origin);
      const double whole = to_edge - phase;
      const double back = dot(was.origin - in.origin, in.heading);
      const std::string what =
          text("phase %.2f, from %.2f cm back: %.4f cm to the edge, moved %.4f back", phase, start,
               to_edge, back);
      check(what + ": the edge a whole number of samples and the phase on",
            nearly_equal(whole, rammp::round(whole), 1e-6));
      check(what + ": moved back under a sample, along the heading",
            back >= -1e-9 && back < 1.0 && abs(in.origin.y() - was.origin.y()) < 1e-9);
      check(what + ": moved only where it was not so", moved == (back > 1e-9));
      check_equal(what + ": the origin's height on the near surface",
                  in.origin_z - terrain.near_side.height_at(in.origin), kPlanStandCm, 1e-6);
    }
  }
  rammp::curb::PlannerInput away = plan_on(terrain);
  away.origin = Vec2d(-0.3, 0.0);
  away.heading = Vec2d(-1.0, 0.0);
  check_not("heading away from the edge: unchanged",
            rammp::curb::anchor_plan_origin(away, 1.0, 0.0));
  rammp::curb::PlannerInput past = plan_on(terrain);
  past.origin = Vec2d(kPlanEdgeCm + 10.3, 0.0);
  check_not("past the edge: unchanged", rammp::curb::anchor_plan_origin(past, 1.0, 0.0));
  rammp::curb::PlannerInput none = plan_robot();
  none.origin = Vec2d(-0.3, 0.0);
  check_not("no terrain: unchanged", rammp::curb::anchor_plan_origin(none, 1.0, 0.0));
}

TEST_CASE("Curb.Planner.StartShiftSamePlan") {
  // A start a fraction of a sample further back draws the same plan: the same class, and its tilt
  // and floor within 0.05 -- its samples lie on the terrain (two grids, Curb.AnchorGrid 2), not on
  // wherever the robot stands. Planned from where it stands (AnchorGrid 0) the plans move with the
  // start: the test tells the two apart. (Without the rise from the stance, Curb.RiseFromStance:
  // that ramps the chassis from where the robot stands, so the start's own fraction of a sample
  // shows in it.)
  SettingFor no_rise("Curb.RiseFromStance", 0);
  AnySetting *grid = AnySetting::find("Curb.AnchorGrid");
  if (!check_there("Curb.AnchorGrid", grid)) {
    return;
  }
  const int grid_was = static_cast<int>(grid->number());
  int moved[2] = {0, 0};
  for (const int mode : {2, 0}) {
    grid->set_number(mode);
    for (const char *id : {"Square", "Oblique30", "RoadFalls", "SidewalkRises"}) {
      for (const bool up : {true, false}) {
        rammp::curb::PlannerInput in = plan_on(plan_scenario(id, up));
        in.tuning.max_planned_tilt_deg = 6.0f;
        const rammp::curb::CurbSchedule first = rammp::curb::plan_crossing(in);
        for (int tenth = 1; tenth <= 9; ++tenth) {
          rammp::curb::PlannerInput back = in;
          back.origin[0] -= 0.1 * tenth;
          back.origin_z += in.terrain.near_side.height_at(back.origin) -
                           in.terrain.near_side.height_at(in.origin);
          const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(back);
          const bool same = s.plan_class == first.plan_class &&
                            abs(s.planned_max_tilt_deg - first.planned_max_tilt_deg) <= 0.05 &&
                            abs(s.v_floor - first.v_floor) <= 0.05;
          moved[mode == 2 ? 0 : 1] += same ? 0 : 1;
          if (mode == 2) {
            check(
                text("%s %s, %.1f cm back: %s %.2f deg floor %.2f, against %s %.2f deg floor %.2f",
                     id, up ? "up" : "down", 0.1 * tenth,
                     rammp::curb::plan_class_name(s.plan_class), s.planned_max_tilt_deg, s.v_floor,
                     rammp::curb::plan_class_name(first.plan_class), first.planned_max_tilt_deg,
                     first.v_floor),
                same);
          }
        }
      }
    }
  }
  grid->set_number(grid_was);
  note(text("plans that moved with a start a fraction of a sample back: %d on the grids, %d from "
            "where the robot stands",
            moved[0], moved[1]));
  check("planned from where the robot stands, some plan moves with the start (the test tells the "
        "grids from that)",
        moved[1] > 0);
}

TEST_CASE("Curb.Planner.IsBetterPlan") {
  // Of two plans of one crossing the planner's later stage ranks first -- level at its own speeds,
  // level slowed, tilt, planned stops, refused -- then the less inclined (by over 0.05 deg), the
  // fewer stops, the one with its centre wheels held where its floor is at least
  // Curb.CentreGroundHoldFloorShare of the other's, the higher floor (by over 0.05 cm/s); a plan
  // that does not say its stage ranks by its class. Never both better than each other.
  using rammp::curb::PlanClass;
  using rammp::curb::PlanStage;
  auto plan = [](PlanClass plan_class, PlanStage stage, double tilt, int stops, double floor) {
    rammp::curb::CurbSchedule s;
    s.plan_class = plan_class;
    s.stage = stage;
    s.planned_max_tilt_deg = tilt;
    s.planned_stops = stops;
    s.v_floor = floor;
    return s;
  };
  const rammp::curb::CurbSchedule level = plan(PlanClass::LEVEL, PlanStage::LEVEL, 0.0, 0, 9.0);
  const rammp::curb::CurbSchedule level_faster =
      plan(PlanClass::LEVEL, PlanStage::LEVEL, 0.0, 0, 12.0);
  const rammp::curb::CurbSchedule level_alike =
      plan(PlanClass::LEVEL, PlanStage::LEVEL, 0.0, 0, 12.04);
  const rammp::curb::CurbSchedule slowed =
      plan(PlanClass::LEVEL, PlanStage::LEVEL_SLOWED, 0.0, 0, 14.0);
  const rammp::curb::CurbSchedule tilt1 = plan(PlanClass::TILT, PlanStage::TILT, 1.0, 0, 8.0);
  const rammp::curb::CurbSchedule tilt15 = plan(PlanClass::TILT, PlanStage::TILT, 1.5, 0, 14.0);
  const rammp::curb::CurbSchedule tilt1_alike =
      plan(PlanClass::TILT, PlanStage::TILT, 1.04, 0, 9.0);
  const rammp::curb::CurbSchedule stop1 =
      plan(PlanClass::PLANNED_STOP, PlanStage::STOPS, 0.0, 1, 9.0);
  const rammp::curb::CurbSchedule stop2 =
      plan(PlanClass::PLANNED_STOP, PlanStage::STOPS, 0.0, 2, 14.0);
  const rammp::curb::CurbSchedule refused =
      plan(PlanClass::REFUSED, PlanStage::REFUSED, 0.0, 0, 0.0);
  const rammp::curb::CurbSchedule tilt_no_stage =
      plan(PlanClass::TILT, PlanStage::REFUSED, 0.5, 0, 9.0);
  const rammp::curb::CurbSchedule level_no_stage =
      plan(PlanClass::LEVEL, PlanStage::REFUSED, 0.0, 0, 9.0);
  // Held: its centre wheels standing on the ground (at the default share,
  // 0.9 of the other's floor kept).
  rammp::curb::CurbSchedule held_near = plan(PlanClass::LEVEL, PlanStage::LEVEL, 0.0, 0, 11.0);
  held_near.centres_held = true;
  rammp::curb::CurbSchedule held_slow = plan(PlanClass::LEVEL, PlanStage::LEVEL, 0.0, 0, 10.0);
  held_slow.centres_held = true;
  SettingFor share("Curb.CentreGroundHoldFloorShare", 0.9f);
  struct Case {
    const char *what;
    const rammp::curb::CurbSchedule &a;
    const rammp::curb::CurbSchedule &b;
    bool a_better;
    bool b_better;
  };
  const Case cases[] = {
      {"level at its speeds over level slowed, whatever their floors", level, slowed, true, false},
      {"level slowed over tilted", slowed, tilt1, true, false},
      {"tilted over planned stops", tilt15, stop1, true, false},
      {"planned stops over refused", stop2, refused, true, false},
      {"the higher floor of two level plans", level_faster, level, true, false},
      {"two level plans' floors within 0.05: neither", level_faster, level_alike, false, false},
      {"the less inclined of two tilted plans, whatever their floors", tilt1, tilt15, true, false},
      {"two tilts within 0.05: the higher floor", tilt1_alike, tilt1, true, false},
      {"the fewer stops, whatever their floors", stop1, stop2, true, false},
      {"two refusals: neither", refused, refused, false, false},
      {"no stage said: by class, level over tilted", level_no_stage, tilt_no_stage, true, false},
      {"no stage said: tilted under level slowed", tilt_no_stage, slowed, false, true},
      {"held over a faster unheld plan within the share", held_near, level_faster, true, false},
      {"held but under the share: the higher floor", held_slow, level_faster, false, true},
      {"a held level plan over one slowed: the stage first", held_near, slowed, true, false},
  };
  for (const Case &c : cases) {
    check(text("%s: the first better %s", c.what, c.a_better ? "yes" : "no"),
          rammp::curb::is_better_plan(c.a, c.b) == c.a_better);
    check(text("%s: the second better %s", c.what, c.b_better ? "yes" : "no"),
          rammp::curb::is_better_plan(c.b, c.a) == c.b_better);
  }
}

TEST_CASE("Curb.Planner.GridsKeepTheRule") {
  // The two grids planned side by side, each stopping early where it cannot be kept, keep the plan
  // the rule gives on the two grids each planned to the end on its own: the better of them
  // (is_better_plan) -- on the move, and at rest with Curb.GridBudgetAtRest, of those not over
  // their work budget against the other's (over_grid_budget). Standing, rolling on and rolling back
  // (moving, no entry speed), on every test terrain both ways, three times over (the threads'
  // timing differs; the plan kept may not); with the default budget and with none to spare
  // (Curb.GridBudget 1, GridBudgetWork 0: on the move the grid that worked more is not kept, and
  // stops as soon as it has worked more than the other's finished plan).
  AnySetting *grid = AnySetting::find("Curb.AnchorGrid");
  AnySetting *phase = AnySetting::find("Curb.AnchorPhase");
  AnySetting *share = AnySetting::find("Curb.GridBudget");
  AnySetting *spare = AnySetting::find("Curb.GridBudgetWork");
  AnySetting *at_rest = AnySetting::find("Curb.GridBudgetAtRest");
  if (!check_there("Curb.AnchorGrid", grid) || !check_there("Curb.AnchorPhase", phase) ||
      !check_there("Curb.GridBudget", share) || !check_there("Curb.GridBudgetWork", spare) ||
      !check_there("Curb.GridBudgetAtRest", at_rest)) {
    return;
  }
  const bool budget_at_rest = static_cast<int>(at_rest->number()) != 0;
  const int grid_was = static_cast<int>(grid->number());
  const float phase_was = static_cast<float>(phase->number());
  const float share_was = static_cast<float>(share->number());
  const int spare_was = static_cast<int>(spare->number());
  check("no budget against nothing more", !rammp::curb::over_grid_budget(0, 0));
  for (const std::int64_t theirs :
       {std::int64_t(0), std::int64_t(1000), std::int64_t(100000), std::int64_t(5000000)}) {
    for (const std::int64_t mine : {std::int64_t(0), std::int64_t(1000), std::int64_t(100000),
                                    std::int64_t(5000000), std::int64_t(50000000)}) {
      check_not(text("%lld and %lld: never both over", static_cast<long long>(mine),
                     static_cast<long long>(theirs)),
                rammp::curb::over_grid_budget(mine, theirs) &&
                    rammp::curb::over_grid_budget(theirs, mine));
    }
  }
  check("ten times the other's work and more is over",
        rammp::curb::over_grid_budget(10000000, 1000000));
  int compared = 0, over_budget = 0;
  for (const bool tight : {false, true}) {
    share->set_number(tight ? 1.0f : share_was);
    spare->set_number(tight ? 0 : spare_was);
    for (const char *id : {"Square", "Oblique30", "RoadFalls", "RoadRises", "SidewalkTwisted"}) {
      for (const bool up : {true, false}) {
        // Standing, rolling on, rolling back (no entry speed, but moving).
        for (const Vec2d &start : {Vec2d(0.0, 0.0), Vec2d(20.0, 1.0), Vec2d(0.0, 1.0)}) {
          const double entry = start.x();
          const bool moving = start.y() > 0.5;
          rammp::curb::PlannerInput in = plan_on(plan_scenario(id, up));
          in.entry_speed_cm_s = entry;
          in.on_the_move = moving;
          in.tuning.max_planned_tilt_deg = 6.0f;
          // Each grid alone, to the end.
          grid->set_number(1);
          rammp::curb::CurbSchedule alone[2];
          for (int i = 0; i < 2; ++i) {
            phase->set_number(i == 0 ? 0.0f : 0.5f);
            alone[i] = rammp::curb::plan_crossing(in);
          }
          phase->set_number(phase_was);
          bool keepable[2];
          for (int i = 0; i < 2; ++i) {
            keepable[i] =
                alone[i].is_valid() &&
                !((moving || entry > rammp::curb::kStopSpeedCmS || budget_at_rest) &&
                  alone[1 - i].is_valid() &&
                  rammp::curb::over_grid_budget(alone[i].plan_work, alone[1 - i].plan_work));
            over_budget += alone[i].is_valid() && !keepable[i] ? 1 : 0;
          }
          const int keep = keepable[0] != keepable[1]
                               ? (keepable[1] ? 1 : 0)
                               : (rammp::curb::is_better_plan(alone[1], alone[0]) ? 1 : 0);
          const rammp::curb::CurbSchedule &want = alone[keep];
          grid->set_number(2);
          for (int again = 0; again < 3; ++again) {
            const rammp::curb::CurbSchedule got = rammp::curb::plan_crossing(in);
            const std::string what =
                text("%s%s %s at %.0f cm/s%s (try %d): kept %s %.2f deg floor %.2f from %+.2f "
                     "(work %lld), the rule %s %.2f deg floor %.2f from %+.2f (work %lld / %lld)",
                     tight ? "no spare budget: " : "", id, up ? "up" : "down", entry,
                     moving ? ", moving" : "", again + 1,
                     rammp::curb::plan_class_name(got.plan_class), got.planned_max_tilt_deg,
                     got.v_floor, got.origin.x(), static_cast<long long>(got.plan_work),
                     rammp::curb::plan_class_name(want.plan_class), want.planned_max_tilt_deg,
                     want.v_floor, want.origin.x(), static_cast<long long>(alone[0].plan_work),
                     static_cast<long long>(alone[1].plan_work));
            check(what, got.plan_class == want.plan_class && got.stage == want.stage &&
                            got.planned_max_tilt_deg == want.planned_max_tilt_deg &&
                            got.v_floor == want.v_floor &&
                            got.planned_stops == want.planned_stops &&
                            nearly_equal(got.origin, want.origin, 1e-9) &&
                            count(got.samples) == count(want.samples));
            ++compared;
          }
        }
      }
    }
  }
  grid->set_number(grid_was);
  share->set_number(share_was);
  spare->set_number(spare_was);
  note(text("%d plans compared; %d grid plans over their budget", compared, over_budget));
  check(text("with no budget to spare, some grid plan over it (%d)", over_budget), over_budget > 0);
}

TEST_CASE("Curb.Planner.WalkingWidensGap") {
  // Climbing square on, both front corners are up together: the robot stands on its centre and rear
  // wheels, the centre of mass over the centre pair -- only the centre wheels walking forward keeps
  // it inside them.
  rammp::curb::PlannerInput no_walk = plan_on(plan_scenario("Square", true));
  no_walk.try_knots = no_walk.try_search = false;
  const rammp::curb::CurbSchedule a =
      plan_and_log(no_walk, "Square up, the centre wheels not walking");
  check("not level without walking",
        std::string(rammp::curb::plan_class_name(a.plan_class)) != "level");
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  const rammp::curb::CurbSchedule b = rammp::curb::plan_crossing(in);
  check_equal("level walking", std::string(rammp::curb::plan_class_name(b.plan_class)),
              std::string("level"));
  const Vec2d fwd = plan_centres_with_fronts_up(b);
  check(text("the centre wheels forward with the front corners up (%.1f / %.1f cm)", fwd.x(),
             fwd.y()),
        fwd.x() >= 4.0 && fwd.y() >= 4.0);
}

TEST_CASE("Curb.Planner.DPFallbackFindsPlan") {
  // With neither standing still nor the knots, the search over the centre
  // wheels' paths alone finds the level crossing.
  rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  in.try_no_walk = in.try_knots = false;
  const rammp::curb::CurbSchedule s = plan_and_log(in, "Square up, the search alone");
  check_equal("level", std::string(rammp::curb::plan_class_name(s.plan_class)),
              std::string("level"));
  bool search = false;
  for (const std::string &l : s.lines) {
    search = search || l.starts_with("centre wheels: search");
  }
  check("found by the search", search);
  const Vec2d fwd = plan_centres_with_fronts_up(s);
  check(text("forward with the front corners up (%.1f / %.1f cm)", fwd.x(), fwd.y()),
        fwd.x() >= 4.0 && fwd.y() >= 4.0);
  plan_check_samples(in, s, "the search's plan");
  plan_check_rates(in, s, "the search's plan");
}

TEST_CASE("Curb.Planner.SpanTooLargeRefuses") {
  // A step the legs cannot span at any attitude: refused, naming the leg or
  // the belly that binds and where.
  rammp::curb::PlannerInput in = plan_on(plan_terrain(30.0, 0.0));
  const rammp::curb::CurbSchedule s = plan_and_log(in, "a 30 cm step");
  check_equal("refused", std::string(rammp::curb::plan_class_name(s.plan_class)),
              std::string("refused"));
  check("naming what binds", mentions(s.summary, "leg '") || mentions(s.summary, "belly") ||
                                 mentions(s.summary, "inside its wheels"));
  check("and where", mentions(s.summary, " cm on ("));
  check("and the tilt it would need", mentions(s.summary, "MaxPlannedTiltDeg"));
}

TEST_CASE("Curb.Planner.LeastTiltMinimal") {
  // Roads rising 6 deg into the curb: the front corner must swing high over the edge while the rear
  // corners stand on road far below -- no level pose. The planner tilts the least that keeps one,
  // held only over the stretch that needs it, and comes back to level.
  rammp::curb::PlannerInput in = plan_on(plan_scenario("RoadRises", true));
  in.tuning.max_planned_tilt_deg = 6.0f;
  const rammp::curb::CurbSchedule s = plan_and_log(in, "RoadRises up");
  check_equal("tilted", std::string(rammp::curb::plan_class_name(s.plan_class)),
              std::string("tilt"));
  if (s.plan_class != rammp::curb::PlanClass::TILT) {
    return;
  }
  const double t = s.planned_max_tilt_deg;
  check("within MaxPlannedTiltDeg", t <= in.tuning.max_planned_tilt_deg + 1e-6);
  {
    // A ring's (its inclination on the grid) or a square's (its larger axis
    // on the grid).
    Vec2d most = Vec2d{};
    for (const rammp::curb::ScheduleSample &sm : s.samples) {
      most = rammp::curb::inclination_deg(sm.pitch_deg, sm.roll_deg) >
                     rammp::curb::inclination_deg(most.x(), most.y())
                 ? Vec2d(sm.pitch_deg, sm.roll_deg)
                 : most;
    }
    auto on_grid = [](double v) {
      return nearly_equal(v / rammp::curb::kTiltGridDeg,
                          rammp::round(v / rammp::curb::kTiltGridDeg), 1e-6);
    };
    check(text("its inclination (%.4f) or its larger axis (%+.4f/%+.4f) on the 0.25 deg grid", t,
               most.x(), most.y()),
          on_grid(t) || on_grid(max(abs(most.x()), abs(most.y()))));
  }
  check_equal("level again at the end", s.samples.back().pitch_deg + abs(s.samples.back().roll_deg),
              0.0);
  check_equal("level at the start", s.samples[0].pitch_deg + abs(s.samples[0].roll_deg), 0.0);
  // Least: a quarter degree less inclination, in no direction on its ring,
  // keeps a pose at every held sample.
  rammp::curb::PlannerInput at = in;
  rammp::curb::at_plan_origin(at, s);
  const rammp::curb::PlanModel m(at);
  const double less = t - rammp::curb::kTiltGridDeg;
  bool any_holds = false;
  {
    for (const Vec2d &d : rammp::curb::tilt_candidates(less, rammp::curb::kTiltGridDeg)) {
      if (any_holds) {
        break;
      }
      bool all = true;
      for (const rammp::curb::ScheduleSample &sm : s.samples) {
        if (sm.approach || rammp::curb::inclination_deg(sm.pitch_deg, sm.roll_deg) < t - 1e-9) {
          continue;
        }
        rammp::curb::InstantQuery q = plan_query_at(s, sm);
        q.pitch_deg = d.x();
        q.roll_deg = d.y();
        const rammp::curb::InstantResult r = m.evaluate(q, sm.b);
        bool here = r.width() >= in.tuning.min_corridor_cm && r.reach &&
                    r.margin >= in.tuning.min_stability_margin;
        for (int p = 0; p <= 12 && !here && r.width() >= in.tuning.min_corridor_cm; ++p) {
          rammp::curb::InstantResult rp = r;
          m.pose_at(q, r.lo + 0.25 + (min(r.hi, r.lo + 60.0) - r.lo - 0.5) * p / 12.0, rp);
          here = rp.reach && rp.margin >= in.tuning.min_stability_margin;
        }
        all = all && here;
        if (!all) {
          break;
        }
      }
      any_holds = any_holds || all;
    }
  }
  check_not(text("%.2f deg less than the planned %.2f keeps no pose over the held stretch",
                 rammp::curb::kTiltGridDeg, t),
            any_holds);
  plan_check_samples(in, s, "RoadRises up");
  plan_check_rates(in, s, "RoadRises up");
  // At the default limit it is not allowed that much: refused, naming it.
  rammp::curb::PlannerInput tight = in;
  tight.tuning.max_planned_tilt_deg = static_cast<float>(max(0.25, t - 0.5));
  tight.tuning.allow_planned_stop = false;
  const rammp::curb::CurbSchedule r = rammp::curb::plan_crossing(tight);
  check_equal("over the limit: refused", std::string(rammp::curb::plan_class_name(r.plan_class)),
              std::string("refused"));
  check("naming MaxPlannedTiltDeg", mentions(r.summary, "MaxPlannedTiltDeg"));
}

TEST_CASE("Curb.Planner.InclinationBound") {
  // The inclination is the angle the base's plane makes with the horizontal:
  // the chassis frame's up axis against the vertical, whichever way it leans.
  for (const Vec2d &a : {Vec2d(3.0, 0.0), Vec2d(0.0, -2.5), Vec2d(3.5, 3.5), Vec2d(-4.0, 1.5)}) {
    const rammp::curb::ChassisFrame f = rammp::curb::chassis_frame_from(
        Vec3d(0.6, 0.8, 0.0), deg_to_rad(a.x()), deg_to_rad(a.y()), Vec3d{}, Vec3d{});
    const double up = rad_to_deg(acos(clamp(f.z.z(), -1.0, 1.0)));
    check(
        text(
            "pitch %+.1f, roll %+.1f: inclined %.4f deg, the frame's up axis %.4f off the vertical",
            a.x(), a.y(), rammp::curb::inclination_deg(a.x(), a.y()), up),
        nearly_equal(rammp::curb::inclination_deg(a.x(), a.y()), up, 1e-6));
  }
  check("3.5 deg of pitch and of roll is 4.94 deg of inclination",
        nearly_equal(rammp::curb::inclination_deg(3.5, 3.5), 4.943, 1e-3));
  // The safety limit max_tilt_deg is an inclination too: 9 deg of pitch and of
  // roll is past 12 (12.7 deg), 11.9 of pitch alone is not.
  check("9 / 9 is past a 12 deg MaxTiltDeg", rammp::curb::over_max_tilt(9.0, 9.0, 12.0));
  check_not("11.9 of pitch alone is not", rammp::curb::over_max_tilt(11.9, 0.0, 12.0));
  check("12.1 of roll alone is", rammp::curb::over_max_tilt(0.0, -12.1, 12.0));

  // Roads rising 6 deg into a curb met 30 deg off square: the least tilt that spans them leans the
  // base along the edge's normal -- in pitch and roll at once, so its inclination is more than
  // either.
  const double six = tan(deg_to_rad(6.0));
  const Vec2d nrm(cos(deg_to_rad(30.0)), sin(deg_to_rad(30.0)));
  const Terrain terrain = plan_terrain(15.24, 30.0, nrm * six, Vec2d{});
  rammp::curb::PlannerInput in = plan_on(terrain);
  in.tuning.max_planned_tilt_deg = 8.0f;
  in.tuning.allow_planned_stop = false;
  const rammp::curb::CurbSchedule s = plan_and_log(in, "roads rising into an oblique curb");
  if (!check_equal("tilted", std::string(rammp::curb::plan_class_name(s.plan_class)),
                   std::string("tilt"))) {
    return;
  }
  double max_incl = 0.0, max_axis = 0.0, incl_at = 0.0;
  for (const rammp::curb::ScheduleSample &sm : s.samples) {
    const double incl = rammp::curb::inclination_deg(sm.pitch_deg, sm.roll_deg);
    max_axis = max(max_axis, max(abs(sm.pitch_deg), abs(sm.roll_deg)));
    if (incl > max_incl) {
      max_incl = incl;
      incl_at = sm.s;
    }
  }
  check_equal("the plan's largest tilt is its largest inclination", s.planned_max_tilt_deg,
              max_incl, 1e-9);
  check(text("inclined %.2f deg at most (at %.0f cm), within MaxPlannedTiltDeg", max_incl, incl_at),
        max_incl <= in.tuning.max_planned_tilt_deg + 1e-6);
  check(text("leaning in pitch and roll at once: inclined %.2f deg, its larger axis %.2f", max_incl,
             max_axis),
        max_incl > max_axis + 0.1);
  plan_check_samples(in, s, "oblique rising roads");
  plan_check_rates(in, s, "oblique rising roads");

  // The limit bounds the inclination, not each axis: under a limit the plan's larger axis keeps
  // within but its inclination does not, there is no plan -- no tilt inclining the base less keeps
  // a pose -- and the refusal names max_planned_tilt_deg (and the inclination it would need).
  rammp::curb::PlannerInput tight = in;
  tight.tuning.max_planned_tilt_deg = static_cast<float>(0.5 * (max_axis + max_incl));
  check(text("a limit of %.2f deg would hold the plan's pitch and roll each (%.2f at most), not "
             "its inclination (%.2f)",
             tight.tuning.max_planned_tilt_deg, max_axis, max_incl),
        max_axis <= tight.tuning.max_planned_tilt_deg &&
            tight.tuning.max_planned_tilt_deg < max_incl);
  const rammp::curb::CurbSchedule r =
      plan_and_log(tight, "the same under a limit its inclination exceeds");
  check_equal("refused", std::string(rammp::curb::plan_class_name(r.plan_class)),
              std::string("refused"));
  check("naming MaxPlannedTiltDeg", mentions(r.summary, "MaxPlannedTiltDeg"));

  // The executor holds a plan to the same bound: the tilted plan, run on the
  // tighter limit, does not begin; on its own, it runs inclined as planned.
  const rammp::curb::ExecDryRunResult over = rammp::curb::exec_dry_run(tight, s);
  check_not("the executor does not run a plan over the limit", over.done);
  check(text("and says so (%s)", count(over.notes) ? over.notes[0] : "nothing"),
        count(over.notes) > 0 && mentions(over.notes[0], "MaxPlannedTiltDeg"));
  const rammp::curb::DryRunResult run = rammp::curb::dry_run(in, s);
  check_equal("the dry run inclines the base as planned", run.max_planned_tilt_deg,
              s.planned_max_tilt_deg, 1e-6);
}

TEST_CASE("Curb.Planner.PlannedStopWhenAllowed") {
  // A floor the crossing cannot keep and no tilt: with planned stops allowed,
  // level with a stop where it cannot roll; without, refused.
  rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  in.tuning.min_speed_fraction = 0.8f;
  in.tuning.max_planned_tilt_deg = 0.0f;
  const rammp::curb::CurbSchedule s = plan_and_log(in, "Square up, floor 80 %");
  check_equal("a planned stop", std::string(rammp::curb::plan_class_name(s.plan_class)),
              std::string("planned stop"));
  check("at least one stop", s.planned_stops >= 1);
  bool rest = false;
  for (const rammp::curb::ScheduleSample &sm : s.samples) {
    rest = rest || (sm.stop && sm.v == 0.0);
  }
  check("at rest at the stop", rest);
  check_equal("level", s.planned_max_tilt_deg, 0.0);
  plan_check_samples(in, s, "the stopping plan");
  in.tuning.allow_planned_stop = false;
  const rammp::curb::CurbSchedule r = rammp::curb::plan_crossing(in);
  check_equal("refused without", std::string(rammp::curb::plan_class_name(r.plan_class)),
              std::string("refused"));
  check("saying stops are not allowed", mentions(r.summary, "bAllowPlannedStop"));
}

TEST_CASE("Curb.Planner.RespectsRateLimits") {
  for (const char *id : {"Square", "Oblique30", "RoadFalls", "SidewalkRises"}) {
    for (const bool up : {true, false}) {
      const rammp::curb::PlannerInput in = plan_on(plan_scenario(id, up));
      const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
      const std::string what = text("%s %s", id, up ? "up" : "down");
      check(text("%s planned (%s)", what, s.summary), s.is_valid());
      plan_check_rates(in, s, what);
    }
  }
  // A tilted plan's tilt eases in and out within tilt_rate_deg_per_sec and
  // tilt_accel_deg_per_sec2.
  rammp::curb::PlannerInput tilt = plan_on(plan_scenario("RoadRises", true));
  tilt.tuning.max_planned_tilt_deg = 6.0f;
  const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(tilt);
  check("RoadRises tilted", s.plan_class == rammp::curb::PlanClass::TILT);
  plan_check_rates(tilt, s, "RoadRises up");
}

namespace {
/**
 * The least and most planned speed from a little after the first wheel's
 * lift (a held wheel's landing) to a little before the last wheel's load.
 */
Vec2d plan_crossing_speeds(const rammp::curb::CurbSchedule &s, double inset_cm) {
  double first = std::numeric_limits<double>::max(), last = -std::numeric_limits<double>::max();
  for (const rammp::curb::WheelPlan &w : s.wheels) {
    first = min(first, w.held_from_start ? w.s_land : w.s_lift_start);
    last = max(last, w.s_loaded);
  }
  Vec2d out(std::numeric_limits<double>::max(), 0.0);
  for (const rammp::curb::ScheduleSample &sm : s.samples) {
    if (sm.s >= first + inset_cm && sm.s <= last - inset_cm && !sm.stop) {
      out[0] = min(out.x(), sm.v);
      out[1] = max(out.y(), sm.v);
    }
  }
  return out;
}

/** The largest change of the planned acceleration from one sample to the next (cm/s^2). */
double plan_most_accel_step(const rammp::curb::CurbSchedule &s) {
  double most = 0.0, prev = 0.0;
  for (int k = 0; k + 1 < count(s.samples); ++k) {
    const double a = (square(s.samples[k + 1].v) - square(s.samples[k].v)) / (2.0 * s.sample_cm);
    if (k > 0) {
      most = max(most, abs(a - prev));
    }
    prev = a;
  }
  return most;
}
} // namespace

TEST_CASE("Curb.Planner.SteadyCrossingSpeed") {
  // Fast enough to cruise faster than the hand-offs allow, so the free plan
  // surges between them; crossing_speed_ratio 1 holds one pace instead.
  rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  in.tuning.drive_speed = 60.0f;
  const rammp::curb::CurbSchedule free = rammp::curb::plan_crossing(in);
  check(text("free: planned (%s)", free.summary), free.is_valid());
  const Vec2d free_v = plan_crossing_speeds(free, 5.0);
  note(text("free: %.1f .. %.1f cm/s within the crossing", free_v.x(), free_v.y()));
  check("free: the speed rises between hand-offs", free_v.y() > 1.2 * free_v.x());

  in.tuning.crossing_speed_ratio = 1.0f;
  const rammp::curb::CurbSchedule steady = plan_and_log(in, "Square up, steady");
  check(text("steady: planned (%s)", steady.summary), steady.is_valid());
  const Vec2d steady_v = plan_crossing_speeds(steady, 5.0);
  note(text("steady: %.1f .. %.1f cm/s within the crossing", steady_v.x(), steady_v.y()));
  check("steady: one pace within the crossing", steady_v.y() <= steady_v.x() * 1.02 + 0.2);
  check("steady: at or above the floor",
        steady.v_floor >= in.tuning.min_speed_fraction * in.tuning.drive_speed - 1e-6);
  plan_check_wheels(steady, "Square up, steady");
  plan_check_samples(in, steady, "Square up, steady");
  plan_check_rates(in, steady, "Square up, steady");
}

TEST_CASE("Curb.Planner.SpeedSmoothing") {
  for (const bool up : {true, false}) {
    rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", up));
    in.tuning.drive_speed = 60.0f;
    const std::string what = up ? "Square up" : "Square down";
    const rammp::curb::CurbSchedule rough = rammp::curb::plan_crossing(in);
    in.tuning.speed_smoothing_cm = 40.0f;
    const rammp::curb::CurbSchedule smooth = rammp::curb::plan_crossing(in);
    check(text("%s smoothed: planned (%s)", what, smooth.summary), smooth.is_valid());
    const double rough_step = plan_most_accel_step(rough),
                 smooth_step = plan_most_accel_step(smooth);
    note(text("%s: the acceleration changes by at most %.1f cm/s^2 a sample, %.1f smoothed", what,
              rough_step, smooth_step));
    check(text("%s: smoothing softens the changes of acceleration", what),
          smooth_step < 0.5 * rough_step);
    plan_check_wheels(smooth, what);
    plan_check_samples(in, smooth, what);
    plan_check_rates(in, smooth, what);
  }
}

TEST_CASE("Curb.Planner.BrakingLead") {
  // With braking_deceleration every lift begins at least the drive's lag plus the braking time from
  // the fastest speed over its window before the window (brake_lead_seconds), so the executor's
  // hard caps never bind on a lift made on time; without it, only as early as the leg's rise needs.
  for (const char *id : {"Square", "Oblique30"}) {
    rammp::curb::PlannerInput in = plan_on(plan_scenario(id, true));
    in.tuning.leg_speed = 60.0f;
    in.tuning.leg_acceleration = 800.0f;
    const rammp::curb::CurbSchedule plain = rammp::curb::plan_crossing(in);
    in.tuning.braking_deceleration = 120.0f;
    const std::string what = text("%s up, braking at 120", id);
    const rammp::curb::CurbSchedule s = plan_and_log(in, what);
    if (!check(text("%s: planned (%s)", what, s.summary), s.is_valid()) || !plain.is_valid()) {
      continue;
    }
    for (int i = 0; i < count(s.wheels); ++i) {
      const rammp::curb::WheelPlan &w = s.wheels[i];
      if (w.held_from_start) {
        continue;
      }
      double v_up = 0.0;
      for (const rammp::curb::ScheduleSample &sm : s.samples) {
        if (sm.s >= w.s_clear && sm.s <= w.s_land) {
          v_up = max(v_up, sm.v);
        }
      }
      const double lead =
          rammp::curb::brake_lead_seconds(v_up, rammp::curb::kDriveLagSeconds, in.tuning);
      check(text("%s: %s lifts at least the braking lead ahead (%.2f >= %.2f s at %.1f cm/s)", what,
                 plan_leg_name[i], w.t_lift_min, lead, v_up),
            w.t_lift_min >= lead - 1e-6);
      // (Within a sample: the two plans may be kept from different sample
      // grids, half a sample apart, and each lift begins on its own grid's.)
      check(text("%s: %s no later than without (%.1f <= %.1f)", what, plan_leg_name[i],
                 w.s_lift_start, plain.wheels[i].s_lift_start),
            w.s_lift_start <= plain.wheels[i].s_lift_start + s.sample_cm);
    }
    plan_check_wheels(s, what);
    plan_check_samples(in, s, what);
    const rammp::curb::ExecDryRunResult r =
        rammp::curb::exec_dry_run(in, s, rammp::curb::ExecDryRunOptions());
    check(text("%s: the dry run crosses (ended %s: %s)", what,
               rammp::curb::exec_phase_name(r.end_phase), r.fault_why),
          r.done);
    note(text("%s: a hard braking cap bound on %d ticks", what, r.counts.braking_ticks));
    check_equal(text("%s: wheels on the ground inside their windows", what), r.keep_off_violations,
                0);
  }
}

TEST_CASE("Curb.Planner.EasedLifts") {
  // With lift_ease_seconds, lifts begin earlier where the robot stands with the wheel up, the leg
  // rising slower -- clear by the window all the same, the plan verifying, and the executor's dry
  // run crossing with no wheel on the ground inside its window and no lift before the wheels it
  // waits on.
  for (const char *id : {"Square", "Oblique30"}) {
    rammp::curb::PlannerInput in = plan_on(plan_scenario(id, true));
    in.tuning.leg_speed = 60.0f;
    in.tuning.leg_acceleration = 800.0f;
    const rammp::curb::CurbSchedule plain = rammp::curb::plan_crossing(in);
    in.tuning.lift_ease_seconds = 1.5f;
    const std::string what = text("%s up, eased", id);
    const rammp::curb::CurbSchedule s = plan_and_log(in, what);
    if (!check(text("%s: planned (%s)", what, s.summary), s.is_valid()) || !plain.is_valid()) {
      continue;
    }
    int eased = 0, held = 0;
    for (int i = 0; i < count(s.wheels); ++i) {
      const rammp::curb::WheelPlan &w = s.wheels[i];
      const rammp::curb::WheelPlan &q = plain.wheels[i];
      if (w.held_from_start && !q.held_from_start) {
        ++held;
      } else if (w.t_ease > 1e-6) {
        ++eased;
        check(text("%s: %s begins earlier (%.1f against %.1f)", what, plan_leg_name[i],
                   w.s_lift_start, q.s_lift_start),
              w.s_lift_start < q.s_lift_start);
        check(text("%s: %s rises slower (%.1f cm/s)", what, plan_leg_name[i], w.lift_speed),
              w.lift_speed > 0.0 && w.lift_speed < in.tuning.leg_speed);
        check(text("%s: %s clear by the same window", what, plan_leg_name[i]),
              nearly_equal(w.s_clear, q.s_clear, 1.0));
        check(text("%s: %s keeps the fast lead (%.2f s)", what, plan_leg_name[i], w.t_lift_min),
              w.t_lift_min > 0.0 && w.t_lift_min <= w.t_lift + 1e-6);
      }
    }
    note(text("%s: %d lifts eased, %d corners kept up from the start", what, eased, held));
    // Square on, every lift waits on the landing just before it (fronts, centres, rears): nothing
    // to ease. At an angle the wheels cross one by one and some lifts have room.
    if (std::string_view(id) == "Oblique30") {
      check(text("%s: some lift eased or corner kept up", what), eased + held > 0);
    }
    plan_check_wheels(s, what);
    plan_check_samples(in, s, what);
    plan_check_rates(in, s, what);
    const rammp::curb::ExecDryRunResult r =
        rammp::curb::exec_dry_run(in, s, rammp::curb::ExecDryRunOptions());
    check(text("%s: the dry run crosses (ended %s: %s)", what,
               rammp::curb::exec_phase_name(r.end_phase), r.fault_why),
          r.done);
    check_equal(text("%s: wheels on the ground inside their windows", what), r.keep_off_violations,
                0);
    check_equal(text("%s: lifted wheels into the terrain", what), r.into_terrain, 0);
    check_equal(text("%s: lifts before the wheels they wait on had landed", what), r.early_lifts,
                0);
    check_equal(text("%s: ticks with a forbidden set off the ground", what),
                r.counts.forbidden_ticks, 0);
  }
}

TEST_CASE("Curb.Planner.EarlyWalks") {
  // With Curb.WalkEarly the centre wheels walk between their planned positions as gentle ramps over
  // the whole stretch: the same walk spread over more samples, no step larger than the late walk's.
  AnySetting *early = AnySetting::find("Curb.WalkEarly");
  if (!check_there("Curb.WalkEarly", early)) {
    return;
  }
  const int was = static_cast<int>(early->number());
  const OnExit at_end([&] { early->set_number(was); });
  auto measure = [&](const rammp::curb::CurbSchedule &s, int &out_samples, double &out_max_step) {
    out_samples = 0;
    out_max_step = 0.0;
    for (int k = 1; k < count(s.samples); ++k) {
      for (int side = 0; side < 2; ++side) {
        const double d = abs(s.samples[k].x[side] - s.samples[k - 1].x[side]);
        out_samples += d > 0.02;
        out_max_step = max(out_max_step, d);
      }
    }
  };
  for (const char *id : {"Square", "Oblique30"}) {
    const rammp::curb::PlannerInput in = plan_on(plan_scenario(id, true));
    early->set_number(0);
    const rammp::curb::CurbSchedule late = rammp::curb::plan_crossing(in);
    early->set_number(1);
    const rammp::curb::CurbSchedule s = plan_and_log(in, id);
    if (!check(text("%s: planned early (%s)", id, s.summary), s.is_valid()) || !late.is_valid()) {
      continue;
    }
    int late_n = 0, early_n = 0;
    double late_step = 0.0, early_step = 0.0;
    measure(late, late_n, late_step);
    measure(s, early_n, early_step);
    note(text(
        "%s: the centre wheels walk on %d samples (%d late), the largest step %.2f cm (%.2f late)",
        id, early_n, late_n, early_step, late_step));
    if (late_n > 0) {
      check(text("%s: the walks spread over more samples", id), early_n > late_n);
      check(text("%s: no larger a step", id), early_step <= late_step + 0.05);
    }
    plan_check_wheels(s, id);
    plan_check_samples(in, s, id);
    plan_check_rates(in, s, id);
  }
}

TEST_CASE("Curb.Planner.LowerEarly") {
  // (Against the level-in's own step down: without Curb.RiseFromStance,
  // which ramps both from the stance's height.)
  SettingFor no_rise("Curb.RiseFromStance", 0);
  // Down a curb with Curb.LowerEarly the chassis lowers on the wheels still on the top: by the
  // first touchdown it has come down at least as far as it would have, and further where it would
  // have lowered under the landings; nowhere up to the last landing is it higher.
  AnySetting *early = AnySetting::find("Curb.LowerEarly");
  if (!check_there("Curb.LowerEarly", early)) {
    return;
  }
  const int was = static_cast<int>(early->number());
  const OnExit at_end2([&] { early->set_number(was); });
  auto at = [](const rammp::curb::CurbSchedule &s, double travel) {
    for (const rammp::curb::ScheduleSample &x : s.samples) {
      if (x.s >= travel) {
        return x.b;
      }
    }
    return count(s.samples) > 0 ? s.samples.back().b : 0.0;
  };
  // The descents on which the late plan lowers under its landings, so that lowering early has
  // something to bring forward: on none, the test would pass with the switch doing nothing.
  int further = 0;
  for (const char *id : {"Square", "Oblique30", "RoadFalls"}) {
    const rammp::curb::PlannerInput in = plan_on(plan_scenario(id, false));
    early->set_number(0);
    const rammp::curb::CurbSchedule late = rammp::curb::plan_crossing(in);
    early->set_number(1);
    const std::string what = text("%s down", id);
    const rammp::curb::CurbSchedule s = plan_and_log(in, what);
    if (!check(text("%s: planned early (%s)", what, s.summary), s.is_valid()) || !late.is_valid() ||
        count(s.wheels) == 0) {
      continue;
    }
    double first_down = std::numeric_limits<double>::max(), last_loaded = 0.0;
    for (const rammp::curb::WheelPlan &w : s.wheels) {
      first_down = min(first_down, w.s_down);
      last_loaded = max(last_loaded, w.s_loaded);
    }
    const double start = at(late, s.level_from_s);
    const double late_drop = start - at(late, first_down), early_drop = start - at(s, first_down);
    const double late_under = at(late, first_down) - at(late, last_loaded);
    note(text("%s: down %.2f cm by the first touchdown (%.2f late, which lowers %.2f cm more by "
              "the last landing)",
              what, early_drop, late_drop, late_under));
    check(text("%s: down no less by the first touchdown", what), early_drop >= late_drop - 0.05);
    if (late_under > 1.0) {
      ++further;
      check(text("%s: down further by the first touchdown", what), early_drop > late_drop + 0.5);
    }
    bool no_higher = true;
    for (const rammp::curb::ScheduleSample &x : s.samples) {
      no_higher = no_higher && (x.s > last_loaded || x.b <= at(late, x.s) + 0.05);
    }
    check(text("%s: nowhere higher up to the last landing", what), no_higher);
    plan_check_wheels(s, what);
    plan_check_samples(in, s, what);
    plan_check_rates(in, s, what);
  }
  check(text("lowering early had further to lower on some descent (%d)", further), further > 0);
}

TEST_CASE("Curb.Planner.TouchdownSpeed") {
  // No touchdown band (Curb.TouchdownBandCm) but where one is set below.
  const SettingFor no_band("Curb.TouchdownBandCm", 0.0f);
  if (!check("the touchdown band set to 0 for the test", no_band.found())) {
    return;
  }
  Tuning t;
  t.servo_lag_seconds = 0.05f;
  check("off: no limit", rammp::curb::touchdown_speed_cap(1.0, t) > 1e6);
  t.touchdown_speed = 15.0f;
  check_equal("at the ground: TouchdownSpeed", rammp::curb::touchdown_speed_cap(0.0, t), 15.0,
              1e-4);
  check_equal("2 cm up: plus 2 cm over the lag", rammp::curb::touchdown_speed_cap(2.0, t),
              15.0 + 2.0 / 0.05, 1e-4);
  check_equal("under the ground: TouchdownSpeed", rammp::curb::touchdown_speed_cap(-1.0, t), 15.0,
              1e-4);
  t.servo_lag_seconds = 0.0f;
  check_equal("no lag: the least lag shapes it", rammp::curb::touchdown_speed_cap(1.0, t),
              15.0 + 1.0 / rammp::curb::kMinTouchdownLagSeconds, 1e-4);

  // The time to come down under the cap, against the cap integrated.
  t.servo_lag_seconds = 0.05f;
  for (const double down : {0.5, 2.0, 15.0}) {
    double h = down, time = 0.0;
    constexpr double kDt = 1e-5;
    while (h > 0.0) {
      h -= min(60.0, rammp::curb::touchdown_speed_cap(h, t)) * kDt;
      time += kDt;
    }
    const double said = rammp::curb::descent_seconds(down, 60.0, t);
    check(text("%.1f cm down: %.4f s, integrated %.4f s", down, said, time),
          abs(said - time) <= 0.002 + 0.01 * time);
    check(text("%.1f cm down: slower than at 60 cm/s", down), said > down / 60.0);
  }
  Tuning off;
  check_equal("off: down at Speed", rammp::curb::descent_seconds(15.0, 60.0, off), 0.25, 1e-9);

  // A touchdown band (Curb.TouchdownBandCm): through it at touchdown_speed,
  // above it slowing onto it; the time to come down still the cap integrated.
  const double before15 = rammp::curb::descent_seconds(15.0, 60.0, t);
  {
    const SettingFor band("Curb.TouchdownBandCm", 1.0f);
    check("band: set to 1 cm", band.found());
    check_equal("band: in it, TouchdownSpeed", rammp::curb::touchdown_speed_cap(0.6, t), 15.0,
                1e-4);
    check_equal("band: 2 cm up, plus 1 cm over the lag", rammp::curb::touchdown_speed_cap(2.0, t),
                15.0 + 1.0 / 0.05, 1e-4);
    for (const double down : {0.5, 2.0, 15.0}) {
      double h = down, time = 0.0;
      constexpr double kDt = 1e-5;
      while (h > 0.0) {
        h -= min(60.0, rammp::curb::touchdown_speed_cap(h, t)) * kDt;
        time += kDt;
      }
      const double said = rammp::curb::descent_seconds(down, 60.0, t);
      check(text("band: %.1f cm down: %.4f s, integrated %.4f s", down, said, time),
            abs(said - time) <= 0.002 + 0.01 * time);
    }
    check_equal("band: 0.5 cm down, all of it at TouchdownSpeed",
                rammp::curb::descent_seconds(0.5, 60.0, t), 0.5 / 15.0, 1e-9);
    check("band: a landing takes longer than without",
          rammp::curb::descent_seconds(15.0, 60.0, t) > before15);
  }
  check_equal("no band: as before", rammp::curb::descent_seconds(15.0, 60.0, t), before15, 1e-12);

  // The planner times each landing with it: never sooner than without.
  for (const bool up : {true, false}) {
    rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", up));
    in.tuning.leg_speed = 60.0f;
    in.tuning.leg_acceleration = 800.0f;
    const std::string what = up ? "Square up" : "Square down";
    const rammp::curb::CurbSchedule hard = rammp::curb::plan_crossing(in);
    in.tuning.touchdown_speed = 15.0f;
    const rammp::curb::CurbSchedule soft = rammp::curb::plan_crossing(in);
    check(text("%s soft: planned (%s)", what, soft.summary), soft.is_valid());
    double hard_plant = 0.0, soft_plant = 0.0;
    for (int i = 0; i < count(soft.wheels) && i < count(hard.wheels); ++i) {
      hard_plant += hard.wheels[i].t_plant;
      soft_plant += soft.wheels[i].t_plant;
    }
    note(text("%s: landings %.2f s in all, %.2f s soft", what, hard_plant, soft_plant));
    check(text("%s: soft landings take longer", what), soft_plant > hard_plant);
    plan_check_wheels(soft, what);
    plan_check_samples(in, soft, what);
  }
}

TEST_CASE("Curb.Planner.PlanInStep") {
  // With Curb.PlanInStep a plan is waited for where it is asked: ready as Launch returns, in every
  // run, and the plan the same input gives synchronously. Off (the default), Launch returns with
  // the plan under way.
  AnySetting *in_step = AnySetting::find("Curb.PlanInStep");
  if (!check_there("Curb.PlanInStep", in_step)) {
    return;
  }
  const int was = static_cast<int>(in_step->number());
  const OnExit at_end3([&] { in_step->set_number(was); });
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Oblique30", true));
  const rammp::curb::CurbSchedule sync = rammp::curb::plan_crossing(in);
  in_step->set_number(1);
  for (int run = 0; run < 3; ++run) {
    rammp::curb::PlanTask task;
    task.launch(in);
    check(text("run %d: ready as Launch returns", run), task.is_ready());
    rammp::curb::CurbSchedule got;
    check(text("run %d: taken at once", run), task.take(got));
    check_equal(text("run %d: the same floor", run), got.v_floor, sync.v_floor);
    check_equal(text("run %d: as many samples", run), count(got.samples), count(sync.samples));
    // (Against the plan's own time: a launch that took the wait in would be
    // as long as the plan, and a pending time that left it out shorter.)
    check(text("run %d: the launch's time leaves the wait out (%.2f ms launch, the plan %.1f ms)",
               run, 1000.0 * task.launch_seconds(), got.plan_ms),
          task.launch_seconds() < 0.001 * got.plan_ms);
    check(text("run %d: how long the caller was held (%.1f ms)", run, 1000.0 * task.held_seconds()),
          task.held_seconds() >= 0.0009 * got.plan_ms);
    check(text("run %d: the pending time has it (%.1f ms pending, the plan %.1f ms)", run,
               1000.0 * task.pending_seconds(), got.plan_ms),
          task.pending_seconds() >= 0.001 * got.plan_ms - 0.001);
  }
  in_step->set_number(0);
  // Not waited for: the caller is not held; and one that goes without having been asked for, or
  // begun, is not made for that.
  double launched = 0.0;
  {
    rammp::curb::PlanTask task;
    task.launch(in);
    check_equal("in the background: not held", task.held_seconds(), 0.0, 0.0);
    launched = rammp::clock_seconds();
  }
  check("one that is not wanted is not made",
        rammp::clock_seconds() - launched < 0.0002 * sync.plan_ms);
  // Given up while it is made, it stops when it sees that: long before it would have been done.
  rammp::curb::PlannerInput hard = plan_on(plan_scenario("RoadRises", true));
  hard.tuning.max_planned_tilt_deg = 6.0f;
  double from = rammp::clock_seconds();
  const rammp::curb::CurbSchedule whole = rammp::curb::plan_crossing(hard);
  const double takes = rammp::clock_seconds() - from;
  hard.given_up = std::make_shared<const std::atomic<bool>>(true);
  const rammp::curb::CurbSchedule none = rammp::curb::plan_crossing(hard);
  check(text("given up before it is begun: no plan (%s)", none.summary),
        whole.is_valid() && !none.is_valid() && none.plan_work == 0);
  rammp::Threads threads(1);
  rammp::Workers::use(&threads);
  {
    rammp::curb::PlanTask task;
    task.launch(hard);
    while (rammp::clock_seconds() - from < 1.2 * takes) {
      std::this_thread::yield();
    }
    from = rammp::clock_seconds();
  }
  const double stopped = rammp::clock_seconds() - from;
  rammp::Workers::use(nullptr);
  check(text("given up on its way: %.0f ms of %.0f", 1000.0 * stopped, 1000.0 * takes),
        stopped < 0.5 * takes);
}

TEST_CASE("Curb.Planner.DamagedInputRefused") {
  // What is read from a file that is damaged, or put together wrong, is refused with why: planned
  // from, it would be read past its lists' ends.
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  check_equal("one that is whole", rammp::curb::problem(in), std::string());
  const auto refused = [&](const char *what, const char *why, const auto &damage) {
    rammp::curb::PlannerInput bad = in;
    damage(bad);
    const rammp::curb::CurbSchedule plan = rammp::curb::plan_crossing(bad);
    check(text("%s: %s", what, plan.summary),
          !plan.is_valid() && mentions(plan.summary, why) &&
              mentions(plan.summary, rammp::curb::problem(bad)));
  };
  const int centre = index_of(in.model.legs, [](const rammp::curb::ModelLeg &leg) {
    return leg.kind == rammp::curb::LegKind::FIVE_BAR;
  });
  const int corner = index_of(in.model.legs, [](const rammp::curb::ModelLeg &leg) {
    return leg.kind == rammp::curb::LegKind::FOUR_BAR;
  });
  if (!check("it has legs of both kinds", centre != rammp::kNone && corner != rammp::kNone)) {
    return;
  }
  // (The n-th of its fields, where it is one of these.)
  const auto field = [](auto &of, int which, const auto &change) {
    int at = 0;
    of.fields([&](auto &value) {
      if (at++ == which) {
        change(value);
      }
    });
  };
  const auto one_more = [](auto &value) {
    if constexpr (std::is_same_v<std::decay_t<decltype(value)>, int>) {
      value += 1;
    } else if constexpr (requires { value.pop_back(); }) {
      value.pop_back();
    }
  };
  refused("a grid of fewer cells", "grid",
          [&](auto &bad) { field(bad.legs[centre].grid, 0, one_more); });
  refused("a grid that says it is wider", "grid",
          [&](auto &bad) { field(bad.legs[centre].grid, 4, one_more); });
  refused("a grid that says it is higher", "grid",
          [&](auto &bad) { field(bad.legs[centre].grid, 5, one_more); });
  for (int list = 0; list < 3; ++list) {
    refused("a table with one list shorter", "table",
            [&](auto &bad) { field(bad.model.legs[corner].four_bar, list, one_more); });
  }
  refused("a leg too few", "legs", [&](auto &bad) { bad.legs.pop_back(); });
  refused("a table with a height that is none", "table", [&](auto &bad) {
    field(bad.model.legs[corner].four_bar, 1,
          [](auto &value) { value[7] = nan_reading<double>(); });
  });
  refused("a table whose heights go back", "table", [&](auto &bad) {
    field(bad.model.legs[corner].four_bar, 0, [](auto &value) { std::swap(value[3], value[9]); });
  });
  refused("a wheel smaller than none", "wheel",
          [&](auto &bad) { bad.model.legs[corner].radius_cm = -2.0; });
  refused("a wheel as large as a town", "wheel",
          [&](auto &bad) { bad.model.legs[corner].radius_cm = 1e12; });
  refused("a leg of no kind", "kind",
          [&](auto &bad) { bad.model.legs[0].kind = static_cast<rammp::curb::LegKind>(7); });
  const double none = nan_reading<double>();
  refused("a wheel nowhere", "number", [&](auto &bad) { bad.legs[0].measured = Vec2d(0.0, none); });
  refused("a robot nowhere", "number", [&](auto &bad) { bad.origin_z = none; });
  refused("a curb of no height", "number",
          [&](auto &bad) { bad.terrain.far_side.origin = Vec3d(0.0, 0.0, none); });
  const auto too_long = [&](const char *what, bool up, const auto &damage) {
    rammp::curb::PlannerInput bad = plan_on(plan_scenario("Square", up));
    damage(bad);
    const rammp::curb::CurbSchedule plan = rammp::curb::plan_crossing(bad);
    check(text("%s: %s", what, plan.summary), !plan.is_valid() && mentions(plan.summary, "long"));
  };
  refused("a curb in the next country", "away", [&](auto &bad) { bad.origin += Vec2d(-1e7, 0.0); });
  too_long("a finish as far", true, [](auto &bad) { bad.tuning.finish_clearance = 1e6f; });
  too_long("a clearance as large", false, [](auto &bad) { bad.tuning.drop_clearance = 1e9f; });
  refused("no centre of mass", "number",
          [&](auto &bad) { bad.model.center_of_mass = Vec3d(none, 0.0, 0.0); });
}

/// The robot measured where the plan's input has it, standing.
static rammp::curb::ExecMeasure standing_measure(const rammp::curb::PlannerInput &in, double tick) {
  rammp::curb::ExecMeasure m;
  m.dt = tick;
  m.origin_xy = in.origin;
  m.origin_z = in.origin_z;
  m.forward = in.heading;
  m.attitude_deg = in.attitude_deg;
  m.speed_valid = true;
  m.frame = rammp::curb::chassis_frame_from(
      Vec3d(in.heading.x(), in.heading.y(), 0.0), deg_to_rad(in.attitude_deg.x()),
      deg_to_rad(in.attitude_deg.y()), Vec3d(in.origin.x(), in.origin.y(), in.origin_z), Vec3d{});
  for (int i = 0; i < count(in.legs); ++i) {
    rammp::curb::ExecLeg &leg = m.legs.emplace_back();
    leg.valid = true;
    leg.xz = in.legs[i].measured;
    leg.lag_z = leg.xz.y();
    leg.wheel_world = m.frame.to_world(Vec3d(leg.xz.x(), in.model.legs[i].y, leg.xz.y()));
  }
  return m;
}

TEST_CASE("Curb.Planner.FollowersDelayAsSet") {
  // The executor reckons with the motors' followers as far behind their commands as they are set to
  // run at the time (ExecMeasure), from its first tick and when that is changed on the way.
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  const rammp::curb::CurbSchedule plan = rammp::curb::plan_crossing(in);
  if (!check("a plan", plan.is_valid())) {
    return;
  }
  const double tick = 1.0 / 60.0;
  rammp::curb::ExecMeasure m = standing_measure(in, tick);
  const auto delay_after = [&](rammp::curb::Executor &executor, int ticks) {
    rammp::curb::LevelState level;
    rammp::curb::ExecCommand out;
    for (int k = 0; k < ticks; ++k) {
      executor.tick(m, level, out);
    }
    return executor.follow_delay_seconds();
  };
  for (const double intervals : {1.0, 3.0}) {
    m.follow_delay_intervals = intervals;
    rammp::curb::Executor executor;
    std::string why;
    if (!check(text("begun: %s", why), executor.begin(in, plan, m, why))) {
      return;
    }
    check_equal(text("%.0f ticks behind", intervals), delay_after(executor, 30), intervals * tick,
                1e-6);
    m.follow_delay_intervals = 2.0;
    check_equal("set to 2 on the way", delay_after(executor, 400), 2.0 * tick, 1e-3);
  }
}

namespace {
/// A part of a measurement that a sensor, or its driver, may give nothing for, and it so.
struct Loss {
  std::string what;
  std::function<void(rammp::curb::ExecMeasure &)> lose;
};
std::vector<Loss> losses() {
  using Measure = rammp::curb::ExecMeasure;
  const double none = nan_reading<double>(), endless = infinite_reading<double>();
  return {{"the pitch", [=](Measure &m) { m.attitude_deg = Vec2d(none, 0.0); }},
          {"the roll", [=](Measure &m) { m.attitude_deg = Vec2d(0.0, endless); }},
          {"the frame", [=](Measure &m) { m.frame.z = Vec3d(0.0, 0.0, none); }},
          {"the speed", [=](Measure &m) { m.speed_cm_s = none; }},
          {"a speed no robot has", [](Measure &m) { m.speed_cm_s = 1e9; }},
          {"where it is", [=](Measure &m) { m.origin_xy = Vec2d(none, none); }},
          {"a place miles away", [](Measure &m) { m.origin_xy -= Vec2d(1e8, 0.0); }},
          {"how high it is", [=](Measure &m) { m.origin_z = none; }},
          {"a height no robot is at", [](Measure &m) { m.origin_z = -1e9; }},
          {"a wheel miles away", [](Measure &m) { m.legs[3].wheel_world += Vec3d(0.0, 1e8, 0.0); }},
          {"every leg",
           [=](Measure &m) {
             for (rammp::curb::ExecLeg &leg : m.legs) {
               leg.xz = Vec2d(none, none);
               leg.wheel_world = Vec3d(none, none, none);
             }
           }},
          {"a leg's lag", [=](Measure &m) { m.legs[2].lag_z = none; }},
          {"a leg's hips", [=](Measure &m) { m.legs[2].hip_turn_per_cm_x = Vec2d(endless, none); }},
          {"a leg's load",
           [=](Measure &m) {
             m.legs[0].load = true;
             m.legs[0].load_n = none;
           }},
          {"the probes",
           [=](Measure &m) {
             for (rammp::curb::TerrainProbe &probe : m.probes) {
               probe.z = none;
             }
           }},
          {"how long the tick was", [=](Measure &m) { m.dt = none; }},
          {"a tick that goes back", [](Measure &m) { m.dt = -1.0; }},
          {"all of it", [=](Measure &m) {
             m.dt = m.origin_z = m.speed_cm_s = none;
             m.origin_xy = m.forward = m.attitude_deg = Vec2d(none, none);
             m.frame.origin = m.frame.x = m.frame.y = m.frame.z = Vec3d(none, none, none);
             for (rammp::curb::ExecLeg &leg : m.legs) {
               leg.xz = Vec2d(none, none);
               leg.wheel_world = Vec3d(none, none, none);
               leg.lag_z = leg.lag_x = none;
             }
           }}};
}
/// Nothing that executor commands is none.
bool commands_numbers(const rammp::curb::Executor &executor) {
  bool all = is_finite(executor.get_diag().command) && is_finite(executor.get_base_command());
  for (const rammp::curb::ExecWheel &wheel : executor.get_wheels()) {
    all &= is_finite(wheel.cmd_z) && is_finite(wheel.cmd_x);
  }
  return all;
}
/// A wheel that carries the robot rolled this far (cm) into where none may stand.
double rolled_into_window(const rammp::curb::CurbSchedule &plan,
                          const rammp::curb::ExecDryRunResult &run) {
  double most = -std::numeric_limits<double>::max();
  for (int i = 0; i < count(plan.wheels); ++i) {
    most = max(most, run.max_near_carry_past_edge_cm[i] - plan.wheels[i].d_up);
  }
  return most;
}
} // namespace

TEST_CASE("Curb.Executor.ReadingsLostForGood") {
  // A sensor that goes at any moment of a crossing: a fault, and a halt as safe as one with
  // everything measured -- braked for the edge ahead of the wheels, nothing into the terrain,
  // nothing commanded that is no number. (An attitude that was none once read as exactly the
  // plan's, and a speed that was none as a place in the plan far past its end; and with the legs
  // only held and the robot braked, wheels that carried it rolled over the edge.)
  for (const std::pair<const char *, bool> &c :
       {std::pair{"Square", true}, std::pair{"Square", false}, std::pair{"Oblique30", true}}) {
    const rammp::curb::PlannerInput in = plan_on(plan_scenario(c.first, c.second));
    const rammp::curb::CurbSchedule plan = rammp::curb::plan_crossing(in);
    const std::string where = text("%s %s", c.first, c.second ? "up" : "down");
    if (!check(where + ": a plan", plan.is_valid())) {
      continue;
    }
    rammp::curb::ExecDryRunOptions options;
    options.dt = 1.0 / 60.0;
    const rammp::curb::ExecDryRunResult clean = rammp::curb::exec_dry_run(in, plan, options);
    check(where + ": crossed", clean.done);
    int number = 0;
    for (const Loss &loss : losses()) {
      // (What the robot's place is made of at closer moments, and the others at some of their own.)
      const bool place = loss.what == "the pitch" || loss.what == "where it is" ||
                         loss.what == "every leg" || loss.what == "all of it";
      const double every = place ? 0.1 : 0.7;
      for (double from = 0.05 + 0.05 * ++number; from < clean.seconds - 0.2; from += every) {
        bool numbers = true;
        options.mismeasure = [&](rammp::curb::ExecMeasure &m, const rammp::curb::Executor &e,
                                 double time) {
          numbers &= commands_numbers(e);
          if (time >= from) {
            loss.lose(m);
          }
        };
        const rammp::curb::ExecDryRunResult run = rammp::curb::exec_dry_run(in, plan, options);
        const std::string what = text("%s, %s from %.2f s", where, loss.what, from);
        check(what + ": only numbers commanded", numbers);
        check(text("%s: a fault that says so (%s)", what, run.fault_why),
              run.faulted && mentions(run.fault_why, "not measured") &&
                  run.fault_at <= from + 0.15);
        check(what + ": brought to rest", run.stopped && abs(run.final_speed_cm_s) < 2.0);
        check(what + ": nothing into the terrain", run.into_terrain == 0);
        check(text("%s: no wheel that carries over the edge (%.2f cm in)", what,
                   rolled_into_window(plan, run)),
              rolled_into_window(plan, run) < 0.05);
        check(what + ": as far from tipping", run.min_margin_cm >= min(1.0, clean.min_margin_cm));
      }
    }
  }
}

TEST_CASE("Curb.Executor.ReadingsLostAgainAndAgain") {
  // A sensor that loses a reading every so often, all through a crossing: as clear of the curb as
  // without, or a fault with the robot at rest. (Each reading lost once began every lift again from
  // rest: they rose too slowly, and wheels went into the face, no fault said.)
  for (const std::pair<const char *, bool> &c :
       {std::pair{"Square", true}, std::pair{"Square", false}, std::pair{"Oblique30", true}}) {
    const rammp::curb::PlannerInput in = plan_on(plan_scenario(c.first, c.second));
    const rammp::curb::CurbSchedule plan = rammp::curb::plan_crossing(in);
    if (!check(text("%s: a plan", c.first), plan.is_valid())) {
      continue;
    }
    rammp::curb::ExecDryRunOptions options;
    for (const double hz : {30.0, 60.0, 120.0}) {
      options.dt = 1.0 / hz;
      options.mismeasure = nullptr;
      const rammp::curb::ExecDryRunResult clean = rammp::curb::exec_dry_run(in, plan, options);
      check(text("%s, %.0f Hz: crossed", c.first, hz), clean.done && clean.into_terrain == 0);
      for (const Loss &loss : losses()) {
        for (const int every : {2, 4, 12, 30}) {
          int ticks = 0;
          bool numbers = true;
          options.mismeasure = [&](rammp::curb::ExecMeasure &m, const rammp::curb::Executor &e,
                                   double) {
            numbers &= commands_numbers(e);
            if (++ticks % every == 0) {
              loss.lose(m);
            }
          };
          const rammp::curb::ExecDryRunResult run = rammp::curb::exec_dry_run(in, plan, options);
          const std::string what = text(
              "%s %s, %.0f Hz, %s one in %d (%s; %.2f cm clear, %.2f clean)", c.first,
              c.second ? "up" : "down", hz, loss.what, every, run.done ? "crossed" : run.fault_why,
              min(99.0, run.min_swing_clearance_cm), clean.min_swing_clearance_cm);
          note(what);
          check(what + ": only numbers commanded", numbers);
          check(what + ": crossed, or a fault that says so",
                run.done ||
                    (run.faulted && run.stopped && mentions(run.fault_why, "not measured")));
          check(what + ": nothing into the terrain", run.into_terrain == 0);
          check(what + ": as clear of it",
                run.min_swing_clearance_cm >= clean.min_swing_clearance_cm - 0.3);
          check(what + ": no wheel that carries over the edge",
                rolled_into_window(plan, run) < 0.05 + max(0.0, rolled_into_window(plan, clean)));
          check(what + ": as far from tipping", run.min_margin_cm >= clean.min_margin_cm - 0.5);
          check(what + (every <= 4 ? ": not one to cross by" : ": one in so many is ridden out"),
                run.faulted == (every <= 4));
        }
      }
    }
  }
}

TEST_CASE("Curb.Executor.LostWhenBegunOrHalted") {
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  const rammp::curb::CurbSchedule plan = rammp::curb::plan_crossing(in);
  if (!check("a plan", plan.is_valid())) {
    return;
  }
  rammp::curb::ExecMeasure good = standing_measure(in, 1.0 / 60.0);
  good.seat.valid = true;
  good.seat.pivot = Vec2d(7.0, 40.0);
  good.probes.push_back({});
  good.probes.back().hit = true;
  rammp::curb::Executor executor;
  std::string why;
  rammp::curb::LevelState level;
  rammp::curb::ExecCommand out;
  for (const Loss &loss : losses()) {
    rammp::curb::ExecMeasure bad = good;
    loss.lose(bad);
    why.clear();
    check(text("%s: not begun without it", loss.what),
          !executor.begin(in, plan, bad, why) && mentions(why, "not measured"));
  }
  rammp::curb::ExecMeasure bad = good;
  bad.attitude_deg = Vec2d(0.0, nan_reading<double>());
  bad.seat.pivot = Vec2d(nan_reading<double>(), 40.0);
  if (!check("begun", executor.begin(in, plan, good, why))) {
    return;
  }
  executor.tick(bad, level, out);
  check_equal("the seat lost at once: held where it stood", out.seat_x, 7.0, 0.2);
  // One long tick without: not a fault yet.
  bad.dt = 0.15;
  executor.tick(bad, level, out);
  check_not("a hitch, and nothing measured in it", executor.has_fault());
  bad.dt = good.dt;
  // A seat that is measured no longer is a sensor lost, and not a robot without a seat.
  rammp::curb::ExecMeasure unseated = good;
  unseated.seat = {};
  for (int k = 0; k < 6; ++k) {
    executor.tick(unseated, level, out);
    check_equal("the seat not measured: held where it was sent", out.seat_x, 7.0, 0.5);
  }
  executor.tick(unseated, level, out);
  check("and a fault", executor.is_safety_fault() && mentions(executor.get_fault_why(), "seat"));
  if (!check("begun again", executor.begin(in, plan, good, why))) {
    return;
  }
  // Halted by who runs it, the robot still rolling, and then the attitude gone: that is a fault
  // too, and it is not at rest while its wheels turn.
  for (int k = 0; k < 200; ++k) {
    executor.tick(good, level, out);
  }
  executor.halt("asked to");
  bad.speed_cm_s = 11.0;
  for (int k = 0; k < 300; ++k) {
    executor.tick(bad, level, out);
  }
  check("a fault, and the robot not at rest",
        executor.is_safety_fault() && !executor.is_stopped() && out.drive_speed == 0.0);
  bad.speed_cm_s = 0.0;
  for (int k = 0; k < 300; ++k) {
    executor.tick(bad, level, out);
  }
  check("then at rest", executor.is_stopped());
}

TEST_CASE("Curb.Planner.SteadyPath") {
  // The planned chassis height takes nothing it gives back at once (Curb.HeightSteadySeconds).
  // First the levelling itself, on paths of 0.1 s samples and a 1 s window.
  auto steady = [](std::span<const double> path, double window, bool rises_kept = false) {
    std::vector<double> seconds, out;
    seconds.assign(count(path), 0.1);
    rammp::curb::steady_path(path, seconds, window, rises_kept, std::span<const Vec2d>(), out);
    return out;
  };
  auto flat = [](std::initializer_list<std::pair<int, double>> runs) {
    std::vector<double> path;
    for (const std::pair<int, double> &run : runs) {
      for (int i = 0; i < run.first; ++i) {
        path.push_back(run.second);
      }
    }
    return path;
  };
  auto same = [&](const std::string &what, const std::vector<double> &got,
                  const std::vector<double> &want) {
    bool likeness = count(got) == count(want);
    for (int k = 0; likeness && k < count(got); ++k) {
      likeness = nearly_equal(got[k], want[k], 1e-9);
    }
    check(what, likeness);
  };
  // A rise given back within the window is cut to the higher of its sides;
  // one held for the window or longer stays.
  same("a 0.5 s rise between 10 and 14 is cut to 14",
       steady(flat({{20, 10.0}, {5, 17.0}, {20, 14.0}}), 1.0), flat({{20, 10.0}, {25, 14.0}}));
  same("a 1.5 s rise stays", steady(flat({{20, 10.0}, {15, 17.0}, {20, 14.0}}), 1.0),
       flat({{20, 10.0}, {15, 17.0}, {20, 14.0}}));
  // A dip made up within the window is filled to the lower of its sides.
  same("a 0.5 s dip between 14 and 12 is filled to 12",
       steady(flat({{20, 14.0}, {5, 8.0}, {20, 12.0}}), 1.0), flat({{20, 14.0}, {25, 12.0}}));
  // The ends keep their heights, however short their own stretch; a path that
  // only rises is left alone; and a window of 0 changes nothing.
  same("a short stretch at either end stays", steady(flat({{3, 12.0}, {30, 10.0}, {3, 13.0}}), 1.0),
       flat({{3, 12.0}, {30, 10.0}, {3, 13.0}}));
  // A rise, a short dip and more rise (the chassis under a climb's rear lift): with the rises kept
  // the dip is filled up to the rise; without, the rise is cut down to the dip. Either way the path
  // turns round no more.
  same("rises kept: the dip after a rise is filled up to it",
       steady(flat({{20, 10.0}, {5, 15.0}, {8, 14.0}, {20, 17.0}}), 1.0, true),
       flat({{20, 10.0}, {13, 15.0}, {20, 17.0}}));
  same("rises cut: the rise before a dip is cut down to it",
       steady(flat({{20, 10.0}, {5, 15.0}, {8, 14.0}, {20, 17.0}}), 1.0, false),
       flat({{20, 10.0}, {13, 14.0}, {20, 17.0}}));
  same("rises kept: a short rise with nothing to hold it up is cut all the same",
       steady(flat({{20, 10.0}, {5, 17.0}, {20, 14.0}}), 1.0, true),
       flat({{20, 10.0}, {25, 14.0}}));
  // ...and under a ceiling over the dip (what a halt's wheels could still
  // reach), it cannot be filled: the rise is cut, as without rises kept.
  {
    const std::vector<double> path = flat({{20, 10.0}, {5, 15.0}, {8, 14.0}, {20, 17.0}});
    std::vector<double> seconds, out;
    std::vector<Vec2d> limits;
    seconds.assign(count(path), 0.1);
    limits.assign(count(path), Vec2d(0.0, 100.0));
    for (int k = 25; k < 33; ++k) {
      limits[k][1] = 14.0;
    }
    rammp::curb::steady_path(path, seconds, 1.0, true, limits, out);
    same("rises kept, a ceiling over the dip: the rise is cut down to it", out,
         flat({{20, 10.0}, {13, 14.0}, {20, 17.0}}));
  }
  std::vector<double> ramp;
  for (int k = 0; k < 40; ++k) {
    ramp.push_back(10.0 + 0.2 * k);
  }
  same("a ramp stays", steady(ramp, 1.0), ramp);
  same("a window of 0 changes nothing", steady(flat({{20, 10.0}, {5, 17.0}, {20, 14.0}}), 0.0),
       flat({{20, 10.0}, {5, 17.0}, {20, 14.0}}));
  // Samples of uneven length, as a plan's are (the robot speeds up, and a stop is a window of its
  // own): a path that only falls or only rises stays as it is, whichever is kept, and so does a
  // rise or a dip held for the window whose last samples are shorter than its first.
  {
    auto uneven = [&](const std::string &what, const std::vector<double> &path,
                      const std::vector<double> &seconds) {
      for (const bool rises_kept : {false, true}) {
        std::vector<double> out;
        rammp::curb::steady_path(path, seconds, 1.0, rises_kept, std::span<const Vec2d>(), out);
        same(text("%s (%s)", what, rises_kept ? "rises kept" : "rises cut"), out, path);
      }
    };
    auto reversed = [](std::vector<double> path) {
      std::reverse(path.begin(), path.end());
      return path;
    };
    std::vector<double> falling, speeding_up;
    for (int k = 0; k <= 10; ++k) {
      falling.push_back(10.0 - k);
      speeding_up.push_back(k < 2 ? 1.0 : 0.25);
    }
    uneven("uneven samples: a fall stays", falling, speeding_up);
    uneven("uneven samples: a rise stays", reversed(falling), speeding_up);
    std::vector<double> after_stop = flat({{11, 30.0}}), stop_seconds = flat({{10, 0.1}, {1, 1.0}});
    for (int k = 1; k <= 30; ++k) {
      after_stop.push_back(30.0 - 0.2 * k);
      stop_seconds.push_back(0.1);
    }
    uneven("after a stop's sample: a fall stays", after_stop, stop_seconds);
    std::vector<double> mirror;
    for (const double v : after_stop) {
      mirror.push_back(60.0 - v);
    }
    uneven("after a stop's sample: a rise stays", mirror, stop_seconds);
    const std::vector<double> plateau_seconds = flat({{6, 0.5}, {2, 0.5}, {2, 0.2}, {6, 0.5}});
    uneven("uneven samples: a rise held 1.4 s stays", flat({{6, 10.0}, {4, 17.0}, {6, 14.0}}),
           plateau_seconds);
    uneven("uneven samples: a dip held 1.4 s stays", flat({{6, 14.0}, {4, 8.0}, {6, 12.0}}),
           plateau_seconds);
  }

  // Then a plan: with the window the square climb's chassis height turns round no more often than
  // without it and travels no further in all, stays in every sample's corridor, and the plan is as
  // fast.
  AnySetting *window = AnySetting::find("Curb.HeightSteadySeconds");
  if (!check_there("Curb.HeightSteadySeconds", window)) {
    return;
  }
  const float was = static_cast<float>(window->number());
  const OnExit at_end4([&] { window->set_number(was); });
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  auto measure = [&](const rammp::curb::CurbSchedule &plan, int &out_turns, double &out_travel,
                     bool &inside) {
    out_turns = 0;
    out_travel = 0.0;
    inside = true;
    int last = 0;
    for (int k = 1; k < count(plan.samples); ++k) {
      const rammp::curb::ScheduleSample &a = plan.samples[k - 1];
      const rammp::curb::ScheduleSample &b = plan.samples[k];
      if (b.approach) {
        continue;
      }
      inside &= b.b_lo > b.b_hi || (b.b >= b.b_lo - 1e-6 && b.b <= b.b_hi + 1e-6);
      const double step = b.b - a.b;
      const int dir = step > 0.01 ? 1 : (step < -0.01 ? -1 : 0);
      out_travel += abs(step);
      if (dir != 0) {
        out_turns += last != 0 && dir != last ? 1 : 0;
        last = dir;
      }
    }
  };
  window->set_number(0.0f);
  const rammp::curb::CurbSchedule before = rammp::curb::plan_crossing(in);
  window->set_number(1.5f);
  const rammp::curb::CurbSchedule after = rammp::curb::plan_crossing(in);
  if (!check("both plans are made", before.plan_class != rammp::curb::PlanClass::REFUSED &&
                                        after.plan_class != rammp::curb::PlanClass::REFUSED)) {
    return;
  }
  int turns0 = 0, turns1 = 0;
  double travel0 = 0.0, travel1 = 0.0;
  bool inside0 = true, inside1 = true;
  measure(before, turns0, travel0, inside0);
  measure(after, turns1, travel1, inside1);
  note(text("the chassis height turns round %d times and travels %.1f cm without the window, %d "
            "and %.1f with it",
            turns0, travel0, turns1, travel1));
  check("no more turns with the window", turns1 <= turns0);
  check("no more travel with the window", travel1 <= travel0 + 1e-6);
  // (And it does something: a plan the window left as it was would pass the
  // two above.)
  check("the window takes something out of the square climb's height",
        turns1 < turns0 || travel1 < travel0 - 0.1);
  check("inside every sample's corridor (where it was without the window)", inside1 || !inside0);
  check(text("as fast (floor %.2f against %.2f cm/s)", after.v_floor, before.v_floor),
        after.v_floor >= before.v_floor - 0.5);

  // Up the curb and down it: the levelled height is no nearer its corridor's edge than the slack
  // rising early keeps (2 cm), or than the corridor's middle where it is narrower than twice that
  // -- but for where the path already was at least as near without the window (compared where the
  // two plans have a sample at the same travel). And the descent's height turns round no more often
  // for the window, nor travels further.
  for (const bool climb : {true, false}) {
    const rammp::curb::PlannerInput way = plan_on(plan_scenario("Square", climb));
    window->set_number(0.0f);
    const rammp::curb::CurbSchedule raw = rammp::curb::plan_crossing(way);
    window->set_number(1.5f);
    const rammp::curb::CurbSchedule levelled = rammp::curb::plan_crossing(way);
    const char *what = climb ? "climb" : "descent";
    if (!check(text("%s: both plans are made", what),
               raw.plan_class != rammp::curb::PlanClass::REFUSED &&
                   levelled.plan_class != rammp::curb::PlanClass::REFUSED)) {
      continue;
    }
    int t0 = 0, t1 = 0;
    double d0 = 0.0, d1 = 0.0;
    bool in0 = true, in1 = true;
    measure(raw, t0, d0, in0);
    measure(levelled, t1, d1, in1);
    check(text("%s: no more turns with the window (%d against %d)", what, t1, t0), t1 <= t0);
    check(text("%s: no more travel with the window (%.1f against %.1f cm)", what, d1, d0),
          d1 <= d0 + 1e-6);
    int nearer = 0, compared = 0;
    for (const rammp::curb::ScheduleSample &l : levelled.samples) {
      if (l.approach || l.b_lo > l.b_hi) {
        continue;
      }
      const int at = index_of(raw.samples, [&](const rammp::curb::ScheduleSample &s) {
        return nearly_equal(s.s, l.s, 1e-6);
      });
      const rammp::curb::ScheduleSample *r = at == kNone ? nullptr : &raw.samples[at];
      if (!r || r->approach || !nearly_equal(r->b_lo, l.b_lo, 1e-6) ||
          !nearly_equal(r->b_hi, l.b_hi, 1e-6)) {
        continue;
      }
      ++compared;
      const double inset = min(2.0, 0.5 * (min(l.b_hi, l.b_lo + 80.0) - l.b_lo));
      const bool low = l.b < l.b_lo + inset - 1e-6 && l.b < r->b - 1e-6;
      const bool high = l.b > min(l.b_hi, l.b_lo + 80.0) - inset + 1e-6 && l.b > r->b + 1e-6;
      nearer += low || high ? 1 : 0;
    }
    check(text("%s: samples compared (%d)", what, compared), compared > 20);
    check_equal(
        text("%s: samples the window moved nearer their corridor's edge than its slack", what),
        nearer, 0);
  }
}

TEST_CASE("Curb.Planner.AsyncMatchesSync") {
  // A re-plan runs in the background on a copy of its input: the caller is held only for the
  // copy, the plan is the one the same input gives synchronously, and a second launch drops the
  // first's result.
  rammp::curb::PlannerInput in = plan_on(plan_scenario("Oblique30", true));
  const rammp::curb::CurbSchedule sync = rammp::curb::plan_crossing(in);
  rammp::curb::PlanTask task;
  check_not("nothing pending at first", task.is_pending());
  task.launch(in);
  // The input may change (or go) once launched.
  in.terrain.step_height_cm = 99.0f;
  in.legs.clear();
  check("pending once launched", task.is_pending());
  task.wait();
  rammp::curb::CurbSchedule async;
  if (check("taken once done", task.take(async))) {
    // The caller was not held for the plan: against the plan's own time, not a time on the clock,
    // which a busy machine (the caller descheduled between the launch's two clock readings)
    // would fail with the plan right.
    check(text("the launch held the caller %.2f ms, the plan %.1f ms",
               1000.0 * task.launch_seconds(), async.plan_ms),
          task.launch_seconds() < 0.001 * async.plan_ms);
  }
  check_not("nothing pending once taken", task.is_pending());
  check_equal("the same class", static_cast<int>(async.plan_class),
              static_cast<int>(sync.plan_class));
  check_equal("the same floor", async.v_floor, sync.v_floor);
  check_equal("as many samples", count(async.samples), count(sync.samples));
  bool same = count(async.samples) == count(sync.samples);
  for (int k = 0; same && k < count(sync.samples); ++k) {
    const rammp::curb::ScheduleSample &a = async.samples[k];
    const rammp::curb::ScheduleSample &s = sync.samples[k];
    same = a.v == s.v && a.b == s.b && a.x[0] == s.x[0] && a.x[1] == s.x[1] &&
           a.airborne_mask == s.airborne_mask && a.pitch_deg == s.pitch_deg &&
           a.roll_deg == s.roll_deg;
  }
  check("sample for sample the same plan", same);
  note(text("planned in %.1f ms in the background, %.1f ms here", async.plan_ms, sync.plan_ms));
  // Only the latest counts.
  task.launch(plan_on(plan_scenario("Square", true)));
  task.launch(plan_on(plan_scenario("Square", false)));
  task.wait();
  rammp::curb::CurbSchedule latest;
  check("the latest taken", task.take(latest));
  check("and it is the descent's",
        latest.is_valid() && count(latest.wheels) == 6 && latest.wheels[kPlanFl].d_up < 0.0 &&
            nearly_equal(latest.wheels[kPlanFl].d_up, -static_cast<double>(Tuning().edge_margin),
                         1e-6));
}

// --- the dry runs ---------------------------------------------------------------

namespace {
/**
 * A plan's dry run, and what it must keep: it completes; never under the floor once risen, nor
 * stopped, away from the planned stops it makes (each of them); no wheel loaded inside its window,
 * no forbidden set off the ground, no 5-bar out of reach; lifted wheels clear; the lagging robot
 * stands; the base within 0.5 deg of the planned attitude -- and tilted as much as the plan tilts
 * it.
 */
rammp::curb::DryRunResult
plan_dry_run_of(const std::string &what, const rammp::curb::PlannerInput &in,
                const rammp::curb::CurbSchedule &s,
                const rammp::curb::DryRunOptions &options = rammp::curb::DryRunOptions()) {
  const rammp::curb::DryRunResult r = rammp::curb::dry_run(in, s, options);
  for (const std::string &n : r.notes) {
    note(text("%s: %s", what, n));
  }
  const double floor = in.tuning.min_speed_fraction * in.tuning.drive_speed;
  check(text("%s: completes (%.1f s)", what, r.seconds), r.completed);
  check(text("%s: never under the floor once risen, but at a planned stop (%.2f cm/s)", what,
             r.min_speed_cm_s),
        r.min_speed_cm_s >= floor - 1e-6);
  check_equal(text("%s: stops not planned", what), r.stops, 0);
  check_equal(text("%s: planned stops made", what), r.planned_stops, s.planned_stops);
  check_equal(text("%s: wheels on the ground inside their windows", what), r.keep_off_violations,
              0);
  check_equal(text("%s: forbidden sets off the ground", what), r.forbidden_sets, 0);
  check_equal(text("%s: 5-bars commanded out of reach", what), r.knee_violations, 0);
  check(text("%s: lifted wheels clear the terrain (least %.2f cm)", what, r.min_swing_clearance_cm),
        r.min_swing_clearance_cm >= 0.0);
  check(text("%s: the base within 0.5 deg of the plan (%.2f)", what, r.max_attitude_error_deg),
        r.max_attitude_error_deg <= 0.5);
  check(text("%s: the lagging robot stands (least margin %.2f cm)", what, r.min_margin_cm),
        r.min_margin_cm >= 0.0);
  check_equal(text("%s: the base tilted as planned", what), r.max_planned_tilt_deg,
              s.planned_max_tilt_deg, 1e-6);
  note(text("%s: %.1f s, least %.1f cm/s, clearance %.2f cm, margin %.2f cm, attitude %.2f deg, "
            "tilt %.2f deg, %d planned stops (%.2f s at rest)",
            what, r.seconds, r.min_speed_cm_s, r.min_swing_clearance_cm, r.min_margin_cm,
            r.max_attitude_error_deg, r.max_planned_tilt_deg, r.planned_stops,
            r.planned_dwell_seconds));
  return r;
}

void plan_dry_run(const std::string &id, bool up) {
  const std::string what = text("%s %s", id, up ? "up" : "down");
  const rammp::curb::PlannerInput in = plan_on(plan_scenario(id, up));
  const rammp::curb::CurbSchedule s = plan_and_log(in, what);
  if (!check(text("%s planned", what), s.is_valid())) {
    return;
  }
  plan_dry_run_of(what, in, s);
}
} // namespace

TEST_CASE("Curb.DryRun.SquareUp") { plan_dry_run("Square", true); }
TEST_CASE("Curb.DryRun.SquareDown") { plan_dry_run("Square", false); }
TEST_CASE("Curb.DryRun.Oblique30Up") { plan_dry_run("Oblique30", true); }
TEST_CASE("Curb.DryRun.Oblique30Down") { plan_dry_run("Oblique30", false); }
TEST_CASE("Curb.DryRun.ObliqueNeg30Up") { plan_dry_run("ObliqueNeg30", true); }
TEST_CASE("Curb.DryRun.ObliqueNeg30Down") { plan_dry_run("ObliqueNeg30", false); }
TEST_CASE("Curb.DryRun.RoadFallsUp") { plan_dry_run("RoadFalls", true); }
TEST_CASE("Curb.DryRun.RoadFallsDown") { plan_dry_run("RoadFalls", false); }
TEST_CASE("Curb.DryRun.StreetGradeDown") { plan_dry_run("StreetGrade", false); }
TEST_CASE("Curb.DryRun.SidewalkRisesUp") { plan_dry_run("SidewalkRises", true); }
TEST_CASE("Curb.DryRun.SidewalkRisesDown") { plan_dry_run("SidewalkRises", false); }
TEST_CASE("Curb.DryRun.SidewalkTwistedUp") { plan_dry_run("SidewalkTwisted", true); }
TEST_CASE("Curb.DryRun.SidewalkTwistedDown") { plan_dry_run("SidewalkTwisted", false); }

TEST_CASE("Curb.DryRun.RoadRisesTilted") {
  // A tilted plan dry-run with its tilt: the legs reach for their surfaces from the tilted base,
  // and the base the lagging support legs give stays within 0.5 deg of the planned attitude.
  rammp::curb::PlannerInput in = plan_on(plan_scenario("RoadRises", true));
  in.tuning.max_planned_tilt_deg = 6.0f;
  const rammp::curb::CurbSchedule s = plan_and_log(in, "RoadRises up");
  if (!check_equal("tilted", std::string(rammp::curb::plan_class_name(s.plan_class)),
                   std::string("tilt"))) {
    return;
  }
  plan_dry_run_of("RoadRises up", in, s);
}

TEST_CASE("Curb.DryRun.PlannedStop") {
  // A plan with planned stops dry-run: the robot brakes onto each, rests while the centre wheels
  // and the chassis re-pose, and goes on -- no other stop, nothing violated.
  rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  in.tuning.min_speed_fraction = 0.8f;
  in.tuning.max_planned_tilt_deg = 0.0f;
  const rammp::curb::CurbSchedule s = plan_and_log(in, "Square up, floor 80 %");
  if (!check_equal("a planned stop", std::string(rammp::curb::plan_class_name(s.plan_class)),
                   std::string("planned stop"))) {
    return;
  }
  double dwell = 0.0;
  bool only_at_stops = true;
  for (const rammp::curb::ScheduleSample &sm : s.samples) {
    dwell += sm.stop ? sm.dwell_seconds : 0.0;
    only_at_stops = only_at_stops && (sm.stop || sm.dwell_seconds == 0.0);
  }
  check("a dwell only at a stop", only_at_stops);
  check(text("the stops rest a while (%.2f s)", dwell), dwell > 0.0);
  plan_check_rates(in, s, "Square up, floor 80 %");
  plan_dry_run_of("Square up, floor 80 %", in, s);
}

TEST_CASE("Curb.Planner.TiltProfileBlends") {
  // Two stretches leaning the same way, closer than two easings: straight from the larger to the
  // smaller (no stop at the larger's level, no dip), the base's turn (pitch and roll together)
  // within the rate and its change everywhere; level before the first and after the last. Then too
  // close for even that at the speed: a gap named, and the speed that would let it.
  const double rate = 3.0, accel = 4.0;
  const int n = 400;
  auto run = [&](double speed, std::vector<Vec2d> &out, std::vector<rammp::curb::TiltGap> &tight,
                 std::uint8_t mode = 0) {
    std::vector<double> seconds, s;
    for (int k = 0; k < n; ++k) {
      seconds.push_back(k / speed);
      s.push_back(k);
    }
    const rammp::curb::TiltHold holds[2] = {{120, 165, Vec2d(3.5, -3.5)},
                                            {203, 260, Vec2d(1.25, -1.25)}};
    const std::uint8_t modes[3] = {mode, mode, mode};
    return rammp::curb::tilt_profile(seconds, s, holds, rate, accel, out, &tight, modes);
  };
  // The base's turn (pitch and roll together) within the rate and its change at every sample, at
  // Speed; the largest rate of either axis and of the two together.
  auto smooth = [&](const std::vector<Vec2d> &t, double speed, double *out_axis = nullptr,
                    double *out_total = nullptr) {
    const double d = 1.0 / speed;
    bool ok = true;
    double axis = 0.0, total = 0.0;
    for (int k = 1; k < count(t); ++k) {
      const Vec2d r = (t[k] - t[k - 1]) / d;
      axis = max(axis, max(abs(r.x()), abs(r.y())));
      total = max(total, length(r));
      ok = ok && length(r) <= rate * (1.0 + 1e-9) + 1e-9;
      if (k > 1) {
        ok = ok &&
             length((t[k] - 2.0 * t[k - 1] + t[k - 2]) / (d * d)) <= accel * (1.0 + 1e-9) + 1e-9;
      }
    }
    if (out_axis) {
      *out_axis = axis;
    }
    if (out_total) {
      *out_total = total;
    }
    return ok;
  };
  std::vector<Vec2d> tilt;
  std::vector<rammp::curb::TiltGap> tight;
  check("at 20 cm/s every easing fits", run(20.0, tilt, tight));
  check_equal("none too tight", count(tight), 0);
  int bad = 0;
  for (int k = 0; k < n; ++k) {
    for (int a = 0; a < 2; ++a) {
      const double v = a == 0 ? tilt[k].x() : tilt[k].y();
      const double sign = a == 0 ? 1.0 : -1.0;
      if (k >= 120 && k <= 165 && !nearly_equal(v, 3.5 * sign, 1e-12)) {
        ++bad;
      }
      if (k >= 203 && k <= 260 && !nearly_equal(v, 1.25 * sign, 1e-12)) {
        ++bad;
      }
      if (k > 165 && k < 203 && (abs(v) < 1.25 - 1e-12 || abs(v) > 3.5 + 1e-12)) {
        ++bad;
      }
    }
  }
  check_equal("held exactly, and between the two levels between them", bad, 0);
  check("within the rate and its change", smooth(tilt, 20.0));
  check("level at either end", nearly_zero(tilt[0], 1e-12) && nearly_zero(tilt.back(), 1e-12));
  // Out of the larger early: already easing at the sample after it.
  check(text("easing out of the larger tilt as it ends (%.4f)", tilt[166].x()),
        tilt[166].x() < 3.5 && tilt[166].x() > 3.4);
  // At 35 cm/s the 38 cm between them is 1.09 s, under the 1.81 s the change
  // (3.18 deg of turn) takes; at 20 cm/s, 1.90 s, it fits.
  check_not("at 35 cm/s it does not fit", run(35.0, tilt, tight));
  if (check_equal("one gap", count(tight), 1)) {
    const double need =
        rammp::curb::s_curve_seconds(length(Vec2d(3.5, -3.5) - Vec2d(1.25, -1.25)), rate, accel);
    check_equal("between the stretches", tight[0].first, 165);
    check_equal("to the next", tight[0].last, 203);
    check_equal("needing the change's time", tight[0].need_seconds, need, 1e-9);
    check_equal("and fitting at 38 cm over that", tight[0].cap_cm_s, 38.0 / need, 1e-9);
  }
  // Not hurried but run into the stretches -- within the limits still: centred on the gap (into
  // both), ending as the later begins (into the earlier only), beginning as the earlier ends (into
  // the later only).
  check("centred: within the limits", smooth(tilt, 35.0));
  check("centred: into both stretches", tilt[165].x() < 3.5 - 1e-6 && tilt[203].x() > 1.25 + 1e-6);
  std::vector<rammp::curb::TiltGap> ignored;
  run(35.0, tilt, ignored, 1);
  check("late: within the limits", smooth(tilt, 35.0));
  check("late: the later stretch whole, into the earlier",
        nearly_equal(tilt[203].x(), 1.25, 1e-12) && tilt[165].x() < 3.5 - 1e-6);
  run(35.0, tilt, ignored, 2);
  check("early: within the limits", smooth(tilt, 35.0));
  check("early: the earlier stretch whole, into the later",
        nearly_equal(tilt[165].x(), 3.5, 1e-12) && tilt[203].x() > 1.25 + 1e-6);

  // Between two tilts that turn pitch and roll different ways -- +3 / +1 then +1 / +3 -- the base
  // goes along the straight way between them (pitch plus roll stays 4), never leaning further than
  // either; each axis on its own S-curve, out of its larger early and into its larger late, would
  // dip towards +1 / +1 between them. The easing is timed by the whole turn: a diagonal tilt eased
  // in from level turns the base (pitch and roll together) at the rate, each axis at 1 / sqrt(2) of
  // it.
  {
    std::vector<double> seconds, s;
    for (int k = 0; k < n; ++k) {
      seconds.push_back(k / 10.0);
      s.push_back(k);
    }
    const rammp::curb::TiltHold holds[2] = {{150, 180, Vec2d(3.0, 1.0)},
                                            {200, 230, Vec2d(1.0, 3.0)}};
    std::vector<Vec2d> way;
    rammp::curb::tilt_profile(seconds, s, holds, rate, accel, way);
    bool straight = true;
    double most_off = 0.0;
    for (int k = 181; k < 200; ++k) {
      straight = straight && nearly_equal(way[k].x() + way[k].y(), 4.0, 1e-9);
      most_off = max(most_off, rammp::curb::inclination_deg(way[k].x(), way[k].y()));
    }
    check("between two tilts: along the straight way (pitch + roll 4)", straight);
    check(text("between two tilts: inclined at most %.4f deg, either end %.4f", most_off,
               rammp::curb::inclination_deg(3.0, 1.0)),
          most_off <= rammp::curb::inclination_deg(3.0, 1.0) + 1e-9);
    check("between two tilts: within the rate and its change", smooth(way, 10.0));
    const rammp::curb::TiltHold diag[1] = {{150, 180, Vec2d(2.0, 2.0)}};
    std::vector<Vec2d> in;
    rammp::curb::tilt_profile(seconds, s, diag, rate, accel, in);
    double axis = 0.0, total = 0.0;
    check("diagonal: within the rate and its change", smooth(in, 10.0, &axis, &total));
    check(text("diagonal: the base turning at the rate (%.4f), pitch and roll each at 1 / sqrt(2) "
               "of it (%.4f)",
               total, axis),
          nearly_equal(total, rate, 0.02) && nearly_equal(axis, rate / std::numbers::sqrt2, 0.01));
  }
}

TEST_CASE("Curb.Planner.TiltCandidatesOrder") {
  // The tilts of one size are one inclination -- the base's total tilt, not its larger axis -- on a
  // ring about the grid apart along it: the four along the axes first, then by how far they lean
  // from the nearest axis, the diagonals last.
  const std::vector<Vec2d> c = rammp::curb::tilt_candidates(1.0, 0.25);
  // A quarter of the ring is pi/2 x 1.0 deg long: ceil(6.28) = 7 steps.
  check_equal("the ring about 0.25 deg apart", count(c), 28);
  bool on_ring = true, unique = true;
  for (int i = 0; i < count(c); ++i) {
    on_ring = on_ring && nearly_equal(rammp::curb::inclination_deg(c[i].x(), c[i].y()), 1.0, 1e-9);
    for (int j = 0; j < i; ++j) {
      unique = unique && !nearly_equal(c[i], c[j], 1e-9);
    }
  }
  check("every one inclines the base 1.0 deg", on_ring);
  check("no tilt twice", unique);
  bool axes_first = count(c) >= 4;
  for (int i = 0; i < 4 && i < count(c); ++i) {
    axes_first = axes_first && min(abs(c[i].x()), abs(c[i].y())) == 0.0 &&
                 max(abs(c[i].x()), abs(c[i].y())) == 1.0;
  }
  check("along the axes first, exactly", axes_first);
  // How far each leans from the nearest axis (deg of azimuth, in tan space).
  auto from_axis = [](const Vec2d &d) {
    const double a = rad_to_deg(atan2(abs(tan(deg_to_rad(d.y()))), abs(tan(deg_to_rad(d.x())))));
    return min(a, 90.0 - a);
  };
  bool ordered = true;
  for (int i = 1; i < count(c); ++i) {
    ordered = ordered && from_axis(c[i]) >= from_axis(c[i - 1]) - 1e-9;
  }
  check("never nearer an axis than the one before", ordered);
  check(text("the last within half a step of a diagonal (%.2f deg from an axis)",
             from_axis(c.back())),
        count(c) > 0 && from_axis(c.back()) >= 45.0 - 0.5 * 90.0 / 7.0 - 1e-9);
  // A larger ring has more of them, still about the grid apart.
  check_equal("5 deg: 4 x ceil(31.4)", count(rammp::curb::tilt_candidates(5.0, 0.25)), 128);
  check_equal("nothing at 0", count(rammp::curb::tilt_candidates(0.0, 0.25)), 0);
  // A tilt made larger keeps the way it leans.
  const Vec2d larger = rammp::curb::tilt_at_inclination(Vec2d(1.0, -2.0), 4.0);
  check(text("made 4 deg: (%+.4f, %+.4f)", larger.x(), larger.y()),
        nearly_equal(rammp::curb::inclination_deg(larger.x(), larger.y()), 4.0, 1e-9) &&
            larger.x() > 0.0 && larger.y() < 0.0 &&
            nearly_equal(tan(deg_to_rad(larger.y())) / tan(deg_to_rad(larger.x())),
                         tan(deg_to_rad(-2.0)) / tan(deg_to_rad(1.0)), 1e-9));
}

TEST_CASE("Curb.Planner.TiltEscalation") {
  // The tilt search's order (search_tilts): every try by the inclination it comes to, least first;
  // of one size a least tilt before one made larger; a candidate's escalations only once its least
  // tilt's plan has failed; a tilt set planned once never again; none over the limit.
  using namespace rammp::curb;
  const double steps[] = {0.25, 0.5, 1.0};
  auto all_stand = [](int, int, const Vec2d &) { return true; };
  auto name = [](const TiltTry &t) { return text("%d+%.2f", t.candidate, t.more); };
  auto in_one = [](const std::vector<std::string> &a) { return join(a, " "); };
  // Two candidates, one stretch each, whose least tilts incline the base 2.0 and 2.25 deg. The
  // first verifies only 0.5 larger, the second at its least: the second's 2.25 is taken -- before
  // the first's 2.0 made 0.25 larger, which comes to the same.
  {
    const std::vector<TiltSearchCandidate> c = {{0, TiltPick::RING, {Vec2d(2.0, 0.0)}},
                                                {1, TiltPick::RING, {Vec2d(0.0, 2.25)}}};
    std::vector<std::string> order;
    const TiltSearchResult r = search_tilts(
        c, 3.5, 0.25, steps, 99, all_stand, [&](const TiltTry &t, std::vector<int> &failing) {
          order.push_back(name(t));
          failing = {0};
          return t.candidate == 1 ? t.more == 0.0 : t.more >= 0.5;
        });
    check("the second candidate's least tilt is taken",
          r.found && r.planned.candidate == 1 && r.planned.more == 0.0 && r.planned.size == 2.25);
    check_equal("planned after the first's least tilt only", in_one(order),
                std::string("0+0.00 1+0.00"));
  }
  // A candidate whose least tilt is far larger comes after the others made larger to less than it:
  // 1.0 deg made 0.25, 0.5 and 1.0 larger is tried before another candidate's 3.0; at a limit of
  // 3.5 that one's 1.0 larger is cut (named), and a tilt set two ways agree on is planned once.
  {
    const std::vector<TiltSearchCandidate> c = {{0, TiltPick::RING, {Vec2d(1.0, 0.0)}},
                                                {1, TiltPick::RING, {Vec2d(3.0, 0.0)}}};
    std::vector<std::string> order;
    const TiltSearchResult r = search_tilts(c, 3.5, 0.25, steps, 99, all_stand,
                                            [&](const TiltTry &t, std::vector<int> &failing) {
                                              order.push_back(name(t));
                                              failing = {0};
                                              return false;
                                            });
    check_not("nothing verifies", r.found);
    check_equal("by the inclination they come to, each once", in_one(order),
                std::string("0+0.00 0+0.25 0+0.50 0+1.00 1+0.00 1+0.25 1+0.50"));
    check_equal("seven plans", r.plans, 7);
    check_equal("the least tilt over the limit not tried: 4.0", r.cut_deg, 4.0, 1e-9);
    check_not("not cut short", r.capped);
  }
  // A least tilt over the limit is not tried, and named.
  {
    const std::vector<TiltSearchCandidate> c = {{0, TiltPick::RING, {Vec2d(0.0, -4.0)}}};
    int plans = 0;
    const TiltSearchResult r =
        search_tilts(c, 3.5, 0.25, steps, 99, all_stand,
                     [&](const TiltTry &, std::vector<int> &) { return ++plans < 0; });
    check("over the limit: no plan, 4.0 named",
          !r.found && plans == 0 && nearly_equal(r.cut_deg, 4.0, 1e-9));
  }
  // What a candidate's escalation comes to: its stretches' inclinations 1.5, 2.75 and 0.25, the
  // first failing. Made 1.0 larger it is still the 2.75 of the second stretch -- tried at that
  // size, before another candidate's 3.0; made 1.5 larger it comes to 3.0, after that candidate's
  // least tilt.
  {
    const double big[] = {1.0, 1.5};
    const std::vector<TiltSearchCandidate> c = {
        {0, TiltPick::RING, {Vec2d(1.5, 0.0), Vec2d(0.0, 2.75), Vec2d(0.25, 0.0)}},
        {1, TiltPick::RING, {Vec2d(3.0, 0.0)}}};
    std::vector<std::string> order;
    std::vector<double> sizes;
    search_tilts(c, 5.0, 0.25, big, 99, all_stand,
                 [&](const TiltTry &t, std::vector<int> &failing) {
                   order.push_back(name(t));
                   sizes.push_back(t.size);
                   failing = {0};
                   return false;
                 });
    check_equal("the least, its 2.75 made larger, the other's 3.0, then its 3.0, then the other's "
                "made larger",
                in_one(order), std::string("0+0.00 0+1.00 1+0.00 0+1.50 1+1.00 1+1.50"));
    check("at 2.75, 2.75, 3.0, 3.0, 4.0 and 4.5",
          count(sizes) == 6 && nearly_equal(sizes[1], 2.75, 1e-9) &&
              nearly_equal(sizes[3], 3.0, 1e-9) && nearly_equal(sizes[4], 4.0, 1e-9) &&
              nearly_equal(sizes[5], 4.5, 1e-9));
  }
  // Two picks of one candidate plan, both verifying: the square's 3.55 deg (+2.25 / +2.75) goes
  // before the ring's 3.75, a fifth of a degree more; a square's 3.748 (-3.0 / +2.25) is alike to
  // the ring's 3.75, and the ring's goes first.
  {
    const Vec2d ring375 = tilt_at_inclination(Vec2d(1.0, 1.7), 3.75);
    const std::vector<TiltSearchCandidate> c = {{0, TiltPick::RING, {ring375}},
                                                {0, TiltPick::SQUARE, {Vec2d(2.25, 2.75)}}};
    const TiltSearchResult r =
        search_tilts(c, 5.0, 0.25, steps, 99, all_stand,
                     [&](const TiltTry &, std::vector<int> &) { return true; });
    check(text("the square's 3.55 first (%.3f)", r.planned.size),
          r.found && r.planned.candidate == 1);
    const std::vector<TiltSearchCandidate> d = {{0, TiltPick::RING, {ring375}},
                                                {0, TiltPick::SQUARE, {Vec2d(-3.0, 2.25)}}};
    const TiltSearchResult q =
        search_tilts(d, 5.0, 0.25, steps, 99, all_stand,
                     [&](const TiltTry &, std::vector<int> &) { return true; });
    check(
        text("a square's 3.748 alike to the ring's 3.75: the ring's first (%.4f)", q.planned.size),
        q.found && q.planned.candidate == 0);
  }
  // At most max_plans larger tries, the least inclined first, and saying so; every candidate's
  // least tilt is planned regardless -- a far larger one that verifies is found past the cap, never
  // left for a planned stop.
  {
    const std::vector<TiltSearchCandidate> c = {{0, TiltPick::RING, {Vec2d(1.0, 0.0)}},
                                                {1, TiltPick::RING, {Vec2d(3.0, 0.0)}}};
    std::vector<std::string> order;
    const TiltSearchResult r = search_tilts(c, 3.5, 0.25, steps, 2, all_stand,
                                            [&](const TiltTry &t, std::vector<int> &failing) {
                                              order.push_back(name(t));
                                              failing = {0};
                                              return false;
                                            });
    check("two larger tries, then cut short", !r.found && r.plans == 4 && r.capped);
    check_equal("the two least inclined larger ones, and every least tilt", in_one(order),
                std::string("0+0.00 0+0.25 0+0.50 1+0.00"));
    const TiltSearchResult late = search_tilts(c, 3.5, 0.25, steps, 2, all_stand,
                                               [&](const TiltTry &t, std::vector<int> &failing) {
                                                 failing = {0};
                                                 return t.candidate == 1 && t.more == 0.0;
                                               });
    check("a least tilt past the cap that verifies is taken",
          late.found && late.planned.candidate == 1 && late.planned.more == 0.0);
  }

  // A stretch made larger takes a tilt of its larger inclination that keeps a pose, not its found
  // tilt made larger: one that keeps a pose wherever the roll is at least 3 deg, found at (+1.0,
  // +2.57) on the ring of 2.75, is (0, +3.0) at 3.0 -- not (+1.09, +2.80).
  {
    Vec2d at = Vec2d{};
    const bool found = rammp::curb::least_inclination_at(
        3.0, 0.25, [](const Vec2d &d) { return d.y() >= 3.0 - 1e-9; }, at);
    check(text("the least inclination at 3.0 deg: (%+.2f, %+.2f)", at.x(), at.y()),
          found && nearly_equal(at, Vec2d(0.0, 3.0), 1e-9));
    check_not(
        "none when nothing of that size keeps a pose",
        rammp::curb::least_inclination_at(3.0, 0.25, [](const Vec2d &) { return false; }, at));
    // Of the ring's tilts that keep a pose, the one furthest from one that does not: where pitch
    // and roll must both be at least 1 deg, the arc that stands runs from about 20 to 70 deg round
    // the ring, and the tilt taken is its middle, near the diagonal -- not the first of the arc in
    // the ring's order (about +2.75 / +1.2).
    const bool arc = rammp::curb::least_inclination_at(
        3.0, 0.25, [](const Vec2d &d) { return d.x() >= 1.0 && d.y() >= 1.0; }, at);
    check(text("the middle of the arc that stands: (%+.2f, %+.2f)", at.x(), at.y()),
          arc && at.x() >= 1.0 && at.y() >= 1.0 && abs(at.x() - at.y()) < 0.25 &&
              nearly_equal(rammp::curb::inclination_deg(at.x(), at.y()), 3.0, 1e-9));
    // A ring that stands all round: the first, along an axis.
    rammp::curb::least_inclination_at(3.0, 0.25, [](const Vec2d &) { return true; }, at);
    check(text("all round: the first (%+.2f, %+.2f)", at.x(), at.y()),
          nearly_equal(at, Vec2d(3.0, 0.0), 1e-9));
  }
}

TEST_CASE("Curb.Planner.TiltPicks") {
  // The square of a larger axis: the four along the axes first, then leaning further from them a
  // grid step of the smaller axis at a time, the corners last; every one that large on its larger
  // axis.
  using namespace rammp::curb;
  const std::vector<Vec2d> sq = square_candidates(1.0, 0.25);
  check_equal("4 + 3 x 8 + 4 of them", count(sq), 32);
  bool size = true, order = true;
  for (int i = 0; i < count(sq); ++i) {
    size = size && pick_size(TiltPick::SQUARE, sq[i]) == 1.0;
    order = order && (i == 0 || min(abs(sq[i].x()), abs(sq[i].y())) >=
                                    min(abs(sq[i - 1].x()), abs(sq[i - 1].y())));
  }
  check("each 1.0 on its larger axis", size);
  check("never nearer an axis than the one before", order);
  check("along the axes first",
        count(sq) > 3 && sq[0] == Vec2d(1.0, 0.0) && sq[3] == Vec2d(0.0, -1.0));

  // Where a stretch keeps a pose only pitched 1.8 deg nose down or more and rolled 1.5 or more: the
  // square's least is -2.0 / +1.5 (its larger axis 2.0, 2.4993 deg of inclination) -- a grid value
  // of each axis -- and the ring's least on the ring of 2.5, the middle of its arc that stands.
  auto stands = [](const Vec2d &d) { return d.x() <= -1.8 && d.y() >= 1.5; };
  Vec2d square, ring;
  const bool square_found = pick_least_tilt(TiltPick::SQUARE, 0.25, 5.0, stands, square);
  const bool ring_found = pick_least_tilt(TiltPick::RING, 0.25, 5.0, stands, ring);
  check(text("the square's least: (%+.3f, %+.3f)", square.x(), square.y()),
        square_found && square == Vec2d(-2.0, 1.5));
  check(text("the ring's least: (%+.3f, %+.3f), %.3f deg", ring.x(), ring.y(),
             inclination_deg(ring.x(), ring.y())),
        ring_found && stands(ring) && nearly_equal(inclination_deg(ring.x(), ring.y()), 2.5, 1e-9));
  check_equal("sizes: the square's its larger axis", pick_size(TiltPick::SQUARE, square), 2.0,
              1e-12);
  check_equal("sizes: the ring's its inclination", pick_size(TiltPick::RING, ring), 2.5, 1e-9);
  // The square never takes a tilt inclining the base over the limit: at 2.4
  // its 2.0 has none (-2.0 / +1.5 inclines it 2.4993).
  Vec2d out;
  check_not("none within a 2.4 deg limit",
            pick_tilt_at(TiltPick::SQUARE, 2.0, 0.25, 2.4, stands, out));
  // Made larger, each keeps the way it leans: the square by its larger axis,
  // the ring by its inclination.
  check("the square's made 2.5 on its larger axis",
        nearly_equal(scaled_tilt(TiltPick::SQUARE, square, 2.5), Vec2d(-2.5, 1.875), 1e-12));
  const Vec2d r3 = scaled_tilt(TiltPick::RING, ring, 3.0);
  check("the ring's made 3.0 deg of inclination",
        nearly_equal(inclination_deg(r3.x(), r3.y()), 3.0, 1e-9) && r3.x() < 0.0 && r3.y() > 0.0);
}

TEST_CASE("Curb.Planner.TiltSearchSharedRoll") {
  // Two stretches whose plan verifies only when they share their roll (the easing between them
  // turning the pitch alone): the first keeps a pose rolled 1.5 deg or more and not pitched nose
  // up, the second only pitched 1.8 nose down or more and rolled 1.5 or more. Each stretch's least
  // by the ring -- (0, +1.5) and the middle of the second's arc on the ring of 2.5, rolled about
  // +1.59 -- do not share it, nor any of those made larger; the square's -- (0, +1.5) and (-2.0,
  // +1.5) -- do. The search tries both picks, the least inclined first (by the 0.25 deg step the
  // inclination lies in; of one step the ring's first), and takes the square's: 2.4993 deg, in the
  // second plan.
  using namespace rammp::curb;
  const double steps[] = {0.25, 0.5, 1.0};
  auto stands = [](int stretch, const Vec2d &d) {
    return stretch == 0 ? d.y() >= 1.5 - 1e-12 && d.x() <= 1e-12 : d.x() <= -1.8 && d.y() >= 1.5;
  };
  auto least = [&](TiltPick pick) {
    TiltSearchCandidate c;
    c.pick = pick;
    for (int r = 0; r < 2; ++r) {
      Vec2d t = Vec2d{};
      check("each stretch has a least tilt",
            pick_least_tilt(pick, 0.25, 3.0, [&](const Vec2d &d) { return stands(r, d); }, t));
      c.tilts.push_back(t);
    }
    return c;
  };
  const TiltSearchCandidate by_ring = least(TiltPick::RING), by_square = least(TiltPick::SQUARE);
  auto verifies = [&](const TiltTry &t, std::vector<int> &failing) {
    failing = {0, 1};
    return stands(0, t.tilts[0]) && stands(1, t.tilts[1]) &&
           abs(t.tilts[0].y() - t.tilts[1].y()) < 1e-9;
  };
  auto stands_c = [&](int, int r, const Vec2d &d) { return stands(r, d); };
  const std::vector<TiltSearchCandidate> ring_only = {by_ring};
  const TiltSearchResult a = search_tilts(ring_only, 3.0, 0.25, steps, 99, stands_c, verifies);
  check_not(text("by the ring alone, no plan within 3 deg (%d tried)", a.plans), a.found);
  const std::vector<TiltSearchCandidate> both = {by_ring, by_square};
  const TiltSearchResult b = search_tilts(both, 3.0, 0.25, steps, 99, stands_c, verifies);
  const Vec2d p0 = count(b.planned.tilts) > 0 ? b.planned.tilts[0] : Vec2d{};
  const Vec2d p1 = count(b.planned.tilts) > 1 ? b.planned.tilts[1] : Vec2d{};
  check(text("by both: the square's, sharing its roll (%+.2f/%+.2f, %+.2f/%+.2f)", p0.x(), p0.y(),
             p1.x(), p1.y()),
        b.found && b.planned.candidate == 1 && b.planned.more == 0.0);
  check(text("at %.4f deg, in the second plan (%d), after the ring's of the same step",
             b.planned.size, b.plans),
        nearly_equal(b.planned.size, inclination_deg(-2.0, 1.5), 1e-9) && b.plans == 2);
  check_equal("2.4993 deg is alike to 2.5 (TiltOrderDeg)", tilt_step(b.planned.size, kTiltOrderDeg),
              2.5, 1e-12);
  check_equal("2.5 is in its own step", tilt_step(2.5, kTiltOrderDeg), 2.5, 1e-12);
  check("3.55 goes before 3.75", tilt_step(3.55, kTiltOrderDeg) < tilt_step(3.75, kTiltOrderDeg));
  check("2.66 goes before 2.75", tilt_step(2.66, kTiltOrderDeg) < tilt_step(2.75, kTiltOrderDeg));
}

TEST_CASE("Curb.Planner.RollingEntry") {
  // Rolling in at 35 cm/s with a long level-in (the centre wheels held 20 cm up in the drive
  // stance): the plan starts at the entry speed and asks no harder braking than Deceleration -- the
  // level-in's cap is reached on the braking curve, not at once -- and its dry run, from 35 cm/s,
  // keeps it.
  rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  for (const int leg : {kPlanCl, kPlanCr}) {
    in.legs[leg].measured[1] += 20.0;
    in.legs[leg].off_ground = true;
  }
  in.entry_speed_cm_s = 35.0;
  const rammp::curb::CurbSchedule s = plan_and_log(in, "Square up, rolling in");
  if (!check("planned", s.is_valid())) {
    return;
  }
  check_equal("from the entry speed", s.samples[0].v, 35.0, 1e-6);
  const double dec = in.tuning.deceleration;
  bool brake = true;
  bool capped = false;
  for (const rammp::curb::ScheduleSample &sm : s.samples) {
    brake = brake && sm.v >= sqrt(max(0.0, 35.0 * 35.0 - 2.0 * dec * sm.s)) - 0.01;
    capped = capped || (sm.s <= s.level_from_s && sm.v < 35.0 - 1.0);
  }
  check("never slower than braking at Deceleration from it", brake);
  check("and slowed for the level-in", capped);
  // The level-in: as long as it takes, unless the floor holds it shorter.
  double seconds = 0.0;
  for (int k = 1; k < count(s.samples) && k <= round_to_int(s.level_from_s / s.sample_cm); ++k) {
    seconds += s.sample_cm / max(0.5, 0.5 * (s.samples[k].v + s.samples[k - 1].v));
  }
  check(text("the level-in has its %.2f s (%.2f)", s.level_in_seconds, seconds),
        seconds >= s.level_in_seconds - 0.02);
  plan_dry_run_of("Square up, rolling in", in, s);
}

TEST_CASE("Curb.Planner.CrankRateLengthensLift") {
  // Corners whose cranks may turn only 0.6 rad/s (well under leg_speed 30 on the made-up 4-bar):
  // their lifts begin earlier and their landings take longer than with no limit.
  const rammp::curb::PlannerInput free = plan_on(plan_scenario("Square", true));
  rammp::curb::PlannerInput slow = free;
  for (const int leg : {kPlanFl, kPlanFr, kPlanRl, kPlanRr}) {
    slow.legs[leg].max_crank_rate_rad_s = 0.6;
  }
  // (Timed whether or not the slower legs still make a plan.)
  const rammp::curb::CurbSchedule a = rammp::curb::plan_crossing(free);
  const rammp::curb::CurbSchedule b = plan_and_log(slow, "Square up, cranks at 0.6 rad/s");
  if (!check("both timed", count(a.wheels) == 6 && count(b.wheels) == 6)) {
    return;
  }
  for (const int leg : {kPlanFl, kPlanRl}) {
    check(text("%s lifts longer (%.2f s against %.2f)", plan_leg_name[leg], b.wheels[leg].t_lift,
               a.wheels[leg].t_lift),
          b.wheels[leg].t_lift > a.wheels[leg].t_lift + 0.05);
    check(text("%s lands longer (%.2f s against %.2f)", plan_leg_name[leg], b.wheels[leg].t_plant,
               a.wheels[leg].t_plant),
          b.wheels[leg].t_plant > a.wheels[leg].t_plant + 0.01);
  }
}

TEST_CASE("Curb.Planner.DriveStanceChecked") {
  // A drive stance with its rear corners up and its centre wheels a little aft: it keeps more
  // standing still than braking or speeding up. With min_stability_margin between the two: standing
  // still, the robot levels in first, before it moves; rolling, at once as it rolls on (the stance
  // over min_live_stability_margin_cm); with that floor between the two too, at once holding its
  // speed; with it over both, refused, naming the stance. With room to spare, none of these.
  rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  for (const int leg : {kPlanRl, kPlanRr}) {
    in.legs[leg].measured[1] += 8.0;
    in.legs[leg].off_ground = true;
  }
  for (const int leg : {kPlanCl, kPlanCr}) {
    in.legs[leg].measured[0] = -6.0;
  }
  const rammp::curb::PlanModel m(in);
  std::vector<Vec2d> xz;
  std::uint32_t support = 0;
  for (int i = 0; i < 6; ++i) {
    xz.push_back(in.legs[i].measured);
    support |= (in.legs[i].off_ground ? 0u : 1u) << i;
  }
  const double dynamic = m.pose_margin_at(xz, support, 0, 0.0, in.origin_z, 0.0, 0.0, true);
  const double Static = m.pose_margin_at(xz, support, 0, 0.0, in.origin_z, 0.0, 0.0, false);
  if (!check(text("the stance keeps more standing (%.2f cm) than braking or speeding up (%.2f)",
                  Static, dynamic),
             Static > dynamic + 0.2 && dynamic > in.tuning.min_live_stability_margin_cm)) {
    return;
  }
  in.tuning.min_stability_margin = static_cast<float>(0.5 * (Static + dynamic));
  const rammp::curb::CurbSchedule rest = plan_and_log(in, "from a marginal stance, standing");
  check("standing: levels in standing still", rest.level_in_at_rest && rest.level_from_s == 0.0);
  check_not("and is not refused for the stance", mentions(rest.summary, "drive stance"));
  check_equal("its margin reported", rest.approach_margin_cm, dynamic, 1e-9);
  in.entry_speed_cm_s = 20.0;
  const rammp::curb::CurbSchedule rolling = plan_and_log(in, "from a marginal stance, rolling");
  check("rolling: levels in at once", rolling.level_in_at_once && !rolling.level_in_at_rest &&
                                          !rolling.hold_speed_through_level_in);
  check_not("and is not refused for the stance", mentions(rolling.summary, "drive stance"));
  in.tuning.min_live_stability_margin_cm = static_cast<float>(0.5 * (Static + dynamic));
  in.tuning.min_stability_margin = static_cast<float>(Static + 0.1);
  const rammp::curb::CurbSchedule hold =
      plan_and_log(in, "from a marginal stance, rolling, steady only");
  check("rolling with the floor at a steady speed only: levels in at once, holding its speed",
        hold.hold_speed_through_level_in);
  bool held = true;
  for (const rammp::curb::ScheduleSample &sm : hold.samples) {
    held = held && (sm.s > hold.level_from_s + 1e-9 || nearly_equal(sm.v, 20.0, 0.01));
  }
  check("its speed held through the level-in", hold.is_valid() ? held : true);
  in.tuning.min_live_stability_margin_cm = static_cast<float>(Static + 0.1);
  const rammp::curb::CurbSchedule no = plan_and_log(in, "from a stance under the floor, rolling");
  check_equal("under the floor, rolling: refused",
              std::string(rammp::curb::plan_class_name(no.plan_class)), std::string("refused"));
  check("naming the stance and MinLiveStabilityMarginCm",
        mentions(no.summary, "drive stance") && mentions(no.summary, "MinLiveStabilityMarginCm"));
  const rammp::curb::CurbSchedule ample =
      rammp::curb::plan_crossing(plan_on(plan_scenario("Square", true)));
  check_not("a stance with room to spare levels in on the way",
            ample.level_in_at_rest || ample.level_in_at_once || ample.hold_speed_through_level_in);
}

namespace {
/**
 * The robot in a tilted stance on flat ground: each leg's height moved so that its wheel stays on
 * the ground under a base pitched pitch_deg (nose up) and rolled roll_deg (+Y up) about its origin.
 */
rammp::curb::PlannerInput tilted_stance(rammp::curb::PlannerInput in, double pitch_deg,
                                        double roll_deg) {
  const double tp = tan(deg_to_rad(pitch_deg));
  const double tr = tan(deg_to_rad(roll_deg));
  for (int i = 0; i < 6; ++i) {
    rammp::curb::PlannerLeg &p = in.legs[i];
    const double z0 = p.measured.y();
    const double y = in.model.legs[i].y;
    for (int pass = 0; pass < 3; ++pass) {
      p.measured[1] = z0 - p.measured.x() * tp - y * tr;
      if (in.model.legs[i].kind == LegKind::FOUR_BAR) {
        p.measured[0] = in.model.legs[i].four_bar.x_at(p.measured.y());
      }
    }
  }
  in.attitude_deg = Vec2d(pitch_deg, roll_deg);
  return in;
}
} // namespace

TEST_CASE("Curb.Planner.LevelInAtRestWhenSlow") {
  // Standing still on a road falling 6 deg towards the curb in a drive stance
  // pitched 6 deg nose down, the robot levels in as soon as the crossing
  // begins (Back: cm further from the curb than the test terrain's start,
  // negative nearer). Close to the curb its room is too short to level in on the way at
  // the floor speed: it levels in standing still instead, before it moves
  // (Curb.LevelInAtRestShare); with the switch off it levels in on the
  // way, as before. Further back it has the room, and levels in on the way
  // either way; rolling, never standing still. No plan a class worse.
  AnySetting *share = AnySetting::find("Curb.LevelInAtRestShare");
  if (!check_there("Curb.LevelInAtRestShare", share)) {
    return;
  }
  const float share_was = static_cast<float>(share->number());
  auto rank = [](rammp::curb::PlanClass c) {
    return c == rammp::curb::PlanClass::LEVEL
               ? 3
               : (c == rammp::curb::PlanClass::TILT
                      ? 2
                      : (c == rammp::curb::PlanClass::PLANNED_STOP ? 1 : 0));
  };
  int at_rest = 0, on_the_way = 0;
  for (const double back : {-25.0, -15.0, 0.0, 40.0, 160.0}) {
    rammp::curb::PlannerInput in =
        tilted_stance(plan_on(plan_scenario("RoadFalls", true)), -6.0, 0.0);
    const Vec2d was = in.origin;
    in.origin -= in.heading * back;
    in.origin_z += in.terrain.near_side.height_at(in.origin) - in.terrain.near_side.height_at(was);
    share->set_number(0.0f);
    const rammp::curb::CurbSchedule off = rammp::curb::plan_crossing(in);
    const float share_on = share_was > 0.0f ? share_was : 1.3f;
    share->set_number(share_on);
    const rammp::curb::CurbSchedule on = rammp::curb::plan_crossing(in);
    const std::string what = text("%.0f cm back", back);
    note(text("%s: switch off: %s, level-in by %.1f cm over %.2f s%s; on: %s%s", what,
              rammp::curb::plan_class_name(off.plan_class), off.level_from_s, off.level_in_seconds,
              off.level_in_at_rest ? " standing still" : "",
              rammp::curb::plan_class_name(on.plan_class),
              on.level_in_at_rest ? ", standing still" : ""));
    check(text("%s: planned (off: %s; on: %s)", what, off.summary, on.summary),
          off.is_valid() && on.is_valid());
    check_not(text("%s: off, the level-in on the way", what), off.level_in_at_rest);
    check(text("%s: no class worse", what), rank(on.plan_class) >= rank(off.plan_class));
    if (on.level_in_at_rest) {
      ++at_rest;
      check_equal(text("%s: standing still, level from the start", what), on.level_from_s, 0.0);
      // What the switch holds against: the room on the way at the floor speed
      // from rest (rising at Acceleration) is shorter than the level-in's time.
      const double floor = in.tuning.min_speed_fraction * in.tuning.drive_speed;
      const double acc = in.tuning.acceleration;
      const double c = share_on * floor;
      const double t_rise = c / acc, d_rise = 0.5 * acc * t_rise * t_rise;
      const double time = off.level_from_s <= d_rise ? sqrt(2.0 * off.level_from_s / acc)
                                                     : t_rise + (off.level_from_s - d_rise) / c;
      check(text("%s: on the way it would take %.2f s at %.1f cm/s, under the level-in's %.2f s",
                 what, time, c, off.level_in_seconds),
            time < off.level_in_seconds);
    } else {
      ++on_the_way;
    }
    in.entry_speed_cm_s = 20.0;
    const rammp::curb::CurbSchedule rolling = rammp::curb::plan_crossing(in);
    check_not(text("%s, rolling: never standing still", what), rolling.level_in_at_rest);
  }
  share->set_number(share_was);
  check(text("close: standing still (%d starts)", at_rest), at_rest > 0);
  check(text("further back: on the way (%d starts)", on_the_way), on_the_way > 0);
}

TEST_CASE("Curb.Planner.PlannedStopRePoses") {
  // Centre wheels that walk only 2 cm/s, no tilt: rolling, they cannot get where the crossing needs
  // them in time, so the robot stops, rests while they re-pose -- further than they could walk at
  // any speed the plan rolls at -- and goes on. The rest lasts as long as the walk; the dry run
  // makes it.
  rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", false));
  in.tuning.center_shift_speed = 2.0f;
  in.tuning.max_planned_tilt_deg = 0.0f;
  const rammp::curb::CurbSchedule s = plan_and_log(in, "Square down, slow centre wheels");
  if (!check_equal("a planned stop", std::string(rammp::curb::plan_class_name(s.plan_class)),
                   std::string("planned stop"))) {
    return;
  }
  double most = 0.0, dwell = 0.0;
  for (int k = 0; k + 1 < count(s.samples); ++k) {
    const rammp::curb::ScheduleSample &a = s.samples[k];
    const rammp::curb::ScheduleSample &b = s.samples[k + 1];
    if (!a.stop) {
      continue;
    }
    const double move = max(abs(b.x[0] - a.x[0]), abs(b.x[1] - a.x[1]));
    most = max(most, move);
    dwell += a.dwell_seconds;
    check(
        text("the rest at %.0f cm lasts the walk (%.2f s for %.1f cm)", a.s, a.dwell_seconds, move),
        a.dwell_seconds >= move / in.tuning.center_shift_speed - 1e-9);
  }
  // Rolling 1 cm at the floor speed or more, a wheel walks under 0.3 cm.
  check(text("the centre wheels re-pose at rest (%.1f cm)", most), most >= 5.0);
  plan_check_samples(in, s, "Square down, slow centre wheels");
  plan_check_rates(in, s, "Square down, slow centre wheels");
  const rammp::curb::DryRunResult r = plan_dry_run_of("Square down, slow centre wheels", in, s);
  check(text("the dry run rests while they walk (%.1f s, the plan %.1f s)", r.planned_dwell_seconds,
             dwell),
        r.planned_dwell_seconds >=
            0.9 * (dwell - s.planned_stops *
                               (in.tuning.servo_lag_seconds + rammp::curb::kLegSettleSeconds)));
}

// --- the executor, closed round a kinematic robot -----

namespace {
/**
 * What every executor run keeps: done, never under the floor once risen, never stopped, never held;
 * no wheel on the ground in its window, no lifted wheel into the terrain, no forbidden set off the
 * ground; the robot standing; the base within a degree of the plan.
 */
rammp::curb::ExecDryRunResult
exec_run_of(const std::string &what, const rammp::curb::PlannerInput &in,
            const rammp::curb::CurbSchedule &s,
            const rammp::curb::ExecDryRunOptions &options = rammp::curb::ExecDryRunOptions(),
            bool expect_fluid = true) {
  rammp::curb::ExecDryRunOptions traced = options;
  traced.trace_every = 6;
  const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, traced);
  for (const std::string &n : r.notes) {
    note(text("%s: %s", what, n));
  }
  const double floor = in.tuning.min_speed_fraction * in.tuning.drive_speed;
  check_equal(text("%s: wheels on the ground inside their windows", what), r.keep_off_violations,
              0);
  check_equal(text("%s: lifted wheels into the terrain", what), r.into_terrain, 0);
  check_equal(text("%s: ticks with a forbidden set off the ground", what), r.counts.forbidden_ticks,
              0);
  check_equal(text("%s: ticks with a loaded wheel in its window", what), r.counts.window_ticks, 0);
  check_equal(text("%s: lifts before the wheels they wait on had landed", what), r.early_lifts, 0);
  check(text("%s: the robot stands (least margin %.2f cm)", what, r.min_margin_cm),
        r.min_margin_cm >= in.tuning.min_live_stability_margin_cm);
  // The plan's margin where the robot is (the debug view's planned series): none in the approach,
  // whose samples are the drive stance's and carry no margin of their own; the plan's from then on.
  check_equal(text("%s: ticks of the approach with a planned margin", what),
              r.plan_margin_ticks_in_approach, 0);
  // ... nor in the level-in where the robot is still at the plan's level-in samples (the drive
  // stance, or on its way from it).
  check_equal(text("%s: ticks of the level-in at its own samples with a planned margin (of %d)",
                   what, r.level_in_ticks_at_approach_samples),
              r.plan_margin_ticks_in_level_in, 0);
  if (r.done) {
    check(text("%s: a planned margin after the approach (%d ticks)", what,
               r.plan_margin_ticks_after_approach),
          r.plan_margin_ticks_after_approach > 0);
  }
  if (expect_fluid) {
    check(text("%s: done (%.1f s, ended %s)", what, r.seconds,
               rammp::curb::exec_phase_name(r.end_phase)),
          r.done);
    check(text("%s: never under the floor once risen (%.2f cm/s)", what, r.min_speed_cm_s),
          r.min_speed_cm_s >= floor - 1e-6);
    check_equal(text("%s: stops", what), r.stops, 0);
    check_equal(text("%s: holds", what), r.counts.holds, 0);
    // (With no hold there is none to time; kept beside the count so that a
    // run allowed its holds later is still held to the controller's limit.)
    check(text("%s: no hold longer than the controller allows (%.2f s of %.0f)", what,
               r.max_hold_seconds, rammp::curb::kHoldTimeoutSeconds),
          r.max_hold_seconds <= rammp::curb::kHoldTimeoutSeconds);
    // The kinematic robot's base is a rigid fit to its support legs, which a change of the set on
    // the ground tilts at once (the legs then follow a servo lag behind): within 2 deg, the band a
    // crossing's base is held to in simulation.
    check(text("%s: the base within 2 deg of the plan (%.2f)", what, r.max_tilt_deg),
          r.max_tilt_deg <= 2.0);
  }
  if (failing()) {
    // What it did, for whoever reads the failure.
    for (const std::string &l : r.log) {
      note(text("%s log: %s", what, l));
    }
    for (const std::string &l : r.trace) {
      note(text("%s trace: %s", what, l));
    }
  }
  note(text("%s: %.1f s, ended %s, least %.1f cm/s, %d stops, %d holds (the longest %.2f s), lifts "
            "%d on position / %d on time / %d once blocked, braking cap on %d ticks, clearance "
            "%.2f cm, margin %.2f cm, tilt %.2f deg",
            what, r.seconds, rammp::curb::exec_phase_name(r.end_phase), r.min_speed_cm_s, r.stops,
            r.counts.holds, r.max_hold_seconds, r.counts.lifts_on_position, r.counts.lifts_on_time,
            r.counts.lifts_blocked, r.counts.braking_ticks, r.min_swing_clearance_cm,
            r.min_margin_cm, r.max_tilt_deg));
  if (r.max_hold_seconds > rammp::curb::kHoldTimeoutSeconds) {
    // The dry run has no hold clock of its own and goes on; the controller faults a crossing held
    // this long. A disturbed run is not failed for it here (it is asked only what it is asked), but
    // it is said.
    note(text("%s: held %.2f s, longer than the %.0f s the controller allows a hold: it would have "
              "faulted this crossing",
              what, r.max_hold_seconds, rammp::curb::kHoldTimeoutSeconds));
  }
  return r;
}

void exec_run(const std::string &id, bool up) {
  const std::string what = text("%s %s", id, up ? "up" : "down");
  const rammp::curb::PlannerInput in = plan_on(plan_scenario(id, up));
  const rammp::curb::CurbSchedule s = plan_and_log(in, what);
  if (!check(text("%s planned", what), s.is_valid())) {
    return;
  }
  exec_run_of(what, in, s);
}

/**
 * The robot in a drive stance: its front corners Up cm higher than on the
 * ground, off it, and its centre wheels 8 cm forward to carry it.
 */
rammp::curb::PlannerInput fronts_up(rammp::curb::PlannerInput in, double up) {
  for (const int leg : {kPlanFl, kPlanFr}) {
    in.legs[leg].measured[1] += up;
    in.legs[leg].measured[0] = in.model.legs[leg].four_bar.x_at(in.legs[leg].measured.y());
    in.legs[leg].off_ground = true;
  }
  for (const int leg : {kPlanCl, kPlanCr}) {
    in.legs[leg].measured[0] = 8.0;
  }
  return in;
}

} // namespace

TEST_CASE("Curb.Executor.SquareUp") { exec_run("Square", true); }
TEST_CASE("Curb.Executor.SquareDown") { exec_run("Square", false); }
TEST_CASE("Curb.Executor.Oblique30Up") { exec_run("Oblique30", true); }
TEST_CASE("Curb.Executor.Oblique30Down") { exec_run("Oblique30", false); }
TEST_CASE("Curb.Executor.ObliqueNeg30Up") { exec_run("ObliqueNeg30", true); }
TEST_CASE("Curb.Executor.ObliqueNeg30Down") { exec_run("ObliqueNeg30", false); }
TEST_CASE("Curb.Executor.RoadFallsUp") { exec_run("RoadFalls", true); }
TEST_CASE("Curb.Executor.SidewalkRisesDown") { exec_run("SidewalkRises", false); }

TEST_CASE("Curb.Executor.DeadlineKeepsPlan") {
  // A rising centre wheel the plan walks aft reaches each point of its profile that much more
  // travel on, as the plan timed its lift: its deadline takes that walk (Curb.LiftWalk), and holds
  // the robot under the plan's own speed no more than with the wheel taken to move 1:1 with the
  // chassis -- and less, where a lift walks -- on every test terrain, the legs as the plan takes
  // them to be. (Some of what a deadline takes off the plan's speed is its braking ahead of a lift
  // the plan's look-ahead has not reached yet: that is alike either way.)
  AnySetting *walk = AnySetting::find("Curb.LiftWalk");
  if (!check_there("Curb.LiftWalk", walk)) {
    return;
  }
  const int walk_was = static_cast<int>(walk->number());
  int less = 0;
  for (const char *id :
       {"Square", "Oblique30", "ObliqueNeg30", "RoadFalls", "SidewalkRises", "SidewalkTwisted"}) {
    const std::string what = text("%s up", id);
    const rammp::curb::PlannerInput in = plan_on(plan_scenario(id, true));
    const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
    if (!s.is_valid() || s.planned_stops > 0) {
      continue;
    }
    walk->set_number(1);
    const rammp::curb::ExecDryRunResult on =
        exec_run_of(what, in, s, rammp::curb::ExecDryRunOptions(), /*expect_fluid=*/false);
    walk->set_number(0);
    const rammp::curb::ExecDryRunResult off = rammp::curb::exec_dry_run(in, s);
    check(text("%s: a deadline under the plan by at most %.2f cm/s with the walk, %.2f taken 1:1; "
               "the least command %.2f / %.2f",
               what, on.max_deadline_under_plan_cm_s, off.max_deadline_under_plan_cm_s,
               on.min_speed_cm_s, off.min_speed_cm_s),
          on.done && on.max_deadline_under_plan_cm_s <= off.max_deadline_under_plan_cm_s + 0.05 &&
              on.min_speed_cm_s >= off.min_speed_cm_s - 0.05);
    less += on.max_deadline_under_plan_cm_s < off.max_deadline_under_plan_cm_s - 0.5 ? 1 : 0;
  }
  walk->set_number(walk_was);
  check(text("held less under the plan where a lift walks (%d terrains)", less), less > 0);
}

TEST_CASE("Curb.Executor.DoneLevelAfterTilt") {
  // A tilted plan eases its tilt out over its last samples: the crossing is done only where the
  // plan's base is back to level, and only once the base itself (its legs carrying it round a servo
  // lag behind) is within kDoneAttitudeToleranceDeg of it -- so a tilted crossing ends level, not
  // still inclined.
  rammp::curb::PlannerInput in = plan_on(plan_scenario("RoadRises", true));
  in.tuning.max_planned_tilt_deg = 6.0f;
  const rammp::curb::CurbSchedule s = plan_and_log(in, "RoadRises up");
  if (!check_equal("tilted", std::string(rammp::curb::plan_class_name(s.plan_class)),
                   std::string("tilt"))) {
    return;
  }
  const rammp::curb::ExecDryRunResult r = exec_run_of(
      "RoadRises up, tilted", in, s, rammp::curb::ExecDryRunOptions(), /*expect_fluid=*/false);
  check(text("done (%.1f s)", r.seconds), r.done);
  check(text("the plan's base level where it is done (%+.3f / %+.3f deg)",
             r.final_planned_attitude_deg.x(), r.final_planned_attitude_deg.y()),
        rammp::curb::inclination_deg(r.final_planned_attitude_deg.x(),
                                     r.final_planned_attitude_deg.y()) <=
            rammp::curb::kDonePlanTiltDeg + 1e-6);
  check(text("the base within %.2f deg of it at Done (%+.2f / %+.2f deg)",
             rammp::curb::kDoneAttitudeToleranceDeg, r.final_attitude_deg.x(),
             r.final_attitude_deg.y()),
        abs(r.final_attitude_deg.x() - r.final_planned_attitude_deg.x()) <=
                rammp::curb::kDoneAttitudeToleranceDeg &&
            abs(r.final_attitude_deg.y() - r.final_planned_attitude_deg.y()) <=
                rammp::curb::kDoneAttitudeToleranceDeg);
}

TEST_CASE("Curb.Executor.LegLag50") {
  // Legs half as slow again as the plan takes them to be: the lifts come late, so the deadlines
  // slow the robot -- it still crosses, nothing violated, and no slower than it has to be (it may
  // dip under the plan).
  for (const bool up : {true, false}) {
    const std::string what = text("Square %s, legs lagging 50 %% more", up ? "up" : "down");
    const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", up));
    const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
    rammp::curb::ExecDryRunOptions options;
    options.lag_scale = 1.5;
    const rammp::curb::ExecDryRunResult r =
        exec_run_of(what, in, s, options, /*expect_fluid=*/false);
    check(text("%s: done (%.1f s)", what, r.seconds), r.done);
    check_equal(text("%s: stops", what), r.stops, 0);
  }
}

TEST_CASE("Curb.Executor.LegStall") {
  // A front corner whose lift stops 3 cm up, short of clear, climbing: the hard braking cap brings
  // the robot to rest short of its window -- the wheel never meets the face -- and the runtime
  // checks fault, naming the wheel (its leg off its servo lag model, or its lift overrunning); the
  // executor halts and the robot stays at rest there.
  const ScopedRiseEarlyOff rise_under_the_lifts;
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
  rammp::curb::ExecDryRunOptions options;
  options.stall_leg = kPlanFl;
  options.stall_at_cm = 3.0;
  options.max_seconds = 20.0;
  const rammp::curb::ExecDryRunResult r =
      exec_run_of("Square up, front_left stalling", in, s, options, /*expect_fluid=*/false);
  check_not("not done", r.done);
  check(text("faulted, naming the wheel: %s", r.fault_why),
        r.faulted && mentions(r.fault_why, "front_left"));
  check_equal("halted", std::string(rammp::curb::exec_phase_name(r.end_phase)),
              std::string("Halted"));
  check(text("the braking cap bound (%d ticks)", r.counts.braking_ticks),
        r.counts.braking_ticks > 0);
  check(text("at rest at its window, FaceMargin short of the face: %.2f cm past the edge, the "
             "window from %.2f",
             has(r.final_past_edge_cm, kPlanFl) ? r.final_past_edge_cm[kPlanFl] : 0.0,
             s.wheels[kPlanFl].d_up),
        has(r.final_past_edge_cm, kPlanFl) &&
            r.final_past_edge_cm[kPlanFl] <= s.wheels[kPlanFl].d_up + 0.5 &&
            r.final_speed_cm_s < 0.5);
}

TEST_CASE("Curb.Executor.TakesOverHeldLegs") {
  // While the plan is made the controller holds each leg at its command, and
  // a leg under load settles a little off it (the longer the plan takes, the
  // further). The executor begins with each leg's command where it was held
  // -- not where the leg measures, which would move the stance by the settle
  // as the crossing begins, and so make the approach stance turn on how long
  // the plan took. Made-up settle of 0.5 cm on every leg; with
  // Curb.TakeOverHeldLegs 0 (the measured heights) the commands jump
  // by it.
  AnySetting *take_over = AnySetting::find("Curb.TakeOverHeldLegs");
  if (!check_there("Curb.TakeOverHeldLegs", take_over)) {
    return;
  }
  const int was = static_cast<int>(take_over->number());
  for (const char *id : {"Square", "Oblique30"}) {
    for (const bool up : {true, false}) {
      const rammp::curb::PlannerInput in = plan_on(plan_scenario(id, up));
      const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
      if (!check(text("%s %s planned", id, up ? "up" : "down"), s.is_valid())) {
        continue;
      }
      rammp::curb::ExecDryRunOptions options;
      options.begin_off_cm = 0.5;
      options.max_seconds = 30.0;
      for (const int mode : {1, 0}) {
        take_over->set_number(mode);
        const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, options);
        const std::string what =
            text("%s %s, every leg settled 0.5 cm off its held command (TakeOverHeldLegs %d): the "
                 "commands moved %.3f cm as the crossing began; %s",
                 id, up ? "up" : "down", mode, r.begin_leg_jump_cm,
                 r.done ? "done" : text("ended %s", rammp::curb::exec_phase_name(r.end_phase)));
        if (mode == 1) {
          check(what + ": taken over where held", r.begin_leg_jump_cm <= 0.02);
          check(what + ": crossed", r.done);
        } else {
          check(what + ": from the measurement, by the settle", r.begin_leg_jump_cm >= 0.45);
        }
      }
    }
  }
  take_over->set_number(was);
}

TEST_CASE("Curb.Executor.WalkedRoom") {
  // A planted centre wheel's hard braking cap takes the walk the plan has it make as room
  // (walked_room_cm) -- only the walk it is sure to make (walk_ahead_cm). Following its command,
  // the plan's own walk from its point here on; lagging that walk, not the lag as well; stalled
  // (off its servo lag model, or off the plan by more than kLagFreeCm), no walk aft at all: the
  // room is then as the wheel moves with the chassis, so the robot is brought to rest short of the
  // window and not carried in by a walk the leg is not making. Forward, it is taken to catch up to
  // the plan.
  using rammp::curb::walk_ahead_cm;
  using rammp::curb::walk_tracking;
  check("following: on its lag model and near the plan", walk_tracking(4.6, 4.5, true, 4.55));
  check_not("off its lag model by more than TrackingErrorCm: not following",
            walk_tracking(4.6, 4.5, true, 5.5));
  check_not("off the plan by more than LagFreeCm: not following",
            walk_tracking(8.0, 4.5, false, 0.0));
  check_equal("following an aft walk half a cm behind: the plan's walk from its own point",
              walk_ahead_cm(5.0, 4.5, 0.0, true), -4.5, 1e-12);
  check_equal("ahead of an aft walk: from where it is", walk_ahead_cm(4.0, 4.5, 0.0, true), -4.0,
              1e-12);
  check_equal("behind a forward walk: catching up to the plan's there",
              walk_ahead_cm(4.0, 4.5, 8.0, true), 4.0, 1e-12);
  check_equal("stalled, the plan walking aft: no walk", walk_ahead_cm(8.0, 0.0, -2.0, false), 0.0,
              1e-12);
  check_equal("stalled, the plan forward of it: taken to get there",
              walk_ahead_cm(0.0, 2.0, 5.0, false), 5.0, 1e-12);
  // A wheel 10 cm short of its window (square on), the plan walking it 6 cm aft over the next 20 cm
  // of travel, from a leg 6 cm forward of the plan (stalled where the walk began) or on it.
  const double past_edge = -20.0, window = -10.0, one_to_one = 10.0;
  auto plan_x = [](double s) { return 6.0 - 6.0 * clamp(s / 20.0, 0.0, 1.0); };
  const double plan_s = 12.0; // the plan's travel now: its fore/aft here 2.4
  for (const bool stalled : {false, true}) {
    const double x_now = stalled ? 6.0 : plan_x(plan_s);
    const bool tracking = walk_tracking(x_now, plan_x(plan_s), false, 0.0);
    const double room =
        rammp::curb::walked_room_cm(past_edge, window, 1.0, one_to_one, [&](double a) {
          return walk_ahead_cm(x_now, plan_x(plan_s), plan_x(plan_s + a), tracking);
        });
    if (stalled) {
      check_equal(
          "stalled 3.6 cm forward of the plan: the room as the wheel moves with the chassis", room,
          one_to_one, 1e-9);
    } else {
      // It walks the rest, 2.4 cm, by the time it has gone 8 more cm: there it is 10 - 2.4 = 7.6
      // short; at 12.4 cm of travel past here it comes to the window. Less the margin kept for the
      // leg's lag.
      check_equal("following: the room its walk gives, less TouchMarginCm", room,
                  12.5 - rammp::curb::kTouchMarginCm, 1e-9);
    }
  }
  // Its window a step and less on, and no walk yet: the room 1:1 is there all
  // the same, not less by the margin kept for a walk.
  for (const double room : {0.0, 0.1, 0.39, 0.5, 0.9, 3.3}) {
    check_equal(
        text("standing %.2f cm short of its window: that is its room", room),
        rammp::curb::walked_room_cm(window - room, window, 1.0, room, [](double) { return 0.0; }),
        room, 1e-9);
  }
  // Walking forward it is there sooner than 1:1, and the 1:1 room is not its.
  const double forward =
      rammp::curb::walked_room_cm(-12.75, window, 1.0, 1.99, [](double a) { return 0.39 * a; });
  check(text("walking forward into its window within its 1:1 room: %.2f cm, not 1.99", forward),
        forward <= 1.99);
  const double within =
      rammp::curb::walked_room_cm(-12.09, window, 1.0, 1.99, [](double a) { return 0.39 * a; });
  check(text("its window 1.50 cm on: a room of %.2f cm", within), within <= 1.5 + 1e-9);
  // Forward into its window and back out of it by the end of its 1:1 room:
  // it goes no further than where it comes to it.
  const double there = rammp::curb::walked_room_cm(-15.0, window, 1.0, 4.9, [](double a) {
    return a < 3.0 ? 3.0 * min(a, 1.0) : 3.0 * max(0.0, 4.0 - a);
  });
  check(text("forward into its window and back: a room of %.2f cm", there), there <= 2.0 + 1e-9);
}

TEST_CASE("Curb.Executor.HeldShort") {
  // A robot at rest a little short of where a wheel lifts, held by that wheel's braking cap: the
  // lift begins there. (As it was found: at 144.22 cm for a lift at 144.63, until the hold timed
  // out.)
  using rammp::curb::is_held_short_of_lift;
  check("0.41 cm short, held by that wheel's cap",
        is_held_short_of_lift(144.22, 144.63, true, 0.0));
  check("0.99 cm short", is_held_short_of_lift(143.64, 144.63, true, 0.0));
  check_not("1.5 cm short: it comes nearer, or its deadline says so",
            is_held_short_of_lift(143.13, 144.63, true, 0.0));
  check_not("held for another wheel", is_held_short_of_lift(144.22, 144.63, false, 0.0));
  check_not("its cap lets it go on: held by something else",
            is_held_short_of_lift(144.22, 144.63, true, 9.0));
  check_not("there already: the plan's position itself",
            is_held_short_of_lift(144.63, 144.63, true, 0.0));
}

TEST_CASE("Curb.Executor.StalledWalkStopsShort") {
  // A centre wheel the plan walks aft while it is planted, its fore/aft stalled as the walk begins:
  // the robot never carries it, planted, into its window (its braking cap takes no walk the leg is
  // not making; the other wheels' lifts wait for it to be back on its planned fore/aft), and holds.
  // On every test terrain whose plan so walks a centre wheel.
  int runs = 0;
  for (const char *id : {"Square", "Oblique30", "ObliqueNeg30", "RoadFalls", "SidewalkRises"}) {
    for (const bool up : {true, false}) {
      const rammp::curb::PlannerInput in = plan_on(plan_scenario(id, up));
      const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
      if (!s.is_valid()) {
        continue;
      }
      for (const int leg : {kPlanCl, kPlanCr}) {
        // How far the plan walks the wheel aft while it is planted, from the
        // most forward it is before its lift.
        const int side = leg == kPlanCl ? 0 : 1;
        const rammp::curb::WheelPlan &w = s.wheels[leg];
        double fore = -std::numeric_limits<double>::max(), at_lift = 0.0;
        for (const rammp::curb::ScheduleSample &sm : s.samples) {
          if (sm.s <= w.s_lift_start) {
            fore = max(fore, sm.x[side]);
            at_lift = sm.x[side];
          }
        }
        if (fore - at_lift < 2.0) {
          continue;
        }
        ++runs;
        rammp::curb::ExecDryRunOptions options;
        options.stall_x_leg = leg;
        options.stall_x_after_cm = 0.5;
        options.max_seconds = 25.0;
        const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, options);
        const double most =
            has(r.max_near_carry_past_edge_cm, leg) ? r.max_near_carry_past_edge_cm[leg] : 0.0;
        const std::string what = text("%s %s, %s stalled after a %.1f cm walk aft: carried to %.2f "
                                      "cm past the edge, its window from %.2f; ended %s",
                                      id, up ? "up" : "down", plan_leg_name[leg], fore - at_lift,
                                      most, w.d_up, rammp::curb::exec_phase_name(r.end_phase));
        for (const std::string &n : r.notes) {
          note(text("%s: %s", what, n));
        }
        check(what + ": short of the window", most <= w.d_up + 0.05 && r.keep_off_violations == 0);
        check_not(what + ": not done", r.done);
      }
    }
  }
  check(text("crossings whose plan walks a planted centre wheel aft (%d)", runs), runs > 0);
}

TEST_CASE("Curb.Executor.RollingEntry") {
  // Begun on the move, faster than the drive speed: it carries on from there,
  // never stopping, never under the floor.
  for (const double entry : {20.0, 45.0}) {
    rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
    in.entry_speed_cm_s = entry;
    const std::string what = text("Square up, rolling in at %.0f cm/s", entry);
    const rammp::curb::CurbSchedule s = plan_and_log(in, what);
    if (check(text("%s: planned", what), s.is_valid())) {
      exec_run_of(what, in, s);
    }
  }
}

TEST_CASE("Curb.Executor.HeldCorners") {
  // A drive stance with the front corners up. Near the edge, whose lifts would come soon after the
  // level-in, they stay up and are carried across (Held, then clear, then down past the window);
  // far from it, they are set down first in the level-in, before any other leg moves.
  {
    const rammp::curb::PlannerInput in = fronts_up(plan_on(plan_scenario("Square", true)), 6.0);
    const rammp::curb::CurbSchedule s = plan_and_log(in, "Square up, front corners up");
    if (check("planned", s.is_valid()) &&
        check("the front corners held from the start",
              s.wheels[kPlanFl].held_from_start && s.wheels[kPlanFr].held_from_start)) {
      const rammp::curb::ExecDryRunResult r = exec_run_of("Square up, front corners up", in, s);
      bool carried = false, set_down = false;
      for (const std::string &l : r.log) {
        carried = carried || (mentions(l, "front_left") && mentions(l, "held -> clear"));
        set_down = set_down || mentions(l, "set down for the level-in");
      }
      check("carried up from the drive stance, clear", carried);
      check_not("not set down", set_down);
    }
  }
  {
    // A road falling 6 deg towards the curb, its edge 60 cm further on: the level-in begins as the
    // crossing does, long before the front corners' lifts.
    Terrain t = plan_scenario("RoadFalls", true);
    const Vec2d shift = t.edge_normal * 60.0;
    const Vec2d edge(t.edge_point.x() + shift.x(), t.edge_point.y() + shift.y());
    t.edge_point = Vec3d(edge.x(), edge.y(), t.near_side.height_at(edge));
    t.far_side.origin = Vec3d(edge.x(), edge.y(), t.near_side.height_at(edge) + t.step_height_cm);
    const rammp::curb::PlannerInput in = fronts_up(plan_on(t), 6.0);
    const rammp::curb::CurbSchedule s = plan_and_log(in, "RoadFalls up, front corners up");
    if (check("planned on the falling road", s.is_valid()) &&
        check_not("the front corners not held", s.wheels[kPlanFl].held_from_start)) {
      const rammp::curb::ExecDryRunResult r = exec_run_of("RoadFalls up, front corners up", in, s);
      int set_down = kNone, down = kNone, on_terrain = kNone;
      for (int k = 0; k < count(r.log); ++k) {
        const std::string &l = r.log[k];
        set_down = set_down == kNone && mentions(l, "set down for the level-in") ? k : set_down;
        down = down == kNone && mentions(l, "loading -> planted") ? k : down;
        on_terrain = on_terrain == kNone && mentions(l, "legs on the terrain") ? k : on_terrain;
      }
      check(text("set down first (lines %d, %d), then the other legs on the terrain (%d)", set_down,
                 down, on_terrain),
            set_down != kNone && down > set_down && on_terrain > down);
    }
  }
}

TEST_CASE("Curb.Executor.MustBeDown") {
  // Front legs that land late (a plant three times as slow as planned): the
  // centre wheels, which may not lift before the fronts have taken load, wait
  // -- their deadline slowing the robot -- and never lift with a front still
  // up (exec_run_of counts any such lift); nothing violated, and the crossing
  // done.
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
  if (!check("the centre wheels wait for the fronts",
             ((s.wheels[kPlanCl].must_be_down_mask | s.wheels[kPlanCr].must_be_down_mask) &
              ((1u << kPlanFl) | (1u << kPlanFr))) != 0)) {
    return;
  }
  rammp::curb::ExecDryRunOptions options;
  options.slow_plant_legs = (1u << kPlanFl) | (1u << kPlanFr);
  options.slow_plant_scale = 3.0;
  const rammp::curb::ExecDryRunResult r =
      exec_run_of("Square up, fronts landing slowly", in, s, options, /*expect_fluid=*/false);
  check(text("done (%.1f s)", r.seconds), r.done);
  bool waited = false;
  for (const std::string &l : r.log) {
    waited = waited || mentions(l, "waits for 'front_");
  }
  const std::uint32_t centres = (1u << kPlanCl) | (1u << kPlanCr);
  check(text("a centre wheel's lift waited for a front, or its deadline slowed the robot for it "
             "(deadline legs %x)",
             r.counts.deadline_legs),
        waited || (r.counts.deadline_legs & centres) != 0);
}

TEST_CASE("Curb.Executor.LateLandingHoldsCentres") {
  // Front legs landing late enough that the centre wheels hold their fore/aft for them (the walk
  // the plan makes from there is for the robot standing on the fronts): a centre wheel's deadline
  // must not count the aft walk it is not making as room, or the robot runs on towards its window
  // and only the hard braking cap stops it there (a hold): the deadline slows it instead. (Counting
  // that walk, the 5x slower landings had the braking cap bind on 5 and 18 ticks and held the
  // oblique crossing.)
  const ScopedRiseEarlyOff rise_under_the_lifts;
  for (const char *id : {"Square", "Oblique30"}) {
    for (const double scale : {3.0, 5.0}) {
      const std::string what = text("%s up, fronts landing %.0fx slower", id, scale);
      const rammp::curb::PlannerInput in = plan_on(plan_scenario(id, true));
      const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
      if (!check(text("%s: planned", what), s.is_valid())) {
        continue;
      }
      rammp::curb::ExecDryRunOptions options;
      options.slow_plant_legs = (1u << kPlanFl) | (1u << kPlanFr);
      options.slow_plant_scale = scale;
      const rammp::curb::ExecDryRunResult r =
          exec_run_of(what, in, s, options, /*expect_fluid=*/false);
      bool held = false;
      for (const std::string &l : r.log) {
        held = held || mentions(l, "the centre wheels hold their fore/aft");
      }
      note(text("%s: centres held %d, done %d, holds %d, braking cap on %d ticks, deadline legs %x",
                what, held ? 1 : 0, r.done ? 1 : 0, r.counts.holds, r.counts.braking_ticks,
                r.counts.deadline_legs));
      check(text("%s: done (%.1f s)", what, r.seconds), r.done);
      check(text("%s: the centre wheels held their fore/aft for the late landing", what), held);
      check_equal(text("%s: holds", what), r.counts.holds, 0);
      check(text("%s: slowed by the deadline, the hard braking cap bound on %d ticks (2 at most)",
                 what, r.counts.braking_ticks),
            r.counts.braking_ticks <= 2);
    }
  }
}

TEST_CASE("Curb.Executor.BlockedLiftHoldsChassis") {
  // A lift that waits on a late landing: its wheel still carries where the plan has it up, and the
  // plan's chassis height there is for it up. The chassis is held no higher than that leg reaches
  // on the ground, so the base does not tip over its corner while the robot waits. Climbs: the plan
  // raises the chassis there for the rear corners' lifts. (Without the hold the base tilted 1.28
  // deg on the square climb and 0.88 on the oblique ones, against 1.07 and 0.59 with it.)
  struct Case {
    const char *id;
    double max_tilt_deg;
  };
  const ScopedRiseEarlyOff rise_under_the_lifts;
  for (const Case &c : {Case{"Square", 1.15}, Case{"Oblique30", 0.7}, Case{"ObliqueNeg30", 0.7}}) {
    const std::string what = text("%s up, centres landing 5x slower", c.id);
    const rammp::curb::PlannerInput in = plan_on(plan_scenario(c.id, true));
    const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
    if (!check(text("%s: planned", what), s.is_valid())) {
      continue;
    }
    rammp::curb::ExecDryRunOptions options;
    options.slow_plant_legs = (1u << kPlanCl) | (1u << kPlanCr);
    options.slow_plant_scale = 5.0;
    const rammp::curb::ExecDryRunResult r =
        exec_run_of(what, in, s, options, /*expect_fluid=*/false);
    bool ceiling = false;
    for (const std::string &l : r.log) {
      ceiling = ceiling || mentions(l, "under the plan's height: '");
    }
    note(text("%s: chassis held %d, done %d, holds %d, tilt %.2f deg, lifts blocked %d", what,
              ceiling ? 1 : 0, r.done ? 1 : 0, r.counts.holds, r.max_tilt_deg,
              r.counts.lifts_blocked));
    check(text("%s: done (%.1f s)", what, r.seconds), r.done);
    check(text("%s: the chassis held under the plan's height for the waiting lift", what), ceiling);
    check(text("%s: the base within %.2f deg (%.2f)", what, c.max_tilt_deg, r.max_tilt_deg),
          r.max_tilt_deg <= c.max_tilt_deg);
  }
}

TEST_CASE("Curb.Executor.BehindOrigin") {
  // Planned at rest, begun a little behind where it was planned (the robot rolled back in the
  // meantime): it drives up to the plan and crosses -- never resting at the plan's first sample,
  // never held -- on flat ground and on a road falling towards the curb, whose level-in begins at
  // once.
  struct Case {
    const char *id;
    double behind;
  };
  for (const Case &c : {Case{"Square", 3.0}, Case{"Square", 10.0}, Case{"RoadFalls", 8.0}}) {
    const std::string what = text("%s up, begun %.0f cm behind its plan", c.id, c.behind);
    const rammp::curb::PlannerInput in = plan_on(plan_scenario(c.id, true));
    const rammp::curb::CurbSchedule s = plan_and_log(in, what);
    if (!check(text("%s: planned", what), s.is_valid())) {
      continue;
    }
    check(text("%s: planned from rest", what), s.samples[0].v <= 1e-6);
    rammp::curb::ExecDryRunOptions options;
    options.start_travel_cm = -c.behind;
    const rammp::curb::ExecDryRunResult r = exec_run_of(what, in, s, options);
    bool held = false;
    for (const std::string &l : r.log) {
      held = held || mentions(l, "hold:");
    }
    check_not(text("%s: no hold logged", what), held);
  }
}

TEST_CASE("Curb.Executor.LevelInTurnRate") {
  // From a drive stance pitched 4 deg and rolled 2 deg: the level-in turns the base no faster than
  // tilt_rate_deg_per_sec, all the way (the attitude loop and the level check wait for the ramp to
  // end), and the crossing is made.
  const rammp::curb::PlannerInput in =
      tilted_stance(plan_on(plan_scenario("Square", true)), 4.0, 2.0);
  const rammp::curb::CurbSchedule s = plan_and_log(in, "Square up, from a tilted stance");
  if (!check("planned", s.is_valid())) {
    return;
  }
  const double need = rammp::curb::s_curve_seconds(1.0, in.tuning.tilt_rate_deg_per_sec / 4.0,
                                                   in.tuning.tilt_accel_deg_per_sec2 / 4.0);
  check(text("the plan gives the level-in the S-curve's time (%.2f s, the S-curve %.2f s)",
             s.level_in_seconds, need),
        s.level_in_seconds >= need);
  const rammp::curb::ExecDryRunResult r = exec_run_of("Square up, from a tilted stance", in, s);
  check(text("the base turned at most %.2f deg/s levelling in (TiltRateDegPerSec %.1f)",
             r.max_level_in_turn_deg_s, in.tuning.tilt_rate_deg_per_sec),
        r.max_level_in_turn_deg_s > 0.5 &&
            r.max_level_in_turn_deg_s <= in.tuning.tilt_rate_deg_per_sec * 1.05);
  int from = kNone, on_terrain = kNone, level = kNone;
  for (int k = 0; k < count(r.log); ++k) {
    from = from == kNone && mentions(r.log[k], "the legs to the terrain over") ? k : from;
    on_terrain = on_terrain == kNone && mentions(r.log[k], "legs on the terrain") ? k : on_terrain;
    level = level == kNone && mentions(r.log[k], "level: pitch") ? k : level;
  }
  check(text("the ramp, then the legs on the terrain, then level (lines %d, %d, %d)", from,
             on_terrain, level),
        from != kNone && on_terrain > from && level >= on_terrain);
}

TEST_CASE("Curb.Executor.CornerSetDownInStance") {
  // A drive stance rolled 4 deg and pitched 2 with its front corners up, far
  // enough from the edge that the level-in sets them down first. Each is set
  // down, and takes its load, where the stance has its wheel's ground -- not
  // at the plan's level pose, which would have it reach for a chassis that is
  // not there yet and jack the base round over the legs that hold the stance
  // -- so the base turns no faster than tilt_rate_deg_per_sec all through the
  // level-in, its first stage included.
  Terrain t = plan_scenario("RoadFalls", true);
  const Vec2d shift = t.edge_normal * 150.0;
  const Vec2d edge(t.edge_point.x() + shift.x(), t.edge_point.y() + shift.y());
  t.edge_point = Vec3d(edge.x(), edge.y(), t.near_side.height_at(edge));
  t.far_side.origin = Vec3d(edge.x(), edge.y(), t.near_side.height_at(edge) + t.step_height_cm);
  const rammp::curb::PlannerInput in = fronts_up(tilted_stance(plan_on(t), 2.0, 4.0), 6.0);
  const rammp::curb::CurbSchedule s =
      plan_and_log(in, "RoadFalls up, a rolled stance, front corners up");
  if (!check("planned", s.is_valid()) ||
      !check_not("the front corners set down in the level-in", s.wheels[kPlanFl].held_from_start)) {
    return;
  }
  const rammp::curb::ExecDryRunResult r =
      exec_run_of("RoadFalls up, a rolled stance, front corners up", in, s,
                  rammp::curb::ExecDryRunOptions(), /*expect_fluid=*/false);
  check(text("done (%.1f s)", r.seconds), r.done);
  check(text("the base turned at most %.2f deg/s levelling in, the corners' set-down included "
             "(TiltRateDegPerSec %.1f)",
             r.max_level_in_turn_deg_s, in.tuning.tilt_rate_deg_per_sec),
        r.max_level_in_turn_deg_s <= in.tuning.tilt_rate_deg_per_sec * 1.05);
}

TEST_CASE("Curb.Executor.LegStallDown") {
  // Descending, a front corner whose lift never leaves the ground: it is loaded, so the hard
  // braking cap brings the robot to rest before the wheel rolls off the lip -- short of the drop
  // edge, within its window's edge_margin -- and the executor holds, naming the wheel.
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", false));
  const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
  if (!check("planned", s.is_valid())) {
    return;
  }
  rammp::curb::ExecDryRunOptions options;
  options.stall_leg = kPlanFl;
  options.stall_at_cm = 0.0;
  options.max_seconds = 20.0;
  options.trace_every = 6;
  const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, options);
  const rammp::curb::WheelPlan &w = s.wheels[kPlanFl];
  const double most =
      has(r.max_near_carry_past_edge_cm, kPlanFl) ? r.max_near_carry_past_edge_cm[kPlanFl] : 1e9;
  // (The executor holds, and the controller's hold timeout faults it -- or, where its leg is sent
  // further up than kLegErrorFaultCm off its servo lag model, as with the chassis lowered early
  // from the stance (Curb.RiseFromStance), the executor faults it there itself.)
  check_not("not done", r.done);
  const std::string end = rammp::curb::exec_phase_name(r.end_phase);
  bool on_the_leg = false;
  for (const std::string &line : r.log) {
    on_the_leg = on_the_leg || (mentions(line, "fault: 'front_left' (lifting)") &&
                                mentions(line, "servo lag model"));
  }
  check(text("held, or halted on the stalled leg (%s)", end),
        end == "Hold" || (end == "Halted" && on_the_leg));
  check(text("a hold counted (%d)", r.counts.holds), r.counts.holds >= 1);
  check(text("the braking cap bound (%d ticks)", r.counts.braking_ticks),
        r.counts.braking_ticks > 0);
  check(text("loaded, it never reached the drop edge: at most %.2f cm past the edge (the edge at "
             "%.2f, its window from %.2f)",
             most, -w.lambda, w.d_up),
        most < -w.lambda && most > w.d_up - 30.0);
  check(text("at rest (%.2f cm/s)", r.final_speed_cm_s), r.final_speed_cm_s < 0.5);
  check_equal("lifted wheels into the terrain", r.into_terrain, 0);
  check_equal("ticks with a forbidden set off the ground", r.counts.forbidden_ticks, 0);
  bool named = false;
  for (const std::string &l : r.log) {
    named = named || (mentions(l, "hold") && mentions(l, "front_left"));
  }
  check("the hold names the wheel", named);
  note(text("%.1f s, ended %s, %d holds, braking cap on %d ticks, a loaded wheel in its window on "
            "%d ticks (executor) / %d (dry run), front_left at most %.2f cm past the edge loaded",
            r.seconds, rammp::curb::exec_phase_name(r.end_phase), r.counts.holds,
            r.counts.braking_ticks, r.counts.window_ticks, r.keep_off_violations, most));
  if (failing()) {
    for (const std::string &l : r.log) {
      note(text("log: %s", l));
    }
    for (const std::string &l : r.trace) {
      note(text("trace: %s", l));
    }
  }
}

TEST_CASE("Curb.Executor.PlannedStopNoHold") {
  // A plan with a planned stop (centre wheels that walk only 2 cm/s): the robot brakes onto it,
  // rests while they re-pose and goes on -- the stop counted as a planned stop, never as a hold,
  // braking into it included.
  rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", false));
  in.tuning.center_shift_speed = 2.0f;
  in.tuning.max_planned_tilt_deg = 0.0f;
  const rammp::curb::CurbSchedule s = plan_and_log(in, "Square down, slow centre wheels");
  if (!check_equal("a planned stop", std::string(rammp::curb::plan_class_name(s.plan_class)),
                   std::string("planned stop"))) {
    return;
  }
  const rammp::curb::ExecDryRunResult r =
      exec_run_of("Square down, a planned stop", in, s, rammp::curb::ExecDryRunOptions(),
                  /* expect_fluid= */ false);
  check(text("done (%.1f s)", r.seconds), r.done);
  check(text("its planned stops made (%d of %d)", r.counts.planned_stops, s.planned_stops),
        r.counts.planned_stops >= s.planned_stops);
  check_equal("holds", r.counts.holds, 0);
  if (failing()) {
    for (const std::string &l : s.lines) {
      note(text("plan: %s", l));
    }
    for (const std::string &l : r.log) {
      note(text("log: %s", l));
    }
    for (const std::string &l : r.trace) {
      note(text("trace: %s", l));
    }
  }
}

namespace {
/**
 * A disturbed run (the runtime checks): the executor round the kinematic robot as Options disturb
 * it, checked for what must hold whatever it does -- no wheel on the ground in its window, no
 * lifted one into the terrain (as it is), no forbidden set, no lift before the wheels it waits on
 * -- with what it did as info, and its log on a failure.
 */
rammp::curb::ExecDryRunResult exec_disturbed(const std::string &what,
                                             const rammp::curb::PlannerInput &in,
                                             const rammp::curb::CurbSchedule &s,
                                             const rammp::curb::ExecDryRunOptions &options) {
  const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, options);
  check_equal(text("%s: wheels on the ground inside their windows", what), r.keep_off_violations,
              0);
  check_equal(text("%s: lifted wheels into the terrain", what), r.into_terrain, 0);
  check_equal(text("%s: ticks with a forbidden set off the ground", what), r.counts.forbidden_ticks,
              0);
  check_equal(text("%s: lifts before the wheels they wait on had landed", what), r.early_lifts, 0);
  note(text("%s: %.1f s, ended %s, done %d, faulted %d (%s) at %.2f s, halted %d, at rest %d, "
            "braking at most %.0f cm/s^2, inclined at most %.2f deg (%.2f once halted), %d "
            "re-plans, clearance %s cm",
            what, r.seconds, rammp::curb::exec_phase_name(r.end_phase), r.done ? 1 : 0,
            r.faulted ? 1 : 0, r.fault_why, r.fault_at, r.halted ? 1 : 0, r.stopped ? 1 : 0,
            r.halt_braking_cm_s2, r.max_inclination_deg, r.halted_inclination_deg, r.replans,
            r.min_swing_clearance_cm < 1e6 ? text("%.2f", r.min_swing_clearance_cm) : "-"));
  if (failing()) {
    for (const std::string &l : r.log) {
      note(text("%s log: %s", what, l));
    }
  }
  return r;
}

/**
 * A fault ended the run cleanly: named (Contains), the robot halted and brought to rest, braked no
 * harder than twice Deceleration, upright (within max_incl of level once halted).
 */
void expect_clean_fault(const std::string &what, const rammp::curb::ExecDryRunResult &r,
                        const std::string &contains, const Tuning &t, double max_incl = 5.0) {
  check(text("%s: faulted, '%s' (%s)", what, contains, r.fault_why),
        r.faulted && mentions(r.fault_why, contains));
  check(text("%s: halted and at rest (%.2f cm/s)", what, r.final_speed_cm_s),
        r.halted && r.stopped && r.final_speed_cm_s < 0.5);
  check(text("%s: braked at most twice Deceleration (%.0f cm/s^2)", what, r.halt_braking_cm_s2),
        r.halt_braking_cm_s2 <= 2.0 * t.deceleration + 1.0);
  check(text("%s: upright once halted (%.2f deg)", what, r.halted_inclination_deg),
        r.halted_inclination_deg < max_incl);
}
} // namespace

TEST_CASE("Curb.Executor.TerrainOff2cm") {
  // The far surface off by what a plane's bias takes up (kMaxPlaneBiasCm): the traces ahead find
  // it, its bias takes it up (lifted wheels carried that much higher over a higher one), and the
  // crossing is made, up and down -- no fault. Off by 2 cm (terrain_mismatch_cm), seen only once
  // the front wheels have begun to cross -- too late to re-plan -- more than a bias takes up: a
  // clean fault, naming it. Planned as the floor alone picks (Curb.PlantedWalkFloorShare 1,
  // Curb.WalkEarly 0, Curb.ChoreographyRearDuringLift 0): a walk that keeps the centre wheels up
  // longer, or begun earlier, can have the traces see the far surface in time to re-plan, which is
  // not what this tests.
  AnySetting *share = AnySetting::find("Curb.PlantedWalkFloorShare");
  AnySetting *early = AnySetting::find("Curb.WalkEarly");
  AnySetting *rear_lift = AnySetting::find("Curb.ChoreographyRearDuringLift");
  const float share_was = share ? static_cast<float>(share->number()) : 1.0f;
  const int early_was = early ? static_cast<int>(early->number()) : 1;
  const int rear_lift_was = rear_lift ? static_cast<int>(rear_lift->number()) : 1;
  if (share) {
    share->set_number(1.0f);
  }
  if (early) {
    early->set_number(0);
  }
  if (rear_lift) {
    rear_lift->set_number(0);
  }
  const OnExit at_end5([&] {
    if (share) {
      share->set_number(share_was);
    }
    if (early) {
      early->set_number(early_was);
    }
    if (rear_lift) {
      rear_lift->set_number(rear_lift_was);
    }
  });
  for (const bool up : {true, false}) {
    const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", up));
    const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
    if (!check("planned", s.is_valid())) {
      continue;
    }
    for (const double off : {1.4, -1.4, 2.0, -2.0}) {
      const std::string what = text("Square %s, the far surface %+.1f cm", up ? "up" : "down", off);
      rammp::curb::ExecDryRunOptions options;
      options.true_offset_cm = Vec2d(0.0, off);
      const rammp::curb::ExecDryRunResult r = exec_disturbed(what, in, s, options);
      if (abs(off) <= rammp::curb::kMaxPlaneBiasCm) {
        check(text("%s: done, no fault (%s)", what, r.fault_why), r.done && !r.faulted);
      } else {
        check_not(text("%s: not done", what), r.done);
        expect_clean_fault(what, r, "a plane's bias takes up", in.tuning);
      }
    }
  }
}

TEST_CASE("Curb.Executor.FarSlopeOff") {
  // The far surface's slope found 1 % out, any way: 1.5 cm off its plane by the time the front
  // wheels are 1.5 m on. They have crossed, and roll over it: no fault, with the rest to come or
  // with every wheel across and the robot settling. A step on it, short of there, is one still.
  for (const bool up : {true, false}) {
    const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", up));
    const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
    if (!check("planned", s.is_valid())) {
      continue;
    }
    for (const Vec2d &slope :
         {Vec2d(0.01, 0.0), Vec2d(-0.01, 0.0), Vec2d(0.01, -0.01), Vec2d(-0.01, -0.01)}) {
      rammp::curb::ExecDryRunOptions options;
      options.dt = 1.0 / 60.0;
      options.load_n_per_cm = 600.0;
      options.true_far_gradient = slope;
      const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, options);
      check(text("Square %s, the far slope off by %+.0f / %+.0f mm a metre: done, no fault (%s)",
                 up ? "up" : "down", 1000.0 * slope.x(), 1000.0 * slope.y(), r.fault_why),
            r.done && !r.faulted);
    }
    for (const double step : {4.0, -4.0}) {
      rammp::curb::ExecDryRunOptions options;
      options.dt = 1.0 / 60.0;
      options.mismeasure = [&](rammp::curb::ExecMeasure &m, const Executor &, double) {
        for (rammp::curb::TerrainProbe &p : m.probes) {
          p.z += in.terrain.distance_past_edge(p.xy) > 100.0 ? step : 0.0;
        }
      };
      const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, options);
      check(text("Square %s, a step of %+.0f cm a metre on: a fault (%s)", up ? "up" : "down", step,
                 r.fault_why),
            r.faulted && r.fault_why.find("terrain not as detected") != std::string::npos);
    }
  }
}

TEST_CASE("Curb.Executor.OneBadTrace") {
  // One trace 12 cm off on one tick is no reason to stop astride a curb, however slow the ticks.
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
  if (!check("planned", s.is_valid())) {
    return;
  }
  for (const double fps : {60.0, 20.0, 16.0}) {
    for (const int ticks : {1, 4}) {
      rammp::curb::ExecDryRunOptions options;
      options.dt = 1.0 / fps;
      int bad = 0;
      options.mismeasure = [&](rammp::curb::ExecMeasure &m, const Executor &e, double) {
        if (!e.has_crossing_begun() || bad == ticks) {
          return;
        }
        for (rammp::curb::TerrainProbe &p : m.probes) {
          if (p.leg == kPlanFl && p.ahead_cm > 25.0 && in.terrain.distance_past_edge(p.xy) > 10.0) {
            p.z += 12.0;
            ++bad;
          }
        }
      };
      const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, options);
      check_equal(text("at %.0f a second, %d in a row: faulted (%s)", fps, ticks, r.fault_why),
                  r.faulted, ticks > 1);
    }
  }
}

TEST_CASE("Curb.Executor.EachWheelOnItsOwnGround") {
  // The far surface not quite where it was detected, by millimetres: all of it, a strip along its
  // edge, more to one side than to the other, or as noise in what is traced. A wheel set down by
  // the surface's one bias over ground a little lower than that has it is counted down in the air,
  // and the robot drops onto it when the next one lifts, on fewer wheels for that while than it
  // stands on. Each is set down where the trace under it has the ground.
  for (const char *curb : {"Square", "SidewalkRises", "Oblique30", "SidewalkTwisted"}) {
    for (const bool up : {true, false}) {
      const rammp::curb::PlannerInput in = plan_on(plan_scenario(curb, up));
      const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
      if (!check("planned", s.is_valid())) {
        continue;
      }
      auto crosses = [&](const std::string &ground, const rammp::curb::ExecDryRunOptions &options) {
        const std::string what = text("%s %s, %s", std::string(curb), up ? "up" : "down", ground);
        const rammp::curb::ExecDryRunResult r = exec_disturbed(what, in, s, options);
        check(text("%s: done, no fault (%s)", what, r.fault_why), r.done && !r.faulted);
        check(text("%s: on its wheels all the way (%.2f cm inside them)", what,
                   r.min_margin_level_cm),
              r.min_margin_level_cm >= 0.5 * in.tuning.min_stability_margin);
      };
      for (const double off : {-0.3, -0.35, -0.4, -0.45, -0.475, -0.5, 0.45}) {
        rammp::curb::ExecDryRunOptions options;
        options.true_offset_cm = Vec2d(0.0, off);
        crosses(text("the far surface %+.3f cm", off), options);
      }
      for (const double height : {0.45, 0.7, 1.0}) {
        // (The first traces see little but the strip, and have the whole surface that high.)
        rammp::curb::ExecDryRunOptions options;
        options.ridge_height_cm = height;
        options.ridge_past_edge_cm = 4.0;
        options.ridge_width_cm = 8.0;
        crosses(text("a strip %.2f cm high at the edge", height), options);
      }
      for (const double side : {-1.0, 1.0}) {
        rammp::curb::ExecDryRunOptions options;
        options.true_far_gradient = Vec2d(0.0, 0.01 * side);
        crosses(text("the far surface %.1f mm a decimetre up to one side", side), options);
      }
      {
        rammp::curb::ExecDryRunOptions options;
        std::mt19937 random(7);
        options.mismeasure = [&random](rammp::curb::ExecMeasure &m, const Executor &, double) {
          for (rammp::curb::TerrainProbe &p : m.probes) {
            // (The sum of three even ones, 4 mm rms: the same on every platform, as a normal
            // distribution is not.)
            double sum = 0.0;
            for (int i = 0; i < 3; ++i) {
              sum += 2.0 * (static_cast<double>(random()) / 4294967295.0) - 1.0;
            }
            p.z += 0.4 * sum;
          }
        };
        crosses("4 mm of noise in every trace", options);
      }
      // Every trace off alike, as the surface was when it was detected: the ground is where the
      // wheels stand that carry the robot. Those landing after them are pressed in no further than
      // on ground seen where it is -- or they carry the robot alone.
      double pressed = 0.0;
      for (const double off : {0.0, 0.5, 1.0}) {
        rammp::curb::ExecDryRunOptions options;
        options.true_offset_cm = Vec2d(0.0, off);
        options.load_n_per_cm = 800.0;
        double most = 0.0;
        options.mismeasure = [&](rammp::curb::ExecMeasure &m, const Executor &e, double) {
          for (rammp::curb::TerrainProbe &p : m.probes) {
            p.z -= in.terrain.distance_past_edge(p.xy) >= 0.0 ? off : 0.0;
          }
          for (int i = 0; i < count(m.legs); ++i) {
            const rammp::curb::ExecWheel &w = e.get_wheels()[i];
            if (w.plane == 1 && w.state == rammp::curb::WheelState::PLANTED) {
              most = max(most, m.legs[i].xz.y() - w.cmd_z);
            }
          }
        };
        crosses(text("every trace of the far surface %.1f cm low", off), options);
        pressed = off == 0.0 ? most : pressed;
        check(text("%s %s, every trace %.1f cm low: pressed in as on ground seen where it is "
                   "(%.2f cm, %.2f there)",
                   std::string(curb), up ? "up" : "down", off, most, pressed),
              most <= pressed + 0.25);
      }
    }
  }
}

TEST_CASE("Curb.Executor.HoldsStillAtRest") {
  // Stopped with a wheel on the edge of a joint in the paving, or of a strip on it: a tyre bridges
  // the joint its trace falls into, and stands on the strip once it is on that. The leg neither
  // pushes down after the trace, the robot out of level with it, nor goes up and down as its own
  // height moves the trace over the edge and back. Nor does it as its load comes and goes by which
  // all traces are found to be low, near what counts as a wheel that carries.
  enum class On { JOINT, STRIP, LOW };
  struct Rest {
    const char *curb;
    bool up;
    double at_cm;
    /** A joint 2 cm wide from there on, a strip 8 cm wide about there, or every trace low. */
    On on;
    double past_edge_cm;
  };
  for (const Rest &rest : {Rest{"Oblique30", false, 123.0, On::JOINT, 30.1},
                           Rest{"Oblique30", false, 103.0, On::JOINT, 13.8},
                           Rest{"SidewalkTwisted", true, 123.0, On::JOINT, 7.8},
                           Rest{"SidewalkRises", true, 87.0, On::STRIP, 18.9},
                           Rest{"Oblique30", true, 136.0, On::LOW, 0.0}}) {
    constexpr double kDeepCm = 1.4;
    const rammp::curb::PlannerInput in = plan_on(plan_scenario(rest.curb, rest.up));
    const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
    if (!check("planned", s.is_valid())) {
      continue;
    }
    rammp::curb::ExecDryRunOptions options;
    options.pause_at_travel_cm = rest.at_cm;
    options.pause_seconds = 4.0;
    if (rest.on == On::STRIP) {
      options.ridge_past_edge_cm = rest.past_edge_cm;
      options.ridge_width_cm = 8.0;
      options.ridge_height_cm = kDeepCm;
    }
    options.load_n_per_cm = rest.on == On::LOW ? 400.0 : 0.0;
    double still = 0.0;
    std::array<double, 6> was{};
    std::array<double, 6> moved{};
    options.mismeasure = [&](rammp::curb::ExecMeasure &m, const Executor &e, double) {
      for (rammp::curb::TerrainProbe &p : m.probes) {
        const double past = in.terrain.distance_past_edge(p.xy) - rest.past_edge_cm;
        p.z -= rest.on == On::LOW                                  ? 0.95
               : rest.on == On::JOINT && past >= 0.0 && past < 2.0 ? kDeepCm
                                                                   : 0.0;
      }
      const double before = still;
      still = m.speed_cm_s < 0.5 ? still + m.dt : 0.0;
      for (int i = 0; i < min(count(e.get_wheels()), count(was)); ++i) {
        const rammp::curb::ExecWheel &w = e.get_wheels()[i];
        if (before >= 1.0 && still >= 1.0 && w.plane == 1 &&
            w.state == rammp::curb::WheelState::PLANTED) {
          moved[i] += abs(w.cmd_z - was[i]);
        }
        was[i] = w.cmd_z;
      }
    };
    const std::string what =
        text("%s %s, at rest at %.0f cm, %s %.1f cm past the edge", std::string(rest.curb),
             rest.up ? "up" : "down", rest.at_cm,
             rest.on == On::LOW ? "every trace low from"
                                : (rest.on == On::STRIP ? "a strip" : "a joint"),
             rest.past_edge_cm);
    const rammp::curb::ExecDryRunResult r = exec_disturbed(what, in, s, options);
    check(text("%s: done, no fault (%s)", what, r.fault_why), r.done && !r.faulted);
    check(text("%s: level (%.2f deg)", what, r.max_tilt_deg), r.max_tilt_deg <= 1.7);
    const double most = *std::max_element(moved.begin(), moved.end());
    check(text("%s: its legs stay where they are (%.2f cm to and fro)", what, most), most <= 0.5);
  }
}

TEST_CASE("Curb.Executor.OneWheelOnAStrip") {
  // The first wheel across rolls onto a strip as the next one lands: its tyre is up on it before
  // that is traced under it, and it stands over what is traced. That is no reason to take every
  // trace for low, and the other for down where it is still in the air.
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Oblique30", false));
  const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
  if (!check("planned", s.is_valid())) {
    return;
  }
  for (const auto &[hz, at] :
       {std::pair{120.0, 41.57}, std::pair{60.0, 41.0}, std::pair{60.0, 41.5}}) {
    rammp::curb::ExecDryRunOptions options;
    options.dt = 1.0 / hz;
    options.load_n_per_cm = 800.0;
    options.ridge_height_cm = 0.8;
    options.ridge_past_edge_cm = at;
    options.ridge_width_cm = 6.0;
    const std::string what = text("a strip about %.2f cm past the edge, at %.0f Hz", at, hz);
    const rammp::curb::ExecDryRunResult r = exec_disturbed(what, in, s, options);
    check(text("%s: done, no fault (%s)", what, r.fault_why), r.done && !r.faulted);
    check(text("%s: on its wheels all the way (%.2f cm inside them)", what, r.min_margin_level_cm),
          r.min_margin_level_cm >= 0.5 * in.tuning.min_stability_margin);
  }
}

namespace {
/** A crossing steered out of, on its wheels, off the edge and into nothing all the way. */
void expect_steered_well(const std::string &what, const rammp::curb::ExecDryRunResult &r,
                         const Tuning &t) {
  check(text("%s: done, no fault (%s)", what, r.fault_why), r.done && !r.faulted);
  check(text("%s: %.2f cm inside its wheels at the least", what, r.min_margin_level_cm),
        r.min_margin_level_cm >= t.min_live_stability_margin_cm);
  check(text("%s: %.2f cm inside them sideways", what, r.min_turn_margin_cm),
        r.min_turn_margin_cm >= t.min_live_stability_margin_cm);
  check(text("%s: every wheel on the far side %.2f cm from the edge or more", what,
             r.min_far_edge_room_cm),
        r.min_far_edge_room_cm > 1.0);
  check(text("%s: the turn told changes by %.0f deg/s^2 at the most", what, r.max_yaw_accel_deg_s2),
        r.max_yaw_accel_deg_s2 <= t.steer_out_accel_deg_per_sec2 * 1.01);
  check(text("%s: it pushes the robot sideways by %.1f cm/s^2 at the most", what,
             r.max_turn_push_cm_s2),
        r.max_turn_push_cm_s2 <= rammp::curb::kSteerSideAccelCmS2 * 1.1);
}
} // namespace

TEST_CASE("Curb.Executor.SteersOut") {
  // The stick to one side: the robot keeps the heading it was planned at until every wheel is down
  // on the far side or clear on its way there, then turns that way, and is done about as soon as
  // straight on, still turning.
  for (const char *curb : {"Square", "Oblique30", "ObliqueNeg30", "SidewalkTwisted"}) {
    for (const bool up : {true, false}) {
      const rammp::curb::PlannerInput in = plan_on(plan_scenario(curb, up));
      const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
      if (!check("planned", s.is_valid())) {
        continue;
      }
      const std::string where = text("%s %s", std::string(curb), up ? "up" : "down");
      const rammp::curb::ExecDryRunResult straight =
          exec_disturbed(where + ", straight on", in, s, rammp::curb::ExecDryRunOptions());
      check(text("%s: it can steer %.2f s before it is done", where,
                 straight.seconds - straight.can_steer_at),
            straight.can_steer_at > 0.0 && straight.seconds - straight.can_steer_at > 1.0);
      check_equal(where + ": straight on, it turns nowhere", straight.turned_deg, 0.0);
      for (const double turn : {1.0, -1.0, 0.4}) {
        const std::string what = text("%s, the stick %+.1f", where, turn);
        rammp::curb::ExecDryRunOptions options;
        bool held = true, up_and_clear = true;
        double ahead = 0.0;
        options.stick_turn = [&](double, const Executor &e) {
          const bool turned = dot(e.get_heading(), s.heading) <= 1.0 - 1e-12;
          held = held && (e.can_steer() || !turned);
          for (const rammp::curb::ExecWheel &w : e.get_wheels()) {
            if (turned && w.plane != 1) {
              up_and_clear = up_and_clear && w.state == rammp::curb::WheelState::CLEAR;
              ahead = max(ahead, e.get_s() - w.s_land_planned);
            }
          }
          return turn;
        };
        const rammp::curb::ExecDryRunResult r = exec_disturbed(what, in, s, options);
        expect_steered_well(what, r, in.tuning);
        check(what + ": on its heading until it can steer", held);
        check(what + ": every wheel still up then is clear of the ground", up_and_clear);
        check(text("%s: the plan's poses wait for them (%.1f cm ahead)", what, ahead), ahead < 1.5);
        check(text("%s: turned %+.1f deg", what, r.turned_deg),
              r.turned_deg * turn > 0.0 && abs(r.turned_deg) > 20.0 * abs(turn));
        check(text("%s: still turning as it is done (%+.1f deg/s)", what, r.final_yaw_rate_deg_s),
              r.final_yaw_rate_deg_s * turn > 5.0 * abs(turn));
        check(text("%s: done %.2f s after it would be straight on", what,
                   r.seconds - straight.seconds),
              r.seconds < straight.seconds + rammp::curb::kSteerFinishSeconds + 0.5);
      }
    }
  }
}

TEST_CASE("Curb.Executor.SteersOutAndOn") {
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
  if (!check("planned", s.is_valid())) {
    return;
  }
  double open_from = -1.0;
  auto since_open = [&open_from](double time, const Executor &e) {
    open_from = open_from < 0.0 && e.can_steer() ? time : open_from;
    return open_from < 0.0 ? -1.0 : time - open_from;
  };
  {
    // The stick straight again: it turns no further, and holds the heading it then has.
    rammp::curb::ExecDryRunOptions options;
    options.stick_turn = [&](double time, const Executor &e) {
      const double t = since_open(time, e);
      return t >= 0.0 && t < 0.5 ? 1.0 : 0.0;
    };
    const rammp::curb::ExecDryRunResult r = exec_disturbed("a turn, then straight", in, s, options);
    expect_steered_well("a turn, then straight", r, in.tuning);
    check(text("turned %.1f deg, and no longer turning (%.2f deg/s)", r.turned_deg,
               r.final_yaw_rate_deg_s),
          r.turned_deg > 5.0 && r.turned_deg < 20.0 && abs(r.final_yaw_rate_deg_s) < 0.5);
    check(text("on the heading it holds (%.2f deg off)", r.held_heading_off_deg),
          r.held_heading_off_deg < 1.0);
  }
  {
    // Hard over and hardly forward: it does not come round to face the edge, and is done all the
    // same.
    open_from = -1.0;
    rammp::curb::ExecDryRunOptions options;
    options.stick_scale_steering = 0.3;
    options.stick_turn = [](double, const Executor &) { return 1.0; };
    const rammp::curb::ExecDryRunResult r = exec_disturbed("hard over, slowly", in, s, options);
    expect_steered_well("hard over, slowly", r, in.tuning);
    check(text("turned %.1f deg, no further than along the edge", r.turned_deg),
          r.turned_deg > 45.0 && r.turned_deg < 90.0);
    options.stick_turn = nullptr;
    const rammp::curb::ExecDryRunResult straight =
        exec_disturbed("straight on, slowly", in, s, options);
    check(text("done in %.1f s, straight on in %.1f", r.seconds, straight.seconds),
          r.seconds < straight.seconds + 2.0);
  }
  {
    // Wheels that slip in the turn, and turn it further than told.
    for (const double share : {0.5, 1.3}) {
      rammp::curb::ExecDryRunOptions options;
      options.yaw_share = share;
      options.stick_turn = [](double, const Executor &) { return -1.0; };
      const std::string what = text("turning %.0f %% of what it is told", 100.0 * share);
      expect_steered_well(what, exec_disturbed(what, in, s, options), in.tuning);
    }
  }
  {
    // Let go on the way: the turn stops with the robot, and goes on with it.
    rammp::curb::ExecDryRunOptions options;
    options.pause_at_travel_cm = 1e9;
    options.pause_seconds = 2.0;
    const rammp::curb::ExecDryRunResult first = rammp::curb::exec_dry_run(in, s, options);
    options.pause_at_travel_cm = first.done_at_cm - 45.0;
    options.stick_turn = [](double, const Executor &) { return 1.0; };
    const rammp::curb::ExecDryRunResult r = exec_disturbed("paused in the turn", in, s, options);
    expect_steered_well("paused in the turn", r, in.tuning);
    check(text("at rest for %.2f s", r.paused_rest_seconds), r.paused_rest_seconds > 0.5);
    check(text("the turn at rest with it (%.2f deg/s)", r.yaw_paused_deg_s),
          r.yaw_paused_deg_s < 1e-6);
    check(text("it had begun to turn (%.2f s in)", r.can_steer_at), r.can_steer_at > 0.0);
  }
  {
    // Hardly forward, and hard over to the side that brings a wheel round to the edge again.
    for (const char *curb : {"Oblique30", "ObliqueNeg30", "Square"}) {
      const rammp::curb::PlannerInput down = plan_on(plan_scenario(curb, false));
      const rammp::curb::CurbSchedule plan = rammp::curb::plan_crossing(down);
      for (const double turn : {1.0, -1.0}) {
        rammp::curb::ExecDryRunOptions options;
        options.max_seconds = 90.0;
        options.stick_scale_steering = 0.2;
        options.stick_turn = [&](double, const Executor &) { return turn; };
        const std::string what =
            text("%s down, crept over, the stick %+.0f", std::string(curb), turn);
        expect_steered_well(what, exec_disturbed(what, down, plan, options), down.tuning);
      }
    }
  }
  {
    // A base that comes slowly to what it is told turns on for a while: its heading is not held
    // before it is done with that.
    const rammp::curb::PlannerInput down = plan_on(plan_scenario("Square", false));
    const rammp::curb::CurbSchedule plan = rammp::curb::plan_crossing(down);
    for (const double lag : {0.15, 0.35, 0.5}) {
      open_from = -1.0;
      rammp::curb::ExecDryRunOptions options;
      options.drive_lag = lag;
      options.stick_scale_steering = 0.3;
      options.stick_turn = [&](double time, const Executor &e) {
        const double t = since_open(time, e);
        return t >= 0.0 && t < 1.0 ? 1.0 : 0.0;
      };
      const std::string what = text("a turn, then straight, the base %.2f s behind", lag);
      expect_steered_well(what, exec_disturbed(what, down, plan, options), down.tuning);
    }
  }
  {
    // A base that turns by itself, the stick let go: it is not followed round, back to the edge.
    for (const double drift : {15.0, -20.0, 30.0}) {
      open_from = -1.0;
      rammp::curb::ExecDryRunOptions options;
      options.yaw_drift_deg_s = drift;
      options.stick_turn = [&](double time, const Executor &e) {
        const double t = since_open(time, e);
        return t >= 0.0 && t < 0.4 ? (drift > 0.0 ? 1.0 : -1.0) : 0.0;
      };
      const std::string what = text("a base that turns by itself at %+.0f deg/s", drift);
      const rammp::curb::ExecDryRunResult r = exec_disturbed(what, in, s, options);
      check(text("%s: done, or a fault for its heading (%s)", what, r.fault_why),
            r.done || mentions(r.fault_why, "the heading turned"));
      check(text("%s: turned %.0f deg", what, r.turned_deg), abs(r.turned_deg) < 35.0);
      check(text("%s: every wheel on the far side %.2f cm from the edge or more", what,
                 r.min_far_edge_room_cm),
            r.min_far_edge_room_cm > 1.0);
    }
  }
  {
    // Nor where the rider holds the stick a little against it, creeping -- or it turns the other way
    // than it is told.
    for (const double against : {-24.0, 20.0, 0.0}) {
      open_from = -1.0;
      rammp::curb::ExecDryRunOptions options;
      options.stick_scale_steering = 0.1;
      options.yaw_drift_deg_s = against;
      options.yaw_share = against == 0.0 ? -1.0 : 1.0;
      const double turn = against == 0.0 ? 1.0 : (against > 0.0 ? -0.3 : 0.3);
      options.stick_turn = [&](double time, const Executor &e) {
        return since_open(time, e) >= 0.0 ? turn : 0.0;
      };
      const std::string what =
          text("a base that turns by itself at %+.0f deg/s, told to turn %+.1f of its most the "
               "other way",
               against, turn);
      const rammp::curb::ExecDryRunResult r = exec_disturbed(what, in, s, options);
      check(text("%s: done, or a fault for its heading (%s)", what, r.fault_why),
            r.done || mentions(r.fault_why, "the heading turned"));
      check(text("%s: every wheel on the far side %.2f cm from the edge or more", what,
                 r.min_far_edge_room_cm),
            r.min_far_edge_room_cm > 1.0);
    }
  }
  {
    // Told not to, it never can.
    rammp::curb::PlannerInput locked = in;
    locked.tuning.steer_out_deg_per_sec = 0.0f;
    rammp::curb::ExecDryRunOptions options;
    options.stick_turn = [](double, const Executor &) { return 1.0; };
    const rammp::curb::ExecDryRunResult r = exec_disturbed("steering locked", locked, s, options);
    check("steering locked: done", r.done);
    check_equal("steering locked: turned nowhere", r.turned_deg, 0.0);
    check("steering locked: it never can", r.can_steer_at < 0.0);
  }
}

TEST_CASE("Curb.BackOut.TurnedAbout") {
  // The robot, what is measured of it, its terrain and what it is sent, each seen from its other
  // end: the same robot in the same world.
  rammp::curb::PlannerInput in = plan_on(plan_scenario("SidewalkTwisted", true));
  rammp::curb::RobotModel &model = in.model;
  model.center_of_mass = Vec3d(model.center_of_mass.x() + 3.0, 1.5, model.center_of_mass.z());
  model.seat.has = true;
  model.seat.zero_pivot = Vec2d(-4.0, 30.0);
  model.seat.mechanism_mass_kg = 5.0;
  model.seat.payload_mass_kg = 40.0;
  model.seat.payload_offset = Vec2d(6.0, 40.0);
  model.seat.height_cm = 40.0;
  model.seat.x_range = Vec2d(-20.0, 27.0);
  in.terrain.step_height_range_cm = Vec2d(3.0, 21.0);
  const rammp::curb::PlannerInput back = rammp::curb::turned_about(in);
  const int n = count(in.legs);

  std::mt19937 random(7);
  auto any = [&random](double least, double most) {
    return std::uniform_real_distribution<double>(least, most)(random);
  };
  for (int k = 0; k < 20; ++k) {
    rammp::curb::ExecMeasure m;
    const double yaw = any(-3.0, 3.0);
    m.forward = Vec2d(std::cos(yaw), std::sin(yaw));
    m.attitude_deg = Vec2d(any(-6.0, 6.0), any(-6.0, 6.0));
    const Vec3d known(any(-90.0, 90.0), any(-90.0, 90.0), any(0.0, 30.0));
    m.frame = rammp::curb::chassis_frame_from(Vec3d(m.forward.x(), m.forward.y(), 0.0),
                                              deg_to_rad(m.attitude_deg.x()),
                                              deg_to_rad(m.attitude_deg.y()), known, Vec3d());
    m.origin_xy = Vec2d(known.x(), known.y());
    m.speed_cm_s = any(-9.0, 9.0);
    m.seat.valid = true;
    m.seat.pivot = Vec2d(any(-20.0, 20.0), 30.0);
    m.seat.pitch_rad = any(-0.2, 0.2);
    std::vector<Vec2d> xz;
    for (int i = 0; i < n; ++i) {
      rammp::curb::ExecLeg &l = m.legs.emplace_back();
      l.xz = Vec2d(any(-9.0, 9.0), any(-30.0, -9.0));
      l.lag_x = any(-9.0, 9.0);
      l.hip_turn_per_cm_x = Vec2d(any(-1.0, 1.0), any(-1.0, 1.0));
      xz.push_back(l.xz);
      m.probes.push_back({.leg = i, .ahead_cm = any(-30.0, 30.0)});
    }
    const rammp::curb::ExecMeasure t = rammp::curb::turned_about(m);
    const rammp::curb::ChassisFrame again = rammp::curb::chassis_frame_from(
        Vec3d(t.forward.x(), t.forward.y(), 0.0), deg_to_rad(t.attitude_deg.x()),
        deg_to_rad(t.attitude_deg.y()), known, Vec3d());
    auto same = [&](const std::string &what, const Vec3d &a, const Vec3d &b) {
      check(text("%s: (%.3f %.3f %.3f), turned about (%.3f %.3f %.3f)", what, a.x(), a.y(), a.z(),
                 b.x(), b.y(), b.z()),
            (a - b).magnitude() < 1e-6);
    };
    same("the way it faces is the way it had its back to", m.frame.x * -1.0, t.frame.x);
    same("its frame is what its attitude says, x", again.x, t.frame.x);
    same("its frame is what its attitude says, y", again.y, t.frame.y);
    same("up is up", m.frame.z, t.frame.z);
    std::vector<Vec2d> turned_xz;
    for (int i = 0; i < n; ++i) {
      turned_xz.push_back(t.legs[i].xz);
      same(text("leg %d's wheel", i),
           m.frame.to_world(Vec3d(m.legs[i].xz.x(), model.legs[i].y, m.legs[i].xz.y())),
           t.frame.to_world(Vec3d(t.legs[i].xz.x(), back.model.legs[i].y, t.legs[i].xz.y())));
      const Vec2d a = m.forward * m.legs[i].lag_x, b = t.forward * t.legs[i].lag_x;
      check(text("leg %d's lag", i), (a - b).magnitude() < 1e-9);
      const Vec2d p = m.forward * m.probes[i].ahead_cm, q = t.forward * t.probes[i].ahead_cm;
      check(text("leg %d's probe is where it was", i), (p - q).magnitude() < 1e-9);
      // (Per cm forward; a centimetre forward is one back.)
      check(text("leg %d's hips", i),
            (m.legs[i].hip_turn_per_cm_x + t.legs[i].hip_turn_per_cm_x).magnitude() < 1e-12);
    }
    same("the centre of mass",
         m.frame.to_world(model.center_of_mass_at(xz, m.seat.pivot, m.seat.pitch_rad)),
         t.frame.to_world(back.model.center_of_mass_at(turned_xz, t.seat.pivot, t.seat.pitch_rad)));
    check("its speed", (m.forward * m.speed_cm_s - t.forward * t.speed_cm_s).magnitude() < 1e-9);
    rammp::curb::ExecCommand c;
    c.drive_speed = any(0.0, 40.0);
    c.seat_x = any(-20.0, 20.0);
    c.leg_x.assign(n, any(-9.0, 9.0));
    c.leg_z.assign(n, any(-30.0, -9.0));
    c.yaw_rate = any(-0.5, 0.5);
    const rammp::curb::ExecCommand d = rammp::curb::turned_about(c);
    check("its commands", d.drive_speed == -c.drive_speed && d.seat_x == -c.seat_x &&
                              d.leg_x[n - 1] == -c.leg_x[n - 1] && d.leg_z == c.leg_z &&
                              d.yaw_rate == c.yaw_rate);
    // The ground, near the edge and far from it.
    const Vec2d at = Vec2d(in.terrain.edge_point.x(), in.terrain.edge_point.y()) +
                     Vec2d(any(-60.0, 60.0), any(-60.0, 60.0));
    check("how far past the edge", nearly_equal(back.terrain.distance_past_edge(at),
                                                -in.terrain.distance_past_edge(at), 1e-4));
    check("the ground", nearly_equal(back.terrain.near_side.height_at(at),
                                     in.terrain.far_side.height_at(at), 1e-9) &&
                            nearly_equal(back.terrain.far_side.height_at(at),
                                         in.terrain.near_side.height_at(at), 1e-9));
  }
  check("down where it was up", back.terrain.step_height_cm == -in.terrain.step_height_cm &&
                                    back.terrain.step_height_range_cm == Vec2d(-21.0, -3.0));
  // Its legs reach as far.
  const rammp::curb::PlanModel a(in), b(back);
  for (int i = 0; i < n; ++i) {
    check(text("leg %d on the other axle", i),
          (in.model.legs[i].axle == Axle::FRONT) == (back.model.legs[i].axle == Axle::REAR));
    for (const double x : {-4.0, 0.0, 3.0}) {
      const Vec2d here = a.reach(i, x), there = b.reach(i, -x);
      check(text("leg %d reaches %.2f to %.2f at %.0f, turned about %.2f to %.2f", i, here.x(),
                 here.y(), x, there.x(), there.y()),
            (here - there).magnitude() < 1e-3);
    }
    for (const double z : {-24.0, -20.0, -16.0}) {
      check(text("leg %d's fore/aft at %.0f", i, z),
            nearly_equal(a.corner_x(i, z), -b.corner_x(i, z), 1e-3));
    }
  }
  // What the self-levelling holds.
  rammp::curb::LevelState level;
  level.near_bias.follow(1.0f, 1.0f);
  level.far_bias.follow(-0.5f, 1.0f);
  level.filtered_attitude_deg = Vec2d(1.0, -2.0);
  const rammp::curb::LevelState turned = level.turned_about();
  check("the near surface's bias is the far one's",
        turned.get_bias() == Vec2d(level.get_bias().y(), level.get_bias().x()) &&
            level.get_bias().x() != 0.0);
  check("its attitude", turned.filtered_attitude_deg == Vec2d(-1.0, 2.0));
}

TEST_CASE("Curb.Executor.BacksOut") {
  // The stick let go anywhere from the first wheel's lift to the last one's, and the robot sent
  // back: it goes back over the poses it came by, to stand clear of the edge where it came from.
  // And sent on again from a little way back, it crosses after all. A wheel that was up where the
  // way back has it down is set down before the robot rolls on.
  constexpr double never = std::numeric_limits<double>::max();
  int down_first = 0;
  for (const char *curb : {"Square", "SidewalkRises", "Oblique30", "SidewalkTwisted"}) {
    for (const bool up : {true, false}) {
      const rammp::curb::PlannerInput in = plan_on(plan_scenario(curb, up));
      const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
      if (!check("planned", s.is_valid())) {
        continue;
      }
      double first = s.samples.back().s, last = 0.0;
      for (const rammp::curb::WheelPlan &w : s.wheels) {
        first = min(first, w.s_lift_start);
        last = max(last, w.s_lift_start);
      }
      for (const double part : {0.05, 0.3, 0.55, 0.8, 0.95}) {
        for (const bool again : {false, true}) {
          const double at = lerp(first, last, part);
          rammp::curb::ExecDryRunOptions options;
          options.max_seconds = 90.0;
          options.turn_about_at_cm = {at};
          if (again) {
            // (S of the way back: from where the plan ends.)
            options.turn_about_at_cm.push_back(s.samples.back().s - at + 0.2 * (at - first));
          }
          const std::string what = text("%s %s, sent back from %.0f cm%s", std::string(curb),
                                        up ? "up" : "down", at, again ? " and on again" : "");
          bool back = false;
          std::vector<double> from(s.wheels.size());
          double rolled = 0.0;
          options.stick_turn = [&](double, const rammp::curb::Executor &e) {
            const bool turned = e.is_going_back() != back;
            back = e.is_going_back();
            for (int i = 0; i < count(from); ++i) {
              const rammp::curb::ExecWheel &w = e.get_wheels()[i];
              if (turned) {
                const bool awaited = w.state == rammp::curb::WheelState::CLEAR &&
                                     e.get_plan().wheels[i].s_land <= e.get_s();
                from[i] = awaited ? never : -never;
                down_first += awaited ? 1 : 0;
              } else if (w.state == rammp::curb::WheelState::PLANTED) {
                from[i] = -never;
              } else if (w.state != rammp::curb::WheelState::CLEAR && from[i] > -never) {
                from[i] = min(from[i], e.get_s());
                rolled = max(rolled, e.get_s() - from[i]);
              }
            }
            return 0.0;
          };
          const rammp::curb::ExecDryRunResult r = exec_disturbed(what, in, s, options);
          // (Nearly back, it is not sent on: it ends where it stands.)
          check(
              text("%s: it went (%d times; %s)", what, r.turned_about, r.turn_refused),
              r.turned_about == (again ? 2 : 1) ||
                  (r.turned_about == 1 && r.turn_refused.find("may finish") != std::string::npos));
          check(text("%s: done, no fault (%s)", what, r.fault_why), r.done && !r.faulted);
          check(text("%s: on its wheels all the way (%.2f cm inside them)", what,
                     r.min_margin_level_cm),
                r.min_margin_level_cm >= 0.5 * in.tuning.min_stability_margin);
          check(text("%s: level (%.2f deg)", what, r.max_tilt_deg), r.max_tilt_deg <= 2.0);
          check(text("%s: it waits for the wheels to be down (%.2f cm)", what, rolled),
                rolled <= 0.75);
          check(
              text("%s: no wheel meets the edge (%.2f cm over it)", what, r.min_swing_clearance_cm),
              r.min_swing_clearance_cm > -0.1);
        }
      }
    }
  }
  check(text("wheels up where the way back has them down (%d)", down_first), down_first > 0);
}

TEST_CASE("Curb.Executor.BacksOutOfWhatItHasMade") {
  // Down these curbs the rear wheels cannot go back up as they came down. With only the fronts down
  // they have not: the robot goes back.
  struct Case {
    double step, approach;
    Vec2d near_grad, far_grad;
  };
  const Case cases[] = {
      {-6.0, -26.0, Vec2d(0.02, 0.04), Vec2d(0.04, 0.035)},
      {-6.0, 26.0, Vec2d(0.02, 0.04), Vec2d(0.04, 0.035)},
      {-10.5, 0.0, Vec2d(0.02, 0.04), Vec2d(-0.02, -0.015)},
  };
  for (const Case &c : cases) {
    const std::string what = text("%.1f cm down at %.0f deg", -c.step, c.approach);
    const rammp::curb::PlannerInput in =
        plan_on(plan_terrain(c.step, c.approach, c.near_grad, c.far_grad));
    const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
    if (!check(what + ": planned", s.is_valid())) {
      continue;
    }
    const double at = max(s.wheels[kPlanFl].s_loaded, s.wheels[kPlanFr].s_loaded) + 2.0;
    rammp::curb::CurbSchedule back;
    std::string why;
    check_not(what + ": from the end of it, not",
              rammp::curb::back_out_plan(in, s, s.samples.back().s, back, why));
    check(text("%s: with the fronts down (%s)", what, why),
          rammp::curb::back_out_plan(in, s, at, back, why));
    rammp::curb::ExecDryRunOptions options;
    options.max_seconds = 90.0;
    options.turn_about_at_cm = {at};
    const rammp::curb::ExecDryRunResult r = exec_disturbed(what, in, s, options);
    check(text("%s: it goes back (%s%s)", what, r.turn_refused, r.fault_why),
          r.turned_about == 1 && r.done && !r.faulted);
    check(text("%s: on its wheels all the way (%.2f cm inside them)", what, r.min_margin_level_cm),
          r.min_margin_level_cm >= 0.5 * in.tuning.min_stability_margin);
  }
}

TEST_CASE("Curb.Executor.SentOnWithNoSpeedMeasured") {
  // Sent back, and on again, by a host that measures no speed: from rest, not from the speed the
  // plan was entered at.
  rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  in.entry_speed_cm_s = 25.0;
  in.on_the_move = true;
  const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
  if (!check("planned", s.is_valid())) {
    return;
  }
  rammp::curb::ExecDryRunOptions options;
  options.dt = 1.0 / 60.0;
  options.max_seconds = 90.0;
  options.turn_about_at_cm = {0.5 * s.samples.back().s, -1e9};
  double was = 0.0, most = 0.0;
  options.mismeasure = [&](rammp::curb::ExecMeasure &m, const Executor &e, double time) {
    m.speed_valid = false;
    m.speed_cm_s = 0.0f;
    const double now = abs(e.get_diag().command);
    most = time < 0.1 ? 0.0 : max(most, now - was); // (it begins at its entry speed)
    was = now;
  };
  const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, options);
  check(text("back and on again (%d; %s%s)", r.turned_about, r.turn_refused, r.fault_why),
        r.turned_about == 2 && r.done);
  check(text("its speed command never jumps up (%.1f cm/s in a tick)", most),
        most <= in.tuning.acceleration * options.dt + 0.5);
}

TEST_CASE("Curb.Planner.LevelsInWithTheFrontsHeld") {
  // Standing in a drive stance that holds the front corners up, so close that it levels in where it
  // stands: the centre wheels walk forward from there under them, as soon as they can -- they
  // cannot be there already.
  struct Case {
    double step, approach, centre_x, mass_x;
  };
  const Case cases[] = {
      {9.0, 0.0, 0.0, -5.0},    {9.0, -20.0, 5.0, -3.0}, {12.0, 10.0, 0.0, -5.0},
      {12.0, -20.0, 5.0, -3.0}, {15.0, 0.0, 0.0, -5.0},  {15.0, -20.0, 5.0, -3.0},
  };
  for (const Case &c : cases) {
    rammp::curb::Terrain t = plan_terrain(c.step, c.approach);
    t.edge_point[0] -= 20.0;
    t.far_side.origin[0] -= 20.0;
    rammp::curb::PlannerInput in = plan_on(t);
    in.model.center_of_mass = Vec3d(c.mass_x, 0.0, 12.0);
    for (const int leg : {kPlanFl, kPlanFr}) {
      rammp::curb::PlannerLeg &l = in.legs[leg];
      const double z = l.measured.y() + 6.0;
      l.off_ground = true;
      l.measured = Vec2d(in.model.legs[leg].four_bar.x_at(z), z);
    }
    for (const int leg : {kPlanCl, kPlanCr}) {
      in.legs[leg].measured[0] = c.centre_x;
    }
    const std::string what = text("%.0f cm at %.0f deg", c.step, c.approach);
    const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
    if (!check(text("%s: planned (%s)", what, s.is_valid() ? std::string() : s.summary),
               s.is_valid())) {
      continue;
    }
    check(what + ": level", s.plan_class == rammp::curb::PlanClass::LEVEL);
    const rammp::curb::ExecDryRunResult r = exec_disturbed(what, in, s, {});
    check(text("%s: done, no fault (%s)", what, r.fault_why), r.done && !r.faulted);
  }
}

TEST_CASE("Curb.Executor.BacksOutAnywhere") {
  // Let go anywhere at all -- a wheel just down beside the edge, just off the ground, half way down
  // -- by a robot whose mass is not in its middle, and sent back; and, in the other half, on again
  // at once. No wheel is put down on the edge or rolled into it, and none is waited for for ever.
  for (const char *curb : {"Square", "Oblique30"}) {
    for (const bool up : {true, false}) {
      rammp::curb::PlannerInput in = plan_on(plan_scenario(curb, up));
      in.model.center_of_mass =
          Vec3d(in.model.center_of_mass.x() + 1.5, 1.0, in.model.center_of_mass.z());
      const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
      if (!check("planned", s.is_valid())) {
        continue;
      }
      double first = s.samples.back().s, last = 0.0;
      for (const rammp::curb::WheelPlan &w : s.wheels) {
        first = min(first, w.s_lift_start);
        last = max(last, w.s_land);
      }
      int refused = 0, runs = 0;
      for (double at = first; at < last; at += 1.5) {
        rammp::curb::ExecDryRunOptions options;
        options.dt = 1.0 / 60.0;
        options.max_seconds = 90.0;
        options.stick_scale = 0.9;
        options.turn_about_at_cm = {at};
        const bool again = runs++ % 2 == 1;
        if (again) {
          options.turn_about_at_cm.push_back(-1e9);
        }
        bool back = false, low = false;
        options.mismeasure = [&](rammp::curb::ExecMeasure &m, const Executor &e, double) {
          for (int i = 0; i < count(e.get_wheels()) && e.is_going_back() != back; ++i) {
            const rammp::curb::ExecWheel &w = e.get_wheels()[i];
            const Vec3d &at_wheel = m.legs[i].wheel_world;
            low = low || (w.state == rammp::curb::WheelState::CLEAR &&
                          e.get_input().terrain.distance_past_edge(
                              Vec2d(at_wheel.x(), at_wheel.y())) < e.get_plan().wheels[i].d_down &&
                          at_wheel.z() < w.z_top - 1.0);
          }
          back = e.is_going_back();
        };
        const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, options);
        const std::string what = text("%s %s, sent back from %.1f cm%s", std::string(curb),
                                      up ? "up" : "down", at, again ? " and on at once" : "");
        refused += r.turned_about == 0 ? 1 : 0;
        check(text("%s: done, no fault (%s)", what, r.fault_why), r.done && !r.faulted);
        check_not(what + ": a wheel half way down is not taken for one that is up", low);
        check(text("%s: nothing waited for for long (%.1f s)", what, r.max_hold_seconds),
              r.max_hold_seconds < 3.0);
        check(text("%s: no wheel meets the edge (%.2f cm over it)", what, r.min_swing_clearance_cm),
              r.min_swing_clearance_cm > -0.05);
        check(text("%s: on its wheels all the way (%.2f cm inside them)", what,
                   r.min_margin_level_cm),
              r.min_margin_level_cm >= 0.5 * in.tuning.min_stability_margin);
      }
      check(text("%s %s: sent back from nearly anywhere (not from %d of %d)", std::string(curb),
                 up ? "up" : "down", refused, runs),
            5 * refused < runs);
    }
  }
}

TEST_CASE("Curb.Executor.LowFarSide") {
  // Down near the most the robot can, the far side lower than it was found by what a plane's bias
  // takes up: the first wheels down end a little short of it, the chassis as low as the legs still
  // up there let it, and the next lift waits for them -- the legs go nearer their ends than
  // planned, and it goes on.
  struct Ground {
    double step, approach;
    Vec2d near_deg, far_deg;
    Vec2d off;
  };
  int sent_back = 0, nearer = 0;
  for (const Ground &g :
       {Ground{-16.6, -4.4, Vec2d(0.5, -1.9), Vec2d(-1.2, 1.0), Vec2d(1.3, -1.5)},
        Ground{-16.8, -6.4, Vec2d(1.0, -1.8), Vec2d(-1.8, -1.2), Vec2d(1.3, -1.5)},
        Ground{-16.8, 1.7, Vec2d(-0.6, -0.9), Vec2d(-1.6, 2.4), Vec2d(1.3, -1.5)}}) {
    const rammp::curb::PlannerInput in = plan_on_grades(g.step, g.approach, g.near_deg, g.far_deg);
    const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
    if (!check(text("planned (%s)", s.summary), s.is_valid())) {
      continue;
    }
    const rammp::curb::PlanModel model(in);
    double least = std::numeric_limits<double>::max();
    double kept = 0.0, least_kept = std::numeric_limits<double>::max(), least_at = 0.0;
    double jump = 0.0;
    rammp::curb::ExecDryRunOptions options;
    options.dt = 1.0 / 60.0;
    options.max_seconds = 60.0;
    options.true_offset_cm = g.off;
    options.mismeasure = [&](rammp::curb::ExecMeasure &m, const Executor &e, double) {
      const double now = e.get_diag().leg_margin;
      // (It is 0 before the first tick, and in the one it turns about in: two of them at most.)
      jump = min(kept, now) > 0.0 ? max(jump, abs(now - kept)) : jump;
      least_at = now > 0.0 && now < least_kept ? e.get_s() : least_at;
      least_kept = now > 0.0 ? min(least_kept, now) : least_kept;
      kept = now > 0.0 ? now : kept;
      for (int i = 0; i < count(m.legs) && e.has_crossing_begun(); ++i) {
        const Vec2d r = model.reach(i, m.legs[i].xz.x());
        least = min(least, min(m.legs[i].xz.y() - r.x(), r.y() - m.legs[i].xz.y()));
      }
    };
    const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, options);
    const std::string what = text("a %.1f cm step at %.0f deg, its far side %.1f cm lower", g.step,
                                  g.approach, g.off.x() - g.off.y());
    check(text("%s: done, no fault (%s)", what, r.fault_why), r.done && !r.faulted);
    check(text("%s: nothing waited for for long (%.1f s)", what, r.max_hold_seconds),
          r.max_hold_seconds < 3.0);
    check(text("%s: no leg at its end (%.2f cm from it)", what, least), least > 0.05);
    check(text("%s: they go to %.2f cm of it, and then keep %.2f again", what, least_kept, kept),
          abs(kept - in.tuning.leg_range_margin) < 1e-6);
    nearer += least_kept < 0.2 ? 1 : 0;
    // Sent back from there, they come away from their ends no faster.
    options.turn_about_at_cm = {least_at - 0.2};
    kept = jump = 0.0;
    const rammp::curb::ExecDryRunResult back = rammp::curb::exec_dry_run(in, s, options);
    sent_back += back.turned_about;
    check(text("%s: sent back from there, done, no fault (%s%s)", what, back.fault_why,
               back.turn_refused),
          back.done && !back.faulted);
    check(text("%s: no leg is moved at once (%.2f cm in a tick)", what, jump), jump < 0.08);
    check(text("%s: on its wheels all the way (%.2f cm inside them)", what, r.min_margin_level_cm),
          r.min_margin_level_cm >= 0.4 * in.tuning.min_stability_margin);
  }
  check(text("sent back from two of them at least (%d)", sent_back), sent_back >= 2);
  check(text("two of them at least take the legs nearer their ends (%d)", nearer), nearer >= 2);
}

TEST_CASE("Curb.Executor.SetsOffGently") {
  // Paused in the middle of the crossing, however briefly, the robot speeds up again at half its
  // acceleration (Curb.SetOffShare), until it has the speed it is to have; and as it begins, on all
  // its wheels, at all of it.
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", false));
  const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
  if (!check(text("planned (%s)", s.summary), s.is_valid())) {
    return;
  }
  double first = s.samples.back().s, last = 0.0;
  for (const rammp::curb::WheelPlan &w : s.wheels) {
    first = min(first, w.held_from_start ? first : w.s_lift_start);
    last = max(last, w.s_land);
  }
  double begins = 0.0, later = 0.0;
  const auto hardest = [&](double at, double seconds) {
    double was = 0.0, most = 0.0;
    bool let_go = false, paused = false, reached = false;
    begins = later = 0.0;
    rammp::curb::ExecDryRunOptions options;
    options.dt = 1.0 / 60.0;
    options.pause_at_travel_cm = at;
    options.pause_seconds = seconds;
    options.mismeasure = [&](rammp::curb::ExecMeasure &, const Executor &e, double) {
      const double v = e.get_diag().command, speeds_up = (v - was) / options.dt;
      paused = e.is_operator_paused();
      let_go = let_go || paused;
      const double to = e.get_diag().target;
      reached = reached || (let_go && !paused && to > 1.0 && v >= to - 0.1);
      // (Once it is as fast as it is to be, it speeds up as the plan does.)
      double &here = !let_go ? begins : reached ? later : most;
      here = paused ? here : max(here, speeds_up);
      was = v;
    };
    const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, options);
    check(text("let go at %.0f cm: crosses (%s)", at, r.fault_why), r.done && !r.faulted && let_go);
    return most;
  };
  const double full = in.tuning.acceleration;
  for (const double share : {0.3, 0.6, 0.9}) {
    const double at = first + share * (last - first);
    // (Let go for 0.2 s the robot has not come to rest.)
    for (const double seconds : {2.0, 0.2}) {
      const double gently = hardest(at, seconds);
      check(text("let go at %.0f cm for %.1f s: sets off at %.1f cm/s^2, half of %.0f", at, seconds,
                 gently, full),
            abs(gently - 0.5 * full) < 0.02 * full);
      check(text("...having begun at %.1f, and speeding up by %.1f later", begins, later),
            abs(begins - full) < 0.02 * full);
    }
    const SettingFor as_before{"Curb.SetOffShare", 1};
    const double hard = hardest(at, 2.0);
    check(text("let go at %.0f cm, Curb.SetOffShare 1: at %.1f cm/s^2, all of it", at, hard),
          abs(hard - full) < 0.02 * full);
  }
  const SettingFor slowly{"Curb.SetOffShare", 0.2};
  const double at = first + 0.3 * (last - first), slow = hardest(at, 2.0);
  check(
      text("let go at %.0f cm, Curb.SetOffShare 0.2: at %.1f cm/s^2, at %.1f once it has its speed",
           at, slow, later),
      abs(slow - 0.2 * full) < 0.02 * full && later > 0.3 * full);
}
TEST_CASE("Curb.Executor.SeatWaitsForward") {
  // Paused in the middle of the crossing, the seat stays as far forward as it is there with the
  // robot going, for the lift that comes next (Curb.SeatWaitsForward).
  const rammp::curb::PlannerInput in = plan_seated_on(plan_scenario("Square", true));
  const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
  if (!check(text("planned (%s)", s.summary), s.is_valid())) {
    return;
  }
  double first = s.samples.back().s, last = 0.0;
  for (const rammp::curb::WheelPlan &w : s.wheels) {
    first = min(first, w.held_from_start ? first : w.s_lift_start);
    last = max(last, w.s_lift_start);
  }
  // Where the seat is with the robot at each cm, and where it is as a pause there ends.
  const auto seat_at = [&](double at, bool pauses) {
    double seat = std::numeric_limits<double>::max(), s_there = at;
    rammp::curb::ExecDryRunOptions options;
    options.pause_at_travel_cm = pauses ? at : options.pause_at_travel_cm;
    options.pause_seconds = 2.0;
    options.mismeasure = [&](rammp::curb::ExecMeasure &m, const Executor &e, double) {
      const bool there =
          pauses ? e.is_operator_paused() && e.get_diag().command <= 0.0 : e.get_s() <= at;
      seat = there ? m.seat.pivot.x() : seat;
      s_there = there ? e.get_s() : s_there;
    };
    const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, options);
    check(text("at %.0f cm: crosses (%s)", at, r.fault_why), r.done && !r.faulted);
    return Vec2d(seat, s_there);
  };
  double back = 0.0;
  for (double at = first; at < last; at += 6.0) {
    const Vec2d waiting = seat_at(at, true);
    const double going = seat_at(waiting.y(), false).x();
    check(text("standing at %.0f cm the seat is at %+.1f cm, going %+.1f", waiting.y(), waiting.x(),
               going),
          waiting.x() > going - 1.0);
    const SettingFor as_before{"Curb.SeatWaitsForward", 0};
    back = max(back, going - seat_at(at, true).x());
  }
  check(text("as before it came back, by %.1f cm at the most", back), back > 2.0);
  // Sent back and, let go, on again, it does not wait at the other end of its way: forward is the
  // robot's rear there.
  const rammp::curb::PlannerInput down = plan_seated_on(plan_scenario("Square", false));
  const rammp::curb::CurbSchedule descent = rammp::curb::plan_crossing(down);
  int turned = 0;
  for (double at = 130.0; at < 156.0; at += 2.0) {
    const auto rearmost = [&](double waits) {
      const SettingFor setting{"Curb.SeatWaitsForward", waits};
      double seat = std::numeric_limits<double>::max();
      rammp::curb::ExecDryRunOptions options;
      options.turn_about_at_cm = {at};
      options.mismeasure = [&](rammp::curb::ExecMeasure &m, const Executor &e, double) {
        if (e.is_going_back()) {
          // (Seen from its other end then.)
          seat = min(seat, -m.seat.pivot.x());
          options.turn_about_at_cm.resize(2, e.get_s());
        }
      };
      const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(down, descent, options);
      check(text("sent back at %.0f cm and on: crosses (%s)", at, r.fault_why),
            r.done && !r.faulted);
      turned += r.turned_about == 2 ? 1 : 0;
      return seat;
    };
    const double waits = rearmost(1), as_before = rearmost(0);
    check(text("sent back at %.0f cm and on: the seat goes back to %.2f cm, %.2f as before", at,
               waits, as_before),
          waits > as_before - 0.5);
  }
  check(text("sent back and on again in %d", turned), turned > 10);
}

TEST_CASE("Curb.Executor.BacksOutOffPlan") {
  // Sent back on graded ground that is a few mm off where it was found, the stick held part way, the
  // speed measured or not: a lift that waits on a slow robot's chassis to rise is not given up on, a
  // wheel set down first that waits on the chassis to come down is not waited for, and one up as far
  // as it goes does not keep the robot from being sent back.
  struct Ground {
    double step, approach;
    Vec2d near_deg, far_deg; // (towards the curb and along it)
    double stick;
    Vec2d off;
  };
  int runs = 0, refused = 0;
  for (const Ground &g :
       {Ground{-7.58, -9.6, Vec2d(2.7, -3.5), Vec2d(-3.2, 3.1), 0.38, Vec2d(0.41, 0.06)},
        Ground{-14.29, 0.0, Vec2d(-1.4, -0.7), Vec2d(0.0, -2.4), 0.9, Vec2d(-0.47, -0.38)},
        Ground{-11.2, 22.8, Vec2d(1.2, -2.3), Vec2d(-1.1, -0.8), 0.35, Vec2d(0.64, 0.92)},
        Ground{8.0, 12.0, Vec2d(-2.0, 1.0), Vec2d(3.0, -1.0), 0.35, Vec2d(-0.4, 0.5)}}) {
    const rammp::curb::PlannerInput in = plan_on_grades(g.step, g.approach, g.near_deg, g.far_deg);
    const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
    if (!check(text("planned (%s)", s.summary), s.is_valid())) {
      continue;
    }
    double first = s.samples.back().s, last = 0.0;
    for (const rammp::curb::WheelPlan &w : s.wheels) {
      first = min(first, w.s_lift_start);
      last = max(last, w.s_land);
    }
    for (double at = first; at < last; at += 1.7) {
      rammp::curb::ExecDryRunOptions options;
      options.dt = 1.0 / 60.0;
      options.max_seconds = 120.0;
      options.stick_scale = g.stick;
      options.true_offset_cm = g.off;
      options.turn_about_at_cm = {at};
      if (runs % 2 == 1) {
        options.turn_about_at_cm.push_back(-1e9);
      }
      if (runs % 5 == 4) {
        options.mismeasure = [](rammp::curb::ExecMeasure &m, const Executor &, double) {
          m.speed_valid = false;
        };
      }
      ++runs;
      const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, options);
      const std::string what = text("a %.1f cm step at %.0f deg, sent back from %.1f cm (run %d)",
                                    g.step, g.approach, at, runs);
      refused += r.turned_about == 0 ? 1 : 0;
      check(text("%s: done, no fault (%s)", what, r.fault_why), r.done && !r.faulted);
      check(text("%s: nothing waited for for long (%.1f s)", what, r.max_hold_seconds),
            r.max_hold_seconds < 3.0);
      check(text("%s: no wheel meets the edge (%.2f cm over it)", what, r.min_swing_clearance_cm),
            r.min_swing_clearance_cm > -0.05);
      check(
          text("%s: on its wheels all the way (%.2f cm inside them)", what, r.min_margin_level_cm),
          r.min_margin_level_cm >= 0.4 * in.tuning.min_stability_margin);
    }
  }
  check(text("sent back from nearly anywhere (not from %d of %d)", refused, runs),
        4 * refused < runs);
}

TEST_CASE("Curb.Executor.BacksOutOnceLevel") {
  // Let go while it is still levelling in from a tilted stance with its front corners up: it is
  // level first, and its base turns no faster for it.
  Terrain t = plan_scenario("RoadFalls", true);
  const rammp::curb::PlannerInput in = fronts_up(tilted_stance(plan_on(t), 2.0, 4.0), 14.0);
  const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
  if (!check(text("planned (%s)", s.summary), s.is_valid())) {
    return;
  }
  for (const double at : {0.5, 5.0, 15.0}) {
    rammp::curb::ExecDryRunOptions options;
    options.max_seconds = 90.0;
    options.turn_about_at_cm = {at};
    bool level = true;
    options.mismeasure = [&](rammp::curb::ExecMeasure &m, const Executor &e, double) {
      level =
          level && (!e.is_going_back() || abs(m.attitude_deg.x()) + abs(m.attitude_deg.y()) < 1.5);
    };
    const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, options);
    const std::string what = text("let go at %.1f cm, levelling in", at);
    check(text("%s: done (%s; %s)", what, r.fault_why, r.turn_refused), r.done && !r.faulted);
    check(what + ": sent back once it was level", level);
    check(text("%s: the base turned at most %.2f deg/s (TiltRateDegPerSec %.1f)", what,
               r.max_level_in_turn_deg_s, in.tuning.tilt_rate_deg_per_sec),
          r.max_level_in_turn_deg_s <= in.tuning.tilt_rate_deg_per_sec * 1.05);
  }
}

TEST_CASE("Curb.Executor.BacksOutIntoItsStance") {
  // From a drive stance with the front corners up, carried so over the edge, and sent back anywhere
  // on the way, the robot ends in that stance again: the corners it never set down, or has set down
  // since, are up in it.
  int held = 0;
  for (const char *curb : {"Square", "Oblique30"}) {
    for (const bool up : {true, false}) {
      rammp::curb::PlannerInput in = fronts_up(plan_on(plan_scenario(curb, up)), 14.0);
      rammp::curb::FinishStance &f = in.finish;
      f.valid = true;
      for (int i = 0; i < count(in.legs); ++i) {
        const bool front = in.model.legs[i].axle == Axle::FRONT;
        f.lift.push_back(front);
        f.lift_z.push_back(front ? in.legs[i].measured.y() : 0.0);
      }
      const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
      if (!check(text("planned (%s)", s.summary), s.is_valid())) {
        continue;
      }
      held += s.wheels[kPlanFl].held_from_start ? 1 : 0;
      double last = 0.0;
      for (const rammp::curb::WheelPlan &w : s.wheels) {
        last = max(last, w.s_lift_start);
      }
      int back = 0;
      for (double at = s.level_from_s + 5.0; at < last; at += 10.0) {
        rammp::curb::ExecDryRunOptions options;
        options.max_seconds = 90.0;
        options.turn_about_at_cm = {at};
        const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, options);
        const std::string what = text("%s %s, the front corners up, sent back from %.0f cm",
                                      std::string(curb), up ? "up" : "down", at);
        back += r.turned_about;
        check(text("%s: done, no fault (%s, %s)", what, rammp::curb::exec_phase_name(r.end_phase),
                   r.fault_why),
              r.done && !r.faulted);
        check(text("%s: on its wheels all the way (%.2f cm inside them)", what,
                   r.min_margin_level_cm),
              r.min_margin_level_cm >= 0.5 * in.tuning.min_stability_margin);
      }
      check(text("%s %s: sent back (%d times)", std::string(curb), up ? "up" : "down", back),
            back > 3);
    }
  }
  check("a crossing whose front corners were never set down before it", held > 0);
}

TEST_CASE("Curb.Executor.BacksOutSeated") {
  // With a seat that is moved to keep the robot standing: back it goes where it was on the way in,
  // whichever landings a lift waited for with it there.
  for (const char *curb : {"Square", "Oblique30"}) {
    const rammp::curb::PlannerInput in = plan_seated_on(plan_scenario(curb, true));
    const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
    if (!check(text("planned (%s)", s.summary), s.is_valid())) {
      continue;
    }
    double first = s.samples.back().s, last = 0.0;
    for (const rammp::curb::WheelPlan &w : s.wheels) {
      first = min(first, w.s_lift_start);
      last = max(last, w.s_lift_start);
    }
    for (const double part : {0.05, 0.3, 0.55, 0.8, 0.95}) {
      const double at = lerp(first, last, part);
      rammp::curb::ExecDryRunOptions options;
      options.max_seconds = 90.0;
      options.turn_about_at_cm = {at};
      const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, options);
      const std::string what = text("%s up, seated, sent back from %.0f cm", std::string(curb), at);
      check(text("%s: it went (%s)", what, r.turn_refused), r.turned_about == 1);
      check(text("%s: done, no fault (%s)", what, r.fault_why), r.done && !r.faulted);
      check(
          text("%s: on its wheels all the way (%.2f cm inside them)", what, r.min_margin_level_cm),
          r.min_margin_level_cm >= 0.5 * in.tuning.min_stability_margin);
    }
  }
}

TEST_CASE("Curb.Executor.TerrainOff5cm") {
  // The far surface 5 cm off: the traces ahead see it before any wheel reaches it, and the crossing
  // faults -- "terrain not as detected" -- the robot braked to rest short of every window, upright;
  // no wheel meets the face or lands on what is not there.
  for (const bool up : {true, false}) {
    const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", up));
    const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
    if (!check("planned", s.is_valid())) {
      continue;
    }
    for (const double off : {5.0, -5.0}) {
      const std::string what = text("Square %s, the far surface %+.0f cm", up ? "up" : "down", off);
      rammp::curb::ExecDryRunOptions options;
      options.true_offset_cm = Vec2d(0.0, off);
      const rammp::curb::ExecDryRunResult r = exec_disturbed(what, in, s, options);
      check_not(text("%s: not done", what), r.done);
      expect_clean_fault(what, r, "terrain not as detected", in.tuning);
    }
  }
}

TEST_CASE("Curb.Executor.NearRefit") {
  // The surface the robot stands on 1.5 cm lower than planned (and so the curb 1.5 cm taller):
  // before any wheel has begun to cross, the traces find it more than kReplanTerrainCm off, the
  // near plane is re-fitted and the crossing re-planned on it, and made.
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
  if (!check("planned", s.is_valid())) {
    return;
  }
  rammp::curb::ExecDryRunOptions options;
  options.true_offset_cm = Vec2d(-1.5, 0.0);
  const rammp::curb::ExecDryRunResult r =
      exec_disturbed("Square up, the near surface 1.5 cm low", in, s, options);
  check(text("done, no fault (%s)", r.fault_why), r.done && !r.faulted);
  check(text("re-planned on the near surface re-fitted (%d: %s)", r.replans,
             count(r.replan_why) ? r.replan_why[0] : ""),
        r.replans >= 1 && count(r.replan_why) > 0 && mentions(r.replan_why[0], "near surface"));
}

TEST_CASE("Curb.Executor.ReplanBias") {
  // A runtime trigger's re-plan on a surface re-fitted to what the traces found, adopted at once
  // and after the time a plan made in the background takes (0.15 s): the re-fitted surface's
  // bias, from the adoption on, is where that surface truly lies off its new plane (within a few
  // mm) -- not the old bias moved by the re-fit, which is right only where the old one had caught
  // up with the surface (one still catching up -- here through the planted wheels, about 0.4 cm of
  // 1.5 after 0.15 s -- would be left wrong by the rest). The surface the robot stands on 1.5 cm
  // low and 1.2 cm high, seen from the start. (A far surface is seen by the traces only once the
  // front wheels are within 30 cm of the edge, after their lifts on this robot: no re-plan, the
  // bias takes it up -- TerrainOff2cm.)
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
  if (!check("planned", s.is_valid())) {
    return;
  }
  for (const double off : {-1.5, 1.2}) {
    for (const double delay : {0.0, 0.15}) {
      const std::string what =
          text("Square up, the near surface %+.1f cm, re-plans adopted %.2f s after the ask", off,
               delay);
      rammp::curb::ExecDryRunOptions options;
      options.true_offset_cm = Vec2d(off, 0.0);
      options.replan_delay_seconds = delay;
      const rammp::curb::ExecDryRunResult r = exec_disturbed(what, in, s, options);
      check(text("%s: done, no fault (%s)", what, r.fault_why), r.done && !r.faulted);
      check(text("%s: re-planned (%d)", what, r.replans), r.replans >= 1);
      check(text("%s: the re-fitted surface's bias where the surface is (off by at most %.2f cm)",
                 what, r.replan_bias_error_cm),
            r.replan_bias_error_cm <= 0.25);
    }
  }
}

TEST_CASE("Curb.Executor.TracedTouchdown") {
  // The sidewalk 0.45 cm higher than planned -- under what a bias follows from the traces ahead
  // (here blind), so the first wheels land with none: each touches down where the trace under it
  // finds the surface, as it reaches it, rather than pressing its leg on until it stalls or the
  // plan's surface is reached.
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
  if (!check("planned", s.is_valid())) {
    return;
  }
  rammp::curb::ExecDryRunOptions options;
  options.true_offset_cm = Vec2d(0.0, 0.45);
  options.probe_ahead = false;
  const rammp::curb::ExecDryRunResult r =
      exec_disturbed("Square up, the sidewalk 0.45 cm high", in, s, options);
  check(text("done, no fault (%s)", r.fault_why), r.done && !r.faulted);
  int traced = 0;
  for (const std::string &l : r.log) {
    traced += mentions(l, "touched down (on the surface traced under it)") ? 1 : 0;
  }
  check(text("wheels touched down on the surface traced under them: %d", traced), traced >= 1);
}

TEST_CASE("Curb.Executor.LoadTouchdown") {
  // The sidewalk 1 cm higher than planned and no traces to say so: a wheel set down on it stands on
  // it 1 cm early. By default its leg's load says so (Curb.LoadTouchN); without that, or on a
  // robot that does not read its legs' loads, it is down only once its leg has stopped.
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
  if (!check("planned", s.is_valid())) {
    return;
  }
  const auto run = [&](const std::string &what, double higher, double load_n_per_cm, int &by_load,
                       double &first_down_at) {
    rammp::curb::ExecDryRunOptions options;
    options.probes = false;
    options.true_offset_cm = Vec2d(0.0, higher);
    options.load_n_per_cm = load_n_per_cm;
    const rammp::curb::ExecDryRunResult r = exec_disturbed(what, in, s, options);
    check(text("%s: done, no fault (%s)", what, r.fault_why), r.done && !r.faulted);
    by_load = 0;
    first_down_at = -1.0;
    for (const std::string &l : r.log) {
      by_load += mentions(l, "touched down (its leg carrying") ? 1 : 0;
      if (first_down_at < 0.0 && mentions(l, "touched down (")) {
        first_down_at = std::atof(l.c_str() + 2);
      }
    }
  };
  int by_load = 0, by_load_off = 0, by_load_unread = 0, by_load_flat = 0;
  double at = 0.0, at_off = 0.0, at_unread = 0.0, at_flat = 0.0;
  run("Square up, the sidewalk 1 cm high", 1.0, 2000.0, by_load, at);
  check(text("wheels down by their legs' loads: %d", by_load), by_load >= 2);
  run("Square up, the sidewalk 1 cm high, no loads read", 1.0, 0.0, by_load_unread, at_unread);
  check_equal("no loads read: none down by it", by_load_unread, 0);
  {
    SettingFor off("Curb.LoadTouchN", 0.0f);
    run("Square up, the sidewalk 1 cm high, LoadTouchN 0", 1.0, 2000.0, by_load_off, at_off);
    check_equal("LoadTouchN 0: none down by it", by_load_off, 0);
  }
  check(text("the first wheel known to be down sooner: at %.2f s, not %.2f (LoadTouchN 0) or %.2f "
             "(no loads read)",
             at, at_off, at_unread),
        at > 0.0 && at < at_off - 0.05 && at < at_unread - 0.05);
  // Where the sidewalk is where it was planned, the surface itself says it first.
  run("Square up, the sidewalk as planned", 0.0, 2000.0, by_load_flat, at_flat);
  check_equal("the sidewalk as planned: none down by its load", by_load_flat, 0);
}

namespace {
/** What is done to a crossing of Curb.Executor.StandsOnTouch: nothing, as it is. */
struct Disturbed {
  double turn_at = -1.0;           /**< sent back this far along the plan (cm) */
  double finish_at = -1.0;         /**< the stick let go this far along it (cm) */
  double false_load_n = 0.0;       /**< a load read of each wheel on its way down... */
  double false_load_seconds = 0.0; /**< ...for so long */
  double jitter_cm = 0.0;          /**< its wheels' heights read so far off, at random */
};
} // namespace

TEST_CASE("Curb.Executor.StandsOnTouch") {
  // Onto a far side higher than it was found, no trace seeing it: each wheel stands where it met
  // it, and the robot as it was. Pressed on to where the ground was found, the first wheels down
  // lift their end of it, and leave the others with less on them.
  // (And with wheels pressed in by next to nothing: what holds one up in the air is not made up for.)
  for (const float preload : {rammp::curb::Tuning().plant_preload, 0.1f}) {
    for (const bool up : {true, false}) {
      for (const char *curb : {"Square", "Oblique30"}) {
        rammp::curb::PlannerInput in = plan_on(plan_scenario(curb, up));
        in.tuning.plant_preload = preload;
        const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
        const std::string what =
            text("%s %s, preload %.1f cm", std::string(curb), up ? "up" : "down", preload);
        if (!check(text("%s planned (%s)", what, s.summary), s.is_valid())) {
          continue;
        }
        // How far off its plan the base is tilted with one or two wheels down on the far side; how
        // much of a wheel's higher ground it is still told of a second after it has come down; how
        // far over the ground a wheel is that counts as standing as another begins to lift; how often
        // the wheels come down; and the least margin.
        double told = 0.0, over_it = 0.0, floats = 0.0, margin = 0.0;
        int downs = 0;
        const auto tilted = [&](double stands, double higher, const Disturbed &by = Disturbed()) {
          const SettingFor setting{"Curb.StandOnTouch", stands};
          rammp::curb::ExecDryRunOptions options;
          options.dt = 1.0 / 60.0;
          options.probes = false;
          options.true_offset_cm = Vec2d(0.0, higher);
          options.load_n_per_cm = 800.0;
          options.false_load_n = by.false_load_n;
          options.false_load_seconds = by.false_load_seconds;
          options.false_load_high = by.false_load_seconds > 1.0; // (as high as it is believed)
          if (by.turn_at > 0.0) {
            options.turn_about_at_cm = {by.turn_at};
          }
          if (by.finish_at > 0.0) {
            options.finish_in_place_at_travel_cm = by.finish_at;
            options.max_seconds = 90.0;
          }
          double most = told = over_it = floats = 0.0;
          downs = 0;
          std::vector<double> down(s.wheels.size(), 0.0);
          std::vector<rammp::curb::WheelState> was(s.wheels.size(),
                                                   rammp::curb::WheelState::PLANTED);
          std::mt19937 random(3);
          std::normal_distribution<double> normal(0.0, 1.0);
          options.mismeasure = [&](rammp::curb::ExecMeasure &m, const Executor &e, double) {
            int over = 0;
            double highest = 0.0;
            bool lifts = false;
            for (int i = 0; i < count(e.get_wheels()); ++i) {
              const rammp::curb::ExecWheel &w = e.get_wheels()[i];
              const bool stands_there = w.plane == 1 && w.state == rammp::curb::WheelState::PLANTED;
              highest = stands_there ? max(highest, w.raw_bottom_cm - higher) : highest;
              lifts |= w.state == rammp::curb::WheelState::LIFTING && w.state != was[i];
              downs += w.state == rammp::curb::WheelState::LOADING && w.state != was[i] ? 1 : 0;
              was[i] = w.state;
              over += w.plane == 1 && w.state != rammp::curb::WheelState::PLANTING ? 1 : 0;
              down[i] = stands_there ? down[i] + options.dt : 0.0;
              told = down[i] > 1.0 && w.on_touch ? max(told, w.touch_off_cm) : told;
            }
            over_it = lifts ? max(over_it, highest) : over_it;
            floats = max(floats, highest);
            for (rammp::curb::ExecLeg &l : m.legs) {
              const double off = by.jitter_cm > 0.0 ? by.jitter_cm * normal(random) : 0.0;
              l.xz[1] += off;
              l.wheel_world[2] += off;
            }
            const rammp::curb::ScheduleSample *at = e.get_plan().sample_at(e.get_s());
            if (at && over >= 1 && over <= 2) {
              most = max(most, max(abs(m.attitude_deg.x() - at->pitch_deg),
                                   abs(m.attitude_deg.y() - at->roll_deg)));
            }
          };
          const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, options);
          check(text("%s, %.1f cm higher%s: done, no fault (%s)", what, higher,
                     by.turn_at > 0.0 ? ", sent back" : "", r.fault_why),
                r.done && !r.faulted);
          margin = r.min_margin_cm;
          return most;
        };
        const double stands = tilted(1.0, 1.0);
        check_equal(text("%s, 1 cm higher: each wheel comes down once", what), downs,
                    count(s.wheels));
        const double presses = tilted(0.0, 1.0);
        check(text("%s, 1 cm higher: tilted by %.2f deg at the most, %.2f pressed on", what, stands,
                   presses),
              stands < presses - 0.1);
        // Their heights read with a jitter of half a millimetre: not taken for the ground giving.
        tilted(1.0, 1.0, {.jitter_cm = 0.05});
        check_equal(text("%s, 1 cm higher, heights that jitter: each wheel comes down once", what),
                    downs, count(s.wheels));
        // Sent back with its first wheels there, it stands on them as it did.
        const double back = tilted(1.0, 1.0, {.turn_at = s.wheels[0].s_loaded + 10.0});
        check(text("%s, 1 cm higher, sent back: tilted by %.2f deg at the most", what, back),
              back < presses - 0.1);
        // Taken to be down by a load read that is not there, still over the ground: it goes on down to
        // it, and no other wheel lifts, nor do the centre wheels walk home, until it has.
        for (const double finish_at : {-1.0, s.wheels.back().s_land}) {
          if (finish_at > 0.0 && std::string(curb) != "Square") {
            continue; // (let go there, at an angle, it waits: it cannot finish in place)
          }
          tilted(1.0, 0.0, {.finish_at = finish_at});
          const double sound = margin;
          for (const double seconds : {0.08, 0.3, 10.0}) {
            tilted(1.0, 0.0,
                   {.finish_at = finish_at, .false_load_n = 400.0, .false_load_seconds = seconds});
            const std::string with = text("%s, a load read for %.2f s that is not there%s", what,
                                          seconds, finish_at > 0.0 ? ", finishing in place" : "");
            check(text("%s: %.2f cm of it left a second later", with, told), told < 0.15);
            check(text("%s: %.2f cm over it, standing", with, floats), floats < 0.3);
            check(text("%s: %.2f cm over the ground as another lifts", with, over_it),
                  over_it < 0.15);
            check(text("%s: margin %.2f cm, %.2f without", with, margin, sound),
                  margin > sound - 1.0);
          }
        }
      }
    }
  }
}

TEST_CASE("Curb.Executor.FalseLoad") {
  // A load read of a wheel that is still in the air on its way down. A jolt (under
  // kLoadTouchSeconds) is not taken for the ground. One that stays is, and is found out as the wheel
  // goes down with its leg (Curb.StandOnTouch). Not so at 0: the wheel is taken for down, the robot
  // does not stand on it, and the dry run says so (its margin).
  int fooled = 0;
  double least = std::numeric_limits<double>::max(),
         least_sound = std::numeric_limits<double>::max(),
         least_believed = std::numeric_limits<double>::max();
  for (const char *name : {"Square", "Oblique30", "ObliqueNeg30"}) {
    for (const bool up : {true, false}) {
      const rammp::curb::PlannerInput in = plan_on(plan_scenario(name, up));
      const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
      if (!check("planned", s.is_valid())) {
        return;
      }
      const auto run = [&](const std::string &what, double seconds, int &by_load) {
        rammp::curb::ExecDryRunOptions options;
        options.load_n_per_cm = 2000.0;
        options.false_load_n = 400.0;
        options.false_load_seconds = seconds;
        const rammp::curb::ExecDryRunResult r =
            exec_disturbed(text("%s %s, %s", name, up ? "up" : "down", what), in, s, options);
        by_load = 0;
        for (const std::string &l : r.log) {
          by_load += mentions(l, "touched down (its leg carrying") ? 1 : 0;
        }
        return r;
      };
      int none = 0, jolted = 0, by = 0;
      const rammp::curb::ExecDryRunResult sound = run("its loads as they are", 0.0, none);
      const rammp::curb::ExecDryRunResult jolt =
          run("each wheel's load jolted on its way down", 0.04, jolted);
      const rammp::curb::ExecDryRunResult False =
          run("a load read of each wheel all its way down", 10.0, by);
      {
        const SettingFor setting{"Curb.StandOnTouch", 0.0};
        int believed = 0;
        least_believed =
            min(least_believed,
                run("a load read of each wheel all its way down, and believed", 10.0, believed)
                    .min_margin_cm);
      }
      check_equal("none down by its load", none, 0);
      check_equal("none by a jolt", jolted, 0);
      check(text("done, no fault (%s)", jolt.fault_why), jolt.done && !jolt.faulted);
      check_equal("a jolt changes nothing", jolt.min_margin_cm, sound.min_margin_cm, 1e-6);
      note(text("margin %.2f cm, with a false load %.2f, %d wheels down by it", sound.min_margin_cm,
                False.min_margin_cm, by));
      fooled += by;
      least = min(least, False.min_margin_cm);
      least_sound = min(least_sound, sound.min_margin_cm);
    }
  }
  {
    // What is no such load: too little of it, one that pulls, one of a robot that reads none; and
    // one from high over the ground is believed only where the ground may be
    // (landing_tolerance_cm).
    const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
    const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
    const auto downs = [&](double load_n, bool high, double load_n_per_cm) {
      rammp::curb::ExecDryRunOptions options;
      options.load_n_per_cm = load_n_per_cm;
      options.false_load_n = load_n;
      options.false_load_seconds = 10.0;
      options.false_load_high = high;
      std::vector<double> over;
      for (const std::string &l :
           exec_disturbed(text("a load of %.0f N read%s", load_n, high ? " all the way down" : ""),
                          in, s, options)
               .log) {
        const int at = mentions(l, "touched down (its leg carrying")
                           ? static_cast<int>(l.find("its bottom "))
                           : kNone;
        if (at != kNone) {
          over.push_back(std::atof(l.c_str() + at + 11));
        }
      }
      return over;
    };
    check_equal("250 N: none down by it", count(downs(250.0, false, 2000.0)), 0);
    check_equal("400 N of pull: none down by it", count(downs(-400.0, false, 2000.0)), 0);
    check_equal("400 N, no loads read: none down by it", count(downs(400.0, false, 0.0)), 0);
    const std::vector<double> high = downs(400.0, true, 2000.0);
    check(text("400 N from the start: %d wheels down by it", count(high)), count(high) >= 3);
    for (const double over : high) {
      check(text("none further up than it may land: %.2f cm", over),
            over <= in.tuning.landing_tolerance_cm + rammp::curb::kTerrainToleranceCm);
    }
  }
  check(text("a load that is not there is believed: %d wheels", fooled), fooled >= 20);
  check(text("and found out: margin %.1f cm, %.1f without", least, least_sound),
        least > 2.0 && least_sound > 2.0);
  check(text("or the robot does not stand on those: %.1f cm", least_believed),
        least_believed < 0.0);
}

TEST_CASE("Curb.Executor.LoadedBias") {
  // The sidewalk 1 cm higher than planned and no traces to say so. The first axle down on it,
  // carrying, says where it is (Curb.BiasLoadedWheels): the next is set down there, and is not
  // pressed on towards a surface 1 cm under it, which lifts the robot off its other wheels.
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
  if (!check("planned", s.is_valid())) {
    return;
  }
  // How high over the surface as then known each wheel was when it was down.
  const auto run = [&](const std::string &what, double load_n_per_cm = 2000.0) {
    rammp::curb::ExecDryRunOptions options;
    options.probes = false;
    options.true_offset_cm = Vec2d(0.0, 1.0);
    options.load_n_per_cm = load_n_per_cm;
    const rammp::curb::ExecDryRunResult r = exec_disturbed(what, in, s, options);
    check(text("%s: done, no fault (%s)", what, r.fault_why), r.done && !r.faulted);
    std::vector<double> over;
    for (const std::string &l : r.log) {
      const int at =
          mentions(l, "touched down (") ? static_cast<int>(l.find("its bottom ")) : kNone;
      if (at != kNone) {
        over.push_back(std::atof(l.c_str() + at + 11));
      }
    }
    return over;
  };
  const std::vector<double> over = run("Square up, the sidewalk 1 cm high");
  const std::vector<double> over_unread =
      run("Square up, the sidewalk 1 cm high, no loads read", 0.0);
  SettingFor off("Curb.BiasLoadedWheels", 0.0f);
  const std::vector<double> over_off = run("Square up, the sidewalk 1 cm high, BiasLoadedWheels 0");
  if (check("six wheels down", count(over) == 6 && count(over_off) == 6)) {
    check(text("the first axle finds it high: %+.2f, %+.2f cm", over[0], over[1]),
          over[0] > 0.7 && over[1] > 0.5);
    check(text("the second is set down on it: %+.2f, %+.2f cm", over[2], over[3]),
          max(over[2], over[3]) < 0.4);
    check(text("BiasLoadedWheels 0: the second finds it high too: %+.2f, %+.2f cm", over_off[2],
               over_off[3]),
          min(over_off[2], over_off[3]) > 0.5);
    check("no loads read: so it does, two wheels that may both float say nothing",
          count(over_unread) == 6 && min(over_unread[2], over_unread[3]) > 0.5);
  }
}

TEST_CASE("Curb.Executor.BiasOnBump") {
  // A ridge across the sidewalk, as high as a surface may be off, and the first axle standing on
  // it, carrying, as the next is set down beside it. The traces find the surface where it is and
  // the wheels on something: the next are set down on the surface, and are not taken for down over
  // it.
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
  if (!check("planned", s.is_valid())) {
    return;
  }
  double least = std::numeric_limits<double>::max();
  for (const double past : {42.0, 45.0, 48.0}) {
    rammp::curb::ExecDryRunOptions options;
    options.load_n_per_cm = 2000.0;
    options.ridge_height_cm = 1.4;
    options.ridge_width_cm = 20.0;
    options.ridge_past_edge_cm = past;
    const rammp::curb::ExecDryRunResult r =
        exec_disturbed(text("Square up, a ridge %.0f cm past the edge", past), in, s, options);
    check(text("done, no fault (%s)", r.fault_why), r.done && !r.faulted);
    least = min(least, r.min_margin_cm);
  }
  check(text("it stands on its wheels all the way: %.2f cm", least), least > 2.0);
}

TEST_CASE("Curb.Executor.Ridge") {
  // A ridge 2.5 cm high and 4 cm wide across the sidewalk, 25 cm past the edge -- more than
  // terrain_mismatch_cm on a surface planned flat: the crossing either makes it or faults naming
  // it, never meeting it with a wheel in the air or falling.
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
  if (!check("planned", s.is_valid())) {
    return;
  }
  rammp::curb::ExecDryRunOptions options;
  options.ridge_height_cm = 2.5;
  options.ridge_past_edge_cm = 25.0;
  options.ridge_width_cm = 4.0;
  const rammp::curb::ExecDryRunResult r =
      exec_disturbed("Square up, a ridge past the edge", in, s, options);
  check(text("done, or faulted on the terrain (%s)", r.fault_why),
        r.done || (r.faulted && mentions(r.fault_why, "terrain not as detected")));
  if (r.faulted) {
    expect_clean_fault("a ridge", r, "terrain not as detected", in.tuning);
  }
}

TEST_CASE("Curb.Executor.LandingChecks") {
  // The landing check, with the traces ahead blind (the terrain monitor sees nothing ahead to stop
  // for): a front wheel set down on a sidewalk 2.2 cm higher than planned is stopped by it more
  // than landing_tolerance_cm above where it was to land -- a fault, naming it, and, halted, both
  // front legs held where they met the sidewalk, their commands no more than kPlantProbeCm under
  // where their legs stood then (the faulting one at once, the other once the halt sees it
  // pressing) rather than sent on down to where the plan has the surface (2.2 cm deeper: jacking
  // the robot up on them); one coming down where a pit 3 cm deep begins just past its window finds
  // no ground there (the trace under it) -- lifted clear again, a fault, naming it. With
  // landing_tolerance_cm raised to 2.5, a sidewalk 2.0 cm high is within it: touched down, not left
  // pressing on until its plant's timeout.
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
  if (!check("planned", s.is_valid())) {
    return;
  }
  {
    rammp::curb::ExecDryRunOptions options;
    options.probes = false;
    options.true_offset_cm = Vec2d(0.0, 2.2);
    const std::string what = "Square up, the sidewalk 2.2 cm high, no traces";
    const rammp::curb::ExecDryRunResult r = exec_disturbed(what, in, s, options);
    expect_clean_fault(what, r, "above where it was to land", in.tuning);
    check(text("%s: a front wheel named", what), mentions(r.fault_why, "front_"));
    if (check_equal(text("%s: a hold for every wheel", what), count(r.halt_held_press_cm),
                    count(in.legs))) {
      for (const int leg : {kPlanFl, kPlanFr}) {
        check(text("%s: '%s' held where it met the sidewalk, its command %.2f cm under its leg "
                   "then (at most %.2f)",
                   what, in.legs[leg].name, r.halt_held_press_cm[leg], rammp::curb::kPlantProbeCm),
              r.halt_held_press_cm[leg] >= 0.0 &&
                  r.halt_held_press_cm[leg] <= rammp::curb::kPlantProbeCm + 1e-3);
      }
    }
  }
  {
    rammp::curb::PlannerInput wide = in;
    wide.tuning.landing_tolerance_cm = 2.5f;
    rammp::curb::ExecDryRunOptions options;
    options.probes = false;
    options.true_offset_cm = Vec2d(0.0, 2.0);
    const std::string what =
        "Square up, the sidewalk 2.0 cm high, no traces, LandingToleranceCm 2.5";
    const rammp::curb::ExecDryRunResult r = exec_disturbed(what, wide, s, options);
    int down = 0;
    for (const std::string &l : r.log) {
      down += mentions(l, "front_") && mentions(l, "touched down") ? 1 : 0;
    }
    check(text("%s: the front wheels touched down (%d)", what, down), down >= 2);
    check_not(text("%s: no landing left to its timeout (%s)", what, r.fault_why),
              mentions(r.fault_why, "did not touch down"));
  }
  {
    rammp::curb::ExecDryRunOptions options;
    options.probe_ahead = false;
    options.ridge_height_cm = -3.0;
    options.ridge_past_edge_cm = s.wheels[kPlanFl].d_down + 1.0;
    options.ridge_width_cm = 30.0;
    const std::string what = "Square up, a pit where the fronts land, traces under the wheels only";
    const rammp::curb::ExecDryRunResult r = exec_disturbed(what, in, s, options);
    expect_clean_fault(what, r, "found no ground where it was to land", in.tuning);
    bool lifted = false;
    for (const std::string &l : r.log) {
      lifted = lifted || mentions(l, "lifted clear again");
    }
    check(text("%s: the wheel lifted clear again", what), lifted);
  }
}

TEST_CASE("Curb.Executor.AttitudeFault") {
  // The base measured off its planned attitude half-way through the crossing (a slip the model does
  // not have), which the attitude loop -- at most max_attitude_correction_deg (3) -- cannot take
  // out: 8 deg, still over attitude_fault_deg after it -- a fault within half a second, the robot
  // braked to rest; 3.5 deg, over half of it until the loop has taken it out -- the robot slowed to
  // half the plan's speed meanwhile, the crossing made.
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
  if (!check("planned", s.is_valid())) {
    return;
  }
  const rammp::curb::ExecDryRunResult nominal = rammp::curb::exec_dry_run(in, s);
  if (!check("the crossing undisturbed is made", nominal.done)) {
    return;
  }
  const double at = 0.5 * nominal.seconds;
  {
    rammp::curb::ExecDryRunOptions options;
    options.kick_at_seconds = at;
    options.kick_deg = Vec2d(8.0, 0.0);
    const std::string what = "Square up, 8 deg off its attitude";
    const rammp::curb::ExecDryRunResult r = exec_disturbed(what, in, s, options);
    expect_clean_fault(what, r, "off its planned attitude", in.tuning, 10.0);
    check(text("%s: within half a second (%.2f s after)", what, r.fault_at - at),
          r.fault_at - at <= 0.5);
  }
  {
    rammp::curb::ExecDryRunOptions options;
    options.kick_at_seconds = at;
    options.kick_deg = Vec2d(0.0, 3.5);
    const std::string what = "Square up, 3.5 deg off its attitude";
    const rammp::curb::ExecDryRunResult r = exec_disturbed(what, in, s, options);
    check(text("%s: done, no fault (%s)", what, r.fault_why), r.done && !r.faulted);
    check(text("%s: slowed for it (%d ticks)", what, r.counts.attitude_slow_ticks),
          r.counts.attitude_slow_ticks > 0);
  }
}

TEST_CASE("Curb.Executor.HaltBrakes") {
  // Halted (an abort) at points through the crossing, up and down: the robot braked to rest at
  // Deceleration -- not snapped, and never harder than twice it -- no wheel on the ground in its
  // window, none into the terrain, upright; not a fault.
  for (const bool up : {true, false}) {
    const rammp::curb::PlannerInput in = plan_on(plan_scenario("Oblique30", up));
    const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
    if (!check("planned", s.is_valid())) {
      continue;
    }
    const rammp::curb::ExecDryRunResult nominal = rammp::curb::exec_dry_run(in, s);
    for (const double share : {0.3, 0.5, 0.7}) {
      const std::string what =
          text("Oblique30 %s, halted %.0f %% through", up ? "up" : "down", 100.0 * share);
      rammp::curb::ExecDryRunOptions options;
      options.halt_at_seconds = share * nominal.seconds;
      const rammp::curb::ExecDryRunResult r = exec_disturbed(what, in, s, options);
      check(text("%s: halted, at rest, no fault", what),
            r.halted && r.stopped && !r.faulted && r.final_speed_cm_s < 0.5);
      check(text("%s: braked at most twice Deceleration (%.0f cm/s^2)", what, r.halt_braking_cm_s2),
            r.halt_braking_cm_s2 <= 2.0 * in.tuning.deceleration + 1.0);
      check(text("%s: upright (%.2f deg)", what, r.halted_inclination_deg),
            r.halted_inclination_deg < 5.0);
    }
  }
  // Halted as it begins, rolling in, before the executor's first tick has worked out a braking cap:
  // braked at Deceleration, not at twice it -- no cap is taken to be under the command where none
  // has been worked out (the robot is 60 cm and more short of its first wheel's window).
  {
    rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
    in.entry_speed_cm_s = 20.0;
    const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
    if (check("planned rolling in", s.is_valid())) {
      const std::string what = "Square up, rolling in at 20 cm/s, halted at once";
      rammp::curb::ExecDryRunOptions options;
      options.halt_at_seconds = 0.0;
      const rammp::curb::ExecDryRunResult r = exec_disturbed(what, in, s, options);
      check(text("%s: halted, at rest, no fault", what),
            r.halted && r.stopped && !r.faulted && r.final_speed_cm_s < 0.5);
      check(text("%s: braked at Deceleration, not twice it (%.0f cm/s^2 of %.0f)", what,
                 r.halt_braking_cm_s2, static_cast<double>(in.tuning.deceleration)),
            r.halt_braking_cm_s2 > 0.0 &&
                r.halt_braking_cm_s2 <= static_cast<double>(in.tuning.deceleration) + 1.0);
    }
  }
}

TEST_CASE("Curb.Executor.PlantOnHold") {
  // Halted just after the front corners have begun to lift, short of their windows: with
  // plant_on_hold they are set down again on the road (the robot then standing on every wheel) --
  // on it when the halt is over, not left in the air where they were as the robot came to rest;
  // without it they stay up where they are. (With the chassis rising under each lift: risen early,
  // a halt as the fronts lift leaves them short of the road by the rise -- the executor does not
  // yet lower the chassis for a plant on hold.)
  const ScopedRiseEarlyOff rise_under_the_lifts;
  rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
  if (!check("planned", s.is_valid())) {
    return;
  }
  for (const bool plant : {true, false}) {
    in.tuning.plant_on_hold = plant;
    const std::string what =
        text("Square up, halted as the fronts lift, bPlantOnHold %d", plant ? 1 : 0);
    rammp::curb::ExecDryRunOptions options;
    options.halt_at_travel_cm =
        max(s.wheels[kPlanFl].s_lift_start, s.wheels[kPlanFr].s_lift_start) + 3.0;
    const rammp::curb::ExecDryRunResult r = exec_disturbed(what, in, s, options);
    bool set_down = false;
    for (const std::string &l : r.log) {
      set_down = set_down ||
                 (mentions(l, "front_") && mentions(l, "set down on hold over the near surface"));
    }
    check(text("%s: halted at rest", what), r.halted && r.stopped && !r.faulted);
    check_equal(text("%s: a front corner set down on hold", what), set_down, plant);
    if (count(r.final_bottom_cm) == count(in.legs)) {
      const double highest = max(r.final_bottom_cm[kPlanFl], r.final_bottom_cm[kPlanFr]);
      if (plant) {
        check(text("%s: the front corners on the road when the halt is over (bottoms %+.2f / %+.2f "
                   "cm)",
                   what, r.final_bottom_cm[kPlanFl], r.final_bottom_cm[kPlanFr]),
              highest <= rammp::curb::kTouchCm);
      } else {
        check(text("%s: a front corner still up (bottoms %+.2f / %+.2f cm)", what,
                   r.final_bottom_cm[kPlanFl], r.final_bottom_cm[kPlanFr]),
              highest > rammp::curb::kTouchCm);
      }
    }
  }
  {
    // Standing in a drive stance with the front corners 6 cm up, halted at once: the robot is at
    // rest long before the corners are down. The halt is over only once they are on the road where
    // they were sent -- not as the robot came to rest, which would leave them where their commands
    // then were, in the air. (The base settles 1.1 deg nose up on the first tick; the corners'
    // targets follow the road under them.)
    rammp::curb::PlannerInput up = fronts_up(plan_on(plan_scenario("Square", true)), 6.0);
    const rammp::curb::CurbSchedule su = rammp::curb::plan_crossing(up);
    if (check("planned with the front corners up", su.is_valid())) {
      up.tuning.plant_on_hold = true;
      const std::string what =
          "Square up, the front corners 6 cm up, halted at once, bPlantOnHold 1";
      rammp::curb::ExecDryRunOptions options;
      options.halt_at_seconds = 0.0;
      const rammp::curb::ExecDryRunResult r = exec_disturbed(what, up, su, options);
      check(text("%s: halted at rest", what), r.halted && r.stopped && !r.faulted);
      if (check_equal(text("%s: a bottom for every wheel", what), count(r.final_bottom_cm),
                      count(up.legs))) {
        check(text("%s: the front corners on the road (bottoms %+.2f / %+.2f cm)", what,
                   r.final_bottom_cm[kPlanFl], r.final_bottom_cm[kPlanFr]),
              max(r.final_bottom_cm[kPlanFl], r.final_bottom_cm[kPlanFr]) <= rammp::curb::kTouchCm);
      }
    }
  }
}

TEST_CASE("Curb.Executor.PredictedLiftMargin") {
  // The live lift permit's look ahead: a centre wheel lifting on the plan's position, the wheels
  // the plan has up then up, nothing late -- the plan's own sets, nothing to check. With its own
  // side's front corner still up past where the plan has it down -- a same-side corner and centre
  // off the ground together -- the plan's poses over its lift stand under min_stability_margin, and
  // it may not lift.
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
  if (!check("planned", s.is_valid())) {
    return;
  }
  rammp::curb::PlannerInput at_plan = in;
  rammp::curb::at_plan_origin(at_plan, s);
  const rammp::curb::PlanModel m(at_plan);
  const rammp::curb::WheelPlan &c = s.wheels[kPlanCl];
  check(text("the left centre lifts after the left front has taken load (%.1f, %.1f)",
             c.s_lift_start, s.wheels[kPlanFl].s_loaded),
        c.s_lift_start >= s.wheels[kPlanFl].s_loaded);
  double at = 0.0;
  const double never = -std::numeric_limits<double>::max();
  std::vector<double> up_until;
  up_until.assign(6, never);
  const double none =
      rammp::curb::predicted_lift_margin(m, s, kPlanCl, c.s_lift_start, up_until, at);
  check_equal("on the plan's position, nothing late: nothing to check", none,
              std::numeric_limits<double>::max());
  up_until[kPlanFl] = c.s_lift_start + 20.0;
  const double late =
      rammp::curb::predicted_lift_margin(m, s, kPlanCl, c.s_lift_start, up_until, at);
  check(text("the left front up 20 cm more: %.2f cm at %.0f cm, under MinStabilityMargin %.1f",
             late, at, in.tuning.min_stability_margin),
        late < in.tuning.min_stability_margin && at < c.s_lift_start + 20.0);
  up_until[kPlanFl] = c.s_lift_start - 1.0;
  const double down =
      rammp::curb::predicted_lift_margin(m, s, kPlanCl, c.s_lift_start, up_until, at);
  check_equal("the left front down before the lift begins: nothing to check", down,
              std::numeric_limits<double>::max());

  // A plan that lifts the left rear the moment the left centre has taken load: from the left
  // centre's own lift position (either sample parity), nothing late, the sets are the plan's own up
  // to its landing -- the sample where it has taken load and the rear is up is not one with it up.
  rammp::curb::CurbSchedule tight = s;
  for (rammp::curb::ScheduleSample &sm : tight.samples) {
    if (sm.s >= c.s_loaded && sm.s < c.s_loaded + 10.0) {
      sm.airborne_mask |= 1u << kPlanRl;
    }
  }
  up_until[kPlanFl] = never;
  for (const double off : {0.0, tight.sample_cm}) {
    const double next =
        rammp::curb::predicted_lift_margin(m, tight, kPlanCl, c.s_lift_start + off, up_until, at);
    check_equal(
        text("the left rear lifting as the left centre takes load (from %.1f): nothing to check",
             c.s_lift_start + off),
        next, std::numeric_limits<double>::max());
  }
}

// The per-wheel gait is the default: a tuning left alone crosses wheel by
// wheel.
TEST_CASE("Curb.Planner.DefaultGaitPerWheel") {
  check_equal("the tuning's default gait is per wheel", Tuning().gait, Gait::PER_WHEEL);
}

TEST_CASE("Curb.Executor.SeatServesBlockedLift") {
  // A seat whose platform sags nose-up under its load stands the rider's mass aft of where the plan
  // has it, and a corner's lift that is due with the seat forward is refused on the margin the
  // robot would stand with. Left to its plan (Curb.SeatServesBlockedLift 0) the seat goes on back
  // aft with the travel -- the plan has the wheel up by then -- while the robot creeps to the
  // wheel's deadline and rests there, where nothing changes any more. Sent for the blocked lift (1,
  // the default) the seat brings the mass over the wheels that will carry it until the lift may
  // begin, and the crossing is made.
  AnySetting *serve = AnySetting::find("Curb.SeatServesBlockedLift");
  if (!check_there("Curb.SeatServesBlockedLift", serve)) {
    return;
  }
  const int serve_was = static_cast<int>(serve->number());
  const OnExit at_end6([&] { serve->set_number(serve_was); });
  rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  in.tuning.leg_speed = 60.0f;
  in.tuning.leg_acceleration = 800.0f;
  in.tuning.center_shift_speed = 45.0f;
  rammp::curb::ModelSeat &seat = in.model.seat;
  seat.has = true;
  seat.zero_pivot = Vec2d(0.0, 30.0);
  seat.mechanism_mass_kg = 5.0;
  seat.payload_mass_kg = 40.0;
  seat.payload_offset = Vec2d(0.0, 40.0);
  seat.height_cm = 40.0;
  seat.x_range = Vec2d(-20.0, 27.0);
  seat.shift_speed_cm_s = 30.0;
  const rammp::curb::CurbSchedule s = plan_and_log(in, "Square up, seated");
  if (!check(text("planned (%s)", s.summary), s.is_valid()) ||
      !check("its seat planned", s.seat_planned)) {
    return;
  }
  const auto run = [&](int on, double pitch_off_deg) {
    serve->set_number(on);
    rammp::curb::ExecDryRunOptions options;
    options.seat_pitch_off_deg = pitch_off_deg;
    options.max_seconds = 30.0;
    return rammp::curb::exec_dry_run(in, s, options);
  };
  const auto served = [](const rammp::curb::ExecDryRunResult &r) {
    return any_of(r.log, [](const std::string &l) { return mentions(l, "for a blocked lift"); });
  };
  // As planned (no sag): nothing blocked on the margin, nothing for the seat
  // to serve, and the two runs are the same run.
  {
    const rammp::curb::ExecDryRunResult off = run(0, 0.0), on = run(1, 0.0);
    check("no sag: crossed either way", off.done && on.done);
    check_not("no sag: the seat never left its plan", served(on));
    check_equal("no sag: the same run", on.seconds, off.seconds);
  }
  // The more it sags the longer the lift waits: served, the crossing is made wherever it is made
  // left to its plan and takes no longer, and at the deepest sags it is the quicker (or the only
  // one made).
  bool shown = false;
  for (const double deg : {10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0}) {
    const rammp::curb::ExecDryRunResult off = run(0, deg), on = run(1, deg);
    note(text("platform %.0f deg nose-up: left to its plan %s in %.2f s (%d lifts blocked, %d "
              "holds, least margin %.2f cm); served %s in %.2f s (%d lifts blocked, %d holds, "
              "least margin %.2f cm)%s",
              deg, off.done ? "crossed" : "did not cross", off.seconds, off.counts.lifts_blocked,
              off.counts.holds, off.min_margin_cm, on.done ? "crossed" : "did not cross",
              on.seconds, on.counts.lifts_blocked, on.counts.holds, on.min_margin_cm,
              served(on) ? "; the seat sent for a blocked lift" : ""));
    check(text("%.0f deg: served, it crosses wherever it crossed left to its plan", deg),
          on.done || !off.done);
    if (off.counts.lifts_blocked > 0 || !off.done) {
      check(text("%.0f deg: a lift blocked on the margin, the seat sent for it", deg), served(on));
    }
    if (on.done) {
      check_not(text("%.0f deg: served, no fault (%s)", deg, on.fault_why), on.faulted);
      check_equal(text("%.0f deg: served, no wheel on the ground inside its window", deg),
                  on.keep_off_violations, 0);
    }
    if (on.done && off.done) {
      check(text("%.0f deg: served, no longer (%.2f s against %.2f)", deg, on.seconds, off.seconds),
            on.seconds <= off.seconds + 0.03);
    }
    shown = shown || (on.done && (!off.done || on.seconds <= off.seconds - 0.1));
  }
  check("a sag at which the seat sent for the blocked lift makes the crossing quicker, or makes it "
        "at all",
        shown);
}

TEST_CASE("Curb.Executor.SeatServeStays") {
  // A seat that is to stay where it is (sent for a blocked lift with nowhere better to go, or at
  // the margin the lift goes on at) is sent toward where it comes to rest from the rate it has
  // (seat_rest_at), so the executor's easing brings it to rest: its command's speed never changes
  // by more than the easing's a tick, it never turns back, and it stops within a tick's travel of
  // where a steady slowing from that rate would.
  const double accel = 60.0, dt = 0.0625, shift_rate = 30.0;
  for (const double rate0 : {30.0, 12.0, -20.0, 2.0}) {
    double x = 5.0, rate = rate0;
    double most_change = 0.0;
    bool turned = false;
    int ticks = 0;
    for (; ticks < 200 && rate != 0.0; ++ticks) {
      // (The executor's easing toward what the seat is sent to.)
      const double want = rammp::curb::seat_rest_at(x, rate, accel, dt);
      const double togo = want - x;
      const double goal = sign(togo) * min(shift_rate, sqrt(2.0 * accel * abs(togo)));
      const double eased = rate + clamp(goal - rate, -accel * dt, accel * dt);
      const double next =
          eased * togo >= 0.0 && abs(eased * dt) >= abs(togo) ? want : x + eased * dt;
      const double new_rate = (next - x) / dt;
      most_change = max(most_change, abs(new_rate - rate));
      turned |= new_rate * rate0 < -1e-9;
      x = next;
      rate = new_rate;
    }
    const double steady = 5.0 + sign(rate0) * rate0 * rate0 / (2.0 * accel);
    check(text("from %+.0f cm/s: at rest (after %d ticks)", rate0, ticks), rate == 0.0);
    check(text("from %+.0f cm/s: its speed changed by %.2f cm/s a tick at most (the easing's %.2f)",
               rate0, most_change, accel * dt),
          most_change <= accel * dt + 1e-9);
    check_not(text("from %+.0f cm/s: never turned back", rate0), turned);
    check(text("from %+.0f cm/s: stopped at %+.2f cm, a steady slowing's %+.2f", rate0, x, steady),
          abs(x - steady) <= abs(rate0) * dt + 1e-9);
  }
  // Without an easing it stays where it is.
  check_equal("no easing: where it is", rammp::curb::seat_rest_at(5.0, 30.0, 0.0, dt), 5.0);
  check_equal("no tick: where it is", rammp::curb::seat_rest_at(5.0, 30.0, accel, 0.0), 5.0);
  check_equal("at rest: where it is", rammp::curb::seat_rest_at(5.0, 0.0, accel, dt), 5.0);

  // Where the seat is sent for a blocked lift (seat_serve_move), on margins that rise 0.5 cm per cm
  // forward from 1.0 where the seat is, the lift's floor at 3.0 and a reach of -20..27 cm.
  {
    const Vec2d reach(-20.0, 27.0);
    const auto rising = [](double d) { return 1.0 + 0.5 * d; };
    const auto falling = [](double d) { return 1.0 - 0.5 * d; };
    const auto flat = [](double) { return 1.0; };
    check_equal("the least whole probe that reaches the floor",
                rammp::curb::seat_serve_move(0.0, reach, 3.0, 1.0, rising), 4.0, 1e-9);
    check_equal("aft where aft raises it",
                rammp::curb::seat_serve_move(0.0, reach, 3.0, 1.0, falling), -4.0, 1e-9);
    check_equal("nowhere better: no move", rammp::curb::seat_serve_move(0.0, reach, 3.0, 1.0, flat),
                0.0, 0.0);
    // The floor out of reach: the best there is, the end of the reach.
    check_equal("the floor out of reach: to the end",
                rammp::curb::seat_serve_move(24.5, reach, 3.0, 1.0, rising), 2.5, 1e-9);
    // Within a probe of the end: that end is still somewhere to go (a probe of a whole centimetre
    // from there fell outside the reach, and the seat was told it had nowhere better).
    check_equal("0.4 cm from the forward end: to the end",
                rammp::curb::seat_serve_move(26.6, reach, 3.0, 1.0, rising), 0.4, 1e-9);
    check_equal("0.4 cm from the aft end: to the end",
                rammp::curb::seat_serve_move(-19.6, reach, 3.0, 1.0, falling), -0.4, 1e-9);
    check_equal("at the end, the margin better past it: no move",
                rammp::curb::seat_serve_move(27.0, reach, 3.0, 1.0, rising), 0.0, 0.0);
  }

  // And in a crossing (the sagging seat of SeatServesBlockedLift, eased): the seat is sent for a
  // blocked lift once for each lift blocked and handed back to its plan once -- not back and forth
  // from tick to tick, as it was before the serve kept it where the lift goes on.
  AnySetting *serve = AnySetting::find("Curb.SeatServesBlockedLift");
  if (!check_there("Curb.SeatServesBlockedLift", serve)) {
    return;
  }
  const int serve_was = static_cast<int>(serve->number());
  const OnExit at_end7([&] { serve->set_number(serve_was); });
  serve->set_number(1);
  rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  in.tuning.leg_speed = 60.0f;
  in.tuning.leg_acceleration = 800.0f;
  in.tuning.center_shift_speed = 45.0f;
  rammp::curb::ModelSeat &seat = in.model.seat;
  seat.has = true;
  seat.zero_pivot = Vec2d(0.0, 30.0);
  seat.mechanism_mass_kg = 5.0;
  seat.payload_mass_kg = 40.0;
  seat.payload_offset = Vec2d(0.0, 40.0);
  seat.height_cm = 40.0;
  seat.x_range = Vec2d(-20.0, 27.0);
  seat.shift_speed_cm_s = 30.0;
  seat.shift_accel_cm_s2 = 60.0;
  const rammp::curb::CurbSchedule s = plan_and_log(in, "Square up, seated, eased");
  if (!check(text("planned (%s)", s.summary), s.is_valid()) ||
      !check("its seat planned", s.seat_planned)) {
    return;
  }
  bool served = false;
  for (const double deg : {20.0, 30.0, 40.0}) {
    rammp::curb::ExecDryRunOptions options;
    options.seat_pitch_off_deg = deg;
    options.max_seconds = 30.0;
    const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, options);
    int sent = 0, back = 0;
    for (const std::string &l : r.log) {
      sent += mentions(l, "for a blocked lift") ? 1 : 0;
      back += mentions(l, "seat back on its plan") ? 1 : 0;
    }
    note(text("platform %.0f deg nose-up, eased: %s in %.2f s; the seat sent for a blocked lift %d "
              "times, back on its plan %d times, %d lifts blocked",
              deg, r.done ? "crossed" : "did not cross", r.seconds, sent, back,
              r.counts.lifts_blocked));
    served |= sent > 0;
    check(text("%.0f deg: sent for a blocked lift once for each lift blocked at most (%d for %d)",
               deg, sent, r.counts.lifts_blocked),
          sent <= max(1, r.counts.lifts_blocked));
    check(text("%.0f deg: each time handed back once (%d back for %d sent)", deg, back, sent),
          back <= sent && back >= sent - 1);
    if (r.done) {
      check_not(text("%.0f deg: no fault (%s)", deg, r.fault_why), r.faulted);
    }
  }
  check("a sag at which the seat was sent for a blocked lift", served);
}

TEST_CASE("Curb.Planner.SeatHome") {
  // Where the seat is free, among the fore/afts that keep the pose well enough the one nearest home
  // wins, and home follows the crossing: the aft end of the reach until a wheel stands on the far
  // side, the forward end while some do and others are still to come, the aft end again once every
  // wheel is across (the outdoor stance's seat). On level ground with a light seat every fore/aft
  // keeps the pose, so the seat sits at home. That is without the centre hand-off
  // (Curb.ClimbCentreHandOff 0); with it (the default), home is the aft end throughout -- the seat
  // goes forward only as far as a pose needs.
  std::optional<SettingFor> no_hand_off;
  no_hand_off.emplace("Curb.ClimbCentreHandOff", 0);
  rammp::curb::PlannerInput in = plan_on(plan_terrain(0.0, 0.0));
  rammp::curb::ModelSeat &seat = in.model.seat;
  seat.has = true;
  seat.zero_pivot = Vec2d(16.5, 30.0);
  seat.mechanism_mass_kg = 2.0;
  seat.payload_mass_kg = 3.0;
  seat.payload_offset = Vec2d(0.0, 40.0);
  seat.height_cm = 40.0;
  seat.x_range = Vec2d(-20.0, 27.0);
  seat.shift_speed_cm_s = 30.0;
  const rammp::curb::PlanModel m(in);
  auto seat_at = [&](std::uint32_t on_far) {
    rammp::curb::InstantQuery q;
    q.s = 0.0;
    q.on_far = on_far;
    return m.evaluate(q, kPlanStandCm).seat_x;
  };
  const std::uint32_t fronts = (1u << kPlanFl) | (1u << kPlanFr);
  const std::uint32_t all = (1u << 6) - 1u;
  check_equal("no wheel across: the aft end of the reach", seat_at(0u), -20.0, 1e-6);
  check_equal("the fronts across: the forward end", seat_at(fronts), 27.0, 1e-6);
  check_equal("the fronts and centres across: still the forward end",
              seat_at(fronts | (1u << kPlanCl) | (1u << kPlanCr)), 27.0, 1e-6);
  check_equal("every wheel across: the aft end again", seat_at(all), -20.0, 1e-6);
  // The rears landing on the far side but not yet loaded: not across, so
  // the seat stays at the forward end for them.
  {
    rammp::curb::InstantQuery q;
    q.s = 0.0;
    q.airborne = (1u << kPlanRl) | (1u << kPlanRr);
    q.touching = q.airborne;
    q.on_far = all;
    check_equal("the rears landing: still the forward end", m.evaluate(q, kPlanStandCm).seat_x,
                27.0, 1e-6);
  }
  // Held somewhere: there, whatever the crossing's phase.
  rammp::curb::InstantQuery q;
  q.s = 0.0;
  q.seat_x = 5.0;
  check_equal("held at 5: at 5", m.evaluate(q, kPlanStandCm).seat_x, 5.0, 1e-6);
  // With the hand-off: the aft end in every phase (every fore/aft keeps the
  // pose here).
  no_hand_off.reset();
  SettingFor hand_off("Curb.ClimbCentreHandOff", 1);
  const rammp::curb::PlanModel mh(in);
  auto seat_at_h = [&](std::uint32_t on_far) {
    rammp::curb::InstantQuery qh;
    qh.s = 0.0;
    qh.on_far = on_far;
    return mh.evaluate(qh, kPlanStandCm).seat_x;
  };
  check_equal("hand-off: no wheel across, the aft end", seat_at_h(0u), -20.0, 1e-6);
  check_equal("hand-off: the fronts across, still the aft end", seat_at_h(fronts), -20.0, 1e-6);
  check_equal("hand-off: every wheel across, the aft end", seat_at_h(all), -20.0, 1e-6);
}

TEST_CASE("Curb.Planner.EasedLiftsWaitForTheSeat") {
  // A lift is eased earlier only where the robot stands with the seat where
  // it can be by then -- following the plan's seat no faster than it shifts
  // -- not where the instant would put it. The plain plan does not depend on
  // the seat's speed, so square on (every lift waiting on the landing before
  // it) a slow seat's lifts begin no earlier than an instant one's; at an
  // angle the lifts ease into one another's room, and only the plans are
  // checked. (A seated crossing's dry run: Curb.Planner.
  // SeatReturnInHandBack.) Without the centre hand-off: with it the plan
  // kept -- which walk, held or not -- weighs the seat's speed. And a seat so slow that no plan
  // gives it the time to be where the robot stands with it: refused, saying so.
  SettingFor no_hand_off("Curb.ClimbCentreHandOff", 0);
  for (const char *id : {"Square", "Oblique30"}) {
    rammp::curb::PlannerInput in = plan_on(plan_scenario(id, true));
    in.tuning.leg_speed = 60.0f;
    in.tuning.leg_acceleration = 800.0f;
    in.tuning.lift_ease_seconds = 3.0f;
    rammp::curb::ModelSeat &seat = in.model.seat;
    seat.has = true;
    seat.zero_pivot = Vec2d(0.0, 30.0);
    seat.mechanism_mass_kg = 5.0;
    seat.payload_mass_kg = 40.0;
    seat.payload_offset = Vec2d(0.0, 40.0);
    seat.height_cm = 40.0;
    seat.x_range = Vec2d(-20.0, 27.0);
    rammp::curb::CurbSchedule plans[2];
    const double speeds[2] = {1000.0, 20.0};
    for (int j = 0; j < 2; ++j) {
      seat.shift_speed_cm_s = speeds[j];
      const std::string what = text("%s up, the seat at %.0f cm/s", id, speeds[j]);
      plans[j] = plan_and_log(in, what);
      if (!check(text("%s: planned (%s)", what, plans[j].summary), plans[j].is_valid())) {
        continue;
      }
      plan_check_wheels(plans[j], what);
      plan_check_samples(in, plans[j], what);
    }
    if (!plans[0].is_valid() || !plans[1].is_valid()) {
      continue;
    }
    int later = 0;
    for (int i = 0; i < count(plans[0].wheels); ++i) {
      const rammp::curb::WheelPlan &fast = plans[0].wheels[i];
      const rammp::curb::WheelPlan &slow = plans[1].wheels[i];
      if (fast.held_from_start || slow.held_from_start) {
        continue;
      }
      if (std::string_view(id) == "Square") {
        check(text("%s: %s lifts no earlier with the slow seat (%.1f against %.1f)", id,
                   plan_leg_name[i], slow.s_lift_start, fast.s_lift_start),
              slow.s_lift_start >= fast.s_lift_start - 1.0);
      }
      later += slow.s_lift_start > fast.s_lift_start + 1.0 ? 1 : 0;
    }
    note(text("%s: %d lifts begin later with the slow seat", id, later));
    if (std::string_view(id) == "Oblique30") {
      seat.shift_speed_cm_s = 5.0;
      const rammp::curb::CurbSchedule none = rammp::curb::plan_crossing(in);
      check(text("%s, the seat at 5 cm/s: refused for it (%s)", id, none.summary),
            !none.is_valid() && mentions(none.summary, "the seat, shifting at"));
    }
  }
}

TEST_CASE("Curb.Planner.WorkBudget") {
  // Curb.PlanWorkBudget: once no plan is level at its own speeds, a grid whose work passes the
  // budget gives up and the crossing is refused, saying so; a level plan is never given up for it.
  AnySetting *budget = AnySetting::find("Curb.PlanWorkBudget");
  if (!check_there("Curb.PlanWorkBudget", budget)) {
    return;
  }
  const int was = static_cast<int>(budget->number());
  const OnExit at_end8([&] { budget->set_number(was); });
  rammp::curb::PlannerInput level = plan_on(plan_scenario("Square", true));
  // A floor the crossing cannot keep, no tilt and no stop (Curb.Planner.
  // FloorRespected): every fallback search runs, and none plans.
  rammp::curb::PlannerInput fallback = level;
  fallback.tuning.min_speed_fraction = 0.95f;
  fallback.tuning.max_planned_tilt_deg = 0.0f;
  fallback.tuning.allow_planned_stop = false;

  budget->set_number(1);
  const rammp::curb::CurbSchedule kept = plan_and_log(level, "Square up, budget 1");
  check_equal("a level plan is never given up for the budget",
              std::string(rammp::curb::plan_class_name(kept.plan_class)), std::string("level"));
  const rammp::curb::CurbSchedule over = plan_and_log(fallback, "Square up, floor 95 %, budget 1");
  check_equal("past the budget in the fallback searches: refused",
              std::string(rammp::curb::plan_class_name(over.plan_class)), std::string("refused"));
  check(text("...saying so (%s)", over.summary), mentions(over.summary, "planning budget"));

  budget->set_number(0);
  const rammp::curb::CurbSchedule unbounded =
      plan_and_log(fallback, "Square up, floor 95 %, no budget");
  check_equal("no budget: refused all the same",
              std::string(rammp::curb::plan_class_name(unbounded.plan_class)),
              std::string("refused"));
  check_not(text("...for its own reason (%s)", unbounded.summary),
            mentions(unbounded.summary, "planning budget"));
  check(text("...after more work (%lld against %lld)", static_cast<long long>(unbounded.plan_work),
             static_cast<long long>(over.plan_work)),
        unbounded.plan_work > over.plan_work);
}

TEST_CASE("Curb.Planner.WorkBudgetKeepsPlanInHand") {
  // Curb.PlanWorkBudget refuses a crossing no fallback search has found a plan for; it does not
  // refuse one whose plan is in hand. A crossing with no level plan and a tilted one, whose slowed
  // second search for a lesser tilt runs after the tilted plan is found: with the budget just under
  // the work the crossing takes unbudgeted -- past the work the tilted plan was found at -- the
  // crossing is planned, tilted, and with the hold and the seat path the unbudgeted plan has. A
  // budget far under the work that finds the plan still refuses; a budget over the crossing's work
  // changes nothing.
  //
  // One grid planned one evaluation at a time (Curb.AnchorGrid 1, Curb.PlanForks 1), so that the
  // work is one count, the same every run, and nothing but the budget can stop the planner.
  AnySetting *budget = AnySetting::find("Curb.PlanWorkBudget");
  if (!check_there("Curb.PlanWorkBudget", budget)) {
    return;
  }
  for (const char *name : {"Curb.PlanForks", "Curb.AnchorGrid", "Curb.SlowBeforeTilt"}) {
    if (!check_there(name, AnySetting::find(name))) {
      return;
    }
  }
  const int was = static_cast<int>(budget->number());
  const OnExit at_end9([&] { budget->set_number(was); });
  SettingFor one_at_a_time("Curb.PlanForks", 1);
  SettingFor one_grid("Curb.AnchorGrid", 1);
  SettingFor slowed_pass("Curb.SlowBeforeTilt", 1);

  // The road rising into the curb (Curb.DryRun.RoadRisesTilted): no
  // plan is level, the least tilt plans.
  rammp::curb::PlannerInput in = plan_on(plan_scenario("RoadRises", true));
  in.tuning.max_planned_tilt_deg = 6.0f;
  auto tilted = [](const rammp::curb::CurbSchedule &s) {
    return s.is_valid() && s.stage == rammp::curb::PlanStage::TILT;
  };
  auto for_the_budget = [](const rammp::curb::CurbSchedule &s) {
    return !s.is_valid() && mentions(s.summary, "no plan within the planning budget");
  };
  auto same_plan = [](const rammp::curb::CurbSchedule &p, const rammp::curb::CurbSchedule &q) {
    bool same = p.plan_class == q.plan_class && p.stage == q.stage && p.plan_work == q.plan_work &&
                p.planned_max_tilt_deg == q.planned_max_tilt_deg && p.v_floor == q.v_floor &&
                p.seat_planned == q.seat_planned && p.centres_held == q.centres_held &&
                count(p.samples) == count(q.samples);
    for (int k = 0; same && k < count(p.samples); ++k) {
      const rammp::curb::ScheduleSample &a = p.samples[k];
      const rammp::curb::ScheduleSample &b = q.samples[k];
      same = a.v == b.v && a.b == b.b && a.x[0] == b.x[0] && a.x[1] == b.x[1] &&
             a.airborne_mask == b.airborne_mask && a.pitch_deg == b.pitch_deg &&
             a.roll_deg == b.roll_deg;
    }
    return same;
  };

  budget->set_number(0);
  const rammp::curb::CurbSchedule unbudgeted = plan_and_log(in, "RoadRises up, no budget");
  if (!check(text("no budget: a tilted plan (%s)", unbudgeted.summary), tilted(unbudgeted))) {
    return;
  }
  // (The tilt search's line twice: at the plans' speeds, and again slowed for
  // a lesser tilt -- the pass a budget used to refuse the plan in hand for.)
  int searches = 0;
  for (const std::string &l : unbudgeted.lines) {
    searches += l.starts_with("tilt search:") ? 1 : 0;
  }
  check(text("no budget: the slowed search for a lesser tilt ran (%d tilt searches)", searches),
        searches >= 2);
  const std::int64_t w0 = unbudgeted.plan_work;
  if (!check(text("no budget: work enough to budget (%lld instants)", static_cast<long long>(w0)),
             w0 > 10000 && w0 < 100000000)) {
    return;
  }

  // Just under the unbudgeted work: the plan is in hand by then, and is kept.
  budget->set_number(static_cast<int>(w0 - 1));
  const rammp::curb::CurbSchedule under =
      plan_and_log(in, "RoadRises up, the budget one under its work");
  check(text("the budget one under its work: not refused (%s)", under.summary), under.is_valid());
  check_not("...and not for the budget",
            mentions(under.summary, "no plan within the planning budget"));
  check("...a tilted plan", tilted(under));
  check(text("...tilted within the limit (%.2f deg of %.2f)", under.planned_max_tilt_deg,
             static_cast<double>(in.tuning.max_planned_tilt_deg)),
        under.planned_max_tilt_deg <= static_cast<double>(in.tuning.max_planned_tilt_deg) + 1e-6);

  // Budgets from there down: a crossing that plans is the tilted one, no less tilted than
  // unbudgeted (only the search for a lesser tilt is cut short), with the unbudgeted plan's seat
  // path and ground hold -- not one put out without them because the budget ran out as they were
  // made; a crossing that does not plan is refused for the budget, and says so.
  int planned = 0, refused = 0;
  const std::int64_t budgets[] = {w0 - 1,      w0 - 100,    w0 - 1000,   w0 - 5000, 9 * w0 / 10,
                                  8 * w0 / 10, 7 * w0 / 10, 6 * w0 / 10, w0 / 2};
  for (const std::int64_t limit : budgets) {
    budget->set_number(static_cast<int>(limit));
    const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
    const std::string what =
        text("budget %lld of %lld", static_cast<long long>(limit), static_cast<long long>(w0));
    if (!s.is_valid()) {
      ++refused;
      check(text("%s: refused for the budget (%s)", what, s.summary), for_the_budget(s));
      continue;
    }
    ++planned;
    check(text("%s: a tilted plan (%s)", what, s.summary), tilted(s));
    check(text("%s: tilted %.2f deg, within the limit and no less than unbudgeted (%.2f)", what,
               s.planned_max_tilt_deg, unbudgeted.planned_max_tilt_deg),
          s.planned_max_tilt_deg <= static_cast<double>(in.tuning.max_planned_tilt_deg) + 1e-6 &&
              s.planned_max_tilt_deg >= unbudgeted.planned_max_tilt_deg - 1e-6);
    check(text("%s: the seat planned as unbudgeted", what),
          s.seat_planned == unbudgeted.seat_planned);
    check(text("%s: the centre wheels held as unbudgeted", what),
          s.centres_held == unbudgeted.centres_held);
  }
  note(text("of %d budgets under the crossing's work, %d planned and %d were refused",
            static_cast<int>(count(budgets)), planned, refused));

  // Far under the work that finds the tilted plan: nothing in hand, refused.
  budget->set_number(static_cast<int>(w0 / 10));
  const rammp::curb::CurbSchedule tenth =
      plan_and_log(in, "RoadRises up, the budget a tenth of its work");
  check(text("the budget a tenth of its work: refused for the budget (%s)", tenth.summary),
        for_the_budget(tenth));

  // Over the crossing's work (and at the default, where that is over it):
  // the plan sample for sample the unbudgeted one, for the same work.
  budget->set_number(static_cast<int>(w0 + 1));
  check("the budget one over its work: the unbudgeted plan",
        same_plan(rammp::curb::plan_crossing(in), unbudgeted));
  if (w0 < 600000) {
    budget->set_number(600000);
    check("the budget at its default: the unbudgeted plan",
          same_plan(rammp::curb::plan_crossing(in), unbudgeted));
  }
}

TEST_CASE("Curb.Planner.FinishInStance") {
  // A seated crossing finishing in a drive stance that has the front corners off the ground
  // (PlannerInput::finish): once every wheel is across, the seat comes to the stance's pivot and
  // the centre wheels to its fore/aft while the robot rolls on, the fronts go up once the robot
  // stands inside the wheels left down, and Done waits for all of it.
  rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  in.tuning.leg_speed = 60.0f;
  in.tuning.leg_acceleration = 800.0f;
  rammp::curb::ModelSeat &seat = in.model.seat;
  seat.has = true;
  seat.zero_pivot = Vec2d(0.0, 30.0);
  seat.mechanism_mass_kg = 5.0;
  seat.payload_mass_kg = 40.0;
  seat.payload_offset = Vec2d(0.0, 40.0);
  seat.height_cm = 40.0;
  seat.x_range = Vec2d(-20.0, 27.0);
  seat.shift_speed_cm_s = 30.0;
  const rammp::curb::CurbSchedule s = plan_and_log(in, "Square up, seated");
  if (!check(text("planned (%s)", s.summary), s.is_valid())) {
    return;
  }
  const rammp::curb::ExecDryRunResult plain = rammp::curb::exec_dry_run(in, s);
  check(text("with no finish stance: done (ended %s: %s)",
             rammp::curb::exec_phase_name(plain.end_phase), plain.fault_why),
        plain.done);

  // The stance: the fronts 5 cm up, the centre wheels 3 cm forward of where
  // they start, the seat at the aft end of its reach.
  const int n = count(in.legs);
  rammp::curb::FinishStance &f = in.finish;
  f.valid = true;
  f.lift.assign(n, 0);
  f.lift_z.assign(n, 0.0);
  int fronts = 0;
  for (int i = 0; i < n; ++i) {
    const rammp::curb::ModelLeg &l = in.model.legs[i];
    if (l.axle == Axle::FRONT) {
      f.lift[i] = 1;
      f.lift_z[i] = min(l.four_bar.height_range().y() - 0.5, in.legs[i].measured.y() + 5.0);
      ++fronts;
    } else if (l.kind == LegKind::FIVE_BAR) {
      f.has_centre_x = true;
      f.centre_x = in.legs[i].measured.x() + 3.0;
    }
  }
  f.has_seat_x = true;
  f.seat_x = -20.0;
  const rammp::curb::ExecDryRunResult finished = rammp::curb::exec_dry_run(in, s);
  check(text("finishing in the stance: done (ended %s: %s)",
             rammp::curb::exec_phase_name(finished.end_phase), finished.fault_why),
        finished.done);
  int lifted = 0, across = kNone, first_lift = kNone, given_up = 0;
  for (int k = 0; k < count(finished.log); ++k) {
    const std::string &line = finished.log[k];
    if (across == kNone && mentions(line, "every wheel on the far side")) {
      across = k;
    }
    if (mentions(line, "lifted into the drive stance")) {
      ++lifted;
      first_lift = first_lift == kNone ? k : first_lift;
    }
    given_up += mentions(line, "left down, for the hand-back") ? 1 : 0;
  }
  check_equal("...each front lifted into the stance", lifted, fronts);
  check("...once every wheel was across", across != kNone && first_lift > across);
  check_equal("...none left to the hand-back", given_up, 0);
  check(text("...and no wheel was set down again (%d keep-off ticks, %d into the terrain)",
             finished.keep_off_violations, finished.into_terrain),
        finished.keep_off_violations == 0 && finished.into_terrain == 0);
  note(text("done in %.2f s finishing in the stance, %.2f s on every wheel", finished.seconds,
            plain.seconds));
}

TEST_CASE("Curb.Planner.ChoreographyRearDuringLift") {
  // The centre wheels' aft stand due once the rear corners are clear
  // (Curb.ChoreographyRearDuringLift 1) or as they leave the ground (0): either way the plan
  // verifies, keeps its centre wheels inside their reach and crosses in the dry run with no wheel
  // inside its window. And the switch does something: on some climb a centre wheel stands somewhere
  // else as the first rear corner begins its lift.
  AnySetting *var = AnySetting::find("Curb.ChoreographyRearDuringLift");
  if (!check_there("the setting exists", var)) {
    return;
  }
  const int was = static_cast<int>(var->number());
  const OnExit at_end10([&] { var->set_number(was); });
  // Each centre wheel's fore/aft as the first rear corner begins its lift,
  // by switch setting and terrain (and whether that plan was made).
  const char *ids[2] = {"Square", "Oblique30"};
  Vec2d at_rear_lift[2][2] = {{Vec2d{}, Vec2d{}}, {Vec2d{}, Vec2d{}}};
  bool planned[2][2] = {{false, false}, {false, false}};
  for (const int on : {0, 1}) {
    var->set_number(on);
    for (int terrain = 0; terrain < 2; ++terrain) {
      const char *id = ids[terrain];
      rammp::curb::PlannerInput in = plan_on(plan_scenario(id, true));
      in.tuning.leg_speed = 60.0f;
      in.tuning.leg_acceleration = 800.0f;
      const std::string what =
          text("%s up, the aft stand %s", id, on ? "once the rears are clear" : "before they lift");
      const rammp::curb::CurbSchedule s = plan_and_log(in, what);
      if (!check(text("%s: planned (%s)", what, s.summary), s.is_valid())) {
        continue;
      }
      if (count(s.wheels) == 6 && count(s.samples) > 0) {
        const double rear_lift =
            min(s.wheels[kPlanRl].s_lift_start, s.wheels[kPlanRr].s_lift_start);
        Vec2d x(s.samples[0].x[0], s.samples[0].x[1]);
        for (const rammp::curb::ScheduleSample &sm : s.samples) {
          if (sm.s <= rear_lift) {
            x = Vec2d(sm.x[0], sm.x[1]);
          }
        }
        at_rear_lift[on][terrain] = x;
        planned[on][terrain] = true;
        note(text("%s: the centre wheels at %+.1f / %+.1f cm as the first rear lifts (%.1f cm on)",
                  what, x.x(), x.y(), rear_lift));
      }
      plan_check_wheels(s, what);
      plan_check_samples(in, s, what);
      plan_check_rates(in, s, what);
      const rammp::curb::ExecDryRunResult r =
          rammp::curb::exec_dry_run(in, s, rammp::curb::ExecDryRunOptions());
      check(text("%s: the dry run crosses (ended %s: %s)", what,
                 rammp::curb::exec_phase_name(r.end_phase), r.fault_why),
            r.done);
      check_equal(text("%s: wheels on the ground inside their windows", what),
                  r.keep_off_violations, 0);
    }
  }
  // A switch the planner no longer read would give the same plans both ways
  // and pass everything above.
  int differs = 0;
  for (int terrain = 0; terrain < 2; ++terrain) {
    if (planned[0][terrain] && planned[1][terrain]) {
      const Vec2d moved = at_rear_lift[1][terrain] - at_rear_lift[0][terrain];
      differs += max(abs(moved.x()), abs(moved.y())) > 0.5 ? 1 : 0;
    }
  }
  check(text("the switch moves a centre wheel's stand as the first rear lifts on some climb (%d)",
             differs),
        differs > 0);
}

TEST_CASE("Curb.Planner.ChoreographyDown") {
  // Down a curb with Curb.ChoreographyDown each centre wheel stands where it began while its own
  // side's front corner is up, and walks aft to lift only from as that front begins to set down;
  // whether or not the walk is kept, the plan verifies and crosses in the dry run with no wheel
  // inside its window. (This robot, with no seat to hold its mass aft, cannot stand on its centre
  // wheels where they began with its fronts up: the walk is planned and not kept.)
  AnySetting *var = AnySetting::find("Curb.ChoreographyDown");
  if (!check_there("Curb.ChoreographyDown", var)) {
    return;
  }
  const int was = static_cast<int>(var->number());
  const OnExit at_end11([&] { var->set_number(was); });
  for (const char *id : {"Square", "Oblique30", "RoadFalls"}) {
    const rammp::curb::PlannerInput in = plan_on(plan_scenario(id, false));
    var->set_number(0);
    const rammp::curb::CurbSchedule off = rammp::curb::plan_crossing(in);
    var->set_number(1);
    const std::string what = text("%s down", id);
    const rammp::curb::CurbSchedule s = plan_and_log(in, what);
    if (!check(text("%s: planned (%s)", what, s.summary), s.is_valid()) || !off.is_valid() ||
        count(s.wheels) != 6 || count(s.samples) == 0) {
      continue;
    }
    const bool walked = any_of(s.lines, [](const std::string &l) {
      return mentions(l, "centre wheels: choreography down");
    });
    note(text("%s: floor %.1f cm/s (%.1f without), %s", what, s.v_floor, off.v_floor,
              walked ? "the walk kept" : "the walk not kept"));
    check(text("%s: a floor no lower than without", what), s.v_floor >= off.v_floor - 0.25);
    const int fronts[2] = {kPlanFl, kPlanFr};
    const int centres[2] = {kPlanCl, kPlanCr};
    for (int side = 0; side < 2; ++side) {
      const double x0 = s.samples[0].x[side];
      const double s_land = s.wheels[fronts[side]].s_land;
      const double s_lift = s.wheels[centres[side]].s_lift_start;
      double least = std::numeric_limits<double>::max(), at_lift = x0;
      for (const rammp::curb::ScheduleSample &sm : s.samples) {
        if (sm.s >= s.level_from_s && sm.s < s_land) {
          least = min(least, sm.x[side]);
        }
        if (sm.s <= s_lift) {
          at_lift = sm.x[side];
        }
      }
      note(text("%s: %s from %+.1f cm, %+.1f at its lift (its front sets down from %.0f cm)", what,
                plan_leg_name[centres[side]], x0, at_lift, s_land));
      if (walked && least < std::numeric_limits<double>::max()) {
        check(
            text("%s: %s no further aft while its front is up", what, plan_leg_name[centres[side]]),
            least >= x0 - 0.05);
      }
    }
    plan_check_wheels(s, what);
    plan_check_samples(in, s, what);
    plan_check_rates(in, s, what);
    const rammp::curb::ExecDryRunResult r =
        rammp::curb::exec_dry_run(in, s, rammp::curb::ExecDryRunOptions());
    check(text("%s: the dry run crosses (ended %s: %s)", what,
               rammp::curb::exec_phase_name(r.end_phase), r.fault_why),
          r.done);
    check_equal(text("%s: wheels on the ground inside their windows", what), r.keep_off_violations,
                0);
  }
}

TEST_CASE("Curb.Planner.ChoreographyUp") {
  // Up a curb Curb.ChoreographyUp tries the descent's walk as well and keeps it only where it plans
  // a faster floor: a climb's floor is never lower with it, and where the walk is kept it is faster
  // and stands each centre wheel where it began while its own front is up. Either way the plan
  // verifies and crosses in the dry run with no wheel inside its window.
  AnySetting *var = AnySetting::find("Curb.ChoreographyUp");
  if (!check_there("Curb.ChoreographyUp", var)) {
    return;
  }
  const int was = static_cast<int>(var->number());
  const OnExit at_end12([&] { var->set_number(was); });
  int kept = 0;
  for (const char *id : {"Square", "Oblique30", "RoadRises"}) {
    const rammp::curb::PlannerInput in = plan_on(plan_scenario(id, true));
    var->set_number(0);
    const rammp::curb::CurbSchedule off = rammp::curb::plan_crossing(in);
    var->set_number(1);
    const std::string what = text("%s up", id);
    const rammp::curb::CurbSchedule s = plan_and_log(in, what);
    if (!check(text("%s: planned (%s)", what, s.summary), s.is_valid()) || !off.is_valid() ||
        count(s.wheels) != 6 || count(s.samples) == 0) {
      continue;
    }
    const bool walked = any_of(s.lines, [](const std::string &l) {
      return mentions(l, "centre wheels: choreography up");
    });
    note(text("%s: floor %.1f cm/s (%.1f without), %s", what, s.v_floor, off.v_floor,
              walked ? "the walk kept" : "the walk not kept"));
    check(text("%s: a floor no lower than without", what), s.v_floor >= off.v_floor - 0.05);
    if (walked) {
      ++kept;
      check(text("%s: kept only faster", what), s.v_floor > off.v_floor + 0.25);
      const int fronts[2] = {kPlanFl, kPlanFr};
      for (int side = 0; side < 2; ++side) {
        const double x0 = s.samples[0].x[side];
        const double s_land = s.wheels[fronts[side]].s_land;
        bool stays = true;
        for (const rammp::curb::ScheduleSample &sm : s.samples) {
          stays = stays && (sm.s < s.level_from_s || sm.s >= s_land || sm.x[side] >= x0 - 0.05);
        }
        check(text("%s: centre %d no further aft while its front is up", what, side), stays);
      }
    }
    plan_check_wheels(s, what);
    plan_check_samples(in, s, what);
    plan_check_rates(in, s, what);
    const rammp::curb::ExecDryRunResult r =
        rammp::curb::exec_dry_run(in, s, rammp::curb::ExecDryRunOptions());
    check(text("%s: the dry run crosses (ended %s: %s)", what,
               rammp::curb::exec_phase_name(r.end_phase), r.fault_why),
          r.done);
    check_equal(text("%s: wheels on the ground inside their windows", what), r.keep_off_violations,
                0);
  }
  // Reported, not required: on this seat-less made-up robot the walk is tried and kept on none of
  // these climbs (the count is 0), so what is asked of a kept walk above is asked of nothing, and
  // nothing here would fail were the planner to stop reading Curb.ChoreographyUp. A robot or
  // terrain on which the walk is kept would let the count be required.
  note(text("the walk kept on %d of the climbs", kept));
}

TEST_CASE("Curb.Planner.CentreGroundHold") {
  // Up a curb with the hand-off and Curb.CentreGroundHoldCm, a seated robot's centre wheel, once
  // it carries on the far level, stands still on the ground until the last rear corner has landed
  // there: it never walks aft faster than the travel, stands at least as far aft as without the
  // hold, and the plan verifies and crosses in the dry run. Off (0), no plan is held.
  AnySetting *hand_off = AnySetting::find("Curb.ClimbCentreHandOff");
  AnySetting *hold = AnySetting::find("Curb.CentreGroundHoldCm");
  if (!check_there("Curb.ClimbCentreHandOff", hand_off) ||
      !check_there("Curb.CentreGroundHoldCm", hold)) {
    return;
  }
  const int hand_off_was = static_cast<int>(hand_off->number());
  const float hold_was = static_cast<float>(hold->number());
  const OnExit at_end13([&] {
    hand_off->set_number(hand_off_was);
    hold->set_number(hold_was);
  });
  hand_off->set_number(1);
  auto is_held = [](const rammp::curb::CurbSchedule &s) {
    return any_of(s.lines, [](const std::string &l) {
      return l.starts_with("centre wheels:") && mentions(l, " held");
    });
  };
  // The climbs on which the hold is kept: on none, everything asked of a held plan below would be
  // asked of nothing, and the test would pass with the hold never planned.
  int kept = 0;
  for (const char *id : {"Square", "Oblique30"}) {
    rammp::curb::PlannerInput in = plan_on(plan_scenario(id, true));
    in.tuning.leg_speed = 60.0f;
    in.tuning.leg_acceleration = 800.0f;
    in.tuning.center_shift_speed = 45.0f;
    rammp::curb::ModelSeat &seat = in.model.seat;
    seat.has = true;
    seat.zero_pivot = Vec2d(0.0, 30.0);
    seat.mechanism_mass_kg = 5.0;
    seat.payload_mass_kg = 40.0;
    seat.payload_offset = Vec2d(0.0, 40.0);
    seat.height_cm = 40.0;
    seat.x_range = Vec2d(-20.0, 27.0);
    seat.shift_speed_cm_s = 30.0;
    hold->set_number(0.0f);
    const rammp::curb::CurbSchedule off = rammp::curb::plan_crossing(in);
    hold->set_number(30.0f);
    const std::string what = text("%s up, seated, the centre wheels held", id);
    const rammp::curb::CurbSchedule s = plan_and_log(in, what);
    if (!check(text("%s: planned (%s)", what, s.summary), s.is_valid()) || !off.is_valid() ||
        count(s.wheels) != 6) {
      continue;
    }
    check_not(text("%s: off, no plan held", id), is_held(off));
    const bool held = is_held(s);
    note(text("%s: %s; floor %.1f cm/s (%.1f without)", what,
              held ? "the hold kept" : "the hold not kept", s.v_floor, off.v_floor));
    if (held) {
      ++kept;
      const double last_rear = max(s.wheels[kPlanRl].s_loaded, s.wheels[kPlanRr].s_loaded);
      const int centres[2] = {kPlanCl, kPlanCr};
      for (int side = 0; side < 2; ++side) {
        const double from = s.wheels[centres[side]].s_loaded + 1.0;
        bool no_faster = true;
        double least = std::numeric_limits<double>::max(),
               least_off = std::numeric_limits<double>::max();
        for (int k = 1; k < count(s.samples); ++k) {
          const rammp::curb::ScheduleSample &a = s.samples[k - 1];
          const rammp::curb::ScheduleSample &b = s.samples[k];
          if (a.s >= from && b.s <= last_rear) {
            no_faster = no_faster && b.x[side] - a.x[side] >= -(b.s - a.s) - 0.05;
            least = min(least, b.x[side]);
          }
        }
        for (const rammp::curb::ScheduleSample &sm : off.samples) {
          if (sm.s >= from && sm.s <= last_rear) {
            least_off = min(least_off, sm.x[side]);
          }
        }
        check(
            text("%s: centre %d walks aft no faster than the travel while it carries", what, side),
            no_faster);
        check(text("%s: centre %d as far aft as without the hold (%.1f, %.1f without)", what, side,
                   least, least_off),
              least <= least_off + 0.05);
      }
    }
    plan_check_wheels(s, what);
    plan_check_samples(in, s, what);
    plan_check_rates(in, s, what);
    const rammp::curb::ExecDryRunResult r =
        rammp::curb::exec_dry_run(in, s, rammp::curb::ExecDryRunOptions());
    check(text("%s: the dry run crosses (ended %s: %s)", what,
               rammp::curb::exec_phase_name(r.end_phase), r.fault_why),
          r.done);
    check_equal(text("%s: wheels on the ground inside their windows", what), r.keep_off_violations,
                0);
  }
  check(text("the hold kept on some climb (%d)", kept), kept > 0);
}

TEST_CASE("Curb.Planner.RearLiftAtCentreTouchdown") {
  // With the centre hand-off and Curb.RearLiftAtCentreTouchdown, a seated robot's rear corner may
  // lift once its side's centre wheel has touched down: a rear that lifts before that wheel's load
  // marks it (touch_suffices_mask) and lifts no sooner than its touchdown; every plan verifies and
  // crosses in the dry run with no early lift, and some rear lifts before its centre's load where
  // it may. Off, no plan marks a touchdown enough.
  for (const char *name :
       {"Curb.ClimbCentreHandOff", "Curb.DescentCentreHandOff", "Curb.RearLiftAtCentreTouchdown"}) {
    if (!check_there(name, AnySetting::find(name))) {
      return;
    }
  }
  SettingFor climbs("Curb.ClimbCentreHandOff", 1);
  SettingFor descends("Curb.DescentCentreHandOff", 1);
  int before_load = 0;
  for (const bool up : {true, false}) {
    for (const char *id : {"Square", "Oblique30"}) {
      rammp::curb::PlannerInput in = plan_on(plan_scenario(id, up));
      in.tuning.leg_speed = 60.0f;
      in.tuning.leg_acceleration = 800.0f;
      in.tuning.center_shift_speed = 45.0f;
      rammp::curb::ModelSeat &seat = in.model.seat;
      seat.has = true;
      seat.zero_pivot = Vec2d(0.0, 30.0);
      seat.mechanism_mass_kg = 5.0;
      seat.payload_mass_kg = 40.0;
      seat.payload_offset = Vec2d(0.0, 40.0);
      seat.height_cm = 40.0;
      seat.x_range = Vec2d(-20.0, 27.0);
      seat.shift_speed_cm_s = 30.0;
      const std::string what =
          text("%s %s, seated, rear lifts at the centres' touchdown", id, up ? "up" : "down");
      rammp::curb::CurbSchedule off, s;
      {
        SettingFor touch("Curb.RearLiftAtCentreTouchdown", 0);
        off = rammp::curb::plan_crossing(in);
      }
      {
        SettingFor touch("Curb.RearLiftAtCentreTouchdown", 1);
        s = plan_and_log(in, what);
      }
      bool off_marks = false;
      for (const rammp::curb::WheelPlan &w : off.wheels) {
        off_marks |= w.touch_suffices_mask != 0;
      }
      check_not(text("%s: off, no touchdown marked enough", what), off_marks);
      if (!check(text("%s: planned (%s)", what, s.summary), s.is_valid()) || count(s.wheels) != 6) {
        continue;
      }
      int marked = 0;
      for (int j = 0; j < count(s.wheels); ++j) {
        for (int c = 0; c < count(s.wheels); ++c) {
          if ((s.wheels[j].touch_suffices_mask >> c) & 1u) {
            ++marked;
            check(text("%s: %s lifts no sooner than %s touches down (%.1f, %.1f)", what,
                       plan_leg_name[j], plan_leg_name[c], s.wheels[j].s_lift_start,
                       s.wheels[c].s_down),
                  s.wheels[j].s_lift_start >= s.wheels[c].s_down - s.sample_cm - 1e-6);
            check(text("%s: %s marked only for a rear", what, plan_leg_name[j]),
                  j == kPlanRl || j == kPlanRr);
            before_load += s.wheels[j].s_lift_start < s.wheels[c].s_loaded - s.sample_cm ? 1 : 0;
          }
        }
      }
      note(text("%s: %d rear lift(s) at a touchdown; floor %.1f cm/s (%.1f off)", what, marked,
                s.v_floor, off.is_valid() ? off.v_floor : 0.0));
      plan_check_wheels(s, what);
      plan_check_samples(in, s, what);
      plan_check_rates(in, s, what);
      const rammp::curb::DryRunResult d = rammp::curb::dry_run(in, s, rammp::curb::DryRunOptions());
      check_equal(text("%s: the kinematic dry run finds no forbidden set", what), d.forbidden_sets,
                  0);
      const rammp::curb::ExecDryRunResult r =
          rammp::curb::exec_dry_run(in, s, rammp::curb::ExecDryRunOptions());
      check(text("%s: the dry run crosses (ended %s: %s)", what,
                 rammp::curb::exec_phase_name(r.end_phase), r.fault_why),
            r.done);
      check_equal(text("%s: no lift before a wheel it waits for", what), r.early_lifts, 0);
      check_equal(text("%s: wheels on the ground inside their windows", what),
                  r.keep_off_violations, 0);
    }
  }
  check(text("some rear lifts before its centre wheel's load (%d)", before_load), before_load > 0);
}

TEST_CASE("Curb.Executor.StickPause") {
  // The rider lets go of the stick anywhere along a crossing: the robot brakes
  // to rest at Deceleration -- which every planned pose keeps its margin under
  // -- begins no lift and no level-in meanwhile, finishes those under way, and
  // stands; held forward again two seconds later, it goes on and crosses. And
  // held part way the whole time, it crosses slower, keeping the same.
  for (const char *id : {"Square", "Oblique30"}) {
    for (const bool up : {true, false}) {
      const std::string what = text("%s %s", id, up ? "up" : "down");
      const rammp::curb::PlannerInput in = plan_on(plan_scenario(id, up));
      const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
      if (!check(text("%s planned", what), s.is_valid())) {
        continue;
      }
      const rammp::curb::ExecDryRunResult free = rammp::curb::exec_dry_run(in, s);
      if (!check(text("%s: crosses with the stick held (%s)", what, free.fault_why), free.done)) {
        continue;
      }
      const Tuning &t = in.tuning;
      // Braked from the drive speed at Deceleration, the chassis a drive lag
      // and a tick behind the command.
      const double braking =
          t.drive_speed * t.drive_speed / (2.0 * t.deceleration) + t.drive_speed * 0.3 + 2.0;
      auto check_run = [&](const rammp::curb::ExecDryRunResult &r, const std::string &how) {
        check(text("%s: crosses (%.1f s, ended %s%s%s)", how, r.seconds,
                   rammp::curb::exec_phase_name(r.end_phase), r.faulted ? ": " : "", r.fault_why),
              r.done && !r.faulted);
        check_equal(text("%s: wheels on the ground inside their windows", how),
                    r.keep_off_violations, 0);
        check_equal(text("%s: lifted wheels into the terrain", how), r.into_terrain, 0);
        check_equal(text("%s: ticks with a forbidden set off the ground", how),
                    r.counts.forbidden_ticks, 0);
        check_equal(text("%s: ticks with a loaded wheel in its window", how), r.counts.window_ticks,
                    0);
        check_equal(text("%s: lifts before the wheels they wait on had landed", how), r.early_lifts,
                    0);
        check(text("%s: the robot stands (least margin %.2f cm)", how, r.min_margin_cm),
              r.min_margin_cm >= t.min_live_stability_margin_cm);
        check(text("%s: the base within 2 deg of the plan (%.2f)", how, r.max_tilt_deg),
              r.max_tilt_deg <= 2.0);
        check_equal(text("%s: lifts or level-ins begun with the stick let go", how),
                    r.begun_while_paused, 0);
      };
      const double s_end = free.done_at_cm;
      int runs = 0;
      for (double at = 0.0; at < s_end; at += 15.0) {
        rammp::curb::ExecDryRunOptions o;
        o.pause_at_travel_cm = at;
        o.pause_seconds = 2.0;
        const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, o);
        const std::string how = text("%s, let go at %.0f cm", what, at);
        check_run(r, how);
        // Let go within its braking distance of the end, it is done before it
        // stops (and the drive mode it hands back to brakes it).
        if (at + braking < s_end) {
          check(text("%s: came to rest (%.2f s at rest)", how, r.paused_rest_seconds),
                r.paused_rest_seconds >= 0.5);
        }
        check(text("%s: stopped within its braking distance (%.1f cm, %.1f allowed)", how,
                   r.paused_travel_cm, braking),
              r.paused_travel_cm <= braking);
        // (Down a curb, the leg or its arm would come down on the edge. One on its way down when
        // the stick is let go is braked at the leg's acceleration, its servo a little behind.)
        const double let_down = t.leg_speed * t.leg_speed / (2.0 * t.leg_acceleration) + 2.0;
        check(text("%s: no wheel in the air let down meanwhile (%.2f cm, %.1f allowed)", how,
                   r.let_down_cm, let_down),
              r.let_down_cm <= let_down);
        if (failing()) {
          for (const std::string &l : r.log) {
            note(text("%s log: %s", how, l));
          }
          return;
        }
        ++runs;
      }
      note(text("%s: let go at %d points along %.0f cm, each paused 2 s and crossed", what, runs,
                s_end));
      rammp::curb::ExecDryRunOptions half;
      half.stick_scale = 0.5;
      const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, half);
      check_run(r, what + ", held half way");
      check(text("%s, held half way: slower (%.1f s against %.1f)", what, r.seconds, free.seconds),
            r.seconds > free.seconds + 1.0);
      // Held low, a lift aimed over the rise to come reaches its height long before the chassis
      // rises to its window, and waits up there past its own timing: lifted, which the lift
      // watchdog must not fault.
      rammp::curb::ExecDryRunOptions low;
      low.stick_scale = 0.15;
      low.max_seconds = 300.0;
      const rammp::curb::ExecDryRunResult rl = rammp::curb::exec_dry_run(in, s, low);
      check_run(rl, what + ", held low");
      // ...and let go along the climb, such a lift is aimed over the robot as
      // it stands at once: it has its time to get up there from then.
      if (up) {
        for (double at = 0.0; at < rl.done_at_cm; at += 10.0) {
          rammp::curb::ExecDryRunOptions o = low;
          o.pause_at_travel_cm = at;
          o.pause_seconds = 2.0;
          check_run(rammp::curb::exec_dry_run(in, s, o),
                    text("%s, held low, let go at %.0f cm", what, at));
        }
      }
    }
  }
}

TEST_CASE("Curb.Executor.LongPause") {
  // Let go for as long as the rider likes, anywhere from the first lift to the last landing: a
  // wheel on its way up whose leg is at its limit waits for the chassis to rise with the robot's
  // going on, and that is no lift that failed.
  for (const bool up : {true, false}) {
    const rammp::curb::PlannerInput in = plan_on(plan_scenario("SidewalkTwisted", up));
    const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
    if (!check("planned", s.is_valid())) {
      continue;
    }
    double first = s.samples.back().s, last = 0.0;
    for (const rammp::curb::WheelPlan &w : s.wheels) {
      first = min(first, w.s_lift_start);
      last = max(last, w.s_land);
    }
    for (double at = first; at < last; at += 3.0) {
      rammp::curb::ExecDryRunOptions o;
      o.pause_at_travel_cm = at;
      o.pause_seconds = 12.0;
      const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, o);
      check(text("SidewalkTwisted %s, let go at %.0f cm for 12 s: crosses (%s)", up ? "up" : "down",
                 at, r.fault_why),
            r.done && !r.faulted);
      // (Let go as it was being set down just past the edge, a wheel waits over it for the robot to
      // go on.)
      check(text("SidewalkTwisted %s, let go at %.0f cm: no wheel on the edge (%.2f cm over it)",
                 up ? "up" : "down", at, r.min_swing_clearance_cm),
            r.min_swing_clearance_cm > -0.05 && r.into_terrain == 0);
    }
  }
}

TEST_CASE("Curb.Executor.FinishInPlace") {
  // The rider lets go for good once the rear wheels can touch down on the far surface (anywhere
  // from where the executor first may finish in place to the plan's end): the robot brakes to rest
  // within its braking distance of where the stick was let go -- a pause through the confirm, then
  // finishing in place -- sets the wheels still up down where it stands, takes the centre wheels
  // home and the base and the seat to the plan's end there, and is done -- every wheel on the
  // ground on the far side, no lift begun -- the stick held forward again meanwhile changing
  // nothing (the executor keeps to the finish). Let go where the plan has plenty of travel left, it
  // ends short of the plan's end. And with the plan's landing of the last wheel further on than the
  // robot will come to rest (a plan whose landing lags the robot's own geometry), that wheel is set
  // down where it is.
  const double confirm = StickSpec().finish_in_place_confirm_seconds;
  int total_short = 0;
  for (const char *id : {"Square", "Oblique30"}) {
    for (const bool up : {true, false}) {
      const std::string what = text("%s %s", id, up ? "up" : "down");
      const rammp::curb::PlannerInput in = plan_on(plan_scenario(id, up));
      const rammp::curb::CurbSchedule s = rammp::curb::plan_crossing(in);
      if (!check(text("%s planned", what), s.is_valid())) {
        continue;
      }
      const rammp::curb::ExecDryRunResult free = rammp::curb::exec_dry_run(in, s);
      if (!check(text("%s: crosses with the stick held (%s)", what, free.fault_why), free.done)) {
        continue;
      }
      const Tuning &t = in.tuning;
      // Braked from the drive speed at Deceleration, the chassis a drive lag
      // and a tick behind the command.
      const double braking =
          t.drive_speed * t.drive_speed / (2.0 * t.deceleration) + t.drive_speed * 0.3 + 2.0;
      // Where the executor first could finish in place, held forward: the last
      // wheel (a rear) past its window over the far surface, every other across.
      const double s_point = free.can_finish_from_cm;
      if (!check(text("%s: may finish in place from somewhere (%.1f cm)", what, s_point),
                 s_point >= 0.0)) {
        continue;
      }
      const double s_end = free.done_at_cm;
      int runs = 0, short_of_end = 0;

      // The travel while a let-go is confirmed (the release, then the confirm, at the drive speed):
      // let go closer than this to the plan's end, the crossing may reach its end, moving, before
      // finishing in place locks in.
      const double confirm_travel = t.drive_speed * (StickSpec().release_seconds + confirm) + 2.0;

      // One let-go: done in place, within its braking distance of where the stick was let go, every
      // wheel down on the far side, nothing unsafe. Let go within confirm_travel of the end, it may
      // instead finish along the plan.
      auto let_go = [&](const rammp::curb::CurbSchedule &plan, double at, const std::string &how) {
        rammp::curb::ExecDryRunOptions o;
        o.finish_in_place_at_travel_cm = at;
        o.finish_in_place_confirm_seconds = confirm;
        const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, plan, o);
        check(text("%s: done (%.1f s, ended %s%s%s)", how, r.seconds,
                   rammp::curb::exec_phase_name(r.end_phase), r.faulted ? ": " : "", r.fault_why),
              r.done && !r.faulted);
        const bool may_finish_moving = at + confirm_travel >= s_end;
        if (!may_finish_moving || r.in_place_at_cm >= 0.0) {
          check(text("%s: finished in place (let go at %.1f cm, from %.1f)", how, r.let_go_at_cm,
                     r.in_place_at_cm),
                r.let_go_at_cm >= 0.0 && r.in_place_at_cm >= r.let_go_at_cm);
          check(text("%s: stopped within its braking distance of where the stick was let go (%.1f "
                     "cm, %.1f allowed)",
                     how, r.final_travel_cm - r.let_go_at_cm, braking),
                r.final_travel_cm - r.let_go_at_cm <= braking);
          check(text("%s: at rest (%.2f cm/s)", how, r.final_speed_cm_s),
                r.final_speed_cm_s < rammp::curb::kStopSpeedCmS);
        }
        check_equal(text("%s: wheels on the ground inside their windows", how),
                    r.keep_off_violations, 0);
        check_equal(text("%s: lifted wheels into the terrain", how), r.into_terrain, 0);
        check_equal(text("%s: ticks with a forbidden set off the ground", how),
                    r.counts.forbidden_ticks, 0);
        check_equal(text("%s: ticks with a loaded wheel in its window", how), r.counts.window_ticks,
                    0);
        check_equal(text("%s: lifts begun with the stick let go", how), r.begun_while_paused, 0);
        check(text("%s: the robot stands (least margin %.2f cm)", how, r.min_margin_cm),
              r.min_margin_cm >= t.min_live_stability_margin_cm);
        check(text("%s: the base within 2 deg of the plan (%.2f)", how, r.max_tilt_deg),
              r.max_tilt_deg <= 2.0);
        // Every wheel set down on the far side: its centre past the edge, its
        // bottom on (or pressed into) the surface under it.
        for (int i = 0; i < count(r.final_past_edge_cm) && i < count(r.final_bottom_cm); ++i) {
          check(text("%s: '%s' on the ground on the far side (%.1f cm past the edge, its bottom "
                     "%+.2f cm)",
                     how, in.legs[i].name, r.final_past_edge_cm[i], r.final_bottom_cm[i]),
                r.final_past_edge_cm[i] >= 0.0 && r.final_bottom_cm[i] <= 1.0);
        }
        return r;
      };
      // A run that failed: its log, to read.
      auto dump = [&](const rammp::curb::ExecDryRunResult &r, const std::string &how) {
        for (const std::string &l : r.log) {
          note(text("%s log: %s", how, l));
        }
      };

      // Let go from where it first may finish in place, every 10 cm to the end.
      for (double at = s_point; at < s_end; at += 10.0) {
        const std::string how = text("%s, let go at %.0f cm", what, at);
        const rammp::curb::ExecDryRunResult r = let_go(s, at, how);
        if (failing()) {
          dump(r, how);
          return;
        }
        short_of_end += r.final_travel_cm < s_end - 1.0 ? 1 : 0;
        ++runs;
      }
      check(
          text("%s: let go somewhere from where it may finish in place (%.0f cm) to the end (%.0f)",
               what, s_point, s_end),
          runs > 0);
      // Let go there with more of the plan left than the braking takes: it ends
      // short of the plan's end, where it stands.
      if (s_point + braking < s_end - 1.0) {
        check(text("%s: finished short of the plan's end (%.0f cm) let go at %.0f, %.0f braking",
                   what, s_end, s_point, braking),
              short_of_end > 0);
      }
      total_short += short_of_end;
      note(text("%s: let go at %d points from %.0f to %.0f cm, each finished in place; %d short of "
                "the plan's end",
                what, runs, s_point, s_end, short_of_end));

      // The plan's landing of the last wheel (and its touchdown and load) moved on past where the
      // robot will rest: along the plan it would wait for that travel; finishing in place, the
      // wheel is set down where it is.
      rammp::curb::CurbSchedule late = s;
      double last_land = -std::numeric_limits<double>::max();
      for (const rammp::curb::WheelPlan &p : late.wheels) {
        last_land = max(last_land, p.s_land);
      }
      const double shift = braking + 10.0;
      for (rammp::curb::WheelPlan &p : late.wheels) {
        if (p.s_land >= last_land - 0.5) {
          p.s_land += shift;
          p.s_down += shift;
          p.s_loaded += shift;
        }
      }
      const std::string how =
          text("%s, the last landing %.0f cm on, let go at %.0f cm", what, shift, s_point);
      const rammp::curb::ExecDryRunResult r = let_go(late, s_point, how);
      check(text("%s: at rest short of the plan's landing (%.1f cm, the landing %.1f)", how,
                 r.final_travel_cm, last_land + shift),
            r.final_travel_cm < last_land + shift - 1.0);
      check(text("%s: set down where it was, short of the plan's landing (%d)", how,
                 r.counts.in_place_landings),
            r.counts.in_place_landings > 0);
      if (failing()) {
        dump(r, how);
        return;
      }
    }
  }
  check("finished in place short of the plan's end somewhere", total_short > 0);
}

TEST_CASE("Curb.Planner.ForksPlanTheSame") {
  // Curb.PlanForks: the candidate plans made at once, side by side, on forks of the planner, are
  // taken in the order one at a time takes them -- the plan is the same, sample for sample, level
  // or tilted, where no work budget decides (these crossings: far inside them). The work counted
  // differs, and is logged.
  AnySetting *forks = AnySetting::find("Curb.PlanForks");
  if (!check_there("Curb.PlanForks", forks)) {
    return;
  }
  // (On threads: a program that does one piece of work after the other makes no forks.)
  rammp::Threads threads(2);
  rammp::Workers::use(&threads);
  const int was = static_cast<int>(forks->number());
  const OnExit at_end14([&] {
    forks->set_number(was);
    rammp::Workers::use(nullptr);
  });
  struct Case {
    const char *id;
    bool up;
  };
  const Case cases[] = {{"Square", true},      {"Square", false},      {"Oblique30", true},
                        {"StreetGrade", true}, {"StreetGrade", false}, {"SidewalkTwisted", true},
                        {"RoadFalls", true}};
  for (const Case &c : cases) {
    const rammp::curb::PlannerInput in = plan_on(plan_scenario(c.id, c.up));
    const std::string what = text("%s %s", c.id, c.up ? "up" : "down");
    forks->set_number(1);
    const rammp::curb::CurbSchedule one = rammp::curb::plan_crossing(in);
    forks->set_number(8);
    const rammp::curb::CurbSchedule side = rammp::curb::plan_crossing(in);
    check_equal(what + ": the class", std::string(rammp::curb::plan_class_name(side.plan_class)),
                std::string(rammp::curb::plan_class_name(one.plan_class)));
    check_equal(what + ": the floor", side.v_floor, one.v_floor);
    if (!check_equal(what + ": the samples", count(side.samples), count(one.samples))) {
      continue;
    }
    int differ = 0;
    for (int k = 0; k < count(one.samples); ++k) {
      const rammp::curb::ScheduleSample &a = one.samples[k];
      const rammp::curb::ScheduleSample &b = side.samples[k];
      differ += a.v != b.v || a.b != b.b || a.pitch_deg != b.pitch_deg ||
                        a.roll_deg != b.roll_deg || a.x[0] != b.x[0] || a.x[1] != b.x[1] ||
                        a.seat_x != b.seat_x || a.airborne_mask != b.airborne_mask
                    ? 1
                    : 0;
    }
    check_equal(what + text(": samples that differ (%s, floor %.1f; work %lld one at a time, %lld "
                            "side by side)",
                            rammp::curb::plan_class_name(one.plan_class), one.v_floor,
                            static_cast<long long>(one.plan_work),
                            static_cast<long long>(side.plan_work)),
                differ, 0);
  }
}

TEST_CASE("Curb.Planner.OnThreadsTheSame") {
  // A plan made on threads of the program's (rammp::Threads), several at once and each doing its
  // own work side by side, is the one made in turn on one thread: level, tilted and refused.
  const std::pair<const char *, bool> cases[] = {
      {"Square", true}, {"RoadFalls", true}, {"StreetGrade", false}, {"Oblique30", true}};
  std::vector<rammp::curb::PlannerInput> inputs;
  std::vector<rammp::curb::CurbSchedule> alone;
  for (const auto &[id, up] : cases) {
    inputs.push_back(plan_on(plan_scenario(id, up)));
    alone.push_back(rammp::curb::plan_crossing(inputs.back()));
  }
  rammp::Threads threads(3);
  rammp::Workers::use(&threads);
  const OnExit back([] { rammp::Workers::use(nullptr); });
  std::vector<rammp::curb::PlanTask> tasks(inputs.size());
  for (int i = 0; i < count(inputs); ++i) {
    tasks[i].launch(inputs[i]);
  }
  for (int i = 0; i < count(inputs); ++i) {
    const std::string what = text("%s %s", cases[i].first, cases[i].second ? "up" : "down");
    rammp::curb::CurbSchedule made;
    tasks[i].wait();
    check(what + ": made", tasks[i].take(made));
    const rammp::curb::CurbSchedule &one = alone[i];
    check_equal(what + ": the class", std::string(rammp::curb::plan_class_name(made.plan_class)),
                std::string(rammp::curb::plan_class_name(one.plan_class)));
    int differ = abs(count(made.samples) - count(one.samples));
    for (int k = 0; k < min(count(made.samples), count(one.samples)); ++k) {
      const rammp::curb::ScheduleSample &a = one.samples[k];
      const rammp::curb::ScheduleSample &b = made.samples[k];
      differ += a.v != b.v || a.b != b.b || a.pitch_deg != b.pitch_deg ||
                        a.roll_deg != b.roll_deg || a.x[0] != b.x[0] || a.x[1] != b.x[1] ||
                        a.seat_x != b.seat_x || a.airborne_mask != b.airborne_mask
                    ? 1
                    : 0;
    }
    check_equal(text("%s: samples that differ (%s, floor %.1f)", what,
                     rammp::curb::plan_class_name(one.plan_class), one.v_floor),
                differ, 0);
  }
}

TEST_CASE("Curb.Planner.CentreSearchWalksFromLevelIn") {
  // Curb.CentreSearchWalk: the search over the centre wheels' paths (here alone: no knots, no
  // no-walk plan) walks neither centre wheel before the level-in begins -- the executor holds the
  // drive stance's until then.
  AnySetting *walk = AnySetting::find("Curb.CentreSearchWalk");
  if (!check_there("Curb.CentreSearchWalk", walk)) {
    return;
  }
  const int was = static_cast<int>(walk->number());
  const OnExit at_end15([&] { walk->set_number(was); });
  walk->set_number(1);
  if (!check_equal("Curb.CentreSearchWalk set to 1", static_cast<int>(walk->number()), 1)) {
    return;
  }
  int searched = 0;
  const char *ids[] = {"Square", "Oblique30", "StreetGrade"};
  for (const char *id : ids) {
    for (const bool up : {true, false}) {
      rammp::curb::PlannerInput in = plan_on(plan_scenario(id, up));
      in.try_knots = false;
      in.try_no_walk = false;
      const std::string what = text("%s %s, the search alone", id, up ? "up" : "down");
      const rammp::curb::CurbSchedule s = plan_and_log(in, what);
      if (!s.is_valid() || count(s.samples) == 0) {
        note(what + ": no plan to look at");
        continue;
      }
      // (A plan made by the centre-path search, not by a fallback.)
      if (!s.centres_searched) {
        note(what + ": planned without the centre-path search");
        continue;
      }
      ++searched;
      double most = 0.0;
      for (const rammp::curb::ScheduleSample &sm : s.samples) {
        if (sm.s < s.level_in_from_s - 1e-6) {
          most = max(most, max(abs(sm.x[0] - s.samples[0].x[0]), abs(sm.x[1] - s.samples[0].x[1])));
        }
      }
      check(what + text(": the centre wheels walk %.2f cm before the level-in begins at %.1f cm",
                        most, s.level_in_from_s),
            most < 1e-6);
    }
  }
  // Something looked at: a broken search planning nothing would pass otherwise.
  check(text("the centre-path search planned %d of the 6 crossings", searched), searched > 0);
}

TEST_CASE("Curb.Executor.LoadCaps") {
  // The load caps worked out every tick (the kinematic robot takes no notice of them) change no
  // target: the run with them is the run without, tick for tick, but for their own lines. Each
  // wheel's cap follows its state -- none in the air, at least the floor carrying or landing -- and
  // the carrying wheels' shares carry the robot's weight. On the landing legs only
  // (Curb.LoadCapLegs 0, the default) and on every carrying leg (1).
  AnySetting *const legs_var = AnySetting::find("Curb.LoadCapLegs");
  if (!check_there("Curb.LoadCapLegs", legs_var)) {
    return;
  }
  const int legs_was = static_cast<int>(legs_var->number());
  const OnExit at_end16([&] { legs_var->set_number(static_cast<float>(legs_was)); });
  for (const int all_legs : {0, 1})
    for (const char *id : {"Square", "Oblique30"}) {
      legs_var->set_number(all_legs);
      if (!check_equal(text("Curb.LoadCapLegs set to %d", all_legs),
                       static_cast<int>(legs_var->number()), all_legs)) {
        continue;
      }
      for (const bool up : {true, false}) {
        const rammp::curb::PlannerInput in = plan_on(plan_scenario(id, up));
        const std::string what = text("%s %s, %s", id, up ? "up" : "down",
                                      all_legs ? "every carrying leg" : "landing legs");
        const rammp::curb::CurbSchedule s = plan_and_log(in, what);
        if (!check(text("%s: planned (%s)", what, s.summary), s.is_valid())) {
          continue;
        }
        rammp::curb::ExecDryRunOptions off;
        off.trace_every = 1;
        rammp::curb::ExecDryRunOptions on = off;
        on.load_caps = true;
        const rammp::curb::ExecDryRunResult a = rammp::curb::exec_dry_run(in, s, off);
        const rammp::curb::ExecDryRunResult b = rammp::curb::exec_dry_run(in, s, on);
        check(text("%s: both cross", what), a.done && b.done);
        check_equal(text("%s: as long", what), b.seconds, a.seconds);
        check(text("%s: tick for tick the same (%d / %d trace lines)", what, count(a.trace),
                   count(b.trace)),
              a.trace == b.trace);
        std::vector<std::string> b_log = b.log;
        std::erase_if(b_log, [](const std::string &line) { return mentions(line, "load cap"); });
        check(text("%s: the same log, but for the caps' lines", what), b_log == a.log);
        check_equal(text("%s: no caps without them", what), a.load_cap_ticks, 0);
        check(text("%s: caps worked out (%d ticks)", what, b.load_cap_ticks), b.load_cap_ticks > 0);
        check_equal(text("%s: every cap by its wheel's state", what), b.load_cap_rule_breaks, 0);
        check(text("%s: the shares carry the weight (at most %.3f N off)", what,
                   b.max_share_sum_err_n),
              b.max_share_sum_err_n < 1.0);
      }
    }
}

TEST_CASE("Curb.Planner.ShapedCentreWalk") {
  // The executor's centre walks on a made-up robot whose centre legs have hips (each turning a
  // made-up amount per cm of walk, its motor changing its rate no harder than 20 rad/s^2): a climb
  // taken at an angle, where the two centre wheels walk at different times and one turns back. As
  // before, a walk's command changes its rate in one tick; within the hips' acceleration
  // (Curb.HipAccelWalk) it changes no harder than its bound, the crossing is made all the same, and
  // with the plan's corners rounded (Curb.WalkSmoothSeconds) the command stays nearer the plan's
  // own walk.
  const rammp::curb::PlannerInput in = plan_on(plan_scenario("Oblique30", true));
  const rammp::curb::CurbSchedule s = plan_and_log(in, "Oblique30 up");
  if (!check("planned", s.is_valid())) {
    return;
  }
  rammp::curb::ExecDryRunOptions hips;
  hips.centre_hip_turn_per_cm_x = Vec2d(0.2, -0.05);
  hips.centre_hip_max_accel = Vec2d(20.0, 20.0);
  const double bound = 0.5 * 20.0 / 0.2; // cm/s^2
  // (Taken from where the command is from tick to tick, each a mean rate: the tick a walk ends in
  // is walked for a part of it, and its rate seems to change by up to half as much again.)
  const double seen = 1.5 * bound;
  rammp::curb::ExecDryRunResult plain, shaped, rounded, no_hips;
  {
    SettingFor share("Curb.HipAccelWalk", 0.0f);
    SettingFor smooth("Curb.WalkSmoothSeconds", 0.0f);
    if (!check("the switches are there", share.found() && smooth.found())) {
      return;
    }
    plain = exec_run_of("as before", in, s, hips);
  }
  {
    SettingFor share("Curb.HipAccelWalk", 0.5f);
    SettingFor smooth("Curb.WalkSmoothSeconds", 0.0f);
    shaped = exec_run_of("within the hips' acceleration", in, s, hips);
  }
  {
    SettingFor share("Curb.HipAccelWalk", 0.5f);
    SettingFor smooth("Curb.WalkSmoothSeconds", 0.1f);
    rounded = exec_run_of("within the hips' acceleration, the plan's corners rounded", in, s, hips);
    // Legs with no hips told (any other leg): nothing bounds their walk and nothing is rounded --
    // the old run.
    no_hips = rammp::curb::exec_dry_run(in, s, rammp::curb::ExecDryRunOptions());
  }
  note(text("the centre walks' commands changed their rate by %.0f cm/s^2 at most as before, %.0f "
            "within the hips' acceleration (bound %.0f), %.0f with the corners rounded; stood %.2f "
            "/ %.2f / %.2f cm off the plan's walk at most; the crossings took %.2f / %.2f / %.2f s",
            plain.max_centre_walk_accel_cm_s2, shaped.max_centre_walk_accel_cm_s2, bound,
            rounded.max_centre_walk_accel_cm_s2, plain.max_centre_walk_off_cm,
            shaped.max_centre_walk_off_cm, rounded.max_centre_walk_off_cm, plain.seconds,
            shaped.seconds, rounded.seconds));
  check(text("as before, a walk's command changes its rate in one tick (%.0f cm/s^2, the hips' "
             "bound %.0f)",
             plain.max_centre_walk_accel_cm_s2, bound),
        plain.max_centre_walk_accel_cm_s2 > 4.0 * bound);
  check(
      text(
          "within the hips' acceleration it changes no harder than the bound (%.1f of %.0f cm/s^2)",
          shaped.max_centre_walk_accel_cm_s2, bound),
      shaped.max_centre_walk_accel_cm_s2 > 0.0 && shaped.max_centre_walk_accel_cm_s2 <= seen);
  check(text("...with the corners rounded too (%.1f)", rounded.max_centre_walk_accel_cm_s2),
        rounded.max_centre_walk_accel_cm_s2 > 0.0 && rounded.max_centre_walk_accel_cm_s2 <= seen);
  // (As before the command runs a servo lag ahead of the plan's walk; bounded it comes up to that
  // lead more slowly, and with the corners rounded it is walked to the plan's mean about the place,
  // not the plan's own: three different walks.)
  check(text("the three walks differ: %.3f cm off the plan's walk at most as before, %.3f bounded, "
             "%.3f with the corners rounded",
             plain.max_centre_walk_off_cm, shaped.max_centre_walk_off_cm,
             rounded.max_centre_walk_off_cm),
        abs(shaped.max_centre_walk_off_cm - plain.max_centre_walk_off_cm) > 0.02 &&
            abs(rounded.max_centre_walk_off_cm - shaped.max_centre_walk_off_cm) > 0.02);
  check(text("slowing in time for where the plan's walk stops, the command never leaves the span "
             "the plan walks (%.3f and %.3f cm past it; %.3f as before)",
             shaped.max_centre_walk_past_cm, rounded.max_centre_walk_past_cm,
             plain.max_centre_walk_past_cm),
        shaped.max_centre_walk_past_cm <= 1e-6 && rounded.max_centre_walk_past_cm <= 1e-6 &&
            plain.max_centre_walk_past_cm <= 1e-6);
  check(text("the crossing takes no more than 0.25 s longer (%.2f and %.2f s against %.2f)",
             shaped.seconds, rounded.seconds, plain.seconds),
        shaped.seconds <= plain.seconds + 0.25 && rounded.seconds <= plain.seconds + 0.25);
  check(text("legs with no hips told are walked as before (%.0f cm/s^2, %.3f s against %.3f)",
             no_hips.max_centre_walk_accel_cm_s2, no_hips.seconds, plain.seconds),
        no_hips.max_centre_walk_accel_cm_s2 == plain.max_centre_walk_accel_cm_s2 &&
            no_hips.seconds == plain.seconds);
}

TEST_CASE("Curb.Planner.TheShapedWalkLeavesAPlannedStopsReposeToTheStop") {
  // A plan with a planned stop (centre wheels that walk only 2 cm/s): the plan's centre fore/aft
  // STEPS at the stop, by the re-pose it makes there at rest. A walk read ahead across that step --
  // by the mean about the place (Curb.WalkSmoothSeconds), or looking for where the walk ends --
  // begins the re-pose while the robot still rolls. Catches that: as each stop's rest begins, the
  // centre wheels' commands stand where the plan stops, the re-pose still to make; with the walk as
  // before 2026-11-26 (the switches off) as with it shaped and rounded.
  rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", false));
  in.tuning.center_shift_speed = 2.0f;
  in.tuning.max_planned_tilt_deg = 0.0f;
  const rammp::curb::CurbSchedule s = plan_and_log(in, "Square down, slow centre wheels");
  if (!check("a plan with a planned stop", s.is_valid() && s.planned_stops >= 1)) {
    return;
  }
  // How far the plan re-poses a centre wheel at a stop (the step in its fore/aft there).
  double step = 0.0;
  for (int k = 0; k + 1 < count(s.samples); ++k) {
    if (s.samples[k].stop) {
      step = max3(step, abs(s.samples[k + 1].x[0] - s.samples[k].x[0]),
                  abs(s.samples[k + 1].x[1] - s.samples[k].x[1]));
    }
  }
  if (!check(text("the plan re-poses a centre wheel at a stop by a step worth the name (%.2f cm)",
                  step),
             step >= 2.0)) {
    return;
  }
  rammp::curb::ExecDryRunOptions hips;
  hips.centre_hip_turn_per_cm_x = Vec2d(0.2, -0.05);
  hips.centre_hip_max_accel = Vec2d(20.0, 20.0);
  rammp::curb::ExecDryRunResult plain, rounded;
  {
    SettingFor share("Curb.HipAccelWalk", 0.0f);
    SettingFor smooth("Curb.WalkSmoothSeconds", 0.0f);
    if (!check("the switches are there", share.found() && smooth.found())) {
      return;
    }
    plain = exec_run_of("a planned stop, the walk as before", in, s, hips, /*expect_fluid=*/false);
  }
  {
    SettingFor share("Curb.HipAccelWalk", 1.0f);
    SettingFor smooth("Curb.WalkSmoothSeconds", 0.1f);
    rounded = exec_run_of("a planned stop, the walk shaped and rounded", in, s, hips,
                          /* expect_fluid= */ false);
  }
  note(text(
      "the plan re-poses %.2f cm at a stop; as the rest began the centre commands stood %.3f cm "
      "from the pose the plan stops in as before, %.3f shaped and rounded; %d and %d stops made",
      step, plain.counts.repose_before_stop_cm, rounded.counts.repose_before_stop_cm,
      plain.counts.planned_stops, rounded.counts.planned_stops));
  check(text("both runs make the plan's stops (%d and %d of %d) and finish",
             plain.counts.planned_stops, rounded.counts.planned_stops, s.planned_stops),
        plain.done && rounded.done && plain.counts.planned_stops >= s.planned_stops &&
            rounded.counts.planned_stops >= s.planned_stops);
  check(text("shaped and rounded: none of the re-pose is walked before the robot rests (%.3f cm of "
             "%.2f)",
             rounded.counts.repose_before_stop_cm, step),
        rounded.counts.repose_before_stop_cm <= 0.25);
  check(text("...no more of it than as before (%.3f cm then)", plain.counts.repose_before_stop_cm),
        rounded.counts.repose_before_stop_cm <= plain.counts.repose_before_stop_cm + 0.1);
}

// Catches: a seat height no crossing plans at kept all the same (no fallback planned, or the
// refusal at the rider's height put out); a fallback planned and put out where the rider's height
// plans; a refusal at both heights that loses the crossing height's own reason or plans anything;
// the fallback's plan not said to be one, or not why; the height and reach a plan holds the seat at
// not said; the sequential fallback (Curb.PlanForks 1) other than the forked one; and a plan made
// under min_stability_margin or past max_planned_tilt_deg (what lets a made plan stand at its
// height).
TEST_CASE("Curb.Planner.SeatFallsBackToTheCrossingHeight") {
  rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  in.tuning.leg_speed = 60.0f;
  in.tuning.leg_acceleration = 800.0f;
  in.tuning.center_shift_speed = 45.0f;
  rammp::curb::ModelSeat &seat = in.model.seat;
  seat.has = true;
  seat.zero_pivot = Vec2d(0.0, 30.0);
  seat.mechanism_mass_kg = 5.0;
  seat.payload_mass_kg = 40.0;
  seat.payload_offset = Vec2d(0.0, 40.0);
  seat.height_cm = 40.0;
  seat.x_range = Vec2d(-20.0, 27.0);
  seat.shift_speed_cm_s = 30.0;
  const Vec2d reach40 = seat.x_range;
  const auto with_fallback = [&](double rider_height, double fallback_height) {
    rammp::curb::PlannerInput out = in;
    out.model.seat.height_cm = rider_height;
    out.seat_fallback.set = true;
    out.seat_fallback.height_cm = fallback_height;
    out.seat_fallback.x_range = reach40;
    return out;
  };
  // A plan made keeps min_stability_margin and max_planned_tilt_deg: the planner refuses any that
  // does not, so a made plan at the rider's height is one the crossing may be held to, and only a
  // refusal falls back.
  const auto keeps = [&](const rammp::curb::CurbSchedule &plan, const std::string &what) {
    check(text("%s: made within MinStabilityMargin (%.2f cm, %.2f at least) and MaxPlannedTiltDeg "
               "(%.2f deg, %.2f at most)",
               what, plan.min_margin, in.tuning.min_stability_margin, plan.planned_max_tilt_deg,
               in.tuning.max_planned_tilt_deg),
          plan.min_margin >= in.tuning.min_stability_margin - 1e-6 &&
              plan.planned_max_tilt_deg <= in.tuning.max_planned_tilt_deg + 1e-6);
  };
  // The crossing at its own height, as before: the reference.
  const rammp::curb::CurbSchedule at40 = plan_and_log(in, "seated at 40 cm");
  if (!check(text("planned at 40 cm (%s)", at40.summary), at40.is_valid())) {
    return;
  }
  check("no fallback asked: held at its own height, said so",
        !at40.seat_fallback && at40.seat_height_cm == 40.0 && at40.seat_x_range == reach40);
  keeps(at40, "at 40 cm");

  // At the rider's 45 cm, 40 to fall back to: it plans, and is held there.
  const rammp::curb::PlannerInput rider45 = with_fallback(45.0, 40.0);
  const rammp::curb::CurbSchedule at45 = plan_and_log(rider45, "seated at the rider's 45 cm");
  check(text("the rider's 45 cm plans: held there (%s)", at45.summary),
        at45.is_valid() && !at45.seat_fallback && at45.seat_height_cm == 45.0);
  if (at45.is_valid()) {
    keeps(at45, "at the rider's 45 cm");
  }

  // The rider's seat ten metres up: no crossing plans there; the crossing's 40 cm is planned and
  // put out, and why.
  const rammp::curb::PlannerInput high = with_fallback(1000.0, 40.0);
  rammp::curb::PlannerInput alone = high;
  alone.seat_fallback = rammp::curb::PlannerInput::SeatFallback();
  const rammp::curb::CurbSchedule refused =
      plan_and_log(alone, "seated at 1000 cm, nothing to fall back to");
  check_not("(at 1000 cm alone: refused)", refused.is_valid());
  const auto fell = [&](const rammp::curb::CurbSchedule &plan, const std::string &what) {
    check(text("%s: fell back to the crossing's 40 cm (%s; %s)", what, plan.summary,
               plan.seat_fallback_why),
          plan.is_valid() && plan.seat_fallback && plan.seat_height_cm == 40.0 &&
              plan.seat_x_range == reach40 &&
              mentions(plan.seat_fallback_why, "no crossing plans with the seat at 1000.0 cm"));
    check(text("%s: ... the crossing's own plan at 40 cm", what),
          plan.plan_class == at40.plan_class && count(plan.samples) == count(at40.samples) &&
              nearly_equal(plan.v_floor, at40.v_floor, 1e-9) &&
              nearly_equal(plan.min_margin, at40.min_margin, 1e-9));
  };
  fell(plan_and_log(high, "seated at the rider's 1000 cm, 40 to fall back to"), "forked");
  {
    // The fallback planned after the first rather than beside it: the same.
    SettingFor one_fork("Curb.PlanForks", 1);
    fell(plan_and_log(high, "seated at the rider's 1000 cm, 40 to fall back to, one fork"),
         "one fork");
  }

  // Neither height plans: refused, with the fallback height's own reason and the rider's said with
  // it.
  rammp::curb::PlannerInput low1200 = high;
  low1200.model.seat.height_cm = 1200.0;
  low1200.seat_fallback = rammp::curb::PlannerInput::SeatFallback();
  const rammp::curb::CurbSchedule at1200 =
      plan_and_log(low1200, "seated at 1200 cm, nothing to fall back to");
  const rammp::curb::CurbSchedule neither =
      plan_and_log(with_fallback(1000.0, 1200.0), "seated at 1000 cm, 1200 to fall back to");
  check_not(text("neither height plans: refused (%s)", neither.summary), neither.is_valid());
  check("... not said to fall back", !neither.seat_fallback);
  check(
      text("... the fallback height's own reason, the rider's said with it (%s)", neither.summary),
      !at1200.is_valid() && neither.summary.starts_with(at1200.summary) &&
          mentions(neither.summary, "and no crossing plans with the seat at 1000.0 cm"));
  check("... held at the fallback's height", neither.seat_height_cm == 1200.0);
}

// Catches: a crossing whose seat is still on its way to the height the plan holds it at (taken over
// at the rider's, walked to the crossing's) levelling in -- and so lifting -- before it is there,
// or shifting the seat fore and aft meanwhile; and one with the seat there waiting all the same.
TEST_CASE("Curb.DryRun.LevelInWaitsForTheSeatHeight") {
  rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", true));
  in.tuning.leg_speed = 60.0f;
  in.tuning.leg_acceleration = 800.0f;
  in.tuning.center_shift_speed = 45.0f;
  rammp::curb::ModelSeat &seat = in.model.seat;
  seat.has = true;
  seat.zero_pivot = Vec2d(0.0, 30.0);
  seat.mechanism_mass_kg = 5.0;
  seat.payload_mass_kg = 40.0;
  seat.payload_offset = Vec2d(0.0, 40.0);
  seat.height_cm = 40.0;
  seat.x_range = Vec2d(-20.0, 27.0);
  seat.shift_speed_cm_s = 30.0;
  const rammp::curb::CurbSchedule s = plan_and_log(in, "seated at 40 cm");
  if (!check(text("planned (%s)", s.summary), s.is_valid())) {
    return;
  }
  // The seat 6 cm off where the plan begins it (toward the middle of its reach), so that it has
  // somewhere to shift to.
  rammp::curb::ExecDryRunOptions options;
  options.seat_start_off_cm = s.samples[0].seat_x - 6.0 >= seat.x_range.x() + 1.0 ? -6.0 : 6.0;
  const rammp::curb::ExecDryRunResult there = rammp::curb::exec_dry_run(in, s, options);
  note(text("the seat at the plan's height: the level-in began at %.3f s; done %d in %.2f s",
            there.level_in_begun_seconds, there.done, there.seconds));
  if (!check("(the seat at the plan's height: the crossing is done, levelled in)",
             there.done && there.level_in_begun_seconds >= 0.0)) {
    return;
  }
  // The seat on its way to the plan's height for a second past then.
  options.seat_to_height_seconds = there.level_in_begun_seconds + 1.0;
  const rammp::curb::ExecDryRunResult walking = rammp::curb::exec_dry_run(in, s, options);
  note(text("the seat on its way for %.3f s: the level-in began at %.3f s, the seat shifted %.3f "
            "cm meanwhile; done %d in %.2f s",
            options.seat_to_height_seconds, walking.level_in_begun_seconds,
            walking.seat_shifted_to_height_cm, walking.done, walking.seconds));
  check("the level-in waits for the seat's height",
        walking.level_in_begun_seconds >= options.seat_to_height_seconds - 1e-9);
  check("... the seat not shifted fore and aft meanwhile",
        walking.seat_shifted_to_height_cm <= 1e-9);
  check("... and the crossing done all the same", walking.done && !walking.faulted);
  check("the seat at the plan's height: no wait",
        there.level_in_begun_seconds < options.seat_to_height_seconds - 0.5);
}

// Catches: a crossing done with its seat within reach of its end but still on its way there: the
// drive mode it hands the robot to keeps the seat where it finds it, and stopped dead from 20 cm/s
// with its rider on it, it lifted the rear wheels.
TEST_CASE("Curb.DryRun.DoneWithTheSeatAtRest") {
  for (const bool up : {true, false}) {
    rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", up));
    in.tuning.leg_speed = 60.0f;
    in.tuning.leg_acceleration = 800.0f;
    in.tuning.center_shift_speed = 45.0f;
    in.tuning.servo_lag_seconds = 0.03f; // the seat close behind its command, as a strong one is
    rammp::curb::ModelSeat &seat = in.model.seat;
    seat.has = true;
    seat.zero_pivot = Vec2d(0.0, 30.0);
    seat.mechanism_mass_kg = 5.0;
    seat.payload_mass_kg = 40.0;
    seat.payload_offset = Vec2d(0.0, 40.0);
    seat.height_cm = 40.0;
    seat.x_range = Vec2d(-20.0, 27.0);
    seat.shift_speed_cm_s = 20.0;
    seat.shift_accel_cm_s2 = 60.0;
    const rammp::curb::CurbSchedule s = plan_and_log(in, up ? "up, seated" : "down, seated");
    if (!check(text("planned (%s)", s.summary), s.is_valid())) {
      return;
    }
    // Where the seat has furthest to go in Settle, the crossing waits for it alone.
    in.finish.valid = true;
    in.finish.has_seat_x = true;
    for (const double end : {-19.0, 0.0, 26.0}) {
      in.finish.seat_x = end;
      const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, {});
      note(text("%s, the seat to end at %+.0f: done %d in %.2f s, its command at %.1f cm/s then",
                up ? "up" : "down", end, r.done, r.seconds, r.seat_last_cm_s));
      check(text("%s, to %+.0f: done", up ? "up" : "down", end), r.done && !r.faulted);
      check(text("... the seat all but at rest (%.1f cm/s)", r.seat_last_cm_s),
            r.seat_last_cm_s <= 2.0 + 1e-6);
    }
  }
}

// Catches: a crossing onto a far side only just deep enough rolling on at speed while its seat and
// its legs settle, and off the other end of it: accepted 5 cm deeper than it needed, the front
// wheels were 38 cm past the end when it was done. And one whose seat measures off where it is sent
// (a linkage that sags) rolling on for ever.
TEST_CASE("Curb.DryRun.SettlesShortOfTheFarEnd") {
  for (const bool up : {true, false}) {
    rammp::curb::PlannerInput in = plan_on(plan_scenario("Square", up));
    in.tuning.leg_speed = 60.0f;
    in.tuning.leg_acceleration = 800.0f;
    in.tuning.center_shift_speed = 45.0f;
    rammp::curb::ModelSeat &seat = in.model.seat;
    seat.has = true;
    seat.zero_pivot = Vec2d(0.0, 30.0);
    seat.mechanism_mass_kg = 5.0;
    seat.payload_mass_kg = 40.0;
    seat.payload_offset = Vec2d(0.0, 40.0);
    seat.height_cm = 40.0;
    seat.x_range = Vec2d(-20.0, 27.0);
    seat.shift_speed_cm_s = 20.0;
    seat.shift_accel_cm_s2 = 60.0;
    in.finish.valid = true;
    in.finish.has_seat_x = true;
    in.finish.seat_x = 26.0;
    auto run = [&](const char *what, const rammp::curb::ExecDryRunOptions &options) {
      const rammp::curb::CurbSchedule s = plan_and_log(in, up ? "up, seated" : "down, seated");
      check(text("planned (%s)", s.summary), s.is_valid());
      const rammp::curb::ExecDryRunResult r = rammp::curb::exec_dry_run(in, s, options);
      double foremost = 0.0;
      for (const double past : r.final_past_edge_cm) {
        foremost = max(foremost, past);
      }
      note(text("%s, %s: done %d in %.2f s, the front wheels %.1f cm past the edge",
                up ? "up" : "down", what, r.done, r.seconds, foremost));
      check(text("%s, %s: done", up ? "up" : "down", what), r.done && !r.faulted);
      return foremost;
    };
    const double open = run("no end in view", {});
    // Its end seen nearer than that: well before the seat is home, and about where the last wheels
    // take their load.
    in.terrain.far_depth_observed = true;
    for (const double nearer : {20.0, 45.0}) {
      in.terrain.far_depth_cm = static_cast<float>(open - nearer);
      const double kept = run("its end in view", {});
      check(text("... kept short of it (%.1f of %.1f cm)", kept, in.terrain.far_depth_cm),
            kept <= in.terrain.far_depth_cm - 5.0);
    }
    // And turning with the rider's stick on its way there: no corner swings out over it meanwhile.
    in.terrain.far_depth_cm = static_cast<float>(open - 60.0);
    rammp::curb::ExecDryRunOptions turning;
    double furthest = 0.0;
    turning.stick_turn = [&furthest](double, const Executor &e) {
      for (const rammp::curb::ExecWheel &w : e.get_wheels()) {
        furthest = max(furthest, static_cast<double>(w.past_edge_cm));
      }
      return 0.4;
    };
    run("its end in view, turning", turning);
    check(text("... kept short of it all the way (a hub at %.1f of %.1f cm)", furthest,
               in.terrain.far_depth_cm),
          furthest <= in.terrain.far_depth_cm - 11.5);
    in.terrain.far_depth_observed = false;
    rammp::curb::ExecDryRunOptions sagged;
    sagged.mismeasure = [](rammp::curb::ExecMeasure &m, const rammp::curb::Executor &, double) {
      m.seat.pivot[0] -= 2.5;
    };
    const double off = run("the seat measured 2.5 cm off", sagged);
    check(text("... not for ever (%.0f cm, %.0f with it right)", off, open), off < open + 120.0);
  }
}
