// The one interface of the curb's planners, the check their plans are held to, and the simple one
// ("steady") beside the per-wheel search. On the made-up robot and curbs of made_up_robot.hpp.

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "check.hpp"
#include "made_up_robot.hpp"

#include "rammp_curb/check_plan.hpp"
#include "rammp_curb/curb_planner.hpp"
#include "rammp_curb/executor.hpp"
#include "rammp_curb/plan_parts.hpp"
#include "rammp_curb/plan_task.hpp"
#include "rammp_curb_sim/dry_run.hpp"
#include "rammp_support/setting.hpp"
#include "rammp_support/text.hpp"
#include "rammp_support/threads.hpp"

using namespace rammp;
using namespace rammp::test;
using namespace rammp::curb;
using namespace rammp::curb::made_up;

namespace {
struct Curb {
  const char *id;
  bool up;
};
/** What the per-wheel planner's tests cross. */
const Curb kCurbs[] = {
    {"Square", true},          {"Square", false},        {"Oblique30", true},
    {"Oblique30", false},      {"ObliqueNeg30", true},   {"ObliqueNeg30", false},
    {"RoadFalls", true},       {"RoadFalls", false},     {"StreetGrade", false},
    {"SidewalkRises", true},   {"SidewalkRises", false}, {"SidewalkTwisted", true},
    {"SidewalkTwisted", false}};

std::string name_of(const Curb &curb) {
  return text("%s %s", std::string(curb.id), std::string(curb.up ? "up" : "down"));
}

/** Everything check_plan finds wrong, said. */
void passes(const std::string &what, const PlannerInput &in, const CurbSchedule &plan) {
  const PlanCheck found = check_plan(in, plan);
  for (const std::string &wrong : found.wrong) {
    note(text("%s: %s", what, wrong));
  }
  check_equal(what + ": things wrong with the plan", found.num_wrong, 0);
}

bool same_plan(const CurbSchedule &a, const CurbSchedule &b) {
  bool same = a.plan_class == b.plan_class && a.v_floor == b.v_floor &&
              a.min_margin == b.min_margin && a.plan_work == b.plan_work &&
              count(a.samples) == count(b.samples) && count(a.wheels) == count(b.wheels);
  for (int k = 0; same && k < count(a.samples); ++k) {
    const ScheduleSample &p = a.samples[k], &q = b.samples[k];
    same = p.v == q.v && p.v_drive == q.v_drive && p.b == q.b && p.x[0] == q.x[0] &&
           p.x[1] == q.x[1] && p.pitch_deg == q.pitch_deg && p.roll_deg == q.roll_deg &&
           p.seat_x == q.seat_x && p.airborne_mask == q.airborne_mask && p.margin == q.margin;
  }
  for (int i = 0; same && i < count(a.wheels); ++i) {
    const WheelPlan &p = a.wheels[i], &q = b.wheels[i];
    same = p.s_lift_start == q.s_lift_start && p.s_land == q.s_land && p.s_loaded == q.s_loaded &&
           p.must_be_down_mask == q.must_be_down_mask;
  }
  return same;
}

/** The first sample with a wheel off the ground, and the last. */
int first_up(const CurbSchedule &p) {
  int k = 0;
  while (p.samples[k].airborne_mask == 0) {
    ++k;
  }
  return k;
}
int last_up(const CurbSchedule &p) {
  int k = count(p.samples) - 1;
  while (p.samples[k].airborne_mask == 0) {
    --k;
  }
  return k;
}
/** Every sample from k on changed. */
void from(CurbSchedule &p, int k, const std::function<void(ScheduleSample &)> &change) {
  for (; k < count(p.samples); ++k) {
    change(p.samples[k]);
  }
}
PlannerInput with_seat(PlannerInput in, double speed) {
  ModelSeat &seat = in.model.seat;
  seat.has = true;
  seat.zero_pivot = Vec2d(0.0, 30.0);
  seat.mechanism_mass_kg = 5.0;
  seat.payload_mass_kg = 40.0;
  seat.payload_offset = Vec2d(0.0, 40.0);
  seat.height_cm = 45.0;
  seat.x_range = Vec2d(-20.0, 20.0);
  seat.shift_speed_cm_s = speed;
  return in;
}

/** A planner whose plans are what a test makes of them. */
class Made final : public CurbPlanner {
public:
  using Make = std::function<CurbSchedule(const PlannerInput &)>;
  Made(const char *name, Make make)
      : CurbPlanner(name, "a test's")
      , make_(std::move(make)) {}

protected:
  CurbSchedule make(const PlannerInput &in) const override { return make_(in); }

private:
  Make make_;
};
} // namespace

TEST_CASE("Curb.CurbPlanner.FoundByName") {
  check("the per-wheel one by its name", CurbPlanner::find("per-wheel") == &per_wheel_planner());
  check("whatever its letters' case", CurbPlanner::find("Steady") == &steady_planner());
  check("none of a name there is not", CurbPlanner::find("steadyish") == nullptr);
  check("nor of none", CurbPlanner::find("") == nullptr);
  auto how_many = [] {
    int n = 0;
    for (const CurbPlanner *p = CurbPlanner::first(); p; p = p->next()) {
      check(text("'%s' says what it is", std::string(p->name())), !p->help().empty());
      check(text("'%s' is found by its name", std::string(p->name())),
            CurbPlanner::find(p->name()) == p);
      ++n;
    }
    return n;
  };
  const int before = how_many();
  {
    const Made one("one", {}), two("two", {}), three("three", {});
    check_equal("three more", how_many(), before + 3);
    {
      const Made four("four", {});
      check("one more", CurbPlanner::find("four") == &four);
    }
    check("gone with it", CurbPlanner::find("four") == nullptr);
    check("the others there still", CurbPlanner::find("two") == &two);
  }
  check_equal("as many as there were", how_many(), before);
}

TEST_CASE("Curb.CurbPlanner.PerWheelIsPlanCrossing") {
  // The per-wheel search behind the interface is plan_crossing, to the last bit, wherever a planner
  // is not named: the interface, the task, the dry run's re-plans.
  for (const Curb &curb : {Curb{"Oblique30", true}, Curb{"SidewalkRises", false}}) {
    const PlannerInput in = plan_on(plan_scenario(curb.id, curb.up));
    const CurbSchedule direct = plan_crossing(in);
    check(name_of(curb) + ": planned", direct.is_valid());
    check(name_of(curb) + ": the same plan",
          same_plan(direct, per_wheel_planner().plan(in)) && direct.planner == "per-wheel");
    PlanTask task;
    task.launch(in);
    task.wait();
    CurbSchedule made;
    check(name_of(curb) + ": the same from a task", task.take(made) && same_plan(direct, made));
  }
}

TEST_CASE("Curb.CurbPlanner.PlansPassTheCheck") {
  // The check, by none of the planner's own verification, finds nothing wrong with its plans.
  for (const Curb &curb : kCurbs) {
    const PlannerInput in = plan_on(plan_scenario(curb.id, curb.up));
    const CurbSchedule plan = per_wheel_planner().plan(in);
    check(name_of(curb) + ": planned", plan.is_valid());
    passes(name_of(curb), in, plan);
  }
}

TEST_CASE("Curb.CurbPlanner.PlansWithStopsAndSmoothingPass") {
  // Where the search smooths its speeds, or stops on the way, its good plans pass too, and are
  // driven: what is made of it is not refused for what it is.
  int stops = 0;
  for (const float smoothing : {0.0f, 10.0f}) {
    for (const bool up : {true, false}) {
      PlannerInput in = plan_on(plan_scenario("Square", up));
      in.tuning.speed_smoothing_cm = smoothing;
      in.tuning.max_planned_tilt_deg = 0.0f;
      in.tuning.min_stability_margin = 5.0f;
      in.tuning.min_speed_fraction = 0.6f;
      const CurbSchedule plan = per_wheel_planner().plan(in);
      const std::string what = text("%s, smoothed over %.0f cm", std::string(up ? "up" : "down"),
                                    static_cast<double>(smoothing));
      note(text("%s: %s", what, plan.summary));
      if (check(what + ": planned", plan.is_valid())) {
        stops += plan.planned_stops;
        passes(what, in, plan);
        check(what + ": and driven", rehearse_plan(in, plan).is_ok());
      }
    }
  }
  check(text("%d planned stops among them", stops), stops >= 4);
}

TEST_CASE("Curb.CurbPlanner.TestedPlan") {
  // A plan either test finds something wrong with comes back a refusal that says what; any other as
  // it is.
  const PlannerInput in = plan_on(plan_scenario("Square", true));
  const CurbSchedule good = plan_crossing(in);
  REQUIRE(good.is_valid());
  check("a good one as it is", same_plan(good, tested_plan(in, good)));
  CurbSchedule late = good;
  for (WheelPlan &w : late.wheels) {
    w.s_lift_start = w.leg == kPlanFl ? w.s_clear - 1.0 : w.s_lift_start;
  }
  const CurbSchedule refused = tested_plan(in, late);
  check("a late one refused", !refused.is_valid());
  const PlanCheck found = check_plan(in, late);
  check(text("saying so: %s", refused.summary),
        !found.wrong.empty() && refused.summary.find(found.wrong.front()) != std::string::npos);
  check("its work kept", refused.plan_work == good.plan_work);
  check("and its lines, with what is wrong",
        count(refused.lines) > count(good.lines) && refused.lines.back().starts_with("wrong: "));
  const CurbSchedule again = tested_plan(in, refused);
  check("a refusal as it is",
        again.summary == refused.summary && count(again.lines) == count(refused.lines));
}

TEST_CASE("Curb.CurbPlanner.LeadOfALift") {
  // How long a lift takes: longer with the chassis coming down on its leg meanwhile, and longer the
  // slower the robot is driven where the leg takes the wheel forward as it rises.
  const PlannerInput in = plan_on(plan_scenario("Oblique30", true));
  const CurbSchedule plan = plan_crossing(in);
  REQUIRE(plan.is_valid());
  std::vector<double> x[2], b, v;
  for (const ScheduleSample &s : plan.samples) {
    x[0].push_back(s.x[0]);
    x[1].push_back(s.x[1]);
    b.push_back(s.b);
    v.push_back(s.v_drive);
  }
  const PlanModel m(in);
  const double ds = plan.sample_cm;
  const PlanPaths paths{{x[0], x[1]}, b, true, ds};
  int forward = 0;
  for (const WheelPlan &w : plan.wheels) {
    const WheelMove g = wheel_move(in, m, w.leg, w.d_up, w.d_down, paths);
    auto lead = [&](const LiftWay &way) {
      return lift_lead_seconds(g, way, g.speed_up, in.tuning, ds);
    };
    const std::string what = plan_leg_name[w.leg];
    const double at = lead({30.0, 30.0});
    // (A rise at 30 cm/s of a leg that has 10 cm/s of the chassis to take up as well.)
    const double sinking = lead({30.0, 30.0, 10.0});
    check(text("%s: %.2f s, and %.2f with the chassis coming down", what, at, sinking),
          sinking > at + 0.1 * (g.z_top - g.z_plant) / 30.0);
    const double slow = lead({3.0, 30.0});
    if (g.goes_forward()) {
      ++forward;
      check(text("%s: %.2f s driven to the edge at 3 cm/s", what, slow), slow > at + 0.05);
    } else {
      check_equal(text("%s: driven slowly, no other", what), slow, at, 1e-9);
    }
    // The way of its own lift: no slower than the plan is anywhere on it, and the chassis' own.
    const LiftWay way = lift_way(g, v, b, w.t_lift, 35.0, ds);
    check(text("%s: comes to the edge at %.1f cm/s", what, way.to_window),
          way.to_window > 0.0 && way.to_window <= v[g.k_up] + 1e-9);
    check(text("%s: the chassis comes down at %.1f cm/s", what, way.sinking),
          way.sinking >= 0.0 &&
              way.sinking * w.t_lift >=
                  b[clamp(round_to_int(w.s_lift_start / ds), 0, count(b) - 1)] - b[g.k_up] - 0.5);
    std::vector<double> falling = b;
    for (int k = 0; k < count(falling); ++k) {
      falling[k] = 100.0 - 0.2 * k * ds;
    }
    const LiftWay down = lift_way(g, std::vector<double>(v.size(), 20.0), falling, 0.5, 20.0, ds);
    check_equal(text("%s: a chassis coming down 0.2 cm a cm, at 20 cm/s", what), down.sinking, 4.0,
                0.3);
  }
  check(text("%d wheels go forward as they rise", forward), forward > 0);
}

TEST_CASE("Curb.CurbPlanner.RisingOverAChassisComingDown") {
  // A lift begun long before its window is at its height there, though the chassis comes down on its
  // leg all the while: the leg is sent to where that will be a servo lag on.
  const PlannerInput in = plan_on(plan_scenario("Square", true));
  const CurbSchedule plan = plan_crossing(in);
  REQUIRE(plan.is_valid());
  const PlanModel m(in);
  const double ds = plan.sample_cm;
  std::vector<double> x[2], still, sinking, v;
  for (const ScheduleSample &s : plan.samples) {
    x[0].push_back(s.x[0]);
    x[1].push_back(s.x[1]);
    still.push_back(plan.samples[0].b);
    sinking.push_back(plan.samples[0].b + 2.0 - 0.02 * s.s);
    v.push_back(20.0);
  }
  for (const WheelPlan &w : plan.wheels) {
    if (!m.is_centre(w.leg)) {
      continue; // (Its window does not move with the chassis' height.)
    }
    double over[2] = {};
    for (const bool sinks : {false, true}) {
      const PlanPaths paths{{x[0], x[1]}, sinks ? sinking : still, true, ds};
      const WheelMove g = wheel_move(in, m, w.leg, w.d_up, w.d_down, paths);
      over[sinks] = rising(m, w.leg, g, w.d_up, g.k_up * ds - 30.0, g.speed_up, v, paths).over_edge;
    }
    check_equal(text("%s: as far over the edge", std::string(plan_leg_name[w.leg])), over[1],
                over[0], 0.02);
  }
}

TEST_CASE("Curb.CurbPlanner.EndsWithItsCentreWheelsHome") {
  // A plan cut short as its last wheel takes its load, its centre wheels far from home, is not one;
  // nor is one refused for a centre wheel too slow to get there.
  const PlannerInput in = plan_on(plan_scenario("Square", true));
  CurbSchedule cut = plan_crossing(in);
  REQUIRE(cut.is_valid());
  double last = 0.0;
  for (const WheelPlan &w : cut.wheels) {
    last = max(last, w.s_loaded);
  }
  const auto end = std::find_if(cut.samples.begin(), cut.samples.end(),
                                [&](const ScheduleSample &s) { return s.s >= last + 1.0; });
  cut.samples.erase(end, cut.samples.end());
  const PlanModel m(in);
  double off = 0.0;
  for (int i = 0; i < m.num_legs(); ++i) {
    if (m.is_centre(i)) {
      off = cut.samples.back().x[m.side(i)] - in.legs[i].measured.x();
    }
  }
  const PlanCheck found = check_plan(in, cut);
  check(text("its centre wheels %+.1f cm from home: said (%s)", off,
             found.wrong.empty() ? std::string("nothing") : found.wrong.front()),
        abs(off) > 5.0 && std::any_of(found.wrong.begin(), found.wrong.end(), [](const auto &what) {
          return what.find("it ends with the") != std::string::npos;
        }));
  PlannerInput slow = in;
  slow.tuning.center_shift_speed = 4.0f;
  const CurbSchedule plan = per_wheel_planner().plan(slow);
  check(text("walked at 4 cm/s: planned (%s)", plan.summary), plan.is_valid());
}

TEST_CASE("Curb.CurbPlanner.RehearsedOnTheGroundItStandsOn") {
  // What the robot measures of itself puts it over the ground it sees, or into it, or leaning on it:
  // it stands on it all the same, and is not refused for it.
  for (const bool up : {true, false}) {
    const PlannerInput level = plan_on(plan_scenario("Square", up));
    auto planned = [&](const PlannerInput &in, const char *what) {
      const CurbSchedule plan = per_wheel_planner().plan(in);
      check(text("%s, %s, %+.1f cm over the ground, leaning %.1f / %.1f deg: planned (%s)",
                 std::string(up ? "up" : "down"), std::string(what), in.origin_z - level.origin_z,
                 in.attitude_deg.x(), in.attitude_deg.y(), plan.summary),
            plan.is_valid());
    };
    for (const double over : {-1.2, -0.7, 0.7, 1.0, 1.3}) {
      PlannerInput in = level;
      in.origin_z += over;
      planned(in, "its height off");
    }
    for (const Vec2d &lean : {Vec2d(0.7, 0.0), Vec2d(-0.7, 0.0), Vec2d(0.0, 1.0)}) {
      PlannerInput in = level;
      in.attitude_deg = lean;
      planned(in, "its lean off");
    }
    for (const double side : {-1.0, 1.0}) {
      // Both, and one side's wheels further off than the executor takes up: they come within that as
      // it is set down on the others.
      PlannerInput in = level;
      in.origin_z += 1.7;
      in.attitude_deg = Vec2d(0.0, 1.4 * side);
      planned(in, "both off");
      // The others, nearly in a row, do not say how it leans: some millimetres between them would be
      // eleven degrees.
      in = level;
      in.origin_z += 1.4;
      in.attitude_deg = Vec2d(0.0, 1.4 * side);
      for (int i = 0; i < count(in.legs); ++i) {
        const bool centre = in.model.legs[i].axle == Axle::CENTER;
        const bool near_side = in.model.legs[i].y * side < 0.0;
        PlannerLeg &leg = in.legs[i];
        leg.measured[1] += leg.preload_cm + (centre == near_side ? 0.2 : -0.2);
      }
      planned(in, "its legs off too");
    }
  }
}

TEST_CASE("Curb.CurbPlanner.SmoothedUnderItsSeat") {
  // The drive slowed under the seat's shift, and that smoothed over a length: planned as without.
  for (const float smoothing : {0.0f, 20.0f, 45.0f}) {
    PlannerInput in = with_seat(plan_on(plan_scenario("Square", true)), 25.0);
    in.model.seat.fore_slow_down_cm_s = 25.0;
    in.tuning.speed_smoothing_cm = smoothing;
    const CurbSchedule plan = per_wheel_planner().plan(in);
    check(text("smoothed over %.0f cm: planned (%s)", static_cast<double>(smoothing), plan.summary),
          plan.is_valid());
  }
  // Slowed by no more than the seat shifts at, where the drive may be slowed by more; and its seat
  // where it can follow, a quick one's too, for which the rounds of the two do not settle.
  for (const double shift : {15.0, 18.0, 22.0, 33.0}) {
    PlannerInput in = with_seat(plan_on(plan_scenario("Square", true)), shift);
    in.model.seat.fore_slow_down_cm_s = 25.0;
    const CurbSchedule plan = per_wheel_planner().plan(in);
    check(text("a seat at %.0f cm/s: planned (%s)", shift, plan.summary), plan.is_valid());
  }
}

TEST_CASE("Curb.CurbPlanner.PerWheelLiftsInTime") {
  // Driven slowly, with quick legs and lazy ones and lifts eased: every plan it makes passes, where
  // a corner's wheel comes to the edge by its own rise and the chassis comes down as wheels lift.
  int planned = 0, all = 0;
  for (const Curb &curb : {Curb{"Oblique30", true}, Curb{"ObliqueNeg30", true},
                           Curb{"Oblique30", false}, Curb{"SidewalkTwisted", true}}) {
    for (const float drive : {10.0f, 20.0f, 50.0f}) {
      for (const float ease : {0.0f, 0.4f}) {
        PlannerInput in = plan_on(plan_scenario(curb.id, curb.up));
        in.tuning.drive_speed = drive;
        in.tuning.lift_ease_seconds = ease;
        in.tuning.leg_speed = ease > 0.0f ? 40.0f : 20.0f;
        const CurbSchedule plan = per_wheel_planner().plan(in);
        const std::string what = text("%s at %.0f cm/s, eased %.1f s", name_of(curb),
                                      static_cast<double>(drive), static_cast<double>(ease));
        ++all;
        planned += plan.is_valid();
        check(text("%s: planned (%s)", what, plan.summary),
              plan.is_valid() || plan.summary.find("does not pass the check") == std::string::npos);
      }
    }
  }
  check(text("%d of %d planned", planned, all), planned == all);
}

TEST_CASE("Curb.CurbPlanner.PerWheelLevelsInInTime") {
  // Legs slow to get going: the chassis goes to the height the crossing wants no faster than they
  // take it there in the level-in's time.
  for (const Curb &curb : {Curb{"Square", true}, Curb{"Square", false}, Curb{"RoadFalls", true}}) {
    for (const float acceleration : {60.0f, 90.0f}) {
      PlannerInput in = plan_on(plan_scenario(curb.id, curb.up));
      in.tuning.leg_speed = 19.0f;
      in.tuning.leg_acceleration = acceleration;
      const CurbSchedule plan = per_wheel_planner().plan(in);
      check(text("%s, %.0f cm/s^2: planned (%s)", name_of(curb), static_cast<double>(acceleration),
                 plan.summary),
            plan.is_valid());
    }
  }
}

TEST_CASE("Curb.CurbPlanner.PerWheelWaitsForItsSeat") {
  // A slow seat: the crossing slowed until it is where the robot stands with it, however many
  // rounds that takes, or another plan that asks less of it; or refused, for it.
  int planned = 0, all = 0;
  for (const Curb &curb : {Curb{"Square", true}, Curb{"Square", false}, Curb{"Oblique30", true},
                           Curb{"SidewalkRises", false}}) {
    for (const double speed : {3.0, 5.0, 8.0, 15.0}) {
      const PlannerInput in = with_seat(plan_on(plan_scenario(curb.id, curb.up)), speed);
      const CurbSchedule plan = per_wheel_planner().plan(in);
      const std::string what = text("%s, the seat at %.0f cm/s", name_of(curb), speed);
      ++all;
      if (!plan.is_valid()) {
        check(text("%s: refused for it (%s)", what, plan.summary),
              plan.summary.find("the seat") != std::string::npos);
        continue;
      }
      ++planned;
      double least = 1e9, most = -1e9;
      for (const ScheduleSample &s : plan.samples) {
        least = min(least, s.seat_x);
        most = max(most, s.seat_x);
      }
      check(text("%s: as it is planned to (%.1f to %.1f cm)", what, least, most),
            plan.seat_planned || most - least < 0.01);
    }
  }
  check(text("%d of %d planned", planned, all), planned >= all - 1);
  // With the one walk to plan it with, none: slowed round after round until the seat is there. And
  // of two walks the one whose seat is there, though the other's floor is the faster.
  const SettingFor no_hand_off("Curb.ClimbCentreHandOff", 0);
  for (const bool knots : {false, true}) {
    PlannerInput in = with_seat(plan_on(plan_scenario("Square", true)), 5.0);
    in.model.seat.x_range[1] = 27.0;
    in.model.seat.height_cm = 40.0;
    in.tuning.leg_speed = 60.0f;
    in.tuning.leg_acceleration = 800.0f;
    in.try_knots = in.try_search = knots;
    const CurbSchedule plan = per_wheel_planner().plan(in);
    check(text("%s: planned with its seat (%s)", std::string(knots ? "all walks" : "no walk"),
               plan.summary),
          plan.is_valid() && plan.seat_planned);
  }
  // And one there is no time for: a plan is made, and does not get past the tests.
  {
    PlannerInput in = with_seat(plan_on(plan_scenario("Oblique30", true)), 5.0);
    in.model.seat.x_range[1] = 27.0;
    in.model.seat.height_cm = 40.0;
    const CurbSchedule plan = per_wheel_planner().plan(in);
    check(text("too slow a seat: %s", plan.summary),
          !plan.is_valid() && plan.summary.find("does not pass the check") != std::string::npos);
  }
  // And one that stops on the way.
  int stops = 0;
  for (const bool up : {true, false}) {
    PlannerInput in = with_seat(plan_on(plan_scenario("Square", up)), 12.0);
    in.tuning.max_planned_tilt_deg = 0.0f;
    in.tuning.min_stability_margin = 6.0f;
    in.tuning.min_speed_fraction = 0.8f;
    const CurbSchedule plan = per_wheel_planner().plan(in);
    note(text("%s: %s", std::string(up ? "up" : "down"), plan.summary));
    check(text("%s, stopping: planned (%s)", std::string(up ? "up" : "down"), plan.summary),
          plan.is_valid());
    stops += plan.planned_stops > 0 && plan.seat_planned;
  }
  check(text("%d with a stop, and with its seat", stops), stops > 0);
}

TEST_CASE("Curb.CurbPlanner.SteadyCrosses") {
  // The simple planner's plans: level, at one speed; they pass the check, and robots that lag cross
  // by them, kinematically and with the executor.
  int planned = 0;
  for (const Curb &curb : kCurbs) {
    const std::string what = name_of(curb);
    const PlannerInput in = plan_on(plan_scenario(curb.id, curb.up));
    const CurbSchedule plan = steady_planner().plan(in);
    note(text("%s: %s", what, plan.summary));
    check(what + ": says who planned it", plan.planner == "steady");
    if (!plan.is_valid()) {
      check(what + ": a refusal says why", !plan.summary.empty() && count(plan.lines) > 1);
      continue;
    }
    ++planned;
    check(what + ": level", plan.plan_class == PlanClass::LEVEL);
    passes(what, in, plan);
    const DryRunResult dry = dry_run(in, plan);
    check(what + ": the dry run gets across", dry.completed);
    check_equal(what + ": its stops", dry.stops, 0);
    check_equal(what + ": wheels on the edge", dry.keep_off_violations + dry.forbidden_sets, 0);
    check(text("%s: its wheels over the terrain (%.2f cm)", what, dry.min_swing_clearance_cm),
          dry.min_swing_clearance_cm >= 0.0);
    check(text("%s: it stands (%.2f cm)", what, dry.min_margin_cm), dry.min_margin_cm >= 0.0);
    ExecDryRunOptions options;
    options.planner = &steady_planner();
    const ExecDryRunResult run = exec_dry_run(in, plan, options);
    check(text("%s: the executor crosses (%s)", what, run.fault_why), run.done && !run.faulted);
    check(text("%s: with %.2f cm", what, run.min_margin_cm), run.min_margin_cm >= 0.0);
  }
  check(text("%d of them planned", planned), planned >= 9);
}

TEST_CASE("Curb.CurbPlanner.SteadyOfAnyStart") {
  // Rolling in, tilted, a corner held up: planned and passing, or refused with why.
  const Terrain curb = plan_scenario("Oblique30", true);
  int planned = 0;
  for (int from = 0; from < 24; ++from) {
    PlannerInput in = plan_on(curb);
    in.entry_speed_cm_s = 10.0 * (from % 4);
    in.origin = Vec2d(12.0 * (from / 4 % 3), 0.0);
    if (from >= 12) {
      in.attitude_deg = Vec2d(2.0, -1.0);
      in.legs[kPlanFl].off_ground = true;
      in.legs[kPlanFl].measured[1] += 3.0;
      in.legs[kPlanFl].measured[0] =
          in.model.legs[kPlanFl].four_bar.x_at(in.legs[kPlanFl].measured.y());
    }
    const CurbSchedule plan = steady_planner().plan(in);
    const std::string what = text("start %d", from);
    if (check(what + ": a plan, or why not", plan.is_valid() || !plan.summary.empty()) &&
        plan.is_valid()) {
      ++planned;
      passes(what, in, plan);
      check_equal(what + ": from the speed it moves at", plan.samples[0].v, in.entry_speed_cm_s,
                  1e-6);
    }
  }
  check(text("%d of 24 planned", planned), planned >= 16);
}

TEST_CASE("Curb.CurbPlanner.WhatIsWrongIsRefused") {
  // A planner whose plan is not one to drive: refused, with what is wrong, and nothing to drive in
  // it.
  const PlannerInput in = plan_on(plan_scenario("Square", true));
  using Break = std::function<void(CurbSchedule &)>;
  const std::pair<const char *, Break> breaks[] = {
      {"no samples", [](CurbSchedule &p) { p.samples.clear(); }},
      {"a height that is no number",
       [](CurbSchedule &p) { p.samples[90].b = nan_reading<double>(); }},
      {"the chassis too high",
       [](CurbSchedule &p) {
         for (ScheduleSample &s : p.samples) {
           s.b += 15.0;
         }
       }},
      {"another curb's",
       [](CurbSchedule &p) { p = steady_planner().plan(plan_on(plan_scenario("Square", false))); }},
  };
  for (const auto &[what, spoil] : breaks) {
    const Made planner("spoilt", [&](const PlannerInput &asked) {
      CurbSchedule p = steady_planner().plan(asked);
      spoil(p);
      return p;
    });
    const CurbSchedule out = planner.plan(in);
    note(text("%s: %s", std::string(what), out.summary));
    check(text("%s: refused", std::string(what)), !out.is_valid());
    check(text("%s: with what is wrong", std::string(what)),
          out.summary.find("does not pass the check") != std::string::npos);
    check(text("%s: and nothing to drive", std::string(what)),
          out.samples.empty() && out.wheels.empty() && out.planner == "spoilt");
    Executor executor;
    std::string why;
    check(text("%s: nor does the executor", std::string(what)),
          !executor.begin(in, out, ExecMeasure(), why));
  }
}

namespace {
/**
 * What a plan says of itself made true of what it has come to: the sets off the ground, the margins,
 * the corridor, the rests and the totals. So a plan with one thing wrong with it has that wrong, not
 * its figures.
 */
void say_right(const PlannerInput &in, CurbSchedule &p) {
  PlannerInput at = in;
  at_plan_origin(at, p);
  const PlanModel m(at);
  const int num = count(p.samples);
  const int k0 = clamp(round_to_int(p.level_from_s / p.sample_cm), 0, num - 1);
  p.planned_stops = 0;
  p.planned_max_tilt_deg = 0.0;
  p.min_margin = p.narrowest_corridor_cm = 1e9;
  std::vector<double> v(num);
  for (int k = 0; k < num; ++k) {
    ScheduleSample &s = p.samples[k];
    v[k] = s.v_drive;
    s.approach = k < k0;
    InstantQuery q = planned_instant(m, p, k);
    s.airborne_mask = q.airborne;
    s.dwell_seconds = dwell_seconds(at, m, p, k);
    p.planned_stops += s.stop ? 1 : 0;
    p.planned_max_tilt_deg = max(p.planned_max_tilt_deg, inclination_deg(s.pitch_deg, s.roll_deg));
    if (k < k0) {
      continue;
    }
    const Vec2d heights = standing_heights(m, q, s.b, in.tuning.min_stability_margin);
    s.b_lo = heights.x();
    s.b_hi = heights.y();
    q.seat_x = in.model.seat.shifts() ? s.seat_x : q.seat_x;
    s.margin = m.evaluate(q, s.b, true).margin;
    p.min_margin = min(p.min_margin, s.margin);
    p.narrowest_corridor_cm = min(p.narrowest_corridor_cm, s.b_hi - s.b_lo);
  }
  p.planned_crossing_seconds = crossing_seconds(p);
  CrossingStart start;
  std::string why;
  if (crossing_start(at, m, p.sample_cm, start, why)) {
    p.level_in_from_s = level_in_begins(at, start.level_in, v, p.sample_cm);
  }
}

/** The robot brought to rest at sample k and driven on from there, as fast as it does. */
void stop_at(const PlannerInput &in, CurbSchedule &p, int k) {
  p.samples[k].stop = true;
  for (int j = 0; j < count(p.samples); ++j) {
    ScheduleSample &s = p.samples[j];
    const double to = abs(j - k) * p.sample_cm;
    const double most = sqrt(2.0 * (j < k ? in.tuning.deceleration : in.tuning.acceleration) * to);
    s.v = min(s.v, most);
    s.v_drive = min(s.v_drive, most);
  }
}

/** One thing put wrong in a plan that passes, and what the check says of it. */
struct Wrong {
  const char *what;
  /** In what it says. */
  const char *said;
  std::function<void(CurbSchedule &)> spoil;
  /** Its figures left as they were. */
  bool as_it_is = false;
};

void finds(const std::string &of, const PlannerInput &in, const CurbSchedule &good,
           const std::vector<Wrong> &all) {
  passes(of, in, good);
  {
    CurbSchedule same = good;
    say_right(in, same);
    passes(of + ", its figures worked out again", in, same);
  }
  for (const Wrong &one : all) {
    CurbSchedule p = good;
    one.spoil(p);
    if (!one.as_it_is) {
      say_right(in, p);
    }
    const PlanCheck found = check_plan(in, p);
    const bool said = any_of(found.wrong, [&](const std::string &wrong) {
      return wrong.find(one.said) != std::string::npos;
    });
    check(text("%s: %s: found", of, std::string(one.what)), said && !found.is_ok());
    if (!said) {
      note(text("  %d wrong, and none '%s'", found.num_wrong, std::string(one.said)));
      for (const std::string &wrong : found.wrong) {
        note("  " + wrong);
      }
    }
  }
}

} // namespace

TEST_CASE("Curb.CurbPlanner.CheckOfAPlansForm") {
  const PlannerInput in = plan_on(plan_scenario("Square", true));
  const CurbSchedule good = steady_planner().plan(in);
  REQUIRE(good.is_valid());
  const double nan = nan_reading<double>();
  std::vector<Wrong> all = {
      {"a refusal", "it is no plan", [](CurbSchedule &p) { p.plan_class = PlanClass::REFUSED; }},
      {"no samples", "it has 0 samples", [](CurbSchedule &p) { p.samples.clear(); }},
      {"one sample", "it has 1 samples", [](CurbSchedule &p) { p.samples.resize(1); }},
      {"samples without end", "it has 20001 samples",
       [](CurbSchedule &p) { p.samples.resize(20001); }},
      {"a wheel short", "and 5 wheels", [](CurbSchedule &p) { p.wheels.pop_back(); }},
      {"a wheel over", "and 7 wheels", [](CurbSchedule &p) { p.wheels.push_back(p.wheels[0]); }},
      {"samples no distance apart", "cm apart", [](CurbSchedule &p) { p.sample_cm = 0.0; }},
      {"samples all but none apart", "cm apart", [](CurbSchedule &p) { p.sample_cm = 1e-9; }},
      {"samples too far apart", "cm apart", [](CurbSchedule &p) { p.sample_cm = 5.0; }},
      {"a sample missing", "its sample 90 is at",
       [](CurbSchedule &p) { p.samples.erase(p.samples.begin() + 90); }},
      {"from the side of the robot", "it is made from",
       [](CurbSchedule &p) { p.origin += Vec2d(0.0, 0.5); }},
      {"from before it", "it is made from", [](CurbSchedule &p) { p.origin += Vec2d(0.5, 0.0); }},
      {"from well behind it", "it is made from",
       [](CurbSchedule &p) { p.origin -= Vec2d(2.0, 0.0); }},
      {"along another heading", "it is made from",
       [](CurbSchedule &p) { p.heading = unit(Vec2d(1.0, 0.02)); }},
      {"a level-in before the plan", "its level-in is from",
       [](CurbSchedule &p) { p.level_in_from_s = -1.0; }},
      {"one that begins after it ends", "its level-in is from",
       [](CurbSchedule &p) { p.level_in_from_s = p.level_from_s + 0.5; }},
      {"one past the end", "its level-in is from", [](CurbSchedule &p) { p.level_from_s = 1e6; }},
      {"wheels in another order", "its wheel 0 is leg 5's",
       [](CurbSchedule &p) { std::swap(p.wheels[0], p.wheels[5]); }},
      {"a landing before its lift", "are out of order",
       [](CurbSchedule &p) { p.wheels[1].s_down = 0.0; }},
      {"a load past the end", "are out of order",
       [](CurbSchedule &p) { p.wheels[1].s_loaded = p.samples.back().s + 1.0; }},
      {"a lift in less than no time", "times are none it can have",
       [](CurbSchedule &p) { p.wheels[0].t_lift = p.wheels[0].t_lift_min = -1.0; }},
      {"eased by more than it takes", "times are none it can have",
       [](CurbSchedule &p) { p.wheels[0].t_ease = p.wheels[0].t_lift + 0.5; }},
      {"never sooner than later", "times are none it can have",
       [](CurbSchedule &p) { p.wheels[0].t_lift_min = p.wheels[0].t_lift + 0.5; }},
      {"a landing in less than no time", "times are none it can have",
       [](CurbSchedule &p) { p.wheels[0].t_plant = -1.0; }},
      {"a load taken for a quarter of an hour", "times are none it can have",
       [](CurbSchedule &p) { p.wheels[0].t_load = 900.0; }},
      {"a lift that all but stands still", "lift is eased to",
       [](CurbSchedule &p) { p.wheels[0].lift_speed = 0.3; }},
      {"a lift downward", "lift is eased to",
       [](CurbSchedule &p) { p.wheels[0].lift_speed = -9.0; }},
      {"a wheel held up that stands on the ground", "is held up from the start, and stands",
       [](CurbSchedule &p) {
         p.wheels[kPlanFl].held_from_start = true;
         p.wheels[kPlanFl].s_lift_start = 0.0;
       }},
      {"a lift that waits for a later landing", "waits for the 'rear_left'",
       [](CurbSchedule &p) { p.wheels[kPlanFl].must_be_down_mask |= 1u << kPlanRl; }},
      {"one that waits for itself", "waits for the 'front_left'",
       [](CurbSchedule &p) { p.wheels[kPlanFl].must_be_down_mask |= 1u << kPlanFl; }},
      {"one that waits for no wheel there is", "a wheel there is not",
       [](CurbSchedule &p) { p.wheels[kPlanFl].touch_suffices_mask |= 1u << 20; }},
      {"said to be levelled in later", "the level-in is done there",
       [](CurbSchedule &p) { p.samples[round_to_int(p.level_from_s) - 1].approach = false; }},
      {"a wheel said to be down that is not", "by their lifts and landings",
       [](CurbSchedule &p) { p.samples[first_up(p) + 2].airborne_mask = 0; }},
      {"a narrower window", "keep-off window is",
       [](CurbSchedule &p) { p.wheels[kPlanCl].d_up += 0.5; }},
      {"a margin it has not", "and it says", [](CurbSchedule &p) { p.samples[90].margin += 0.5; }},
      {"a rest where it does not stop", "it rests for",
       [](CurbSchedule &p) { p.samples[90].dwell_seconds = 2.0; }},
      {"heights it has not", "it says the robot stands at",
       [](CurbSchedule &p) { p.samples[90].b_lo = -1e6; }},
      {"stops it has not", "it says 2 stops", [](CurbSchedule &p) { p.planned_stops = 2; }},
      {"a tilt it has not", "it says 0 stops",
       [](CurbSchedule &p) { p.planned_max_tilt_deg = 1.0; }},
      {"a least margin it has not", "it says 0 stops",
       [](CurbSchedule &p) { p.min_margin += 1.0; }},
      {"a corridor it has not", "it says 0 stops",
       [](CurbSchedule &p) { p.narrowest_corridor_cm += 1.0; }},
      {"a crossing without end", "it says the crossing takes",
       [](CurbSchedule &p) { p.planned_crossing_seconds = 1e9; }},
  };
  // Every number of it no number, and one without end.
  using P = CurbSchedule;
  for (double P::*at :
       {&P::sample_cm, &P::seat_end_x, &P::level_from_s, &P::level_in_seconds, &P::level_in_from_s,
        &P::level_in_latest_s, &P::v_floor, &P::planned_max_tilt_deg, &P::min_margin,
        &P::narrowest_corridor_cm, &P::planned_crossing_seconds, &P::approach_margin_cm,
        &P::level_in_margin_cm}) {
    all.push_back({"a number of the plan's that is none", "a number that is none",
                   [at, nan](CurbSchedule &p) { p.*at = nan; }});
    all.push_back({"one without end", "a number that is none",
                   [at](CurbSchedule &p) { p.*at = infinite_reading<double>(); }});
  }
  using S = ScheduleSample;
  for (double S::*at : {&S::s, &S::v, &S::v_drive, &S::b, &S::pitch_deg, &S::roll_deg, &S::seat_x,
                        &S::margin, &S::b_lo, &S::b_hi, &S::dwell_seconds}) {
    all.push_back({"a sample's number that is none", "its sample 90 has a number that is none",
                   [at, nan](CurbSchedule &p) { p.samples[90].*at = nan; }});
  }
  all.push_back({"a fore/aft without end", "its sample 90 has a number that is none",
                 [](CurbSchedule &p) { p.samples[90].x[1] = infinite_reading<double>(); }});
  using W = WheelPlan;
  for (double W::*at : {&W::d_up, &W::d_down, &W::eps, &W::lambda, &W::t_lift, &W::t_plant,
                        &W::t_load, &W::t_ease, &W::lift_speed, &W::t_lift_min, &W::s_lift_start,
                        &W::s_clear, &W::s_land, &W::s_down, &W::s_loaded}) {
    all.push_back({"a wheel's number that is none", "wheel has a number that is none",
                   [at, nan](CurbSchedule &p) { p.wheels[2].*at = nan; }});
  }
  for (Wrong &one : all) {
    one.as_it_is = true;
  }
  finds("form", in, good, all);
}

TEST_CASE("Curb.CurbPlanner.CheckOfItsPoses") {
  // Each with its figures right: a plan that lies of nothing, and is not one to drive.
  const PlannerInput in = plan_on(plan_scenario("Square", true));
  const CurbSchedule good = steady_planner().plan(in);
  REQUIRE(good.is_valid());
  const int k0 = round_to_int(good.level_from_s), up = first_up(good), end = last_up(good);
  finds("poses", in, good,
        {
            {"every wheel lifted at once", "never lifted together",
             [](CurbSchedule &p) {
               for (WheelPlan &w : p.wheels) {
                 w.s_lift_start = p.wheels[0].s_lift_start;
                 w.must_be_down_mask = 0;
               }
             }},
            {"the chassis too high", "a leg cannot reach",
             [](CurbSchedule &p) { from(p, 0, [](ScheduleSample &s) { s.b += 15.0; }); }},
            {"the chassis too low as it levels in", "levelling in: a leg cannot reach",
             [k0](CurbSchedule &p) {
               for (int k = 0; k < k0; ++k) {
                 p.samples[k].b -= 30.0;
               }
             }},
            {"set down in the window", "carries the robot",
             [](CurbSchedule &p) {
               WheelPlan &w = p.wheels[kPlanCl];
               w.s_land -= 14.0;
               w.s_down -= 14.0;
               w.s_loaded -= 14.0;
             }},
            {"no more than a height left", "has the heights",
             [](CurbSchedule &p) { p.samples[90].b_lo = p.samples[90].b_hi = p.samples[90].b; },
             true},
            {"a height out of them", "has the heights",
             [](CurbSchedule &p) { p.samples[90].b_lo = p.samples[90].b + 0.5; }, true},
            {"the base tilted too far", "the base is inclined",
             [end](CurbSchedule &p) {
               for (int k = end + 5; k < count(p.samples); ++k) {
                 p.samples[k].roll_deg = 9.0;
               }
             }},
            {"left too low", "it ends with the chassis",
             [end](CurbSchedule &p) {
               for (int k = end + 5; k < count(p.samples); ++k) {
                 p.samples[k].b -= min(5.0, 0.2 * (k - end - 5));
               }
             }},
            {"left tilted", "it ends with the base inclined",
             [end](CurbSchedule &p) {
               for (int k = end + 5; k < count(p.samples); ++k) {
                 p.samples[k].pitch_deg = min(2.0, 0.02 * (k - end - 5));
               }
             }},
            {"left with a centre wheel forward", "it ends with the 'left_center' wheel",
             [end](CurbSchedule &p) {
               for (int k = end + 5; k < count(p.samples); ++k) {
                 p.samples[k].x[0] += min(4.0, 0.1 * (k - end - 5));
               }
             }},
        });
  // Less margin than is asked for: the same plan, of one who asks for more.
  PlannerInput more = in;
  more.tuning.min_stability_margin = static_cast<float>(good.min_margin + 0.5);
  const PlanCheck found = check_plan(more, good);
  check("a margin under what is asked for", any_of(found.wrong, [](const std::string &w) {
          return w.find("the margin is") != std::string::npos &&
                 w.find("at least") != std::string::npos;
        }));
  // Stops: one whose wheels go where the robot does not stand meanwhile, two at once, one too
  // early, one at the end.
  finds("stops", in, good,
        {
            {"at speed", "it is to stop, and drives",
             [up](CurbSchedule &p) { p.samples[up + 30].stop = true; }},
            {"re-posing off its wheels", "re-posing:",
             [&](CurbSchedule &p) {
               stop_at(in, p, up + 12);
               from(p, up + 13, [](ScheduleSample &s) { s.x[0] = s.x[1] = -20.0; });
             }},
            {"two next to each other", "past another",
             [&](CurbSchedule &p) {
               stop_at(in, p, end + 10);
               stop_at(in, p, end + 12);
             }},
            {"before it is level", "before the level-in is done",
             [&](CurbSchedule &p) { stop_at(in, p, k0 - 3); }},
            {"at the end", "with nothing to go on to",
             [&](CurbSchedule &p) { stop_at(in, p, count(p.samples) - 1); }},
            {"at rest beside it", "for ever",
             [&](CurbSchedule &p) {
               stop_at(in, p, end + 10);
               p.samples[end + 11].v = p.samples[end + 11].v_drive = 0.0;
             }},
            {"tilting at it", "the tilt changes at a planned stop",
             [&](CurbSchedule &p) {
               stop_at(in, p, end + 10);
               from(p, end + 11, [](ScheduleSample &s) { s.pitch_deg = 0.05; });
             }},
        });
}

TEST_CASE("Curb.CurbPlanner.CheckOfItsRates") {
  const PlannerInput in = plan_on(plan_scenario("Square", true));
  const CurbSchedule good = steady_planner().plan(in);
  REQUIRE(good.is_valid());
  const int up = first_up(good), end = last_up(good);
  auto speed = [](ScheduleSample &s, double v) { s.v = s.v_drive = v; };
  finds("rates", in, good,
        {
            {"faster than the drive", "the drive's",
             [&](CurbSchedule &p) { speed(p.samples[end + 20], in.tuning.drive_speed + 1.0); }},
            {"backward", "the drive's", [&](CurbSchedule &p) { speed(p.samples[end + 20], -5.0); }},
            {"timed faster than it drives", "the drive's",
             [&](CurbSchedule &p) { p.samples[end + 20].v_drive += 1.0; }},
            {"timed slower than it drives", "it is timed at",
             [&](CurbSchedule &p) { p.samples[end + 20].v_drive -= 1.0; }},
            {"at rest on the way", "the speed is 1.0 cm/s, under the floor",
             [&](CurbSchedule &p) { speed(p.samples[end + 20], 1.0); }},
            {"slower than the floor", "under the floor",
             [&](CurbSchedule &p) {
               for (int k = end + 5; k < count(p.samples); ++k) {
                 speed(p.samples[k], max(4.0, p.samples[k].v - 0.5 * (k - end - 5)));
               }
             }},
            {"faster at once", "the speed goes from",
             [&](CurbSchedule &p) {
               from(p, end + 20, [&](ScheduleSample &s) { speed(s, in.tuning.drive_speed); });
             }},
            {"slower at once", "the speed goes from",
             [&](CurbSchedule &p) {
               from(p, 0, [&](ScheduleSample &s) { speed(s, s.s > end + 20 ? 9.0 : s.v); });
             }},
            {"from a speed the robot has not", "it begins at",
             [&](CurbSchedule &p) { speed(p.samples[0], 2.0); }},
            {"creeping, a little faster all the way", "it creeps",
             [&](CurbSchedule &p) {
               from(p, 1, [&](ScheduleSample &s) { speed(s, 1.0 + 1e-6 * s.s); });
             }},
            {"the chassis down as a wheel lands", "as a wheel takes load",
             [&](CurbSchedule &p) {
               const WheelPlan &w = p.wheels[kPlanFl];
               for (ScheduleSample &s : p.samples) {
                 s.b -= clamp(0.6 * (s.s - w.s_down), 0.0, 1.5);
               }
             }},
            {"the chassis a step up", "the chassis' height changes",
             [&](CurbSchedule &p) { from(p, end + 20, [](ScheduleSample &s) { s.b += 1.8; }); }},
            {"a centre wheel a step forward", "wheel walks",
             [&](CurbSchedule &p) { from(p, end + 40, [](ScheduleSample &s) { s.x[0] += 1.9; }); }},
            {"a centre wheel aft faster than it may on the ground", "wheel walks",
             [&](CurbSchedule &p) {
               for (int k = end + 40; k < count(p.samples); ++k) {
                 p.samples[k].x[1] += max(-1.9, -0.9 * (k - end - 40));
               }
             }},
            {"the base tilted at once", "the base turns",
             [&](CurbSchedule &p) {
               from(p, end + 20, [](ScheduleSample &s) { s.pitch_deg = 0.4; });
             }},
            {"its turn begun at once", "the base's turn changes",
             [&](CurbSchedule &p) {
               for (int k = end + 20; k < count(p.samples); ++k) {
                 p.samples[k].roll_deg = 0.08 * (k - end - 20);
               }
             }},
        });
  // Rolling in: no sooner slower than it brakes.
  PlannerInput rolling = in;
  rolling.entry_speed_cm_s = 30.0;
  const CurbSchedule braking = steady_planner().plan(rolling);
  REQUIRE(braking.is_valid());
  finds("rolling in", rolling, braking,
        {{"slower sooner than it can be", "cannot have braked", [&](CurbSchedule &p) {
            for (int k = 1; k < up; ++k) {
              p.samples[k].v = min(p.samples[k].v, max(9.0, 30.0 - 4.0 * k));
              p.samples[k].v_drive = p.samples[k].v;
            }
          }}});
}

TEST_CASE("Curb.CurbPlanner.CheckOfItsSeat") {
  // The seat shifts so fast and no faster; the plan has it where it can be, or is none.
  const PlannerInput in = with_seat(plan_on(plan_scenario("Square", true)), 12.0);
  const CurbSchedule good = steady_planner().plan(in);
  REQUIRE(good.is_valid());
  double least = 1e9, most = -1e9;
  for (const ScheduleSample &s : good.samples) {
    least = min(least, s.seat_x);
    most = max(most, s.seat_x);
  }
  check(text("a plan whose seat shifts (%.1f to %.1f cm)", least, most), most - least > 10.0);
  check("as it is planned to", good.seat_planned);
  const int end = last_up(good), k0 = round_to_int(good.level_from_s);
  finds(
      "seat", in, good,
      {
          {"it jumps", "cm behind where it is planned",
           [&](CurbSchedule &p) { from(p, end + 20, [](ScheduleSample &s) { s.seat_x = -5.0; }); }},
          {"it shifts unplanned", "not as it is planned to",
           [](CurbSchedule &p) { p.seat_planned = false; }},
          {"out of its reach", "out of its reach",
           [&](CurbSchedule &p) { from(p, end + 5, [](ScheduleSample &s) { s.seat_x = 25.0; }); }},
          {"left out of its reach", "the seat ends at",
           [](CurbSchedule &p) { p.seat_end_x = -30.0; }},
          {"elsewhere until the robot is level", "before the level-in is done, and at",
           [&](CurbSchedule &p) {
             for (int k = 0; k < k0; ++k) {
               p.samples[k].seat_x += 5.0;
             }
           }},
          {"timed at a speed the drive is not slowed to", "the seat's shift slows it to",
           [&](CurbSchedule &p) {
             from(p, end + 20, [](ScheduleSample &s) { s.v_drive = 0.4 * s.v; });
           }},
          {"shifting too far for a planned stop's rest", "re-posing:",
           [&](CurbSchedule &p) {
             stop_at(in, p, first_up(p) + 12);
             from(p, first_up(p) + 13, [](ScheduleSample &s) { s.seat_x = 20.0; });
           }},
      });
  // Slower than the drive is timed at under its shift: planned at one speed, driven at less.
  PlannerInput slowed = in;
  slowed.model.seat.fore_slow_down_cm_s = 12.0;
  passes("a drive that slows as the seat shifts", slowed, steady_planner().plan(slowed));
  passes("the per-wheel search's", slowed, per_wheel_planner().plan(slowed));
}

TEST_CASE("Curb.CurbPlanner.CheckOfItsTiming") {
  const PlannerInput in = plan_on(plan_scenario("Square", true));
  const CurbSchedule good = steady_planner().plan(in);
  REQUIRE(good.is_valid());
  const double level = good.level_from_s;
  finds("timing", in, good,
        {
            {"levelled in sooner than the legs do", "and the robot's from",
             [](CurbSchedule &p) { p.level_in_seconds *= 0.5; }},
            {"levelled in by too late", "and the robot's from",
             [](CurbSchedule &p) { p.level_in_latest_s += 5.0; }},
            {"level further on", "and the robot's from",
             [](CurbSchedule &p) { p.level_from_s -= 3.0; }},
            {"no room for its level-in", "and the robot's from",
             [](CurbSchedule &p) { p.level_in_from_s = p.level_from_s; }, true},
            {"levelled in standing, driving", "it is levelled in on the way, not standing still",
             [](CurbSchedule &p) { p.level_in_at_rest = true; }},
            {"levelled in at once", "it is levelled in on the way, not at once",
             [](CurbSchedule &p) { p.level_in_at_once = true; }},
            {"in its window elsewhere", "is in its window from",
             [](CurbSchedule &p) { p.wheels[kPlanCr].s_clear += 3.0; }},
            {"out of it elsewhere", "is in its window from",
             [](CurbSchedule &p) { p.wheels[kPlanCr].s_land -= 5.0; }},
            {"carried on for nothing", "is in its window from",
             [](CurbSchedule &p) {
               WheelPlan &w = p.wheels[kPlanRr];
               w.s_land += 12.0;
               w.s_down += 12.0;
               w.s_loaded += 12.0;
             }},
            {"lifted before it is level", "before the level-in is done at",
             [level](CurbSchedule &p) { p.wheels[kPlanFl].s_lift_start = level - 3.0; }},
            {"lifted too late to be over the edge", "comes over the edge with",
             [](CurbSchedule &p) {
               p.wheels[kPlanFl].s_lift_start = p.wheels[kPlanFl].s_clear - 1.0;
             }},
            {"eased so that it is late", "comes over the edge with",
             [](CurbSchedule &p) { p.wheels[kPlanFl].lift_speed = 4.5; }},
            {"begun long before", "s ahead, and takes",
             [](CurbSchedule &p) { p.wheels[kPlanFl].t_lift = 12.0; }},
            {"eased, and not said to be", "0.00 eased",
             [](CurbSchedule &p) { p.wheels[kPlanRl].t_lift += 1.0; }},
            {"not waiting for the centre wheels", "does not wait for landings it needs",
             [](CurbSchedule &p) { p.wheels[kPlanRl].must_be_down_mask = 0; }},
            {"waiting only for a touch", "waits only for a touch",
             [](CurbSchedule &p) {
               p.wheels[kPlanRl].touch_suffices_mask = p.wheels[kPlanRl].must_be_down_mask;
             }},
            {"standing on what only touches", "takes a centre wheel to carry",
             [](CurbSchedule &p) { p.touch_carries = true; }},
            {"begun by its time before it is by its place", "and by its own time",
             [](CurbSchedule &p) { p.wheels[kPlanRl].t_lift += 0.6; }},
            {"given no time to lift", "wheel's lift is given",
             [](CurbSchedule &p) { p.wheels[kPlanRl].t_lift_min = 0.0; }},
            {"given no time to land", "landing is given",
             [](CurbSchedule &p) { p.wheels[kPlanRl].t_plant = 0.0; }},
            {"loaded half a metre on", "landing is given",
             [](CurbSchedule &p) { p.wheels[kPlanRl].s_loaded += 50.0; }},
            {"going on for nothing", "it goes on for",
             [](CurbSchedule &p) {
               ScheduleSample last = p.samples.back();
               for (int k = 0; k < 250; ++k) {
                 last.s += p.sample_cm;
                 p.samples.push_back(last);
               }
             }},
            {"down sooner than the leg is", "after its window",
             [](CurbSchedule &p) {
               WheelPlan &w = p.wheels[kPlanRr];
               w.s_down = w.s_loaded = w.s_land + 0.5;
             }},
        });
  // Legs so slow that they are not there in the level-in's time.
  PlannerInput slow = in;
  slow.tuning.leg_speed = 15.0f;
  const CurbSchedule slowly = steady_planner().plan(slow);
  REQUIRE(slowly.is_valid());
  finds("slow legs", slow, slowly,
        {{"further from the stance than its time", "in the level-in, which takes",
          [](CurbSchedule &p) { from(p, 0, [](ScheduleSample &s) { s.b -= 8.0; }); }}});
  // The chassis coming down on a leg that rises more slowly.
  const PlannerInput down = plan_on(plan_scenario("Square", false));
  const CurbSchedule lower = steady_planner().plan(down);
  REQUIRE(lower.is_valid());
  finds("coming down", down, lower,
        {{"held up by a leg on its way up", "holds the chassis", [&](CurbSchedule &p) {
            WheelPlan &w = p.wheels[kPlanFl];
            const double at = max(p.level_from_s, w.s_clear - 45.0);
            w.s_lift_start = at;
            w.lift_speed = 4.0;
            for (ScheduleSample &s : p.samples) {
              s.b = max(s.b, min(21.0, 21.0 - 0.8 * 18.0 / max(1.0, s.v) * (s.s - at)));
            }
          }}});
}

TEST_CASE("Curb.CurbPlanner.CheckOfTheStance") {
  // Stances that say how the robot has to be levelled in: standing still, or at the speed it has.
  // A plan that does it otherwise is none, whoever made it.
  int at_rest = 0, held = 0;
  for (int off = 0; off <= 9; ++off) {
    for (const int up : {kPlanFl, kPlanRl}) {
      PlannerInput in = plan_on(plan_scenario("Square", true));
      in.entry_speed_cm_s = off % 2 == 0 ? 0.0 : 12.0;
      in.model.center_of_mass = Vec3d((up == kPlanFl ? -1.0 : 1.0) * off, 0.0, 60.0);
      for (const int leg : {up, up + 1}) {
        in.legs[leg].off_ground = true;
        in.legs[leg].measured[1] += 3.0;
        in.legs[leg].measured[0] = in.model.legs[leg].four_bar.x_at(in.legs[leg].measured.y());
      }
      CrossingStart start;
      std::string why;
      const PlanModel model(in);
      if (!crossing_start(in, model, 1.0, start, why) ||
          !(start.level_in.at_rest ? at_rest == 0 : start.level_in.hold_speed && held == 0)) {
        continue;
      }
      const CurbSchedule plan = steady_planner().plan(in);
      note(text("%d: %s", off, plan.summary));
      if (!plan.is_valid()) {
        continue;
      }
      if (plan.level_in_at_rest && at_rest++ == 0) {
        finds("standing", in, plan,
              {{"driven off in it", "it is levelled in standing still, not at once",
                [](CurbSchedule &p) {
                  p.level_in_at_rest = false;
                  p.level_in_at_once = true;
                }}});
      }
      if (plan.hold_speed_through_level_in && held++ == 0) {
        finds("rolling", in, plan,
              {{"braked in it", "it is levelled in at its speed, not at once",
                [](CurbSchedule &p) {
                  p.hold_speed_through_level_in = false;
                  p.level_in_at_once = true;
                }},
               {"slowed in it", "it holds its speed through the level-in", [](CurbSchedule &p) {
                  p.samples[1].v = p.samples[1].v_drive = p.samples[1].v - 0.5;
                }}});
      }
    }
  }
  check(text("a stance to level in at rest from (%d), and one to hold its speed in (%d)", at_rest,
             held),
        at_rest > 0 && held > 0);
}

TEST_CASE("Curb.CurbPlanner.CheckOfWhatIsAskedFor") {
  // The input, or its tuning, no better than the plan: nothing passes, and nothing breaks.
  const PlannerInput in = plan_on(plan_scenario("Square", true));
  const CurbSchedule good = steady_planner().plan(in);
  auto says = [&](const char *what, const PlannerInput &asked, const std::string &said) {
    const PlanCheck found = check_plan(asked, good);
    check(text("%s: %s", std::string(what), found.wrong.empty() ? "passes" : found.wrong[0]),
          !found.is_ok() && found.wrong[0].find(said) != std::string::npos);
  };
  PlannerInput asked = in;
  asked.origin_z = nan_reading<double>();
  says("no number", asked, "is none");
  asked = in;
  asked.terrain.valid = false;
  says("no terrain", asked, "no terrain");
  asked = in;
  asked.terrain.edge_point[0] -= 70.0;
  check("a curb the robot stands at",
        any_of(check_plan(asked, good).wrong, [](const std::string &wrong) {
          return wrong.find("a crossing begun part way") != std::string::npos;
        }));
  for (float Tuning::*limit :
       {&Tuning::min_stability_margin, &Tuning::min_corridor_cm, &Tuning::max_planned_tilt_deg,
        &Tuning::drive_speed, &Tuning::base_height_speed, &Tuning::tilt_rate_deg_per_sec,
        &Tuning::swing_clearance}) {
    asked = in;
    asked.tuning.*limit = nan_reading<float>();
    says("a limit that is no number", asked, "is no number");
  }
  for (const int legs : {0, 2, 9, 40}) {
    asked = in;
    asked.legs.resize(legs, in.legs[0]);
    asked.model.legs.resize(legs, in.model.legs[0]);
    CurbSchedule p = good;
    p.wheels.resize(legs);
    check(text("%d legs", legs), !check_plan(asked, p).is_ok());
    check(text("%d legs: refused", legs), !steady_planner().plan(asked).is_valid());
  }
}

TEST_CASE("Curb.CurbPlanner.Rehearsed") {
  // A plan is driven once in the model before a robot is: what comes to grief there is refused,
  // whatever of the plan it comes of. (The check has a rule for each of these too, and is not asked
  // here.)
  PlannerInput in = plan_on(plan_scenario("Square", false));
  CurbSchedule good = steady_planner().plan(in);
  REQUIRE(good.is_valid());
  auto rehearsed = [&](const char *what, const char *said,
                       const std::function<void(CurbSchedule &)> &spoil) {
    CurbSchedule p = good;
    spoil(p);
    say_right(in, p);
    const PlanCheck found = rehearse_plan(in, p);
    const bool is_said = any_of(found.wrong, [&](const std::string &wrong) {
      return said && wrong.find(said) != std::string::npos;
    });
    check(text("%s: '%s'", std::string(what), found.wrong.empty() ? "" : found.wrong[0]),
          said ? is_said : found.is_ok());
  };
  rehearsed("as it is", nullptr, [](CurbSchedule &) {});
  rehearsed("the front wheels' lifts long, and begun by that long before", "cm inside its wheels",
            [](CurbSchedule &p) {
              for (const int leg : {kPlanFl, kPlanFr}) {
                p.wheels[leg].t_lift += 2.6;
                p.wheels[leg].lift_speed = 4.1;
              }
            });
  rehearsed("at rest for ever", "it is not done",
            [](CurbSchedule &p) { from(p, 1, [](ScheduleSample &s) { s.v = s.v_drive = 0.0; }); });
  in = plan_on(plan_scenario("Square", true));
  good = steady_planner().plan(in);
  REQUIRE(good.is_valid());
  rehearsed("a wheel set down where the edge is", "it faults", [](CurbSchedule &p) {
    WheelPlan &w = p.wheels[kPlanCl];
    w.d_down -= 12.0;
    w.s_land -= 12.0;
    w.s_down -= 12.0;
    w.s_loaded -= 12.0;
  });
  // And no planner's plan is spared it: here for a stance that cannot be, its base inclined and its
  // legs not, in which the executor never gets the robot level.
  PlannerInput askew = in;
  askew.attitude_deg = Vec2d(-3.0, 0.0);
  const CurbSchedule out = steady_planner().plan(askew);
  check(text("refused: %s", out.summary),
        !out.is_valid() && out.summary.find("driven in the model") != std::string::npos);
}

TEST_CASE("Curb.CurbPlanner.MadeOfAnother") {
  // One made of another (the README's): the per-wheel search held to more margin than is asked for.
  // Its plans pass the check of what was asked for, and keep what it asked of the search.
  class Wide final : public CurbPlanner {
  public:
    Wide()
        : CurbPlanner("wide", "The per-wheel search, 2 cm further from tipping.") {}

  protected:
    CurbSchedule make(const PlannerInput &in) const override {
      PlannerInput wider = in;
      wider.tuning.min_stability_margin += 2.0f;
      return plan_crossing(wider);
    }
  };
  const Wide wide;
  for (const bool up : {true, false}) {
    const PlannerInput in = plan_on(plan_scenario("Square", up));
    const CurbSchedule plan = wide.plan(in);
    check(text("planned (%s)", plan.summary), plan.is_valid());
    check(text("%.2f cm from tipping at the least", plan.min_margin),
          plan.min_margin >= in.tuning.min_stability_margin + 2.0 - 1e-6);
    check("its own name on it", plan.planner == "wide");
  }
}

TEST_CASE("Curb.CurbPlanner.WhatEveryPlannerIsGiven") {
  PlannerInput in = plan_on(plan_scenario("Square", true));
  ModelSeat &seat = in.model.seat;
  seat.has = true;
  seat.zero_pivot = Vec2d(0.0, 30.0);
  seat.mechanism_mass_kg = 5.0;
  seat.payload_mass_kg = 40.0;
  seat.payload_offset = Vec2d(0.0, 40.0);
  seat.height_cm = 45.0;
  seat.x_range = Vec2d(-20.0, 20.0);
  seat.shift_speed_cm_s = 30.0;
  in.seat_reach_share = 0.5;
  in.seat_fallback = {true, 40.0, Vec2d(-15.0, 25.0)};
  std::vector<ModelSeat> asked;
  auto no_more_than = [&](int refuse) {
    asked.clear();
    return [&asked, refuse](const PlannerInput &with) {
      asked.push_back(with.model.seat);
      CurbSchedule none;
      none.summary = "not so";
      return count(asked) <= refuse ? none : steady_planner().plan(with);
    };
  };
  {
    // The rider's height and share of the reach, its whole reach, then both at the fallback's.
    const Made planner("never", no_more_than(100));
    const CurbSchedule out = planner.plan(in);
    check("refused", !out.is_valid());
    check("with the planner's own reason", out.summary == "not so");
    const double want[4][2] = {{45.0, 0.0}, {45.0, 20.0}, {40.0, 5.0}, {40.0, 25.0}};
    if (check_equal("asked four times", count(asked), 4)) {
      for (int i = 0; i < 4; ++i) {
        check_equal(text("%d: the seat's height", i), asked[i].height_cm, want[i][0]);
        check_equal(text("%d: its reach forward", i), asked[i].x_range.y(), want[i][1]);
      }
    }
  }
  {
    const Made planner("at once", no_more_than(0));
    const CurbSchedule out = planner.plan(in);
    check("planned with the first", out.is_valid() && count(asked) == 1 && !out.seat_fallback);
    check_equal("at the rider's height", out.seat_height_cm, 45.0);
    check_equal("its reach the whole one", out.seat_x_range.y(), 20.0);
    passes("the seat over half its reach", in, out);
  }
  {
    const Made planner("low", no_more_than(3));
    const CurbSchedule out = planner.plan(in);
    check("planned at the fallback's height", out.is_valid() && out.seat_fallback);
    check_equal("which it says", out.seat_height_cm, 40.0);
    check("and why", !out.seat_fallback_why.empty());
    passes("the seat at the fallback's height", in, out);
  }
  {
    // An input that is none never comes to the planner.
    PlannerInput bad = in;
    bad.origin_z = nan_reading<double>();
    const Made planner("not asked", no_more_than(0));
    const CurbSchedule out = planner.plan(bad);
    check("refused, and not asked", !out.is_valid() && asked.empty());
    check("with why", out.summary.find("not an input to plan from") != std::string::npos);
  }
}

TEST_CASE("Curb.CurbPlanner.FromManyThreads") {
  // One planner, asked from several threads at once: each its own plan.
  const PlannerInput up = plan_on(plan_scenario("Oblique30", true));
  const PlannerInput down = plan_on(plan_scenario("Square", false));
  const CurbSchedule one[2] = {steady_planner().plan(up), steady_planner().plan(down)};
  std::vector<CurbSchedule> made(8);
  std::vector<std::thread> threads;
  for (int i = 0; i < count(made); ++i) {
    threads.emplace_back([&, i] { made[i] = steady_planner().plan(i % 2 == 0 ? up : down); });
  }
  for (std::thread &thread : threads) {
    thread.join();
  }
  for (int i = 0; i < count(made); ++i) {
    check(text("thread %d: the same plan", i), same_plan(made[i], one[i % 2]));
  }
}

TEST_CASE("Curb.CurbPlanner.ReplansAreItsOwn") {
  // The road a little off what was fitted: the executor asks for a re-plan on the way, and the
  // planner the run is given makes it.
  const PlannerInput in = plan_on(plan_scenario("Square", true));
  int asked = 0;
  const Made planner("counted", [&](const PlannerInput &with) {
    ++asked;
    return steady_planner().plan(with);
  });
  const CurbSchedule plan = planner.plan(in);
  REQUIRE(plan.is_valid());
  asked = 0;
  ExecDryRunOptions options;
  options.true_offset_cm = Vec2d(-2.0, 0.0);
  options.planner = &planner;
  const ExecDryRunResult run = exec_dry_run(in, plan, options);
  note(text("%d re-plans asked for, %d driven", asked, run.replans));
  check("asked for one", asked > 0);
  check(text("driven by one, and across (%s)", run.fault_why), run.replans > 0 && run.done);
}

TEST_CASE("Curb.CurbPlanner.ReplansAreWhoseThePlanIs") {
  // Where a run names nobody, whoever made the plan plans it again, found by the plan's word; and a
  // re-plan that finds no crossing is said, for there the robot is stopped.
  const PlannerInput in = plan_on(plan_scenario("Square", true));
  int asked = 0;
  bool refuse = false;
  const Made planner("mine", [&](const PlannerInput &with) {
    ++asked;
    CurbSchedule none;
    none.summary = "not again";
    return refuse ? none : steady_planner().plan(with);
  });
  const CurbSchedule plan = planner.plan(in);
  REQUIRE(plan.is_valid());
  ExecDryRunOptions options;
  options.true_offset_cm = Vec2d(-2.0, 0.0);
  for (const bool refused : {false, true}) {
    asked = 0;
    refuse = refused;
    const ExecDryRunResult run = exec_dry_run(in, plan, options);
    check(text("asked for one (%d)", asked), asked > 0);
    check_equal("driven by it", run.replans > 0, !refused);
    check(text("refused: '%s'", run.replan_refused),
          (run.replan_refused.find("not again") != std::string::npos) == refused);
  }
}

TEST_CASE("Curb.CurbPlanner.OnACoarseTick") {
  // Sixteen ticks a second, as a slow simulation has: the chassis goes down by more in one than its
  // wheels are taken to be off the ground by, and they carry it all the same.
  for (const bool up : {true, false}) {
    const PlannerInput in = plan_on(plan_scenario("Square", up));
    const CurbSchedule plan = steady_planner().plan(in);
    ExecDryRunOptions options;
    options.dt = 1.0 / 16.0;
    const ExecDryRunResult run = exec_dry_run(in, plan, options);
    check(text("%s: crossed, %.2f cm inside its wheels (%s)", std::string(up ? "up" : "down"),
               run.min_margin_cm, run.fault_why),
          run.done && !run.faulted && run.min_margin_cm > 0.0);
  }
}

TEST_CASE("Curb.CurbPlanner.TasksOutliveNoPlanner") {
  // Asked again before the last plan is made, a task drops one that nobody has begun and lets one
  // under way finish -- and is not gone, nor done waiting, before that is, so that a planner may go
  // once its tasks have been waited for.
  const PlannerInput in = plan_on(plan_scenario("Square", true));
  rammp::Threads threads(2);
  for (rammp::Workers *workers :
       {static_cast<rammp::Workers *>(nullptr), static_cast<rammp::Workers *>(&threads)}) {
    rammp::Workers::use(workers);
    std::atomic<int> begun{0}, made{0};
    CurbSchedule last;
    {
      const auto planner = std::make_unique<Made>("slow", [&](const PlannerInput &) {
        ++begun;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        ++made;
        CurbSchedule none;
        none.summary = "slept";
        return none;
      });
      PlanTask task;
      for (int n = 0; n < 6; ++n) {
        task.launch(in, *planner);
        std::this_thread::sleep_for(std::chrono::milliseconds(n % 3 == 0 ? 5 : 0));
      }
      task.wait();
      check_equal("none under way once waited for", begun.load(), made.load());
      check("the last is there", task.take(last) && last.summary == "slept");
      task.launch(in, *planner);
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    check_equal("nor once the task is gone", begun.load(), made.load());
    check(text("%d of 7 made", made.load()), made.load() >= 1 && made.load() <= 7);
  }
  rammp::Workers::use(nullptr);
}
