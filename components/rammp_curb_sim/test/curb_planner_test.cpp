// The one interface of the curb's planners, the check their plans are held to, and the simple one
// ("steady") beside the per-wheel search. On the made-up robot and curbs of made_up_robot.hpp.

#include <cstdint>
#include <functional>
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
#include "rammp_support/text.hpp"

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
  // it. What the check has to find is put into a plan that passes it.
  const PlannerInput in = plan_on(plan_scenario("Square", true));
  const CurbSchedule good = steady_planner().plan(in);
  REQUIRE(good.is_valid());
  const double nan = nan_reading<double>();
  const int mid = count(good.samples) / 2;
  int first_up = 0;
  while (good.samples[first_up].airborne_mask == 0) {
    ++first_up;
  }
  using Break = std::function<void(CurbSchedule &)>;
  const std::pair<const char *, Break> breaks[] = {
      {"no samples", [](CurbSchedule &p) { p.samples.clear(); }},
      {"one sample", [](CurbSchedule &p) { p.samples.resize(1); }},
      {"a wheel short", [](CurbSchedule &p) { p.wheels.pop_back(); }},
      {"a wheel over", [](CurbSchedule &p) { p.wheels.push_back(p.wheels[0]); }},
      {"samples no distance apart", [](CurbSchedule &p) { p.sample_cm = 0.0; }},
      {"samples a number apart that is none", [&](CurbSchedule &p) { p.sample_cm = nan; }},
      {"a height that is no number", [&](CurbSchedule &p) { p.samples[mid].b = nan; }},
      {"a speed that is no number", [&](CurbSchedule &p) { p.samples[mid].v = nan; }},
      {"a fore/aft without end",
       [&](CurbSchedule &p) { p.samples[mid].x[1] = infinite_reading<double>(); }},
      {"a landing that is no number", [&](CurbSchedule &p) { p.wheels[2].s_down = nan; }},
      {"a sample missing", [&](CurbSchedule &p) { p.samples.erase(p.samples.begin() + mid); }},
      {"from somewhere else", [](CurbSchedule &p) { p.origin += Vec2d(0.0, 5.0); }},
      {"along another heading", [](CurbSchedule &p) { p.heading = Vec2d(0.8, 0.6); }},
      {"wheels in another order", [](CurbSchedule &p) { std::swap(p.wheels[0], p.wheels[5]); }},
      {"a landing before its lift", [](CurbSchedule &p) { p.wheels[1].s_down = 0.0; }},
      {"a lift that waits for a later landing",
       [](CurbSchedule &p) { p.wheels[kPlanFl].must_be_down_mask |= 1u << kPlanRl; }},
      {"a lift that waits for itself",
       [](CurbSchedule &p) { p.wheels[kPlanFl].must_be_down_mask |= 1u << kPlanFl; }},
      {"a lift that waits for no wheel there is",
       [](CurbSchedule &p) { p.wheels[kPlanFl].must_be_down_mask |= 1u << 20; }},
      {"a wheel held up that stands on the ground",
       [](CurbSchedule &p) { p.wheels[kPlanFl].held_from_start = true; }},
      {"a narrower window", [](CurbSchedule &p) { p.wheels[kPlanCl].d_up += 3.0; }},
      {"a wheel said to be down that is not",
       [&](CurbSchedule &p) { p.samples[first_up + 2].airborne_mask = 0; }},
      {"a lift too late to be over the edge",
       [](CurbSchedule &p) { p.wheels[kPlanFl].s_lift_start = p.wheels[kPlanFl].s_clear - 1.0; }},
      {"a landing sooner than the leg is down",
       [](CurbSchedule &p) {
         p.wheels[kPlanRr].s_down = p.wheels[kPlanRr].s_loaded = p.wheels[kPlanRr].s_land + 0.5;
       }},
      {"every wheel lifted at once",
       [](CurbSchedule &p) {
         for (WheelPlan &w : p.wheels) {
           w.s_lift_start = p.wheels[0].s_lift_start;
         }
       }},
      {"the chassis too high",
       [](CurbSchedule &p) {
         for (ScheduleSample &s : p.samples) {
           s.b += 15.0;
         }
       }},
      {"the chassis a step up", [&](CurbSchedule &p) { p.samples[mid].b += 4.0; }},
      {"the base tilted at once", [&](CurbSchedule &p) { p.samples[mid].pitch_deg = 3.0; }},
      {"the base tilted too far",
       [](CurbSchedule &p) {
         for (ScheduleSample &s : p.samples) {
           s.roll_deg = 30.0;
         }
       }},
      {"the centre wheels a jump away", [&](CurbSchedule &p) { p.samples[mid].x[0] += 5.0; }},
      {"at rest on the way",
       [&](CurbSchedule &p) { p.samples[mid].v = p.samples[mid].v_drive = 0.0; }},
      {"slower than the floor",
       [&](CurbSchedule &p) {
         for (int k = mid; k < count(p.samples); ++k) {
           p.samples[k].v = p.samples[k].v_drive = 4.0;
         }
       }},
      {"faster than it can be",
       [](CurbSchedule &p) {
         for (ScheduleSample &s : p.samples) {
           s.v = s.v_drive = 400.0;
         }
       }},
      {"timed at another speed than it drives at",
       [](CurbSchedule &p) {
         for (ScheduleSample &s : p.samples) {
           s.v_drive = s.v + 5.0;
         }
       }},
      {"backward", [&](CurbSchedule &p) { p.samples[mid].v = p.samples[mid].v_drive = -10.0; }},
      {"a stop it does not slow for", [&](CurbSchedule &p) { p.samples[mid].stop = true; }},
      {"a rest where it does not stop",
       [&](CurbSchedule &p) { p.samples[mid].dwell_seconds = 1000.0; }},
      {"a margin it has not", [&](CurbSchedule &p) { p.samples[mid].margin += 1.0; }},
      {"a lift eased by less than nothing", [](CurbSchedule &p) { p.wheels[0].t_ease = -1e300; }},
      {"a landing in less than no time", [](CurbSchedule &p) { p.wheels[0].t_plant = -1.0; }},
      {"a load taken for a quarter of an hour",
       [](CurbSchedule &p) { p.wheels[0].t_load = 900.0; }},
      {"a level-in that begins after it ends",
       [](CurbSchedule &p) { p.level_in_from_s = p.level_from_s + 1.0; }},
      {"levelled in in no time", [](CurbSchedule &p) { p.level_in_seconds = 0.0; }},
      {"levelled in past the end", [](CurbSchedule &p) { p.level_from_s = 1e6; }},
      {"another curb's",
       [](CurbSchedule &p) { p = steady_planner().plan(plan_on(plan_scenario("Square", false))); }},
  };
  passes("the plan they are made of", in, good);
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
