# rammp-mobility

What a RAMMP base does besides driving, as portable C++ on
[espp](https://github.com/esp-cpp/espp): keeping itself level, and crossing a
curb. The same source runs in a simulator (Unreal, or hundreds of headless
MuJoCo robots) and on a computer on the chair; the levelling also on a
microcontroller, where it allocates nothing. No I/O, no exceptions, no engine:
a caller hands in what it measured and carries out what comes back.

Driving from a stick is [rammp-drive](https://github.com/rammp-org/rammp-drive).

```mermaid
flowchart LR
  subgraph shell["The caller: Unreal, a parallel simulation, the chair"]
    sense["measures:<br/>attitude, legs, speed,<br/>the ground ahead"]
    act["carries out:<br/>leg heights, seat,<br/>speed"]
  end
  subgraph lib["rammp-mobility"]
    level["level::Law::step"]
    subgraph crossing["a curb"]
      fit["curb::fit_terrain"] -- Terrain --> plan["curb::CurbPlanner::plan"] -- CurbSchedule --> exec["curb::Executor::tick"]
      stab["stability"] -- "how far from tipping" --> plan
      stab --> exec
      watch["monitor"] -- "on, slower, hold, stop" --> exec
    end
  end
  sense -- Inputs --> level -- Outputs --> act
  sense -- "heights traced" --> fit
  sense -- ExecMeasure --> exec -- ExecCommand --> act
```

## Components

| component | what | depends on |
| --- | --- | --- |
| `rammp_math` | the number type (`rammp::Real`), espp's vectors under short names, `FixedVector` (a `std::vector` that never allocates), and helpers that say what becomes of a reading that is not a number. Header-only. | espp `math` |
| `rammp_level` | the self-levelling law. It keeps the base level over sloping ground with a rigid plane of height offsets over the levelled legs, within their travel and speed, with the seat covering what the legs cannot, and asks the drive to slow down where the legs would fall behind. | `rammp_math` |
| `rammp_motion` | a setpoint that follows its commands no faster than an actuator can. | `rammp_math` |
| `rammp_level_sim` | a made-up robot on made-up ground (slopes, ramps, crests, knocks, late and noisy sensors) that the law is run against, for tests. | `rammp_level`, `rammp_motion` |
| `rammp_linkage` | where a leg's wheel is for its motors' angles, and back: the 4-bar crank-rocker and the parallel 5-bar. | `rammp_math`, `rammp_support` |
| `rammp_terrain` | the ground ahead as two planes and the edge between them. Header-only. | `rammp_math` |
| `rammp_stability` | how far a robot on wheels is from tipping, as it would stand and as it is measured: its centre of mass with its legs and its seat where they are, where each wheel touches a slope, and what braking and speeding up take off it. | `rammp_math`, `rammp_support` |
| `rammp_monitor` | what stops a robot on its way over a curb, whatever drives it: the ground against the terrain it was told of, its attitude, its margin, its legs, a wheel's rim, readings that are lost, a chassis that runs away. | `rammp_terrain`, `rammp_math`, `rammp_support` |
| `rammp_curb` | crossing a curb with six wheels on legs: the step fitted in heights traced ahead, a plan of which wheel is up where and how fast the robot can roll, by whichever planner is asked, and the executor that carries it out against what is measured; with them the robot's model, a seat that is moved to keep it standing, and what the rider's stick asks for, and a stop short of a step it does not cross. | `rammp_stability`, `rammp_monitor`, `rammp_terrain`, `rammp_linkage`, `rammp_motion`, `rammp_math`, `rammp_support` |
| `rammp_curb_sim` | a plan followed step by step on its own, for tests: is every wheel clear, does the robot stand. | `rammp_curb` |
| `rammp_support` | what the others are written with: settings that are changed by name while the program runs, work done side by side by whatever the program has for it, a vector that starts without allocating, text, scopes. | |

Each is an ESP-IDF component too.

## Keeping level

```cpp
#include "rammp_level/law.hpp"
using namespace rammp;

// How far and how fast it may correct is the robot's own: set it. The defaults are no robot's, and
// allow more than some can stand on. These are the RAMMP Gen1's, as simulated:
level::Tuning tuning = [] {
  level::Tuning gen1;
  gen1.max_correction_deg = Vec2(10.0, 6.0); // pitch, roll: 6 is the most it may lean on three points
  gen1.max_correction_rate_deg_per_sec = 8.0;
  gen1.integral_max_deg = 4.0;
  gen1.min_belly_clearance_cm = 4.0;
  gen1.ride_height_up_cm = 3.0;
  return gen1;
}();
level::LawState state;     // kept from step to step
level::Inputs in;

void tick(Real dt) {
  std::array<level::LegReach, 6> legs = measure_legs(); // where each wheel is, and how far it can go
  in.legs = legs;
  in.attitude_deg = Vec2(pitch_deg, roll_deg);
  in.attitude_valid = imu_is_fresh; // its last new reading is no older than it should be
  in.speed_cm_s = speed; // needed: at 0, ground that tilts is taken for a robot being tipped
  in.enable = true;

  const level::Outputs out = level::Law::step(in, dt, tuning, state);
  if (out.write) {
    for (int leg = 0; leg < count(out.dz); ++leg) {
      command_height(leg, legs[leg].base_z + out.dz[leg]);
    }
  }
  drive_scale(out.speed_scale);
}
```

[`types.hpp`](components/rammp_level/include/rammp_level/types.hpp) has the
conventions and every tuning value, and the head of
[`law.hpp`](components/rammp_level/include/rammp_level/law.hpp) what one step
does, in order. In short:

- lengths are cm, times s, angles degrees;
- the chassis frame is x forward and z up; +y is the right in Unreal and the left
  in ROS, and either will do;
- pitch is positive nose up, roll positive with the +y side up (of ROS's
  REP-103 angles only the pitch has the other sign);
- a leg's height is its wheel centre's z: it goes up as the leg retracts.

What the caller has to see to, because the law cannot:

- a sensor that has stopped but still answers: say `attitude_valid = false` once
  its last new reading is older than it should be. A frozen attitude that is off level is corrected
  further and further, to the limits, and may raise no fault;
- speed: `level::MotionSense` makes it from positions and the times they were
  taken at;
- the legs: at most eight, and at most eight points under the chassis. With more
  the law stays off.

## Crossing a curb

```cpp
#include "rammp_curb/executor.hpp"
#include "rammp_curb/planner.hpp"
using namespace rammp;

// The robot: its legs (linkage::FourBarSpec, linkage::FiveBarSpec), its masses, its limits.
curb::PlannerInput in;
in.tuning = tuning;
if (!curb::build_robot_model(legs, tuning, zero_poses, in.model, why)) { ... }
in.legs = how_it_stands();    // each wheel where it is measured
in.terrain = curb_ahead();    // curb::fit_terrain, from heights traced ahead
in.origin = ..., in.heading = ..., in.attitude_deg = ..., in.entry_speed_cm_s = ...;

const curb::CurbSchedule plan = curb::plan_crossing(in);
if (!plan.is_valid()) {
  refuse(plan.summary); // why
}

curb::Executor executor;
if (!executor.begin(in, plan, measure(), why)) {
  refuse(why);
}
while (executor.get_phase() != curb::ExecPhase::DONE && !executor.is_stopped()) {
  executor.tick(measure(), attitude_loop, command); // how long the tick was is in the measure
  carry_out(command);
}
executor.end(); // across, or at rest where get_fault_why() says why
// (How long to wait for either is the program's to limit: a halted leg may never get where it was sent.)
```

[`example/curb`](example/curb/curb_example.cpp) is a whole program: a made-up
robot of 90 kg, a 10 cm curb it meets 10 degrees off square, the plan, and the
executor run on it.

```
$ build/test/curb_example 10     # curb_example 10 steady: by the other planner (below)
per-wheel plan: level; floor 24.6 cm/s, margin 3.24 cm, corridor 9.00 cm, ... crossing 5.1 s; planned in 678.6 ms
     39.5  lift   front_right  (clear by 58.0, 0.53 s ahead) ...
     48.9  lift   front_left   (clear by 68.0, 0.55 s ahead) ...
     77.0  land   front_right  (past 6.5 cm; down 0.35 s later, at 85.8) ...
     ...
crossed in 7.7 s: at least 3.3 cm from tipping, at most 0.6 deg off level, 0 stops
```

- **The planner is pure**: the same input gives the same plan, on any number of
  threads. It takes tenths of a second to seconds on a PC and allocates as it
  goes; `curb::PlanTask` makes a plan in the background, where the program has
  workers for that (below). It computes in `double`
  always, so it is for a computer and not for a microcontroller.
- **The executor decides by what is measured**, not by time: a wheel is lifted
  once the robot stands without it, the robot waits for a wheel that is late, and
  what cannot be made good ends in a fault with the robot at rest.
- **A reading lost is ridden out, a sensor lost is not**: what comes as no number,
  or as one no robot has, is made up for 0.1 s from what was measured last and
  commanded since; then the executor faults and halts. It does the same for a
  sensor that keeps losing them (at 60 Hz: more than one in ten).
- **What makes no sense is refused**: `curb::problem(in)` says what is wrong with
  an input whose lists do not go together or whose numbers are none (one read
  from a damaged file), and `plan_crossing` refuses it with that. Beyond that the
  caller's lists are taken at their word, as `std::vector` does.
- **Lengths are cm and times s**, and world and chassis are as for the levelling:
  x forward, z up.

Two things a program sets once, at its beginning:

```cpp
#include "rammp_support/setting.hpp"
#include "rammp_support/threads.hpp"

rammp::Threads workers;         // or the engine's own, behind rammp::Workers
rammp::Workers::use(&workers);  // without it a plan is made in turn, on the caller's thread --
                                // a PlanTask's too, when it is first asked whether it is done

// Rules that are being tried are settings, by name; what describes a robot is in its tuning.
for (rammp::AnySetting *s = rammp::AnySetting::first(); s; s = s->next()) {
  std::cout << s->name() << " = " << s->number() << "\n"; // Curb.PreferFloor = 1.3 ...
}
rammp::AnySetting::find("Curb.PlanWorkBudget")->set_number(300000);
```

A setting is there in a program that uses the part it belongs to, from `main()`
on (`find` gives a null pointer for one that is not): so no plan while the
program's own global objects are still being made.

### Another planner

What makes a `CurbSchedule` of a `PlannerInput` is a `curb::CurbPlanner`, and the
executor, a `PlanTask` and the dry runs take any. Two are here:

| name | what | a plan takes |
| --- | --- | --- |
| `per-wheel` | `plan_crossing`, and what is used unless another is asked for: a search over the centre wheels' walks, the speed and the base's tilt | tenths of a second to seconds |
| `steady` | one speed, as near one height as the legs allow, level, the centre wheels forward for the front wheels and aft for the rear ones; what needs more it refuses | a tenth of a second or so |

`steady` is there to compare with, and as an example of one
([`steady_planner.cpp`](components/rammp_curb/src/steady_planner.cpp)).

```cpp
#include "rammp_curb/curb_planner.hpp"

const curb::CurbPlanner *planner = curb::CurbPlanner::find("steady"); // a null pointer: no such one
const curb::CurbSchedule plan = planner->plan(in);

// One of your own, here made of another. It is found by its name for as long as it lives.
class Wide final : public curb::CurbPlanner {
public:
  Wide() : CurbPlanner("wide", "The per-wheel search, 2 cm further from tipping.") {}

protected:
  curb::CurbSchedule make(const curb::PlannerInput &in) const override {
    curb::PlannerInput wider = in;
    wider.tuning.min_stability_margin += 2.0f;
    return curb::plan_crossing(wider);
  }
};
const Wide wide;
```

One written from nothing has `curb::PlanModel` to ask what a pose allows, and
[`plan_parts.hpp`](components/rammp_curb/include/rammp_curb/plan_parts.hpp) for what
every planner needs: where a crossing starts, how long a wheel takes to lift and to land,
a path through bands, and the rest of a schedule once its choices are made.

**A plan is not taken on trust**, however a planner comes by it: `per-wheel`'s search or a learned
one. `plan()` puts it to two tests, and refuses one that fails either, saying why:

- [`curb::check_plan`](components/rammp_curb/include/rammp_curb/check_plan.hpp) looks at the
  plan alone: every pose stands and reaches, no wheel is on the edge, each is up as it comes to
  it, and nothing, the seat too, goes faster than it can.
- `curb::rehearse_plan` drives it once in the model, with the executor that would drive the
  robot by it: some 25 ms on a PC for a crossing. That has to end, on its wheels and without a
  fault.

What the robot then meets that the model did not have is the executor's to see, whoever planned.

**The rider's stick** goes to the executor each tick: `Executor::set_operator()` takes the share
of the plan's speed asked for, a pause, and how far to the side the stick is. The heading is held
until every wheel is down on the far side, or up and clear on its way there
(`Executor::can_steer()`). From then on the robot turns as asked, by up to
`Tuning::steer_out_deg_per_sec` (30), a wheel still in the air coming down where the turn takes
it. It turns slower, or not, where it would bring a wheel back to the edge or the robot near tipping
sideways. `ExecCommand::yaw_rate` is what the base has to follow then.
[`stick.hpp`](components/rammp_curb/include/rammp_curb/stick.hpp) makes these of a joystick's two
axes.

**Back out of a crossing.** Paused part way over, the robot can be sent back
(`Executor::turn_about()`): it goes back over the poses it came by, to stand where it came from, at
10 cm/s or slower, and can be sent on again on the way.
[`back_out_plan()`](components/rammp_curb/include/rammp_curb/back_out.hpp) makes the plan for it, a
crossing the other way that starts in the middle, and `check_plan()` judges it as it does any
other. Where none passes, on some of the highest curbs, or where a wheel that has just landed by the
edge does not lift clear of it from where it stands, it says so and the robot stays paused, to go on
when it is asked to. With the stick, it is sent back by holding the stick back once it stands
(`StickSpec::back_out`), and goes only while it is held. Nothing in here looks at what is behind the
robot.

**Stop short of a curb that is not crossed.** Where no crossing takes the robot over what is ahead
(too high, too far off square, nothing to land on), whoever drives it can still be kept from driving
into it or off it. [`stop_short.hpp`](components/rammp_curb/include/rammp_curb/stop_short.hpp) has
the parts:

- `curb::step_in_way()` looks along both edges and the middle of every tyre for a step, whatever
  `fit_terrain()` makes of it. Ramps, rough ground, joints and low sills are none, and what rises
  higher than a curb (a wall, a table) is left to who drives. `curb::step_beside()` does the same for
  a robot that turns on the spot or slides sideways: short of a step at an angle, turning can take a
  wheel over it.
- `curb::stop_room()` is how far ahead of it the robot has to begin to brake.
- `curb::way_over()` is how far it then has to go until all of it is over that step, on the far side of
  an edge met at an angle too.
- `curb::StopShort` keeps the stop. The rider can turn and back away; or let go, and hold the stick
  forward for a second with the robot standing where it was, and it drives on. The push that brought
  it there does not count, nor does a stick that drops out for less than 0.3 s, nor the first push
  after the robot has been turned or moved: that asks for the curb to be crossed from there.

## Watching a crossing

The executor's checks are parts of their own, for whatever else takes a robot over a
curb: a controller being tried, a learned one, a person at a stick. `rammp_stability`
says how far the robot is from tipping, and `rammp_monitor` what is to be done about
that and about the rest of what is measured. Neither needs the planner, or keeps more
than a few numbers.

```cpp
#include <algorithm>
#include <vector>

#include "rammp_monitor/watches.hpp"
#include "rammp_stability/margin.hpp"
using namespace rammp;

std::vector<stability::Leg> legs = ...;       // each wheel's place across, radius, tread, mass
stability::Robot robot{legs, seat, center_of_mass, mass_kg}; // looks at the legs, copies none

monitor::AttitudeWatch attitude;              // each remembers how long something has lasted
monitor::MarginWatch margin;
monitor::TerrainWatch ground;
monitor::ReadingWatch readings;

// Every tick, with what was measured. (The accelerations are not: they are the most the robot may
// speed up and brake by from here, in cm/s^2, both positive.)
const stability::PoseMargin stands = stability::measured_margin(
    robot, chassis_frame, wheel_xz, wheels, measured_seat, heading, acceleration, deceleration);
const monitor::Verdict verdict = std::max(
    {margin.tick(stands.dynamic_cm, least_margin_cm, dt),
     attitude.tick(monitor::attitude_error_deg(measured, planned), filtered_error, fault_deg, dt),
     ground.tick(monitor::check_terrain(ground_ahead, probes, Vec2d{}), allowed_cm, dt),
     readings.tick(is_missing, dt)}); // a wheel's traces, or where a seat that moves is
// OK: on. SLOW: slower. HOLD: brake, lift nothing, wait. FAULT: stop, and give it up -- for good:
// a watch says what is so now, and may say OK again after it.
```

[`example/monitor`](example/monitor/monitor_example.cpp) is a whole program: a robot
on four wheels, one of them lifted over a curb, that sinks towards the corner that
nothing holds up.

```
$ build/test/monitor_example
  time    off level   from tipping   its wheel over the ground
 0.00 s    0.0 deg        5.5 cm        14.0 cm   on
 2.04 s    2.2 deg        5.7 cm         2.2 cm   slower
 2.98 s    4.2 deg        4.4 cm         0.5 cm   hold
 3.14 s    4.5 deg        4.2 cm         0.2 cm   stop
```

A reading that is no number is past every limit here, not fine; so is anything where the
limit is none. What the watches cannot know is the caller's to see to:

- a sensor that has stopped and still answers;
- one that answers with nothing: no traces are no ground that is wrong. `monitor::ReadingWatch`
  counts what it is told was not measured;
- where a seat that moves is. Its rider is most of the weight: a margin reckoned with the seat
  elsewhere than it is can be centimetres too good;
- how long a tick was. They count time by what they are told: with every tick 0 long, nothing
  lasts long enough to be a fault.

Both compute in `double`, as `rammp_curb` does. For up to eight legs,
`rammp_stability` allocates nothing.

## Building and testing on a PC

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure -j 8   # the planner's own take six minutes of one core
```

espp's headers (v1.6.0) and doctest are fetched. To use an espp of your own,
set `RAMMP_MOBILITY_ESPP_SOURCE` to a checkout, or have an installed one on
`CMAKE_PREFIX_PATH`; a parent project's `espp::espp` target is used as it is.
`RAMMP_TEST_NOTES=1` makes the tests print what they measured.

From another CMake project:

```cmake
FetchContent_Declare(rammp_mobility
  GIT_REPOSITORY https://github.com/rammp-org/rammp-mobility.git GIT_TAG main)
FetchContent_MakeAvailable(rammp_mobility)
target_link_libraries(my_controller PRIVATE rammp::level rammp::curb) # or rammp::stability, rammp::monitor alone
```

## On a microcontroller: float

The law computes in `double` on a PC and in `float` with `RAMMP_REAL_FLOAT`
defined (`-DRAMMP_MOBILITY_FLOAT=ON` in CMake; the default on ESP-IDF, in
menuconfig under *rammp-mobility*). A project uses one of the two throughout.

- **Double** is for simulation: the same program repeats a run to the last bit.
  So do GCC and Clang builds, on x86 and on Arm, with the same C library: the
  build turns fused multiply-adds off for this. (Another C library's `sin` and
  `atan2` may differ in the last digit. A program that uses the inline functions
  of the headers should be compiled with `-ffp-contract=off` too.)
- **Float** is for a microcontroller, whose floating point unit has no double.
  Beside double for millions of random steps, on robots and tunings of every
  kind, each levelling its own, the legs' heights were within 0.01 cm of each
  other in 99 % of cases, and within 0.3 cm in 99.9 %. Now and then a decision
  at a limit falls the other way in one of them (the roll of a cross fall
  carried, or left): the legs were then up to 10 cm apart, for up to half a
  minute. Either is a run the law allows.

[`example/esp_idf`](example/esp_idf) runs the law on an ESP32 and prints what a
step costs:

```sh
cd example/esp_idf
idf.py set-target esp32s3 build flash monitor
```

A step takes a little over 4 kB of stack on a 32-bit processor: give its task
8 kB or more, and keep the `LawState` off it.

## Where it comes from

The code was written in and is used by
[ramms-core](https://github.com/rammp-org/ramms-core), the Unreal side of the
RAMMS simulator, which now carries a pinned copy of these components. A change to
them is made and tested here, then taken over there.

MIT licensed, see [LICENSE](LICENSE).
