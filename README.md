# rammp-mobility

What a RAMMP base does besides driving, as portable C++ on
[espp](https://github.com/esp-cpp/espp): the same source runs in a simulator
(Unreal, or hundreds of headless MuJoCo robots), on a Linux computer on the
chair, and on a microcontroller. No I/O, no allocation, no exceptions, no
engine: a caller hands in what it measured and carries out what comes back.

It starts with self-levelling. Curb traversal comes next. Driving from a stick
is [rammp-drive](https://github.com/rammp-org/rammp-drive).

```mermaid
flowchart LR
  subgraph shell["The caller: Unreal, a parallel simulation, the chair"]
    sense["measures:<br/>attitude, legs, speed"]
    act["carries out:<br/>leg offsets, seat trim,<br/>speed scale"]
  end
  subgraph lib["rammp-mobility"]
    level["rammp::level::Law::step"]
  end
  sense -- Inputs --> level -- Outputs --> act
  tuning["Tuning"] --> level
  state["LawState, the caller keeps it"] <--> level
```

## Components

| component | what | depends on |
| --- | --- | --- |
| `rammp_math` | the number type (`rammp::Real`), espp's vectors under short names, `FixedVector` (a `std::vector` that never allocates), and helpers that say what becomes of a reading that is not a number. Header-only. | espp `math` |
| `rammp_level` | the self-levelling law. It keeps the base level over sloping ground with a rigid plane of height offsets over the levelled legs, within their travel and speed, with the seat covering what the legs cannot, and asks the drive to slow down where the legs would fall behind. | `rammp_math` |
| `rammp_motion` | a setpoint that follows its commands no faster than an actuator can. | `rammp_math` |
| `rammp_level_sim` | a made-up robot on made-up ground (slopes, ramps, crests, knocks, late and noisy sensors) that the law is run against, for tests. | `rammp_level`, `rammp_motion` |

Each is an ESP-IDF component too.

## Using the levelling law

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

## Building and testing on a PC

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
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
target_link_libraries(my_controller PRIVATE rammp::level)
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
RAMMS simulator, which now carries a pinned copy of `rammp_level`. A change to
the law is made and tested here, then taken over there.

MIT licensed, see [LICENSE](LICENSE).
