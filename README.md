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

level::Tuning tuning;      // the robot's; the defaults suit a RAMMP Gen1
level::LawState state;     // kept from step to step
level::Inputs in;

void tick(Real dt) {
  std::array<level::LegReach, 6> legs = measure_legs(); // where each wheel is, and how far it can go
  in.legs = legs;
  in.attitude_deg = Vec2(pitch_deg, roll_deg);
  in.speed_cm_s = speed;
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

- **Double** is for simulation: a run repeats to the last bit, on x86 and Arm
  alike (the build turns fused multiply-adds off for this).
- **Float** is for a microcontroller, whose floating point unit has no double.
  Over 1.2 million random steps its leg heights are within 0.007 cm of
  double's in 99.9 % of cases. The largest difference is 0.3 cm, for a moment,
  where a change of state falls a step sooner or later.

[`example/esp_idf`](example/esp_idf) runs the law on an ESP32 and prints what a
step costs:

```sh
cd example/esp_idf
idf.py set-target esp32s3 build flash monitor
```

## Where it comes from

The code was written in and is used by
[ramms-core](https://github.com/rammp-org/ramms-core), the Unreal side of the
RAMMS simulator, which now carries a pinned copy of `rammp_level`. A change to
the law is made and tested here, then taken over there.

MIT licensed, see [LICENSE](LICENSE).
