// The levelling law on a microcontroller: a robot with six legs drives at a steady pace over ground
// that tilts one way and the other, the law keeps it level, and what a step costs is printed.
#include <array>
#include <cmath>
#include <cstdio>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "rammp_level/law.hpp"

using rammp::Real;
using rammp::Vec2;
namespace level = rammp::level;

// Large for a task's stack: kept off it.
static level::LawState state;
static level::Tuning tuning;
static level::Inputs in;
static std::array<level::LegReach, 6> legs;
static std::array<Real, 6> offsets{}; // cm, what the motors were last given

extern "C" void app_main(void) {
  constexpr Real kStep = 0.02;
  constexpr Real kBaseline = -30.0;
  constexpr Real kDegPerRad = 57.2957795;
  int64_t spent = 0, most = 0;
  int steps = 0;
  for (int tick = 0;; ++tick) {
    // The ground: up to 5 deg of pitch and 3 deg of roll, slowly.
    const Real t = tick * kStep;
    const Vec2 ground(Real(5) * std::sin(t * Real(0.5)), Real(3) * std::sin(t * Real(0.3)));

    // The robot: every leg where it was told to be, the chassis on their plane.
    Real pitch_moment = 0, roll_moment = 0, xx = 0, yy = 0;
    for (int i = 0; i < 6; ++i) {
      const Real x = Real(45 * (1 - i / 2)), y = i % 2 == 0 ? Real(-26) : Real(26);
      level::LegReach &leg = legs[i];
      leg.xy = Vec2(x, y);
      leg.base_z = kBaseline;
      leg.measured_z = kBaseline + offsets[i];
      leg.min_z = kBaseline - 12;
      leg.max_z = kBaseline + 12;
      leg.max_rate_cm_s = 12;
      leg.radius_cm = 9;
      pitch_moment += x * offsets[i];
      roll_moment += y * offsets[i];
      xx += x * x;
      yy += y * y;
    }
    in.legs = legs;
    in.attitude_deg = ground - Vec2(std::atan(pitch_moment / xx) * kDegPerRad,
                                    std::atan(roll_moment / yy) * kDegPerRad);
    in.attitude_valid = true;
    // (Without its speed the tilting ground would be taken for a robot being tipped.)
    in.speed_cm_s = 60;
    in.stick = true;
    in.enable = true;

    const int64_t start = esp_timer_get_time();
    const level::Outputs out = level::Law::step(in, kStep, tuning, state);
    const int64_t took = esp_timer_get_time() - start;
    spent += took;
    most = took > most ? took : most;
    ++steps;
    if (out.write) {
      for (int i = 0; i < 6; ++i) {
        offsets[i] = out.dz[i];
      }
    }

    if (steps == 100) {
      std::printf("%s: ground %5.2f %5.2f deg, robot %5.2f %5.2f deg | a step: %lld us, at most "
                  "%lld\n",
                  out.status == level::Status::DIVERGED ? "FAULT" : "levelling",
                  static_cast<double>(ground.x()), static_cast<double>(ground.y()),
                  static_cast<double>(in.attitude_deg.x()),
                  static_cast<double>(in.attitude_deg.y()), static_cast<long long>(spent / steps),
                  static_cast<long long>(most));
      spent = most = steps = 0;
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}
