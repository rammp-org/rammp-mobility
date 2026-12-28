// A robot crossing a curb, watched, whatever it is that drives it across: rammp_stability says how
// far it is from tipping and rammp_monitor what to do about what is measured. Neither the planner
// nor the executor (rammp_curb) is here.
//
// A made-up robot on four wheels has lifted its front left one over a curb and rolls on. From 1 s
// on it sinks towards the corner that nothing holds up.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "rammp_math/math.hpp"
#include "rammp_monitor/terrain_check.hpp"
#include "rammp_monitor/watches.hpp"
#include "rammp_stability/margin.hpp"

using rammp::Vec2d;
using rammp::Vec3d;
namespace monitor = rammp::monitor;
namespace stability = rammp::stability;
using monitor::Verdict;

namespace {

constexpr double kRadius = 10.0; // cm, a wheel's
constexpr double kRide = 25.0;   // cm, the ground to the chassis' origin
constexpr double kSpeed = 10.0;  // cm/s
constexpr double kDt = 0.02;     // s

// What this robot may do: the caller's to say.
constexpr double kAttitudeFaultDeg = 4.0;
constexpr double kLeastMarginCm = 3.0;
constexpr double kTerrainOffCm = 2.0;

const Vec2d kWheels[] = {Vec2d(40.0, 28.0), Vec2d(40.0, -28.0), Vec2d(-40.0, 28.0),
                         Vec2d(-40.0, -28.0)}; // x, y

const char *name(Verdict verdict) {
  constexpr const char *kNames[] = {"on", "slower", "hold", "stop"};
  return kNames[static_cast<int>(verdict)];
}

} // namespace

int main() {
  // The robot: its legs, 5 kg of it going with each wheel, and its centre of mass.
  std::vector<stability::Leg> legs;
  for (const Vec2d &at : kWheels) {
    legs.push_back({.y = at.y(),
                    .radius_cm = kRadius,
                    .contact_width_cm = 4.0,
                    .moving_mass_kg = 5.0,
                    .zero_pose = Vec2d(at.x(), kRadius - kRide)});
  }
  const stability::Robot robot{
      .legs = legs, .seat = {}, .center_of_mass = Vec3d(-12.0, 0.0, 15.0), .mass_kg = 90.0};

  const stability::MeasuredSeat no_seat; // this one's does not move

  // The curb it was told of: 10 cm up, 60 cm ahead.
  rammp::terrain::Terrain curb;
  curb.valid = true;
  curb.edge_point = Vec3d(60.0, 0.0, 0.0);
  curb.far_side.origin = Vec3d(60.0, 0.0, 10.0);

  monitor::TerrainWatch ground;
  monitor::AttitudeWatch attitude;
  monitor::MarginWatch margin;
  monitor::SwingWatch swing;

  std::printf("  time    off level   from tipping   its wheel over the ground\n");
  Verdict before = Verdict::FAULT;
  for (double t = 0.0; t < 4.0; t += kDt) {
    // What is measured. (On a robot: from its sensors. Here: as said above.)
    const double x = kSpeed * t;
    const double sunk_deg = std::max(0.0, 1.5 * (t - 1.0));
    const Vec2d tilt_deg(-sunk_deg, -sunk_deg); // nose down, and down on the +y side
    const stability::ChassisFrame frame = stability::chassis_frame_from(
        Vec3d(1.0, 0.0, 0.0), rammp::deg_to_rad(tilt_deg.x()), rammp::deg_to_rad(tilt_deg.y()),
        Vec3d(x, 0.0, kRide), Vec3d{});
    std::vector<Vec2d> wheel_xz;
    std::vector<stability::MeasuredWheel> wheels;
    std::vector<monitor::TerrainProbe> probes;
    for (int leg = 0; leg < rammp::count(kWheels); ++leg) {
      const bool lifted = leg == 0;
      wheel_xz.push_back(legs[leg].zero_pose + Vec2d(0.0, lifted ? 14.0 : 0.0));
      const Vec3d centre = frame.to_world(Vec3d(wheel_xz[leg].x(), legs[leg].y, wheel_xz[leg].y()));
      wheels.push_back({.centre = centre, .support = !lifted, .gradient = Vec2d{}});
      for (const double ahead : monitor::kProbeAheadCm) {
        const Vec2d at(centre.x() + ahead, centre.y());
        probes.push_back({leg, ahead, at, curb.surface_at(at), true, 40.0, -40.0});
      }
    }

    // How far it is from tipping, should it brake or speed up at 60 cm/s^2.
    const stability::PoseMargin stands = stability::measured_margin(
        robot, frame, wheel_xz, wheels, no_seat, Vec2d(1.0, 0.0), 60.0, 60.0);

    // What each watch says to that; the robot does the most that any of them asks for.
    const double off_deg = monitor::attitude_error_deg(tilt_deg, Vec2d{}); // planned: level
    const double rim_cm =
        monitor::rim_gap(0, wheels[0].centre, kRadius, Vec2d(1.0, 0.0), 4.0, probes);
    const Verdict verdict =
        std::max({ground.tick(monitor::check_terrain(curb, probes, Vec2d{}), kTerrainOffCm, kDt),
                  attitude.tick(off_deg, off_deg, kAttitudeFaultDeg, kDt),
                  margin.tick(stands.dynamic_cm, kLeastMarginCm, kDt), swing.tick(rim_cm, kDt)});

    if (verdict != before) {
      std::printf("%5.2f s   %4.1f deg       %4.1f cm        %4.1f cm   %s\n", t, off_deg,
                  stands.dynamic_cm, rim_cm, name(verdict));
      before = verdict;
    }
    if (verdict == Verdict::FAULT) {
      return 0;
    }
  }
  std::printf("nothing stopped it\n");
  return 1;
}
