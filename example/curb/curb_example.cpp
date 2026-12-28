// A curb crossing planned, and carried out by the executor on a robot that follows its commands with
// a lag: a made-up robot with a 4-bar leg at each corner and a 5-bar leg between them on each side.
//
//   curb_example [step in cm, 10 by default; negative: down] [the planner, per-wheel by default]
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "rammp_curb/curb_planner.hpp"
#include "rammp_curb/executor.hpp"
#include "rammp_curb/planner.hpp"
#include "rammp_curb/robot_model.hpp"
#include "rammp_linkage/five_bar.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/threads.hpp"

using rammp::Vec2d;
using rammp::Vec3d;
namespace curb = rammp::curb;
namespace linkage = rammp::linkage;

namespace {

constexpr double kRide = 16.0; // cm, the ground to the chassis' origin as it drives

// A corner's leg: a crank and a rocker of one length, one over the other, that turn together. The
// wheel is out on the rocker, ahead of the chassis at the front and behind it at the rear.
curb::LegSpec corner_leg(const char *name, bool front, bool right) {
  const double out = front ? 1.0 : -1.0;
  curb::LegSpec leg;
  leg.name = name;
  leg.axle = front ? curb::Axle::FRONT : curb::Axle::REAR;
  leg.kind = curb::LegKind::FOUR_BAR;
  leg.four_bar.crank_pivot = Vec2d(22.0 * out, 7.0);
  leg.four_bar.rocker_pivot = Vec2d(22.0 * out, 0.0);
  leg.four_bar.crank_arm = leg.four_bar.rocker_pin = Vec2d(16.0 * out, 0.0);
  leg.four_bar.coupler_length = 7.0f;
  leg.four_bar.wheel_on_rocker = Vec2d(24.0 * out, -2.0);
  leg.four_bar.crank_angle_sign = leg.four_bar.rocker_angle_sign = static_cast<float>(out);
  leg.four_bar.crank_range = Vec2d(-0.8, 0.8);
  leg.four_bar.rocker_range = Vec2d(-1.2, 1.2);
  leg.wheel.position = Vec2d(46.0 * out, right ? 27.0 : -27.0);
  leg.wheel_radius_cm = 10.0f;
  leg.moving_mass_kg = 5.0f;
  return leg;
}

// A centre leg: two arms from two motors side by side, their lower ends pinned together at the
// wheel, which so goes up and down and fore and aft.
curb::LegSpec centre_leg(const char *name, bool right) {
  curb::LegSpec leg;
  leg.name = name;
  leg.axle = curb::Axle::CENTER;
  leg.kind = curb::LegKind::FIVE_BAR;
  leg.wheel.position = Vec2d(0.0, right ? 31.0 : -31.0);
  leg.wheel_radius_cm = 10.0f;
  leg.drive = curb::WheelDrive::MAIN;
  leg.moving_mass_kg = 6.0f;
  return leg;
}

linkage::FiveBarSpec centre_linkage() {
  linkage::FiveBarSpec arms;
  arms.pivot_a = Vec2d(6.0, 12.0);  // the arm ahead
  arms.pivot_b = Vec2d(-6.0, 12.0); // the one behind
  arms.proximal_length_a = arms.proximal_length_b = 17.0f;
  arms.distal_length_a = arms.distal_length_b = 24.0f;
  arms.zero_dir_a = -0.26f; // forward, and a little down
  arms.zero_dir_b = 3.4f;   // back, the same
  return arms;
}

} // namespace

int main(int argc, char **argv) {
  const double step = argc > 1 ? std::atof(argv[1]) : 10.0;
  const curb::CurbPlanner *planner = curb::CurbPlanner::find(argc > 2 ? argv[2] : "per-wheel");
  if (!planner) {
    std::printf("no planner %s; there are\n", argv[2]);
    for (const curb::CurbPlanner *p = curb::CurbPlanner::first(); p; p = p->next()) {
      std::printf("  %-10s %s\n", std::string(p->name()).c_str(), std::string(p->help()).c_str());
    }
    return 2;
  }

  // The planner's work, side by side on the computer's threads. (Without this: in turn, here.)
  rammp::Threads workers;
  rammp::Workers::use(&workers);

  // The robot: its legs, its masses, and how it is to cross.
  const std::vector<curb::LegSpec> legs = {
      corner_leg("front_left", true, false), corner_leg("front_right", true, true),
      centre_leg("centre_left", false),      centre_leg("centre_right", true),
      corner_leg("rear_left", false, false), corner_leg("rear_right", false, true)};
  curb::Tuning tuning;
  tuning.robot_mass_kg = 90.0f;
  tuning.center_of_mass = Vec3d(0.0, 0.0, 10.0);
  tuning.chassis_half_extent = Vec2d(34.0, 18.0);
  tuning.chassis_underside = 1.0f;

  // Where each centre wheel is with its motors at 0, and what the arms reach of the rest.
  const linkage::FiveBarSpec arms = centre_linkage();
  bool closes = false;
  const Vec2d zero = linkage::compute_endpoint(arms, Vec2d(0.0, 0.0), closes);
  const std::vector<Vec2d> zero_poses(legs.size(), zero); // (read for the 5-bars only)

  curb::PlannerInput in;
  std::string why = "the arms do not close";
  if (!closes || !curb::build_robot_model(legs, tuning, zero_poses, in.model, why)) {
    std::printf("no model of this robot: %s\n", why.c_str());
    return 1;
  }
  in.tuning = tuning;

  // How it stands: level, each wheel on the ground and pressed into it by its tyre's give.
  for (const curb::LegSpec &leg : legs) {
    const auto &model = in.model.legs[in.legs.size()];
    curb::PlannerLeg &stands = in.legs.emplace_back();
    stands.name = leg.name;
    stands.tyre_width_cm = leg.tyre_width_cm;
    stands.preload_cm = tuning.plant_preload +
                        (leg.kind == curb::LegKind::FIVE_BAR ? tuning.main_wheel_preload : 0.0f);
    const double z = leg.wheel_radius_cm - stands.preload_cm - kRide;
    if (leg.kind == curb::LegKind::FIVE_BAR) {
      stands.measured = Vec2d(0.0, z);
      stands.grid.build(
          [&arms](double x, double height) {
            bool reachable = false;
            linkage::solve_ik(arms, Vec2d(x, height), reachable);
            return reachable;
          },
          Vec2d(-30.0, 30.0), Vec2d(-35.0, 15.0));
    } else {
      stands.measured = Vec2d(model.four_bar.x_at(z), z);
    }
  }
  in.origin_z = kRide;

  // The curb: a straight edge 120 cm ahead, 10 degrees off square, between two level surfaces. (From
  // a robot's camera it is curb::fit_terrain's.)
  const double angle = rammp::deg_to_rad(10.0);
  curb::Terrain &ground = in.terrain;
  ground.valid = true;
  ground.edge_point = Vec3d(120.0, 0.0, 0.0);
  ground.edge_normal = Vec2d(std::cos(angle), std::sin(angle));
  ground.edge_direction = Vec2d(-ground.edge_normal.y(), ground.edge_normal.x());
  ground.approach_angle_deg = 10.0f;
  ground.far_side.origin = Vec3d(120.0, 0.0, step);
  ground.step_height_cm = static_cast<float>(step);
  ground.step_height_range_cm = Vec2d(step, step);
  ground.far_depth_cm = 300.0f;

  // The plan: which wheel is up where, and how fast it can roll. The same input gives the same plan.
  const curb::CurbSchedule plan = planner->plan(in);
  std::printf("%s\n", plan.summary.c_str());
  for (const std::string &line : plan.lines) {
    std::printf("  %s\n", line.c_str());
  }
  if (!plan.is_valid()) {
    return 1;
  }

  // Carried out: curb::Executor, 60 times a second, from what is measured then. Here that is of a
  // robot that is only its commands with a lag; on a real one see Executor::begin and tick.
  curb::ExecDryRunOptions options;
  options.planner = planner; // (for the re-plans it asks for on the way)
  const curb::ExecDryRunResult ran = curb::exec_dry_run(in, plan, options);
  std::printf("%s in %.1f s: at least %.1f cm from tipping, at most %.1f deg off level, %d stops\n",
              ran.done ? "crossed" : "not crossed", ran.seconds, ran.min_margin_cm,
              ran.max_tilt_deg, ran.stops);
  rammp::Workers::use(nullptr);
  return ran.done ? 0 : 1;
}
