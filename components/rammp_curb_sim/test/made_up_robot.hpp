#pragma once

// The made-up six-wheeled robot of the curb tests, and the made-up curbs it is planned over.
//
// Every number is made up: corner wheels on parallelogram 4-bars 45 cm fore and aft of the middle
// (at mid height) and +-25 cm across, a pair of centre wheels on 5-bars +-27 cm across whose reach
// is a made-up dome, 9 cm wheels, a made-up 100 kg with 6 / 7 kg moving with each corner / centre
// wheel -- on analytic planes: no robot's own.

#include <string>

#include "rammp_curb/planner.hpp"
#include "rammp_curb/robot_model.hpp"
#include "rammp_linkage/four_bar_spec.hpp"
#include "rammp_math/math.hpp"

namespace rammp::curb::made_up {

/** Leg order: front -Y, front +Y, centre -Y, centre +Y, rear -Y, rear +Y. */
constexpr int kPlanFl = 0, kPlanFr = 1, kPlanCl = 2, kPlanCr = 3, kPlanRl = 4, kPlanRr = 5;
inline const char *const plan_leg_name[6] = {"front_left",   "front_right", "left_center",
                                             "right_center", "rear_left",   "rear_right"};
constexpr double kPlanCornerY = 25.0;
constexpr double kPlanCentreY = 27.0;
constexpr double kPlanRadius = 9.0;
/** The chassis origin's height over flat ground the robot stands at. */
constexpr double kPlanStandCm = 14.0;

/** The near edge this far ahead of the chassis origin, along +X. */
constexpr double kPlanEdgeCm = 120.0;

/**
 * A made-up parallelogram 4-bar whose wheel swings on a 21 cm arm about a rocker pivot 24 cm fore
 * (Sign +1) or aft (-1) of the middle: the wheel 45 cm out at mid height, -15 .. +12 cm high over
 * +-0.7 rad of crank.
 */
inline linkage::FourBarSpec plan_corner_leg(double sign) {
  linkage::FourBarSpec spec;
  spec.crank_motor = "test_crank";
  spec.crank_pivot = Vec2d(24.0 * sign, 6.0);
  spec.crank_arm = Vec2d(15.0 * sign, 0.0);
  spec.crank_angle_sign = static_cast<float>(sign);
  spec.coupler_length = 6.0f;
  spec.rocker_pivot = Vec2d(24.0 * sign, 0.0);
  spec.rocker_pin = Vec2d(15.0 * sign, 0.0);
  spec.rocker_angle_sign = static_cast<float>(sign);
  spec.wheel_on_rocker = Vec2d(21.0 * sign, -2.0);
  spec.wheel_offset = Vec2d{};
  spec.crank_range = Vec2d(-0.7, 0.7);
  spec.rocker_range = Vec2d(-1.2, 1.2);
  return spec;
}

/**
 * The made-up centre 5-bar's reach: a dome, 14 cm high and 15 cm low at
 * its middle, closing in by x^2 / 80 either side.
 */
inline bool plan_centre_reach(double x, double z) {
  return abs(x) <= 26.0 && z <= 14.0 - x * x / 80.0 && z >= -15.0 + x * x / 80.0;
}

/**
 * The robot, standing level on flat ground kPlanStandCm under its chassis
 * origin at the world origin, heading +X, every wheel down.
 */
inline PlannerInput plan_robot() {
  PlannerInput in;
  RobotModel &m = in.model;
  m.center_of_mass = Vec3d(0.0, 0.0, 12.0);
  m.mass_kg = 100.0;
  m.belly_half_extent = Vec2d(36.0, 17.0);
  m.belly_underside_cm = 2.5;
  in.tuning = Tuning();
  for (int i = 0; i < 6; ++i) {
    const bool centre = i == kPlanCl || i == kPlanCr;
    const double y = (i % 2 == 0 ? -1.0 : 1.0) * (centre ? kPlanCentreY : kPlanCornerY);
    ModelLeg &l = m.legs.emplace_back();
    l.kind = centre ? LegKind::FIVE_BAR : LegKind::FOUR_BAR;
    l.axle = i < 2 ? Axle::FRONT : (i < 4 ? Axle::CENTER : Axle::REAR);
    l.y = y;
    l.radius_cm = kPlanRadius;
    l.contact_width_cm = 6.0;
    l.moving_mass_kg = centre ? 7.0 : 6.0;
    l.roll_direction = Vec2d(1.0, 0.0);
    PlannerLeg &p = in.legs.emplace_back();
    p.name = plan_leg_name[i];
    p.tyre_width_cm = 6.0;
    p.preload_cm = in.tuning.plant_preload + (centre ? in.tuning.main_wheel_preload : 0.0f);
    const double z = kPlanRadius - p.preload_cm - kPlanStandCm;
    if (centre) {
      l.zero_pose = Vec2d(0.0, -3.0);
      p.grid.build([](double x, double zc) { return plan_centre_reach(x, zc); }, Vec2d(-30.0, 30.0),
                   Vec2d(-20.0, 20.0));
      p.measured = Vec2d(0.0, z);
    } else {
      l.four_bar.build(plan_corner_leg(i < 2 ? 1.0 : -1.0));
      l.zero_pose = Vec2d(l.four_bar.x_at(-2.0), -2.0);
      p.measured = Vec2d(l.four_bar.x_at(z), z);
    }
  }
  in.origin = Vec2d{};
  in.origin_z = kPlanStandCm;
  in.heading = Vec2d(1.0, 0.0);
  in.entry_speed_cm_s = 0.0;
  return in;
}

/**
 * Two planes and an edge: the near one through the world origin at height 0 sloping near_grad, the
 * far one Step above it at the edge, sloping far_grad; the edge kPlanEdgeCm ahead on the robot's
 * path, its normal approach_deg off the heading (positive: the +Y wheels meet it first).
 */
inline Terrain plan_terrain(double step, double approach_deg, const Vec2d &near_grad = Vec2d{},
                            const Vec2d &far_grad = Vec2d{}) {
  Terrain t;
  t.valid = true;
  const double a = deg_to_rad(approach_deg);
  t.edge_normal = Vec2d(cos(a), sin(a));
  t.edge_direction = Vec2d(-t.edge_normal.y(), t.edge_normal.x());
  t.approach_angle_deg = static_cast<float>(approach_deg);
  t.near_side.origin = Vec3d{};
  t.near_side.gradient = near_grad;
  const Vec2d e(kPlanEdgeCm, 0.0);
  t.edge_point = Vec3d(e.x(), e.y(), t.near_side.height_at(e));
  t.far_side.origin = Vec3d(e.x(), e.y(), t.near_side.height_at(e) + step);
  t.far_side.gradient = far_grad;
  t.step_height_cm = static_cast<float>(step);
  t.step_height_range_cm = Vec2d(step, step);
  t.far_depth_cm = 300.0f;
  return t;
}

/** The robot on Terrain, its legs standing on the near plane under them. */
inline PlannerInput plan_on(const Terrain &terrain) {
  PlannerInput in = plan_robot();
  in.terrain = terrain;
  // Stand each leg on the plane under its wheel, the chassis level.
  for (int i = 0; i < 6; ++i) {
    PlannerLeg &p = in.legs[i];
    const Vec2d xy(p.measured.x(), in.model.legs[i].y);
    const double z = terrain.near_side.height_at(xy) + kPlanRadius - p.preload_cm - kPlanStandCm;
    p.measured[1] = z;
    if (in.model.legs[i].kind == LegKind::FOUR_BAR) {
      p.measured[0] = in.model.legs[i].four_bar.x_at(z);
    }
  }
  in.origin_z = kPlanStandCm;
  return in;
}

/**
 * A curb-like test terrain on the made-up robot: the climb (up) onto a
 * sidewalk 15.24 cm (6 in) up, or the descent off one. Square or Oblique30
 * / ObliqueNeg30 (the edge 30 deg off square, the +Y / -Y wheels first) on
 * flat ground; else square on with one 6 deg grade: RoadFalls (the road
 * falling towards the curb, a gutter), RoadRises (rising towards it),
 * StreetGrade (along the curb, under every surface), SidewalkRises (the
 * sidewalk rising away from the road), SidewalkTwisted (the sidewalk's own
 * grade along the curb).
 */
inline Terrain plan_scenario(const std::string &id, bool up) {
  const double a = id == "ObliqueNeg30" ? -30.0 : (id == "Oblique30" ? 30.0 : 0.0);
  const Vec2d nrm(cos(deg_to_rad(a)), sin(deg_to_rad(a)));
  const Vec2d edge(-nrm.y(), nrm.x());
  const double six = tan(deg_to_rad(6.0));
  Vec2d near_g = Vec2d{}, far_g = Vec2d{};
  if (id == "RoadFalls") {
    // The roads fall towards the curb on either side.
    (up ? near_g : far_g) = nrm * (up ? -six : six);
  } else if (id == "RoadRises") {
    // The roads rise towards the curb on either side.
    (up ? near_g : far_g) = nrm * (up ? six : -six);
  } else if (id == "StreetGrade") {
    // A grade along the curb, under every surface.
    near_g = far_g = edge * six;
  } else if (id == "SidewalkRises") {
    // The sidewalk rising away from the road.
    (up ? far_g : near_g) = nrm * six;
  } else if (id == "SidewalkTwisted") {
    // The sidewalk's own grade along the curb.
    (up ? far_g : near_g) = edge * six;
  }
  return plan_terrain(up ? 15.24 : -15.24, a, near_g, far_g);
}

} // namespace rammp::curb::made_up
