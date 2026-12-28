// Tests for the ground as two planes and the edge between them.

#include "check.hpp"

#include "rammp_math/math.hpp"
#include "rammp_terrain/terrain.hpp"

using namespace rammp;
using namespace rammp::test;
using namespace rammp::terrain;

TEST_CASE("Terrain.Plane") {
  Plane plane;
  plane.origin = Vec3d(10.0, 20.0, 5.0);
  plane.gradient = Vec2d(0.1, -0.2);
  check_equal("at its own point", plane.height_at(Vec2d(10.0, 20.0)), 5.0, 1e-12);
  check_equal("away from it", plane.height_at(Vec2d(20.0, 25.0)), 5.0, 1e-12);
  check_equal("up the first alone", plane.height_at(Vec2d(20.0, 20.0)), 6.0, 1e-12);
  check_equal("its steepest slope", plane.slope_deg(), rad_to_deg(atan(sqrt(0.05))), 1e-9);
}

TEST_CASE("Terrain.AcrossItsEdge") {
  // An edge met 30 deg off square, 12 cm up; the far side falls away along the edge.
  const double a = deg_to_rad(30.0);
  Terrain t;
  t.edge_point = Vec3d(100.0, 10.0, 0.0);
  t.edge_normal = Vec2d(cos(a), sin(a));
  t.edge_direction = Vec2d(-sin(a), cos(a));
  t.far_side.origin = Vec3d(100.0, 10.0, 12.0);
  t.far_side.gradient = t.edge_direction * -0.05;
  const auto at = [&](double past, double along) {
    return Vec2d(100.0, 10.0) + t.edge_normal * past + t.edge_direction * along;
  };
  check_equal("how far past the edge", t.distance_past_edge(at(7.0, -30.0)), 7.0, 1e-9);
  check_equal("how far along it", t.along_edge(at(7.0, -30.0)), -30.0, 1e-9);
  check_equal("short of it: the near side", t.surface_at(at(-0.1, 40.0)), 0.0, 1e-9);
  check_equal("past it: the far", t.surface_at(at(0.1, 40.0)), 10.0, 1e-9);
  check_equal("the step where the robot's middle crosses it", t.step_at(0.0), 12.0, 1e-9);
  check_equal("40 cm along", t.step_at(40.0), 10.0, 1e-9);
}
