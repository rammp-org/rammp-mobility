// Tests for the curb controller's terrain model.
//
// The step detection (rammp::curb::fit_terrain) run over made-up analytic terrain -- two planes
// either side of a straight edge, sloped, graded, twisted, noisy, approached at an angle, or bent
// into something that is not a step -- with a made-up six-wheeled robot standing on it; and the
// contact geometry (the wheel-centre height on a slope, the clearance a lifted wheel needs over the
// edge) against closed forms and brute force.

#include <functional>
#include <limits>
#include <numbers>
#include <string>
#include <vector>

#include "check.hpp"

#include "rammp_curb/terrain_fit.hpp"
#include "rammp_math/math.hpp"
#include "rammp_math/random.hpp"
#include "rammp_support/lists.hpp"
#include "rammp_support/text.hpp"

using namespace rammp;
using namespace rammp::test;
using namespace rammp::curb;

namespace {
using rammp::curb::TerrainFitInput;
using rammp::curb::TerrainFitReport;
using rammp::curb::TerrainWheel;

double tand(double deg) { return tan(deg_to_rad(deg)); }

Vec2d dir(double deg) { return Vec2d(cos(deg_to_rad(deg)), sin(deg_to_rad(deg))); }

/**
 * Made-up ground: a near plane and a far plane either side of a straight edge through edge_at with
 * normal Normal (near to far), each given by its height at edge_at and its gradient; optionally a
 * second edge far_depth past the first, beyond which a third plane; boxes standing on it; trace
 * noise. Custom, when set, replaces all of it.
 */
struct TestGround {
  Vec2d edge_at = Vec2d(180.0, 0.0);
  Vec2d normal = Vec2d(1.0, 0.0);
  double near_z = 0.0;
  Vec2d near_g = Vec2d{};
  double far_z = 15.0;
  Vec2d far_g = Vec2d{};
  double far_depth = 1e9;
  double beyond_z = 0.0; // at the second edge, on the centreline's crossing of it
  Vec2d beyond_g = Vec2d{};
  /** Boxes standing on the ground: xy extent, height over the ground. */
  struct Bump {
    Vec2d lo, hi;
    double height;
  };
  std::vector<Bump> bumps;
  double noise_cm = 0.0;
  mutable Random noise{7};
  std::function<bool(const Vec2d &, double &)> custom;

  double d(const Vec2d &p) const { return dot(p - edge_at, normal); }
  double near_at(const Vec2d &p) const { return near_z + dot(near_g, p - edge_at); }
  double far_at(const Vec2d &p) const { return far_z + dot(far_g, p - edge_at); }

  bool surface_at(const Vec2d &p, double &z) const {
    if (custom) {
      return custom(p, z);
    }
    const double dist = d(p);
    if (dist < 0.0) {
      z = near_at(p);
    } else if (dist < far_depth) {
      z = far_at(p);
    } else {
      z = beyond_z + dot(beyond_g, p - (edge_at + normal * far_depth));
    }
    for (const Bump &b : bumps) {
      if (p.x() >= b.lo.x() && p.x() <= b.hi.x() && p.y() >= b.lo.y() && p.y() <= b.hi.y()) {
        z += b.height;
      }
    }
    if (noise_cm > 0.0) {
      const double u1 = max(1e-12, static_cast<double>(noise.next()));
      const double u2 = noise.next();
      z += noise_cm * sqrt(-2.0 * log(u1)) * cos(2.0 * std::numbers::pi * u2);
    }
    return true;
  }
};

/**
 * A made-up six-wheeled robot: corners at +-45 cm fore/aft and +-25 cm across, a middle pair at 0
 * and +-27; 10 cm wheels, 6 cm tyres. Its tyre edges reach 30 cm either side.
 */
constexpr double kTestHalfWidth = 30.0;

TerrainFitInput stand_robot(const TestGround &g, const Vec2d &origin, double heading_deg) {
  TerrainFitInput in;
  in.origin = origin;
  in.heading = dir(heading_deg);
  const Vec2d side(-in.heading.y(), in.heading.x());
  struct Spot {
    const char *name;
    double x, y;
  };
  const Spot spots[] = {{"front_left", 45.0, -25.0}, {"front_right", 45.0, 25.0},
                        {"middle_left", 0.0, -27.0}, {"middle_right", 0.0, 27.0},
                        {"rear_left", -45.0, -25.0}, {"rear_right", -45.0, 25.0}};
  for (const Spot &s : spots) {
    TerrainWheel w;
    w.name = s.name;
    w.radius_cm = 10.0f;
    w.tyre_width_cm = 6.0f;
    w.contact_width_cm = 6.0f;
    w.front = s.x > 0.0;
    const Vec2d p = origin + in.heading * s.x + side * s.y;
    // Standing on whatever is under it: the near plane unless a test puts it elsewhere; on a custom
    // ground, its surface there and its slope by finite differences.
    double gz = g.d(p) < 0.0 ? g.near_at(p) : g.far_at(p);
    Vec2d grad = g.d(p) < 0.0 ? g.near_g : g.far_g;
    if (g.custom) {
      double z0 = 0.0, xp = 0.0, xm = 0.0, yp = 0.0, ym = 0.0;
      g.custom(p, z0);
      g.custom(p + Vec2d(0.5, 0.0), xp);
      g.custom(p - Vec2d(0.5, 0.0), xm);
      g.custom(p + Vec2d(0.0, 0.5), yp);
      g.custom(p - Vec2d(0.0, 0.5), ym);
      gz = z0;
      grad = Vec2d(xp - xm, yp - ym);
    }
    w.centre = Vec3d(
        p.x(), p.y(),
        gz + rammp::curb::wheel_centre_height(w.radius_cm, w.contact_width_cm, grad, in.heading));
    in.wheels.push_back(w);
  }
  return in;
}

bool fit(const TestGround &g, const TerrainFitInput &in, Terrain &out, std::string &why,
         TerrainFitReport *report = nullptr) {
  return rammp::curb::fit_terrain(
      in, [&g](const Vec2d &p, double &z) { return g.surface_at(p, z); }, out, why, report);
}

double gradient_error_deg(const Vec2d &a, const Vec2d &b) {
  return rad_to_deg(atan(length(a - b)));
}

/**
 * What a fit of G seen from the robot should find: the approach angle,
 * the step at the centreline and at the footprint band's ends.
 */
struct Truth {
  double alpha;
  double step;
  double step_lo, step_hi;
};

Truth truth_of(const TestGround &g, const Vec2d &origin, double heading_deg) {
  const Vec2d h = dir(heading_deg);
  Truth t;
  t.alpha = rammp::curb::approach_angle_deg(h, g.normal);
  const double nh = dot(g.normal, h);
  const Vec2d e0 = origin + h * (dot(g.normal, g.edge_at - origin) / nh);
  const Vec2d e(-g.normal.y(), g.normal.x());
  auto step_at = [&](double u) { return g.far_at(e0 + e * u) - g.near_at(e0 + e * u); };
  const double band =
      kTestHalfWidth / cos(deg_to_rad(t.alpha)) + rammp::curb::kFootprintBandMarginCm;
  t.step = step_at(0.0);
  t.step_lo = min(step_at(-band), step_at(band));
  t.step_hi = max(step_at(-band), step_at(band));
  return t;
}

/**
 * Fit G as seen from a robot at Origin heading heading_deg, and check it against the analytic truth
 * within the plan's limits: the angle within 0.1 deg, the step and its range within 0.2 cm, both
 * gradients within 0.2 deg.
 */
bool check_fit(const std::string &label, const TestGround &g, const Vec2d &origin = Vec2d{},
               double heading_deg = 0.0, Terrain *out_terrain = nullptr) {
  const TerrainFitInput in = stand_robot(g, origin, heading_deg);
  Terrain t;
  std::string why;
  const bool found = fit(g, in, t, why);
  if (!check(text("%s: finds the step (%s)", label, why), found)) {
    return false;
  }
  const Truth truth = truth_of(g, origin, heading_deg);
  bool ok = true;
  ok &= check_equal(text("%s: approach angle (deg)", label),
                    static_cast<double>(t.approach_angle_deg), truth.alpha, 0.1);
  ok &= check_equal(text("%s: step at the centreline (cm)", label),
                    static_cast<double>(t.step_height_cm), truth.step, 0.2);
  ok &= check_equal(text("%s: least step across the footprint (cm)", label),
                    static_cast<double>(t.step_height_range_cm.x()), truth.step_lo, 0.2);
  ok &= check_equal(text("%s: greatest step across the footprint (cm)", label),
                    static_cast<double>(t.step_height_range_cm.y()), truth.step_hi, 0.2);
  ok &= check(text("%s: near gradient within 0.2 deg (%.3f)", label,
                   gradient_error_deg(t.near_side.gradient, g.near_g)),
              gradient_error_deg(t.near_side.gradient, g.near_g) <= 0.2);
  ok &= check(text("%s: far gradient within 0.2 deg (%.3f)", label,
                   gradient_error_deg(t.far_side.gradient, g.far_g)),
              gradient_error_deg(t.far_side.gradient, g.far_g) <= 0.2);
  ok &= check(text("%s: the edge normal points the robot's way", label),
              dot(t.edge_normal, dir(heading_deg)) > 0.0);
  ok &= check(text("%s: the edge line passes within 0.2 cm of the true edge (%.3f)", label,
                   abs(t.distance_past_edge(g.edge_at))),
              abs(t.distance_past_edge(g.edge_at)) <= 0.2);
  if (out_terrain) {
    *out_terrain = t;
  }
  return ok;
}

/** Expect a refusal whose reason holds Substring. */
bool check_refusal(const std::string &label, const TestGround &g, const std::string &substring,
                   const TerrainFitInput &in) {
  Terrain t;
  std::string why;
  const bool found = fit(g, in, t, why);
  note(text("%s: %s", label, why));
  return check_not(text("%s: refused", label), found) &&
         check(text("%s: the reason says '%s' (%s)", label, substring, why),
               mentions(why, substring)) &&
         check_not(text("%s: no terrain on a refusal", label), t.valid);
}

bool check_refusal(const std::string &label, const TestGround &g, const std::string &substring) {
  return check_refusal(label, g, substring, stand_robot(g, Vec2d{}, 0.0));
}

/** An edge at Deg to the robot's heading through the usual point. */
TestGround angled(double deg) {
  TestGround g;
  g.normal = dir(deg);
  return g;
}

/** A plane gradient of Deg along the unit direction D. */
Vec2d slope(double deg, const Vec2d &d) { return d * tand(deg); }
} // namespace

// --- fits ---------------------------------------------------------------------------

TEST_CASE("Curb.Terrain.Fit.Square") {
  TestGround g;
  Terrain t;
  TerrainFitReport report;
  check_fit("square 15 cm climb", g, Vec2d{}, 0.0, &t);
  std::string why;
  fit(g, stand_robot(g, Vec2d{}, 0.0), t, why, &report);
  note(why);
  check_equal("the edge is 135 cm ahead of the front wheels", report.edge_distance_cm, 135.0f,
              0.05f);
  check_equal("seven lanes", count(report.lanes), 7);
  check_equal("no lane dropped", report.dropped_lane, static_cast<int>(kNone));
  check_not("no second edge seen", t.far_depth_observed);
  // The lanes end detect_range (350) past the front wheels: 215 cm past the edge.
  check_equal("far side seen to the end of view", t.far_depth_cm, 215.0f, 2.0f);
  check("the edge point is on the centreline, at the near surface",
        nearly_equal(t.edge_point, Vec3d(180.0, 0.0, 0.0), 0.05));
  check("planes fit exactly", t.near_side.fit_rms_cm < 1e-3f && t.far_side.fit_rms_cm < 1e-3f);
  TestGround down;
  down.near_z = 15.0;
  down.far_z = 0.0;
  check_fit("square 15 cm descent", down);
}

TEST_CASE("Curb.Terrain.Fit.Yaw15") { check_fit("15 deg", angled(15.0)); }

TEST_CASE("Curb.Terrain.Fit.Yaw30") {
  Terrain t;
  if (check_fit("30 deg", angled(30.0), Vec2d{}, 0.0, &t)) {
    check("positive: the robot's +Y wheels meet the edge first", t.approach_angle_deg > 29.0f);
  }
  // The same edge, the robot turned 20 deg and placed off to one side: the
  // angle is the edge's to the heading, not to the world's X.
  TestGround g = angled(50.0);
  check_fit("30 deg to a robot heading 20 deg", g, Vec2d(20.0, -40.0), 20.0);
}

TEST_CASE("Curb.Terrain.Fit.YawNeg30") {
  Terrain t;
  if (check_fit("-30 deg", angled(-30.0), Vec2d{}, 0.0, &t)) {
    check("negative: the -Y wheels meet the edge first", t.approach_angle_deg < -29.0f);
  }
}

TEST_CASE("Curb.Terrain.Fit.NearSlope6") {
  // The road the robot stands on sloping 6 deg towards the curb, away from
  // it, and either way along it -- squarely and at 30 deg.
  for (const double approach : {0.0, 30.0}) {
    for (const double toward : {0.0, 180.0, 90.0, -90.0}) {
      TestGround g = angled(approach);
      g.near_g = slope(6.0, dir(approach + toward));
      check_fit(text("near 6 deg towards %+.0f deg, approach %.0f", approach + toward, approach),
                g);
    }
  }
}

TEST_CASE("Curb.Terrain.Fit.FarSlope6") {
  for (const double approach : {0.0, -30.0}) {
    for (const double toward : {0.0, 180.0, 90.0, -90.0}) {
      TestGround g = angled(approach);
      g.far_g = slope(6.0, dir(approach + toward));
      check_fit(text("far 6 deg towards %+.0f deg, approach %.0f", approach + toward, approach), g);
    }
  }
}

TEST_CASE("Curb.Terrain.Fit.Grade6") {
  // A street graded 6 deg along the curb: both sides the same grade, so the
  // step is the same all along, and a graded road is no step.
  TestGround g;
  g.near_g = g.far_g = slope(6.0, Vec2d(0.0, 1.0));
  check_fit("6 deg grade", g);
  TestGround flat;
  flat.far_z = 0.0;
  flat.near_g = flat.far_g = slope(6.0, Vec2d(0.0, 1.0));
  Terrain t;
  std::string why;
  check_not("a graded road with no curb is no step",
            fit(flat, stand_robot(flat, Vec2d{}, 0.0), t, why));
  check(text("... and says so (%s)", why), mentions(why, "no step"));
}

TEST_CASE("Curb.Terrain.Fit.Twist6") {
  // The top twisted 6 deg along the edge against a level road: the step
  // grows along the edge, and its range across the footprint is what counts.
  TestGround g;
  g.far_g = slope(6.0, Vec2d(0.0, 1.0));
  Terrain t;
  if (check_fit("6 deg twist", g, Vec2d{}, 0.0, &t)) {
    check("the step's range spans the twist",
          t.step_height_range_cm.y() - t.step_height_range_cm.x() > 8.0f);
  }
  g.normal = dir(-30.0);
  check_fit("6 deg twist at -30 deg", g);
}

TEST_CASE("Curb.Terrain.Fit.Gutter") {
  // The road falling 6 deg into the curb; the far road rising 6 deg out of
  // the drop on the way down.
  TestGround up;
  up.near_g = slope(6.0, Vec2d(-1.0, 0.0));
  check_fit("gutter, climbing", up);
  TestGround down;
  down.near_z = 15.0;
  down.far_z = 0.0;
  down.far_g = slope(6.0, Vec2d(1.0, 0.0));
  check_fit("gutter, descending", down);
  TestGround angle = up;
  angle.normal = dir(30.0);
  angle.near_g = slope(6.0, -angle.normal);
  check_fit("gutter at 30 deg", angle);
}

TEST_CASE("Curb.Terrain.Fit.Noise2mm") {
  // 2 mm RMS on every trace: the planes average it out, the edge's bisection
  // is against half the step, and no spike is taken for an edge.
  TestGround g = angled(30.0);
  g.near_g = slope(4.0, dir(90.0));
  g.noise_cm = 0.2;
  Terrain t;
  if (check_fit("2 mm noise, 30 deg, near graded 4 deg", g, Vec2d{}, 0.0, &t)) {
    check(text("the near fit's RMS is the noise's (%.3f)", t.near_side.fit_rms_cm),
          t.near_side.fit_rms_cm > 0.12f && t.near_side.fit_rms_cm < 0.3f);
  }
  TestGround square;
  square.noise_cm = 0.2;
  square.noise = Random(11);
  check_fit("2 mm noise, square", square);
}

TEST_CASE("Curb.Terrain.Fit.OutlierLane") {
  // Something 3 cm tall on one lane 20 cm short of the curb: that lane's first jump is it, its edge
  // point is far off the line, and the lane is dropped -- the edge, the planes and the far depth
  // come from the rest.
  TestGround g;
  g.bumps.push_back({Vec2d(156.0, 13.0), Vec2d(164.0, 17.0), 3.0});
  Terrain t;
  TerrainFitReport report;
  check_fit("an object on the +Y middle lane", g, Vec2d{}, 0.0, &t);
  std::string why;
  fit(g, stand_robot(g, Vec2d{}, 0.0), t, why, &report);
  if (check("one lane dropped", report.dropped_lane != kNone)) {
    check_equal("... the one with the object", report.lanes[report.dropped_lane].offset_cm, 15.0f,
                0.01f);
  }
  check_equal("the far depth is the view's, not the object's", t.far_depth_cm, 215.0f, 2.0f);
}

TEST_CASE("Curb.Terrain.Fit.NoiseSeesNoSecondEdge") {
  // The far side's line starts from samples 2 cm apart: 2 mm of noise is no slope there, and so no
  // second edge further on.
  int cut = 0;
  for (int seed = 1; seed <= 60; ++seed) {
    TestGround g = angled(10.0);
    g.noise_cm = 0.2;
    g.noise = Random(seed);
    Terrain t;
    std::string why;
    if (!check(text("seed %d (%s)", seed, why), fit(g, stand_robot(g, Vec2d{}, 0.0), t, why))) {
      continue;
    }
    cut += t.far_depth_observed ? 1 : 0;
  }
  check_equal("fits that saw a second edge where there is none", cut, 0);
}

TEST_CASE("Curb.Terrain.FlatIsCheap") {
  // Most looks find no curb at all, and find it from the two outer tyre tracks.
  std::string why;
  Terrain t;
  TerrainFitReport report;
  TestGround curb;
  check("a curb", fit(curb, stand_robot(curb, Vec2d{}, 0.0), t, why, &report));
  const int all = report.traces;
  for (const double grade : {0.0, 5.0}) {
    TestGround g;
    g.near_g = g.far_g = slope(grade, dir(0.0));
    g.near_z = g.far_z = 0.0;
    check_not(text("nothing ahead on %.0f deg", grade),
              fit(g, stand_robot(g, Vec2d{}, 0.0), t, why, &report));
    check(text("... and says so: '%s'", why), why.find("no step within") != std::string::npos);
    check(text("... in %d traces, against %d for a curb", report.traces, all),
          report.traces * 2 < all);
  }
}

TEST_CASE("Curb.Terrain.Fit.LeaningFace") {
  // A face that leans back into view, 15 cm over 1.6 cm, both ways, the robot a little off square
  // so that every lane's samples fall at another place on it: the edge is where the face is halfway
  // up, on every lane, so the line through them keeps the angle.
  for (const double step : {15.0, -15.0}) {
    for (const double deg : {0.4, -7.0, 23.0}) {
      const Vec2d n = dir(deg);
      TestGround g;
      g.normal = n;
      g.far_z = step;
      g.custom = [n, step](const Vec2d &p, double &z) {
        const double d = dot(p - Vec2d(180.0, 0.0), n);
        z = step * clamp(d / 1.6, 0.0, 1.0);
        return true;
      };
      const TerrainFitInput in = stand_robot(g, Vec2d{}, 0.0);
      Terrain t;
      std::string why;
      const bool found = fit(g, in, t, why);
      const std::string label = text("step %+.0f at %+.1f deg", step, deg);
      if (!check(text("%s: found (%s)", label, why), found)) {
        continue;
      }
      check_equal(text("%s: the angle", label), static_cast<double>(t.approach_angle_deg), deg,
                  0.1);
      check(text("%s: the edge halfway down the face (%.3f)", label,
                 t.distance_past_edge(Vec2d(180.0, 0.0) + n * 0.8)),
            abs(t.distance_past_edge(Vec2d(180.0, 0.0) + n * 0.8)) < 0.2);
      check(text("%s: edge residual under 0.2 cm (%.3f)", label, t.edge_fit_residual_cm),
            t.edge_fit_residual_cm < 0.2f);
    }
  }
}

TEST_CASE("Curb.Terrain.FarAfterEdge") {
  // A 15 cm curb with a sidewalk 150 cm deep, then road again. Judged against the near plane, every
  // far sample is a 15 cm jump; the far side is judged against its own running fit, so the one
  // second edge is the sidewalk's end -- also on a sidewalk that rises 6 deg away.
  for (const double rise : {0.0, 6.0}) {
    TestGround g;
    g.far_g = slope(rise, Vec2d(1.0, 0.0));
    g.far_depth = 150.0;
    g.beyond_z = 0.0;
    TerrainFitInput in = stand_robot(g, Vec2d{}, 0.0);
    in.far_depth_need.wheelbase_cm = 90.0f;
    in.far_depth_need.extra_cm = 40.0f;
    Terrain t;
    std::string why;
    TerrainFitReport report;
    const std::string label = text("sidewalk rising %.0f deg", rise);
    if (!check(text("%s: found (%s)", label, why), fit(g, in, t, why, &report))) {
      continue;
    }
    check(text("%s: the second edge was seen", label), t.far_depth_observed);
    check_equal(text("%s: the far depth is the sidewalk's", label), t.far_depth_cm, 150.0f, 0.2f);
    for (const rammp::curb::TerrainLane &l : report.lanes) {
      if (l.used) {
        check(text("%s: lane %+.0f: its second edge at the sidewalk's end, not just past the curb "
                   "(%.2f)",
                   label, l.offset_cm, l.far_depth_cm),
              l.second_edge && abs(l.far_depth_cm - 150.0f) < 0.2f);
      }
    }
    check_equal(text("%s: the step", label), t.step_height_cm, 15.0f, 0.2f);
    check(text("%s: the far gradient", label),
          gradient_error_deg(t.far_side.gradient, g.far_g) <= 0.2);
  }
}

TEST_CASE("Curb.Terrain.FarDepth") {
  // What the far depth allows: enough; enough to start, the rest to be seen on the way (60 cm and
  // more in view); too little in view; seen too shallow. The need grows with the approach angle.
  rammp::curb::FarDepthNeed need;
  need.wheelbase_cm = 90.0f;
  need.track_cm = 50.0f;
  need.extra_cm = 40.0f;
  check_equal("square on: wheelbase plus extra", need.at(0.0f), 130.0f, 1e-3f);
  check_equal("at 30 deg: the footprint's extent across the edge", need.at(30.0f),
              90.0f * cos(std::numbers::pi / 6.0f) + 25.0f + 40.0f, 1e-3f);
  check_equal("either sense", need.at(-30.0f), need.at(30.0f), 1e-4f);

  TestGround g;
  TerrainFitInput in = stand_robot(g, Vec2d{}, 0.0);
  in.far_depth_need = need;
  in.detect_range_cm = 230.0f; // the view ends 95 cm past the edge
  Terrain t;
  std::string why;
  const bool starts = fit(g, in, t, why);
  if (check(text("95 cm in view of a need of 130: starts (%s)", why), starts)) {
    std::string verdict;
    check("... pending", rammp::curb::far_depth_verdict(t, need.at(0.0f), &verdict) ==
                             rammp::curb::FarDepth::PENDING);
    check_equal("... seen 95 cm deep", t.far_depth_cm, 95.0f, 2.0f);
    check_not("... to the end of view", t.far_depth_observed);
  }
  in.detect_range_cm = 180.0f; // 45 cm in view
  check_refusal("45 cm in view", g, "in view", in);
  in.detect_range_cm = 350.0f;
  check("all of it in view",
        fit(g, in, t, why) &&
            rammp::curb::far_depth_verdict(t, need.at(0.0f)) == rammp::curb::FarDepth::ENOUGH);

  Terrain seen = t;
  seen.far_depth_observed = true;
  seen.far_depth_cm = 100.0f;
  std::string verdict;
  check("seen 100 cm deep of 130: too shallow",
        rammp::curb::far_depth_verdict(seen, 130.0f, &verdict) ==
            rammp::curb::FarDepth::TOO_SHALLOW);
  check(text("... saying how deep (%s)", verdict), mentions(verdict, "100 cm deep"));
}

// --- refusals ------------------------------------------------------------------------

TEST_CASE("Curb.Terrain.Refuse.CurvedEdge") {
  // A curb bulging towards the robot on a 100 cm radius.
  TestGround g;
  const Vec2d c(280.0, 0.0);
  g.custom = [c](const Vec2d &p, double &z) {
    z = (distance(p, c) < 100.0 || p.x() > c.x()) ? 15.0 : 0.0;
    return true;
  };
  check_refusal("curved edge", g, "not straight");
}

TEST_CASE("Curb.Terrain.Refuse.KinkedEdge") {
  // Two straight curbs meeting on the centreline, 20 deg apart.
  TestGround g;
  const Vec2d e(180.0, 0.0);
  g.custom = [e](const Vec2d &p, double &z) {
    const Vec2d n = p.y() < 0.0 ? Vec2d(1.0, 0.0) : dir(20.0);
    z = dot(p - e, n) >= 0.0 ? 15.0 : 0.0;
    return true;
  };
  check_refusal("kinked edge", g, "not straight");
}

TEST_CASE("Curb.Terrain.Refuse.Ramp10") {
  // A 10 deg curb cut up to 15 cm, no face: never a jump, only a bend.
  TestGround g;
  g.custom = [](const Vec2d &p, double &z) {
    z = clamp((p.x() - 180.0) * tand(10.0), 0.0, 15.0);
    return true;
  };
  check_refusal("10 deg ramp", g, "no step within");
  // A steep one is seen as a jump, but its face is too wide.
  TestGround steep;
  steep.custom = [](const Vec2d &p, double &z) {
    z = clamp((p.x() - 180.0) * tand(60.0), 0.0, 15.0);
    return true;
  };
  check_refusal("60 deg ramp", steep, "a ramp, not a step");
}

TEST_CASE("Curb.Terrain.Refuse.Crown2pc") {
  // Crossing a road crowned 2 %: up to the crown 100 cm ahead, then down.
  TestGround g;
  g.custom = [](const Vec2d &p, double &z) {
    z = -0.02 * abs(p.x() - 100.0);
    return true;
  };
  check_refusal("2 % crown", g, "no step within");
}

TEST_CASE("Curb.Terrain.Refuse.StepTooSmallAtOneTrack") {
  // The top twisted so the curb is 1.5 cm at the -Y tyres and 6 cm at the +Y.
  TestGround g;
  g.far_z = 3.75;
  g.far_g = Vec2d(0.0, 4.5 / 60.0);
  check_refusal("1.5 cm at one track", g, "under MinStepHeight");
  // Just inside the tracks, but under 2 cm within the band beyond them.
  TestGround band;
  band.far_z = 5.0;
  band.far_g = Vec2d(0.0, 2.9 / 30.0);
  check_refusal("2.1 cm at one track, under 2 within the band", band, "under MinStepHeight");
}

TEST_CASE("Curb.Terrain.Refuse.StepSignChange") {
  // Up 6 cm at one track, down 6 cm at the other.
  TestGround g;
  g.far_z = 0.0;
  g.far_g = Vec2d(0.0, 0.2);
  check_refusal("sign change", g, "changes sign");
}

TEST_CASE("Curb.Terrain.Refuse.TooSteep") {
  TestGround g;
  g.near_g = slope(10.0, Vec2d(1.0, 0.0));
  check_refusal("10 deg road", g, "MaxSurfaceSlopeDeg");
  TestGround far_side;
  far_side.far_g = slope(9.0, Vec2d(0.0, 1.0));
  far_side.far_z = 12.0;
  check_refusal("9 deg sidewalk", far_side, "MaxSurfaceSlopeDeg");
}

TEST_CASE("Curb.Terrain.Refuse.TooOblique40") {
  check_refusal("40 deg", angled(40.0), "MaxApproachDeg");
  check_refusal("-40 deg", angled(-40.0), "MaxApproachDeg");
}

TEST_CASE("Curb.Terrain.Refuse.NarrowSidewalk") {
  // An 80 cm sidewalk for a robot that needs 130.
  TestGround g;
  g.far_depth = 80.0;
  TerrainFitInput in = stand_robot(g, Vec2d{}, 0.0);
  in.far_depth_need.wheelbase_cm = 90.0f;
  in.far_depth_need.extra_cm = 40.0f;
  check_refusal("80 cm sidewalk", g, "80 cm deep", in);
}

TEST_CASE("Curb.Terrain.Refuse.StandingAcross") {
  // The front wheels already up on the curb.
  TestGround g;
  g.edge_at = Vec2d(30.0, 0.0);
  check_refusal("front wheels on top", g, "standing across a step");
  // A rear wheel down in a hole.
  TestGround hole;
  TerrainFitInput in = stand_robot(hole, Vec2d{}, 0.0);
  in.wheels[4].centre[2] -= 4.0;
  check_refusal("a wheel 4 cm low", hole, "below the surface", in);
  // Not checked on a second look with the legs moving.
  in.check_wheels = false;
  Terrain t;
  std::string why;
  check(text("a second look does not check the wheels (%s)", why), fit(hole, in, t, why));
}

TEST_CASE("Curb.Terrain.Refuse.SomethingInTheWay") {
  // One lane may miss the edge the others make, but not because something stands there: between the
  // tyre tracks the robot would drive into it.
  struct Case {
    const char *what;
    Vec2d lo, hi;
    double height;
    bool fits;
  };
  const Case cases[] = {
      {"a post on the centre line, short of the curb", Vec2d(140.0, -4.0), Vec2d(148.0, 4.0), 90.0,
       false},
      {"a box on the +Y middle lane", Vec2d(150.0, 11.0), Vec2d(162.0, 19.0), 12.0, false},
      {"a post at the edge, on the curb", Vec2d(176.0, -4.0), Vec2d(190.0, 4.0), 90.0, false},
      {"a lid 3 cm high", Vec2d(150.0, -4.0), Vec2d(162.0, 4.0), 3.0, true},
      {"a hole", Vec2d(150.0, -4.0), Vec2d(162.0, 4.0), -10.0, true},
      {"a post beside the robot", Vec2d(140.0, 38.0), Vec2d(148.0, 42.0), 90.0, true},
  };
  for (const double step : {15.0, -15.0}) {
    for (const Case &c : cases) {
      TestGround g;
      g.far_z = step;
      g.bumps.push_back({c.lo, c.hi, c.height});
      const std::string what = text("%s, %+.0f cm", c.what, step);
      if (c.fits) {
        check_fit(what.c_str(), g);
      } else {
        check_refusal(what.c_str(), g, "between the tyre tracks");
      }
    }
  }
}

TEST_CASE("Curb.Terrain.Refuse.SomethingOnTheFarSide") {
  // On the far side something thin is one sample, a spike in the scan for edges, and what stands
  // just behind the face takes its lane out of the edge line: in the way all the same.
  for (const double step : {12.0, -12.0}) {
    for (const double wide : {3.0, 5.0, 8.0}) {
      for (const double past : {10.0, 40.0, 100.0}) {
        TestGround g;
        g.far_z = step;
        g.bumps.push_back(
            {Vec2d(180.0 + past, -0.5 * wide), Vec2d(180.0 + past + wide, 0.5 * wide), 90.0});
        const std::string what =
            text("a %.0f cm pole %.0f cm past a step of %+.0f", wide, past, step);
        Terrain t;
        std::string why;
        TerrainFitInput in = stand_robot(g, Vec2d{}, 0.0);
        in.far_depth_need = FarDepthNeed{90.0f, 50.0f, 30.0f};
        check_not(text("%s: refused (%s)", what, why), fit(g, in, t, why));
      }
    }
  }
  for (const double behind : {2.0, 2.5, 3.0, 3.5}) {
    TestGround g;
    g.far_z = 12.0;
    g.bumps.push_back({Vec2d(180.0 + behind, -8.0), Vec2d(210.0, 8.0), 40.0});
    Terrain t;
    std::string why;
    TerrainFitInput in = stand_robot(g, Vec2d{}, 0.0);
    in.far_depth_need = FarDepthNeed{90.0f, 50.0f, 30.0f};
    check_not(text("a bin %.1f cm behind the face: refused (%s)", behind, why), fit(g, in, t, why));
  }
}

TEST_CASE("Curb.Terrain.Fit.RoundedNose") {
  // Going down off a curb with a rounded nose: that is its face, not the ground bending.
  for (const double radius : {2.5, 3.0, 3.5}) {
    for (const double dist : {180.0, 180.9, 181.7}) {
      TestGround g;
      g.custom = [&](const Vec2d &p, double &z) {
        const double d = p.x() - dist;
        z = d >= 0.0       ? 0.0
            : d <= -radius ? 15.0
                           : 15.0 - radius + sqrt(radius * radius - (d + radius) * (d + radius));
        return true;
      };
      Terrain t;
      std::string why;
      check(text("a nose of %.1f cm, %.1f cm ahead (%s)", radius, dist, why),
            fit(g, stand_robot(g, Vec2d{}, 0.0), t, why));
    }
  }
}

TEST_CASE("Curb.Terrain.Fit.GutterPan") {
  // A road that falls to the face over the last 30 to 45 cm alone.
  for (const double wide : {30.0, 45.0}) {
    for (const double fall : {0.03, wide < 40.0 ? 0.05 : 0.02}) {
      TestGround g;
      g.custom = [&](const Vec2d &p, double &z) {
        const double before = 180.0 - p.x();
        z = before <= 0.0 ? 12.0 : -fall * max(0.0, wide - before);
        return true;
      };
      Terrain t;
      std::string why;
      check(text("a pan %.0f cm wide that falls %.0f %% (%s)", wide, 100.0 * fall, why),
            fit(g, stand_robot(g, Vec2d{}, 0.0), t, why));
    }
  }
}

TEST_CASE("Curb.Terrain.Refuse.SomethingPastWhereAnotherLaneSees") {
  // Met at an angle, one lane sees further onto the far side than the next: a pole there, short of
  // what the robot needs, is in its way though the other's view ends before it.
  TestGround g = angled(25.0);
  Terrain t;
  std::string why;
  TerrainFitInput in = stand_robot(g, Vec2d{}, 0.0);
  in.far_depth_need = FarDepthNeed{90.0f, 50.0f, 60.0f};
  in.detect_range_cm = 300.0f;
  check(text("with nothing there it is taken on (%s)", why), fit(g, in, t, why));
  check_not("... its end not in view", t.far_depth_observed);
  const double seen = t.far_depth_cm;
  const Vec2d n = unit(Vec2d(std::cos(deg_to_rad(25.0)), std::sin(deg_to_rad(25.0))));
  const double y = 15.0, past = seen + 5.0;
  const double x = g.edge_at.x() + (past - y * n.y()) / n.x();
  g.bumps.push_back({Vec2d(x, y - 4.0), Vec2d(x + 5.0, y + 4.0), 90.0});
  check_not(text("a pole %.0f cm past the edge, %.0f of it in view on every lane: refused (%s)",
                 past, seen, why),
            fit(g, in, t, why));
  check(text("... for that: %s", why), why.find("something stands") != std::string::npos);

  // Looked at again on the way, only measured: it ends the far side there, and what was seen of it
  // before, deeper and with nobody there yet, does not take that back.
  in.far_depth_need = FarDepthNeed{};
  in.check_wheels = false;
  check(text("measured (%s)", why), fit(g, in, t, why));
  check(text("... as far as it: %.1f cm, %s", t.far_depth_cm,
             t.far_depth_observed ? "its end" : "in view"),
        t.far_depth_observed && abs(t.far_depth_cm - past) < 4.0);
  Terrain before = t;
  before.far_depth_cm = static_cast<float>(seen + 40.0);
  before.far_depth_observed = false;
  const Terrain both = rammp::curb::blend_terrain(before, t, 0.5, in.heading);
  check(text("... and no deeper for an earlier look: %.1f cm", both.far_depth_cm),
        both.far_depth_observed && both.far_depth_cm == t.far_depth_cm);

  // So does a second edge there, and one that is nearer than the pole before the pole.
  for (const bool pole : {false, true}) {
    TestGround e = angled(25.0);
    e.far_depth = seen + 3.0;
    if (pole) {
      e.bumps = g.bumps;
      e.beyond_z = e.far_z - 3.0;
    }
    check(text("a second edge, %s (%s)", pole ? "a pole past it" : "nothing past it", why),
          fit(e, in, t, why));
    check(text("... as far as that: %.1f cm of %.1f, %s", t.far_depth_cm, e.far_depth,
               t.far_depth_observed ? "its end" : "in view"),
          t.far_depth_observed && abs(t.far_depth_cm - e.far_depth) < 3.0);
  }
}

TEST_CASE("Curb.Terrain.Fit.LastSamplesMissing") {
  // The last samples of a lane have too few after them to say whether the ground ends there.
  int tried = 0;
  for (double cut = 420.0; cut > 300.0; cut -= 1.0) {
    int missing = 0;
    TestGround g;
    g.custom = [&](const Vec2d &p, double &z) {
      z = p.x() >= 180.0 ? 15.0 : 0.0;
      const bool gone = p.x() > cut && abs(p.y()) < 2.0;
      missing += gone;
      return !gone;
    };
    Terrain t;
    std::string why;
    check(text("a curb (%s)", why), fit(g, stand_robot(g, Vec2d{}, 0.0), t, why));
    if (missing > 0 && missing <= kEdgePersistSamples) {
      ++tried;
      check_not(text("no second edge for the last %d missing", missing), t.far_depth_observed);
    } else if (missing > 3 * kEdgePersistSamples) {
      check("one where it ends", t.far_depth_observed);
      break;
    }
  }
  check("tried", tried > 0);
}

TEST_CASE("Curb.Terrain.Refuse.Ledge") {
  // Two steps too close together for a wheel to stand between them are not one.
  for (const double sign : {1.0, -1.0}) {
    for (const double ledge : {4.0, 5.0}) {
      for (const double x : {0.0, 0.7, 1.3}) {
        TestGround g;
        g.far_z = sign * 6.0;
        g.far_depth = ledge;
        g.beyond_z = sign * 15.0;
        const std::string what =
            text("%+.0f cm, %.0f cm on another %+.0f", sign * 6.0, ledge, sign * 9.0);
        const TerrainFitInput in = stand_robot(g, Vec2d(x, 0.0), 0.0);
        Terrain t;
        std::string why;
        check_not(text("%s: not taken for one step (%s)", what, why), fit(g, in, t, why));
      }
    }
  }
}

// --- the legacy profile and the approach's second looks -------------------------------

TEST_CASE("Curb.Terrain.LegacyProfile") {
  // A 10 deg edge: the profile's distance is the nearer front wheel's along
  // the heading, its skew the front track's.
  TestGround g = angled(10.0);
  const TerrainFitInput in = stand_robot(g, Vec2d{}, 0.0);
  Terrain t;
  std::string why;
  if (!check("found", fit(g, in, t, why))) {
    return;
  }
  ProfileSpec p;
  rammp::curb::fill_legacy_profile(t, in.wheels, in.origin, in.heading, p);
  // The +Y front wheel (y = +25) meets it first: the edge crosses y = 25 at
  // x = 180 - 25 tan 10.
  check_equal("edge distance from the nearer front wheel", p.edge_distance_cm,
              static_cast<float>(180.0 - 25.0 * tand(10.0) - 45.0), 0.05f);
  check_equal("skew over the 50 cm front track", p.edge_skew_cm,
              static_cast<float>(50.0 * tand(10.0)), 0.05f);
  check_equal("the step", p.step_height_cm, 15.0f, 0.05f);
  check_equal("the angle", p.approach_angle_deg, 10.0f, 0.05f);
  check("the terrain rides along", p.terrain.valid);

  const Terrain l = rammp::curb::level_terrain(-200.0, -15.0, Vec2d(100.0, 50.0), Vec2d(0.0, 1.0));
  check("a level terrain: valid", l.valid);
  check("... its edge square to the heading", nearly_equal(l.edge_normal, Vec2d(0.0, 1.0), 1e-9));
  check_equal("... the step", l.step_at(37.0), -15.0, 1e-6);
  check_equal("... its far side 15 cm down", l.surface_at(Vec2d(100.0, 51.0)), -215.0, 1e-6);
  check_equal("... its near side level at the ground", l.surface_at(Vec2d(300.0, 49.0)), -200.0,
              1e-6);
}

TEST_CASE("Curb.Terrain.Redetect") {
  // Looking again: how far a second look moved, and the blend of the two.
  TestGround g;
  Terrain a;
  std::string why;
  if (!check("found", fit(g, stand_robot(g, Vec2d{}, 0.0), a, why))) {
    return;
  }
  const rammp::curb::TerrainChange same = rammp::curb::compare_terrain(a, a);
  check("no change from itself", same.max_cm() < 1e-6 && same.max_deg() < 1e-6);

  TestGround moved;
  moved.edge_at = Vec2d(181.0, 0.0);
  moved.far_z = 16.0;
  moved.normal = dir(1.0);
  Terrain b;
  if (!check("found again", fit(moved, stand_robot(moved, Vec2d(10.0, 0.0), 0.0), b, why))) {
    return;
  }
  const rammp::curb::TerrainChange c = rammp::curb::compare_terrain(a, b);
  check_equal("the edge moved 1 cm", c.edge_cm, 1.0, 0.05);
  check_equal("... and turned 1 deg", c.edge_deg, 1.0, 0.05);
  check_equal("the far side rose 1 cm", c.far_cm, 1.0, 0.05);
  check("the near side did not move", c.near_cm < 0.05 && c.near_deg < 0.05);

  const Terrain half = rammp::curb::blend_terrain(a, b, 0.5, Vec2d(1.0, 0.0));
  check_equal("halfway: the step", half.step_height_cm, 15.5f, 0.05f);
  check_equal("halfway: the angle", half.approach_angle_deg, 0.5f, 0.05f);
  check_equal("halfway: the edge", abs(half.distance_past_edge(Vec2d(180.5, 0.0))), 0.0, 0.05);

  // The far depth: a second edge seen beats a view; the deeper of two views.
  Terrain v1 = a, v2 = a;
  v1.far_depth_cm = 100.0f;
  v2.far_depth_cm = 120.0f;
  check_equal("the deeper view",
              rammp::curb::blend_terrain(v1, v2, 0.5, Vec2d(1.0, 0.0)).far_depth_cm, 120.0f);
  v1.far_depth_observed = true;
  const Terrain s = rammp::curb::blend_terrain(v1, v2, 0.5, Vec2d(1.0, 0.0));
  check("a seen edge stays seen", s.far_depth_observed && s.far_depth_cm == 100.0f);
}

// --- contact geometry ----------------------------------------------------------------

TEST_CASE("Curb.Contact.RhoOnSlope") {
  // Against brute force: a cylinder of radius R and contact width W, axle level, resting on a
  // plane. Its centre stands over the plane point below it by the most any rim point's height over
  // the plane falls short.
  const double r = 10.0;
  const double w = 6.0;
  const Vec2d f(1.0, 0.0);
  const Vec2d a(0.0, 1.0);
  for (const Vec2d &g : {slope(6.0, f), slope(6.0, a), slope(6.0, -a),
                         slope(4.24, f) + slope(4.24, a), slope(8.0, dir(-150.0))}) {
    double brute = -std::numeric_limits<double>::max();
    for (int i = 0; i < 3600; ++i) {
      const double theta = 2.0 * std::numbers::pi * i / 3600.0;
      for (int j = 0; j <= 20; ++j) {
        const double v = -0.5 * w + w * j / 20.0;
        // The plane under the rim point (cos, v), less the rim point's height.
        brute = max(brute, g.x() * r * cos(theta) + g.y() * v - r * sin(theta));
      }
    }
    const double rho = rammp::curb::wheel_centre_height(r, w, g, f);
    check_equal(text("rho on (%.3f, %.3f)", g.x(), g.y()), rho, brute, 2e-3);
  }
  // The closed forms: 6 deg along the roll adds R (sqrt(1 +
  // tan^2) - 1); 6 deg across adds half the contact width times tan 6.
  check_equal("6 deg along", rammp::curb::wheel_centre_height(r, w, slope(6.0, f), f) - r,
              r * (1.0 / cos(deg_to_rad(6.0)) - 1.0), 1e-9);
  check_equal("6 deg across", rammp::curb::wheel_centre_height(r, w, slope(6.0, a), f) - r,
              0.5 * w * tand(6.0), 1e-9);
  check_equal("a narrower contact lifts it less",
              rammp::curb::wheel_centre_height(r, 0.5 * w, slope(6.0, a), f) - r,
              0.25 * w * tand(6.0), 1e-9);
  check_equal("level ground", rammp::curb::wheel_centre_height(r, w, Vec2d{}, f), r, 1e-12);
}

TEST_CASE("Curb.Contact.ContactWidthDefault") {
  // A leg that sets only its tyre's width sits flat across all of it; one
  // that also sets a narrower contact (rollers) uses that.
  const LegSpec leg;
  check_equal("a leg's contact width is unset by default", leg.contact_width_cm, 0.0f);
  check_equal("unset, it is the tyre's width",
              rammp::curb::contact_width(leg.tyre_width_cm, leg.contact_width_cm),
              leg.tyre_width_cm);
  check_equal("a wider tyre, unset: its own width", rammp::curb::contact_width(14.0f, 0.0f), 14.0f);
  check_equal("set: as set", rammp::curb::contact_width(14.0f, 4.0f), 4.0f);
  // And so on a cross slope the wider tyre lifts its centre by half its own
  // width times the slope, not half the old fixed default's.
  const Vec2d f(1.0, 0.0);
  check_equal("rho across a 6 deg slope from a 14 cm tyre's width",
              rammp::curb::wheel_centre_height(10.0, rammp::curb::contact_width(14.0f, 0.0f),
                                               slope(6.0, Vec2d(0.0, 1.0)), f) -
                  10.0,
              7.0 * tand(6.0), 1e-6);
}

namespace {
/** A flat curb: Near at 0, Far at Step, the edge at x = 0 square to +X. */
Terrain flat_curb(double step, double edge_deg = 0.0) {
  Terrain t = rammp::curb::level_terrain(0.0, step, Vec2d{}, dir(edge_deg));
  return t;
}

/** The rim's height over its bottom at U along the roll, for |U| <= R. */
double rim(double r, double u) { return sqrt(max(0.0, r * r - u * u)); }

/** Brute force: the most of surface + rim over a dense footprint grid. */
double brute_clearance(const Terrain &t, const Vec2d &c, const Vec2d &f, double r, double width,
                       double dilation) {
  const bool climb = t.step_height_cm >= 0.0f;
  const Vec2d a(-f.y(), f.x());
  double best = -std::numeric_limits<double>::max();
  for (int i = 0; i <= 2000; ++i) {
    const double u = -r + 2.0 * r * i / 2000.0;
    for (int j = 0; j <= 60; ++j) {
      const double v = -0.5 * width + width * j / 60.0;
      const Vec2d p = c + f * u + a * v;
      const double d = t.distance_past_edge(p);
      const bool high = climb ? d >= -dilation : d < dilation;
      const double s = high == climb ? t.far_side.height_at(p) : t.near_side.height_at(p);
      best = max(best, s + rim(r, u));
    }
  }
  return best;
}
} // namespace

TEST_CASE("Curb.Contact.ClearanceProfileClimb") {
  // Square on: with the curb top taken Dilation out over its face, the lip is at u* = -Dilation - d
  // along the wheel from its centre at d. The rim clears the top at sqrt(R^2 - u*^2) over it while
  // the lip is ahead of the centre, the full radius once it is under or behind it.
  const double r = 10.0, step = 15.0, dil = 3.0;
  const Terrain t = flat_curb(step);
  for (double d = -30.0; d <= 10.0; d += 0.5) {
    const double u = -dil - d;
    double closed = r; // the road under the near half
    if (u <= 0.0) {
      closed = step + r;
    } else if (u <= r) {
      closed = max(r, step + rim(r, u));
    }
    const double got =
        rammp::curb::clearance_height(t, Vec2d(d, 0.0), Vec2d(1.0, 0.0), r, 6.0, dil);
    check_equal(text("centre %+.1f cm from the edge", d), got, closed, 1e-6);
  }
}

TEST_CASE("Curb.Contact.ClearanceProfileDescent") {
  // Down a curb: the top taken Dilation out past its lip, at u* = Dilation
  // - d. The top is under the wheel's trailing part until the lip is behind
  // it; ahead of the centre the full radius over the top.
  const double r = 10.0, step = -15.0, dil = 2.0;
  const Terrain t = flat_curb(step);
  for (double d = -20.0; d <= 30.0; d += 0.5) {
    const double u = dil - d; // the top is under u < U
    double closed = step + r;
    if (u > 0.0) {
      closed = r;
    } else if (u >= -r) // the top's corner is the rim's rearmost point's to clear at U = -R
    {
      closed = max(step + r, rim(r, u));
    }
    const double got =
        rammp::curb::clearance_height(t, Vec2d(d, 0.0), Vec2d(1.0, 0.0), r, 6.0, dil);
    check_equal(text("centre %+.1f cm from the lip", d), got, closed, 1e-6);
  }
}

TEST_CASE("Curb.Contact.ObliqueLip30") {
  // The edge 30 deg to the wheel's roll, a wide tyre: its leading corner meets the lip first. Nine
  // samples along, three across, and the exact lip crossing on each line find what a dense grid
  // does, never less -- and more only by the grid's own resolution where the rim is steep (near the
  // end of its reach, the next grid point along can sit 0.1 cm lower on the rim). The middle line
  // alone misses the corner.
  const double r = 11.0, width = 10.0;
  for (const double step : {15.0, -15.0}) {
    const Terrain t = flat_curb(step, 30.0);
    const double dil = step > 0.0 ? 3.0 : 2.0;
    double worst = 0.0;
    double centre_only_short = 0.0;
    for (double d = -25.0; d <= 25.0; d += 0.25) {
      const Vec2d c = dir(30.0) * d; // centre D past the edge, on its normal through the origin
      const double got = rammp::curb::clearance_height(t, c, Vec2d(1.0, 0.0), r, width, dil);
      const double brute = brute_clearance(t, c, Vec2d(1.0, 0.0), r, width, dil);
      if (got < brute - 1e-6) {
        fail(text("step %+.0f, centre %+.2f: %.4f, under the dense grid's %.4f", step, d, got,
                  brute));
      }
      worst = max(worst, got - brute);
      centre_only_short =
          max(centre_only_short,
              brute - rammp::curb::clearance_height(t, c, Vec2d(1.0, 0.0), r, 0.0, dil));
    }
    check(text("step %+.0f: within 0.2 cm of the dense grid everywhere (%.4f)", step, worst),
          worst < 0.2);
    check(text("step %+.0f: the tyre's middle alone falls short by %.2f cm somewhere", step,
               centre_only_short),
          centre_only_short > 1.0);
  }
}

TEST_CASE("Curb.Contact.LipDilation") {
  // A wheel whose front is 2 cm short of the face, inside a 3 cm dilation:
  // it must already clear the curb top, though no part of it is over it.
  const double r = 10.0, step = 15.0;
  const Terrain t = flat_curb(step);
  const Vec2d c(-r - 2.0, 0.0);
  const double dilated = rammp::curb::clearance_height(t, c, Vec2d(1.0, 0.0), r, 6.0, 3.0);
  const double bare = rammp::curb::clearance_height(t, c, Vec2d(1.0, 0.0), r, 6.0, 0.0);
  check_equal("without the dilation only the road counts", bare, r, 1e-9);
  check_equal("with it the top's corner, 1 cm inside the rim's reach", dilated,
              step + rim(r, r - 1.0), 1e-9);
  // Descending: the top reaches edge_margin past the lip.
  const Terrain down = flat_curb(-step);
  check_equal(
      "down: a wheel 1 cm past the lip still clears the top",
      rammp::curb::clearance_height(down, Vec2d(r + 1.0, 0.0), Vec2d(1.0, 0.0), r, 6.0, 2.0),
      rim(r, -(r - 1.0)), 1e-9);
}
