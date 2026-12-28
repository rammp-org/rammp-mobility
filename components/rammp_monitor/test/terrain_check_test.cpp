// Tests for the ground as it is traced on the way against the terrain it was to be: the look at the
// traces ahead of and under each wheel, a wheel on something lying there, and a lifted wheel's rim
// over the ground traced under it -- each fed made-up numbers on a made-up terrain.

#include <limits>
#include <utility>
#include <vector>

#include "check.hpp"

#include "rammp_math/math.hpp"
#include "rammp_monitor/terrain_check.hpp"
#include "rammp_support/text.hpp"

using namespace rammp;
using namespace rammp::test;
using namespace rammp::monitor;

namespace {
/**
 * A made-up curb: the near surface at height 0 sloping near_grad, an edge square to +X at x = 100,
 * the far surface Step above it there sloping far_grad, Depth deep.
 */
Terrain made_terrain(double step, double depth, const Vec2d &near_grad = Vec2d{},
                     const Vec2d &far_grad = Vec2d{}) {
  Terrain t;
  t.valid = true;
  t.edge_normal = Vec2d(1.0, 0.0);
  t.edge_direction = Vec2d(0.0, 1.0);
  t.near_side.origin = Vec3d{};
  t.near_side.gradient = near_grad;
  t.edge_point = Vec3d(100.0, 0.0, t.near_side.height_at(Vec2d(100.0, 0.0)));
  t.far_side.origin = Vec3d(100.0, 0.0, t.edge_point.z() + step);
  t.far_side.gradient = far_grad;
  t.step_height_cm = static_cast<float>(step);
  t.far_depth_cm = static_cast<float>(depth);
  t.far_depth_observed = true;
  return t;
}

TerrainProbe probe(int leg, double x, double y, double z, bool hit = true) {
  TerrainProbe p;
  p.leg = leg;
  p.xy = Vec2d(x, y);
  p.z = z;
  p.hit = hit;
  p.above_z = z + 40.0;
  p.below_z = z - 60.0;
  return p;
}
} // namespace

TEST_CASE("Monitor.OnBump") {
  // Two wheels on the far surface, 4 deg of slope along the edge, each traced under it and 10, 20
  // and 30 cm ahead: the ground there so far (cm) over the surface as it was detected.
  const Terrain t = made_terrain(12.0, 300.0, Vec2d{}, Vec2d(0.0, -tan(deg_to_rad(4.0))));
  const auto on = [&](const std::vector<double> &off, int plane = 1, int hit = 8) {
    std::vector<TerrainProbe> p;
    for (int k = 0; k < count(off); ++k) {
      const Vec2d xy(130.0 + 10.0 * (k % 4), k < 4 ? -25.0 : 25.0);
      TerrainProbe one = probe(k / 4, xy.x(), xy.y(), t.far_side.height_at(xy) + off[k]);
      one.ahead_cm = 10.0 * (k % 4);
      one.hit = k < hit;
      p.push_back(one);
    }
    const TerrainCheck c = check_terrain(t, p, Vec2d{});
    return Vec2d(is_on_bump(0, plane, t, p, c), is_on_bump(1, plane, t, p, c));
  };
  check_equal("on the surface: neither", on({0, 0, 0, 0, 0, 0, 0, 0}), Vec2d(0, 0));
  check_equal("the first on something 0.6 cm high: it", on({0.6, 0, 0, 0, 0, 0, 0, 0}),
              Vec2d(1, 0));
  check_equal("both, across a ridge", on({1.4, 1.4, 0, 0, 1.4, 0, 0, 0}), Vec2d(1, 1));
  check_equal("0.4 cm: no more than traces are off by", on({0.4, 0, 0, 0, 0, 0, 0, 0}),
              Vec2d(0, 0));
  check_equal("something ahead of it, not under it", on({0, 1.4, 1.4, 0, 0, 0, 0, 0}), Vec2d(0, 0));
  check_equal("in a hollow", on({-1.4, 0, 0, 0, 0, 0, 0, 0}), Vec2d(0, 0));
  check_equal("the whole surface 1 cm higher than detected: that is the surface",
              on({1, 1, 1, 1, 1, 1, 1, 1}), Vec2d(0, 0));
  check_equal("and on something on that", on({1.7, 1, 1, 1, 1, 1, 1, 1}), Vec2d(1, 0));
  check_equal("one that is no number: nothing",
              on({infinite_reading<double>(), 0, 0, 0, 0, 0, 0, 0}), Vec2d(0, 0));
  check_equal("no height under it: nothing", on({1.4, 0, 0, 0, 0, 0, 0, 0}, 1, 0), Vec2d(0, 0));
  check_equal("three traces say too little", on({1.4, 0, 0}), Vec2d(0, 0));
  check_equal("traces of the far surface say nothing of the near one",
              on({1.4, 0, 0, 0, 0, 0, 0, 0}, 0), Vec2d(0, 0));
}

TEST_CASE("Monitor.CheckTerrain") {
  // A 12 cm curb, both surfaces sloping 4 deg in different ways, its far side
  // 80 cm deep.
  const double grad = tan(deg_to_rad(4.0));
  const Terrain t = made_terrain(12.0, 80.0, Vec2d(grad, 0.0), Vec2d(0.0, -grad));
  auto on = [&](int leg, double x, double y, double off) {
    const Vec2d xy(x, y);
    const double z =
        (t.distance_past_edge(xy) >= 0.0 ? t.far_side : t.near_side).height_at(xy) + off;
    return probe(leg, x, y, z);
  };
  {
    // On the planes: nothing off; a probe per surface counted, the face band
    // and past the far depth left out.
    const std::vector<TerrainProbe> p = {on(0, 50.0, 10.0, 0.0),  on(1, 90.0, -20.0, 0.0),
                                         on(2, 98.0, 0.0, 6.0),   on(3, 103.0, 5.0, -4.0),
                                         on(4, 130.0, 15.0, 0.0), on(5, 179.0, 0.0, 9.0)};
    const TerrainCheck c = check_terrain(t, p, Vec2d{});
    check(text("on the planes: worst %.4f cm", c.worst_cm), abs(c.worst_cm) < 1e-9);
    check_equal("two probes on the near surface (one in the face band left out)", c.probes[0], 2);
    check_equal("one on the far (one in the band, one past its depth left out)", c.probes[1], 1);
  }
  {
    // The far surface 2.6 cm lower than detected: the worst, signed, its leg
    // and surface; the medians by surface.
    std::vector<TerrainProbe> p = {on(0, 60.0, 0.0, 0.1), on(1, 70.0, 5.0, -0.1),
                                   on(2, 110.0, 0.0, -2.6), on(3, 120.0, 10.0, -2.6),
                                   on(4, 140.0, -10.0, -2.6)};
    p[3].ahead_cm = 20.0;
    const TerrainCheck c = check_terrain(t, p, Vec2d{});
    check(text("the worst %.3f cm, leg %d, surface %d", c.worst_cm, c.worst_leg, c.worst_plane),
          nearly_equal(c.worst_cm, -2.6, 1e-6) && c.worst_plane == 1 && c.worst_leg >= 2);
    check(text("the near median %.3f", c.median_cm[0]), abs(c.median_cm[0]) < 1e-6);
    check(text("the far median %.3f", c.median_cm[1]), nearly_equal(c.median_cm[1], -2.6, 1e-6));
    // Against a far bias of -1.5 the same probes are 1.1 cm off.
    const TerrainCheck b = check_terrain(t, p, Vec2d(0.0, -1.5));
    check(text("against the bias: %.3f", b.worst_cm), nearly_equal(b.worst_cm, -1.1, 1e-6));
  }
  {
    // A ridge 2.5 cm high on the far surface under one probe: the worst, the
    // median of the rest not moved by one.
    const std::vector<TerrainProbe> p = {on(0, 110.0, 0.0, 0.0), on(1, 125.0, 0.0, 2.5),
                                         on(2, 140.0, 0.0, 0.0)};
    const TerrainCheck c = check_terrain(t, p, Vec2d{});
    check(text("the ridge: worst %+.2f from leg %d", c.worst_cm, c.worst_leg),
          nearly_equal(c.worst_cm, 2.5, 1e-6) && c.worst_leg == 1);
    check(text("the median %.2f", c.median_cm[1]), abs(c.median_cm[1]) < 1e-6);
  }
  {
    // A trace that hit nothing where its surface lies within the span traced: a drop at least down
    // to the span's bottom. One whose surface lies outside the span says nothing.
    TerrainProbe hole = on(0, 60.0, 0.0, 0.0);
    hole.hit = false;
    TerrainProbe far_side = on(1, 60.0, 30.0, 0.0);
    far_side.hit = false;
    far_side.above_z = far_side.z - 50.0;
    far_side.below_z = far_side.z - 100.0;
    const TerrainCheck c = check_terrain(t, std::vector<TerrainProbe>{hole, far_side}, Vec2d{});
    check(text("a drop: %.1f cm, leg %d", c.worst_cm, c.worst_leg),
          nearly_equal(c.worst_cm, -60.0, 1e-6) && c.worst_leg == 0);
    check_equal("the trace that could not have hit it left out", c.probes[0], 1);
  }
}

TEST_CASE("Monitor.RimGap") {
  // A 10 cm wheel rolling along +X, 6 cm wide, its centre 12 cm over flat
  // ground at 0: 2 cm under its bottom.
  const Vec3d c(0.0, 0.0, 12.0);
  const Vec2d f(1.0, 0.0);
  const double r = 10.0;
  std::vector<TerrainProbe> p = {probe(3, -5.0, 0.0, 0.0), probe(3, 0.0, 0.0, 0.0),
                                 probe(3, 5.0, 0.0, 0.0)};
  check(text("flat ground: %.4f cm under its bottom", rim_gap(3, c, r, f, 6.0, p)),
        nearly_equal(rim_gap(3, c, r, f, 6.0, p), 2.0, 1e-9));
  // A step 8 cm up 5 cm ahead: the rim there is sqrt(100 - 25) under the
  // centre, 3.34 cm over the ground -- 4.66 cm into the step.
  p[2].z = 8.0;
  const double want = c.z() - sqrt(r * r - 25.0) - 8.0;
  check(text("a step ahead: %.4f against %.4f", rim_gap(3, c, r, f, 6.0, p), want),
        nearly_equal(rim_gap(3, c, r, f, 6.0, p), want, 1e-9));
  // Another leg's probes, ones off the tread or past the rim, do not count.
  std::vector<TerrainProbe> q = {probe(2, 0.0, 0.0, 11.0), probe(3, 0.0, 4.0, 11.0),
                                 probe(3, 10.0, 0.0, 11.0)};
  check_equal("nothing under it: the largest double", rim_gap(3, c, r, f, 6.0, q),
              std::numeric_limits<double>::max());
  // Turned 30 deg off the probes' line: a probe 5 cm along +X is 4.33 along
  // its rolling direction, 2.5 across -- inside a 6 cm tread.
  const Vec2d f30(cos(deg_to_rad(30.0)), sin(deg_to_rad(30.0)));
  std::vector<TerrainProbe> t30 = {probe(3, 5.0, 0.0, 4.0)};
  const double u = 5.0 * f30.x();
  check("turned 30 deg: the rim along its own rolling direction",
        nearly_equal(rim_gap(3, c, r, f30, 6.0, t30), c.z() - sqrt(r * r - u * u) - 4.0, 1e-9));
  check_equal("turned 30 deg on a 4 cm tread: off it", rim_gap(3, c, r, f30, 4.0, t30),
              std::numeric_limits<double>::max());
}

TEST_CASE("Monitor.CheckTerrain.NoNumber") {
  // A probe with something in it that is no number is as far off as can be, wherever it stands
  // among the others, and does not reach the median.
  const Terrain t = made_terrain(12.0, 80.0);
  const double nan = nan_reading<double>(), inf = infinite_reading<double>();
  const auto worst_of = [&](const auto &spoil) {
    int found = 0;
    for (int at = 0; at < 3; ++at) {
      std::vector<TerrainProbe> p = {probe(0, 50.0, 0.0, 0.2), probe(1, 60.0, 0.0, -3.0),
                                     probe(2, 70.0, 0.0, 0.4)};
      spoil(p[at]);
      const TerrainCheck c = check_terrain(t, p, Vec2d{});
      found += c.any && c.worst_cm < -1e9 && c.worst_leg == at && c.probes[0] == 2 &&
                       is_finite(c.median_cm[0])
                   ? 1
                   : 0;
    }
    return found;
  };
  check_equal("its height", worst_of([&](TerrainProbe &p) { p.z = nan; }), 3);
  check_equal("an infinite one", worst_of([&](TerrainProbe &p) { p.z = inf; }), 3);
  check_equal("where it is", worst_of([&](TerrainProbe &p) { p.xy[0] = nan; }), 3);
  check_equal("... across", worst_of([&](TerrainProbe &p) { p.xy[1] = -inf; }), 3);
  check_equal("nothing hit, and no span that nothing was hit in", worst_of([](TerrainProbe &p) {
                p.hit = false;
                p.above_z = p.below_z = 0.0;
              }),
              3);
  check_equal("... one the wrong way round", worst_of([](TerrainProbe &p) {
                p.hit = false;
                std::swap(p.above_z, p.below_z);
              }),
              3);
  check_equal("... one of no number", worst_of([&](TerrainProbe &p) {
                p.hit = false;
                p.below_z = nan;
              }),
              3);
  // And a terrain that is none.
  Terrain none = t;
  none.near_side.gradient[0] = nan;
  const std::vector<TerrainProbe> fine = {probe(0, 50.0, 0.0, 0.0)};
  check("a surface that is none", check_terrain(none, fine, Vec2d{}).worst_cm < -1e9);
  none = t;
  none.edge_normal[0] = nan;
  check("an edge", check_terrain(none, fine, Vec2d{}).worst_cm < -1e9);
  check("a bias", check_terrain(t, fine, Vec2d(nan, 0.0)).worst_cm < -1e9);
  std::vector<TerrainProbe> missed = fine;
  missed[0].hit = false;
  check("a bias, and nothing hit", check_terrain(t, missed, Vec2d(nan, 0.0)).worst_cm < -1e9);
}

TEST_CASE("Monitor.CheckTerrain.OfNoWheel") {
  // Heights that are no wheel's -- a camera's -- say as much: the worst is the worst.
  const Terrain t = made_terrain(12.0, 0.0); // (how deep the far side is, is not known: no end)
  std::vector<TerrainProbe> p = {probe(kNone, 50.0, 0.0, -30.0), probe(kNone, 60.0, 0.0, 0.05),
                                 probe(kNone, 900.0, 0.0, 12.0)};
  p[0].ahead_cm = 10.0;
  const TerrainCheck c = check_terrain(t, p, Vec2d{});
  check("some", c.any);
  check_equal("the worst", c.worst_cm, -30.0, 1e-9);
  check_equal("how far ahead", c.worst_ahead_cm, 10.0);
  check_equal("of no leg", c.worst_leg, kNone);
  check_equal("one far beyond the edge, on the far side", c.probes[1], 1);
  check_not("none on either surface: nothing said",
            check_terrain(t, std::vector<TerrainProbe>{probe(0, 99.0, 0.0, 6.0)}, Vec2d{}).any);
  check_equal("against the near side's bias", check_terrain(t, p, Vec2d(-29.0, 0.0)).median_cm[0],
              14.025, 1e-9);
}

TEST_CASE("Monitor.RimGap.NoNumber") {
  // A wheel, or what its probes hit, that is no number: into the ground as far as can be, whatever
  // the others say. A probe that hit nothing is none under it.
  const double nan = nan_reading<double>(), inf = infinite_reading<double>();
  const Vec3d c(0.0, 0.0, 12.0);
  const Vec2d f(1.0, 0.0);
  std::vector<TerrainProbe> p = {probe(3, -5.0, 0.0, 0.0), probe(3, 0.0, 0.0, 0.0),
                                 probe(3, 5.0, 0.0, 0.0)};
  for (int at = 0; at < 3; ++at) {
    std::vector<TerrainProbe> q = p;
    q[at].z = nan;
    check("a height", rim_gap(3, c, 10.0, f, 6.0, q) < -1e9);
    q = p;
    q[at].xy[0] = nan;
    check("a place", rim_gap(3, c, 10.0, f, 6.0, q) < -1e9);
    q[at].leg = 2;
    check("another's is none of its own", rim_gap(3, c, 10.0, f, 6.0, q) > 1.9);
  }
  for (const Vec3d &where : {Vec3d(inf, 0.0, 12.0), Vec3d(0.0, nan, 12.0), Vec3d(0.0, 0.0, inf)}) {
    check("the wheel", rim_gap(3, where, 10.0, f, 6.0, p) < -1e9);
  }
  check("its radius", rim_gap(3, c, nan, f, 6.0, p) < -1e9);
  check("the way it rolls", rim_gap(3, c, 10.0, Vec2d(1.0, nan), 6.0, p) < -1e9);
  check("its tread", rim_gap(3, c, 10.0, f, nan, p) < -1e9);
  p[1].hit = false;
  p[1].z = 11.0;
  check_equal("nothing hit: not under it", rim_gap(3, c, 10.0, f, 6.0, p),
              12.0 - sqrt(100.0 - 25.0), 1e-9);
}
