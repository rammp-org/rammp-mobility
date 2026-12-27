// Tests for the level assist's geometry (rammp_level/allocate.hpp).
//
// Who stands; the rigid plane of leg offsets and its signs; the ride height
// kept, and shifted where that buys reach; the plane scaled back at a travel
// limit, at a lifted leg's clearance and at a belly point; roll kept off the
// legs it must not move; the plane fitted back through a set of heights; the
// plane a hand-back takes back out of a pose, against the stance the legs go
// to next; and the travel a moved leg has left. Every number is made up: a six-wheeled
// robot (corners 90 cm apart fore/aft and 50 across, the middle pair 54
// across) on 9 cm wheels whose centres sit 20 cm under the chassis origin
// with 10 cm of travel either way, and a four-legged one whose front and
// rear legs are ganged pairs -- no robot's own.
//
// Beside each test: the change to the implementation it is there to catch.

#include "check.hpp"

#include "rammp_level/allocate.hpp"

using namespace rammp;
using namespace rammp::test;

namespace {
using rammp::level::Allocation;
using rammp::level::ClearancePoint;
using rammp::level::LegReach;
using rammp::level::Tuning;

/** Rigid to this (cm), exact to this (deg). */
constexpr Real kTight = 1.0e-9;
/** What 12 halvings of the share leave of a leg's offset (cm), with room. */
constexpr Real kSearchCm = 0.01;

void check_near(const std::string &what, Real actual, Real expected, Real tolerance) {
  check_equal(what, actual, expected, tolerance);
}

Real tan_deg(Real deg) { return tan(deg_to_rad(deg)); }

LegReach make_leg(Real x, Real y, bool roll = true) {
  LegReach leg;
  leg.xy = Vec2(x, y);
  leg.base_z = -20.0;
  leg.measured_z = -20.0;
  leg.min_z = -30.0;
  leg.max_z = -10.0;
  leg.radius_cm = 9.0;
  leg.roll = roll;
  return leg;
}

/** Front, centre, rear; -Y then +Y of each. */
std::vector<LegReach> six_wheels() {
  return {make_leg(45.0, -25.0), make_leg(45.0, 25.0),   make_leg(0.0, -27.0),
          make_leg(0.0, 27.0),   make_leg(-45.0, -25.0), make_leg(-45.0, 25.0)};
}

/** Two drive legs roll reaches, then a front and a rear ganged pair it
 *  does not. The pairs are put 6 cm off the centre line on purpose: at
 *  y = 0 a roll that leaked into them would move nothing and no test
 *  could tell. */
std::vector<LegReach> two_drives_two_pairs() {
  return {make_leg(0.0, -28.0), make_leg(0.0, 28.0), make_leg(40.0, 6.0, false),
          make_leg(-35.0, 6.0, false)};
}

void stand(std::vector<LegReach> &legs, const Tuning &tuning) {
  rammp::level::support_mask(legs, std::span<const bool>(), tuning);
}

Allocation allocate_for(const std::vector<LegReach> &legs, const Vec2 &deg, const Tuning &tuning,
                        Real prev_ride_cm = 0.0, Real max_ride_step_cm = 0.0) {
  return rammp::level::allocate(legs, std::span<const ClearancePoint>(), deg, tuning, prev_ride_cm,
                                max_ride_step_cm);
}

/** The mean rise of a plane over the standing legs. */
Real support_mean(const std::vector<LegReach> &legs, const Vec2 &deg) {
  Real sum = 0.0;
  int count = 0;
  for (const LegReach &leg : legs) {
    if (leg.support) {
      sum += rammp::level::plane_rise(leg.xy, leg.roll, deg);
      ++count;
    }
  }
  return count > 0 ? sum / count : 0.0;
}

/** What leg Index gets from a rigid plane with nothing limiting it. */
Real rigid_dz(const std::vector<LegReach> &legs, int index, const Vec2 &deg, Real height_cm) {
  return rammp::level::plane_rise(legs[index].xy, legs[index].roll, deg) - support_mean(legs, deg) -
         height_cm;
}

/** How far (cm) the worst standing leg is from the rigid plane the
 *  allocation says it applied. */
Real worst_off_plane(const std::vector<LegReach> &legs, const Allocation &a) {
  Real worst = 0.0;
  for (int index = 0; index < count(legs); ++index) {
    if (legs[index].support) {
      worst = max(worst, abs(a.dz[index] - rigid_dz(legs, index, a.applied_deg, a.height_cm)));
    }
  }
  return worst;
}
} // namespace

// Catches: a per-leg clamp, taper or gain applied to a leg inside its travel
// (the offsets stop being one plane); the per-axis clamp cutting a plane that
// is inside it.
TEST_CASE("Level.Allocate.PlaneIsRigid") {
  const Tuning tuning;
  std::vector<LegReach> legs = six_wheels();
  stand(legs, tuning);

  const Vec2 wanted(3.0, 2.0);
  const Allocation a = allocate_for(legs, wanted, tuning);
  check_equal("an offset per leg", count(a.dz), count(legs));
  check_near("all of the plane fits", a.fraction, 1.0, kTight);
  check_near("applied pitch", a.applied_deg.x(), 3.0, kTight);
  check_near("applied roll", a.applied_deg.y(), 2.0, kTight);
  check_near("no ride shift", a.height_cm, 0.0, kTight);
  check_equal("no limiting leg", a.limiting_leg, static_cast<int>(kNone));
  check_equal("no limiting point", a.limiting_point, static_cast<int>(kNone));
  check_near("the rate use is the law's to fill", a.rate_use, 0.0, kTight);
  for (int index = 0; index < count(legs) && index < count(a.dz); ++index) {
    // Affine in the wheel's place: x tan(pitch) + y tan(roll), nothing else.
    const Real expected = legs[index].xy.x() * tan_deg(3.0) + legs[index].xy.y() * tan_deg(2.0);
    check_near(text("leg %d on the plane", index), a.dz[index], expected, kTight);
  }
}

// Catches: the pitch term negated (fronts extending for a nose-up correction).
TEST_CASE("Level.Allocate.PitchSign") {
  const Tuning tuning;
  std::vector<LegReach> legs = six_wheels();
  stand(legs, tuning);

  const Allocation a = allocate_for(legs, Vec2(2.0, 0.0), tuning);
  if (!check_equal("an offset per leg", count(a.dz), 6)) {
    return;
  }
  // A positive pitch correction drops the nose: the fronts retract (+), the
  // rears extend (-), the middle pair stays.
  const Real rise = 45.0 * tan_deg(2.0);
  check_near("front -Y retracts", a.dz[0], rise, kTight);
  check_near("front +Y retracts", a.dz[1], rise, kTight);
  check_near("centre -Y stays", a.dz[2], 0.0, kTight);
  check_near("centre +Y stays", a.dz[3], 0.0, kTight);
  check_near("rear -Y extends", a.dz[4], -rise, kTight);
  check_near("rear +Y extends", a.dz[5], -rise, kTight);
}

// Catches: x and y swapped in the plane (a roll correction pitching the
// robot), or the roll term negated.
TEST_CASE("Level.Allocate.RollSign") {
  const Tuning tuning;
  std::vector<LegReach> legs = six_wheels();
  stand(legs, tuning);

  const Allocation a = allocate_for(legs, Vec2(0.0, 2.0), tuning);
  if (!check_equal("an offset per leg", count(a.dz), 6)) {
    return;
  }
  // A positive roll correction drops the +Y side: +Y legs retract, whatever
  // their fore/aft place; the middle pair, further out, moves the most.
  check_near("front -Y extends", a.dz[0], -25.0 * tan_deg(2.0), kTight);
  check_near("front +Y retracts", a.dz[1], 25.0 * tan_deg(2.0), kTight);
  check_near("centre -Y extends", a.dz[2], -27.0 * tan_deg(2.0), kTight);
  check_near("centre +Y retracts", a.dz[3], 27.0 * tan_deg(2.0), kTight);
  check_near("rear -Y extends", a.dz[4], -25.0 * tan_deg(2.0), kTight);
  check_near("rear +Y retracts", a.dz[5], 25.0 * tan_deg(2.0), kTight);
}

// Catches: the mean taken over every leg instead of the standing ones (a
// lifted leg would then change the ride height), or not taken off at all.
TEST_CASE("Level.Allocate.KeepsRideHeight") {
  const Tuning tuning;
  std::vector<LegReach> legs = six_wheels();
  // The front +Y wheel held 5 cm up: five legs stand.
  legs[1].base_z = -15.0;
  stand(legs, tuning);
  check_not("the raised leg does not stand", legs[1].support);

  const Vec2 wanted(3.0, 1.0);
  const Allocation a = allocate_for(legs, wanted, tuning);
  if (!check_equal("an offset per leg", count(a.dz), 6)) {
    return;
  }
  check_near("all of the plane fits", a.fraction, 1.0, kTight);
  Real support_sum = 0.0;
  for (int index = 0; index < 6; ++index) {
    if (legs[index].support) {
      support_sum += a.dz[index];
    }
  }
  check_near("the standing legs' offsets sum to nothing", support_sum, 0.0, kTight);
  // The lifted leg rides the same plane: the standing five's mean is not
  // zero on this lopsided set, and the lifted leg carries the difference.
  const Real mean = support_mean(legs, wanted);
  check("the standing set is lopsided (the test can tell the two means apart)", abs(mean) > 0.3);
  check_near("the lifted leg on the standing legs' plane", a.dz[1],
             45.0 * tan_deg(3.0) + 25.0 * tan_deg(1.0) - mean, kTight);
}

// Catches: the ride shift's sign (a positive shift must extend every leg),
// the shift not used at all, its allowance's two ends swapped, the slew
// window around last tick's shift ignored, and a shift held on after it is
// no longer needed.
TEST_CASE("Level.Allocate.ShiftsHeightForReach") {
  const Vec2 wanted(3.0, 0.0);
  const Real rise = 45.0 * tan_deg(3.0); // 2.36 cm at the fronts

  // Legs near the top of their travel: 1 cm of retraction left inside the
  // margin, plenty of extension.
  Tuning tuning;
  std::vector<LegReach> legs = six_wheels();
  for (LegReach &leg : legs) {
    leg.max_z = -18.5;
  }
  stand(legs, tuning);
  {
    const Allocation a = allocate_for(legs, wanted, tuning);
    check("no allowance: the plane is scaled back", a.fraction < 0.9);
    check_near("no allowance: no shift", a.height_cm, 0.0, kTight);
    check_near("no allowance: no reach left", a.reach_left, 0.0, kTight);
  }
  tuning.ride_height_up_cm = 3.0;
  {
    // Raising the chassis extends every leg, which gives the fronts back
    // the retraction the plane needs. No more of it than that.
    const Allocation a = allocate_for(legs, wanted, tuning, 0.0, 10.0);
    check_near("raised: all of the plane fits", a.fraction, 1.0, kTight);
    check_near("raised: by just what the fronts are short of", a.height_cm, rise - 1.0, 1.0e-6);
    if (check_equal("raised: an offset per leg", count(a.dz), 6)) {
      check_near("raised: the fronts on their margin", a.dz[0], 1.0, 1.0e-6);
      check_near("raised: the rears extended by the plane and the shift", a.dz[4],
                 -rise - (rise - 1.0), 1.0e-6);
      check_near("raised: still one plane", worst_off_plane(legs, a), 0.0, kTight);
    }
    check_near("raised: the fronts' margin is the travel left", a.min_margin_cm, 0.5, 1.0e-6);
    // The reach left counts the ride height still free. Within the travel
    // the wanted tilt is planned with (2 cm of soft zone kept back) the
    // fronts have no retraction of their own: all 2.36 cm the plane needs
    // comes off the 3 cm the chassis may rise, and the plane would fit
    // 3 / 2.36 times over.
    check_near("raised: the reach left is the ride height still free", a.reach_left,
               1.0 - rise / 3.0, 0.01);
    check("raised: ... and what would stop it is a leg's travel",
          a.nearest_limit == rammp::level::ReachLimit::LEG_TRAVEL);
  }
  {
    // The shift may only move 0.5 cm this tick: the plane waits for it.
    const Allocation a = allocate_for(legs, wanted, tuning, 0.0, 0.5);
    check("slewed: only part of the plane yet", a.fraction > 0.1 && a.fraction < 0.9);
    // (To within the search: the shift is the least that fits the share found.)
    check("slewed: as far as the slew allows, no further",
          a.height_cm <= 0.5 + kTight && a.height_cm > 0.5 - kSearchCm);
    if (check_equal("slewed: an offset per leg", count(a.dz), 6)) {
      check("slewed: the fronts on their margin",
            a.dz[0] <= 1.0 + kTight && a.dz[0] > 1.0 - kSearchCm);
    }
  }
  {
    // Nothing wanted any more: the shift goes home at the slew rate, not
    // at once and not never.
    const Allocation a = allocate_for(legs, Vec2{}, tuning, 1.4, 0.5);
    check_near("return: all of nothing fits", a.fraction, 1.0, kTight);
    check_near("return: one slew step back", a.height_cm, 0.9, kTight);
    if (check_equal("return: an offset per leg", count(a.dz), 6)) {
      check_near("return: every leg still extended by the shift", a.dz[3], -0.9, kTight);
    }
  }
  {
    // The other way: legs near the bottom of their travel, and leave to
    // sink. The rears cannot extend 2.36, so the chassis comes down.
    Tuning sink;
    sink.ride_height_down_cm = 3.0;
    std::vector<LegReach> low = six_wheels();
    for (LegReach &leg : low) {
      leg.min_z = -21.5;
    }
    stand(low, sink);
    const Allocation a = allocate_for(low, wanted, sink, 0.0, 10.0);
    check_near("sunk: all of the plane fits", a.fraction, 1.0, kTight);
    check_near("sunk: by just what the rears are short of", a.height_cm, -(rise - 1.0), 1.0e-6);
  }
  {
    // The shift left high by an earlier plane, and a stance that allows
    // none (one leg on its upper margin, one on its lower): nothing fits
    // this tick. The rate limit wins, and the hard clamp keeps the leg
    // that cannot follow inside its travel.
    std::vector<LegReach> stuck = six_wheels();
    stuck[0].max_z = -19.7;
    stuck[5].min_z = -20.2;
    stand(stuck, tuning);
    const Allocation a = allocate_for(stuck, Vec2{}, tuning, 2.0, 0.5);
    check_near("stuck: no share", a.fraction, 0.0, kTight);
    check_near("stuck: one slew step towards the stance's height", a.height_cm, 1.5, kTight);
    if (check_equal("stuck: an offset per leg", count(a.dz), 6)) {
      check_near("stuck: a free leg follows the shift", a.dz[2], -1.5, kTight);
      check_near("stuck: the short leg stops at its travel", a.dz[5], -0.2, kTight);
    }
  }
}

// Catches: the travel margin left out (a leg run to its stop), the search
// returning the end that does not fit (a leg past its margin), a share cut
// when the plane still fits, the limiting leg not named, and the extra margin
// of allocate_fraction ignored.
TEST_CASE("Level.Allocate.ScalesBackAtReach") {
  const Tuning tuning;
  // 3 cm of travel either way; 2.5 inside the margin.
  std::vector<LegReach> legs = six_wheels();
  for (LegReach &leg : legs) {
    leg.min_z = -23.0;
    leg.max_z = -17.0;
  }
  stand(legs, tuning);
  const std::span<const ClearancePoint> no_points;

  // The front +Y leg is asked for 4.4 cm, the rear -Y leg for as much the
  // other way.
  const Vec2 wanted(5.0, 1.0);
  const Allocation a = allocate_for(legs, wanted, tuning);
  check("scaled back", a.fraction > 0.3 && a.fraction < 0.8);
  check_near("applied pitch is the share of the wanted", a.applied_deg.x(), 5.0 * a.fraction,
             kTight);
  check_near("applied roll is the share of the wanted", a.applied_deg.y(), 1.0 * a.fraction,
             kTight);
  check("one of the two legs at their limits is named", a.limiting_leg == 1 || a.limiting_leg == 4);
  check_equal("no point is named", a.limiting_point, static_cast<int>(kNone));
  if (check_equal("an offset per leg", count(a.dz), 6)) {
    check("the limiting leg sits on its margin, not past it",
          a.dz[1] <= 2.5 + kTight && a.dz[1] > 2.5 - kSearchCm);
    check("and its opposite on the other one",
          a.dz[4] >= -2.5 - kTight && a.dz[4] < -2.5 + kSearchCm);
    check_near("still one plane", worst_off_plane(legs, a), 0.0, kTight);
  }
  check("the margin is what is left of the travel",
        a.min_margin_cm >= 0.5 - kTight && a.min_margin_cm < 0.5 + kSearchCm);
  check("no reach left", a.reach_left >= 0.0 && a.reach_left < 0.01);

  check_near("AllocateFraction finds the same share",
             rammp::level::allocate_fraction(legs, no_points, wanted, tuning, 0.0), a.fraction,
             kTight);
  const Real pulled = rammp::level::allocate_fraction(legs, no_points, wanted, tuning, 1.0);
  // 1.5 cm instead of 2.5: about three fifths of the share.
  check("a further margin leaves less", pulled < 0.7 * a.fraction && pulled > 0.5 * a.fraction);

  // "Exactly when": a hair inside the margin all of it fits, a hair past
  // it does not.
  const Real just_in_deg = rad_to_deg(atan(2.49 / 45.0));
  const Real just_out_deg = rad_to_deg(atan(2.51 / 45.0));
  const Allocation in = allocate_for(legs, Vec2(just_in_deg, 0.0), tuning);
  const Allocation out = allocate_for(legs, Vec2(just_out_deg, 0.0), tuning);
  check_near("just inside: all of it", in.fraction, 1.0, kTight);
  check_equal("just inside: no limiting leg", in.limiting_leg, static_cast<int>(kNone));
  check("just inside: no limit named", in.limit == rammp::level::ReachLimit::NONE);
  // The reach left is of the travel the wanted tilt is PLANNED with: the
  // soft zone (2 cm) is kept back, which leaves these legs 0.5 cm of it.
  check_near("just inside the margin, far past the planned reach: none left", in.reach_left, 0.0,
             kTight);
  check("... and it is a leg's travel that is nearest",
        in.nearest_limit == rammp::level::ReachLimit::LEG_TRAVEL);
  {
    const Allocation half = allocate_for(legs, Vec2(rad_to_deg(atan(0.25 / 45.0)), 0.0), tuning);
    check_near("0.25 cm of a planned 0.5: half the reach left", half.reach_left, 0.5, 1.0e-6);
    Tuning no_zone = tuning;
    no_zone.soft_zone_cm = 0.0;
    const Allocation hard = allocate_for(legs, Vec2(just_in_deg, 0.0), no_zone);
    check("with no soft zone the planned reach is the margin's: a little left",
          hard.reach_left > 0.0 && hard.reach_left < 0.01);
  }
  check("scaled back: the limit is a leg's travel",
        a.limit == rammp::level::ReachLimit::LEG_TRAVEL);
  check("just outside: not all of it", out.fraction < 1.0 && out.fraction > 0.99);
  check("just outside: a front or rear leg named", out.limiting_leg == 0 || out.limiting_leg == 1 ||
                                                       out.limiting_leg == 4 ||
                                                       out.limiting_leg == 5);
}

// Catches: a lifted leg held to a standing leg's limits (the whole plane cut
// for a wheel that is in the air), and a lifted leg's offset not stopped at
// its travel.
TEST_CASE("Level.Allocate.LiftedLegClampsQuietly") {
  const Tuning tuning;
  std::vector<LegReach> legs = six_wheels();
  // The front +Y wheel held 8 cm up, with 2 cm of retraction and 1 cm of
  // extension left to it.
  legs[1].base_z = -12.0;
  legs[1].min_z = -13.0;
  stand(legs, tuning);

  const Allocation up = allocate_for(legs, Vec2(4.0, 0.0), tuning);
  const Allocation down = allocate_for(legs, Vec2(-4.0, 0.0), tuning);
  if (!check_equal("an offset per leg", count(up.dz), 6) ||
      !check_equal("an offset per leg", count(down.dz), 6)) {
    return;
  }
  check("the plane asks the lifted leg for more than it has",
        rigid_dz(legs, 1, Vec2(4.0, 0.0), 0.0) > 3.5);
  check_near("retracting: all of the plane fits", up.fraction, 1.0, kTight);
  check_equal("retracting: nothing limits", up.limiting_leg, static_cast<int>(kNone));
  check_near("retracting: the lifted leg stops at its travel", up.dz[1], 2.0, kTight);
  check_near("retracting: the standing legs keep the whole plane", worst_off_plane(legs, up), 0.0,
             kTight);
  // A lifted leg resting on its stop is not the robot out of reach: it has
  // its clearance to spend. Held 8 cm up it may lose 5.5 of that (2.5 kept),
  // and with its 2 cm of travel may be asked 7.5 cm; the plane asks
  // 45 tan(4 deg) + (the standing legs' mean, 9 tan(4 deg)) = 3.78. That is
  // what the reach left and the margin are now counted from: of whatever is
  // nearest stopping the plane, a leg's travel or not.
  const Real asked_cm = rigid_dz(legs, 1, Vec2(4.0, 0.0), 0.0);
  check_near("retracting: the lifted leg's clearance is what is nearest used up", up.reach_left,
             1.0 - asked_cm / 7.5, 1.0e-6);
  check_near("retracting: the room left is its clearance over the least it may keep",
             up.min_margin_cm, 7.5 - asked_cm, 1.0e-6);
  check("retracting: (a good part of it)", up.reach_left > 0.4 && up.min_margin_cm > 3.0);
  {
    // (The other front leg, which stands, is asked as much of a planned
    // 7.5 cm: a tie. With no soft zone it has 9.5, and the lifted leg's
    // clearance is the nearer by itself.)
    Tuning no_zone = tuning;
    no_zone.soft_zone_cm = 0.0;
    const Allocation hard = allocate_for(legs, Vec2(4.0, 0.0), no_zone);
    check_near("retracting, no soft zone: the same share of the lifted leg's "
               "clearance",
               hard.reach_left, 1.0 - asked_cm / 7.5, 1.0e-6);
    check("retracting, no soft zone: ... and it is named as that",
          hard.nearest_limit == rammp::level::ReachLimit::LIFTED_CLEARANCE);
  }
  {
    // Extending, a lifted leg only ends up higher: it uses nothing up.
    check("extending: the lifted leg is not what is nearest",
          down.nearest_limit != rammp::level::ReachLimit::LIFTED_CLEARANCE);
  }

  check_near("extending: all of the plane fits", down.fraction, 1.0, kTight);
  check_near("extending: the lifted leg stops at its travel", down.dz[1], -1.0, kTight);
}

// Catches: a lifted leg never limiting anything (its wheel driven into the
// ground by the standing legs' plane), and min_lifted_clearance_cm not read.
TEST_CASE("Level.Allocate.LiftedClearanceBinds") {
  Tuning tuning;
  std::vector<LegReach> legs = six_wheels();
  // The front +Y wheel held 3 cm up with half a centimetre of retraction
  // left: it may fall 0.5 cm short of the plane before its clearance is
  // under the 2.5 asked.
  legs[1].base_z = -17.0;
  legs[1].max_z = -16.5;
  stand(legs, tuning);
  check_not("the raised leg does not stand", legs[1].support);
  check_near("its clearance is the stance's", legs[1].baseline_clearance_cm, 3.0, kTight);

  const Vec2 wanted(3.0, 0.0);
  const Allocation a = allocate_for(legs, wanted, tuning);
  check("scaled back", a.fraction > 0.2 && a.fraction < 0.5);
  check_equal("the lifted leg is named", a.limiting_leg, 1);
  check_equal("no point is named", a.limiting_point, static_cast<int>(kNone));
  if (check_equal("an offset per leg", count(a.dz), 6)) {
    check_near("the lifted leg at its travel", a.dz[1], 0.5, kTight);
    // The plane at the lifted wheel has come up 1 cm: 0.5 followed, 0.5
    // of clearance spent.
    const Real at_wheel = rigid_dz(legs, 1, a.applied_deg, a.height_cm);
    check("the plane stops where the clearance is used up",
          at_wheel <= 1.0 + kTight && at_wheel > 1.0 - kSearchCm);
  }

  // Allowed to touch down, it has 3.5 cm against the 2.8 asked.
  tuning.min_lifted_clearance_cm = 0.0;
  const Allocation free = allocate_for(legs, wanted, tuning);
  check_near("no clearance asked: all of the plane fits", free.fraction, 1.0, kTight);
}

// Catches: clearance points ignored, the ground's rise at a point taken with
// the wrong sign, the ground under the point assumed flat instead of fitted
// through the standing wheels, and the point's min_cm not read.
TEST_CASE("Level.Allocate.BellyPointBinds") {
  Tuning tuning;
  std::vector<LegReach> legs = six_wheels();
  stand(legs, tuning);

  // A point of the underside 40 cm ahead, 3 cm over the ground the wheels
  // stand on (their bottoms are at -29), which must keep 2: the ground may
  // come up 1 cm there.
  std::vector<ClearancePoint> points;
  ClearancePoint belly;
  belly.xy = Vec2(40.0, 0.0);
  belly.underside_z = -26.0;
  belly.min_cm = 2.0;
  points.push_back(belly);

  const Vec2 wanted(3.0, 0.0);
  {
    const Allocation a = rammp::level::allocate(legs, points, wanted, tuning, 0.0, 0.0);
    check("scaled back", a.fraction > 0.4 && a.fraction < 0.55);
    check_equal("the point is named", a.limiting_point, 0);
    check_equal("no leg is named", a.limiting_leg, static_cast<int>(kNone));
    const Real ground_rise = rammp::level::plane_rise(belly.xy, true, a.applied_deg);
    check("the ground under the point has come up its 1 cm",
          ground_rise <= 1.0 + kTight && ground_rise > 1.0 - kSearchCm);
    check_near("AllocateFraction reads the points too",
               rammp::level::allocate_fraction(legs, points, wanted, tuning, 0.0), a.fraction,
               kTight);
  }
  {
    const Allocation a = allocate_for(legs, wanted, tuning);
    check_near("without the point all of it fits", a.fraction, 1.0, kTight);
  }
  {
    // The other way the ground falls away from the point.
    const Allocation a = rammp::level::allocate(legs, points, Vec2(-3.0, 0.0), tuning, 0.0, 0.0);
    check_near("nose up: the point does not bind", a.fraction, 1.0, kTight);
  }
  {
    // Asked to keep only 0.5 cm, the point has 2.5 against the 2.1 needed.
    std::vector<ClearancePoint> lenient = points;
    lenient[0].min_cm = 0.5;
    const Allocation a = rammp::level::allocate(legs, lenient, wanted, tuning, 0.0, 0.0);
    check_near("a smaller clearance asked: all of it fits", a.fraction, 1.0, kTight);
  }
  {
    // A stance already nose down (fronts extended 2 cm, rears retracted
    // 2): the ground under the point is 1.8 cm lower than a level stance
    // would put it, and the point has room for the whole plane.
    Tuning wide;
    wide.support_band_in_cm = 10.0;
    wide.support_band_out_cm = 10.0;
    std::vector<LegReach> tilted = six_wheels();
    tilted[0].base_z = -22.0;
    tilted[1].base_z = -22.0;
    tilted[4].base_z = -18.0;
    tilted[5].base_z = -18.0;
    stand(tilted, wide);
    check("tilted stance: every leg stands", tilted[4].support && tilted[5].support);
    const Allocation a = rammp::level::allocate(tilted, points, wanted, wide, 0.0, 0.0);
    check_near("tilted stance: the fitted ground leaves room", a.fraction, 1.0, kTight);
  }
}

// Catches: roll ignored (roll leaking into a ganged pair, here 6 cm off the
// centre line so it shows), in the offsets or in the mean that keeps the
// ride height.
TEST_CASE("Level.Allocate.RollOnlyOnDriveSupports") {
  const Tuning tuning;
  std::vector<LegReach> legs = two_drives_two_pairs();
  stand(legs, tuning);

  const Allocation a = allocate_for(legs, Vec2(2.0, 3.0), tuning);
  if (!check_equal("an offset per leg", count(a.dz), 4)) {
    return;
  }
  check_near("all of the plane fits", a.fraction, 1.0, kTight);
  // Pitch over all four, roll as +- half the track on the two drives only.
  const Real mean = (40.0 - 35.0) * tan_deg(2.0) / 4.0;
  check_near("drive -Y: roll only", a.dz[0], -28.0 * tan_deg(3.0) - mean, kTight);
  check_near("drive +Y: roll only", a.dz[1], 28.0 * tan_deg(3.0) - mean, kTight);
  check_near("front pair: pitch only", a.dz[2], 40.0 * tan_deg(2.0) - mean, kTight);
  check_near("rear pair: pitch only", a.dz[3], -35.0 * tan_deg(2.0) - mean, kTight);
  check_near("the ride height is kept", a.dz[0] + a.dz[1] + a.dz[2] + a.dz[3], 0.0, kTight);

  // A pure roll leaves the pairs alone altogether.
  const Allocation roll = allocate_for(legs, Vec2(0.0, 3.0), tuning);
  if (check_equal("an offset per leg", count(roll.dz), 4)) {
    check_near("pure roll: front pair still", roll.dz[2], 0.0, kTight);
    check_near("pure roll: rear pair still", roll.dz[3], 0.0, kTight);
  }
}

// Catches: max_correction_deg not applied, applied as one total length instead
// of per axis (the pitch would be cut with the roll), or applied to pitch
// with the roll's limit.
TEST_CASE("Level.Allocate.RollCap") {
  Tuning tuning;
  tuning.max_correction_deg = Vec2(15.0, 6.0);
  std::vector<LegReach> legs = two_drives_two_pairs();
  stand(legs, tuning);

  const Allocation a = allocate_for(legs, Vec2(2.0, -10.0), tuning);
  // The cap is not "reach": the share is of the capped plane, and whole.
  check_near("all of the capped plane fits", a.fraction, 1.0, kTight);
  check_near("pitch untouched", a.applied_deg.x(), 2.0, kTight);
  check_near("roll at its cap, sign kept", a.applied_deg.y(), -6.0, kTight);
  if (check_equal("an offset per leg", count(a.dz), 4)) {
    check_near("the drives split the capped roll", a.dz[0] - a.dz[1], 56.0 * tan_deg(6.0), kTight);
    check_near("the pairs split the whole pitch", a.dz[2] - a.dz[3], 75.0 * tan_deg(2.0), kTight);
  }
}

// Catches: the memory ignored (one band, so a leg at the edge chatters), the
// two bands swapped, the measured height used instead of the baseline (an
// offset would then change who stands), and the clearance not written.
TEST_CASE("Level.Allocate.SupportBandHysteresis") {
  const Tuning tuning; // in at 1 cm, out at 2
  std::vector<LegReach> legs = six_wheels();
  // Front -Y 0.8 cm up, front +Y 1.5, centre -Y 2.5; the rest on the ground.
  legs[0].base_z = -19.2;
  legs[1].base_z = -18.5;
  legs[2].base_z = -17.5;
  // The joints say the centre -Y wheel is down (an offset is holding it
  // there): that must not make it a support leg.
  legs[2].measured_z = -20.0;
  // Stale flags, to see they are overwritten.
  legs[0].support = false;
  legs[2].support = true;
  legs[3].support = false;

  rammp::level::support_mask(legs, std::span<const bool>(), tuning);
  check("no memory: 0.8 cm stands", legs[0].support);
  check_not("no memory: 1.5 cm does not", legs[1].support);
  check_not("no memory: 2.5 cm does not", legs[2].support);
  check("no memory: on the ground stands", legs[3].support);
  check_near("clearance of the 0.8 cm leg", legs[0].baseline_clearance_cm, 0.8, kTight);
  check_near("clearance of the 1.5 cm leg", legs[1].baseline_clearance_cm, 1.5, kTight);
  check_near("clearance of the 2.5 cm leg", legs[2].baseline_clearance_cm, 2.5, kTight);
  check_near("clearance of a leg on the ground", legs[4].baseline_clearance_cm, 0.0, kTight);

  const FixedVector<bool, 8> all_stood = {true, true, true, true, true, true};
  rammp::level::support_mask(legs, all_stood, tuning);
  check("stood before: 1.5 cm still stands", legs[1].support);
  check_not("stood before: 2.5 cm has left", legs[2].support);

  const FixedVector<bool, 8> none_stood = {false, false, false, false, false, false};
  rammp::level::support_mask(legs, none_stood, tuning);
  check("did not stand: 0.8 cm joins", legs[0].support);
  check_not("did not stand: 1.5 cm stays out", legs[1].support);

  // A memory of the wrong length is no memory.
  const FixedVector<bool, 8> short_one = {true, true};
  rammp::level::support_mask(legs, short_one, tuning);
  check_not("wrong-length memory: 1.5 cm is judged by the In band", legs[1].support);
}

// Catches: a lifted leg or an unmoved leg counted (a stance resting a leg on
// a stop read as "at reach"), the margin measured to the wrong end of the
// travel, and the tuning's margin taken off (this is the true travel).
TEST_CASE("Level.Allocate.TravelMargin") {
  const Tuning tuning;
  std::vector<LegReach> legs = six_wheels();
  // The centre -Y leg's stance rests it on its upper stop; the rear +Y
  // wheel is held up, out of the support set, right at its stop.
  legs[2].max_z = -20.0;
  legs[5].base_z = -14.0;
  legs[5].max_z = -13.0;
  // The front +Y leg has 4 cm of extension, 10 of retraction.
  legs[1].min_z = -24.0;
  stand(legs, tuning);

  const std::vector<Real> none = {0.0, 0.0, 0.005, 0.0, 0.0, 0.0};
  check_near("no leg moved: no margin to report", rammp::level::travel_margin(legs, none),
             rammp::level::kNoTravelMarginCm, kTight);

  // Front -Y retracted 3 (7 left to the top), front +Y extended 3 (1 left
  // to the bottom, 13 to the top), the lifted leg moved to its stop.
  const std::vector<Real> moved = {3.0, -3.0, 0.0, 0.0, 0.0, 1.0};
  check_near("the least travel left in the direction moved",
             rammp::level::travel_margin(legs, moved), 1.0, kTight);

  const std::vector<Real> retract = {3.0, 0.0, 0.0, 0.0, 0.0, 1.0};
  check_near("a retracted leg is measured to the top of its travel",
             rammp::level::travel_margin(legs, retract), 7.0, kTight);

  const std::vector<Real> past = {0.0, -5.0, 0.0, 0.0, 0.0, 0.0};
  check_near("never negative", rammp::level::travel_margin(legs, past), 0.0, kTight);
}

// Catches: fit_plane returning slopes instead of degrees, the roll flags
// ignored in the fit, the height not taken out before the slopes, and
// measured_correction fitting the heights themselves instead of their
// difference from the baseline.
TEST_CASE("Level.FitPlane.InvertsAllocate") {
  const Tuning tuning;
  for (int robot = 0; robot < 2; ++robot) {
    std::vector<LegReach> legs = robot == 0 ? six_wheels() : two_drives_two_pairs();
    const Vec2 wanted = robot == 0 ? Vec2(3.0, -2.0) : Vec2(-2.0, 3.0);
    const char *name = robot == 0 ? "six wheels" : "two drives, two pairs";
    // A stance that is not flat, so heights and height changes differ.
    legs[0].base_z = -20.6;
    legs[1].base_z = -19.8;
    stand(legs, tuning);

    const Allocation a = allocate_for(legs, wanted, tuning);
    if (!check_equal(text("%s: an offset per leg", name), count(a.dz), count(legs))) {
      continue;
    }
    std::vector<Vec2> xy;
    std::vector<Real> values;
    FixedVector<bool, 8> roll;
    for (int index = 0; index < count(legs); ++index) {
      xy.push_back(legs[index].xy);
      // The offsets and a common 4 cm on top.
      values.push_back(a.dz[index] + 4.0);
      roll.push_back(legs[index].roll);
      // The joints have followed the offsets, and sit 0.7 cm high all round.
      legs[index].measured_z = legs[index].base_z + a.dz[index] + 0.7;
    }
    Vec2 deg(99.0, 99.0);
    Real height_cm = 99.0;
    const bool fitted =
        rammp::level::fit_plane(xy, values, std::span<const bool>(), roll, deg, height_cm);
    check(text("%s: fitted", name), fitted);
    check_near(text("%s: pitch back", name), deg.x(), wanted.x(), kTight);
    check_near(text("%s: roll back", name), deg.y(), wanted.y(), kTight);
    check_near(text("%s: the height at the origin", name), height_cm,
               4.0 - support_mean(legs, wanted), kTight);

    const Vec2 measured = rammp::level::measured_correction(legs);
    check_near(text("%s: measured pitch correction", name), measured.x(), wanted.x(), kTight);
    check_near(text("%s: measured roll correction", name), measured.y(), wanted.y(), kTight);

    // rigid_offsets is the same plane with nothing limiting it.
    rammp::level::LegValues rigid;
    rammp::level::rigid_offsets(legs, wanted, rigid);
    if (check_equal(text("%s: a rigid offset per leg", name), count(rigid), count(legs))) {
      for (int index = 0; index < count(legs); ++index) {
        check_near(text("%s: rigid offset %d", name, index), rigid[index], a.dz[index], kTight);
      }
    }
  }
}

// Catches: a warp or one odd leg bending the fitted plane (it must be left
// as residual), the Use mask ignored, and no rank tolerance (points in line
// dividing by a zero spread: wild slopes or NaN instead of the minimum-norm
// plane).
TEST_CASE("Level.FitPlane.LeavesHeightAndShapeOut") {
  const std::vector<LegReach> legs = six_wheels();
  const Vec2 plane(2.0, -1.5);
  const std::span<const bool> all;

  std::vector<Vec2> xy;
  std::vector<Real> warped;
  for (const LegReach &leg : legs) {
    xy.push_back(leg.xy);
    // The plane, 4 cm of common height, and a twist: the corners on one
    // diagonal 0.8 cm up, on the other 0.8 down, the middle pair not.
    const Real twist = leg.xy.x() == 0.0 ? 0.0 : (leg.xy.x() * leg.xy.y() > 0.0 ? 0.8 : -0.8);
    warped.push_back(rammp::level::plane_rise(leg.xy, true, plane) + 4.0 + twist);
  }
  {
    Vec2 deg(99.0, 99.0);
    Real height_cm = 99.0;
    check("warped: fitted", rammp::level::fit_plane(xy, warped, all, all, deg, height_cm));
    check_near("warped: the twist is not pitch", deg.x(), 2.0, kTight);
    check_near("warped: the twist is not roll", deg.y(), -1.5, kTight);
    check_near("warped: the common height is the height", height_cm, 4.0, kTight);
  }
  {
    // One wheel 3 cm off the plane, masked out: the other five give the
    // plane exactly.
    std::vector<Real> one_off = warped;
    for (int index = 0; index < count(one_off); ++index) {
      one_off[index] = rammp::level::plane_rise(xy[index], true, plane) + 4.0;
    }
    one_off[1] += 3.0;
    const FixedVector<bool, 8> use = {true, false, true, true, true, true};
    Vec2 deg(99.0, 99.0);
    Real height_cm = 99.0;
    check("masked: fitted", rammp::level::fit_plane(xy, one_off, use, all, deg, height_cm));
    check_near("masked: pitch", deg.x(), 2.0, kTight);
    check_near("masked: roll", deg.y(), -1.5, kTight);
    check_near("masked: height", height_cm, 4.0, kTight);
  }
  {
    // Only the two -Y corners: they span fore/aft and nothing across.
    const FixedVector<bool, 8> use = {true, false, false, false, true, false};
    Vec2 deg(99.0, 99.0);
    Real height_cm = 99.0;
    check("two points: fitted", rammp::level::fit_plane(xy, warped, use, all, deg, height_cm));
    const Real slope = (warped[0] - warped[4]) / 90.0;
    check_near("two points: the pitch between them", deg.x(), rad_to_deg(atan(slope)), kTight);
    check_near("two points: no roll", deg.y(), 0.0, kTight);
    check_near("two points: the height midway", height_cm, 0.5 * (warped[0] + warped[4]), kTight);
  }
  {
    // Three points in a line that is square to neither axis: the slope
    // along the line, none across it.
    const std::vector<Vec2> line = {Vec2(-30.0, -10.0), Vec2(0.0, 0.0), Vec2(30.0, 10.0)};
    const std::vector<Real> heights = {-2.0, 1.0, 4.0};
    Vec2 deg(99.0, 99.0);
    Real height_cm = 99.0;
    check("in line: fitted", rammp::level::fit_plane(line, heights, all, all, deg, height_cm));
    // 3 cm per sqrt(1000) cm along (3, 1) / sqrt(10): a gradient of
    // (0.09, 0.03).
    check_near("in line: pitch", deg.x(), rad_to_deg(atan(0.09)), kTight);
    check_near("in line: roll", deg.y(), rad_to_deg(atan(0.03)), kTight);
    check_near("in line: height", height_cm, 1.0, kTight);
  }
  {
    // No point roll reaches: the across direction is not spanned.
    const FixedVector<bool, 8> no_roll = {false, false, false, false, false, false};
    std::vector<Real> pitched;
    for (const Vec2 &p : xy) {
      pitched.push_back(rammp::level::plane_rise(p, false, plane) + 0.02 * p.y());
    }
    Vec2 deg(99.0, 99.0);
    Real height_cm = 99.0;
    check("no roll: fitted", rammp::level::fit_plane(xy, pitched, all, no_roll, deg, height_cm));
    check_near("no roll: pitch", deg.x(), 2.0, kTight);
    check_near("no roll: roll is zero, not a guess", deg.y(), 0.0, kTight);
  }
  {
    const FixedVector<bool, 8> one = {false, false, false, true, false, false};
    Vec2 deg(99.0, 99.0);
    Real height_cm = 99.0;
    check("one point: fitted", rammp::level::fit_plane(xy, warped, one, all, deg, height_cm));
    check_near("one point: level", length(deg), 0.0, kTight);
    check_near("one point: at its value", height_cm, warped[3], kTight);

    const FixedVector<bool, 8> nothing = {false, false, false, false, false, false};
    check_not("no point: not fitted",
              rammp::level::fit_plane(xy, warped, nothing, all, deg, height_cm));
    check_near("no point: zero plane", length(deg), 0.0, kTight);
    check_near("no point: zero height", height_cm, 0.0, kTight);
  }
}

// Catches: the achieved correction fitted through legs that do not carry the
// robot (a raised leg resting on its retract stop, or lagging in the air,
// bends a fit through every leg: the terrain estimate then reads short of the
// ground, the base settles short of level and a release stalls on it), no
// fallback where the carrying legs do not span a direction, and a fit that
// takes a nearly-in-line stance's noise for a slope.
TEST_CASE("Level.FitPlane.MeasuredCorrectionIsTheCarryingLegs") {
  const Tuning tuning;

  // The front pair carried 6 cm clear, 0.3 cm short of its retract stop:
  // the robot stands on the other four.
  const auto fronts_raised = []() {
    std::vector<LegReach> legs = six_wheels();
    for (int index = 0; index < 2; ++index) {
      legs[index].base_z = -14.0;
      legs[index].measured_z = -14.0;
      legs[index].max_z = -13.7;
    }
    return legs;
  };
  {
    // A nose-up slope taken out: the fronts are asked to retract, and stop.
    std::vector<LegReach> legs = fronts_raised();
    stand(legs, tuning);
    check("raised: the fronts do not stand",
          !legs[0].support && !legs[1].support && legs[2].support && legs[5].support);
    check("raised: ... and carry nothing, the others all of their share",
          legs[0].carry_share == 0.0 && legs[1].carry_share == 0.0 && legs[2].carry_share == 1.0 &&
              legs[5].carry_share == 1.0);
    const Vec2 wanted(2.0, -1.0);
    const Allocation a = allocate_for(legs, wanted, tuning);
    if (check_equal("raised: an offset per leg", count(a.dz), count(legs))) {
      check_near("raised: all of the plane fits", a.fraction, 1.0, kTight);
      check_near("raised: a front leg stops at its travel", a.dz[1], 0.3, kTight);
      for (int index = 0; index < count(legs); ++index) {
        legs[index].measured_z = legs[index].base_z + a.dz[index];
      }
      Vec2 measured = rammp::level::measured_correction(legs);
      check_near("raised, on their stop: the pitch the standing legs made", measured.x(),
                 wanted.x(), kTight);
      check_near("raised, on their stop: the roll the standing legs made", measured.y(), wanted.y(),
                 kTight);

      // ... and wherever the raised legs are on their way to.
      legs[0].measured_z = legs[0].base_z - 2.5;
      legs[1].measured_z = legs[1].base_z + 0.1;
      measured = rammp::level::measured_correction(legs);
      check_near("raised, lagging: pitch", measured.x(), wanted.x(), kTight);
      check_near("raised, lagging: roll", measured.y(), wanted.y(), kTight);
    }
  }
  {
    // A leg being lifted fades out of the plane; it does not drop out of
    // it in one step. The front pair lags a stance ramp by 1 cm, on a
    // robot whose offsets are all zero: what that reads as (0.64 deg on
    // the ground) shrinks with the height the ramp has reached, no
    // quarter centimetre of it taking more than half, and is nothing by
    // the inner band (1 cm) -- well before the pair leaves the support
    // set, at 2 cm.
    Real last = 0.0;
    for (int step = 0; step <= 9; ++step) {
      const Real lift_cm = 0.25 * step;
      std::vector<LegReach> legs = six_wheels();
      const FixedVector<bool, 8> stood = {true, true, true, true, true, true};
      for (int index = 0; index < 2; ++index) {
        legs[index].base_z += lift_cm;
        legs[index].measured_z = legs[index].base_z - 1.0;
      }
      rammp::level::support_mask(legs, stood, tuning);
      check_near(text("lifted %.2f cm: a front leg's share", lift_cm), legs[0].carry_share,
                 max(0.0, 1.0 - lift_cm), kTight);
      check_equal(text("lifted %.2f cm: it stands up to the outer band", lift_cm), legs[0].support,
                  lift_cm <= 2.0);
      const Real pitch = rammp::level::measured_correction(legs).x();
      if (step == 0) {
        check("on the ground: a lagging front pair is in the plane", pitch < -0.6);
      } else {
        check(text("lifted %.2f cm: it counts for no more than at %.2f (%.3f "
                   "deg, %.3f before)",
                   lift_cm, lift_cm - 0.25, pitch, last),
              abs(pitch) <= abs(last));
        check(text("lifted %.2f cm: ... and for less by no more than half of it", lift_cm),
              abs(pitch - last) <= 0.32);
      }
      if (lift_cm >= 1.0) {
        check_near(text("lifted %.2f cm: nothing of it is left", lift_cm), pitch, 0.0, kTight);
      }
      last = pitch;
    }
  }
  {
    // A leg being set down: its baseline is on the ground before its
    // joint is. Until the joint has come down it stands on nothing, and
    // its lateness is not a correction. The front pair's baseline is
    // down, its joints 0.6 cm behind; every joint also sags 0.3 cm under
    // the load, which is nobody's lateness.
    std::vector<LegReach> legs = six_wheels();
    const rammp::level::LegValues dz = {0.5, 0.5, 0.0, 0.0, -0.5, -0.5};
    for (int index = 0; index < count(legs); ++index) {
      legs[index].measured_z = legs[index].base_z + dz[index] + 0.3 + (index < 2 ? 0.6 : 0.0);
    }
    stand(legs, tuning);
    const Real before = rammp::level::measured_correction(legs).x();
    rammp::level::discount_late_legs(legs, dz, tuning);
    check_near("set down: a late leg's share", legs[0].carry_share, 0.4, kTight);
    check_near("set down: a sag all round is not lateness", legs[4].carry_share, 1.0, kTight);
    const Real after = rammp::level::measured_correction(legs).x();
    const Real true_deg = rad_to_deg(atan(1.0 / 90.0));
    check(text("set down: the late pair counts for less (%.3f deg off the "
               "plane, %.3f before)",
               after - true_deg, before - true_deg),
          abs(after - true_deg) < 0.6 * abs(before - true_deg) && abs(before - true_deg) > 0.3);
    // ... and a leg late in LIFTING (its wheel below where it is told) is
    // on the ground for as long as it is late: left alone.
    legs[0].carry_share = 1.0;
    legs[0].measured_z = legs[0].base_z + dz[0] - 0.6;
    rammp::level::discount_late_legs(legs, dz, tuning);
    check_near("lifting late: left alone", legs[0].carry_share, 1.0, kTight);
  }
  {
    // Only the centre pair stands (a line across the robot): the roll is
    // theirs; fore and aft they say nothing, and the plane through every
    // leg stands in.
    std::vector<LegReach> legs = six_wheels();
    for (int index = 0; index < count(legs); ++index) {
      const bool centre = index == 2 || index == 3;
      legs[index].support = centre;
      legs[index].carry_share = centre ? 1.0 : 0.0;
      legs[index].measured_z =
          legs[index].base_z +
          rammp::level::plane_rise(legs[index].xy, true, centre ? Vec2(0.0, 3.0) : Vec2(2.0, 1.0));
    }
    const Vec2 measured = rammp::level::measured_correction(legs);
    check_near("a pair across: the roll is the pair's", measured.y(), 3.0, kTight);
    check_near("a pair across: the pitch is every leg's", measured.x(), 2.0, kTight);
  }
  {
    // No leg is said to stand: the plane through every leg, as before.
    std::vector<LegReach> legs = six_wheels();
    const Vec2 plane(-3.0, 1.5);
    for (LegReach &leg : legs) {
      leg.support = false;
      leg.carry_share = 0.0;
      leg.measured_z = leg.base_z + rammp::level::plane_rise(leg.xy, true, plane) + 0.4;
    }
    const Vec2 measured = rammp::level::measured_correction(legs);
    check_near("none stands: pitch", measured.x(), plane.x(), kTight);
    check_near("none stands: roll", measured.y(), plane.y(), kTight);
  }
  {
    // Three standing legs all but in line fore and aft (1 cm across in
    // 90), the middle one 0.2 cm off the line; a raised pair either side
    // following a roll of 2 deg. Across the line the three carry no
    // information worth the name (0.2 cm in 1 is 11 deg): every leg's
    // plane stands in there too.
    std::vector<LegReach> legs = {make_leg(45.0, 0.5), make_leg(0.0, -0.5), make_leg(-45.0, 0.5),
                                  make_leg(0.0, -27.0), make_leg(0.0, 27.0)};
    const Vec2 plane(1.0, 2.0);
    for (int index = 0; index < count(legs); ++index) {
      legs[index].support = index < 3;
      legs[index].carry_share = index < 3 ? 1.0 : 0.0;
      legs[index].measured_z =
          legs[index].base_z + rammp::level::plane_rise(legs[index].xy, true, plane);
    }
    legs[1].measured_z += 0.2;
    const Vec2 measured = rammp::level::measured_correction(legs);
    check_near("all but in line: the pitch along the line", measured.x(), plane.x(), 0.05);
    check_near("all but in line: the roll is not the line's noise", measured.y(), plane.y(), 0.3);
  }
}

// Catches: a stance moved up or down as a whole read as a turn of it; the
// turn's sign or size; a leg that does not carry the robot counted in it.
TEST_CASE("Level.Allocate.BaselinePlaneMoveIsTheStancesOwnTurn") {
  const Tuning tuning;
  const auto base_of = [](const std::vector<LegReach> &legs) {
    rammp::level::LegValues out;
    for (const LegReach &leg : legs) {
      out.push_back(leg.base_z);
    }
    return out;
  };
  {
    std::vector<LegReach> legs = six_wheels();
    stand(legs, tuning);
    const rammp::level::LegValues before = base_of(legs);
    check("nothing moved: no turn", nearly_zero(baseline_plane_move(legs, before), kTight));
    for (LegReach &leg : legs) {
      leg.base_z += 1.3;
    }
    stand(legs, tuning);
    check("every leg moved alike (the ride height): no turn",
          nearly_zero(baseline_plane_move(legs, before), kTight));
    const rammp::level::LegValues too_few = {-20.0, -20.0};
    check("baselines that are not the legs': no turn",
          (baseline_plane_move(legs, too_few) == Vec2{}));
  }
  {
    // Each baseline moved by a plane of (0.5, -0.3) deg, and 0.4 cm besides.
    std::vector<LegReach> legs = six_wheels();
    stand(legs, tuning);
    const rammp::level::LegValues before = base_of(legs);
    const Vec2 plane(0.5, -0.3);
    for (LegReach &leg : legs) {
      leg.base_z += rammp::level::plane_rise(leg.xy, true, plane) + 0.4;
    }
    stand(legs, tuning);
    const Vec2 turn = baseline_plane_move(legs, before);
    check_near("a plane: its pitch", turn.x(), 0.5, 1.0e-6);
    check_near("a plane: its roll", turn.y(), -0.3, 1.0e-6);
  }
  {
    // The front +Y wheel is carried 8 cm up, and is moved alone.
    std::vector<LegReach> legs = six_wheels();
    legs[1].base_z = -12.0;
    stand(legs, tuning);
    const rammp::level::LegValues before = base_of(legs);
    legs[1].base_z += 2.0;
    stand(legs, tuning);
    check("a leg carried off the ground, moved alone: the stance is not turned",
          nearly_zero(baseline_plane_move(legs, before), kTight));
    // The rear pair, which the robot stands on, drawn up 0.6 cm: it sits back.
    legs[4].base_z += 0.6;
    legs[5].base_z += 0.6;
    stand(legs, tuning);
    const Vec2 turn = baseline_plane_move(legs, before);
    check("legs it stands on, moved at one end: a turn that way", turn.x() < -0.2);
  }
  {
    // The rear pair drawn up 1.5 cm: past where a leg counts as carrying
    // (1 cm), inside the band it stays in the support set by (2 cm). The
    // robot may well have sat back onto it. As far as the legs carry the
    // stance has not turned; as far as it CAN have, it has, by the plane
    // through all six: 1.5 cm at one end of 90.
    std::vector<LegReach> legs = six_wheels();
    stand(legs, tuning);
    const rammp::level::LegValues before = base_of(legs);
    const FixedVector<bool, 8> stood = {true, true, true, true, true, true};
    legs[4].base_z += 1.5;
    legs[5].base_z += 1.5;
    rammp::level::support_mask(legs, stood, tuning);
    check("(the rear pair is still of the support set, and carries nothing)",
          legs[4].support && legs[5].support && legs[4].carry_share == 0.0);
    check("as far as the legs carry: no turn",
          nearly_zero(baseline_plane_move(legs, before), kTight));
    const Real can = rammp::level::baseline_turn_deg(legs, before);
    check(text("as far as the stance can have turned: the plane through the "
               "support set (%.2f deg)",
               can),
          can > 0.6 && can < 1.0);
    // Drawn up clear of the support band: no longer a leg it can be sitting on.
    legs[4].base_z += 1.5;
    legs[5].base_z += 1.5;
    const rammp::level::LegValues mid = base_of(legs);
    rammp::level::support_mask(legs, stood, tuning);
    legs[4].base_z += 1.0;
    legs[5].base_z += 1.0;
    check_near("legs already clear of the support band, drawn further: no turn "
               "either way",
               rammp::level::baseline_turn_deg(legs, mid), 0.0, kTight);
    // Never less than the plane the carrying legs give.
    std::vector<LegReach> plane = six_wheels();
    stand(plane, tuning);
    const rammp::level::LegValues plane_before = base_of(plane);
    for (LegReach &leg : plane) {
      leg.base_z += rammp::level::plane_rise(leg.xy, true, Vec2(0.5, -0.3));
    }
    stand(plane, tuning);
    check_near("a plane: its size", rammp::level::baseline_turn_deg(plane, plane_before),
               length(Vec2(0.5, -0.3)), 1.0e-6);
    check_near("baselines that are not the legs': none",
               rammp::level::baseline_turn_deg(plane, std::span<const Real>()), 0.0, 0.0);
  }
}

// Catches: the standing legs' span taken along one axis only, a lifted leg
// counted in it, legs in a line read as no span at all (the ground then free
// to turn at any rate).
TEST_CASE("Level.Allocate.StandingSpanIsTheShorterSide") {
  const Tuning tuning;
  std::vector<LegReach> legs = six_wheels();
  stand(legs, tuning);
  check_near("six standing: 90 long, 54 wide: the width", rammp::level::standing_span_cm(legs),
             54.0, kTight);
  legs[0].support = false;
  legs[1].support = false;
  check_near("the front pair lifted: 45 long, 54 wide: the length",
             rammp::level::standing_span_cm(legs), 45.0, kTight);
  for (int index = 0; index < 6; ++index) {
    legs[index].support = index == 2 || index == 3;
  }
  check_near("only the centre pair: a line across, 54 wide", rammp::level::standing_span_cm(legs),
             54.0, kTight);
  for (int index = 0; index < 6; ++index) {
    legs[index].support = index == 2;
  }
  check_near("one leg: no span, the least there is", rammp::level::standing_span_cm(legs),
             rammp::level::kGroundSpanMinCm, kTight);
  for (LegReach &leg : legs) {
    leg.support = false;
  }
  check_near("none standing: every leg counts", rammp::level::standing_span_cm(legs), 54.0, kTight);
  std::vector<LegReach> pairs = two_drives_two_pairs();
  stand(pairs, tuning);
  check_near("two drives and two pairs: 75 long, 56 wide", rammp::level::standing_span_cm(pairs),
             56.0, kTight);
  check_near("no legs: the least there is",
             rammp::level::standing_span_cm(std::span<const LegReach>()),
             rammp::level::kGroundSpanMinCm, kTight);
}

// Catches: the reach left and the margin read off the standing legs' travel
// alone (a raised wheel's clearance, the underside's, or an axis' limit used
// up with "reach left" still reading most of it and the speed cap seeing
// nothing), and the limit's kind not named, or named wrongly.
TEST_CASE("Level.Allocate.ReachIsOfWhateverIsNearest") {
  using rammp::level::ReachLimit;
  const std::span<const ClearancePoint> no_points;
  {
    // A raised wheel's clearance (as LiftedClearanceBinds): the front +Y
    // wheel 3 cm up with 0.5 cm of retraction left may be asked 1 cm.
    const Tuning tuning;
    std::vector<LegReach> legs = six_wheels();
    legs[1].base_z = -17.0;
    legs[1].max_z = -16.5;
    stand(legs, tuning);
    const Vec2 wanted(3.0, 0.0);
    const Allocation a = allocate_for(legs, wanted, tuning);
    check("raised wheel: cut back, and by its clearance",
          a.fraction < 0.5 && a.limit == ReachLimit::LIFTED_CLEARANCE);
    check("raised wheel: no reach left",
          a.reach_left < 0.02 && a.nearest_limit == ReachLimit::LIFTED_CLEARANCE);
    check("raised wheel: no room left (the standing legs have most of their "
          "travel)",
          a.min_margin_cm < 0.02 && rammp::level::travel_margin(legs, a.dz) > 5.0);
    const rammp::level::LegRoom reach =
        rammp::level::allocate_reach(legs, no_points, wanted, tuning, 0.0);
    check_near("raised wheel: AllocateReach finds the same share", reach.share, a.fraction, kTight);
    check("raised wheel: ... and names the same limit",
          reach.limit == ReachLimit::LIFTED_CLEARANCE);
    // Half of that plane: half its clearance left, 0.5 cm of room, nothing cut.
    const Allocation half = allocate_for(legs, a.applied_deg * 0.5, tuning);
    check_near("raised wheel, half the plane: all of it fits", half.fraction, 1.0, kTight);
    check("raised wheel, half the plane: no limit", half.limit == ReachLimit::NONE);
    check_near("raised wheel, half the plane: half the reach left", half.reach_left, 0.5, 0.01);
    check_near("raised wheel, half the plane: half a centimetre of room", half.min_margin_cm, 0.5,
               0.01);
    check("raised wheel, half the plane: still the nearest",
          half.nearest_limit == ReachLimit::LIFTED_CLEARANCE);
  }
  {
    // The underside (as BellyPointBinds): the ground under the point may
    // come up 1 cm.
    const Tuning tuning;
    std::vector<LegReach> legs = six_wheels();
    stand(legs, tuning);
    std::vector<ClearancePoint> points;
    ClearancePoint belly;
    belly.xy = Vec2(40.0, 0.0);
    belly.underside_z = -26.0;
    belly.min_cm = 2.0;
    points.push_back(belly);
    const Vec2 wanted(3.0, 0.0);
    const Allocation a = rammp::level::allocate(legs, points, wanted, tuning, 0.0, 0.0);
    check("underside: cut back, and by it", a.fraction < 0.55 && a.limit == ReachLimit::UNDERSIDE);
    check("underside: no reach left",
          a.reach_left < 0.02 && a.nearest_limit == ReachLimit::UNDERSIDE);
    check("underside: no room left", a.min_margin_cm < 0.02);
    check("underside: AllocateReach names it",
          rammp::level::allocate_reach(legs, points, wanted, tuning, 0.0).limit ==
              ReachLimit::UNDERSIDE);
    const Allocation away = rammp::level::allocate(legs, points, Vec2(-3.0, 0.0), tuning, 0.0, 0.0);
    check("underside: the ground falling away from it uses nothing of it",
          away.nearest_limit != ReachLimit::UNDERSIDE);
  }
  {
    // An axis' own limit: 4 deg of pitch allowed, 3 applied. The legs
    // have 10 cm, 7.5 planned, and use 2.36: 0.69 of that left.
    Tuning tuning;
    tuning.max_correction_deg = Vec2(4.0, 15.0);
    std::vector<LegReach> legs = six_wheels();
    stand(legs, tuning);
    const Allocation a = allocate_for(legs, Vec2(3.0, 0.0), tuning);
    check_near("axis limit: all of the plane fits", a.fraction, 1.0, kTight);
    check_near("axis limit: a quarter of it left", a.reach_left, 0.25, 1.0e-9);
    check("axis limit: named as the nearest", a.nearest_limit == ReachLimit::AXIS_LIMIT);
    // The degree left, at the corners' 45 cm.
    check_near("axis limit: the room is the degree left, as a height at the "
               "furthest standing leg",
               a.min_margin_cm, 45.0 * tan_deg(1.0), 1.0e-9);
    const Allocation over = allocate_for(legs, Vec2(6.0, 0.0), tuning);
    check_near("axis limit, asked past it: held on it", over.applied_deg.x(), 4.0, kTight);
    check_near("axis limit, asked past it: none left", over.reach_left, 0.0, kTight);
    check_near("axis limit, asked past it: no room", over.min_margin_cm, 0.0, kTight);
    // With the limit far away it is the legs' travel that is nearest.
    tuning.max_correction_deg = Vec2(15.0, 15.0);
    const Allocation far = allocate_for(legs, Vec2(3.0, 0.0), tuning);
    check("axis limit far off: a leg's travel is the nearest",
          far.nearest_limit == ReachLimit::LEG_TRAVEL);
    check_near("axis limit far off: the share of the planned travel left", far.reach_left,
               1.0 - 45.0 * tan_deg(3.0) / 7.5, 1.0e-9);
  }
}

// Catches: the plane a hand-back takes out fitted over legs the next stance
// carries off the ground (wherever the taker left one would bend it), the
// residual the stance ramp is left with still holding a tilt, offsets that are
// not the ones the law's own allocation gives on the baselines left (a step on
// the first frame after), a pose that is not kept, and a baseline put past a
// leg's travel.
TEST_CASE("Level.FitPlane.AdoptionAgainstAStance") {
  using rammp::level::Adoption;
  const Tuning tuning;

  // The stance the legs are going to: the front pair carried 6 cm off the
  // ground, the other four standing.
  const Real stance_z[6] = {-14.0, -14.0, -20.0, -20.0, -20.0, -20.0};
  const std::vector<Real> stance(stance_z, stance_z + 6);
  // The pose the taker left: level on a slope by the plane (4, -2.5), the
  // base 3 cm lower than the stance has it (every leg 3 cm further up), and
  // the front pair set down on the ground with the rest, the -Y one half a
  // centimetre deeper than the plane has it.
  const Vec2 plane(4.0, -2.5);
  std::vector<LegReach> pose = six_wheels();
  for (int index = 0; index < 6; ++index) {
    pose[index].base_z = -20.0 + 3.0 + rammp::level::plane_rise(pose[index].xy, true, plane) +
                         (index == 0 ? -0.5 : 0.0);
    pose[index].measured_z = pose[index].base_z;
  }
  Adoption a;
  if (!check("a plan", rammp::level::plan_adoption(pose, stance, std::span<const ClearancePoint>(),
                                                   tuning, a)) ||
      !check_equal("... for every leg", count(a.dz), 6) ||
      !check_equal("... and its baseline", count(a.base_z), 6)) {
    return;
  }
  note(text("adopted plane (%.4f, %.4f) of (4, -2.5); offsets %.2f %.2f %.2f "
            "%.2f %.2f %.2f cm",
            a.plane_deg.x(), a.plane_deg.y(), a.dz[0], a.dz[1], a.dz[2], a.dz[3], a.dz[4],
            a.dz[5]));
  // The plane is the standing four's: the front pair's 9 cm (and the odd
  // half centimetre) is no part of it.
  check_near("the plane's pitch is the pose's over the legs that will stand", a.plane_deg.x(),
             plane.x(), 1.0e-6);
  check_near("the plane's roll", a.plane_deg.y(), plane.y(), 1.0e-6);
  std::vector<LegReach> after = pose;
  for (int index = 0; index < 6; ++index) {
    check_near(text("leg %d: baseline plus offset is the pose (nothing is told "
                    "to move)",
                    index),
               a.base_z[index] + a.dz[index], pose[index].base_z, kTight);
    after[index].base_z = a.base_z[index];
  }
  // What the stance ramp is left with on the legs that will stand: one
  // height, no tilt.
  for (int index = 3; index < 6; ++index) {
    check_near(text("leg %d: left as far from its stance as leg 2 (a height, no plane)", index),
               a.base_z[index] - stance_z[index], a.base_z[2] - stance_z[2], 1.0e-6);
  }
  // The offsets are the law's own for that plane on those baselines.
  stand(after, tuning);
  const Allocation own = allocate_for(after, a.plane_deg, tuning);
  check_near("(the whole plane fits)", own.fraction, 1.0, kTight);
  for (int index = 0; index < 6; ++index) {
    check_near(text("leg %d: the offset left is the allocation's own (no step "
                    "on the next frame)",
                    index),
               a.dz[index], own.dz[index], 1.0e-6);
  }

  // A leg the stance carries on its retract stop, left there by the taker,
  // on a slope whose plane would have it further up still: its baseline
  // stays inside its travel, and it keeps the offset it can.
  {
    std::vector<LegReach> stopped = six_wheels();
    const Vec2 down(-5.0, 0.0);
    const Real stop_stance_z[6] = {-10.3, -10.3, -20.0, -20.0, -20.0, -20.0};
    for (int index = 0; index < 6; ++index) {
      stopped[index].base_z =
          index < 2 ? -10.3 : -20.0 + rammp::level::plane_rise(stopped[index].xy, true, down);
      stopped[index].measured_z = stopped[index].base_z;
    }
    Adoption b;
    if (check("a plan with the front pair on its stop",
              rammp::level::plan_adoption(stopped,
                                          std::vector<Real>(stop_stance_z, stop_stance_z + 6),
                                          std::span<const ClearancePoint>(), tuning, b))) {
      check_near("stopped pair: the plane is still the standing four's", b.plane_deg.x(), down.x(),
                 1.0e-6);
      for (int index = 0; index < 6; ++index) {
        check(text("stopped pair, leg %d: its baseline is inside its travel", index),
              b.base_z[index] <= stopped[index].max_z + kTight &&
                  b.base_z[index] >= stopped[index].min_z - kTight);
        check_near(text("stopped pair, leg %d: baseline plus offset is the pose", index),
                   b.base_z[index] + b.dz[index], stopped[index].base_z, kTight);
      }
      // (Nose down the plane extends the front pair: a baseline that
      // much above the pose would be 3.6 cm past the stop.)
      check("stopped pair: it keeps less than the plane's offset",
            b.dz[0] > -0.4 && b.dz[0] <= 0.0);
    }
  }

  // The same pair on its stop, the slope the other way and the base a centimetre lower: now the
  // plane has the pair further UP than its stop. It cannot go there, and need not: its baseline is
  // put as far below the stop as the plane's offset is long, where it is still carried well clear
  // of the ground. (Worked out with the pair's baseline left near the stop it would seem to have no
  // clearance to give, and the whole plane would be cut for it.)
  {
    std::vector<LegReach> stopped = six_wheels();
    const Vec2 up(5.0, 0.0);
    const Real stop_stance_z[6] = {-10.3, -10.3, -20.0, -20.0, -20.0, -20.0};
    // The standing four: the plane about their own middle, a centimetre up.
    const Real mean = 0.5 * rammp::level::plane_rise(stopped[4].xy, true, up);
    for (int index = 0; index < 6; ++index) {
      stopped[index].base_z =
          index < 2 ? -10.3
                    : -20.0 + 1.0 + rammp::level::plane_rise(stopped[index].xy, true, up) - mean;
      stopped[index].measured_z = stopped[index].base_z;
    }
    Adoption c;
    if (check("a plan with the front pair on its stop, nose up",
              rammp::level::plan_adoption(stopped,
                                          std::vector<Real>(stop_stance_z, stop_stance_z + 6),
                                          std::span<const ClearancePoint>(), tuning, c))) {
      const Real whole = rammp::level::plane_rise(stopped[0].xy, true, up) - mean;
      note(text("raised pair on its stop, nose up: plane %.4f of 5; the pair "
                "left %.3f cm of the plane's %.3f",
                c.plane_deg.x(), c.dz[0], whole));
      check_near("stopped pair, nose up: the whole plane is taken out", c.plane_deg.x(), up.x(),
                 1.0e-6);
      check_near("stopped pair, nose up: the pair is left the plane's whole offset", c.dz[0], whole,
                 1.0e-6);
      check_near("stopped pair, nose up: baseline plus offset is the pose", c.base_z[0] + c.dz[0],
                 stopped[0].base_z, kTight);
      check("stopped pair, nose up: the standing legs are left the stance, a "
            "centimetre up",
            nearly_equal(c.base_z[2], -19.0, 1.0e-6) && nearly_equal(c.base_z[5], -19.0, 1.0e-6));
    }
  }

  // Nothing to go by: no legs, a stance of another length.
  Adoption none;
  check_not("no legs: no plan",
            rammp::level::plan_adoption(std::span<const LegReach>(), std::span<const Real>(),
                                        std::span<const ClearancePoint>(), tuning, none));
  check_not("a stance of another length: no plan",
            rammp::level::plan_adoption(pose, std::vector<Real>(stance_z, stance_z + 5),
                                        std::span<const ClearancePoint>(), tuning, none));
}

// Catches: how much of a plane fits judged without the leave to sink (the legs' share said too
// small where legs near the bottom of their travel only need the chassis lower), or allocate and
// allocate_reach judging it differently.
TEST_CASE("Level.Allocate.ReachCountsTheLeaveToSink") {
  std::vector<LegReach> low = six_wheels();
  for (LegReach &leg : low) {
    leg.min_z = -21.5;
  }
  Tuning sink;
  sink.ride_height_down_cm = 3.0;
  stand(low, sink);
  const Vec2 wanted(3.0, 0.0);
  check("with none, the rears are at the bottom of their travel",
        allocate_reach(low, {}, wanted, Tuning(), 0.0).share < 0.9);
  check_equal("with leave to sink, all of it fits",
              allocate_reach(low, {}, wanted, sink, 0.0).share, Real(1), 1.0e-9);
  check_equal("... as allocate has it", allocate(low, {}, wanted, sink, 0.0, 10.0).fraction,
              Real(1), 1.0e-9);
}

// Catches: a pair of wheels taken to stand on the wheel the ground is further from, or at its
// middle: the pair would read as carried where it stands, or as standing where one of its wheels is
// already in the ground.
TEST_CASE("Level.Allocate.APairMeetsTheGroundAtTheNearerWheel") {
  // Two wheels lifted alone, the right one 2 cm higher on the chassis; a pair behind that stands
  // and one ahead that is carried, their wheels 20 cm either side.
  std::vector<LegReach> legs = {make_leg(5.0, -28.0), make_leg(5.0, 28.0),
                                make_leg(-40.0, 0.0, false), make_leg(45.0, 0.0, false)};
  legs[1].base_z += 2.0;
  legs[3].base_z += 6.0;
  const Real half_tracks[4] = {0.0, 0.0, 20.0, 20.0};
  if (!check("the ground is found", stance_ground(legs, half_tracks, Vec2(-10.0, 0.0)))) {
    return;
  }
  const auto bottom = [&legs](int leg) { return legs[leg].base_z - legs[leg].radius_cm; };
  for (int leg = 0; leg < 3; ++leg) {
    check_equal(text("leg %d stands: the ground is at its wheel", leg), legs[leg].stance_ground_z,
                bottom(leg), 1.0e-9);
  }
  // The plane through those three, the pair's by the wheel on the right, where the ground is high:
  // under the pair ahead it is highest at the wheel on that side too.
  const Real across = 2.0 / 56.0;
  const Real middle = 0.5 * (bottom(0) + bottom(1));
  const Real along = (middle - (bottom(2) - 20.0 * across)) / 45.0;
  check_equal("the pair ahead: the ground under its nearer wheel", legs[3].stance_ground_z,
              middle + 40.0 * along + 20.0 * across, 1.0e-6);
}
