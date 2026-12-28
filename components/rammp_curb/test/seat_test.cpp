// Tests for the seat mechanism's kinematics and
// its place in the robot model's centre of mass.
//
// The linkage here is a made-up inverted 5-bar in round numbers, in the proportions of a
// wheelchair's seat lift -- arm A a long proximal and short distal, arm B two equal links, the
// platform's pivot 10 cm past the endpoint, the platform level at the zero pose. It is no robot's.
// Its poses were worked out from that geometry apart from the code under test, by intersecting
// circles: knee A lies on pivot A's proximal circle and distal_length_a + 10 cm from the platform's
// pivot, the endpoint distal_length_a along from knee A toward the pivot, and knee B on pivot B's
// proximal circle and distal_length_b from the endpoint, on the side of each arm its elbow bends
// to.

#include <span>
#include <vector>

#include "check.hpp"

#include "rammp_curb/robot_model.hpp"
#include "rammp_curb/seat.hpp"
#include "rammp_curb/types.hpp"
#include "rammp_linkage/five_bar_spec.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/text.hpp"

using namespace rammp;
using namespace rammp::test;
using namespace rammp::curb;

namespace {
SeatSpec make_seat() {
  SeatSpec seat;
  linkage::FiveBarSpec &l = seat.linkage;
  l.proximal_motor_a = "seat_a";
  l.proximal_motor_b = "seat_b";
  l.pivot_a = Vec2d(0.0, 10.0);
  l.pivot_b = Vec2d(-18.0, 10.0);
  l.proximal_length_a = 30.0f;
  l.distal_length_a = 18.0f;
  l.proximal_length_b = 26.0f;
  l.distal_length_b = 26.0f;
  l.zero_dir_a = -3.0f;   // arm A's proximal points aft and a little down at the zero pose
  l.angle_sign_a = -1.0f; // a hinge about +Y
  l.zero_dir_b = 0.75f;   // arm B's proximal points forward and up
  l.angle_sign_b = 1.0f;  // about -Y
  l.elbow_up_a = true;
  l.elbow_up_b = false;
  l.flip_endpoint_side = false;
  l.translation_sign = 1.0f;
  seat.pivot_beyond_endpoint_cm = 10.0f;
  seat.tilt_motor = "seat_tilt";
  seat.tilt_angle_sign = -1.0f;
  return seat;
}

/** Where the zero pose (both motors at 0) puts the platform's pivot. */
const Vec2d kKnownZeroPivot(-21.6827, 32.5941);

/**
 * Motor angles (A, B, tilt) and where they put the platform's pivot, the platform level over the
 * chassis in every one. The pivots but the zero pose's are picked round and the angles solved for
 * them.
 */
struct KnownPose {
  const char *name;
  Vec2d angles;
  double tilt;
  Vec2d pivot;
};
const KnownPose kKnownPoses[] = {
    {"zero", Vec2d(0.0, 0.0), 0.0, kKnownZeroPivot},
    {"high", Vec2d(1.0932, -0.0133), -0.1294, Vec2d(-6.0, 60.0)},
    {"forward", Vec2d(1.3010, -0.6772), -1.2625, Vec2d(16.0, 38.0)},
    {"middle", Vec2d(0.4608, -0.6600), -0.7739, Vec2d(-4.0, 33.0)},
    {"aft", Vec2d(0.3564, 0.3558), 0.4587, Vec2d(-34.0, 44.0)},
    {"climb", Vec2d(1.0751, -0.7037), -1.1771, Vec2d(10.0, 37.0)},
};
} // namespace

TEST_CASE("Curb.Seat.Forward") {
  const SeatSpec seat = make_seat();
  const rammp::curb::SeatPose zero = rammp::curb::seat_forward(seat, Vec2d{});
  check("the zero pose closes", zero.valid);
  for (const KnownPose &k : kKnownPoses) {
    const rammp::curb::SeatPose p = rammp::curb::seat_forward(seat, k.angles);
    check(text("%s closes", k.name), p.valid);
    check(text("%s puts the pivot at (%.1f, %.1f): got (%.3f, %.3f)", k.name, k.pivot.x(),
               k.pivot.y(), p.pivot.x(), p.pivot.y()),
          length(p.pivot - k.pivot) < 0.05);
    // The platform is level in every known pose: the tilt motor undoes the
    // link's turn from the zero pose.
    const double pitch =
        rammp::curb::seat_platform_pitch(seat, p.link_angle, zero.link_angle, k.tilt);
    check(text("%s holds the platform level: pitch %.4f rad", k.name, pitch), abs(pitch) < 2e-3);
    // And the tilt for level is the known tilt.
    const double tilt = rammp::curb::seat_tilt_for(seat, p.link_angle, zero.link_angle, 0.0);
    check(text("%s: the tilt for level is %.4f, got %.4f", k.name, k.tilt, tilt),
          abs(tilt - k.tilt) < 2e-3);
  }
  // A pitch asked for comes out as asked: 0.2 rad nose up on the high pose.
  const rammp::curb::SeatPose high = rammp::curb::seat_forward(seat, kKnownPoses[1].angles);
  const double tilt = rammp::curb::seat_tilt_for(seat, high.link_angle, zero.link_angle, 0.2);
  check_equal("pitch round trip",
              rammp::curb::seat_platform_pitch(seat, high.link_angle, zero.link_angle, tilt), 0.2,
              1e-9);
}

TEST_CASE("Curb.Seat.Solve") {
  const SeatSpec seat = make_seat();
  // Every known pose solved from the zero pose, and from the pose before it.
  Vec2d hint = Vec2d{};
  for (const KnownPose &k : kKnownPoses) {
    Vec2d angles;
    rammp::curb::SeatPose pose;
    const bool ok = rammp::curb::seat_solve(seat, k.pivot, Vec2d{}, angles, &pose);
    check(text("%s solves from zero", k.name), ok);
    check(
        text("%s solves to its angles from zero: got (%.4f, %.4f)", k.name, angles.x(), angles.y()),
        length(angles - k.angles) < 2e-3);
    const bool from_last = rammp::curb::seat_solve(seat, k.pivot, hint, angles, &pose);
    check(text("%s solves from the pose before", k.name),
          from_last && length(angles - k.angles) < 2e-3);
    check(text("%s: the solved pose lands", k.name), length(pose.pivot - k.pivot) < 1e-3);
    hint = angles;
  }
  // Out of reach: 80 cm up is more than the links span (arm A straight up
  // with the pivot past it ends 68 cm up).
  Vec2d angles;
  check_not("an unreachable pivot is refused",
            rammp::curb::seat_solve(seat, Vec2d(0.0, 80.0), Vec2d{}, angles));
  // The fore/aft reach at the zero pose's height: a span of fore/aft about
  // the zero pose, with no motor range to bound it.
  bool valid = false;
  const Vec2d reach = rammp::curb::seat_reach_x(seat, kKnownZeroPivot.y(), Vec2d{}, Vec2d(1.0, 0.0),
                                                Vec2d(1.0, 0.0), valid);
  check("the reach at the zero height is found", valid);
  check(text("the reach spans the zero pose: %.1f..%.1f", reach.x(), reach.y()),
        reach.x() <= kKnownZeroPivot.x() && reach.y() >= kKnownZeroPivot.x());
  check("the reach is a span", reach.y() - reach.x() > 20.0);
  // Bounded by motor ranges: motor A held to [0, 0.3] shortens the forward reach (the middle pose,
  // 18 cm ahead and at nearly this height, already needs 0.46; 0.3 is reached about 13 cm ahead).
  const Vec2d bounded = rammp::curb::seat_reach_x(seat, kKnownZeroPivot.y(), Vec2d{},
                                                  Vec2d(0.0, 0.3), Vec2d(1.0, 0.0), valid);
  check(text("a motor range bounds the reach: %.1f..%.1f within %.1f..%.1f", bounded.x(),
             bounded.y(), reach.x(), reach.y()),
        valid && bounded.y() < reach.y() && bounded.x() >= reach.x() - 1e-9);
}

TEST_CASE("Curb.Seat.CentreOfMass") {
  // A 200 kg robot whose seat carries 90 kg of rider and seat 40 cm over the pivot and 18 kg of
  // mechanism at it: the centre of mass follows the pivot by (90 + 18) / 200 of its shift, and the
  // rider's lump turns with the platform's pitch.
  rammp::curb::RobotModel model;
  model.mass_kg = 200.0;
  model.center_of_mass = Vec3d(0.0, 0.0, 20.0);
  model.seat.has = true;
  model.seat.zero_pivot = kKnownZeroPivot;
  model.seat.mechanism_mass_kg = 18.0;
  model.seat.payload_mass_kg = 90.0;
  model.seat.payload_offset = Vec2d(0.0, 40.0);
  const std::vector<Vec2d> no_legs;
  const Vec3d at_zero = model.center_of_mass_at(no_legs, model.seat.zero_pivot, 0.0);
  check("at the zero pose the centre of mass is the tuning's",
        nearly_equal(at_zero, model.center_of_mass, 1e-9));
  const Vec3d shifted =
      model.center_of_mass_at(no_legs, model.seat.zero_pivot + Vec2d(20.0, 0.0), 0.0);
  check_equal("20 cm of seat shifts the centre of mass by its share", shifted.x(),
              20.0 * 108.0 / 200.0, 1e-9);
  check_equal("a fore/aft shift leaves the height", shifted.z(), 20.0, 1e-9);
  const Vec3d raised =
      model.center_of_mass_at(no_legs, model.seat.zero_pivot + Vec2d(0.0, 10.0), 0.0);
  check_equal("10 cm of seat lift raises it by its share", raised.z(), 20.0 + 10.0 * 108.0 / 200.0,
              1e-9);
  // Pitched 0.2 rad nose up, the rider's lump 40 cm up moves aft 40 sin 0.2
  // and down 40 (1 - cos 0.2); only the payload turns.
  const Vec3d pitched = model.center_of_mass_at(no_legs, model.seat.zero_pivot, 0.2);
  check_equal("pitching moves the rider aft", pitched.x(), -40.0 * sin(0.2) * 90.0 / 200.0, 1e-9);
  check_equal("pitching lowers the rider", pitched.z(),
              20.0 - 40.0 * (1.0 - cos(0.2)) * 90.0 / 200.0, 1e-9);
  // Without a seat the overload is the plain centre of mass.
  model.seat.has = false;
  check("no seat: unchanged", nearly_equal(model.center_of_mass_at(no_legs, Vec2d(50.0, 50.0), 1.0),
                                           model.center_of_mass, 1e-9));
  // Massless: no effect however it moves.
  model.seat.has = true;
  model.mass_kg = 0.0;
  check("a massless model does not move",
        nearly_equal(model.center_of_mass_at(no_legs, Vec2d(50.0, 50.0), 1.0), model.center_of_mass,
                     1e-9));
}

TEST_CASE("Curb.Seat.PitchRef") {
  // A crossing begun on a road falling 6 deg toward the curb takes the seat over 6 deg nose-down in
  // the world, the rider's own setting level. From the level-in on the pitch the tilt holds is
  // turned to the rider's own, by the step it is given at most, and stays there: level once the
  // base is, not at the slope's for the crossing.
  const double own = 0.0;
  const double slope = deg_to_rad(-6.0);
  const double step = deg_to_rad(3.0) * 0.0625; // 3 deg/s over a 1/16 s tick
  double ref = own + slope;
  check_equal("one tick: a step toward the rider's own",
              rammp::curb::seat_pitch_ref_step(ref, own, step), slope + step, 1e-12);
  int ticks = 0;
  for (; ticks < 1000 && ref != own; ++ticks) {
    const double next = rammp::curb::seat_pitch_ref_step(ref, own, step);
    check("never by more than the step", abs(next - ref) <= step + 1e-12);
    check("never past the rider's own", next <= own + 1e-12);
    ref = next;
  }
  check(text("6 deg at 3 deg/s: 2 s of ticks (%d)", ticks), ticks == 32 || ticks == 33);
  check_equal("there, it stays", rammp::curb::seat_pitch_ref_step(ref, own, step), own, 0.0);
  // From the other side (a road rising toward the curb), and to a setting
  // that is not level (the rider's own tilt): the same.
  check_equal("nose-up, a step down", rammp::curb::seat_pitch_ref_step(0.1, 0.02, 0.03), 0.07,
              1e-12);
  check_equal("within a step: onto it", rammp::curb::seat_pitch_ref_step(0.04, 0.02, 0.03), 0.02,
              1e-12);
  // No step (the physics has not advanced), or a bad one: where it is.
  check_equal("no step", rammp::curb::seat_pitch_ref_step(0.1, 0.0, 0.0), 0.1, 0.0);
  check_equal("a negative step is none", rammp::curb::seat_pitch_ref_step(0.1, 0.0, -1.0), 0.1,
              0.0);

  // The rider's own setting at a take-over. A crossing stopped part way through its level-in leaves
  // the tilt making up for the base's pitch then: read back at the retry, that would be taken for
  // the rider's own setting, and the rider left that much off level for good. Where the seat's
  // commands still stand as the crossing left them, the setting it held is kept; commanded since (a
  // stance, the seat's own controls), the pitch now commanded is the setting.
  const float left[3] = {0.41f, -0.22f, 0.105f};
  const double held = 0.0, read_back = deg_to_rad(-3.5);
  check_equal("no crossing before: what is commanded",
              rammp::curb::seat_own_pitch_at_take_over(false, held, left, left, read_back),
              read_back, 0.0);
  check_equal("as the last crossing left it: the setting it held",
              rammp::curb::seat_own_pitch_at_take_over(true, held, left, left, read_back), held,
              0.0);
  for (int motor = 0; motor < 3; ++motor) {
    float since[3] = {left[0], left[1], left[2]};
    since[motor] += 0.01f;
    check_equal(text("motor %d commanded since: what is commanded", motor),
                rammp::curb::seat_own_pitch_at_take_over(true, held, left, since, read_back),
                read_back, 0.0);
  }
  check_equal("nothing to compare: what is commanded",
              rammp::curb::seat_own_pitch_at_take_over(true, held, std::span<const float>(),
                                                       std::span<const float>(), read_back),
              read_back, 0.0);
}

// Catches, in the two functions themselves (rammp::curb::seat_tilt_less_trim,
// seat_own_pitch_at_take_over): a level assist's folded seat trim taken off the tilt's command with
// the wrong sign for the motor's sense (the rider's own setting then read 2 trims off), and a retry
// after a stopped crossing no longer finding the seat as that crossing left it because a trim was
// folded on top. Whether a controller calls them, and with what, is not
// reached from here: that is Ramms.level.ASSIST.CrossingTakesTheSeatWithItsTrim.
TEST_CASE("Curb.Seat.TiltLessTrim") {
  for (const float sign : {-1.0f, 1.0f}) {
    SeatSpec seat = make_seat();
    seat.tilt_angle_sign = sign;
    const rammp::curb::SeatPose zero = rammp::curb::seat_forward(seat, Vec2d{});
    const rammp::curb::SeatPose pose = rammp::curb::seat_forward(seat, Vec2d(0.2, -0.1));
    if (!check("the poses close", zero.valid && pose.valid)) {
      return;
    }
    // The rider's own setting, 4 deg nose down; a trim of 3 deg nose up folded into the tilt's
    // command on top.
    const double own = deg_to_rad(-4.0);
    const double trim = deg_to_rad(3.0);
    const double commanded =
        rammp::curb::seat_tilt_for(seat, pose.link_angle, zero.link_angle, own + trim);
    const double less = rammp::curb::seat_tilt_less_trim(seat, commanded, trim);
    check_equal(
        text("sign %+.0f: the command without the trim holds the rider's own setting", sign),
        rammp::curb::seat_platform_pitch(seat, pose.link_angle, zero.link_angle, less), own, 1e-12);
    check_equal(text("sign %+.0f: no trim, no change", sign),
                rammp::curb::seat_tilt_less_trim(seat, commanded, 0.0), commanded, 0.0);

    // A crossing stopped part way left the seat commanded to Left, holding Held as the rider's own;
    // a level assist then trimmed the seat and folded the trim into the tilt as the retry took the
    // legs. Less that trim the seat is still as the crossing left it, and the setting kept is the
    // rider's.
    const float left[3] = {0.2f, -0.1f,
                           static_cast<float>(rammp::curb::seat_tilt_for(
                               seat, pose.link_angle, zero.link_angle, deg_to_rad(-9.0)))};
    const double held = own;
    const float folded[3] = {
        left[0], left[1],
        static_cast<float>(left[2] + (rammp::curb::seat_tilt_for(seat, 0.0, 0.0, trim) -
                                      rammp::curb::seat_tilt_for(seat, 0.0, 0.0, 0.0)))};
    const double read_back =
        rammp::curb::seat_platform_pitch(seat, pose.link_angle, zero.link_angle, folded[2]);
    check_equal(text("sign %+.0f: (with the trim folded in, the seat no longer reads as the "
                     "crossing left it)",
                     sign),
                rammp::curb::seat_own_pitch_at_take_over(true, held, left, folded, read_back),
                read_back, 0.0);
    const float now[3] = {
        folded[0], folded[1],
        static_cast<float>(rammp::curb::seat_tilt_less_trim(seat, folded[2], trim))};
    check_equal(
        text("sign %+.0f: less the trim it does, and the kept setting is the rider's", sign),
        rammp::curb::seat_own_pitch_at_take_over(true, held, left, now, read_back - trim), held,
        0.0);
  }
}
