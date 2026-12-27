#include "rammp_level_sim/dry_run.hpp"

#include "rammp_level_sim/random.hpp"
#include "rammp_motion/follower.hpp"

namespace rammp::level::sim {
// Named, not anonymous: a project may build these files as one (a unity build),
// where their helpers may well be called the same.
namespace {
/** A bottom this far (cm) under the ground still counts as on it: the
 *  rest solve's own rounding. */
constexpr double kGapSlackCm = 1.0e-7;
/** A load share this far under zero still counts as bearing: the
 *  centre of mass on the edge of the touching polygon (about 0.01 cm
 *  outside it, at these robots' sizes) is held. */
constexpr double kLoadSlack = 2.0e-4;
/** Three bottoms in line span no plane: their basis is skipped. */
constexpr double kMinBasis = 1.0e-6;
/** The rest solve has settled when a pass turns the chassis by less
 *  than this (rad); it never turns it further than kMaxTurnRad in one
 *  pass, and gives up after kMaxPasses. */
constexpr double kSettledRad = 1.0e-8;
constexpr double kMaxTurnRad = 0.2;
constexpr int kMaxPasses = 40;
/** The ground's slope under a bottom is taken over this far (cm). */
constexpr double kGradientStepCm = 0.01;
/** Times that should be equal are, to within this (s). */
constexpr double kTimeHair = 1.0e-9;

/** The chassis' rotation, world = Rz(Yaw) Ry(-Pitch) Rx(Roll). */
struct Turn {
  double sin_p = 0.0;
  double cos_p = 1.0;
  double sin_r = 0.0;
  double cos_r = 1.0;
  double sin_y = 0.0;
  double cos_y = 1.0;
};

Turn make_turn(double pitch_rad, double roll_rad, double yaw_rad) {
  Turn turn;
  turn.sin_p = sin(pitch_rad);
  turn.cos_p = cos(pitch_rad);
  turn.sin_r = sin(roll_rad);
  turn.cos_r = cos(roll_rad);
  turn.sin_y = sin(yaw_rad);
  turn.cos_y = cos(yaw_rad);
  return turn;
}

/** A chassis point turned into the world's axes, with the values on
 *  the way that its derivatives in pitch and roll are made of. */
struct Turned {
  /** After the roll: y and z. After the pitch too: x. */
  double y1 = 0.0;
  double z1 = 0.0;
  double x2 = 0.0;
  /** In the world's axes, about the chassis origin. */
  Vec3d world = Vec3d{};
};

Turned turn_point(const Turn &turn, const Vec3d &point) {
  Turned out;
  out.y1 = point.y() * turn.cos_r - point.z() * turn.sin_r;
  out.z1 = point.y() * turn.sin_r + point.z() * turn.cos_r;
  out.x2 = point.x() * turn.cos_p - out.z1 * turn.sin_p;
  const double z2 = point.x() * turn.sin_p + out.z1 * turn.cos_p;
  out.world = Vec3d(out.x2 * turn.cos_y - out.y1 * turn.sin_y,
                    out.x2 * turn.sin_y + out.y1 * turn.cos_y, z2);
  return out;
}

using Row = FixedVector<double, kMaxWheels>;

/**
 * The lowest rest of the linearised problem: minimise
 *   Z + CPitch dPitch + CRoll dRoll
 * subject to Z + h[i] + d_pitch[i] dPitch + d_roll[i] dRoll >= 0 for
 * every bottom. Three unknowns, so the answer sits where three of the
 * limits meet; it is the lowest when the centre of mass's pull can be
 * shared among those three with no share negative (the three bottoms
 * hold it). The triples are few, so they are simply tried in order.
 * False when none will do: the robot tips, or balances on two.
 */
bool lowest_rest(const Row &h, const Row &d_pitch, const Row &d_roll, double c_pitch, double c_roll,
                 double &out_z, double &out_d_pitch, double &out_d_roll) {
  const int num = count(h);
  for (int i = 0; i < num; ++i) {
    for (int j = i + 1; j < num; ++j) {
      for (int k = j + 1; k < num; ++k) {
        const double ux = d_pitch[j] - d_pitch[i];
        const double uy = d_roll[j] - d_roll[i];
        const double vx = d_pitch[k] - d_pitch[i];
        const double vy = d_roll[k] - d_roll[i];
        const double det = ux * vy - uy * vx;
        if (abs(det) < kMinBasis) {
          continue;
        }
        // The shares of the load: they sum to 1 and balance
        // the centre of mass in pitch and in roll.
        const double wx = c_pitch - d_pitch[i];
        const double wy = c_roll - d_roll[i];
        const double share_j = (wx * vy - wy * vx) / det;
        const double share_k = (ux * wy - uy * wx) / det;
        const double share_i = 1.0 - share_j - share_k;
        if (min3(share_i, share_j, share_k) < -kLoadSlack) {
          continue;
        }
        // Where the three limits meet.
        const double r1 = -(h[j] - h[i]);
        const double r2 = -(h[k] - h[i]);
        const double dp = (r1 * vy - r2 * uy) / det;
        const double dr = (ux * r2 - vx * r1) / det;
        const double z = -h[i] - d_pitch[i] * dp - d_roll[i] * dr;
        bool clear = true;
        for (int m = 0; m < num && clear; ++m) {
          clear = z + h[m] + d_pitch[m] * dp + d_roll[m] * dr >= -kGapSlackCm;
        }
        if (clear) {
          out_z = z;
          out_d_pitch = dp;
          out_d_roll = dr;
          return true;
        }
      }
    }
  }
  return false;
}

/**
 * Each touching bottom's share of the weight: the least-norm loads
 * that sum to 1 and balance about the centre of mass, seen from above,
 * clipped at zero and brought back to a sum of 1. Even shares where
 * the touching bottoms do not span the plane.
 */
void load_shares(std::span<const Vec3d> bottoms, const RestPose &pose, double yaw_deg,
                 const Vec3d &centre_of_mass, Row &out_shares) {
  const int num = count(bottoms);
  out_shares.assign(num, 0.0);
  if (pose.touching <= 0 || count(pose.on_ground) != num) {
    return;
  }
  const Turn turn = make_turn(deg_to_rad(pose.attitude_deg.x()), deg_to_rad(pose.attitude_deg.y()),
                              deg_to_rad(yaw_deg));
  const Vec3d centre = turn_point(turn, centre_of_mass).world;

  FixedVector<Vec2d, kMaxWheels> arm;
  arm.assign(num, Vec2d{});
  double sx = 0.0;
  double sy = 0.0;
  double sxx = 0.0;
  double sxy = 0.0;
  double syy = 0.0;
  for (int index = 0; index < num; ++index) {
    if (pose.on_ground[index]) {
      const Vec3d world = turn_point(turn, bottoms[index]).world;
      arm[index] = Vec2d(world.x() - centre.x(), world.y() - centre.y());
      sx += arm[index].x();
      sy += arm[index].y();
      sxx += arm[index].x() * arm[index].x();
      sxy += arm[index].x() * arm[index].y();
      syy += arm[index].y() * arm[index].y();
    }
  }
  // Loads f = m0 + m1 x + m2 y with (sum f, sum f x, sum f y) =
  // (1, 0, 0): a 3 x 3 system in m, solved by its first column's
  // cofactors.
  const double n = pose.touching;
  const double c0 = sxx * syy - sxy * sxy;
  const double c1 = -(sx * syy - sxy * sy);
  const double c2 = sx * sxy - sxx * sy;
  const double det = n * c0 + sx * c1 + sy * c2;
  double sum = 0.0;
  if (abs(det) > 1.0e-6) {
    for (int index = 0; index < num; ++index) {
      if (pose.on_ground[index]) {
        out_shares[index] = max(0.0, (c0 + c1 * arm[index].x() + c2 * arm[index].y()) / det);
        sum += out_shares[index];
      }
    }
  }
  for (int index = 0; index < num; ++index) {
    if (pose.on_ground[index]) {
      out_shares[index] = sum > 0.0 ? out_shares[index] / sum : 1.0 / n;
    }
  }
}

/** A stance ramp under way. */
struct Ramp {
  int leg = kNone;
  double rate_cm_s = 0.0;
  double left_cm = 0.0;
};

RobotLeg make_leg(double x, double y, double pair_half_track_cm, double radius_cm, double stance_z,
                  double min_z, double max_z, double rate_cm_s, double accel_cm_s2, bool roll) {
  RobotLeg leg;
  leg.xy = Vec2d(x, y);
  leg.pair_half_track_cm = pair_half_track_cm;
  leg.radius_cm = radius_cm;
  leg.stance_z = stance_z;
  leg.min_z = min_z;
  leg.max_z = max_z;
  leg.max_rate_cm_s = rate_cm_s;
  leg.max_accel_cm_s2 = accel_cm_s2;
  leg.roll = roll;
  return leg;
}

ClearancePoint make_point(double x, double y, double underside_z, double min_cm) {
  ClearancePoint point;
  point.xy = Vec2(x, y);
  point.underside_z = underside_z;
  point.min_cm = min_cm;
  return point;
}
} // namespace

Ground plane(double pitch_deg, double roll_deg) {
  const double tan_pitch = tan(deg_to_rad(pitch_deg));
  const double tan_roll = tan(deg_to_rad(roll_deg));
  return [tan_pitch, tan_roll](double x, double y) { return x * tan_pitch + y * tan_roll; };
}

Ground profile(std::span<const Vec2d> knots, double cross_deg) {
  std::vector<Vec2d> line;
  line.assign(knots.begin(), knots.end());
  const double tan_cross = tan(deg_to_rad(cross_deg));
  return [line, tan_cross](double x, double y) {
    double height = 0.0;
    if (count(line) > 0) {
      if (x <= line[0].x()) {
        height = line[0].y();
      } else if (x >= line.back().x()) {
        height = line.back().y();
      } else {
        for (int index = 1; index < count(line); ++index) {
          if (x <= line[index].x()) {
            const Vec2d &from = line[index - 1];
            const Vec2d &to = line[index];
            const double span = to.x() - from.x();
            height = span > 0.0 ? from.y() + (to.y() - from.y()) * (x - from.x()) / span : to.y();
            break;
          }
        }
      }
    }
    return height + y * tan_cross;
  };
}

Ground crown(double deg) {
  const double tan_fall = tan(deg_to_rad(deg));
  return [tan_fall](double /*X*/, double y) { return -abs(y) * tan_fall; };
}

Ground fold(double deg, double fold_yaw_deg, double x0) {
  const double tan_rise = tan(deg_to_rad(deg));
  // The way straight away from the fold line: +X turned by the yaw.
  const double away_x = cos(deg_to_rad(fold_yaw_deg));
  const double away_y = sin(deg_to_rad(fold_yaw_deg));
  return [tan_rise, away_x, away_y, x0](double x, double y) {
    return max(0.0, (x - x0) * away_x + y * away_y) * tan_rise;
  };
}

Ground warp(double deg, double x0, double length_cm) {
  return [deg, x0, length_cm](double x, double y) {
    const double along =
        length_cm > 0.0 ? clamp((x - x0) / length_cm, 0.0, 1.0) : (x < x0 ? 0.0 : 1.0);
    return y * tan(deg_to_rad(deg * (1.0 - 2.0 * along)));
  };
}

Robot make_six_wheel_robot() {
  Robot robot;
  const Vec2d wheels[6] = {Vec2d(45.0, -25.0), Vec2d(45.0, 25.0),   Vec2d(0.0, -27.0),
                           Vec2d(0.0, 27.0),   Vec2d(-45.0, -25.0), Vec2d(-45.0, 25.0)};
  for (const Vec2d &wheel : wheels) {
    RobotLeg leg;
    leg.xy = wheel;
    robot.legs.push_back(leg);
  }
  robot.centre_of_mass = Vec3d(-8.0, 0.0, 10.0);
  const Vec2d underside[4] = {Vec2d(40.0, -20.0), Vec2d(40.0, 20.0), Vec2d(-40.0, -20.0),
                              Vec2d(-40.0, 20.0)};
  for (const Vec2d &point : underside) {
    robot.points.push_back(make_point(point.x(), point.y(), -24.0, 3.0));
  }
  robot.seat = true;
  return robot;
}

Robot make_two_drive_pairs_robot() {
  Robot robot;
  robot.legs.push_back(make_leg(0.0, -28.0, 0.0, 15.0, -15.0, -23.0, -7.0, 6.0, 40.0, true));
  robot.legs.push_back(make_leg(0.0, 28.0, 0.0, 15.0, -15.0, -23.0, -7.0, 6.0, 40.0, true));
  robot.legs.push_back(make_leg(-40.0, 0.0, 20.0, 6.0, -24.0, -32.0, -16.0, 6.0, 40.0, false));
  robot.legs.push_back(make_leg(45.0, 0.0, 22.0, 6.0, -20.0, -30.0, -14.0, 6.0, 40.0, false));
  robot.centre_of_mass = Vec3d(-12.0, 0.0, 5.0);
  const Vec2d underside[4] = {Vec2d(30.0, -20.0), Vec2d(30.0, 20.0), Vec2d(-30.0, -20.0),
                              Vec2d(-30.0, 20.0)};
  for (const Vec2d &point : underside) {
    robot.points.push_back(make_point(point.x(), point.y(), -22.0, 3.0));
  }
  robot.seat = false;
  return robot;
}

bool solve_rest(std::span<const Vec3d> bottoms, GroundRef ground, const Vec2d &chassis_xy,
                double yaw_deg, const Vec3d &centre_of_mass, const RestPose *warm, RestPose &out) {

  // Worked out in a local: Warm may well be Out.
  const int num = count(bottoms);
  RestPose rest;
  if (num > kMaxWheels) {
    out = std::move(rest);
    return false;
  }
  rest.gap_cm.assign(num, 0.0);
  rest.on_ground.assign(num, false);
  if (num == 0) {
    out = std::move(rest);
    return false;
  }

  const double yaw_rad = deg_to_rad(yaw_deg);
  double pitch_rad = warm ? deg_to_rad(warm->attitude_deg.x()) : 0.0;
  double roll_rad = warm ? deg_to_rad(warm->attitude_deg.y()) : 0.0;
  double z = warm ? warm->height_cm : 0.0;

  // Each pass: every gap and the centre of mass's height are taken as
  // straight lines in (Z, pitch, roll) about the pose so far -- they
  // very nearly are -- the lowest rest of that is found, and the pose
  // moves there. A pass that hardly moves it has found the rest.
  Row h;
  Row d_pitch;
  Row d_roll;
  h.assign(num, 0.0);
  d_pitch.assign(num, 0.0);
  d_roll.assign(num, 0.0);
  bool at_rest = false;
  for (int pass = 0; pass < kMaxPasses; ++pass) {
    const Turn turn = make_turn(pitch_rad, roll_rad, yaw_rad);
    for (int index = 0; index < num; ++index) {
      const Turned bottom = turn_point(turn, bottoms[index]);
      const double world_x = chassis_xy.x() + bottom.world.x();
      const double world_y = chassis_xy.y() + bottom.world.y();
      const double ground_z = ground(world_x, world_y);
      const double slope_x =
          (ground(world_x + kGradientStepCm, world_y) - ground_z) / kGradientStepCm;
      const double slope_y =
          (ground(world_x, world_y + kGradientStepCm) - ground_z) / kGradientStepCm;
      h[index] = bottom.world.z() - ground_z;
      // Turning the chassis lifts the bottom and also slides it
      // along the ground, which on a slope changes the ground's
      // height under it.
      d_pitch[index] = bottom.x2 + bottom.world.z() * (slope_x * turn.cos_y + slope_y * turn.sin_y);
      d_roll[index] = bottom.y1 * turn.cos_p -
                      slope_x * (-bottom.y1 * turn.sin_p * turn.cos_y + bottom.z1 * turn.sin_y) -
                      slope_y * (-bottom.y1 * turn.sin_p * turn.sin_y - bottom.z1 * turn.cos_y);
    }
    const Turned centre = turn_point(turn, centre_of_mass);

    double new_z = z;
    double step_pitch = 0.0;
    double step_roll = 0.0;
    at_rest = lowest_rest(h, d_pitch, d_roll, centre.x2, centre.y1 * turn.cos_p, new_z, step_pitch,
                          step_roll);
    if (!at_rest) {
      break;
    }
    const double largest = max(abs(step_pitch), abs(step_roll));
    const double share = largest > kMaxTurnRad ? kMaxTurnRad / largest : 1.0;
    pitch_rad += step_pitch * share;
    roll_rad += step_roll * share;
    z = new_z;
    if (largest < kSettledRad) {
      break;
    }
    // Not settled by the last pass: not a rest that can be trusted.
    at_rest = pass + 1 < kMaxPasses;
  }

  // The gaps as they really are at the pose found, the chassis set down
  // (or picked up) so that the lowest bottom is on the ground.
  const Turn turn = make_turn(pitch_rad, roll_rad, yaw_rad);
  double lowest = 0.0;
  for (int index = 0; index < num; ++index) {
    const Vec3d world = turn_point(turn, bottoms[index]).world;
    rest.gap_cm[index] = world.z() - ground(chassis_xy.x() + world.x(), chassis_xy.y() + world.y());
    lowest = index == 0 ? rest.gap_cm[index] : min(lowest, rest.gap_cm[index]);
  }
  rest.height_cm = -lowest;
  for (int index = 0; index < num; ++index) {
    rest.gap_cm[index] = max(0.0, rest.gap_cm[index] - lowest);
    rest.on_ground[index] = rest.gap_cm[index] <= kRestTouchCm;
    rest.touching += rest.on_ground[index] ? 1 : 0;
  }
  rest.attitude_deg = Vec2d(rad_to_deg(pitch_rad), rad_to_deg(roll_rad));
  rest.stable = at_rest && rest.touching >= 3;
  out = std::move(rest);
  return out.stable;
}

Result run(const Robot &robot, GroundRef ground, const Options &options) {
  using LawLegs = FixedVector<LegReach, kMaxLegs>;
  using Mask = FixedVector<bool, kMaxLegs>;

  Result result;
  const int num_legs = count(robot.legs);
  if (num_legs == 0 || num_legs > kMaxLegs) {
    return result;
  }
  // A copy: an event may change what level means on the way
  // (Event::SET_REFERENCE, Event::SET_PREFERENCE). Its reference is the
  // BASE's: the options' with the part of the preference the base holds.
  Tuning tuning = options.tuning;
  Vec2 reference = options.tuning.level_reference_deg;
  Vec2d preference = options.preference_deg;
  // (The seat's room as the run begins: about a seat nobody has tilted.)
  tuning.level_reference_deg =
      reference + split_preference(cast<Real>(preference), robot.seat,
                                   tuning.seat_covers_transients, min(0.0, -options.seat_room_deg),
                                   max(0.0, options.seat_room_deg), tuning.seat_trim_max_deg)
                      .base_deg;
  const double frame_seconds = max(options.frame_seconds, 1.0e-3);
  const double tick = clamp(options.physics_step_seconds, 1.0e-4, frame_seconds);
  const int pose_every = max(1, round_to_int(options.pose_step_seconds / tick));
  const double pose_seconds = pose_every * tick;
  const double drive_share =
      options.drive_lag_seconds > 0.0 ? min(1.0, tick / options.drive_lag_seconds) : 1.0;
  const double servo_share =
      options.servo_lag_seconds > 0.0 ? min(1.0, tick / options.servo_lag_seconds) : 1.0;

  // ---- the plant ----
  LegValues baseline;
  LegValues offset;
  LegValues joint;
  LegValues sag_cm;
  LegValues gain;
  LegValues stall_until;
  FixedVector<rammp::motion::Follower, kMaxLegs> followers;
  followers.resize(num_legs);
  FixedVector<Vec3d, kMaxWheels> bottoms;
  FixedVector<int, kMaxWheels> bottom_leg;
  for (int index = 0; index < num_legs; ++index) {
    const RobotLeg &leg = robot.legs[index];
    baseline.push_back(leg.stance_z);
    offset.push_back(0.0);
    joint.push_back(leg.stance_z);
    sag_cm.push_back(0.0);
    gain.push_back(leg.gain);
    stall_until.push_back(-1.0);
    followers[index].reset(leg.stance_z);
    if (leg.pair_half_track_cm > 0.0) {
      bottoms.push_back(Vec3d(leg.xy.x(), leg.xy.y() - leg.pair_half_track_cm, 0.0));
      bottom_leg.push_back(index);
      bottoms.push_back(Vec3d(leg.xy.x(), leg.xy.y() + leg.pair_half_track_cm, 0.0));
      bottom_leg.push_back(index);
    } else {
      bottoms.push_back(Vec3d(leg.xy.x(), leg.xy.y(), 0.0));
      bottom_leg.push_back(index);
    }
  }
  const int num_bottoms = count(bottoms);
  // (Each leg's half track, 0 for a single wheel: for where its stance rests.)
  LegValues pair_half_tracks;
  for (const RobotLeg &leg : robot.legs) {
    pair_half_tracks.push_back(leg.pair_half_track_cm);
  }
  // The wheel's true height: the joint's, but for a leg whose real
  // travel is not what the law believes.
  const auto place_bottoms = [&]() {
    for (int index = 0; index < num_bottoms; ++index) {
      const RobotLeg &leg = robot.legs[bottom_leg[index]];
      bottoms[index][2] = leg.stance_z +
                          gain[bottom_leg[index]] * (joint[bottom_leg[index]] - leg.stance_z) -
                          leg.radius_cm;
    }
  };
  // What each leg bears (N), as of the last pose solved (Options::leg_loads).
  LegValues leg_load_n;
  const auto make_legs = [&](LawLegs &out_legs) {
    out_legs.clear();
    for (int index = 0; index < num_legs; ++index) {
      const RobotLeg &leg = robot.legs[index];
      LegReach &reach = out_legs.emplace_back();
      reach.xy = cast<Real>(leg.xy);
      reach.base_z = baseline[index];
      reach.measured_z = joint[index];
      reach.min_z = leg.min_z;
      reach.max_z = leg.max_z;
      reach.max_rate_cm_s = leg.max_rate_cm_s;
      reach.radius_cm = leg.radius_cm;
      reach.roll = leg.roll;
      // (What it bears, as a plant whose backend says what the robot stands on.)
      reach.load_n = options.leg_loads && has(leg_load_n, index) ? leg_load_n[index] : -1.0;
    }
    if (robot.stance_rests) {
      // As a plant of that kind: where the flat ground its baselines
      // rest on lies under each leg.
      stance_ground(out_legs, pair_half_tracks, cast<Real>(xy(robot.centre_of_mass)));
    }
  };

  Vec2d origin = options.start_xy;
  const Vec2d heading(cos(deg_to_rad(options.yaw_deg)), sin(deg_to_rad(options.yaw_deg)));
  double speed = 0.0;
  double travel = 0.0;
  double speed_command = options.speed_cm_s;
  double speed_scale = 1.0;
  Vec2d kick = Vec2d{};
  double kick_seconds = 0.0;
  // The body's own pitch under the drive's acceleration (deg, nose up).
  double body_pitch = 0.0;
  // The drive's speed loop (DriveLoop): its integral, the push it gives,
  // and when it is next closed.
  double drive_integral = 0.0;
  double drive_push = 0.0;
  double next_loop_at = 0.0;
  const double body_share =
      options.body_lag_seconds > 0.0 ? min(1.0, tick / options.body_lag_seconds) : 1.0;
  // The seat's tilt (deg, nose up against the chassis): its own command
  // (zero: the rider has it level; a taker's to move), the law's trim on
  // top, and the joint behind a follower and a lag, as a leg's.
  double seat_baseline = 0.0;
  double seat_offset = 0.0;
  double seat_joint = 0.0;
  rammp::motion::Follower seat_follower;
  seat_follower.reset(0.0);
  const double seat_lag_share =
      options.seat_lag_seconds > 0.0 ? min(1.0, tick / options.seat_lag_seconds) : 1.0;

  RestPose pose;
  place_bottoms();
  bool unstable =
      !solve_rest(bottoms, ground, origin, options.yaw_deg, robot.centre_of_mass, nullptr, pose);

  // ---- what the events have set going ----
  bool enable = options.enabled_at_start;
  bool taken = false;
  double taken_until = 0.0;
  bool taken_cold = false;
  bool taken_leaves_seat = false;
  double taken_ramp_seconds = 0.0;
  double changing_until = -1.0;
  double wrong_until = -1.0;
  std::uint32_t wrong_mask = 0;
  double loss_until = -1.0;
  double release_until = -1.0;
  std::vector<Ramp> ramps;
  std::vector<bool> fired;
  fired.assign(count(options.events), false);

  // Who stands, by the dry run's own count (for the floating wheels and
  // the hand-back's plane); not looked at while a taker has the legs,
  // when the baselines carry the folded plane.
  Mask standing;
  {
    LawLegs legs;
    make_legs(legs);
    support_mask(legs, std::span<const bool>(), tuning);
    for (const LegReach &leg : legs) {
      standing.push_back(leg.support);
    }
  }

  LawState law;
  law.ground.tuning = options.ground;
  law.speed_scale.cap = options.speed_cap;
  law.seat_trim.cover = options.seat_cover;
  law.carry.tuning = options.carry;
  law.clear.tuning = options.clear;
  Random noise(options.seed);
  Vec2d last_reading = Vec2d{};
  bool have_reading = false;

  // ---- unlocked stepping (Unlocked) ----
  // The plant's pose at every physics step of the last frame or two, for
  // a tick that is given an older one; when the next frame comes; the
  // time of the last pose given and of the last clock read; and the
  // chassis' speed as a shell measures it from the poses it is given.
  struct PoseRecord {
    double seconds = 0.0;
    Vec2d attitude_deg = Vec2d{};
    Vec2d origin = Vec2d{};
  };
  const Unlocked &unlocked = options.unlocked;
  Random uneven(unlocked.seed);
  std::vector<PoseRecord> pose_history;
  double next_frame_at = 0.0;
  double last_frame_at = 0.0;
  double last_pose_at = 0.0;
  double last_clock_at = 0.0;
  MotionSense motion;

  // ---- what is kept of every frame, for the figures at the end ----
  std::vector<double> times;
  std::vector<double> law_dts;
  std::vector<Vec2d> true_deg;
  std::vector<Vec2d> rider_deg;
  std::vector<double> rider_off_deg;
  std::vector<Vec2d> wanted_deg;
  std::vector<bool> wanted_planned;
  std::vector<bool> wanted_set;
  std::vector<bool> wrote;
  std::vector<double> commands;
  std::vector<int> event_frames;
  if (options.keep_trace) {
  }

  Row float_spell;
  Row shares;
  Row touch_spell;
  float_spell.assign(num_bottoms, 0.0);
  touch_spell.assign(num_bottoms, 0.0);
  double speed_sum = 0.0;
  double off_level_spell = 0.0;
  bool has_moved = false;
  bool have_min_speed = false;

  std::int64_t step_index = 0;
  std::int64_t frame_index = 0;
  while (true) {
    const double time = step_index * tick;
    if (unlocked.on) {
      PoseRecord &record = pose_history.emplace_back();
      record.seconds = time;
      record.attitude_deg = pose.attitude_deg + kick + Vec2d(body_pitch, 0.0);
      record.origin = origin;
    }

    if (unlocked.on ? time >= next_frame_at - kTimeHair
                    : time >= frame_index * frame_seconds - kTimeHair) {
      // ======== one frame ========
      // How long since the last one: what whoever writes baselines
      // once a frame (a stance ramp, a taker) moves them by.
      const double frame_dt = unlocked.on && frame_index > 0 ? time - last_frame_at : frame_seconds;
      last_frame_at = time;
      if (unlocked.on) {
        next_frame_at = time + frame_seconds * (1.0 + clamp(unlocked.frame_jitter, 0.0, 0.9) *
                                                          uneven.in(-1.0f, 1.0f));
      }
      bool baseline_moved = false;
      bool seat_moved = false;
      bool yield = false;
      bool resume = false;
      bool resume_plane = false;
      Adoption adoption;

      // The hand-back of a take-over that has run its time: the
      // plane by which the pose the taker left differs from the
      // stance is taken back out of the baselines and given to the
      // law as its correction (or nothing is, a cold hand-back);
      // and the drive mode's stance ramp begins.
      if (taken && time >= taken_until - kTimeHair) {
        LawLegs legs;
        LegValues stance_z;
        make_legs(legs);
        for (int index = 0; index < num_legs; ++index) {
          stance_z.push_back(robot.legs[index].stance_z);
        }
        if (robot.stance_rests) {
          // Who stands in the stance is judged on the ground the
          // STANCE rests on, not the pose the taker left (as the
          // level assist's component asks its plant).
          LawLegs in_stance = legs;
          for (int index = 0; index < num_legs; ++index) {
            in_stance[index].base_z = stance_z[index];
          }
          stance_ground(in_stance, pair_half_tracks, cast<Real>(xy(robot.centre_of_mass)));
          for (int index = 0; index < num_legs; ++index) {
            legs[index].stance_ground_z = in_stance[index].stance_ground_z;
          }
        }
        if (!taken_cold && plan_adoption(legs, stance_z, robot.points, tuning, adoption)) {
          for (int index = 0; index < num_legs; ++index) {
            baseline[index] = adoption.base_z[index];
            offset[index] = adoption.dz[index];
          }
          resume_plane = true;
        }
        if (taken_ramp_seconds > 0.0) {
          for (int index = 0; index < num_legs; ++index) {
            Ramp ramp;
            ramp.leg = index;
            ramp.left_cm = stance_z[index] - baseline[index];
            ramp.rate_cm_s = abs(ramp.left_cm) / taken_ramp_seconds;
            if (ramp.left_cm != 0.0) {
              ramps.push_back(ramp);
            }
          }
          changing_until = max(changing_until, time + taken_ramp_seconds);
        }
        taken = false;
        resume = true;
        baseline_moved = true;
      }

      for (int event_index = 0; event_index < count(options.events); ++event_index) {
        const DryEvent &event = options.events[event_index];
        if (fired[event_index] || event.at_seconds > time + kTimeHair) {
          continue;
        }
        fired[event_index] = true;
        switch (event.kind) {
        case Event::ENABLE:
          enable = true;
          break;
        case Event::DISABLE:
          enable = false;
          break;
        case Event::SET_SPEED:
          speed_command = event.value;
          break;
        case Event::ATTITUDE_KICK:
          kick += event.plane_deg;
          kick_seconds = event.seconds;
          break;
        case Event::STALL_LEG:
          if (has(stall_until, event.leg)) {
            stall_until[event.leg] = time + event.seconds;
          }
          break;
        case Event::LEG_GAIN:
          for (int index = 0; index < num_legs; ++index) {
            if (event.leg == kNone || event.leg == index) {
              gain[index] = event.value;
            }
          }
          break;
        case Event::WRONG_SUPPORT:
          wrong_until = time + event.seconds;
          wrong_mask = event.mask;
          break;
        case Event::STANCE_RAMP: {
          Ramp ramp;
          ramp.leg = event.leg;
          ramp.left_cm = event.value;
          ramp.rate_cm_s = event.seconds > 0.0 ? abs(event.value) / event.seconds : 0.0;
          ramps.push_back(ramp);
          break;
        }
        case Event::FOLD_ADOPT:
          if (!taken) {
            taken = true;
            yield = true;
            taken_until = time + max(event.seconds, frame_seconds);
            taken_cold = event.cold;
            taken_leaves_seat = event.leave_seat;
            taken_ramp_seconds = event.ramp_seconds;
          }
          break;
        case Event::ATTITUDE_LOSS:
          loss_until = time + event.seconds;
          break;
        case Event::MODE_RELEASE:
          release_until = time + event.seconds;
          break;
        case Event::SET_REFERENCE:
          reference = cast<Real>(event.plane_deg);
          break;
        case Event::SET_PREFERENCE:
          preference = event.plane_deg;
          break;
        case Event::STANCE_CHANGING:
          changing_until = max(changing_until, time + event.seconds);
          break;
        default:
          break;
        }
      }

      // A drive mode's stance ramp: baseline writes, a frame at a time.
      for (int ramp_index = count(ramps) - 1; ramp_index >= 0; --ramp_index) {
        Ramp &ramp = ramps[ramp_index];
        const double most = ramp.rate_cm_s > 0.0 ? ramp.rate_cm_s * frame_dt : abs(ramp.left_cm);
        const double move = clamp(ramp.left_cm, -most, most);
        for (int index = 0; index < num_legs; ++index) {
          if (ramp.leg == kNone || ramp.leg == index) {
            baseline[index] += move;
          }
        }
        ramp.left_cm -= move;
        baseline_moved = baseline_moved || move != 0.0;
        if (ramp.left_cm == 0.0) {
          ramps.erase(ramps.begin() + ramp_index);
        }
      }

      // A taker brings the rider to their own setting: what a fold
      // left in the seat's own command goes back out of it, at the
      // tilt policy's rate.
      // (Or never commands the seat at all: leave_seat.)
      if (taken && seat_baseline != 0.0 && !taken_leaves_seat) {
        const double most = max(0.0, tuning.tilt_rate_deg_per_sec) * frame_dt;
        seat_baseline -= clamp(seat_baseline, -most, most);
        seat_moved = true;
      }

      // Where the rider's preference is held: as the component splits
      // it, the seat's room about where the rider has it (its own
      // command).
      const double seat_low_deg = min(0.0, -options.seat_room_deg - seat_baseline);
      const double seat_high_deg = max(0.0, options.seat_room_deg - seat_baseline);
      const PreferenceSplit split =
          split_preference(cast<Real>(preference), robot.seat, tuning.seat_covers_transients,
                           seat_low_deg, seat_high_deg, tuning.seat_trim_max_deg);
      tuning.level_reference_deg = reference + split.base_deg;

      // The sensor.
      const Vec2d true_now = pose.attitude_deg + kick + Vec2d(body_pitch, 0.0);
      // Unlocked, the pose the tick is given is an older one; the time
      // the law is run on is that pose's own (or the clock the tick
      // reads, which is neither that nor the frame's: Unlocked); and
      // the chassis' speed is what the poses given make it.
      Vec2d seen_deg = true_now;
      double law_dt = frame_seconds;
      double speed_seen = abs(speed);
      if (unlocked.on) {
        const double age =
            frame_seconds * lerp(unlocked.pose_age_min_frames, unlocked.pose_age_max_frames,
                                 static_cast<double>(uneven.next()));
        const double pose_at = clamp(time - max(0.0, age), last_pose_at, time);
        int found = count(pose_history) - 1;
        while (found > 0 && pose_history[found].seconds > pose_at + kTimeHair) {
          --found;
        }
        const PoseRecord seen = pose_history[found];
        // (Nothing older than this is ever asked for again.)
        pose_history.erase(pose_history.begin(), pose_history.begin() + found);
        last_pose_at = seen.seconds;
        last_clock_at =
            max(last_clock_at,
                time - frame_seconds * max(0.0, unlocked.clock_lag_frames) * uneven.next());
        seen_deg = seen.attitude_deg;
        law_dt = motion.tick(Vec3d(seen.origin.x(), seen.origin.y(), 0.0), cast<Real>(heading),
                             unlocked.on_tick_clock ? last_clock_at : seen.seconds);
        speed_seen = motion.get_speed_cm_s();
      }
      Vec2d reading = seen_deg + options.bias_deg;
      if (options.noise_deg > 0.0) {
        reading[0] += options.noise_deg * noise.in(-1.0f, 1.0f);
        reading[1] += options.noise_deg * noise.in(-1.0f, 1.0f);
      }
      const Vec2d given = options.delay_one_frame && have_reading ? last_reading : reading;
      last_reading = reading;
      have_reading = true;

      // The law.
      LawLegs legs;
      make_legs(legs);
      if (!taken) {
        LawLegs own = legs;
        support_mask(own, standing, tuning);
        for (int index = 0; index < num_legs; ++index) {
          standing[index] = own[index].support;
        }
      }
      Inputs in;
      in.support_given = time < wrong_until - kTimeHair;
      if (in.support_given) {
        for (int index = 0; index < num_legs; ++index) {
          legs[index].support = index < 32 && (wrong_mask & (1u << index)) != 0;
          legs[index].baseline_clearance_cm = 0.0;
        }
      }
      in.legs = legs;
      in.points = robot.points;
      in.attitude_deg = cast<Real>(given);
      in.attitude_valid = !(time < loss_until - kTimeHair);
      in.speed_cm_s = speed_seen;
      // (Which way it is going: along its heading, signed, as the poses make it.)
      in.forward_cm_s = unlocked.on ? motion.get_forward_cm_s() : speed;
      in.forward_known = !unlocked.on || motion.has_forward();
      in.asked_speed_cm_s = options.drive_says_what_is_asked ? abs(speed_command) : -1.0;
      in.stick = speed_command != 0.0;
      in.seat = robot.seat;
      in.seat_preference_deg = split.seat_deg;
      in.seat_trim_low_deg = seat_low_deg;
      in.seat_trim_high_deg = seat_high_deg;
      // (What the seat carries as an offset, as a plant reads it back.)
      in.seat_trim_on_deg = seat_offset;
      in.enable = enable;
      in.mode =
          taken ? Mode::TAKEN : (time < release_until - kTimeHair ? Mode::RELEASE : Mode::ALLOWED);
      in.yield = yield;
      in.resume = resume;
      in.resume_has_plane = resume_plane;
      in.resume_plane_deg = adoption.plane_deg;
      in.resume_dz = adoption.dz;
      in.stance_changing = time < changing_until - kTimeHair;
      // (As a plant that judges who stands by where the weight is.)
      in.stance_centre = robot.stance_rests;
      in.stance_centre_xy = cast<Real>(xy(robot.centre_of_mass));
      in.stance_pair_half_track_cm = pair_half_tracks;
      const Outputs out = Law::step(in, law_dt, tuning, law);

      // The shell's part: fold, write, push.
      if (out.action == Action::FOLD) {
        for (int index = 0; index < num_legs; ++index) {
          baseline[index] += offset[index];
          offset[index] = 0.0;
        }
        // ... and the seat's trim into the seat's own command, where
        // the taker takes the seat too (it then walks that command
        // back to the rider's own setting, above). One that never
        // commands the seat, and a take-over nobody announced, leave
        // the trim on the seat as it is: the law, which holds none
        // meanwhile, goes on from it when it starts again.
        if (taken && !taken_leaves_seat) {
          seat_baseline += seat_offset;
          seat_offset = 0.0;
        }
      }
      if (out.write && count(out.dz) == num_legs) {
        for (int index = 0; index < num_legs; ++index) {
          offset[index] = out.dz[index];
        }
      }
      if (out.write || baseline_moved) {
        for (int index = 0; index < num_legs; ++index) {
          followers[index].command(baseline[index] + offset[index], time);
        }
      }
      if (robot.seat) {
        if (out.write) {
          seat_offset = out.seat_trim_deg;
        }
        if (out.write || seat_moved) {
          seat_follower.command(seat_baseline + seat_offset, time);
        }
      }
      speed_scale = out.speed_scale;

      // ---- the frame's record ----
      if (out.action == Action::FOLD || out.action == Action::ADOPT) {
        event_frames.push_back(count(times));
      }
      times.push_back(time);
      law_dts.push_back(law_dt);
      true_deg.push_back(true_now);
      // The rider: the chassis with the seat's tilt, against what
      // they asked for (the whole preference, wherever it is held).
      const Vec2d rider_now = true_now + Vec2d(seat_joint, 0.0);
      const Vec2d rider_reference = cast<double>(reference) + preference;
      rider_deg.push_back(rider_now);
      rider_off_deg.push_back(inclination(rider_now - rider_reference));
      result.peak_rider_tilt_deg = max(result.peak_rider_tilt_deg, rider_off_deg.back());
      result.final_rider_tilt_deg = rider_off_deg.back();
      result.max_seat_deg = max(result.max_seat_deg, abs(seat_joint));
      wanted_deg.push_back(cast<double>(out.rider_wanted_deg));
      wanted_planned.push_back((out.state == State::ACTIVE || out.state == State::RELEASING) &&
                               !out.open_loop);
      wanted_set.push_back(out.action == Action::START_FROM_ATTITUDE ||
                           out.action == Action::ADOPT || out.action == Action::COLD_RESUME);
      wrote.push_back(out.write);
      double max_offset_cm = 0.0;
      for (int index = 0; index < num_legs; ++index) {
        commands.push_back(baseline[index] + offset[index]);
        max_offset_cm = max(max_offset_cm, abs(offset[index]));
      }
      int floating = 0;
      for (int index = 0; index < num_bottoms; ++index) {
        floating +=
            standing[bottom_leg[index]] && pose.gap_cm[index] > options.float_gap_cm ? 1 : 0;
      }

      result.unstable_frames += unstable ? 1 : 0;
      unstable = false;
      const double off_level = inclination(true_now - cast<double>(tuning.level_reference_deg));
      result.peak_tilt_deg = max(result.peak_tilt_deg, off_level);
      off_level_spell = off_level > options.lag_tilt_deg ? off_level_spell + frame_dt : 0.0;
      result.longest_off_level_seconds = max(result.longest_off_level_seconds, off_level_spell);
      result.final_tilt_deg = off_level;
      result.min_speed_scale = min(result.min_speed_scale, out.speed_scale);
      result.carried_bears_said_seconds += out.carried_bears ? frame_dt : 0.0;
      result.seconds_at_reach += out.fraction < 1.0 ? frame_dt : 0.0;
      result.min_reach_left = min(result.min_reach_left, out.reach_left);
      result.max_correction_deg = max(result.max_correction_deg, length(out.applied_deg));
      result.max_offset_cm = max(result.max_offset_cm, max_offset_cm);
      result.final_max_offset_cm = max_offset_cm;
      result.final_state = out.state;
      result.final_status = out.status;
      result.ever_faulted = result.ever_faulted || out.state == State::FAULTED;
      speed_sum += speed;
      has_moved = has_moved || speed > 2.0;
      if (has_moved && speed_command > 0.0) {
        result.min_speed_cm_s = have_min_speed ? min(result.min_speed_cm_s, speed) : speed;
        have_min_speed = true;
      }
      if (options.keep_trace) {
        Sample &sample = result.trace.emplace_back();
        sample.seconds = time;
        sample.travel_cm = travel;
        sample.speed_cm_s = speed;
        sample.true_attitude_deg = true_now;
        sample.rider_deg = rider_now;
        sample.rider_reference_deg = rider_reference;
        sample.seat_deg = seat_joint;
        sample.out = out;
        sample.baseline_z = baseline;
        for (int index = 0; index < num_legs; ++index) {
          sample.command_z.push_back(baseline[index] + offset[index]);
        }
        sample.floating = floating;
        sample.touching = pose.touching;
      }
      ++frame_index;
    }

    result.seconds = time;
    result.travel_cm = travel;
    if (time >= options.max_seconds - kTimeHair ||
        (options.distance_cm > 0.0 && travel >= options.distance_cm)) {
      break;
    }

    // ======== one physics step ========
    const double speed_before = speed;
    if (options.drive.on) {
      // The drive's loop, closed as often as it is; then the push it
      // gives and gravity along the ground under the robot.
      const DriveLoop &loop = options.drive;
      if (loop.loop_seconds <= 0.0 || time >= next_loop_at - kTimeHair) {
        const double period = loop.loop_seconds > 0.0 ? loop.loop_seconds : tick;
        next_loop_at = time + period;
        const double error = speed_command * speed_scale - speed;
        drive_integral = clamp(drive_integral + loop.ki * error * period, -loop.integral_max_cm_s2,
                               loop.integral_max_cm_s2);
        drive_push =
            clamp(loop.kp * error + drive_integral, -loop.max_push_cm_s2, loop.max_push_cm_s2);
      }
      const Vec2d ahead = origin + heading * loop.step_cm;
      const Vec2d behind = origin - heading * loop.step_cm;
      const double rise = (ground(ahead.x(), ahead.y()) - ground(behind.x(), behind.y())) /
                          (2.0 * max(loop.step_cm, 1.0));
      speed += (drive_push - loop.gravity_cm_s2 * rise / sqrt(1.0 + rise * rise)) * tick;
      body_pitch += (options.pitch_per_accel_deg * drive_push - body_pitch) * body_share;
    } else {
      speed += (speed_command * speed_scale - speed) * drive_share;
      body_pitch +=
          (options.pitch_per_accel_deg * (speed - speed_before) / tick - body_pitch) * body_share;
    }
    origin += heading * (speed * tick);
    travel += speed * tick;
    for (int index = 0; index < num_legs; ++index) {
      if (time < stall_until[index]) {
        continue; // a stalled leg holds, and its setpoint waits with it
      }
      const RobotLeg &leg = robot.legs[index];
      const double setpoint =
          followers[index].step(time, tick, leg.max_rate_cm_s, leg.max_accel_cm_s2);
      joint[index] += (setpoint + sag_cm[index] - joint[index]) * servo_share;
      joint[index] = clamp(joint[index], leg.min_z, leg.max_z);
    }
    if (robot.seat) {
      seat_joint +=
          (seat_follower.step(time, tick, options.seat_max_rate_deg_per_sec, 0.0) - seat_joint) *
          seat_lag_share;
    }
    if (kick_seconds > 0.0) {
      kick *= max(0.0, 1.0 - tick / kick_seconds);
    } else {
      kick = Vec2d{};
    }

    ++step_index;
    if (step_index % pose_every == 0) {
      place_bottoms();
      unstable = !solve_rest(bottoms, ground, origin, options.yaw_deg, robot.centre_of_mass, &pose,
                             pose) ||
                 unstable;

      bool any_floating = false;
      for (int index = 0; index < num_bottoms; ++index) {
        if (standing[bottom_leg[index]] && pose.gap_cm[index] > options.float_gap_cm) {
          float_spell[index] += pose_seconds;
          result.longest_float_seconds = max(result.longest_float_seconds, float_spell[index]);
          any_floating = true;
        } else {
          float_spell[index] = 0.0;
        }
      }
      result.floating_seconds += any_floating ? pose_seconds : 0.0;

      // The wheels the stance carries: how near the ground, and on it.
      bool any_carried_touch = false;
      for (int index = 0; index < num_bottoms; ++index) {
        if (standing[bottom_leg[index]]) {
          touch_spell[index] = 0.0;
          continue;
        }
        result.min_carried_gap_cm = min(result.min_carried_gap_cm, pose.gap_cm[index]);
        if (pose.on_ground[index]) {
          touch_spell[index] += pose_seconds;
          result.longest_carried_touch_seconds =
              max(result.longest_carried_touch_seconds, touch_spell[index]);
          any_carried_touch = true;
        } else {
          touch_spell[index] = 0.0;
        }
      }
      result.carried_touch_seconds += any_carried_touch ? pose_seconds : 0.0;
      if (options.leg_loads) {
        load_shares(bottoms, pose, options.yaw_deg, robot.centre_of_mass, shares);
        leg_load_n.assign(num_legs, 0.0);
        for (int index = 0; index < num_bottoms; ++index) {
          leg_load_n[bottom_leg[index]] += max(0.0, options.weight_n) * shares[index];
        }
      }

      if (options.sag_cm > 0.0) {
        // A joint gives under the load it carries.
        load_shares(bottoms, pose, options.yaw_deg, robot.centre_of_mass, shares);
        for (int index = 0; index < num_legs; ++index) {
          sag_cm[index] = 0.0;
        }
        for (int index = 0; index < num_bottoms; ++index) {
          sag_cm[bottom_leg[index]] += options.sag_cm * shares[index] * num_legs;
        }
      }
    }
  }

  // ======== the figures ========
  const int num_frames = count(times);
  result.completed = result.unstable_frames == 0;
  result.mean_speed_cm_s = num_frames > 0 ? speed_sum / num_frames : 0.0;

  // The wanted attitude's rate and acceleration, frame to frame.
  for (int index = 1; index < num_frames; ++index) {
    // (On the time the law was run on: the frame's, but unlocked. A step
    // in which no time passed moved nothing.)
    if (!wanted_planned[index] || !wanted_planned[index - 1] || wanted_set[index] ||
        law_dts[index] <= 0.0) {
      continue;
    }
    const Vec2d rate = (wanted_deg[index] - wanted_deg[index - 1]) / law_dts[index];
    result.max_wanted_rate_deg_per_sec = max(result.max_wanted_rate_deg_per_sec, length(rate));
    if (index >= 2 && wanted_planned[index - 2] && !wanted_set[index - 1] &&
        law_dts[index - 1] > 0.0) {
      const Vec2d before = (wanted_deg[index - 1] - wanted_deg[index - 2]) / law_dts[index - 1];
      result.max_wanted_accel_deg_per_sec2 =
          max(result.max_wanted_accel_deg_per_sec2, length(rate - before) / law_dts[index]);
    }
  }

  // The true attitude's rate over 0.3 s, and how that rate changes.
  const int window = max(1, round_to_int(0.3 / frame_seconds));
  const double window_seconds = window * frame_seconds;
  for (int index = window; index < num_frames; ++index) {
    const Vec2d rate = (true_deg[index] - true_deg[index - window]) / window_seconds;
    result.max_true_rate_deg_per_sec = max(result.max_true_rate_deg_per_sec, length(rate));
    result.max_rider_rate_deg_per_sec =
        max(result.max_rider_rate_deg_per_sec,
            length(rider_deg[index] - rider_deg[index - window]) / window_seconds);
    if (index >= 2 * window) {
      const Vec2d before =
          (true_deg[index - window] - true_deg[index - 2 * window]) / window_seconds;
      result.max_true_accel_deg_per_sec2 =
          max(result.max_true_accel_deg_per_sec2, length(rate - before) / window_seconds);
    }
  }

  // The legs' commands, frame to frame, and across each fold and adopt.
  for (int index = 1; index < num_frames; ++index) {
    double step_cm = 0.0;
    for (int leg_index = 0; leg_index < num_legs; ++leg_index) {
      step_cm = max(step_cm, abs(commands[index * num_legs + leg_index] -
                                 commands[(index - 1) * num_legs + leg_index]));
    }
    result.max_leg_step_cm = max(result.max_leg_step_cm, step_cm);
    if (contains(event_frames, index) || contains(event_frames, index - 1)) {
      result.max_event_leg_step_cm = max(result.max_event_leg_step_cm, step_cm);
    }
  }

  // The steady figures, over the last stretch.
  if (num_frames > 0) {
    const double from = times.back() - options.steady_seconds;
    double sum = 0.0;
    double rider_sum = 0.0;
    int count = 0;
    Vec2d low = true_deg.back();
    Vec2d high = true_deg.back();
    LegValues leg_low;
    LegValues leg_high;
    for (int leg_index = 0; leg_index < num_legs; ++leg_index) {
      leg_low.push_back(commands[(num_frames - 1) * num_legs + leg_index]);
      leg_high.push_back(leg_low[leg_index]);
    }
    for (int index = num_frames - 1; index >= 0 && times[index] >= from - kTimeHair; --index) {
      sum += inclination(true_deg[index] - cast<double>(tuning.level_reference_deg));
      rider_sum += rider_off_deg[index];
      ++count;
      low = Vec2d(min(low.x(), true_deg[index].x()), min(low.y(), true_deg[index].y()));
      high = Vec2d(max(high.x(), true_deg[index].x()), max(high.y(), true_deg[index].y()));
      for (int leg_index = 0; leg_index < num_legs; ++leg_index) {
        const double command = commands[index * num_legs + leg_index];
        leg_low[leg_index] = min(leg_low[leg_index], command);
        leg_high[leg_index] = max(leg_high[leg_index], command);
      }
      result.steady_writes += wrote[index] ? 1 : 0;
    }
    result.steady_residual_deg = count > 0 ? sum / count : 0.0;
    result.steady_rider_residual_deg = count > 0 ? rider_sum / count : 0.0;
    result.steady_tilt_range_deg = max(high.x() - low.x(), high.y() - low.y());
    for (int leg_index = 0; leg_index < num_legs; ++leg_index) {
      result.steady_leg_range_cm =
          max(result.steady_leg_range_cm, leg_high[leg_index] - leg_low[leg_index]);
    }
  }
  return result;
}
} // namespace rammp::level::sim
