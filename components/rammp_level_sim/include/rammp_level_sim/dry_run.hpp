#pragma once

#include "rammp_math/fixed_vector.hpp"
#include "rammp_math/math.hpp"

#include "rammp_level/law.hpp"
#include "rammp_level/types.hpp"

/**
 * A kinematic dry run of the level assist, as plain C++ for the
 * tests: a made-up robot is driven in a straight line over a ground given as
 * a height function, the real law (Law::step) running once per frame against
 * a plant stepped every millisecond. No map, no physics engine, no robot's
 * own numbers.
 *
 * THE PLANT, per physics step (Options::physics_step_seconds):
 *  - Drive: the speed follows speed_cm_s times the law's speed scale with a
 *    first-order lag (drive_lag_seconds); the chassis origin moves that far
 *    along its heading. The heading (yaw_deg) and the track never change.
 *  - Body, optional: a base being braked or driven off pitches on its tyres
 *    and legs by its own inertia. The body's pitch follows
 *    pitch_per_accel_deg times the drive's acceleration (cm/s^2, positive
 *    speeding up: nose up; braking: nose down) with a first-order lag
 *    (body_lag_seconds), and is added to the solved attitude as a kick is:
 *    whatever the legs do. It is the body's, not the ground's.
 *  - Each leg: its command is baseline + offset (cm, a wheel-centre height in
 *    the law's terms), given once per frame to a rammp::motion::Follower,
 *    which is stepped here within the leg's rate and acceleration; the
 *    joint follows the follower's setpoint with a first-order lag
 *    (servo_lag_seconds), plus the sag below, and stops dead at min_z and max_z.
 *    That joint height q is what the law is given as measured_z.
 *  - The wheel's TRUE height is stance_z + Gain (q - stance_z): Gain 1 is a
 *    leg the law models exactly; another value is a leg whose real travel is
 *    that multiple of what the law believes (the law still reads q).
 *  - Sag, optional: a touching leg's joint settles retracted by sag_cm times
 *    its share of the load times the number of legs (so sag_cm is the sag
 *    with the load shared evenly), following with the servo lag. A leg's
 *    share is the sum over its touching wheels of the least-norm loads that
 *    balance the centre of mass (clipped at 0 and renormalised).
 *  - The seat, on a robot that has one (Robot::seat): the law's trim is
 *    given once per frame, as a leg's command is, to a follower stepped here
 *    within seat_max_rate_deg_per_sec, and the seat's tilt follows that with a
 *    first-order lag (seat_lag_seconds). The RIDER's attitude is the chassis'
 *    true attitude with the seat's tilt added to its pitch. A take-over's
 *    fold puts the trim into the seat's own command, which the taker then
 *    walks back to zero at the tilt policy's rate (as a crossing brings the
 *    rider to their own setting) -- or, with DryEvent::leave_seat, the
 *    taker never commands the seat at all and the trim stays on it. That
 *    taker is this harness's own: what it shows is the law's bookkeeping
 *    through a fold and a hand-back, not what a curb controller, a stance
 *    ramp or the seat's own controller does with the seat (those are tried
 *    on the component, by RammsCore's Ramms.Level.Assist tests).
 *  - Pose, every pose_step_seconds: solve_rest over the wheels' true bottoms.
 *    Floating wheels, three-point stances and rocking come out of that; the
 *    attitude is NOT a fit through the wheels. A kick (below) is added to
 *    the solved attitude.
 *  - What each leg bears, with Options::leg_loads: its share of the weight
 *    as of the last pose solved, given to the law as LegReach::load_n. The
 *    chassis' speed along its heading is given signed (Inputs::forward_cm_s).
 * Per frame (Options::frame_seconds): the sensor reads the true attitude
 * (plus Bias, plus noise uniform in +-noise_deg per axis from a Random
 * seeded with Seed, a frame late with delay_one_frame); the legs are measured;
 * Law::step runs with dt = frame_seconds (unlocked, Unlocked: with the time
 * between the poses it was given); its dz is commanded when write or
 * when a baseline changed (a baseline write always pushes baseline + the
 * offset last written); its speed scale is taken. An event takes effect on
 * the first frame at or after its time. A stalled leg's setpoint waits with
 * it, so on release the leg catches up within its own rate.
 *
 * Signs as types.hpp. A point p of the chassis frame is at
 *   world = Origin + Rz(Yaw) Ry(-Pitch) Rx(Roll) p
 * (right-handed rotations about z, y, x): the forward axis rises by sin Pitch
 * and the +Y axis by cos Pitch sin Roll, so pitch is positive nose up and
 * roll positive with the +Y side up. Unreal's FRotator rolls the other way:
 * do not build this with it.
 */
namespace rammp::level::sim {
/** A ground: its height (cm) at world (X, Y) cm. Must be continuous. */
using Ground = std::function<double(double, double)>;
using GroundRef = const std::function<double(double, double)> &;

// ---- made-up grounds ----

/** A plane through the origin rising tan(pitch_deg) along +X and
 *  tan(roll_deg) along +Y: a robot heading +X on it reads that pitch and
 *  that roll (to first order). plane(0, 0) is flat. */
Ground plane(double pitch_deg, double roll_deg);
/** Straight lines between Knots (X, height; X rising) along +X, level
 *  before the first and after the last, the same at every Y, with a cross
 *  fall added that rises tan(cross_deg) along +Y. Ramps up and down, crests
 *  and sags are profiles. */
Ground profile(std::span<const Vec2d> knots, double cross_deg = 0.0);
/** A ridge along the X axis falling tan(Deg) to either side. */
Ground crown(double deg);
/** Flat up to a fold line through (X0, 0) turned fold_yaw_deg off square to
 *  +X, then a plane rising at Deg straight away from that line: wheels
 *  cross it one at a time, and pitch and roll come on together. */
Ground fold(double deg, double fold_yaw_deg, double x0);
/** A cross fall that changes sides: rising tan(Deg) along +Y up to X0,
 *  falling as much from X0 + length_cm on, and twisting in a straight line
 *  (of the cross fall's angle) between the two. The same height along the X
 *  axis everywhere: a robot driven along it is rolled from one side to the
 *  other, wheel pair by wheel pair. */
Ground warp(double deg, double x0, double length_cm);

// ---- the made-up robot ----

/** One leg: one actuator carrying one wheel, or a pair across the robot. */
struct RobotLeg {
  /** The wheel centre (chassis xy, cm); for a pair, the middle of it. */
  Vec2d xy = Vec2d{};
  /** A ganged pair: its two wheels are at XY -+ (0, pair_half_track_cm) and
   *  move as one. 0: a single wheel at XY. */
  double pair_half_track_cm = 0.0;
  double radius_cm = 9.0;
  /** The wheel centre's z in the chassis frame in the stance the run
   *  starts in: the first baseline. */
  double stance_z = -30.0;
  /** Its travel (z, cm) and how fast it moves (cm/s, cm/s^2; 0: no limit). */
  double min_z = -42.0;
  double max_z = -18.0;
  double max_rate_cm_s = 12.0;
  double max_accel_cm_s2 = 60.0;
  /** Roll reaches it (LegReach::roll). */
  bool roll = true;
  /** True travel per unit of the travel the law believes (see the plant). */
  double gain = 1.0;
};

struct Robot {
  std::vector<RobotLeg> legs;
  /** The centre of mass (chassis frame, cm). */
  Vec3d centre_of_mass = Vec3d{};
  /** Underside points to keep clear, as the law is given them. */
  std::vector<ClearancePoint> points;
  /** It has a seat tilt (Inputs::seat). */
  bool seat = false;
  /** Its stances do not stand level in its own frame (wheels of unlike
   *  sizes on lifts set to unlike heights): who stands is then judged
   *  from the flat ground the stance rests on by its centre of mass
   *  (stance_ground fills LegReach::stance_ground_z, as a plant of that
   *  kind does), not from the lowest wheel in the chassis' frame. */
  bool stance_rests = false;
};

/**
 * The made-up six-wheeled robot of the curb tests: single wheels at
 * (45, -+25), (0, -+27), (-45, -+25), in that order (front -Y, front +Y,
 * centre -Y, centre +Y, rear -Y, rear +Y), every leg as RobotLeg's
 * defaults (9 cm wheels, stance z -30, travel -42..-18, 12 cm/s,
 * 60 cm/s^2, roll on every leg). Centre of mass (-8, 0, 10): a little
 * aft of the centre axle, as a rigid six-wheeler balanced exactly on its
 * middle wheels tips from one end to the other at every crest. Four
 * underside points at (+-40, +-20), z -24, keeping 3 cm. A seat.
 * On level ground it stands with its origin 39 cm up.
 */
Robot make_six_wheel_robot();

/**
 * The made-up robot of the other kind: two independent drive legs and
 * two ganged pairs. In this order:
 *   0, 1  drive, single wheels at (0, -28) and (0, 28): radius 15, stance
 *         z -15, travel -23..-7, 6 cm/s, 40 cm/s^2, roll reaches them;
 *   2     rear pair at (-40, 0), half track 20: radius 6, stance z -24,
 *         travel -32..-16, 6 cm/s, 40 cm/s^2, no roll;
 *   3     front pair at (45, 0), half track 22: radius 6, stance z -20
 *         (carried 4 cm clear of the ground), travel -30..-14, 6 cm/s,
 *         40 cm/s^2, no roll.
 * Centre of mass (-12, 0, 5). Underside points at (30, +-20) and
 * (-30, +-20), z -22, keeping 3 cm. No seat. On level ground it stands on
 * the drive wheels and the rear pair, its origin 30 cm up.
 */
Robot make_two_drive_pairs_robot();

// ---- the rest solve ----

/** The most wheels a made-up robot can have: a pair on each of its legs. solve_rest finds no rest,
 *  and run does not run, with more (or with more than kMaxLegs legs). */
constexpr int kMaxWheels = 2 * kMaxLegs;

/** Where a robot comes to rest on a ground. */
struct RestPose {
  /** The chassis origin's height (cm, world) and the chassis' attitude
   *  (deg; X pitch nose up, Y roll +Y up). */
  double height_cm = 0.0;
  Vec2d attitude_deg = Vec2d{};
  /** Each bottom's height over the ground (cm, 0 or more) and whether it
   *  touches (within kRestTouchCm), in the bottoms' order. */
  FixedVector<double, kMaxWheels> gap_cm;
  FixedVector<bool, kMaxWheels> on_ground;
  int touching = 0;
  /** A rest was found: the bottoms that touch hold the centre of mass.
   *  False when the robot would tip over (the pose is then the last
   *  iterate) or the solve did not settle. */
  bool stable = false;
};

/** A bottom this close to the ground (cm) touches it. */
constexpr double kRestTouchCm = 0.01;

/**
 * The pose a rigid robot rests in: the lowest its centre of mass can be
 * with no wheel bottom under the ground -- the origin's height, pitch and
 * roll that minimise the centre of mass's world height subject to every
 * gap being 0 or more -- found from the warm start (the nearest such
 * rest). The chassis origin's XY and the yaw are given and stay.
 *
 * Bottoms are the points (chassis frame, cm) where each wheel meets level
 * ground: its centre less its radius in z. A bottom's gap is its world z
 * less Ground at its world xy. (Treating the contact as that fixed point
 * leaves the wheel's roundness out: a few hundredths of a centimetre at
 * the slopes in use.) centre_of_mass is in the chassis frame.
 *
 * out.stable needs at least three touching bottoms that are not in line
 * and whose polygon, seen from above, holds the centre of mass (within
 * about 0.01 cm). A balance on two bottoms is not a rest here. The pose
 * given back always has its lowest bottom on the ground and no bottom
 * under it, stable or not.
 * Warm, when given, is where the search starts (the last pose: the same
 * rest is then kept from step to step, which is what makes a rocking
 * stance repeat); without it, level at a height that clears the ground.
 * Deterministic: the same arguments give the same answer bit for bit.
 * Returns out.stable.
 */
bool solve_rest(std::span<const Vec3d> bottoms, GroundRef ground, const Vec2d &chassis_xy,
                double yaw_deg, const Vec3d &centre_of_mass, const RestPose *warm, RestPose &out);

// ---- the run ----

/** What can be done to a run at a given time. */
enum class Event : std::uint8_t {
  /** The switch on / off. */
  ENABLE,
  DISABLE,
  /** The commanded speed becomes Value (cm/s); 0 parks. */
  SET_SPEED,
  /** The chassis is knocked: plane_deg (deg) is added to its true attitude
   *  at once and dies away with time constant Seconds. */
  ATTITUDE_KICK,
  /** Leg stops following its command for Seconds (its joint holds). */
  STALL_LEG,
  /** Leg's Gain becomes Value (10 to 20 percent off 1 for a model error). */
  LEG_GAIN,
  /** For Seconds the law is told the support set Mask (bit i: leg i
   *  stands; clearances 0) in place of working it out. */
  WRONG_SUPPORT,
  /** A stance change as a drive mode's ramp makes it: every leg's
   *  baseline (Leg = kNone) or one leg's moves by Value (cm,
   *  positive retracts) in a straight line over Seconds. Baseline writes
   *  only; the offsets are the law's. */
  STANCE_RAMP,
  /** A take-over: the law is told yield with Mode Taken, and on its
   *  Fold the offsets are folded into the baselines (baseline :=
   *  baseline + offset, the offsets zero); the law writes nothing for
   *  Seconds (a frame at least), while the taker may move the baselines
   *  to a pose of its own (STANCE_RAMP events in that time). Then the
   *  hand-back, to the stance the run started in (each leg's stance_z):
   *  plan_adoption takes the plane by which the pose differs from that
   *  stance back out of the baselines, and the law is told resume with
   *  that plane and the offsets it left -- or, with cold, told resume
   *  with no plane, the baselines left as the taker had them. With
   *  ramp_seconds over 0 a drive mode's stance ramp follows at once:
   *  every leg's baseline goes in a straight line to its stance_z over
   *  that long, the law told the stance is changing meanwhile. Any Fold
   *  the law asks for (an unexpected take-over too) is carried out the
   *  same way. */
  FOLD_ADOPT,
  /** For Seconds the attitude cannot be read. */
  ATTITUDE_LOSS,
  /** For Seconds the active mode is one to release for (Mode::RELEASE). */
  MODE_RELEASE,
  /** What "level" means becomes plane_deg (deg; it replaces
   *  tuning.level_reference_deg from here on): the rider changing the tilt
   *  they prefer. "Off level" in the result is measured against the
   *  reference in force on each frame. */
  SET_REFERENCE,
  /** For Seconds the law is told a drive mode's stance is being changed
   *  (Inputs::stance_changing): a mode switch under way, whose stages
   *  are STANCE_RAMP events in that time. */
  STANCE_CHANGING,
  /** The rider's preferred tilt becomes plane_deg (deg; pitch, roll):
   *  Options::preference_deg from here on. */
  SET_PREFERENCE
};

struct DryEvent {
  double at_seconds = 0.0;
  Event kind = Event::ENABLE;
  int leg = kNone;
  double value = 0.0;
  double seconds = 0.0;
  Vec2d plane_deg = Vec2d{};
  std::uint32_t mask = 0;
  /** FOLD_ADOPT: the hand-back gives no plane (levelling starts again
   *  from nothing on the pose the taker left); and how long the stance
   *  ramp that follows the hand-back takes (s; 0: none). */
  bool cold = false;
  double ramp_seconds = 0.0;
  /** FOLD_ADOPT: the taker never commands the seat (a crossing called off
   *  before it ran, a curb mode picked by hand and handed straight
   *  back). The seat's trim then stays on the seat as it is for the
   *  whole take-over, and the law, which holds none meanwhile, goes on
   *  from it at the hand-back (Inputs::seat_trim_on_deg): as the level
   *  assist's component does. Without it the taker takes the seat with
   *  the legs: the trim is folded into the seat's own command, which the
   *  taker walks back to the rider's own setting at the tilt policy's
   *  rate while it has the robot. */
  bool leave_seat = false;
};

/**
 * UNLOCKED STEPPING: how a simulator that steps on its own thread, paced
 * to the wall clock, looks to whatever runs once a game frame. (Without it
 * the dry run is the frame-locked simulator: every frame the same length,
 * the plant read as it is at the frame.)
 *  - Frames come uneven: each is up to frame_jitter (a share) longer or
 *    shorter than Options::frame_seconds, so each sees a different number
 *    of physics steps. Commands land at the frame's own time.
 *  - The chassis' pose (its attitude and where it is) is the plant's as it
 *    was pose_age_min_frames to pose_age_max_frames frames (of frame_seconds)
 *    before the frame, a different while each frame, never older than the
 *    last frame's: a pose published when somebody last asked for one. The
 *    joints are read as they are at the frame.
 *  - The clock a tick reads is behind the frame's own time by up to
 *    clock_lag_frames, a different while each frame: it is neither the
 *    frame's time nor the pose's.
 *  - The chassis' speed is not given to the law: it is measured as the
 *    level assist's component measures it (MotionSense), from the poses.
 * on_tick_clock says which time the law is run on, and the speed measured
 * against. False: the time each pose was taken at, as the component does
 * where its attitude source knows it. True: the clock read at the tick,
 * as it did before it asked -- kept so that what that costs stays measured
 * (a speed that swings from frame to frame, read as a base being braked).
 * The defaults are a simulator's own measured unevenness, and half as much
 * again: frames within a seventh of their length, poses a frame old give or
 * take a seventh, the clock's steps from tick to tick a quarter either way.
 */
struct Unlocked {
  bool on = false;
  double frame_jitter = 0.15;
  double pose_age_min_frames = 0.7;
  double pose_age_max_frames = 1.0;
  double clock_lag_frames = 0.4;
  bool on_tick_clock = false;
  int seed = 7;
};

/**
 * THE DRIVE AS A SPEED LOOP ON A SLOPE. Without it the dry run's drive is
 * a lag: the speed goes to what is asked, whatever the ground does. A real
 * drive is a speed loop of limited strength on a robot that gravity pulls
 * along the slope, and what that does is not small: over a crest the pull
 * changes sides while the loop's integral still holds the climb, and the
 * robot runs away downhill by half its speed again before the loop has
 * unwound; asked for much less than the speed it has, the loop winds the
 * other way and brakes the robot through what was asked, to a stand.
 *
 * With on, every loop_seconds (0: every physics step) the loop sets the
 * push it gives the robot (cm/s^2):
 *   Push = clamp(Kp e + I, +-max_push_cm_s2),  I += Ki e loop_seconds within
 *   +-integral_max_cm_s2,  e = the speed asked (the stick's, times the law's
 *   speed scale) less the speed there is
 * and every physics step the speed changes by Push less gravity along the
 * ground under the robot (its height step_cm ahead less step_cm behind). The
 * speed is signed: a robot can be pulled back down a slope its drive
 * cannot hold. The body's pitch (Options::pitch_per_accel_deg) then follows
 * the PUSH -- what the wheels do to the robot -- not the change of speed:
 * a robot that gravity speeds up is not pitched by it.
 * The defaults are a robot of a quarter of a tonne on two wheel motors
 * that give it 1.8 m/s^2 at most, their loop closed once a frame.
 */
struct DriveLoop {
  bool on = false;
  double kp = 3.0;
  double ki = 10.0;
  double integral_max_cm_s2 = 150.0;
  double max_push_cm_s2 = 180.0;
  double loop_seconds = 1.0 / 16.0;
  double gravity_cm_s2 = 981.0;
  double step_cm = 25.0;
};

struct Options {
  Tuning tuning;
  /** The law's tick (s): 1/16, 1/30, 1/60. */
  double frame_seconds = 1.0 / 16.0;
  /** The simulator steps on its own thread (see Unlocked). */
  Unlocked unlocked;
  /** The drive is a speed loop on a robot gravity pulls (see DriveLoop). */
  DriveLoop drive;
  /** The plant's step (s), and how often the pose is solved (s). */
  double physics_step_seconds = 0.001;
  double pose_step_seconds = 0.002;
  /** The chassis starts with its origin over here, heading yaw_deg (deg,
   *  anticlockwise from +X seen from above), at rest on the ground. */
  Vec2d start_xy = Vec2d{};
  double yaw_deg = 0.0;
  /** The speed commanded from the start (cm/s) and the drive's lag (s). */
  double speed_cm_s = 60.0;
  double drive_lag_seconds = 0.15;
  /** The body's pitch under the drive's acceleration (deg per cm/s^2,
   *  nose up speeding up; 0: none) and its lag (s). */
  double pitch_per_accel_deg = 0.0;
  double body_lag_seconds = 0.1;
  /** How fast the law takes the ground to turn (GroundGate's tuning). */
  GroundTuning ground;
  /** The drive-speed cap's own figures (SpeedScale::cap), and whether
   *  the drive tells the law what its stick asks (Inputs::
   *  asked_speed_cm_s; false: it cannot, and the cap takes the speed there
   *  is for it). */
  SpeedCapTuning speed_cap;
  bool drive_says_what_is_asked = true;
  /** The joints' lag behind their setpoints (s) and their sag (cm, with
   *  the load shared evenly; 0: none). */
  double servo_lag_seconds = 0.03;
  double sag_cm = 0.0;
  /** The sensor: a fixed bias (deg), noise (deg, uniform either side,
   *  per axis and frame), a frame of delay, and the noise's seed. */
  Vec2d bias_deg = Vec2d{};
  double noise_deg = 0.0;
  bool delay_one_frame = false;
  int seed = 1;
  /** The seat's tilt, on a robot that has one: its servo's lag behind
   *  its setpoint (s), how fast it turns (deg/s; 0: no limit), and how
   *  far either way it can be trimmed from where the rider has it (deg). */
  double seat_lag_seconds = 0.03;
  double seat_max_rate_deg_per_sec = 20.0;
  double seat_room_deg = 1.0e6;
  /** What the seat's cover goes by (SeatTrim::cover). */
  SeatCoverTuning seat_cover;
  /** How much correction the robot may carry at speed (CarryLimit::tuning). */
  CarryTuning carry;
  /** Keeping a carried wheel off the ground (Clearance::tuning). */
  ClearTuning clear;
  /** The plant says what each leg bears (LegReach::load_n), as a robot
   *  whose backend knows what it stands on does: each leg's share of
   *  weight_n (N), by the least-norm loads that balance the centre of mass
   *  on the bottoms that touch (the sag's own reckoning), as of the last
   *  pose solved. False: it cannot say. */
  bool leg_loads = false;
  double weight_n = 2000.0;
  /** The rider's preferred tilt (deg; pitch, roll), over
   *  tuning.level_reference_deg. Held as the level assist's component
   *  holds it (split_preference): on a robot with a seat, with the
   *  tuning's seat trim on, the pitch in the seat and the roll in the
   *  base's reference; on any other, both in the base's reference. */
  Vec2d preference_deg = Vec2d{};
  /** The switch is on from the first frame. */
  bool enabled_at_start = true;
  /** The run ends when the origin has travelled distance_cm (0: no such
   *  end) or after max_seconds, whichever is first. */
  double distance_cm = 0.0;
  double max_seconds = 20.0;
  /** The steady figures are taken over this long at the end (s). */
  double steady_seconds = 1.5;
  /** A wheel of a support leg counts as floating from this gap (cm). */
  double float_gap_cm = 0.2;
  /** The base counts as off level, for the lag, beyond this (deg). */
  double lag_tilt_deg = 0.5;
  /** What happens on the way, in any order. */
  std::vector<DryEvent> events;
  /** Keep every frame in Result::trace. */
  bool keep_trace = false;
};

/** One frame, when the trace is kept. */
struct Sample {
  double seconds = 0.0;
  /** The origin's travel (cm) and speed (cm/s). */
  double travel_cm = 0.0;
  double speed_cm_s = 0.0;
  Vec2d true_attitude_deg = Vec2d{};
  /** The rider's true attitude (the chassis' with the seat's tilt added
   *  to its pitch), the attitude the rider asked for (the reference with
   *  the whole preference), and the seat's tilt (deg, nose up against
   *  the chassis). */
  Vec2d rider_deg = Vec2d{};
  Vec2d rider_reference_deg = Vec2d{};
  double seat_deg = 0.0;
  /** The law's outputs of the frame. */
  Outputs out;
  /** Each leg's baseline and command (baseline + offset) (cm). */
  LegValues baseline_z;
  LegValues command_z;
  /** Wheels of support legs floating; bottoms touching. */
  int floating = 0;
  int touching = 0;
};

/**
 * What a run measured. "True" is the plant's attitude, not the sensor's;
 * "off level" is inclination(true - the base's reference): the tuning's
 * level_reference_deg with the part of the preference the base holds. The
 * RIDER's figures are of the chassis' true attitude with the seat's tilt
 * added to its pitch, against the reference with the whole preference; on
 * a robot with no seat they are the base's. Rates and accelerations of
 * attitudes are Euclidean over pitch and roll.
 */
struct Result {
  /** It ran to its end with every rest solve stable. */
  bool completed = false;
  double seconds = 0.0;
  double travel_cm = 0.0;
  /** Frames whose pose was not a stable rest. */
  int unstable_frames = 0;

  /** Off level: the mean over the last steady_seconds, the most over the
   *  whole run, the last frame's; and the true attitude's peak-to-peak
   *  over the last steady_seconds (the larger axis): a limit cycle shows
   *  here. */
  double steady_residual_deg = 0.0;
  double peak_tilt_deg = 0.0;
  double final_tilt_deg = 0.0;
  double steady_tilt_range_deg = 0.0;
  /** The lag: the longest unbroken time (s) the base was more than
   *  options.lag_tilt_deg off level, frame by frame. Through a grade break
   *  that is how long the legs took to catch the ground up; on a course
   *  that starts on a slope it is the walk to level. */
  double longest_off_level_seconds = 0.0;
  /** The RIDER's wanted attitude (Outputs::rider_wanted_deg: W itself on
   *  a robot with no seat): its largest rate (deg/s) and acceleration
   *  (deg/s^2), frame to frame, over frames where the law was Active or
   *  Releasing on both sides, not ramping out open loop (it is then the
   *  measured attitude), and no action reset it between them. */
  double max_wanted_rate_deg_per_sec = 0.0;
  double max_wanted_accel_deg_per_sec2 = 0.0;
  /** The true attitude: its largest rate over any 0.3 s (deg/s), and
   *  the largest change of that rate between windows 0.3 s apart, per
   *  second (deg/s^2). Kicks are in it. */
  double max_true_rate_deg_per_sec = 0.0;
  double max_true_accel_deg_per_sec2 = 0.0;
  /** The rider: off what they asked for, the mean over the last
   *  steady_seconds, the most over the whole run and the last frame's
   *  (deg); their attitude's largest rate over any 0.3 s (deg/s); and
   *  the most the seat was tilted (deg). */
  double steady_rider_residual_deg = 0.0;
  double peak_rider_tilt_deg = 0.0;
  double final_rider_tilt_deg = 0.0;
  double max_rider_rate_deg_per_sec = 0.0;
  double max_seat_deg = 0.0;

  /** The largest change of any leg's command (baseline + offset, cm)
   *  from one frame to the next; the same over the frames of a fold and
   *  of an adopt and the one after each (0 with no FOLD_ADOPT); and the
   *  largest peak-to-peak of any leg's command over the last
   *  steady_seconds. */
  double max_leg_step_cm = 0.0;
  double max_event_leg_step_cm = 0.0;
  double steady_leg_range_cm = 0.0;
  /** Frames in the last steady_seconds on which the law wrote. */
  int steady_writes = 0;

  /** The least speed scale, the least speed once first over 2 cm/s
   *  while a speed was commanded (cm/s), and the mean speed. */
  double min_speed_scale = 1.0;
  double min_speed_cm_s = 0.0;
  double mean_speed_cm_s = 0.0;
  /** How long (s) any one wheel of a support leg floated at most (its
   *  longest unbroken spell), and how long in all at least one did. */
  double longest_float_seconds = 0.0;
  double floating_seconds = 0.0;
  /** The wheels of legs that do NOT stand (carried by the stance): the
   *  least any was over the ground (cm; kNoTravelMarginCm with none
   *  carried), how long in all at least one touched it (s), the longest
   *  unbroken spell any one did, and how long the law said so
   *  (Outputs::carried_bears). */
  double min_carried_gap_cm = kNoTravelMarginCm;
  double carried_touch_seconds = 0.0;
  double longest_carried_touch_seconds = 0.0;
  double carried_bears_said_seconds = 0.0;
  /** How long (s) the allocation was short of the plane (Fraction < 1),
   *  and the least reach_left. */
  double seconds_at_reach = 0.0;
  double min_reach_left = 1.0;
  /** The largest correction applied (deg, Euclidean) and offset (cm). */
  double max_correction_deg = 0.0;
  double max_offset_cm = 0.0;

  /** How it ended, and whether it was ever Faulted. */
  State final_state = State::OFF;
  Status final_status = Status::OFF;
  bool ever_faulted = false;
  /** The largest offset left at the end (cm): exactly 0 after a release. */
  double final_max_offset_cm = 0.0;

  std::vector<Sample> trace;
};

/** Run Robot over Ground. Deterministic: the same arguments give the same
 *  result bit for bit. */
Result run(const Robot &robot, GroundRef ground, const Options &options);
} // namespace rammp::level::sim
