// Tests for stopping short of a step that is not crossed.
//
// What is in the way (rammp::curb::step_in_way) on made-up ground: curbs up and down, met square
// and at an angle, on one side only, with no ground in view below; ramps, rough ground, gaps and
// walls, which are none. The room it takes to stop against a robot braked tick by tick. And the
// stop itself on made-up sticks: what ends it, and what does not.

#include <functional>
#include <limits>
#include <string>
#include <vector>

#include "check.hpp"

#include "rammp_curb/stop_short.hpp"
#include "rammp_curb/types.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/lists.hpp"
#include "rammp_support/text.hpp"

using namespace rammp;
using namespace rammp::test;
using namespace rammp::curb;

namespace {
using Ground = std::function<bool(const Vec2d &, double &)>;

/** Six wheels, the front ones 45 cm ahead of the middle, the tyres' outer edges 30 cm to either
 *  side. */
StepInWayInput robot_at(const Vec2d &origin, double heading_deg) {
  StepInWayInput in;
  in.origin = origin;
  in.heading = Vec2d(cos(deg_to_rad(heading_deg)), sin(deg_to_rad(heading_deg)));
  const Vec2d side(-in.heading.y(), in.heading.x());
  for (const double x : {45.0, 0.0, -45.0}) {
    for (const double y : {-27.0, 27.0}) {
      TerrainWheel w;
      w.radius_cm = 10.0f;
      w.tyre_width_cm = 6.0f;
      w.front = x > 0.0;
      const Vec2d p = origin + in.heading * x + side * y;
      w.centre = Vec3d(p.x(), p.y(), 10.0);
      in.wheels.push_back(w);
    }
  }
  return in;
}

/** Level ground, and from x = at on, height higher. */
Ground step_up_at(double at, double height) {
  return [at, height](const Vec2d &p, double &z) {
    z = p.x() < at ? 0.0 : height;
    return true;
  };
}

bool ahead_is(const std::string &what, const StepInWay &got, double ahead, double height) {
  return check(text("%s: %s %.1f cm ahead, %+.1f cm (%.1f and %+.1f)", what,
                    got.found ? "a step" : "no step", got.ahead_cm, got.height_cm, ahead, height),
               got.found && abs(got.ahead_cm - ahead) < 0.1 && abs(got.height_cm - height) < 0.1);
}

bool none(const std::string &what, const StepInWay &got) {
  return check(text("%s: nothing in the way (%s %.1f cm ahead, %+.1f cm)", what,
                    got.found ? "a step" : "none", got.ahead_cm, got.height_cm),
               !got.found);
}
} // namespace

TEST_CASE("Curb.StopShort.InTheWay") {
  const StepInWayInput in = robot_at(Vec2d{}, 0.0);
  // (The front wheels' centres are at x = 45.)
  for (const double at : {45.3, 62.0, 99.7, 130.0}) {
    for (const double height : {4.5, 12.0, 24.0, -4.5, -15.0, -80.0}) {
      ahead_is(text("%+.1f cm at %.1f", height, at), step_in_way(in, step_up_at(at, height)),
               at - 45.0, height);
    }
  }
  none("further off than it looks", step_in_way(in, step_up_at(45.0 + in.range_cm + 1.0, 15.0)));
  none("behind the front wheels", step_in_way(in, step_up_at(40.0, 15.0)));
  none("a doorsill of 2.5 cm", step_in_way(in, step_up_at(90.0, 2.5)));
  none("a wall", step_in_way(in, step_up_at(90.0, 200.0)));
  // A curb close before a wall is one: what rises from its top is another step. Its face may take a
  // few centimetres, and its top edge be round.
  for (const double top : {4.0, 6.0, 10.0}) {
    ahead_is(text("a curb %.0f cm wide before a wall", top),
             step_in_way(in,
                         [top](const Vec2d &p, double &z) {
                           z = p.x() < 90.0 ? 0.0 : p.x() < 90.0 + top ? 15.0 : 200.0;
                           return true;
                         }),
             45.0, 15.0);
  }
  for (const double over : {1.0, 3.0, 5.0}) {
    const auto ledge = [over](double height) {
      return [over, height](const Vec2d &p, double &z) {
        z = height * clamp((p.x() - 90.0) / over, 0.0, 1.0);
        return true;
      };
    };
    none(text("a ledge of 50 cm, its face %.0f cm", over), step_in_way(in, ledge(50.0)));
    ahead_is(text("one of 30 cm, its face %.0f cm", over), step_in_way(in, ledge(30.0)),
             45.0 + over * in.least_cm / 30.0, 30.0);
  }
  // However far it is told to look, 20 m are enough.
  StepInWayInput far = in;
  far.range_cm = 1e9f;
  int looked = 0;
  none("nothing in 20 m", step_in_way(far, [&looked](const Vec2d &, double &z) {
         ++looked;
         z = 0.0;
         return true;
       }));
  check(text("... in %d looks", looked), looked < 4200);
  // The edge of a hole: nothing in view below it.
  const StepInWay hole = step_in_way(in, [](const Vec2d &p, double &z) {
    z = 0.0;
    return p.x() < 90.0;
  });
  ahead_is("a drop out of view", hole, 45.0, 0.0);
  check("... said to be one", hole.out_of_view);

  // Met at an angle, the nearer side counts: its tyre's outer edge, 30 cm to one side.
  for (const double deg : {-35.0, 20.0, 60.0}) {
    const double c = cos(deg_to_rad(deg)), s = abs(sin(deg_to_rad(deg)));
    ahead_is(text("met %+.0f deg off square", deg),
             step_in_way(robot_at(Vec2d{}, deg), step_up_at(110.0, -20.0)),
             (110.0 - 30.0 * s) / c - 45.0, -20.0);
  }
  // Under one side only: a robot that drives along a curb, and a little towards it.
  ahead_is("one wheel's way",
           step_in_way(in,
                       [](const Vec2d &p, double &z) {
                         z = p.y() > 20.0 && p.x() > 100.0 ? -12.0 : 0.0;
                         return true;
                       }),
           55.0, -12.0);
  // Narrower than the robot, a tyre runs up on it all the same: between the tyres' outer edges, or
  // under one of them alone.
  for (const double from : {-28.5, 25.5}) {
    ahead_is(text("one from %.1f to 28.5 cm across", from),
             step_in_way(in,
                         [from](const Vec2d &p, double &z) {
                           z = p.x() > 100.0 && p.y() > from && p.y() < 28.5 ? 20.0 : 0.0;
                           return true;
                         }),
             55.0, 20.0);
  }
  none("one between the wheels", step_in_way(in, [](const Vec2d &p, double &z) {
         z = p.x() > 100.0 && abs(p.y()) < 22.0 ? 6.0 : 0.0;
         return true;
       }));
  none("a curb beside it", step_in_way(in, [](const Vec2d &p, double &z) {
         z = p.y() > 31.0 ? -12.0 : 0.0;
         return true;
       }));
}

TEST_CASE("Curb.StopShort.NotInTheWay") {
  const StepInWayInput in = robot_at(Vec2d{}, 0.0);
  // Ground that slopes, bends or is rough.
  for (const double deg : {-20.0, -8.0, 8.0, 20.0}) {
    none(text("a ramp of %+.0f deg", deg), step_in_way(in, [deg](const Vec2d &p, double &z) {
           z = max(0.0, p.x() - 80.0) * tan(deg_to_rad(deg));
           return true;
         }));
  }
  none("rough ground", step_in_way(in, [](const Vec2d &p, double &z) {
         z = 1.2 * sin(1.3 * p.x()) * cos(0.9 * p.y());
         return true;
       }));
  // A slot it rolls over, deep or with no bottom in view; twice as wide a wheel drops into it.
  for (const bool bottom : {true, false}) {
    const auto slot = [bottom](double width) {
      return [bottom, width](const Vec2d &p, double &z) {
        const bool in_it = p.x() > 90.0 && p.x() < 90.0 + width;
        z = in_it ? -30.0 : 0.0;
        return bottom || !in_it;
      };
    };
    none(text("a slot of 3 cm, %s", bottom ? "30 cm deep" : "no bottom"),
         step_in_way(in, slot(3.0)));
    check(text("one of 12 cm is in the way, %s", bottom ? "30 cm deep" : "no bottom"),
          step_in_way(in, slot(12.0)).found);
  }
  // A rail across, thinner than the samples are apart twice over: it stands there beside itself too.
  const auto rail = [](const Vec2d &p, double &z) {
    z = p.x() > 91.0 && p.x() < 94.0 ? 8.0 : 0.0;
    return true;
  };
  ahead_is("a rail", step_in_way(in, rail), 46.0, 8.0);
  // One reading that is off is nothing.
  int reads = 0;
  none("a glitch", step_in_way(in, [&reads](const Vec2d &, double &z) {
         z = ++reads == 20 ? 9.0 : 0.0;
         return true;
       }));
  // A wall does not hide the drop beside it.
  ahead_is(
      "a wall on one side, a drop on the other",
      step_in_way(in,
                  [](const Vec2d &p, double &z) {
                    z = p.x() < 80.0 ? 0.0 : p.y() < -10.0 ? 200.0 : p.x() < 95.0 ? 0.0 : -15.0;
                    return true;
                  }),
      50.0, -15.0);
  none("no heading", step_in_way(StepInWayInput{}, step_up_at(90.0, 15.0)));
}

TEST_CASE("Curb.StopShort.RoomToStop") {
  check_equal("at rest: what it stands short of it", stop_room(0.0, 200.0, 0.3, 0.3, 15.0), 15.0,
              1e-9);
  check_equal("backward: the same", stop_room(-80.0, 200.0, 0.3, 0.3, 15.0), 15.0, 1e-9);
  check_equal("hardly braked", stop_room(20.0, 0.5, 0.0, 0.0, 0.0), 400.0, 1e-9);
  check_equal("not braked at all: as at 1 cm/s^2", stop_room(20.0, -3.0, 0.0, 0.0, 0.0), 200.0,
              1e-9);
  // Looked for every 0.1 s, its wheels 0.1 s behind, braking eased in over 0.25 s: it stands no
  // nearer than asked, and not much further off.
  for (const double speed : {20.0, 60.0, 150.0}) {
    for (const double decel : {100.0, 250.0}) {
      for (const double phase : {0.0, 0.03, 0.07, 0.0999}) {
        const double dt = 1e-3, edge = 400.0;
        double x = speed * phase, v = speed, t = 0.0, next = 0.0, since = -1.0;
        while (v > 0.0 && t < 30.0) {
          if (since < 0.0 && t >= next) {
            next += 0.1;
            since = edge - x <= stop_room(v, decel, 0.25, 0.1 + 0.1, 15.0) ? 0.0 : -1.0;
          }
          if (since >= 0.0) {
            since += dt;
            v -= decel * clamp((since - 0.1) / 0.25, 0.0, 1.0) * dt;
          }
          x += max(0.0, v) * dt;
          t += dt;
        }
        const double left = edge - x;
        check(text("from %.0f cm/s at %.0f cm/s^2: %.1f cm short of it", speed, decel, left),
              left >= 14.9 && left <= 15.0 + 0.1 * speed + 2.0);
      }
    }
  }
}

namespace {
/** The stop driven on made-up ticks of 1/60 s. */
struct Rider {
  StopShort stop;
  StopShortSpec spec;
  StickSpec stick;
  StopShort::Tick tick;

  /** The stick held for so long, the robot going at speed the way it looks. */
  StopShortState hold(double forward, double seconds, double speed = 0.0) {
    tick.dt = 1.0 / 60.0;
    tick.forward = forward;
    tick.speed_cm_s = speed;
    for (int i = round_to_int(seconds / tick.dt); i > 0; --i) {
      tick.at += tick.heading * (speed * tick.dt);
      stop.step(spec, stick, tick);
    }
    return stop.get_state();
  }
};

bool state_is(const std::string &what, StopShortState got, StopShortState want) {
  static const char *names[] = {"clear", "stopped", "overridden"};
  return check_equal(what, std::string(names[static_cast<int>(got)]),
                     std::string(names[static_cast<int>(want)]));
}
} // namespace

TEST_CASE("Curb.StopShort.DriveOn") {
  Rider r;
  state_is("nothing said: clear", r.hold(1.0, 5.0, 100.0), StopShortState::CLEAR);
  check("nothing to drive on over", !r.stop.drive_on());
  r.stop.stop();
  // The push that brought it there, held for as long as it may be.
  state_is("braking", r.hold(1.0, 0.5, 60.0), StopShortState::STOPPED);
  state_is("still held forward: stopped", r.hold(1.0, 20.0), StopShortState::STOPPED);
  check_equal("... and none of it counts", r.stop.get_held_seconds(), 0.0);
  state_is("eased, not let go", r.hold(0.2, 1.0), StopShortState::STOPPED);
  state_is("... and pushed again", r.hold(1.0, 2.0), StopShortState::STOPPED);
  state_is("let go", r.hold(0.0, 0.2), StopShortState::STOPPED);
  state_is("a short push", r.hold(1.0, 0.8), StopShortState::STOPPED);
  state_is("let go, and another", (r.hold(0.0, 0.1), r.hold(1.0, 0.8)), StopShortState::STOPPED);
  state_is("held for a second: on", r.hold(1.0, 0.25), StopShortState::OVERRIDDEN);
  // Looks go on finding it.
  r.stop.stop();
  state_is("a look does not stop it again", r.stop.get_state(), StopShortState::OVERRIDDEN);
  r.stop.clear();
  state_is("on at 30 cm/s for 1.8 m", r.hold(1.0, 6.0, 30.0), StopShortState::OVERRIDDEN);
  state_is("over after 2 m", r.hold(1.0, 1.0, 30.0), StopShortState::CLEAR);
  r.stop.stop();
  state_is("... and the next one stops it", r.hold(1.0, 3.0), StopShortState::STOPPED);

  // Let go for a while on the way, it is over too; for a moment, not.
  r.hold(0.0, 0.1);
  state_is("on again", r.hold(1.0, 1.1), StopShortState::OVERRIDDEN);
  state_is("let go for 2 s", r.hold(0.0, 2.0), StopShortState::OVERRIDDEN);
  state_is("a push", r.hold(1.0, 0.5, 10.0), StopShortState::OVERRIDDEN);
  state_is("let go for 3.2 s", r.hold(0.0, 3.2), StopShortState::CLEAR);
  // A stick that gives no number is let go.
  r.stop.stop();
  r.hold(0.0, 0.3);
  check("driven on", r.stop.drive_on());
  state_is("no number for 2 s", r.hold(nan_reading<double>(), 2.0), StopShortState::OVERRIDDEN);
  state_is("... for 3.2 s", r.hold(nan_reading<double>(), 1.2), StopShortState::CLEAR);

  // By a button, at once.
  r.stop.stop();
  r.hold(1.0, 0.3);
  check("by a button", r.stop.drive_on());
  state_is("... at once", r.hold(1.0, 0.1), StopShortState::OVERRIDDEN);

  // Still braking, a quick hand does not get past it before it stands.
  Rider quick;
  quick.stop.stop();
  quick.hold(0.0, 0.05, 80.0);
  state_is("let go and pushed while it still brakes", quick.hold(1.0, 1.2, 20.0),
           StopShortState::STOPPED);
  state_is("a second from there", quick.hold(1.0, 1.05), StopShortState::OVERRIDDEN);
}

TEST_CASE("Curb.StopShort.Leave") {
  Rider r;
  r.stop.stop();
  r.hold(1.0, 1.0, 90.0); // (a long way to stop: it is where it comes to rest that counts)
  r.hold(1.0, 0.5);
  state_is("backed off 40 cm", r.hold(-0.5, 2.0, -20.0), StopShortState::STOPPED);
  state_is("backed off 60 cm: over", r.hold(-0.5, 1.0, -20.0), StopShortState::CLEAR);

  r.stop.stop();
  r.hold(1.0, 0.5);
  r.tick.heading = Vec2d(cos(deg_to_rad(40.0)), sin(deg_to_rad(40.0)));
  state_is("turned 40 deg", r.hold(0.0, 0.1), StopShortState::STOPPED);
  r.stop.clear();
  state_is("a look finds nothing that way", r.stop.get_state(), StopShortState::CLEAR);
  r.stop.stop();
  r.hold(0.0, 0.5);
  r.tick.heading = Vec2d(cos(deg_to_rad(110.0)), sin(deg_to_rad(110.0)));
  state_is("turned 70 deg from there: over", r.hold(0.0, 0.1), StopShortState::CLEAR);

  r.stop.stop();
  r.hold(0.0, 0.5);
  r.hold(1.0, 1.1);
  r.tick.heading = Vec2d(1.0, 0.0);
  state_is("driving on ends with the way it was given for", r.hold(1.0, 0.1),
           StopShortState::CLEAR);

  // A stick that gives no number has let go, and never holds.
  r.stop.stop();
  state_is("no number", r.hold(std::numeric_limits<double>::quiet_NaN(), 3.0),
           StopShortState::STOPPED);
}
