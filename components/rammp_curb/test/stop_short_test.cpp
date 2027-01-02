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
  // An edge just behind the last wheels, which the robot drives away from.
  for (double behind = 0.05; behind < 9.0; behind += 0.35) {
    for (const double lower : {-30.0, 15.0}) {
      none(text("%+.0f cm, %.2f cm behind the last wheels", lower, behind),
           step_in_way(in, [behind, lower](const Vec2d &p, double &z) {
             z = p.x() < -45.0 - behind ? lower : 0.0;
             return true;
           }));
    }
  }
  // A tyre that hangs over an edge beside it: what it stands on is no step up from what is below it,
  // for a robot that drives away from it or along it; a step up from there is one.
  for (const double deg : {0.0, -12.0}) {
    const StepInWayInput over = robot_at(Vec2d{}, deg);
    const double edge = xy(over.wheels[5].centre).y() + 1.0; // (the rear right one's centre: 1 cm)
    const auto beside = [edge](double higher) {
      return [edge, higher](const Vec2d &p, double &z) {
        z = p.y() > edge ? -25.0 : p.x() > 60.0 ? higher : 0.0;
        return true;
      };
    };
    none(text("a rear tyre over an edge beside it, %.0f deg from along it", deg),
         step_in_way(over, beside(0.0)));
    const StepInWay up = step_in_way(over, beside(12.0));
    check(text("... and a step up before it: %+.1f cm", up.height_cm),
          up.found && abs(up.height_cm - 12.0) < 0.1);
  }
  // One that touches something higher beside it: what is ahead of it is seen all the same.
  for (const double higher : {10.0, 100.0}) {
    const auto beside = [&](double ahead) {
      return [ahead, higher](const Vec2d &p, double &z) {
        z = p.y() > 29.6 ? higher : p.x() > 100.0 && p.y() > 20.0 ? ahead : 0.0;
        return true;
      };
    };
    for (const double ahead : {-26.0, 8.0}) {
      const StepInWay got = step_in_way(in, beside(ahead));
      check(text("%.0f cm beside a tyre, a step of %+.0f cm ahead: %+.1f at %.1f cm", higher, ahead,
                 got.height_cm, got.ahead_cm),
            got.found && abs(got.ahead_cm - 55.0) < 0.2 && abs(got.height_cm - ahead) < 0.1);
    }
  }
  // The front wheels up on it or down it already, it is ahead of the next ones; and past them too, of
  // the last.
  ahead_is("the front wheels past it", step_in_way(in, step_up_at(40.0, 15.0)), 40.0, 15.0);
  ahead_is("... and the middle ones", step_in_way(in, step_up_at(-11.0, -15.0)), 34.0, -15.0);
  none("all of them past it", step_in_way(in, step_up_at(-55.0, -15.0)));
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
  // A rail across of 3 cm, thinner than the samples far on are apart: seen from 60 cm at the latest.
  for (double at = 50.0; at < 104.0; at += 0.7) {
    const auto rail = [at](const Vec2d &p, double &z) {
      z = p.x() > at && p.x() < at + 3.0 ? 8.0 : 0.0;
      return true;
    };
    check(text("a rail %.1f cm ahead", at - 45.0), step_in_way(in, rail).found);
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
  check(text("... in %d looks", looked), looked < 3700);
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

// Catches: a robot that backs, its heading given the other way round, looked along from the wrong wheels.
TEST_CASE("Curb.StopShort.Behind") {
  for (const double height : {-25.0, -4.0, 4.0, 15.0}) {
    for (const double deg : {-50.0, 0.0, 20.0}) {
      const Vec2d normal(-cos(deg_to_rad(deg)), sin(deg_to_rad(deg)));
      const auto ground = [=](const Vec2d &p, double &z) {
        z = dot(p, normal) > 90.0 ? height : 0.0;
        return true;
      };
      StepInWayInput in = robot_at(Vec2d{}, 0.0);
      in.wheels[0].radius_cm = in.wheels[1].radius_cm = 14.0f; // (its front ones)
      in.range_cm = 200.0f;
      none(text("%+.0f cm behind it, %.0f deg off square: looked ahead", height, deg),
           step_in_way(in, ground));
      in.heading = in.heading * -1.0;
      const StepInWay got = step_in_way(in, ground);
      double first = 1.0e9, last = 0.0;
      for (const TerrainWheel &w : in.wheels) {
        for (const double side : {-0.5, 0.0, 0.5}) {
          const Vec2d p = xy(w.centre) + Vec2d(0.0, side * w.tyre_width_cm);
          const double ahead = (90.0 - dot(p, normal)) / -normal.x();
          first = min(first, ahead);
          last = max(last, ahead);
        }
      }
      ahead_is("... and behind", got, first, height);
      check(text("... from its rear wheels: a tyre %.0f cm ahead", got.tyre_cm),
            got.tyre_cm == 10.0f);
      const double over = way_over(in, ground);
      check(text("... all of it over after %.1f cm (%.1f)", over, last), abs(over - last) < 1.0);
    }
  }
}

// Catches: a robot that turns on the spot, or slides to one side, and takes a wheel over an edge beside
// it unseen; one kept from turning with room to turn; a curb to be crossed taken for what is in the way.
TEST_CASE("Curb.StopShort.Beside") {
  const StepInWayInput at = [] {
    StepInWayInput in = robot_at(Vec2d(0.0, 0.0), 0.0);
    in.range_cm = 8.0f;
    return in;
  }();
  const double rim = length(Vec2d(45.0, 27.0));
  for (const double up : {-15.0, 15.0}) {
    // An edge alongside, to the left (y above 0), so far from the front wheel's middle.
    for (const double gap : {2.0, 6.0, 16.0, 30.0}) {
      const auto ground = [&](const Vec2d &p, double &z) {
        z = p.y() > 27.0 + gap ? up : 0.0;
        return true;
      };
      const StepInWay left = step_beside(at, Vec2d{}, 1.0, Vec2d{}, ground);
      const StepInWay right = step_beside(at, Vec2d{}, -1.0, Vec2d{}, ground);
      // Turning left the front left wheel goes that way at 45 in 52.5, and its tyre's side, or its
      // front, is there before it.
      check(text("%+.0f cm %.0f cm to the left, turning left: %d (%.1f cm)", up, gap, left.found,
                 left.ahead_cm),
            left.found == (gap < 12.0) &&
                (!left.found || abs(left.ahead_cm - gap * rim / 45.0) < 1.0));
      // Turning right it is the rear left one.
      check(text("... turning right: %d (%.1f cm)", right.found, right.ahead_cm),
            right.found == left.found && abs(right.ahead_cm - left.ahead_cm) < 0.1);
      check("... sliding there",
            step_beside(at, Vec2d{}, 0.0, Vec2d(0.0, 1.0), ground).found == (gap < 12.0));
      check("... and the other way",
            !step_beside(at, Vec2d{}, 0.0, Vec2d(0.0, -1.0), ground).found);
    }
  }
  check("nothing beside it", !step_beside(at, Vec2d{}, 1.0, Vec2d{}, [](const Vec2d &, double &z) {
                                z = 0.0;
                                return true;
                              }).found);
  {
    // A lip in the way of the front wheel, and a drop further off in that of the rear one.
    StepInWayInput down = at;
    down.range_cm = 40.0f;
    const auto both = [](const Vec2d &p, double &z) {
      z = p.x() > 0.0 && p.y() < -32.0 ? 5.0 : p.x() < 0.0 && p.y() > 36.0 ? -20.0 : 0.0;
      return true;
    };
    const StepInWay near = step_beside(down, Vec2d{}, -1.0, Vec2d{}, both);
    check("the lip first", near.found && near.height_cm > 0.0f);
    down.drops_only = true;
    const StepInWay drop = step_beside(down, Vec2d{}, -1.0, Vec2d{}, both);
    check(text("asked for drops alone, the drop (%+.1f cm)", drop.height_cm),
          drop.found && abs(drop.height_cm + 20.0) < 0.1);
    none("... and a lip is none",
         step_beside(down, Vec2d{}, -1.0, Vec2d{}, [](const Vec2d &p, double &z) {
           z = p.y() < -32.0 && p.y() > -36.0 ? 5.0 : 0.0;
           return true;
         }));
  }
  // A rail over an edge, or a board along it: what is behind it is seen, whichever is looked for.
  for (const double high : {3.5, 10.0, 35.0, 50.0, 90.0}) {
    for (const double behind : {-26.0, -5.0, 0.0}) {
      for (const bool view : {true, false}) {
        const auto ground = [=](const Vec2d &p, double &z) {
          z = p.y() < 32.0 ? 0.0 : p.y() < 35.0 ? high : behind;
          return view || z >= 0.0;
        };
        StepInWayInput down = at;
        down.range_cm = 12.0f;
        down.drops_only = true;
        for (const bool turned : {true, false}) {
          const StepInWay got = turned ? step_beside(down, Vec2d{}, 1.0, Vec2d{}, ground)
                                       : step_beside(down, Vec2d{}, 0.0, Vec2d(0.0, 1.0), ground);
          check(text("%.1f cm high, %.0f cm behind it%s, %s: %s (%+.1f cm %.1f ahead)", high,
                     behind, view ? "" : ", out of view", turned ? "turned" : "slid",
                     got.found ? "found" : "none", got.height_cm, got.ahead_cm),
                got.found == (behind < 0.0) &&
                    (!got.found || (view ? abs(got.height_cm - behind) < 0.1 : got.out_of_view)) &&
                    (!got.found || (got.ahead_cm > 4.9 && got.ahead_cm < 11.0)));
        }
      }
    }
  }
  // A bump, square, bevelled or round, on level ground: not a drop behind it.
  for (const double high : {6.0, 8.0, 12.0}) {
    for (int shape = 0; shape < 3; ++shape) {
      for (double off = 6.0; off < 14.0; off += 0.7) {
        const auto ground = [=](const Vec2d &p, double &z) {
          const double in = min(p.y() - 27.0 - off, 27.0 + off + 2.0 * high - p.y());
          const double from_top = high - in;
          z = in <= 0.0    ? 0.0
              : shape == 0 ? high
              : shape == 1 ? min(high, 1.3 * in)
                           : sqrt(max(0.0, high * high - from_top * from_top));
          return true;
        };
        StepInWayInput down = at;
        down.range_cm = 40.0f;
        down.drops_only = true;
        none(text("a bump %.0f cm high (%d), %.1f cm beside it, turned", high, shape, off),
             step_beside(down, Vec2d{}, 1.0, Vec2d{}, ground));
        none("... and slid", step_beside(down, Vec2d{}, 0.0, Vec2d(0.0, 1.0), ground));
      }
    }
  }
  // The front wheels under a table, seen from above: its end is no drop. One that a rear wheel comes to is
  // seen.
  for (const double end : {20.0, 40.0}) {
    for (const bool drops : {false, true}) {
      for (const double drop : {0.0, -20.0}) {
        const auto table = [=](const Vec2d &p, double &z) {
          z = p.x() > end ? 75.0 : p.y() > 33.0 && p.x() < 0.0 ? drop : 0.0;
          return true;
        };
        StepInWayInput under = at;
        under.range_cm = 30.0f;
        under.drops_only = drops;
        for (const double turn : {1.0, -1.0}) {
          check(text("under a table to %.0f cm, turned %+.0f, a %.0f cm drop beside it", end, turn,
                     drop),
                step_beside(under, Vec2d{}, turn, Vec2d{}, table).found ==
                    (drop < 0.0 && turn < 0.0));
        }
      }
    }
  }
  check("no way to go", !step_beside(at, Vec2d{}, 0.0, Vec2d{}, step_up_at(50.0, 15.0)).found);

  // A curb to be crossed, 20 deg off square, with a block in the way of it or without.
  StepInWayInput to = robot_at(Vec2d(10.0, -20.0), 15.0);
  to.until_normal = Vec2d(cos(deg_to_rad(35.0)), sin(deg_to_rad(35.0)));
  to.until_cm = 130.0f;
  for (const double before : {0.0, 12.0, 30.0}) {
    const StepInWay got = step_in_way(to, [&](const Vec2d &p, double &z) {
      const double d = dot(p - to.origin, to.until_normal) - to.until_cm;
      z = d > 0.0 ? 12.0 : d > -before && d < -before + 4.0 ? 7.0 : 0.0;
      return true;
    });
    if (before > 0.0) {
      check(text("a block %.0f cm before the curb (%+.0f cm)", before, got.height_cm),
            got.found && abs(got.height_cm - 7.0) < 0.1);
    } else {
      none("the curb itself", got);
    }
  }
}

// Catches: a robot with a wheel over an edge already that is let turn it further out, or is kept from
// turning it back; one that carries a wheel above level ground taken for it; and a curb not seen from under
// wheels that are carried.
TEST_CASE("Curb.StopShort.Hangs") {
  // The rear right wheel's centre 2 cm over an edge beside the robot, hanging as high as the others
  // stand.
  for (const double lower : {-26.0, -6.0}) {
    for (const bool view : {true, false}) {
      const auto ground = [lower, view](const Vec2d &p, double &z) {
        const bool over = p.y() > (p.x() < 0.0 ? 25.0 : 60.0);
        z = over ? lower : 0.0;
        return view || !over;
      };
      StepInWayInput in = robot_at(Vec2d{}, 0.0);
      in.wheels.erase(in.wheels.begin() + 2, in.wheels.begin() + 4); // (no middle ones)
      in.range_cm = 8.0f;
      for (const bool drops : {false, true}) {
        in.drops_only = drops;
        // Turned left, its rear swings out to the right.
        const StepInWay out = step_beside(in, Vec2d{}, -1.0, Vec2d{}, ground);
        check(text("%.0f cm%s: turned further out", lower, view ? "" : ", out of view"),
              out.found && (view ? abs(out.height_cm - lower) < 0.1 : out.out_of_view));
        none("... and back", step_beside(in, Vec2d{}, 1.0, Vec2d{}, ground));
        check("... slid further out", step_beside(in, Vec2d{}, 0.0, Vec2d(0.0, 1.0), ground).found);
        none("... and back", step_beside(in, Vec2d{}, 0.0, Vec2d(0.0, -1.0), ground));
      }
    }
  }
  // It has sagged over the edge: it may be turned back all the same.
  for (const double sag : {2.0, 4.0, 6.0}) {
    StepInWayInput in = robot_at(Vec2d{}, 0.0);
    in.wheels.erase(in.wheels.begin() + 2, in.wheels.begin() + 4);
    in.wheels.back().centre.z(10.0 - sag);
    in.range_cm = 8.0f;
    const auto ground = [](const Vec2d &p, double &z) {
      z = p.y() > (p.x() < 0.0 ? 25.0 : 60.0) ? -20.0 : 0.0;
      return true;
    };
    for (const bool drops : {false, true}) {
      in.drops_only = drops;
      check(text("sagged %.0f cm, turned further out", sag),
            step_beside(in, Vec2d{}, -1.0, Vec2d{}, ground).found);
      none("... and back", step_beside(in, Vec2d{}, 1.0, Vec2d{}, ground));
      none("... and slid back", step_beside(in, Vec2d{}, 0.0, Vec2d(0.0, -1.0), ground));
    }
  }
  // The crest of a ramp, the wheels beyond it in the air: no edge.
  {
    StepInWayInput in = robot_at(Vec2d{}, 0.0);
    in.range_cm = 15.0f;
    const auto crest = [](const Vec2d &p, double &z) {
      z = -max(0.0, p.x()) * tan(deg_to_rad(10.0));
      return true;
    };
    none("over a crest, turned left", step_beside(in, Vec2d{}, -1.0, Vec2d{}, crest));
    none("... and right", step_beside(in, Vec2d{}, 1.0, Vec2d{}, crest));
    in.range_cm = 150.0f;
    none("... and ahead", step_in_way(in, crest));
    const StepInWay drop = step_in_way(in, [&](const Vec2d &p, double &z) {
      crest(p, z);
      z -= p.x() > 110.0 ? 20.0 : 0.0;
      return true;
    });
    check(
        text("... and a drop further on, %.1f cm ahead (%+.1f cm)", drop.ahead_cm, drop.height_cm),
        drop.found && abs(drop.ahead_cm - 65.0) < 0.2 && abs(drop.height_cm + 20.5) < 0.7);
  }
  // A wheel carried 6 cm above level ground.
  StepInWayInput in = robot_at(Vec2d{}, 0.0);
  in.wheels[5].centre.z(16.0);
  in.range_cm = 30.0f;
  const auto level = step_up_at(500.0, 0.0);
  none("a wheel carried over level ground, turned", step_beside(in, Vec2d{}, 1.0, Vec2d{}, level));
  none("... and ahead", step_in_way(in, level));

  // The front wheels carried 12 cm above the road, as it slopes or not: a curb up is in their way all the
  // same, as far off as it may be, and a drop too.
  for (const double deg : {-5.0, 0.0, 5.0}) {
    const double slope = tan(deg_to_rad(deg));
    for (const double height : {4.5, 8.0, 14.0, -8.0}) {
      for (double ahead = 1.0; ahead < 70.0; ahead += 2.3) {
        StepInWayInput carried = robot_at(Vec2d{}, 0.0);
        for (TerrainWheel &w : carried.wheels) {
          w.centre.z(w.centre.x() * slope + w.radius_cm + (w.front ? 12.0 : 0.0));
        }
        const StepInWay got = step_in_way(carried, [&](const Vec2d &p, double &z) {
          z = p.x() * slope + (p.x() > 45.0 + ahead ? height : 0.0);
          return true;
        });
        check(text("the front wheels carried, %.0f deg, %+.1f cm %.1f cm ahead: %+.1f at %.1f", deg,
                   height, ahead, got.height_cm, got.ahead_cm),
              got.found && abs(got.ahead_cm - ahead) < 0.2);
      }
    }
  }

  // Down a slope, the front wheels carried above it: the road behind them comes up to them, and a curb
  // beside them is higher yet. That is no edge they hang over: the curb is in their way.
  for (const double deg : {5.0, 8.5}) {
    const double slope = -tan(deg_to_rad(deg));
    for (const double lift : {3.5, 5.0, 7.0}) {
      StepInWayInput carried = robot_at(Vec2d{}, 0.0);
      for (TerrainWheel &w : carried.wheels) {
        w.centre.z(w.centre.x() * slope + w.radius_cm + (w.front ? lift : 0.0));
      }
      carried.range_cm = 12.0f;
      for (const double turn : {1.0, -1.0}) {
        const StepInWay got =
            step_beside(carried, Vec2d{}, turn, Vec2d{}, [&](const Vec2d &p, double &z) {
              z = p.x() * slope + (turn * p.y() > 32.0 && p.x() > 0.0 ? 12.0 : 0.0);
              return true;
            });
        check(text("down %.1f deg, carried %.1f cm, turned to a curb beside it: %s, %+.1f cm", deg,
                   lift, got.found ? "found" : "none", got.height_cm),
              got.found && abs(got.height_cm - 12.0) < 1.5);
      }
    }
  }
}

// Catches: driving on over an edge met at an angle taken to be done with some of the wheels not over it
// yet; or to go on over the next curb.
TEST_CASE("Curb.StopShort.WayOver") {
  // (The wheels' centres are 45 cm ahead of and behind the middle and 27 cm to its sides, their tyres
  // 3 cm more.)
  const auto edge_at = [](double at, double deg, double height) {
    const Vec2d normal(cos(deg_to_rad(deg)), sin(deg_to_rad(deg)));
    return [at, normal, height](const Vec2d &p, double &z) {
      z = dot(p, normal) - at * normal.x() < 0.0 ? 0.0 : height;
      return true;
    };
  };
  StepInWayInput in = robot_at(Vec2d{}, 0.0);
  in.range_cm = 300.0f;
  for (const double deg : {0.0, 20.0, -45.0, 60.0, -70.0}) {
    for (const double height : {-20.0, 8.0}) {
      // To where the far side's rear tyre is over it.
      const double want = 150.0 + 45.0 + 30.0 * tan(deg_to_rad(abs(deg)));
      const double got = way_over(in, edge_at(150.0, deg, height));
      check(text("%+.0f cm, %.0f deg off square: %.1f cm (%.1f)", height, deg, got, want),
            abs(got - want) < 6.0);
    }
  }
  // Two wheels over it, and the next curb ahead of those.
  for (const double deg : {0.0, 30.0}) {
    const auto first = edge_at(20.0, deg, 15.0), second = edge_at(190.0, deg, -15.0);
    const double want = 20.0 + 45.0 + 30.0 * tan(deg_to_rad(deg));
    const double got = way_over(in, [&](const Vec2d &p, double &z) {
      double more = 0.0;
      first(p, z);
      second(p, more);
      z += more;
      return true;
    });
    check(text("one astride, another ahead, %.0f deg: %.1f cm (%.1f)", deg, got, want),
          abs(got - want) < 6.0);
  }
  // On one side only, it is over once that side is.
  const double one = way_over(in, [](const Vec2d &p, double &z) {
    z = p.y() > 10.0 && p.x() > 120.0 ? -12.0 : 0.0;
    return true;
  });
  check(text("on one side: %.1f cm", one), abs(one - 165.0) < 3.0);
  check_equal("nothing there", way_over(in, step_up_at(500.0, 15.0)), 0.0);
  check_equal("no heading", way_over(StepInWayInput{}, step_up_at(90.0, 15.0)), 0.0);
}

// Catches: what is in the way of one wheel, seen from another; a joint the robot happens to stand on,
// or that runs along its way, taken for a step; a drop onto ground that rises again, or behind a
// post, not seen; a height that is no number.
TEST_CASE("Curb.StopShort.OneWheel") {
  // The front wheels further in than the driven ones, 30 cm behind them (RAMMP Gen1's).
  StepInWayInput in;
  for (const double side : {-1.0, 1.0}) {
    for (const Vec2d &p : {Vec2d(75.0, 16.0), Vec2d(45.0, 28.0), Vec2d(-25.0, 11.0)}) {
      TerrainWheel w;
      w.radius_cm = p.x() == 45.0 ? 16.0f : 10.0f;
      w.tyre_width_cm = 6.0f;
      w.front = p.x() > 70.0;
      w.centre = Vec3d(p.x(), side * p.y(), w.radius_cm);
      in.wheels.push_back(w);
    }
  }
  const StepInWay pit = step_in_way(in, [](const Vec2d &p, double &z) {
    z = p.x() > 67.0 && p.x() < 117.0 && p.y() > 22.0 ? -20.0 : 0.0;
    return true;
  });
  ahead_is("a pit beside the front wheel, in the driven one's way", pit, 22.0, -20.0);
  check_equal("... that one's", static_cast<double>(pit.tyre_cm), 16.0);
  const StepInWay block = step_in_way(in, [](const Vec2d &p, double &z) {
    z = p.x() > 20.0 && p.x() < 30.0 && abs(p.y()) < 10.0 ? 8.0 : 0.0;
    return true;
  });
  ahead_is("a block that the front wheels went astride of", block, 45.0, 8.0);
  // The two as far ahead: the tyre that is nearer counts.
  const StepInWay both = step_in_way(in, [](const Vec2d &p, double &z) {
    z = p.x() > 75.0 + (abs(p.y()) < 22.0 ? 33.0 : 6.0) ? 15.0 : 0.0;
    return true;
  });
  ahead_is("a corner: the driven wheels' part of it", both, 36.0, 15.0);
  check_equal("... nearer to their tyres", static_cast<double>(both.tyre_cm), 16.0);

  const StepInWayInput at = robot_at(Vec2d(0.0, 0.0), 0.0);
  // Right across under the front wheels' centres, behind them or ahead; and along the way.
  for (const double width : {0.4, 1.0, 2.0, 4.0}) {
    for (double from = 35.0; from < 60.0; from += 0.7) {
      none(text("a joint of %.1f cm from %.1f cm", width, from),
           step_in_way(at, [&](const Vec2d &p, double &z) {
             z = p.x() > from && p.x() < from + width ? -4.0 : 0.0;
             return true;
           }));
    }
    for (double deg = -12.0; deg <= 12.0; deg += 3.0) {
      for (double off = 22.0; off < 32.0; off += 0.6) {
        none(text("one of %.1f cm along the way, %.0f deg round, at %.1f cm", width, deg, off),
             step_in_way(at, [&](const Vec2d &p, double &z) {
               const double d =
                   (p.y() - off) * cos(deg_to_rad(deg)) - (p.x() - 45.0) * sin(deg_to_rad(deg));
               z = d > 0.0 && d < width ? -4.0 : 0.0;
               return true;
             }));
      }
    }
  }
  // Ground that rises again past the edge; and a gutter at the foot of it.
  for (const double deg : {0.0, 10.0, 20.0}) {
    const StepInWay got = step_in_way(at, [deg](const Vec2d &p, double &z) {
      z = p.x() < 100.0 ? 0.0 : -8.0 + (p.x() - 100.0) * tan(deg_to_rad(deg));
      return true;
    });
    check(text("a drop of 8 cm onto %.0f deg (%.1f cm ahead, %.1f cm)", deg, got.ahead_cm,
               got.height_cm),
          got.found && abs(got.ahead_cm - 55.0) < 0.2 && got.height_cm < -7.0);
  }
  for (const double width : {2.0, 4.0, 6.0}) {
    const StepInWay got = step_in_way(at, [width](const Vec2d &p, double &z) {
      z = p.x() < 100.0 ? 0.0 : p.x() < 100.0 + width ? -60.0 : -15.0;
      return true;
    });
    check(text("a gutter %.0f cm wide at its foot (%.1f cm ahead)", width, got.ahead_cm),
          got.found && abs(got.ahead_cm - 55.0) < 0.2);
  }
  // Behind a leg, or a bar across; but a wall hides what is behind it.
  for (const double thick : {2.0, 12.0}) {
    for (const double down : {15.0, 1000.0}) {
      const StepInWay got = step_in_way(at, [&](const Vec2d &p, double &z) {
        z = p.x() < 70.0 ? 0.0 : p.x() < 70.0 + thick ? 90.0 : p.x() < 110.0 ? 0.0 : -down;
        return down < 100.0 || p.x() < 110.0;
      });
      check(text("a drop behind something %.0f cm thick (%.1f cm ahead)", thick, got.ahead_cm),
            got.found && abs(got.ahead_cm - 65.0) < 0.2 && got.out_of_view == (down > 100.0));
    }
    const StepInWay foot = step_in_way(at, [&](const Vec2d &p, double &z) {
      z = p.x() < 70.0 ? 0.0 : p.x() < 70.0 + thick ? 90.0 : -15.0;
      return true;
    });
    check(text("... or at its foot (%.1f cm ahead)", foot.ahead_cm),
          foot.found && foot.ahead_cm > 24.0 && foot.ahead_cm <= 25.0 + thick + 0.2);
    for (const double slope : {-12.0, 12.0}) {
      const StepInWay level = step_in_way(at, [&](const Vec2d &p, double &z) {
        z = (p.x() > 70.0 && p.x() < 70.0 + thick ? 90.0 : 0.0) + p.x() * tan(deg_to_rad(slope));
        return true;
      });
      none(text("... nor the slope of %.0f deg behind it", slope), level);
      check("... and nothing hidden", !level.hidden);
    }
  }
  const StepInWay wall = step_in_way(at, [](const Vec2d &p, double &z) {
    z = p.x() < 70.0 ? 0.0 : p.x() < 100.0 ? 90.0 : -15.0;
    return true;
  });
  none("a wall 30 cm thick", wall);
  check("... which hides what is behind it", wall.hidden);
  check("nothing is hidden on open ground", !step_in_way(at, [](const Vec2d &, double &z) {
                                               z = 0.0;
                                               return true;
                                             }).hidden);
  const double nothing = nan_reading<double>();
  ahead_is("no number for a height: no ground",
           step_in_way(at,
                       [nothing](const Vec2d &p, double &z) {
                         z = p.x() < 100.0 ? 0.0 : nothing;
                         return true;
                       }),
           55.0, 0.0);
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
  state_is("let go", r.hold(0.0, 0.35), StopShortState::STOPPED);
  state_is("a short push", r.hold(1.0, 0.8), StopShortState::STOPPED);
  state_is("let go, and another", (r.hold(0.0, 0.35), r.hold(1.0, 0.8)), StopShortState::STOPPED);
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
  r.hold(0.0, 0.35);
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
  quick.hold(0.0, 0.35, 80.0);
  state_is("let go and pushed while it still brakes", quick.hold(1.0, 1.2, 20.0),
           StopShortState::STOPPED);
  state_is("... and held on: none of that push counts", quick.hold(1.0, 3.0),
           StopShortState::STOPPED);
  quick.hold(0.0, 0.35);
  state_is("a second from there", quick.hold(1.0, 1.05), StopShortState::OVERRIDDEN);
  // One reading of no speed is not standing.
  Rider blind;
  blind.stop.stop();
  blind.hold(0.0, 0.35, 60.0);
  blind.hold(0.0, 0.02, 0.0);
  state_is("a reading missed on the way", blind.hold(1.0, 1.2, 60.0), StopShortState::STOPPED);
}

// Catches: a hand that wavers taken for one that lets go, both ways round; a turn on the spot, or
// another try at the curb from a little further back or better square to it, taken for the word to
// drive on.
TEST_CASE("Curb.StopShort.Hand") {
  // Held all along but for a tick, or a few: that is no letting go.
  for (const double dip : {0.1, 0.0, -0.3}) {
    for (const double seconds : {0.017, 0.1, 0.25}) {
      Rider r;
      r.stop.stop();
      r.hold(1.0, 0.3, 80.0);
      r.hold(dip, seconds, 60.0);
      r.hold(1.0, 0.5, 20.0);
      r.hold(1.0, 1.0);
      r.hold(dip, seconds);
      state_is(text("held forward, at %.1f for %.2f s twice", dip, seconds), r.hold(1.0, 5.0),
               StopShortState::STOPPED);
      r.hold(0.0, 0.4);
      r.hold(1.0, 0.4);
      r.hold(dip, seconds);
      if (seconds < r.stick.release_seconds) {
        state_is("... let go and held, wavering as much", r.hold(1.0, 0.65),
                 StopShortState::OVERRIDDEN);
      }
    }
  }
  // Let go just before the second is up, or aside: what the hand does next does not fill it.
  for (const double turn : {0.0, 1.0}) {
    Rider r;
    r.stop.stop();
    r.hold(1.0, 1.0);
    r.hold(0.0, 0.4);
    r.hold(1.0, 0.95);
    r.tick.turn = turn;
    state_is(text("held for 0.95 s, then at 0 forward, %.0f to the side", turn),
             r.hold(0.3 * turn, 2.0), StopShortState::STOPPED);
  }
  // A tick as long as letting go takes, the stick at 0 in it: that is one reading. Nor does one tick of a
  // push last a second.
  {
    Rider r;
    r.stop.stop();
    r.hold(1.0, 1.0);
    r.tick.dt = 0.5;
    r.tick.forward = 0.0;
    r.stop.step(r.spec, r.stick, r.tick);
    state_is("at 0 for one long tick", r.hold(1.0, 3.0), StopShortState::STOPPED);
    r.hold(0.0, 0.4);
    r.tick.dt = 2.0;
    r.tick.forward = 1.0;
    r.stop.step(r.spec, r.stick, r.tick);
    state_is("let go, and forward for one tick of 2 s", r.stop.get_state(),
             StopShortState::STOPPED);
  }
  // To one side it turns the robot: no word to go forward.
  for (const double forward : {0.2, 0.3, 0.5}) {
    Rider r;
    r.stop.stop();
    r.hold(1.0, 1.0);
    r.hold(0.0, 0.4);
    r.tick.turn = 0.95;
    state_is(text("turning, %.1f forward", forward), r.hold(forward, 3.0), StopShortState::STOPPED);
    check_equal("... none of it counts", r.stop.get_held_seconds(), 0.0);
  }
  // Another try, from where it has been turned to or backed to: that asks for the curb to be crossed
  // from there. Refused again, the next push says to drive on.
  for (const double deg : {-8.0, 5.0, 30.0}) {
    Rider r;
    r.stop.stop();
    r.hold(1.0, 1.0);
    r.hold(0.0, 0.4);
    r.tick.heading = Vec2d(cos(deg_to_rad(deg)), sin(deg_to_rad(deg)));
    r.hold(0.0, 0.2);
    state_is(text("turned %.0f deg, and held forward", deg), r.hold(1.0, 3.0),
             StopShortState::STOPPED);
    r.hold(0.0, 0.4);
    state_is("... and once more", r.hold(1.0, 1.05), StopShortState::OVERRIDDEN);
  }
  {
    Rider r;
    r.stop.stop();
    r.hold(1.0, 1.0);
    r.hold(-0.5, 0.4, -20.0);
    r.hold(0.0, 0.2);
    state_is("backed 8 cm, and held forward", r.hold(1.0, 3.0), StopShortState::STOPPED);
    r.hold(0.0, 0.4);
    state_is("... and once more", r.hold(1.0, 1.05), StopShortState::OVERRIDDEN);
  }
  // Pulled back where it cannot go (something is behind it), and pushed forward straight from there: the
  // stick has not been let go. By way of the middle it has.
  for (const double back : {-0.3, -1.0}) {
    Rider r;
    r.stop.stop();
    r.hold(1.0, 1.0);
    r.hold(0.0, 0.4);
    r.hold(back, 0.6);
    state_is(text("pulled back at %.1f, and straight forward", back), r.hold(1.0, 3.0),
             StopShortState::STOPPED);
    r.hold(back, 0.6);
    r.hold(0.0, 0.2);
    state_is("... hardly in the middle", r.hold(1.0, 3.0), StopShortState::STOPPED);
    r.hold(back, 0.6);
    r.hold(0.0, 0.35);
    state_is("... let go, and then forward", r.hold(1.0, 1.05), StopShortState::OVERRIDDEN);
  }
  // Nor pulled back in the middle of the push that was to say it, for less time than letting go takes.
  for (const double seconds : {0.2, 0.25}) {
    Rider r;
    r.stop.stop();
    r.hold(1.0, 1.0);
    r.hold(0.0, 0.4);
    r.hold(1.0, 0.4);
    r.hold(-1.0, seconds);
    state_is(text("let go, pushed, pulled back for %.2f s and pushed", seconds), r.hold(1.0, 3.0),
             StopShortState::STOPPED);
    r.hold(0.0, 0.4);
    state_is("... let go, and then forward", r.hold(1.0, 1.05), StopShortState::OVERRIDDEN);
  }
  // The same place to within what a robot settles by.
  {
    Rider r;
    r.stop.stop();
    r.hold(1.0, 1.0);
    r.hold(0.0, 0.4);
    r.tick.at += Vec2d(-2.0, 1.0);
    r.tick.heading = Vec2d(cos(deg_to_rad(2.0)), sin(deg_to_rad(2.0)));
    state_is("settled by 2 cm and 2 deg", r.hold(1.0, 1.05), StopShortState::OVERRIDDEN);
  }
}

TEST_CASE("Curb.StopShort.Leave") {
  Rider r;
  r.stop.stop();
  r.hold(1.0, 1.0, 90.0); // (a long way to stop: it is where it comes to rest that counts)
  r.hold(1.0, 0.5);
  state_is("backed off 10 cm", r.hold(-0.5, 0.5, -20.0), StopShortState::STOPPED);
  state_is("backed off 14 cm: over", r.hold(-0.5, 0.2, -20.0), StopShortState::CLEAR);

  // Sliding on, down a slope, it is stopped all the same.
  r.stop.stop();
  r.hold(1.0, 0.5);
  state_is("slid on 20 cm", r.hold(0.0, 10.0, 2.0), StopShortState::STOPPED);
  state_is("backed 14 cm from there: over", r.hold(-0.5, 0.7, -20.0), StopShortState::CLEAR);

  // Pulled back as it is stopped, it goes through a stand in a tick or two, and is off: over all the same.
  r.stop.stop();
  r.hold(1.0, 0.1, 60.0);
  r.hold(-1.0, 0.1, 20.0);
  state_is("back at once, 6 cm", r.hold(-1.0, 0.1, -60.0), StopShortState::STOPPED);
  state_is("... and 15 cm: over", r.hold(-1.0, 0.15, -60.0), StopShortState::CLEAR);
  // So a push somewhere else is the first one there.
  r.stop.stop();
  r.hold(1.0, 0.1, 60.0);
  r.hold(-1.0, 0.15, -60.0);
  r.hold(0.0, 0.5);
  state_is("back at once 9 cm, let go, and held forward", r.hold(1.0, 3.0),
           StopShortState::STOPPED);
  r.stop.clear();

  r.stop.stop();
  r.hold(1.0, 0.5);
  r.tick.heading = Vec2d(cos(deg_to_rad(40.0)), sin(deg_to_rad(40.0)));
  state_is("turned 40 deg", r.hold(0.0, 0.1), StopShortState::STOPPED);
  // (There may be more of it that way.)
  r.tick.heading = Vec2d(cos(deg_to_rad(110.0)), sin(deg_to_rad(110.0)));
  state_is("turned 110 deg, not looked at", r.hold(0.0, 0.1), StopShortState::STOPPED);
  r.tick.at += Vec2d(-r.tick.heading.y(), r.tick.heading.x()) * 60.0;
  state_is("slid 60 cm along it", r.hold(0.0, 0.1), StopShortState::STOPPED);
  state_is("backed 14 cm from there: over", r.hold(-0.5, 0.7, -20.0), StopShortState::CLEAR);
  r.stop.stop();
  r.hold(1.0, 0.5);
  r.stop.clear();
  state_is("a look finds nothing that way", r.stop.get_state(), StopShortState::CLEAR);

  r.stop.stop();
  r.hold(0.0, 0.5);
  r.hold(1.0, 1.1);
  state_is("driven on", r.stop.get_state(), StopShortState::OVERRIDDEN);
  r.tick.heading = Vec2d(1.0, 0.0);
  state_is("driving on ends with the way it was given for", r.hold(1.0, 0.1),
           StopShortState::CLEAR);

  // A stick that gives no number has let go, and never holds.
  r.stop.stop();
  state_is("no number", r.hold(std::numeric_limits<double>::quiet_NaN(), 3.0),
           StopShortState::STOPPED);

  // Nor does a place, a heading or a speed that is no number end it, or keep it going for good.
  const double none = nan_reading<double>();
  const Vec2d at = r.tick.at;
  r.tick.at = Vec2d(none, 0.0);
  state_is("no place", r.hold(0.0, 0.1), StopShortState::STOPPED);
  r.tick.at = at;
  r.tick.heading = Vec2d{};
  state_is("no heading", r.hold(0.0, 0.1), StopShortState::STOPPED);
  r.tick.heading = Vec2d(1.0, 0.0);
  check("driven on", r.stop.drive_on());
  r.tick.at = Vec2d(none, 0.0);
  r.hold(1.0, 0.1);
  r.tick.at = at;
  state_is("driven on from no place: over all the same", r.hold(1.0, 8.0, 30.0),
           StopShortState::CLEAR);
  check("no speed: as much room as there is", stop_room(none, 200.0, 0.3, 0.3, 15.0) > 1000.0);
}
