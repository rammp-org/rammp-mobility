// Tests for the rider's stick in a curb crossing.
//
// The stick read each tick on made-up input: forward only once pushed far enough within the forward
// sector, then forward through a brief waver, let go, sideways and back read at once out of
// forward, and how long it has been held back. And what that does to a crossing at each stage: go,
// pause or cancel -- and, once the rear wheels can touch down on the far surface, finishing in
// place (once out of forward for the confirm), held to the end. And the hand-back at Done: never
// with the stick pulled back, drive.forward made to come back to centre where the stick is held at
// all backward, and the stick's X paired as the mode handed back to pairs it.

#include <string>

#include "check.hpp"

#include "rammp_curb/stick.hpp"
#include "rammp_curb/types.hpp"
#include "rammp_support/lists.hpp"
#include "rammp_support/text.hpp"

using namespace rammp;
using namespace rammp::test;
using namespace rammp::curb;

namespace {
using rammp::curb::StickGate;
using rammp::curb::StickIntent;

constexpr double kStickDt = 1.0 / 60.0;

/** The gate held at (Forward, Turn, Strafe) for Seconds; its last reading. */
StickIntent stick_hold(StickGate &gate, const StickSpec &s, double forward, double turn,
                       double strafe, double seconds, bool at_rest = false) {
  StickIntent out = gate.get_intent();
  for (int i = round_to_int(seconds / kStickDt); i > 0; --i) {
    out = gate.step(s, forward, turn, strafe, kStickDt, false, at_rest);
  }
  return out;
}

bool stick_is(const std::string &what, StickIntent got, StickIntent want) {
  return check_equal(text("%s: reads %s", what, rammp::curb::stick_intent_name(got)),
                     std::string(rammp::curb::stick_intent_name(got)),
                     std::string(rammp::curb::stick_intent_name(want)));
}
} // namespace

TEST_CASE("Curb.Stick.Engage") {
  const StickSpec s;
  StickGate gate;
  stick_is("at rest", stick_hold(gate, s, 0.0, 0.0, 0.0, 0.2), StickIntent::LET_GO);
  // Forward, but under engage_fraction: not enough to go.
  stick_is("forward 0.2", stick_hold(gate, s, 0.2, 0.0, 0.0, 0.2), StickIntent::LET_GO);
  check_equal("no share asked under EngageFraction", gate.get_scale(), 0.0);
  // Past it: forward at once, at the share pushed.
  stick_is("forward 0.3", gate.step(s, 0.3, 0.0, 0.0, kStickDt), StickIntent::FORWARD);
  check_equal("the share asked is how far the stick is pushed", gate.get_scale(), 0.3);
  stick_is("forward 1.0", gate.step(s, 1.0, 0.0, 0.0, kStickDt), StickIntent::FORWARD);
  check_equal("full forward asks the plan's own speed", gate.get_scale(), 1.0);
  // Within the sector of straight ahead (30 deg): forward with a little turn
  // (about 22 deg round) or strafe.
  gate.reset();
  stick_is("forward with a little turn", gate.step(s, 0.5, 0.2, 0.0, kStickDt),
           StickIntent::FORWARD);
  gate.reset();
  stick_is("forward with a little strafe", gate.step(s, 0.5, 0.0, -0.2, kStickDt),
           StickIntent::FORWARD);
  // Too far round (about 39 deg): sideways, never forward.
  gate.reset();
  stick_is("forward and turning hard", stick_hold(gate, s, 0.5, 0.4, 0.0, 0.5),
           StickIntent::SIDEWAYS);
  // An engage_fraction under release_fraction is taken as release_fraction.
  StickSpec low;
  low.engage_fraction = 0.05f;
  low.release_fraction = 0.2f;
  gate.reset();
  stick_is("forward 0.1 against a release of 0.2", stick_hold(gate, low, 0.1, 0.0, 0.0, 0.2),
           StickIntent::LET_GO);
}

TEST_CASE("Curb.Stick.Release") {
  const StickSpec s;
  StickGate gate;
  stick_hold(gate, s, 0.6, 0.0, 0.0, 0.1);
  // Eased back to between release_fraction and engage_fraction: still forward,
  // at that share.
  stick_is("eased to 0.18", stick_hold(gate, s, 0.18, 0.0, 0.0, 1.0), StickIntent::FORWARD);
  check_equal("at the share it is held at", gate.get_scale(), 0.18);
  // A waver under release_seconds: forward throughout, at the share it had.
  stick_is("a 0.1 s waver to rest", stick_hold(gate, s, 0.0, 0.0, 0.0, 0.1), StickIntent::FORWARD);
  check_equal("the share kept through the waver", gate.get_scale(), 0.18);
  stick_is("back to 0.18 after the waver", gate.step(s, 0.18, 0.0, 0.0, kStickDt),
           StickIntent::FORWARD);
  // Let go for longer: let go once release_seconds have passed.
  stick_is("let go 0.1 s", stick_hold(gate, s, 0.0, 0.0, 0.0, 0.1), StickIntent::FORWARD);
  stick_is("let go 0.2 s", stick_hold(gate, s, 0.0, 0.0, 0.0, 0.1), StickIntent::LET_GO);
  check_equal("no share asked let go", gate.get_scale(), 0.0);
  // Forward, then swung round to the side: sideways once release_seconds have
  // passed.
  stick_hold(gate, s, 0.6, 0.0, 0.0, 0.1);
  stick_is("swung to the side 0.1 s", stick_hold(gate, s, 0.2, 0.6, 0.0, 0.1),
           StickIntent::FORWARD);
  stick_is("swung to the side 0.2 s", stick_hold(gate, s, 0.2, 0.6, 0.0, 0.1),
           StickIntent::SIDEWAYS);
  // Out of forward, what it reads changes at once.
  stick_is("to rest from sideways", gate.step(s, 0.05, 0.05, 0.0, kStickDt), StickIntent::LET_GO);
  stick_is("pulled back from rest", gate.step(s, -0.6, 0.0, 0.0, kStickDt), StickIntent::BACK);
}

TEST_CASE("Curb.Stick.Back") {
  const StickSpec s;
  StickGate gate;
  // Within the sector of straight back: back, its time counted without a
  // break.
  stick_is("pulled back", stick_hold(gate, s, -0.6, 0.0, 0.0, 0.5), StickIntent::BACK);
  check(text("held back 0.5 s (%.3f)", gate.get_back_seconds()),
        nearly_equal(gate.get_back_seconds(), 0.5, 0.02));
  stick_is("back and a little to the side", stick_hold(gate, s, -0.6, 0.2, 0.0, 0.25),
           StickIntent::BACK);
  check(text("still counting (%.3f)", gate.get_back_seconds()),
        nearly_equal(gate.get_back_seconds(), 0.75, 0.02));
  // Back and too far to the side (about 39 deg off straight back): sideways,
  // and the count starts afresh.
  stick_is("back and well to the side", gate.step(s, -0.5, 0.4, 0.0, kStickDt),
           StickIntent::SIDEWAYS);
  check_equal("the count broken", gate.get_back_seconds(), 0.0);
  stick_is("pulled back again", stick_hold(gate, s, -0.6, 0.0, 0.0, 0.2), StickIntent::BACK);
  check(text("counted afresh (%.3f)", gate.get_back_seconds()),
        nearly_equal(gate.get_back_seconds(), 0.2, 0.02));
  // Under release_fraction it is at rest, whichever way it points.
  stick_is("a little back", gate.step(s, -0.1, 0.0, 0.0, kStickDt), StickIntent::LET_GO);
  check_equal("not counted", gate.get_back_seconds(), 0.0);
  // Held forward, pulled back: back once release_seconds have passed, counted
  // from then.
  stick_hold(gate, s, 0.6, 0.0, 0.0, 0.1);
  stick_is("forward to back, 0.1 s", stick_hold(gate, s, -0.6, 0.0, 0.0, 0.1),
           StickIntent::FORWARD);
  stick_is("forward to back, 0.2 s", stick_hold(gate, s, -0.6, 0.0, 0.0, 0.1), StickIntent::BACK);
  check(text("counted from there (%.3f)", gate.get_back_seconds()), gate.get_back_seconds() < 0.1);
}

TEST_CASE("Curb.Stick.Seconds") {
  // How long the stick has read what it reads: what a cancel waits on before any leg has moved
  // (release_seconds), so that a stick on its way forward that passes off the axis does not cancel.
  const StickSpec s;
  StickGate gate;
  // From rest, one tick off the axis on the way forward: sideways, but only
  // for that tick.
  stick_is("on the way forward, off the axis", gate.step(s, 0.10, 0.12, 0.0, kStickDt),
           StickIntent::SIDEWAYS);
  check(text("read so for one tick (%.3f s)", gate.get_seconds()),
        gate.get_seconds() < s.release_seconds);
  stick_is("then forward", gate.step(s, 0.6, 0.1, 0.0, kStickDt), StickIntent::FORWARD);
  check(text("forward afresh (%.3f s)", gate.get_seconds()),
        nearly_equal(gate.get_seconds(), kStickDt, 1e-8));
  stick_hold(gate, s, 0.6, 0.1, 0.0, 0.5);
  check(text("forward for 0.5 s (%.3f)", gate.get_seconds()),
        nearly_equal(gate.get_seconds(), 0.5 + kStickDt, 0.02));
  // Pushed to the side and held: counted from the tick it reads so.
  gate.reset();
  stick_is("pushed to the side", stick_hold(gate, s, 0.0, 0.8, 0.0, 0.2), StickIntent::SIDEWAYS);
  check(text("read so for 0.2 s (%.3f)", gate.get_seconds()),
        nearly_equal(gate.get_seconds(), 0.2, 0.02));
  check_equal("not back", gate.get_back_seconds(), 0.0);
  // Swung round to the back: back, counted afresh.
  stick_is("swung back", gate.step(s, -0.8, 0.0, 0.0, kStickDt), StickIntent::BACK);
  check(text("back for a tick (%.3f)", gate.get_back_seconds()),
        nearly_equal(gate.get_back_seconds(), kStickDt, 1e-8));
}

namespace {
using rammp::curb::StickAction;
using rammp::curb::StickDecision;
using rammp::curb::StickStage;

const char *stick_action_name(StickAction action) {
  switch (action) {
  case StickAction::GO:
    return "go";
  case StickAction::CANCEL:
    return "cancel";
  case StickAction::FINISH_IN_PLACE:
    return "finish in place";
  default:
    return "pause";
  }
}

/**
 * The gate held at (Forward, Turn, Strafe) for Seconds, then what the stick does at
 * Stage; checked to be Want, its line to hold Says.
 */
StickDecision stick_decides(const std::string &what, StickGate &gate, const StickSpec &s,
                            double forward, double turn, double strafe, double seconds,
                            const StickStage &stage, StickAction want, const char *says = nullptr) {
  stick_hold(gate, s, forward, turn, strafe, seconds, stage.at_rest);
  const StickDecision d = rammp::curb::decide_stick(s, gate, stage);
  check_equal(text("%s: %s (%s)", what, stick_action_name(d.action), d.why),
              std::string(stick_action_name(d.action)), std::string(stick_action_name(want)));
  if (says) {
    check(text("%s: says '%s' (%s)", what, says, d.why), mentions(d.why, says));
  }
  return d;
}

StickStage stick_stage_of(bool legs_moved, bool crossing, bool levelled, bool at_rest) {
  StickStage out;
  out.legs_moved = legs_moved;
  out.crossing = crossing;
  out.levelled = levelled;
  out.at_rest = at_rest;
  return out;
}
} // namespace

TEST_CASE("Curb.Stick.Decide") {
  // What the stick does to a crossing at each stage: the controller acts on
  // exactly this (the controller's step).
  const StickSpec s;
  const StickStage rolling = stick_stage_of(false, false, false, false);
  const StickStage standing_still = stick_stage_of(false, false, false, true);
  const StickStage levelling = stick_stage_of(true, false, false, true);
  const StickStage levelled_moving = stick_stage_of(true, false, true, false);
  const StickStage levelled_at_rest = stick_stage_of(true, false, true, true);
  const StickStage crossing = stick_stage_of(true, true, true, true);
  StickGate gate;

  // Held forward, at any stage: go, at the share pushed.
  for (const StickStage &stage : {rolling, levelling, levelled_at_rest, crossing}) {
    gate.reset();
    const StickDecision d =
        stick_decides("held forward", gate, s, 0.6, 0.1, 0.0, 0.2, stage, StickAction::GO);
    check_equal("at the share pushed", d.scale, 0.6);
  }
  // Let go, at any stage: a pause, never a cancel, however long.
  for (const StickStage &stage : {rolling, standing_still, levelling, levelled_at_rest, crossing}) {
    gate.reset();
    stick_decides("let go", gate, s, 0.0, 0.0, 0.0, 5.0, stage, StickAction::PAUSE,
                  "push the stick forward");
  }

  // Before any leg has moved: back or sideways cancels once read so for
  // release_seconds -- a tick or two passing through does not.
  gate.reset();
  stick_decides("rolling in, one tick off the axis", gate, s, 0.10, 0.12, 0.0, kStickDt, rolling,
                StickAction::PAUSE, "held so, it cancels");
  stick_decides("then forward", gate, s, 0.6, 0.0, 0.0, kStickDt, rolling, StickAction::GO);
  gate.reset();
  stick_decides("rolling in, pushed to the side 0.1 s", gate, s, 0.0, 0.8, 0.0, 0.1, rolling,
                StickAction::PAUSE);
  stick_decides("rolling in, pushed to the side 0.2 s", gate, s, 0.0, 0.8, 0.0, 0.1, rolling,
                StickAction::CANCEL, "pushed the stick to the side");
  gate.reset();
  stick_decides("standing, pulled back 0.1 s", gate, s, -0.8, 0.0, 0.0, 0.1, standing_still,
                StickAction::PAUSE, "pulled back");
  stick_decides("standing, pulled back 0.2 s", gate, s, -0.8, 0.0, 0.0, 0.1, standing_still,
                StickAction::CANCEL, "pulled the stick back");
  // From held forward, back is read only once it has been out of forward for
  // release_seconds, and then needs release_seconds more to cancel.
  gate.reset();
  stick_hold(gate, s, 0.8, 0.0, 0.0, 0.2);
  stick_decides("rolling in, forward to back 0.2 s", gate, s, -0.8, 0.0, 0.0, 0.2, rolling,
                StickAction::PAUSE);
  stick_decides("rolling in, forward to back 0.35 s", gate, s, -0.8, 0.0, 0.0, 0.15, rolling,
                StickAction::CANCEL);

  // Levelling in, or levelled and still rolling to rest: back pauses, and
  // waits to cancel for both.
  gate.reset();
  stick_decides("levelling, held back 3 s", gate, s, -0.8, 0.0, 0.0, 3.0, levelling,
                StickAction::PAUSE, "once the robot is at rest");
  gate.reset();
  stick_decides("levelled, rolling, held back 3 s", gate, s, -0.8, 0.0, 0.0, 3.0, levelled_moving,
                StickAction::PAUSE, "once the robot is at rest");
  // Levelled in at rest: back held cancel_hold_seconds cancels, counting down.
  gate.reset();
  stick_decides("levelled at rest, held back 0.4 s", gate, s, -0.8, 0.0, 0.0, 0.4, levelled_at_rest,
                StickAction::PAUSE, "more to cancel");
  stick_decides("levelled at rest, held back 0.8 s", gate, s, -0.8, 0.0, 0.0, 0.4, levelled_at_rest,
                StickAction::CANCEL, "held the stick back");
  // Sideways once a leg has moved: a pause, never a cancel.
  gate.reset();
  stick_decides("levelled, pushed to the side 3 s", gate, s, 0.0, 0.8, 0.0, 3.0, levelled_at_rest,
                StickAction::PAUSE, "steering is locked");

  // Crossing: back and sideways pause, never cancel, however long.
  gate.reset();
  stick_decides("crossing, held back 5 s", gate, s, -0.8, 0.0, 0.0, 5.0, crossing,
                StickAction::PAUSE, "once the robot stands");
  gate.reset();
  stick_decides("crossing, pushed to the side 5 s", gate, s, 0.0, 0.8, 0.0, 5.0, crossing,
                StickAction::PAUSE, "steering is locked");
}

TEST_CASE("Curb.Stick.FinishInPlace") {
  // Once nothing left of a crossing needs the robot to travel -- the rear wheels can touch down on
  // the far surface -- the stick let go, pushed to the side or pulled back no longer pauses it for
  // good: out of forward for finish_in_place_confirm_seconds (a pause meanwhile, from which forward
  // goes on), the crossing finishes where the robot stands, and once it does, it holds to that
  // whatever the stick does. Short of there, nothing changes.
  const StickSpec s;
  const double confirm = s.finish_in_place_confirm_seconds;
  check(text("a confirm longer than a waver (%.2f s, ReleaseSeconds %.2f)", confirm,
             s.release_seconds),
        confirm > s.release_seconds);
  const char *const confirming = "finishes where the robot stands";
  const StickStage crossing = stick_stage_of(true, true, true, true);
  StickStage past_at_rest = crossing;
  past_at_rest.rear_can_land = true;
  StickStage past_moving = past_at_rest;
  past_moving.at_rest = false;
  StickStage finishing = past_at_rest;
  finishing.finishing_in_place = true;
  // Finishing in place, whether or not the stage still says the rear wheels
  // can land: the decision is held, not taken afresh.
  StickStage latched = crossing;
  latched.finishing_in_place = true;
  const char *const settling = "settling into the driving pose";
  StickGate gate;

  // Short of the point: as before -- let go, sideways or back pause, forward
  // goes.
  gate.reset();
  stick_decides("short of it, let go 5 s", gate, s, 0.0, 0.0, 0.0, 5.0, crossing,
                StickAction::PAUSE, "push the stick forward");
  gate.reset();
  stick_decides("short of it, to the side 5 s", gate, s, 0.0, 0.8, 0.0, 5.0, crossing,
                StickAction::PAUSE, "steering is locked");
  gate.reset();
  stick_decides("short of it, back 5 s", gate, s, -0.8, 0.0, 0.0, 5.0, crossing, StickAction::PAUSE,
                "once the robot stands");
  gate.reset();
  stick_decides("short of it, forward", gate, s, 0.6, 0.0, 0.0, 0.2, crossing, StickAction::GO);

  // Past it, held forward: on along the plan at the share pushed, and through
  // a waver shorter than release_seconds.
  gate.reset();
  const StickDecision pushed =
      stick_decides("past it, forward", gate, s, 0.6, 0.0, 0.0, 0.2, past_moving, StickAction::GO);
  check_equal("past it, forward: at the share pushed", pushed.scale, 0.6);
  stick_decides("past it, a 0.1 s waver", gate, s, 0.0, 0.0, 0.0, 0.1, past_moving,
                StickAction::GO);
  // Let go for longer: read so once release_seconds have passed -- a pause, the confirm under way
  // -- and finishing in place once it has read so for the confirm.
  stick_decides("past it, let go from forward 0.2 s", gate, s, 0.0, 0.0, 0.0, 0.1, past_moving,
                StickAction::PAUSE, confirming);
  stick_decides("past it, let go a confirm on", gate, s, 0.0, 0.0, 0.0, confirm + 0.1, past_moving,
                StickAction::FINISH_IN_PLACE, settling);

  // Past it, let go, to the side (turning or strafing) or back, on the move or at rest: a pause
  // until read so for the confirm, then finishing in place -- no wait to cancel; and back held as
  // long as you like finishes too.
  for (const StickStage &stage : {past_moving, past_at_rest}) {
    gate.reset();
    stick_decides("past it, let go", gate, s, 0.0, 0.0, 0.0, kStickDt, stage, StickAction::PAUSE,
                  confirming);
    stick_decides("past it, let go on", gate, s, 0.0, 0.0, 0.0, confirm + 0.1, stage,
                  StickAction::FINISH_IN_PLACE, settling);
    gate.reset();
    stick_decides("past it, turned to the side", gate, s, 0.0, 0.8, 0.0, kStickDt, stage,
                  StickAction::PAUSE, confirming);
    stick_decides("past it, turned to the side on", gate, s, 0.0, 0.8, 0.0, confirm + 0.1, stage,
                  StickAction::FINISH_IN_PLACE, settling);
    gate.reset();
    stick_decides("past it, strafed to the side", gate, s, 0.0, 0.0, -0.8, kStickDt, stage,
                  StickAction::PAUSE, confirming);
    stick_decides("past it, strafed to the side on", gate, s, 0.0, 0.0, -0.8, confirm + 0.1, stage,
                  StickAction::FINISH_IN_PLACE, settling);
    gate.reset();
    stick_decides("past it, back", gate, s, -0.8, 0.0, 0.0, kStickDt, stage, StickAction::PAUSE,
                  confirming);
    gate.reset();
    stick_decides("past it, back 5 s", gate, s, -0.8, 0.0, 0.0, 5.0, stage,
                  StickAction::FINISH_IN_PLACE, settling);
  }

  // The confirm counts the stick out of forward, whichever way: let go, then
  // to the side, then back, together the confirm, finishes in place.
  gate.reset();
  stick_decides("past it, let go a third of the confirm", gate, s, 0.0, 0.0, 0.0, confirm / 3.0,
                past_at_rest, StickAction::PAUSE, confirming);
  stick_decides("then to the side a third", gate, s, 0.0, 0.8, 0.0, confirm / 3.0, past_at_rest,
                StickAction::PAUSE, confirming);
  stick_decides("then back the rest", gate, s, -0.8, 0.0, 0.0, confirm / 3.0 + 0.1, past_at_rest,
                StickAction::FINISH_IN_PLACE, settling);

  // A waver past release_seconds but short of the confirm, then forward again:
  // a pause, then on along the plan -- nothing taken that cannot be undone.
  gate.reset();
  stick_hold(gate, s, 0.8, 0.0, 0.0, 0.5);
  stick_decides("past it, let go a moment", gate, s, 0.0, 0.0, 0.0, s.release_seconds + 0.1,
                past_moving, StickAction::PAUSE, confirming);
  const StickDecision resumed = stick_decides("past it, forward again", gate, s, 0.8, 0.0, 0.0,
                                              kStickDt, past_moving, StickAction::GO);
  check_equal("past it, forward again: at the share pushed", resumed.scale, 0.8);
  stick_decides("past it, forward on", gate, s, 0.8, 0.0, 0.0, confirm + 0.1, past_moving,
                StickAction::GO);

  // Paused short of it, the stick still let go, then past it (rolled on into it while braking): no
  // longer paused -- finishing in place at once, the stick out of forward far longer than the
  // confirm.
  gate.reset();
  stick_decides("paused short of it", gate, s, 0.0, 0.0, 0.0, 1.0, crossing, StickAction::PAUSE);
  stick_decides("still let go, now past it", gate, s, 0.0, 0.0, 0.0, kStickDt, past_at_rest,
                StickAction::FINISH_IN_PLACE, settling);

  // Finishing in place: held to the end, whatever the stick -- forward again
  // included, the drive mode takes the stick once it is done.
  for (const StickStage &stage : {finishing, latched}) {
    gate.reset();
    stick_decides("finishing, let go", gate, s, 0.0, 0.0, 0.0, 1.0, stage,
                  StickAction::FINISH_IN_PLACE, settling);
    const StickDecision again =
        stick_decides("finishing, forward again", gate, s, 0.8, 0.0, 0.0, 1.0, stage,
                      StickAction::FINISH_IN_PLACE, "the stick takes over");
    check_equal("finishing, forward again: no share of the plan's speed", again.scale, 0.0);
    stick_decides("finishing, to the side", gate, s, 0.0, 0.8, 0.0, 1.0, stage,
                  StickAction::FINISH_IN_PLACE, settling);
    stick_decides("finishing, back 5 s", gate, s, -0.8, 0.0, 0.0, 5.0, stage,
                  StickAction::FINISH_IN_PLACE, settling);
  }
}

TEST_CASE("Curb.Stick.Steer") {
  using rammp::curb::decide_stick;
  using rammp::curb::StickAction;
  using rammp::curb::StickDecision;
  using rammp::curb::StickStage;
  const StickSpec s;
  auto read = [&s](StickGate &gate, double forward, double turn, bool steering) {
    return gate.step(s, forward, turn, 0.0, kStickDt, steering);
  };
  // Where the crossing cannot steer, forward and hard over is to one side, and asks for no turn.
  StickGate gate;
  stick_is("forward and hard over, steering locked", read(gate, 0.5, 0.87, false),
           StickIntent::SIDEWAYS);
  check_equal("no turn asked", gate.get_turn(), 0.0);
  // Where it can, that is forward, as far as it is forward, and a turn: none within the release
  // share, and all of it at the end of the stick's travel, the same to either side.
  gate.reset();
  stick_is("forward and hard over, steering", read(gate, 0.5, 0.87, true), StickIntent::FORWARD);
  check_equal("the share asked", gate.get_scale(), 0.5);
  check("the turn asked", abs(gate.get_turn() - ((0.87 - 0.15) / 0.85)) < 1e-6);
  read(gate, 0.5, -0.87, true);
  check("to the left", abs(gate.get_turn() - (-(0.87 - 0.15) / 0.85)) < 1e-6);
  read(gate, 0.9, 0.14, true);
  check_equal("a hand a little off straight asks for none", gate.get_turn(), 0.0);
  read(gate, 0.5, 1.0, true);
  check("all the way", abs(gate.get_turn() - (1.0)) < 1e-6);
  // To the side alone it is not forward.
  gate.reset();
  stick_is("to the side alone", read(gate, 0.0, 1.0, true), StickIntent::SIDEWAYS);

  StickStage stage;
  stage.legs_moved = stage.crossing = stage.levelled = true;
  auto decide = [&](double forward, double turn) {
    StickGate g;
    for (int i = 0; i < 60; ++i) {
      g.step(s, forward, turn, 0.0, kStickDt, stage.can_steer);
    }
    return decide_stick(s, g, stage);
  };
  StickDecision d = decide(0.9, 0.4);
  check("locked: goes on, with no turn", d.action == StickAction::GO && d.turn == 0.0);
  stage.can_steer = true;
  d = decide(0.6, 0.8);
  check("steering: goes on, turning", d.action == StickAction::GO && d.turn > 0.7);
  check_equal("at its share", d.scale, 0.6);
  d = decide(0.0, 1.0);
  check(text("to the side alone it pauses, saying how to turn (%s)", d.why),
        d.action == StickAction::PAUSE && d.why.find("to turn") != std::string::npos);
  d = decide(-0.8, 0.5);
  check("back asks for no turn", d.action == StickAction::PAUSE && d.turn == 0.0);
  // Finishing in place, the stick to the side turns the robot where it stands.
  stage.rear_can_land = true;
  d = decide(0.0, -1.0);
  check("finishing in place, turning", d.action == StickAction::FINISH_IN_PLACE && d.turn < -0.9);
}

TEST_CASE("Curb.Stick.HandBack") {
  using rammp::curb::hand_back_needs_centre;
  using rammp::curb::hand_back_waits;
  const StickSpec s;
  StickGate gate;

  // Done with the stick pulled back: not handed back -- the drive mode would reverse the robot over
  // the curb it has just crossed -- but held, saying so, until the stick leaves back.
  stick_hold(gate, s, -0.8, 0.0, 0.0, 1.0);
  check("pulled back: the hand-back waits", hand_back_waits(gate));
  check("pulled back: its line",
        mentions(std::string(rammp::curb::hand_back_wait_why()), "release the stick to drive"));
  stick_hold(gate, s, -0.8, 0.3, 0.0, 1.0);
  check("back and a little to the side (still back): waits", hand_back_waits(gate));
  // Let go, to the side, back and well to the side, forward: handed back.
  struct Held {
    const char *what;
    double forward, turn, strafe;
  };
  for (const Held &h :
       {Held{"let go", 0.0, 0.0, 0.0}, Held{"turned", 0.0, 0.8, 0.0},
        Held{"strafed", 0.0, 0.0, -0.8}, Held{"back and to the side", -0.5, 0.8, 0.0},
        Held{"forward", 0.8, 0.0, 0.0}}) {
    gate.reset();
    stick_hold(gate, s, h.forward, h.turn, h.strafe, 0.5);
    check_not(text("%s: handed back (reads %s)", h.what,
                   rammp::curb::stick_intent_name(gate.get_intent())),
              hand_back_waits(gate));
  }
  // The same after a way back out of a crossing, where the stick is read the other way round and
  // held back is what brought it there: from the end of its travel to the centre band.
  for (const double forward : {-0.8, -0.2, -0.11, -0.05, 0.0, 0.05}) {
    gate.reset();
    stick_hold(gate, s, -forward, 0.0, 0.0, 0.5);
    check_equal(text("backed out, the stick at %+.2f: waits", forward),
                hand_back_waits(gate, true, forward, 0.1), forward < -0.1);
  }
  gate.reset();
  stick_hold(gate, s, -0.8, 0.0, 0.0, 0.5);
  check("backed out, the stick forward: waits", hand_back_waits(gate, true, 0.8, 0.1));
  // From back, let go: the wait over.
  gate.reset();
  stick_hold(gate, s, -0.8, 0.0, 0.0, 1.0);
  stick_hold(gate, s, 0.0, 0.0, 0.0, kStickDt);
  check_not("back, then let go: handed back", hand_back_waits(gate));

  // Handed back with the stick at all backward of centre (back and to the side),
  // drive.forward must come back to centre first; centred or forward, it need not.
  check("back and to the side (-0.5): back to centre first", hand_back_needs_centre(-0.5, 0.1));
  check("a little back (-0.2): back to centre first", hand_back_needs_centre(-0.2, 0.1));
  check_not("within the centre band (-0.05): no", hand_back_needs_centre(-0.05, 0.1));
  check_not("centred: no", hand_back_needs_centre(0.0, 0.1));
  check_not("forward: no, it drives on", hand_back_needs_centre(0.8, 0.1));
}

TEST_CASE("Curb.Stick.HoldTimeout") {
  // A hold's time is kept, not restarted, through a pause: letting go and
  // pushing again cannot keep a stuck crossing from its hold timeout.
  double seconds = 0.0;
  auto run = [&seconds](bool holding, bool paused, double For) {
    for (int i = round_to_int(For / kStickDt); i > 0; --i) {
      seconds = rammp::curb::step_hold_seconds(holding, paused, seconds, kStickDt);
    }
  };
  run(true, false, 3.0);
  check(text("held 3 s (%.3f)", seconds), nearly_equal(seconds, 3.0, 0.02));
  run(false, true, 10.0);
  check(text("paused 10 s: still 3 (%.3f)", seconds), nearly_equal(seconds, 3.0, 0.02));
  run(true, false, 2.5);
  check(text("held again 2.5 s: 5.5, past a 5 s timeout (%.3f)", seconds), seconds > 5.0);
  run(false, false, kStickDt);
  check_equal("the hold over: 0", seconds, 0.0);
}

TEST_CASE("Curb.Stick.BackOut") {
  // A wheel has begun to cross: held back, once the robot stands, it goes back out of the crossing;
  // there the stick is read the other way round, and held forward sends it on over the curb again.
  StickSpec s;
  StickStage crossing = stick_stage_of(true, true, true, true);
  StickStage standing = crossing;
  standing.can_turn_about = true;
  StickStage rolling = standing;
  rolling.at_rest = false;
  StickGate gate;
  stick_decides("rolling, held back 3 s", gate, s, -0.8, 0.0, 0.0, 3.0, rolling, StickAction::PAUSE,
                "once the robot stands");
  gate.reset();
  stick_decides("a wheel on its way down, held back 3 s", gate, s, -0.8, 0.0, 0.0, 3.0, crossing,
                StickAction::PAUSE, "once the robot stands");
  gate.reset();
  stick_decides("standing, held back 0.4 s", gate, s, -0.8, 0.0, 0.0, 0.4, standing,
                StickAction::PAUSE, "more to back out");
  stick_decides("standing, held back 0.8 s", gate, s, -0.8, 0.0, 0.0, 0.4, standing,
                StickAction::TURN_ABOUT, "back out");
  // Pulled back to stop, it does not set off backward the moment it stands: from then the stick is
  // held back as long again.
  gate.reset();
  stick_decides("rolling, held back 2 s", gate, s, -0.8, 0.0, 0.0, 2.0, rolling, StickAction::PAUSE,
                "once the robot stands");
  stick_decides("at rest for 0.4 s, still held back", gate, s, -0.8, 0.0, 0.0, 0.4, standing,
                StickAction::PAUSE, "more to back out");
  stick_decides("at rest for 0.8 s, still held back", gate, s, -0.8, 0.0, 0.0, 0.4, standing,
                StickAction::TURN_ABOUT, "back out");
  // Nor at a touch less than takes it forward.
  gate.reset();
  stick_decides("a touch back, 3 s", gate, s, -0.2, 0.0, 0.0, 3.0, standing, StickAction::PAUSE,
                "more to back out");
  gate.reset();
  stick_decides("standing, let go", gate, s, 0.0, 0.0, 0.0, 3.0, standing, StickAction::PAUSE,
                "push the stick forward");
  s.back_out = false;
  gate.reset();
  stick_decides("not to back out, held back 3 s", gate, s, -0.8, 0.0, 0.0, 3.0, standing,
                StickAction::PAUSE, "push forward to finish");
  s.back_out = true;

  // Going back: read with its forward the other way round.
  StickStage back = standing;
  back.going_back = true;
  auto pulled = [](double forward) { return -forward; };
  gate.reset();
  const StickDecision on = stick_decides("going back, held back", gate, s, pulled(-0.6), 0.0, 0.0,
                                         0.2, back, StickAction::GO);
  check_equal("going back: at the share pulled", on.scale, 0.6);
  stick_decides("going back, let go", gate, s, 0.0, 0.0, 0.0, 1.0, back, StickAction::PAUSE,
                "pull the stick back to go on back");
  stick_decides("going back, forward 0.1 s", gate, s, pulled(0.8), 0.0, 0.0, 0.1, back,
                StickAction::PAUSE, "once the robot is at rest");
  stick_decides("going back, forward 0.2 s", gate, s, pulled(0.8), 0.0, 0.0, 0.1, back,
                StickAction::TURN_ABOUT, "on over the curb");
  // Where it can end where it stands, let go it does, as going forward.
  back.rear_can_land = true;
  gate.reset();
  stick_decides("nearly back, let go 0.3 s", gate, s, 0.0, 0.0, 0.0, 0.3, back, StickAction::PAUSE,
                "it ends where the robot stands");
  stick_decides("nearly back, let go 0.6 s", gate, s, 0.0, 0.0, 0.0, 0.3, back,
                StickAction::FINISH_IN_PLACE);
}
