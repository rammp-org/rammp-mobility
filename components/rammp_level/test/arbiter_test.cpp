// Tests for the level assist's arbiter (rammp_level/arbiter.hpp):
// who has the legs, and the one thing to be done on the tick that changes.
//
// The switch on and off; a curb controller's yield folding the offsets once;
// its hand-back with and without a plane; the cold reset and the start after
// a fault; a mode that asks for a gentle release; a missing attitude; a
// divergence latching until switched off and on; a mode that took the
// legs without saying so; and a start that waits for a stance being changed.
// There are no numbers in the arbiter, so there are
// none here: every test is a sequence of made-up inputs.
//
// Beside each test, the change to the arbiter it is there to catch.

#include "check.hpp"

#include "rammp_level/arbiter.hpp"

using namespace rammp;
using namespace rammp::test;

namespace {
using namespace rammp::level;

/** Switched on, in a mode it may level in, with an attitude. */
ArbiterInputs ready() {
  ArbiterInputs in;
  in.enable = true;
  in.mode = Mode::ALLOWED;
  in.attitude_valid = true;
  return in;
}

/** One tick, and what it must answer. */
ArbiterStep expect(const std::string &what, Arbiter &arbiter, const ArbiterInputs &in, State state,
                   Action action) {
  const ArbiterStep step = arbiter.tick(in);
  check_equal(text("%s: state", what), static_cast<int>(step.state), static_cast<int>(state));
  check_equal(text("%s: action", what), static_cast<int>(step.action), static_cast<int>(action));
  check_equal(text("%s: GetState agrees", what), static_cast<int>(arbiter.get_state()),
              static_cast<int>(step.state));
  return step;
}

/** A fresh arbiter taken to Active. */
Arbiter make_active() {
  Arbiter arbiter;
  arbiter.tick(ready());
  return arbiter;
}

/** ... to Holding (the attitude lost). */
Arbiter make_holding() {
  Arbiter arbiter = make_active();
  ArbiterInputs in = ready();
  in.attitude_valid = false;
  arbiter.tick(in);
  return arbiter;
}

/** ... to Releasing (switched off, the correction not yet out). */
Arbiter make_releasing() {
  Arbiter arbiter = make_active();
  ArbiterInputs in = ready();
  in.enable = false;
  arbiter.tick(in);
  return arbiter;
}

/** ... to Yielded (a taker announced itself and holds the legs). */
Arbiter make_yielded() {
  Arbiter arbiter = make_active();
  ArbiterInputs in = ready();
  in.mode = Mode::TAKEN;
  in.yield = true;
  arbiter.tick(in);
  return arbiter;
}

/** ... to Faulted, still ramping out. */
Arbiter make_faulted() {
  Arbiter arbiter = make_active();
  ArbiterInputs in = ready();
  in.diverged = true;
  arbiter.tick(in);
  return arbiter;
}
} // namespace

// Catches: switching off going straight to Off (no release), a release that
// ends before the correction is out, or one that ends without the Clear.
TEST_CASE("Level.Arbiter.EnableDisable") {

  Arbiter arbiter;
  check_not("Off: no claim", arbiter.wants_claim());
  check_not("Off: no offsets", arbiter.has_offsets());

  ArbiterInputs off = ready();
  off.enable = false;
  expect("off stays off", arbiter, off, State::OFF, Action::NONE);

  expect("switched on", arbiter, ready(), State::ACTIVE, Action::START_FROM_ATTITUDE);
  check("Active: claims", arbiter.wants_claim());
  check("Active: has offsets", arbiter.has_offsets());
  // The start is asked for once, not on every tick.
  expect("levelling on", arbiter, ready(), State::ACTIVE, Action::NONE);

  expect("switched off", arbiter, off, State::RELEASING, Action::BEGIN_RELEASE);
  expect("still releasing", arbiter, off, State::RELEASING, Action::NONE);
  check("Releasing: still claims", arbiter.wants_claim());
  check("Releasing: has offsets", arbiter.has_offsets());

  // Wanted again part way: it goes on from where it was, with no restart.
  expect("switched back on mid-release", arbiter, ready(), State::ACTIVE, Action::NONE);
  expect("switched off again", arbiter, off, State::RELEASING, Action::BEGIN_RELEASE);

  off.correction_zero = true;
  expect("release done", arbiter, off, State::OFF, Action::CLEAR);
  check_not("Off again: no claim", arbiter.wants_claim());
  check_not("Off again: no offsets", arbiter.has_offsets());
  expect("off, nothing more", arbiter, off, State::OFF, Action::NONE);

  // A correction that happens to read zero while levelling ends nothing.
  ArbiterInputs zero = ready();
  zero.correction_zero = true;
  arbiter.tick(zero);
  expect("zero correction while on", arbiter, zero, State::ACTIVE, Action::NONE);
}

// Catches: a second yield (or one while off, yielded, or waiting) folding
// again, and a yield that forgets the fold from Holding, Releasing or a fault.
TEST_CASE("Level.Arbiter.YieldFoldsOnce") {

  ArbiterInputs announced = ready();
  announced.mode = Mode::TAKEN;
  announced.yield = true;
  ArbiterInputs taken = ready();
  taken.mode = Mode::TAKEN;

  {
    Arbiter arbiter = make_active();
    const ArbiterStep step =
        expect("yield from Active", arbiter, announced, State::YIELDED, Action::FOLD);
    check_not("an announced yield is not unexpected", step.unexpected);
    check_not("Yielded: no offsets", arbiter.has_offsets());
    check("Yielded: still claims", arbiter.wants_claim());
    expect("a second yield folds nothing", arbiter, announced, State::YIELDED, Action::NONE);
    expect("the taker's mode, tick after tick", arbiter, taken, State::YIELDED, Action::NONE);
  }
  {
    // The yield is announced before the mode changes: it still folds.
    Arbiter arbiter = make_active();
    ArbiterInputs early = ready();
    early.yield = true;
    expect("yield ahead of the mode", arbiter, early, State::YIELDED, Action::FOLD);
  }
  {
    Arbiter arbiter = make_holding();
    expect("yield from Holding", arbiter, announced, State::YIELDED, Action::FOLD);
  }
  {
    // Releasing because switched off: the fold still happens, then Off.
    Arbiter arbiter = make_releasing();
    ArbiterInputs off_yield = announced;
    off_yield.enable = false;
    expect("yield from Releasing, switched off", arbiter, off_yield, State::OFF, Action::FOLD);
    expect("yield while Off", arbiter, off_yield, State::OFF, Action::NONE);
  }
  {
    // A fault part way through its ramp: folded, and it stays a fault.
    Arbiter arbiter = make_faulted();
    expect("yield from a ramping fault", arbiter, announced, State::FAULTED, Action::FOLD);
    check("the fault is latched by the fold", arbiter.is_fault_latched());
    check_not("... and has no offsets left", arbiter.has_offsets());
    expect("yield to a latched fault", arbiter, announced, State::FAULTED, Action::NONE);
  }
  {
    // Waiting for an attitude: nothing to fold, but the legs are taken.
    Arbiter arbiter;
    ArbiterInputs blind = ready();
    blind.attitude_valid = false;
    expect("on with no attitude", arbiter, blind, State::SUSPENDED, Action::NONE);
    blind.yield = true;
    expect("yield from Suspended", arbiter, blind, State::YIELDED, Action::NONE);
  }
}

// Catches: a hand-back that starts from nothing instead of adopting the
// plane, one that reads the (still the taker's) mode, and one acted on
// outside Yielded.
TEST_CASE("Level.Arbiter.ResumeAdopts") {

  // The taker's mode is still the active one on the tick it hands back.
  ArbiterInputs resume = ready();
  resume.mode = Mode::TAKEN;
  resume.resume = true;
  resume.resume_has_plane = true;

  {
    Arbiter arbiter = make_yielded();
    expect("hand-back with a plane", arbiter, resume, State::ACTIVE, Action::ADOPT);
    expect("then levelling on", arbiter, ready(), State::ACTIVE, Action::NONE);
  }
  {
    // The plane is out of the baselines either way: it is taken up and
    // held until there is an attitude, then picked up without a jump.
    Arbiter arbiter = make_yielded();
    ArbiterInputs blind = resume;
    blind.attitude_valid = false;
    expect("hand-back with a plane, no attitude", arbiter, blind, State::HOLDING, Action::ADOPT);
    check("the adopted plane counts as offsets", arbiter.has_offsets());
    expect("the attitude comes", arbiter, ready(), State::ACTIVE, Action::COLD_RESUME);
  }
  {
    // A take-over refused in the same call: folded and adopted back,
    // and it is the adoption that is reported.
    Arbiter arbiter = make_active();
    ArbiterInputs both = resume;
    both.yield = true;
    const ArbiterStep step =
        expect("yield and hand-back together", arbiter, both, State::ACTIVE, Action::ADOPT);
    check_not("... which is not unexpected", step.unexpected);
  }
  {
    // Switched off during the crossing: the plane is not taken up.
    Arbiter arbiter = make_yielded();
    ArbiterInputs off = resume;
    off.enable = false;
    expect("hand-back when switched off", arbiter, off, State::OFF, Action::CLEAR);
  }
  {
    // A hand-back nobody was waiting for changes nothing.
    Arbiter arbiter = make_active();
    ArbiterInputs stray = ready();
    stray.resume = true;
    stray.resume_has_plane = true;
    expect("hand-back while Active", arbiter, stray, State::ACTIVE, Action::NONE);

    Arbiter idle;
    stray.enable = false;
    expect("hand-back while Off", idle, stray, State::OFF, Action::NONE);
  }
}

// Catches: a hand-back with no plane adopting one anyway (Adopt of nothing),
// or leaving the arbiter Yielded for good with no taker.
TEST_CASE("Level.Arbiter.ResumeWithoutStanceRestores") {

  ArbiterInputs resume = ready();
  resume.mode = Mode::TAKEN;
  resume.resume = true;

  {
    Arbiter arbiter = make_yielded();
    expect("hand-back, no plane", arbiter, resume, State::ACTIVE, Action::START_FROM_ATTITUDE);
  }
  {
    Arbiter arbiter = make_yielded();
    ArbiterInputs blind = resume;
    blind.attitude_valid = false;
    expect("hand-back, no plane, no attitude", arbiter, blind, State::SUSPENDED, Action::NONE);
    check_not("Suspended: no offsets", arbiter.has_offsets());
    expect("the attitude comes", arbiter, ready(), State::ACTIVE, Action::START_FROM_ATTITUDE);
  }
  {
    // The crossing was aborted, or the curb mode left by hand: no
    // hand-back ever comes, and an allowed mode starts it again cold.
    Arbiter arbiter = make_yielded();
    expect("an allowed mode with no hand-back", arbiter, ready(), State::ACTIVE,
           Action::START_FROM_ATTITUDE);
  }
  {
    // ... and switching off while yielded needs no release.
    Arbiter arbiter = make_yielded();
    ArbiterInputs off = ready();
    off.enable = false;
    off.mode = Mode::TAKEN;
    expect("switched off while yielded", arbiter, off, State::OFF, Action::NONE);
  }
  {
    // Refused in the same call with nothing to take back and nothing to
    // level against: the offsets did go into the baselines, so the fold
    // is what must be told.
    Arbiter arbiter = make_active();
    ArbiterInputs both = resume;
    both.yield = true;
    both.attitude_valid = false;
    expect("yield and plane-less hand-back, no attitude", arbiter, both, State::SUSPENDED,
           Action::FOLD);

    Arbiter again = make_active();
    both.attitude_valid = true;
    expect("yield and plane-less hand-back", again, both, State::ACTIVE,
           Action::START_FROM_ATTITUDE);
  }
}

// Catches: a cold reset that ramps or folds instead of clearing, one that
// lifts a fault, and a latched fault that restarts without the switch going
// off first.
TEST_CASE("Level.Arbiter.ColdResumeAfterFault") {

  ArbiterInputs cold = ready();
  cold.cold_reset = true;

  {
    // Teleported while levelling: what was applied is gone, start anew.
    Arbiter arbiter = make_active();
    expect("cold reset while Active", arbiter, cold, State::ACTIVE, Action::START_FROM_ATTITUDE);
    Arbiter held = make_holding();
    expect("cold reset while Holding, attitude back", held, cold, State::ACTIVE,
           Action::START_FROM_ATTITUDE);
  }
  {
    Arbiter arbiter = make_holding();
    ArbiterInputs blind = cold;
    blind.attitude_valid = false;
    expect("cold reset with no attitude", arbiter, blind, State::SUSPENDED, Action::CLEAR);
    check_not("... leaves no offsets", arbiter.has_offsets());
  }
  {
    // No release is run across a reset: straight to Off, cleared.
    Arbiter arbiter = make_releasing();
    ArbiterInputs off = cold;
    off.enable = false;
    expect("cold reset while releasing to off", arbiter, off, State::OFF, Action::CLEAR);
  }
  {
    Arbiter arbiter = make_active();
    ArbiterInputs taken = cold;
    taken.mode = Mode::TAKEN;
    const ArbiterStep step =
        expect("cold reset under a taker", arbiter, taken, State::YIELDED, Action::CLEAR);
    check_not("... is a clear, not an unexpected fold", step.unexpected);

    // The reset comes before a yield on the same tick: nothing is folded.
    Arbiter other = make_active();
    taken.yield = true;
    expect("cold reset with a yield", other, taken, State::YIELDED, Action::CLEAR);
  }
  {
    // A fault is not lifted by a reset: it is latched at once instead.
    Arbiter arbiter = make_faulted();
    check_not("a fresh fault is not latched", arbiter.is_fault_latched());
    expect("cold reset on a ramping fault", arbiter, cold, State::FAULTED, Action::CLEAR);
    check("... latches it", arbiter.is_fault_latched());
    expect("ready, but latched", arbiter, ready(), State::FAULTED, Action::NONE);

    // Off and on is the way back, and it is a start from nothing.
    ArbiterInputs off = ready();
    off.enable = false;
    expect("switched off: the latch goes", arbiter, off, State::OFF, Action::NONE);
    check_not("no latch once Off", arbiter.is_fault_latched());
    expect("switched on again", arbiter, ready(), State::ACTIVE, Action::START_FROM_ATTITUDE);
    check_not("no latch once Active", arbiter.is_fault_latched());
  }
  {
    Arbiter arbiter = make_faulted();
    arbiter.reset();
    check_equal("Reset: Off", static_cast<int>(arbiter.get_state()), static_cast<int>(State::OFF));
    check_not("Reset: no latch", arbiter.is_fault_latched());
  }
}

// Catches: a release-kind mode treated as a taker (a fold, no ramp) or as
// "off" (ending in Off, so the mode coming back would not start it again).
TEST_CASE("Level.Arbiter.LowLevelSuspends") {

  ArbiterInputs low = ready();
  low.mode = Mode::RELEASE;

  {
    Arbiter arbiter = make_active();
    const ArbiterStep step =
        expect("a release mode", arbiter, low, State::RELEASING, Action::BEGIN_RELEASE);
    check_not("... is not an unexpected take-over", step.unexpected);
    expect("releasing", arbiter, low, State::RELEASING, Action::NONE);

    ArbiterInputs done = low;
    done.correction_zero = true;
    expect("release done", arbiter, done, State::SUSPENDED, Action::CLEAR);
    check("Suspended: the motors stay claimed", arbiter.wants_claim());
    check_not("Suspended: no offsets", arbiter.has_offsets());
    expect("waiting in the release mode", arbiter, done, State::SUSPENDED, Action::NONE);
    expect("the mode comes back", arbiter, ready(), State::ACTIVE, Action::START_FROM_ATTITUDE);
  }
  {
    // The mode comes back part way through: no restart, no step.
    Arbiter arbiter = make_active();
    arbiter.tick(low);
    expect("the mode back mid-release", arbiter, ready(), State::ACTIVE, Action::NONE);

    arbiter.tick(low);
    ArbiterInputs blind = ready();
    blind.attitude_valid = false;
    expect("the mode back mid-release, no attitude", arbiter, blind, State::HOLDING,
           Action::FREEZE);
  }
  {
    // The release runs with or without an attitude (open loop then).
    Arbiter arbiter = make_holding();
    ArbiterInputs blind = low;
    blind.attitude_valid = false;
    expect("a release mode while Holding", arbiter, blind, State::RELEASING, Action::BEGIN_RELEASE);
  }
  {
    // Switched on in a release mode: it waits, it does not level.
    Arbiter arbiter;
    expect("switched on in a release mode", arbiter, low, State::SUSPENDED, Action::NONE);
    ArbiterInputs off = low;
    off.enable = false;
    expect("switched off while waiting", arbiter, off, State::OFF, Action::NONE);
  }
}

// Catches: levelling on (or starting) with no attitude, a hold that drops
// the offsets, and a return that restarts from nothing rather than COLD_RESUME.
TEST_CASE("Level.Arbiter.AttitudeLossHolds") {

  ArbiterInputs blind = ready();
  blind.attitude_valid = false;

  {
    Arbiter arbiter = make_active();
    expect("attitude lost", arbiter, blind, State::HOLDING, Action::FREEZE);
    // Frozen once; the offsets stay where they were.
    expect("still lost", arbiter, blind, State::HOLDING, Action::NONE);
    check("Holding: has offsets", arbiter.has_offsets());
    check("Holding: claims", arbiter.wants_claim());
    expect("attitude back", arbiter, ready(), State::ACTIVE, Action::COLD_RESUME);
    expect("levelling on", arbiter, ready(), State::ACTIVE, Action::NONE);
  }
  {
    // A divergence judged on no reading is not one: the hold comes first,
    // and a hold does not fault.
    Arbiter arbiter = make_active();
    ArbiterInputs both = blind;
    both.diverged = true;
    expect("lost and diverged together", arbiter, both, State::HOLDING, Action::FREEZE);
    expect("diverged while Holding", arbiter, both, State::HOLDING, Action::NONE);
  }
  {
    // Switched on blind: it waits with nothing applied.
    Arbiter arbiter;
    expect("switched on with no attitude", arbiter, blind, State::SUSPENDED, Action::NONE);
    expect("the attitude comes", arbiter, ready(), State::ACTIVE, Action::START_FROM_ATTITUDE);
  }
  {
    // Switched off while holding: still let go gently, not dropped.
    Arbiter arbiter = make_holding();
    ArbiterInputs off = blind;
    off.enable = false;
    expect("switched off while Holding", arbiter, off, State::RELEASING, Action::BEGIN_RELEASE);
    off.correction_zero = true;
    expect("released blind", arbiter, off, State::OFF, Action::CLEAR);
  }
}

// Catches: a fault that goes back to levelling once the divergence flag
// drops or the ramp ends, one that zeroes at once instead of ramping out,
// and one that keeps the motors claimed after it latches.
TEST_CASE("Level.Arbiter.DivergenceLatches") {

  ArbiterInputs diverged = ready();
  diverged.diverged = true;

  Arbiter arbiter = make_active();
  expect("diverged", arbiter, diverged, State::FAULTED, Action::BEGIN_RELEASE);
  check_not("ramping out: not latched", arbiter.is_fault_latched());
  check("ramping out: has offsets", arbiter.has_offsets());
  check("ramping out: claims", arbiter.wants_claim());

  // The flag dropping (the watch is reset by the release) lifts nothing.
  expect("ramping out", arbiter, ready(), State::FAULTED, Action::NONE);
  expect("ramping out, flag still up", arbiter, diverged, State::FAULTED, Action::NONE);
  check_not("still not latched", arbiter.is_fault_latched());

  // Switching off mid-ramp does not cut the ramp short.
  ArbiterInputs off = ready();
  off.enable = false;
  expect("switched off mid-ramp", arbiter, off, State::FAULTED, Action::NONE);

  ArbiterInputs done = ready();
  done.correction_zero = true;
  expect("ramp done", arbiter, done, State::FAULTED, Action::CLEAR);
  check("latched", arbiter.is_fault_latched());
  check_not("latched: no offsets", arbiter.has_offsets());
  check_not("latched: no claim", arbiter.wants_claim());

  // Everything it would otherwise start on is in front of it: it stays.
  expect("latched, ready", arbiter, done, State::FAULTED, Action::NONE);
  ArbiterInputs low = ready();
  low.mode = Mode::RELEASE;
  expect("latched, a mode change", arbiter, low, State::FAULTED, Action::NONE);
  ArbiterInputs resume = ready();
  resume.resume = true;
  resume.resume_has_plane = true;
  expect("latched, a stray hand-back", arbiter, resume, State::FAULTED, Action::NONE);
  check("still latched", arbiter.is_fault_latched());

  done.enable = false;
  expect("switched off", arbiter, done, State::OFF, Action::NONE);
  expect("switched on: anew", arbiter, ready(), State::ACTIVE, Action::START_FROM_ATTITUDE);

  // Only Active faults: a release under way is already letting go.
  Arbiter releasing = make_releasing();
  ArbiterInputs off_diverged = diverged;
  off_diverged.enable = false;
  expect("diverged while Releasing", releasing, off_diverged, State::RELEASING, Action::NONE);

  // A second fault starts unlatched: the latch does not outlive the first.
  arbiter.tick(diverged);
  check_equal("faulted again", static_cast<int>(arbiter.get_state()),
              static_cast<int>(State::FAULTED));
  check_not("the second fault ramps out too", arbiter.is_fault_latched());
}

// Catches: fighting an unannounced taker (staying Active under Taken),
// releasing against it instead of folding, or not flagging it for the shell.
TEST_CASE("Level.Arbiter.UnexpectedModeFoldsOrZeroes") {

  ArbiterInputs taken = ready();
  taken.mode = Mode::TAKEN;

  {
    Arbiter arbiter = make_active();
    const ArbiterStep step =
        expect("taken with no yield, Active", arbiter, taken, State::YIELDED, Action::FOLD);
    check("... is flagged unexpected", step.unexpected);
    // Once: the next tick has nothing left to fold or to flag.
    const ArbiterStep next = expect("the tick after", arbiter, taken, State::YIELDED, Action::NONE);
    check_not("... flags nothing", next.unexpected);
  }
  {
    Arbiter arbiter = make_holding();
    ArbiterInputs blind = taken;
    blind.attitude_valid = false;
    const ArbiterStep step =
        expect("taken with no yield, Holding", arbiter, blind, State::YIELDED, Action::FOLD);
    check("... is flagged unexpected", step.unexpected);
  }
  {
    // The taker comes first even when switched off on the same tick: a
    // release would move legs someone else is writing.
    Arbiter arbiter = make_releasing();
    ArbiterInputs off = taken;
    off.enable = false;
    const ArbiterStep step =
        expect("taken with no yield, Releasing", arbiter, off, State::YIELDED, Action::FOLD);
    check("... is flagged unexpected", step.unexpected);
    expect("then off, with nothing to release", arbiter, off, State::OFF, Action::NONE);
  }
  {
    // With nothing applied there is nothing unexpected about it.
    Arbiter arbiter;
    const ArbiterStep step =
        expect("switched on under a taker", arbiter, taken, State::YIELDED, Action::NONE);
    check_not("... flags nothing", step.unexpected);
  }
  {
    // A fault's ramp is the fault's: a taken mode does not fold it.
    Arbiter arbiter = make_faulted();
    const ArbiterStep step =
        expect("taken with no yield, Faulted", arbiter, taken, State::FAULTED, Action::NONE);
    check_not("... flags nothing", step.unexpected);
  }
}

// Catches: levelling begun on a stance that is still being changed (the
// wanted attitude then walks on top of the stance's own rock), a start kept
// waiting once the stance has arrived, a hand-back's plane refused because
// the stance is about to change, or levelling under way dropped by one.
TEST_CASE("Level.Arbiter.StartWaitsForTheStance") {

  ArbiterInputs changing = ready();
  changing.stance_changing = true;
  {
    // Switched on in the middle of a mode switch, or the mode it levels
    // in coming up with its stance still being taken: it waits.
    Arbiter arbiter;
    expect("from Off, the stance changing", arbiter, changing, State::SUSPENDED, Action::NONE);
    check_not("waiting: no offsets", arbiter.has_offsets());
    expect("still changing", arbiter, changing, State::SUSPENDED, Action::NONE);
    expect("the stance has arrived", arbiter, ready(), State::ACTIVE, Action::START_FROM_ATTITUDE);
    // Under way, a stance change is ridden through: nothing is dropped.
    expect("a stance change while levelling", arbiter, changing, State::ACTIVE, Action::NONE);
  }
  {
    // A taker's mode left with no hand-back, the next mode's stance being
    // ramped in: the cold start waits for it too.
    Arbiter arbiter = make_yielded();
    expect("from Yielded, the stance changing", arbiter, changing, State::SUSPENDED, Action::NONE);
    expect("... and arrived", arbiter, ready(), State::ACTIVE, Action::START_FROM_ATTITUDE);
  }
  {
    // A hand-back is not a start: the plane is out of the baselines, and
    // is taken up whatever the stance is about to do.
    Arbiter arbiter = make_yielded();
    ArbiterInputs resume = changing;
    resume.mode = Mode::TAKEN;
    resume.resume = true;
    resume.resume_has_plane = true;
    expect("hand-back with a plane, the stance changing", arbiter, resume, State::ACTIVE,
           Action::ADOPT);
  }
  {
    // A release is not held up either, nor a release taken back.
    Arbiter arbiter = make_active();
    ArbiterInputs off = changing;
    off.enable = false;
    expect("switched off, the stance changing", arbiter, off, State::RELEASING,
           Action::BEGIN_RELEASE);
    expect("switched on again, the stance changing", arbiter, changing, State::ACTIVE,
           Action::NONE);
  }
  {
    // A cold reset in the middle of one: whatever was applied is gone, and
    // the start waits like any other.
    Arbiter arbiter = make_active();
    ArbiterInputs reset = changing;
    reset.cold_reset = true;
    expect("cold reset, the stance changing", arbiter, reset, State::SUSPENDED, Action::CLEAR);
    expect("... then the stance arrives", arbiter, ready(), State::ACTIVE,
           Action::START_FROM_ATTITUDE);
  }
}
