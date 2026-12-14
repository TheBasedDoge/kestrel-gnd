#pragma once
// Run 92: tightening walk DELETED (healthy lock, 6->4 step,
// re-ACQUIRE, trim swings, tearing). Level is constant 6 ms;
// only safety loosening to 6 ms remains. Late Target integral
// is sole slow mover; manual Phase bench override.
// The AR9311 screen's adaptive beam slack (display/ar9311_screen.cpp), as
// a pure state machine so the step logic is tested without a display
// (tools/test/slack_floor_test.cpp), like display/commit_lead.hpp.
//
// The beam target is the knee of the repeat curve: 4 ms. A late flip in
// a second loosens it straight to 6 ms (one step, ~+2 ms latency, ~3x
// fewer repeats on a typical link); 60 net clean seconds tighten it
// back to 4 ms. Net, not consecutive: at the loosened 6 ms target the
// repeat rate is ~0.1/s, so a clean second has probability ~0.9 and 60
// consecutive clean seconds would need ~4000 s of flight to occur once -
// the old rule never fired on a real link and the target sat at 6 ms.
// Net counting (clean second +1, dirty second -1, floor 0) accumulates
// 60 in ~74 s on a typical link, while a net-dirty link (late rate
// above ~0.7/s, a dirty second more often than a clean one) never
// accumulates at all - that is the hysteresis that keeps the target
// from oscillating. Slow in both directions: the lock re-converges over
// ~10 s per step, so this is a seconds-scale stabiliser, not a
// per-picture control.
//
// Slack Floor (DISPLAY > ADVANCED) extends the walk below 4 ms:
// 4.0 ms is today's behaviour and the default - the level never goes
// below 4 and every rule above is unchanged (the host test runs this
// machine against a reimplementation of the old two-level logic over
// scripted seconds and compares level and clean count every second).
// A lower floor (3.0 / 2.5 / 2.0 ms) permits steps 4.0 -> 3.0 -> 2.5 ->
// 2.0, stopping at the floor, each earned, never taken at once:
//
//   - Net clean seconds: 20 for 4.0 -> 3.0 (the 1 ms step), 15 each
//     for the 0.5 ms steps below. Shorter than the 60 above 4 ms
//     because a pack lasts under 5 minutes and phase convergence eats
//     the first minute or two: 60 a step could never reach 2.0 ms in a
//     pack. The count is not the main protection below 4 ms - the p01
//     gate is - it is the hysteresis that keeps a step from being
//     earned on a lucky few seconds, and 15-20 net seconds at the
//     ~0.3/s late rate of a typical 4 ms link (a dirty second ~26% of
//     the time, net ~0.48/s) still takes ~30-40 s a step. A link whose
//     spread has actually shrunk earns faster, which is the point.
//   - A p01 gate: the recent slack distribution's 1st percentile,
//     shifted down by the step (the distribution re-centres on the new
//     target), must stay at least 1 ms clear of the deadline. At
//     today's arrival spread a 3 ms target was simulated at drops x2.5
//     and torn x2.3 for -1.6 ms median - this gate is what refuses
//     that trade: it only opens if the spread has shrunk enough that
//     the 1% tail still clears the deadline by 1 ms after the step.
//   - A median gate: the median slack must be within 1 ms of the
//     current level, so the phase is actually holding this target
//     before the next step is judged. Without it, a still-converging
//     phase (median far above the target, no late flips, p01 high)
//     could walk to the floor without ever holding a level, and the
//     p01 prediction - which assumes a distribution centred on the
//     current target - would be meaningless.
//   - No torn/refused pressure: below 4 ms a clean second must also
//     have zero SEVERE torn (margin <= -8 ms, display/span_target.hpp)
//     and zero refused pictures. The degraded-mode trip is severe
//     torn > 2 or refused > 1 in a second; zero is well under it.
//     Structural shallow-negative margins (58-60/s at 1080p span)
//     are not pressure - counting them would block every step-down
//     forever. At typical severe rates (~0/s) it costs a
//     clean second only ~6% of the time, while a link tearing or
//     refusing regularly at the lower slack stops accumulating and
//     never steps further. (Geometry is why this matters: at 2 ms
//     slack the last strip, span ~6.8 ms, finishes after the beam has
//     passed its rows, so TEAR tears more and the gate refuses more.)
//     The 6 -> 4 step keeps today's definition - late flips only - so
//     the default floor's behaviour is untouched.
//
// Loosening is unchanged at every floor: any late flip goes straight
// to 6 ms, and re-tightening walks back down the steps. One rule for
// every level is the safety property - there is no slow retreat from a
// level the link just proved it cannot hold.
//
// Slack here is measured to the commit deadline (the vblank less the
// Commit Lead), so the floor logic is in deadline space and works at
// either lead with no special case: a shorter lead shifts both the
// samples and the deadline together once the phase re-centres.
//
// The caller feeds one tick a second while beam racing is live, and
// suspended() for degraded or racing-off seconds: the level and floor
// survive those (like the loosened level always has), the clean count
// restarts - the count must be clean racing seconds.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace display {

// The Slack Floor values, us. 4000 is the default (today's behaviour);
// nothing else is valid: a hand-edited settings value must not run the
// beam target at an unadvertised floor.
inline constexpr double kSlackFloorDefaultUs = 6000;  // run95 constant, walk tightening deleted
inline bool valid_slack_floor_us(double floor_us) {
    return floor_us == 6000;  // only constant level valid
}

// The adaptive levels, us: loosened, base, and the steps below base.
inline constexpr double kBeamSlackLooseUs = 6000;
inline constexpr double kBeamSlackBaseUs = 4000;
// Net clean seconds to earn each step down, by the level stepped from:
// 60 for 6 -> 4 (today's rule), 20 for the 1 ms step to 3, 15 for each
// 0.5 ms step below (see the header comment for the pack arithmetic).
inline constexpr int kSlackCleanLooseS = 60;
inline constexpr int kSlackCleanBaseS = 20;
inline constexpr int kSlackCleanBelowS = 15;
// The p01 gate: predicted p01 slack at the new target must stay at
// least this clear of the deadline.
inline constexpr double kSlackP01ClearUs = 1000;
// The median gate: the phase must be holding the current level within
// this much before a step below 4 ms is judged.
inline constexpr double kSlackMedianBandUs = 1000;

// A percentile of slack samples, the same index the screen lock's 5 s
// log line uses (sorted[size_t(q * (n - 1))]), so the gate judges the
// same p01 the log prints. Takes the samples by value: nth_element
// reorders its copy, never the caller's buffer (the log's samples must
// not be disturbed). -1 with no samples.
inline double slack_percentile_us(std::vector<double> samples, double q) {
    if (samples.empty()) return -1;
    const size_t i = size_t(q * double(samples.size() - 1));
    std::nth_element(samples.begin(), samples.begin() + i, samples.end());
    return samples[i];
}

class SlackFloor {
  public:
    enum class Action { None, Loosened, SteppedDown, Blocked };
    enum class Block { None, P01, Median };
    struct Event {
        Action action = Action::None;
        Block block = Block::None;  // for Action::Blocked
        double from_us = 0, to_us = 0;
        int clean_s = 0;            // net clean seconds that earned it
        double p01_us = -1;         // recent p01 at the decision, -1: none
        double predicted_p01_us = -1;
        double median_us = -1;
    };
    // One racing second. p01_us is the recent distribution's 1st
    // percentile (-1: not enough samples yet, which blocks a step
    // below 4 ms like a failing p01). median_us is this second's
    // median slack. torn/refused are this second's counts (the
    // degraded-mode counters, before they reset).
    struct Tick {
        unsigned late_flips = 0;
        unsigned torn = 0;
        unsigned refused = 0;
        double median_us = -1;
        double p01_us = -1;
        double floor_us = kSlackFloorDefaultUs;
        // Camera Lock acquiring: step-downs below 4 ms pause (the grid
        // anchor shifts on a step, and acquisition must finish first)
        // but the level is NOT raised - camera lock holds whatever
        // level it engaged at.
        bool pause_steps = false;
    };

    double level_us() const { return level_us_; }
    int clean_s() const { return clean_s_; }
    Event tick(const Tick& t) {
        // Any late flip loosens straight to 6 ms, from any level, at
        // any floor - today's rule. Already loosened, a dirty second
        // just takes one off the clean count (floor 0).
        if (t.late_flips > 0) {
            if (level_us_ < kBeamSlackLooseUs) {
                Event e{Action::Loosened, Block::None, level_us_, kBeamSlackLooseUs, 0,
                        t.p01_us, -1, t.median_us};
                level_us_ = kBeamSlackLooseUs;
                clean_s_ = 0;
                block_ = Block::None;
                return e;
            }
            if (clean_s_ > 0) --clean_s_;
            return {};
        }
        // A raised floor lifts the level at once - never leave the
        // target below the user's floor. The setter already raised
        // the live target the moment it was flipped; this syncs the
        // level the walk continues from, and the clean count
        // restarts: the new level has earned nothing yet. Silent:
        // the setter logged it.
        if (sync_raise(t.floor_us)) return {};
        // Run 92: no tightening, ever. Clean seconds earn
        // nothing; constant 6 ms base, Late slew only.
        clean_s_ = 0;
        return {};
        const double next = next_down_us(level_us_);
        // No step to earn: at the floor, at the bottom level, or the
        // next step is below 4 ms while steps pause. The clean count
        // stays at 0, as it does today at the 4 ms base - a lowered
        // floor starts earning from zero, never from credit banked
        // under other rules.
        if (next == 0 || next < t.floor_us ||
            (next < kBeamSlackBaseUs && t.pause_steps)) {
            clean_s_ = 0;
            return {};
        }
        // A clean second: no late flip (above), and - only when
        // earning a step below 4 ms - no torn or refused picture
        // either. The 6 -> 4 step keeps today's definition exactly.
        const bool below = next < kBeamSlackBaseUs;
        if (below && (t.torn > 0 || t.refused > 0)) {
            if (clean_s_ > 0) --clean_s_;
            return {};
        }
        const int required = required_clean_s(level_us_);
        if (clean_s_ < required) ++clean_s_;  // capped: a blocked step
        if (clean_s_ < required) return {};   // re-judges each clean second
        if (below) {
            Event blocked{Action::Blocked, Block::None, level_us_, next, clean_s_,
                          t.p01_us, t.p01_us >= 0 ? t.p01_us - (level_us_ - next) : -1,
                          t.median_us};
            if (t.median_us < 0 || std::fabs(t.median_us - level_us_) > kSlackMedianBandUs)
                blocked.block = Block::Median;
            else if (t.p01_us < 0 || blocked.predicted_p01_us < kSlackP01ClearUs)
                blocked.block = Block::P01;
            if (blocked.block != Block::None) {
                // Log a block once per reason per level attempt: the
                // step re-judges every clean second, and a line a
                // second would bury the log it is meant to explain.
                if (blocked.block == block_) return {};
                block_ = blocked.block;
                return blocked;
            }
        }
        Event e{Action::SteppedDown, Block::None, level_us_, next, clean_s_,
                t.p01_us, t.p01_us >= 0 ? t.p01_us - (level_us_ - next) : -1, t.median_us};
        level_us_ = next;
        clean_s_ = 0;
        block_ = Block::None;
        return e;
    }

    // The menu thread already raised the LIVE target to us (a floor
    // raise); sync the level to it at the next tick. This must be
    // remembered, not re-derived from the current floor: raising
    // then lowering the floor inside one tick interval would
    // otherwise leave the live target raised while the level stayed
    // low, and the walk - already at its floor - would never
    // re-descend.
    // Only ever raises: a late flip may have loosened past us since.
    void raise_to(double us) {
        if (us <= level_us_) return;
        if (us != 2500 && us != 3000 && us != kBeamSlackBaseUs && us != kBeamSlackLooseUs)
            return;
        level_us_ = us;
        clean_s_ = 0;
        block_ = Block::None;
    }

    // A degraded or racing-off second: the level and floor survive,
    // the clean count restarts (it must be clean racing seconds), and
    // a raised floor still lifts the level so the target that
    // resumes is never below it.
    void suspended(double floor_us) {
        sync_raise(floor_us);
        clean_s_ = 0;
    }

    // A fresh screen (clock_lock_start): the fresh lock's beam target
    // is the 4 ms base, so a level below it would desync from the live
    // target and never re-descend. Start the walk at the base and earn
    // down again - the phase re-converges from the saved trim anyway.
    // A level at or above the base is left exactly as today (the
    // loosened flag survives a restart; the fresh target is 4 ms).
    void fresh_start() {
        level_us_ = kBeamSlackLooseUs;
        clean_s_ = 0;
        block_ = Block::None;
    }

  private:
    static double next_down_us(double level_us) {
        if (level_us == 6000) return 4000;
        if (level_us == 4000) return 3000;
        if (level_us == 3000) return 2500;
        if (level_us == 2500) return 2000;
        return 0;
    }
    static int required_clean_s(double level_us) {
        if (level_us == kBeamSlackLooseUs) return kSlackCleanLooseS;
        if (level_us == kBeamSlackBaseUs) return kSlackCleanBaseS;
        return kSlackCleanBelowS;
    }
    bool sync_raise(double floor_us) {
        if (level_us_ >= floor_us) return false;
        level_us_ = floor_us;
        clean_s_ = 0;
        block_ = Block::None;
        return true;
    }

    double level_us_ = kBeamSlackLooseUs;  // run92 constant 6ms
    int clean_s_ = 0;
    Block block_ = Block::None;  // last block reason logged at this level
};

}  // namespace display
