#pragma once
// Late-strip percentage target actuation (run 90; run112
// strip-consistency cutover). The target quantity is late
// STRIPS everywhere (display/late_fraction.hpp): present strip
// phase < 0, missing strips count late. Actuating pricing is
// the direct pooled strip-phase quantile (10 s fit); error,
// deadband, sign watchdog and the fallback integral all read
// the same strip late fraction (60 s window, longer window for
// counting noise, same definition). Picture fractions are
// diagnostic-only (pic_*) and have no input here at all - the
// pre-run112 hybrid (residual/worst-level pricing, picture
// watchdog/fallback) is deleted. Exactly one offset state;
// slew/deadband/clamp/in-flight unchanged. Manual Phase 0
// mutually exclusive. Jumps/config freeze + discard window,
// hold offset, no stepping. Link loss reverts to manual point
// and requires re-arm.
//
// Ownership: CURRENT/SCHED trim owns inner phase/slope;
// constant 4 ms base (run101; walk tightening deleted run92); this integral owns
// only a slow offset on that level in TEAR front mode; Tear
// Fallback owns suspension. Freeze outside settled inner
// state. Candidates 1/2/5% (Alex toggle), chosen
// pre-takeoff session-only; 10% deleted
// from actuation. Depth rides beside fraction in readout.
#include <algorithm>
#include <cmath>
#include <atomic>

namespace display {

inline bool valid_late_target_pct(int pct) {
    return pct == 0 || pct == 1 || pct == 2 || pct == 5;
}
inline int late_target_candidate_index(int pct) {
    return pct == 1 ? 0 : pct == 2 ? 1 : pct == 5 ? 2 : -1;
}

struct LateTarget {
    // Run101: offset authority asymmetric at base 4 ms.
    // Escape floor 2.5 ms is absolute (below it measurement
    // degrades), so tightening authority is 2500-4000 =
    // -1500 us; deriving the lower clamp from the floor keeps
    // controller state == applied target move (a -3000 state
    // would log -3000 while the target moved only -1500, and
    // in-flight would credit 1500 us that moved nothing).
    // Raising authority stays +3000 (ceiling 10 ms, headroom
    // 6 ms, so +3000 remains the authority limit).
    static constexpr double kOffsetClampLoUs = -1500.0;
    static constexpr double kOffsetClampHiUs = 3000.0;
    static constexpr double kSlewLowerUsPerTick = 100.0;  // tighten slower
    static constexpr double kSlewRaiseUsPerTick = 200.0;  // raise 2x (Alex)
    static constexpr double kGainLowerUsPerPpTick = 200.0;
    static constexpr double kGainRaiseUsPerPpTick = 400.0;
    static constexpr double kMinFill = 0.5;  // 30s evidence, travel in pack
    // Run112 tail-count gate (BENCH-TUNABLE): the fit holds
    // loud when the candidate's effective present-late budget
    // count strip_tail_n = q*strip_total - missing falls below
    // this - near the missing floor the quantile rests on a
    // handful of strips and is counting noise, not a price.
    // 20 at 1% over the 10 s fit (2400 slots) means missing
    // above ~0.17% already holds; bench may retune the number,
    // the gate shape (hold loud, offset unchanged) stays.
    static constexpr double kMinStripTailN = 20.0;

    enum class State { Off, Holding, Slewing, Deadband,
                       Clamped, WatchdogDisarm };
    static const char* state_name(State s) {
        switch (s) {
            case State::Off: return "off";
            case State::Holding: return "holding";
            case State::Slewing: return "slewing";
            case State::Deadband: return "deadband";
            case State::Clamped: return "CLAMPED";
            case State::WatchdogDisarm: return "WATCHDOG-DISARM";
        }
        return "?";
    }
    struct Input {
        double now_s = 0;
        bool tear_racing = false;
        bool degraded = false;
        bool inner_settled = false;  // SCHED TRACK / std tracking
        int manual_phase_ms = 0;
        // 60 s strip-fraction window (error/deadband/watchdog/
        // fallback). Same strip definition as the fit, longer
        // window for counting noise.
        bool strip_window_valid = false;
        // Run113 watchdog validity: strip_total >= half the
        // expected slots, no missing<=10% cap (Window::
        // watchdog_valid). The sign watchdog fires on
        // missing-heavy windows too; fit gates below keep
        // their missing cap unchanged. strip_window_valid
        // implies this when both come from one window, so
        // the watchdog accepts either.
        bool strip_watchdog_valid = false;
        double strip_fill = 0;       // 60 s strip_fill
        double strip_late_frac = 0;  // 60 s strip_late_frac
        unsigned strip_total = 0;    // 60 s strip slots (sigma)
        unsigned severe_win = 0;
        double repeat_pct = 0;
        double pacing_sd_us = 0;
        // Direct pooled strip-quantile fit (10 s window,
        // update tick 5 s): raw shift needed from current
        // offset so the strip late fraction reads q.
        bool strip_fit_valid = false;
        double strip_fit_raw_offset_us = 0;
        double strip_fit_quantile_us = 0;
        unsigned strip_fit_n = 0;  // present strips in fit window
        double strip_fit_missing_frac = 0;  // missing / all slots
        // Missing-frac > q (strict; equality reachable):
        // target unreachable at any offset. Hold loud, offset
        // unchanged, never demand +6 ms.
        bool strip_fit_unreachable = false;
        // Effective present-late budget count for the armed
        // candidate (Window::strip_tail_n); tail gate below.
        double strip_fit_tail_n = 0;
        double strip_fit_fill = 0;  // slots / expected slots
        const char* inner_hold_reason = "inner-not-settled";
    };
    struct Output {
        State state = State::Off;
        double offset_us = 0, delta_us = 0;
        // Run99 logging truth: what the fit wanted, what is
        // still in flight inside the fit window, and the
        // pre-slew delta. Desired is post-clamp; clamp_hit
        // says the unclamped desire was beyond -1.5/+3 ms.
        double desired_us = 0, in_flight_us = 0, want_delta_us = 0;
        double error_pp = 0, deadband_pp = 0;
        bool clamp_hit = false, disarm = false;
        const char* hold_reason = "";
    };

    // Returns offset delta applied (run96 disarm accounting:
    // caller notes it as a known target step, never unmodelled).
    double set_mode(int pct) {
        const double before = offset_us_;
        mode_pct_ = valid_late_target_pct(pct) ? pct : 0;
        offset_us_ = 0;
        disarm_ramp_ = false; in_flight_us_ = 0; last_tick_s_ = 0;
        return offset_us_ - before;
    }
    // Link loss: revert manual point, require re-arm.
    double link_loss() { return set_mode(0); }
    int mode_pct() const { return mode_pct_; }
    double offset_us() const { return offset_us_; }
    unsigned clamp_hits() const { return clamp_hits_; }
    bool disarming() const { return disarm_ramp_; }

    Output tick(const Input& in) {
        Output out; out.offset_us = offset_us_;
        if (mode_pct_ == 0) { out.state = State::Off; return out; }
        const double target = mode_pct_ / 100.0;
        out.error_pp = (in.strip_late_frac - target) * 100.0;
        // Binomial 2-sigma deadband, widened x1.5 burstiness,
        // floor 0.5 pp.
        const double sigma = in.strip_total
            ? std::sqrt(target * (1 - target) / in.strip_total) : 0.01;
        out.deadband_pp = std::max(0.25, 3.0 * sigma * 100.0);
        auto disarm = [&](const char* why) {
            // Run 92: ramp offset to 0 at slew, never step
            // (step revert re-entered ACQUIRE).
            disarm_ramp_ = true;
            out.state = State::WatchdogDisarm;
            out.hold_reason = why;
            const double before = offset_us_;
            offset_us_ += std::clamp(-offset_us_, -kSlewLowerUsPerTick, kSlewRaiseUsPerTick);
            out.delta_us = offset_us_ - before;
            out.offset_us = offset_us_;
            if (offset_us_ == 0) { out.disarm = true; mode_pct_ = 0; disarm_ramp_ = false; }
            return out;
        };
        if (disarm_ramp_) return disarm("watchdog-ramp");
        // Watchdog (armed on fit path too): strip late far
        // above target while offset went toward less slack =
        // sign/fighting failure, whatever the fit claims.
        // Strip fraction, same definition as pricing - a
        // picture-fraction excursion with strip fraction on
        // target (strip3-only tail) must not disarm.
        if ((in.strip_window_valid || in.strip_watchdog_valid) &&
            in.strip_fill >= kMinFill &&
            in.strip_late_frac > target + 0.02 && offset_us_ < 0)
            return disarm("late>+2pp-with-negative-offset");
        // Severe/repeat log-only: no target kickback.
        // Run99: the freeze-cycle watchdog is deleted, not
        // wired. Its counter was never incremented by any
        // caller (count_cycle never passed true), so it was
        // dead code claiming a safety net that did not exist.
        // Holding is loud via state + hold_reason in the log.
        auto hold = [&](const char* why) {
            // Run101: in-flight decays across holds too (fit
            // window 10 s / fallback 60 s), so hold/resume
            // flap at the missing floor does not freeze credit
            // then lump-expire it on resume.
            if (last_tick_s_ > 0 && in.now_s > last_tick_s_)
                in_flight_us_ *= std::max(0.0, 1.0 -
                    (in.now_s - last_tick_s_) /
                        (in.strip_fit_valid ? 10.0 : 60.0));
            if (in.now_s > 0) last_tick_s_ = in.now_s;
            out.state = State::Holding; out.hold_reason = why;
            out.offset_us = offset_us_;
            out.desired_us = offset_us_;
            out.in_flight_us = in_flight_us_;
            return out;
        };
        if (!in.tear_racing) return hold("not-tear-racing");
        if (in.degraded) return hold("degraded");
        if (!in.inner_settled) return hold(in.inner_hold_reason);
        if (in.manual_phase_ms != 0) return hold("manual-phase");
        if (in.strip_fit_valid) {
            // Missing-floor hold, before population gates:
            // unreachable is the named truth even when
            // fill/population also fail. Watchdog above still
            // runs first (strip late>+2pp with negative offset
            // disarms toward more slack, the safe direction).
            if (in.strip_fit_unreachable)
                return hold("fit-unreachable-missing");
            // Population gates, no forced valid/fill: slots
            // must cover half the expected population and
            // missing strips stay <=10% or the fit holds loud.
            if (in.strip_fit_n < 600) return hold("fit-population-low");
            if (in.strip_fit_fill < 0.5) return hold("fit-fill-low");
            if (in.strip_fit_missing_frac > 0.10)
                return hold("fit-missing-heavy");
            // Tail-count gate (bench-tunable kMinStripTailN):
            // too few effective tail strips behind the price.
            if (in.strip_fit_tail_n < kMinStripTailN)
                return hold("fit-tail-low");
        } else {
            if (!in.strip_window_valid) return hold("window-invalid");
            if (in.strip_fill < kMinFill) return hold("window-filling");
        }
        if (in.strip_fit_valid) {
            // Direct quantile setpoint: desired total offset =
            // current + raw shift - in-flight already applied
            // inside fit window (anti-windup accounting).
            if (last_tick_s_ > 0 && in.now_s > last_tick_s_)
                in_flight_us_ *= std::max(0.0, 1.0 - (in.now_s - last_tick_s_) / 10.0);  // fit window length
            last_tick_s_ = in.now_s;
            const double desired_raw =
                offset_us_ + in.strip_fit_raw_offset_us - in_flight_us_;
            const double desired = std::clamp(
                desired_raw, kOffsetClampLoUs, kOffsetClampHiUs);
            const double want_delta = desired - offset_us_;
            out.desired_us = desired;
            out.in_flight_us = in_flight_us_;
            out.want_delta_us = want_delta;
            // Clamp truth: saturation is CLAMPED, never masked
            // as deadband. (Missing-frac > target holds
            // fit-unreachable-missing above instead of pinning
            // desired_raw beyond the clamp.)
            out.clamp_hit = desired_raw < kOffsetClampLoUs ||
                            desired_raw > kOffsetClampHiUs;
            if (std::fabs(want_delta) <= 150.0) {
                out.state = out.clamp_hit ? State::Clamped
                                          : State::Deadband;
                if (out.clamp_hit) ++clamp_hits_;
                out.offset_us = offset_us_;
                return out;
            }
            // Asymmetric, inner-tau matched (run96): raise
            // delay 500/5s, tighten 200/5s (was 1000/500,
            // closed-loop oscillation ~180 s in audit host).
            const double delta = std::clamp(want_delta, -200.0, 500.0);
            offset_us_ += delta;
            in_flight_us_ += delta;
            out.delta_us = delta; out.offset_us = offset_us_;
            out.in_flight_us = in_flight_us_;
            out.state = (out.clamp_hit ||
                         offset_us_ <= kOffsetClampLoUs ||
                         offset_us_ >= kOffsetClampHiUs)
                ? State::Clamped : State::Slewing;
            if (out.state == State::Clamped) {
                out.clamp_hit = true; ++clamp_hits_;
            }
            return out;
        }
        out.desired_us = offset_us_;
        out.in_flight_us = in_flight_us_;
        if (std::fabs(out.error_pp) <= out.deadband_pp) {
            out.state = State::Deadband;
            return out;
        }
        // Fallback integral on the 60 s strip late fraction
        // (same definition as the fit). Anti-windup: offset
        // applied inside 60 s window not yet fully reflected
        // in strip_late_frac; decay in-flight linearly
        // and scale delta down as it accumulates.
        if (last_tick_s_ > 0 && in.now_s > last_tick_s_)
            in_flight_us_ *= std::max(0.0, 1.0 - (in.now_s - last_tick_s_) / 60.0);
        last_tick_s_ = in.now_s;
        const double excess = out.error_pp -
            std::copysign(out.deadband_pp, out.error_pp);
        double delta = excess > 0
            ? std::min(excess * kGainRaiseUsPerPpTick, kSlewRaiseUsPerTick)
            : std::max(excess * kGainLowerUsPerPpTick, -kSlewLowerUsPerTick);
        delta /= (1.0 + std::fabs(in_flight_us_) / 500.0);
        const double before = offset_us_;
        offset_us_ = std::clamp(offset_us_ + delta,
                                kOffsetClampLoUs, kOffsetClampHiUs);
        out.delta_us = offset_us_ - before;
        in_flight_us_ += out.delta_us;
        out.offset_us = offset_us_;
        out.want_delta_us = delta;
        out.desired_us = offset_us_;
        out.in_flight_us = in_flight_us_;
        if (offset_us_ <= kOffsetClampLoUs ||
            offset_us_ >= kOffsetClampHiUs) {
            // Clamp-hold, never disarm-ramp.
            out.clamp_hit = true; ++clamp_hits_;
            out.state = State::Clamped;
        } else {
            out.state = State::Slewing;
        }
        return out;
    }
  private:
    int mode_pct_ = 0;
    double offset_us_ = 0;
    unsigned clamp_hits_ = 0;
    bool disarm_ramp_ = false;
    double in_flight_us_ = 0, last_tick_s_ = 0;
};

inline double late_effective_target_us(double level_us,
                                       double offset_us) {
    if (offset_us == 0) return level_us;
    // Escape-zone guard: slack target clamped 2.5..10 ms.
    return std::clamp(level_us + offset_us, 2500.0, 10000.0);
}

// Run93 real pending consumer (was screen-private, untestable;
// run90/91 silent mode0 shape passed host tests). Menu thread
// commands, run thread consumes every tick/bad second.
struct LatePending {
    std::atomic<int> commanded{0};
    std::atomic<int> pending{-1};
    std::atomic<int> running{0};  // controller truth, menu row
    bool command(int pct) {
        watchdog_disarmed_.store(false);
        if (!valid_late_target_pct(pct)) pct = 0;
        commanded.store(pct);
        // Re-pick after watchdog/link-loss disarm must re-pend
        // even when pct equals the stale commanded value.
        if (pct == running.load() && pending.load() < 0) return false;
        pending.store(pct);
        return true;
    }
    // Returns pct applied or -1; delta = offset step applied.
    int consume(LateTarget& lt, double* delta_us = nullptr) {
        const int lp = pending.exchange(-1);
        if (lp < 0) return -1;
        const double d = lt.set_mode(lp);
        running.store(lt.mode_pct());
        if (delta_us) *delta_us = d;
        return lp;
    }
    void note_disarm() {
        commanded.store(0); running.store(0); mismatch_s_.store(0);
        watchdog_disarmed_.store(false);
    }
    // Link loss: running reverts, commanded (persisted) kept.
    void note_link_loss() { running.store(0); mismatch_s_.store(0); }
    // Watchdog: running disarmed loud, commanded/persisted
    // kept; no auto re-arm this session, menu shows state,
    // mismatch counter suppressed (known state, not wiring).
    void note_watchdog_disarm() {
        running.store(0); mismatch_s_.store(0);
        watchdog_disarmed_.store(true);
    }
    bool watchdog_disarmed() const { return watchdog_disarmed_.load(); }
    // Re-pick during a watchdog disarm ramp: command() sees
    // pct == running and swallows it while the ramp disarms
    // underneath. Force the pending so the re-pick lands.
    void force_command(int pct) {
        if (!valid_late_target_pct(pct)) pct = 0;
        commanded.store(pct);
        pending.store(pct);
    }
    // Run99 Dec-13 gate clause: commanded != running for more
    // than 2 judged seconds is a delivery-blocking wiring
    // fault. Counted on judged seconds only (menu-thread
    // synchronous consume is not a judged second); the mirror
    // is also checked against the controller itself, not just
    // commanded-vs-mirror.
    bool note_judged_second(const LateTarget& lt) {
        // Pending still set at a judged second means the
        // consumer never ran (run90/91 shape): that counts.
        // The tick consumes before noting, so a landed command
        // has pending clear and commanded == running here.
        const bool mismatch = !watchdog_disarmed_.load() && (
            commanded.load() != running.load() ||
            running.load() != lt.mode_pct());
        if (!mismatch) { mismatch_s_.store(0); return false; }
        return mismatch_s_.fetch_add(1) + 1 > 2;
    }
    unsigned mismatch_s() const { return mismatch_s_.load(); }
    bool wiring_fault(const LateTarget& lt) const {
        return !watchdog_disarmed_.load() &&
            (mismatch_s_.load() > 2 ||
             running.load() != lt.mode_pct());
    }
  private:
    std::atomic<unsigned> mismatch_s_{0};
    std::atomic<bool> watchdog_disarmed_{false};
};
}  // namespace display
