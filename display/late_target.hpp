#pragma once
// Late-band percentage target actuation (run 90, gated,
// session-only, default OFF). Adversarial shape: the null
// integral, exactly one offset state. Slow integral on late-%
// error (worst-strip phase <0 or never adopted,
// display/late_fraction.hpp), slew/deadband/clamp, manual
// Phase 0 mutually exclusive. NOT two-state, NOT quantile
// seeding: skew/LSQ/tail/jump stay logging/gate/veto, never
// add to phase. Jumps/config freeze + discard window, hold
// offset, no stepping. Learned offset never persists; link
// loss reverts to manual point and requires re-arm.
//
// Ownership: CURRENT/SCHED trim owns inner phase/slope;
// constant 6 ms base (walk tightening deleted run92); this integral owns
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
    static constexpr double kOffsetClampUs = 3000.0;  // +-3 ms
    static constexpr double kSlewLowerUsPerTick = 100.0;  // tighten slower
    static constexpr double kSlewRaiseUsPerTick = 200.0;  // raise 2x (Alex)
    static constexpr double kGainLowerUsPerPpTick = 200.0;
    static constexpr double kGainRaiseUsPerPpTick = 400.0;
    static constexpr double kMinFill = 0.5;  // 30s evidence, travel in pack
    // Run100: lock-offset samples must cover at least half
    // the 10 s fit window (mirrors the fill gate), or one
    // judged second's L prices ten seconds of strip median
    // after unjudged-but-feeding seconds.
    static constexpr unsigned kMinLockOffsetSeconds = 5;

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
        bool window_valid = false;
        double fill = 0;
        double late_frac = 0;        // 60 s only actuates
        unsigned total = 0;
        unsigned severe_win = 0;
        double repeat_pct = 0;
        double pacing_sd_us = 0;
        // Run95 quantile fit (10s window, update tick 5s):
        // raw shift needed from current offset, all strips.
        bool fit_valid = false;
        double fit_raw_offset_us = 0;
        double fit_quantile_us = 0;
        unsigned fit_n = 0;
        // Run100: judged seconds with a lock-offset sample
        // in the fit window. Zero means the residual's lock
        // offset is undefined; the fit holds loud rather
        // than silently pricing on the pre-run100 definition.
        unsigned fit_lock_offset_n = 0;
        double fit_missing_frac = 0;  // missing strips / all slots
        double fit_fill = 0;          // slots / expected slots
        const char* inner_hold_reason = "inner-not-settled";
    };
    struct Output {
        State state = State::Off;
        double offset_us = 0, delta_us = 0;
        // Run99 logging truth: what the fit wanted, what is
        // still in flight inside the fit window, and the
        // pre-slew delta. Desired is post-clamp; clamp_hit
        // says the unclamped desire was beyond +-3 ms.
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
    double in_flight_us() const { return in_flight_us_; }

    Output tick(const Input& in) {
        Output out; out.offset_us = offset_us_;
        if (mode_pct_ == 0) { out.state = State::Off; return out; }
        const double target = mode_pct_ / 100.0;
        out.error_pp = (in.late_frac - target) * 100.0;
        // Binomial 2-sigma deadband, widened x1.5 burstiness,
        // floor 0.5 pp.
        const double sigma = in.total
            ? std::sqrt(target * (1 - target) / in.total) : 0.01;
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
        // Watchdog (run96 armed on fit path too): late far
        // above target while offset went toward less slack =
        // sign/fighting failure, whatever the fit claims.
        if (in.window_valid && in.fill >= kMinFill &&
            in.late_frac > target + 0.02 && offset_us_ < 0)
            return disarm("late>+2pp-with-negative-offset");
        // Severe/repeat log-only: no target kickback.
        // Run99: the freeze-cycle watchdog is deleted, not
        // wired. Its counter was never incremented by any
        // caller (count_cycle never passed true), so it was
        // dead code claiming a safety net that did not exist.
        // Holding is loud via state + hold_reason in the log.
        auto hold = [&](const char* why) {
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
        if (in.fit_valid) {
            // Run96 population gates, no forced valid/fill:
            // slots must cover half the expected population and
            // missing strips stay <=10% or the fit holds loud.
            if (in.fit_n < 600) return hold("fit-population-low");
            if (in.fit_fill < 0.5) return hold("fit-fill-low");
            if (in.fit_missing_frac > 0.10)
                return hold("fit-missing-heavy");
            if (in.fit_lock_offset_n < kMinLockOffsetSeconds)
                return hold("lock-offset-low");
        } else {
            if (!in.window_valid) return hold("window-invalid");
            if (in.fill < kMinFill) return hold("window-filling");
        }
        if (in.fit_valid) {
            // Direct quantile setpoint: desired total offset =
            // current + raw shift - in-flight already applied
            // inside fit window (anti-windup accounting).
            if (last_tick_s_ > 0 && in.now_s > last_tick_s_)
                in_flight_us_ *= std::max(0.0, 1.0 - (in.now_s - last_tick_s_) / 10.0);  // fit window length
            last_tick_s_ = in.now_s;
            const double desired_raw =
                offset_us_ + in.fit_raw_offset_us - in_flight_us_;
            const double desired = std::clamp(
                desired_raw, -kOffsetClampUs, kOffsetClampUs);
            const double want_delta = desired - offset_us_;
            out.desired_us = desired;
            out.in_flight_us = in_flight_us_;
            out.want_delta_us = want_delta;
            // Run99 clamp truth: saturation is CLAMPED, never
            // masked as deadband. Missing-frac >= target makes
            // the quantile unreachable, desired_raw pins beyond
            // the clamp, and the offset sits at +-3 ms forever;
            // that must read CLAMPED with clamp_hit set so the
            // event line fires on the fit path too.
            out.clamp_hit = std::fabs(desired_raw) > kOffsetClampUs;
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
                         std::fabs(offset_us_) >= kOffsetClampUs)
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
        // Anti-windup: offset applied inside 60s window not yet
        // fully reflected in late_frac; decay in-flight linearly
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
                                -kOffsetClampUs, kOffsetClampUs);
        out.delta_us = offset_us_ - before;
        in_flight_us_ += out.delta_us;
        out.offset_us = offset_us_;
        out.want_delta_us = delta;
        out.desired_us = offset_us_;
        out.in_flight_us = in_flight_us_;
        if (std::fabs(offset_us_) >= kOffsetClampUs) {
            // Clamp-hold, never disarm-ramp (run99 deleted the
            // dead kMaxClampTicks counter that claimed to).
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
    // Escape-zone guard: slack target out of <=2.5 / >=14 ms.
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
    }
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
        const bool mismatch =
            commanded.load() != running.load() ||
            running.load() != lt.mode_pct();
        if (!mismatch) { mismatch_s_.store(0); return false; }
        return mismatch_s_.fetch_add(1) + 1 > 2;
    }
    unsigned mismatch_s() const { return mismatch_s_.load(); }
    bool wiring_fault(const LateTarget& lt) const {
        return mismatch_s_.load() > 2 ||
            running.load() != lt.mode_pct();
    }
  private:
    std::atomic<unsigned> mismatch_s_{0};
};
}  // namespace display
