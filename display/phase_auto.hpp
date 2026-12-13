#pragma once
// Adaptive Phase AUTO (run 76, gated, default MANUAL): seek the
// closest TEAR front-buffer phase the measured picture can hold,
// instead of asking the pilot to guess a fixed Phase Target dial.
//
// The controller owns an absolute beam-slack target, not an offset
// from the Slack Floor walk. That distinction matters: the walk can
// move 4 <-> 6 ms on late flips/clean seconds, and an offset that was
// safe on the 6 ms level becomes the flown -3 ms banding point if the
// level tightens to 4 ms underneath it. AUTO therefore replaces the
// dial while enabled; MANUAL remains the stored dial exactly.
//
// Measured geometry that sets the budgets (2026-12-12, SCHED):
//   - Phase 0 held: target 6.0 ms, span p95 ~11.7 ms, margin p50
//     -1..-2.8 ms, severe 1-6/5 s, presented 2x ~0-4%. This is the
//     clean operating point AUTO starts from and probes below.
//   - True Phase -3: target 3.0 ms, consistent strip bands. A 0.5 ms
//     probe is therefore the step: -1 may be reachable, -3 is not at
//     today's span, and AUTO must discover that by budget, not dial.
//   - Banding with severe ~0: span p95 15.3 ms (0.92 refresh),
//     presented 2x 16-27%, burst high. Severe alone cannot judge
//     phase; repeat/burst cadence and span/refresh are budget inputs.
//   - Phase -6: severe 63 -> 123/5 s, then slack wrapped. Emergency
//     backoff must not wait for two polite 5 s windows.
//
// Control shape: extremum seeking with asymmetric hysteresis.
// Probe 0.5 ms closer only after repeated clean, settled 5 s windows
// and a dwell long enough for SCHED to move the phase. Back off
// 0.5 ms after two bad windows, 1.0 ms immediately on an emergency
// window/second. A failed target is remembered as a floor: AUTO does
// not probe back into it until the memory decays (5 min per 0.5 ms)
// or measured span p95 improves by >0.7 ms, so it cannot limit-cycle
// around the banding edge every pack minute. Span also sets a hard
// floor, clamp(span_p95 - 8.2 ms, 3.0, 6.0) ms: at span 11.7 ms the
// floor is 3.5 ms (Phase -2.5 equivalent), at span 13 ms it is
// 4.8 ms, and only a genuinely compressed span earns a lower target.
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace display {

inline constexpr double kPhaseAutoStepUs = 500;
inline constexpr double kPhaseAutoEmergencyStepUs = 1000;
inline constexpr double kPhaseAutoMinUs = 3000;
inline constexpr double kPhaseAutoMaxUs = 9000;
inline constexpr double kPhaseAutoDwellS = 20;
inline constexpr double kPhaseAutoEmergencyDwellS = 10;
inline constexpr double kPhaseAutoProbeCooldownS = 120;
inline constexpr double kPhaseAutoFloorMemoryS = 300;
inline constexpr unsigned kPhaseAutoCleanWindows = 3;
inline constexpr unsigned kPhaseAutoCleanAfterBackoff = 6;
inline constexpr unsigned kPhaseAutoBadWindows = 2;
// Budgets per 5 s window. Clean is stricter than bad on every axis;
// the neutral band between them is the hysteresis that keeps noise
// from alternating probe/backoff.
inline constexpr unsigned kPhaseAutoCleanSevere = 8;
inline constexpr unsigned kPhaseAutoBadSevere = 12;
inline constexpr unsigned kPhaseAutoEmergencySevere = 40;
inline constexpr unsigned kPhaseAutoEmergencySeverePerSecond = 20;
inline constexpr double kPhaseAutoCleanRepeatFrac = 0.05;
inline constexpr double kPhaseAutoBadRepeatFrac = 0.08;
inline constexpr double kPhaseAutoEmergencyRepeatFrac = 0.20;
inline constexpr double kPhaseAutoCleanBurstFrac = 0.06;
inline constexpr double kPhaseAutoBadBurstFrac = 0.10;
inline constexpr double kPhaseAutoCleanMarginUs = -3200;
inline constexpr double kPhaseAutoBadMarginUs = -3500;
inline constexpr double kPhaseAutoEmergencyMarginUs = -5000;
inline constexpr double kPhaseAutoCleanSpanRatio = 0.78;
inline constexpr double kPhaseAutoBadSpanRatio = 0.82;
inline constexpr double kPhaseAutoEmergencySpanRatio = 0.90;

inline double phase_auto_span_floor_us(double span_p95_us) {
    if (span_p95_us <= 0) return 5500;
    return std::clamp(span_p95_us - 8200, kPhaseAutoMinUs, 6000.0);
}

inline double phase_auto_initial_target_us(double span_p95_us) {
    if (span_p95_us <= 0) return 6000;
    return std::clamp(span_p95_us - 5700, 5500.0, 7000.0);
}

class PhaseAuto {
  public:
    enum class Action { None, Probe, Backoff, Hold };
    enum class Reason {
        None, Clean, Severe, Banding, Margin, Span, Emergency,
        Floor, PredictedMargin, Ineligible, Dwell, Cooldown
    };
    struct Observation {
        bool eligible = false;   // TEAR front, racing, no camlock
        bool settled = false;    // phase actually held (SCHED TRACK)
        double span_p95_us = -1;
        double margin_p50_us = -1;
        double slack_error_us = 0;  // median slack - target
        double refresh_us = 16667;
        unsigned severe = 0;        // this 5 s window
        unsigned pictures = 0;      // margin samples this window
        unsigned presented_total = 0;
        unsigned presented_repeat = 0;  // 2x + 3x+
        unsigned presented_burst = 0;
    };
    struct Event {
        Action action = Action::None;
        Reason reason = Reason::None;
        double from_us = 0;
        double to_us = 0;
        double floor_us = 0;
        unsigned clean_windows = 0;
        unsigned bad_windows = 0;
    };

    void enable(double now_s, double span_p95_us) {
        enabled_ = true;
        target_us_ = phase_auto_initial_target_us(span_p95_us);
        learned_floor_us_ = 0;
        learned_floor_span_us_ = -1;
        floor_decay_at_s_ = 0;
        clean_windows_ = bad_windows_ = 0;
        required_clean_ = kPhaseAutoCleanWindows;
        last_step_s_ = now_s;
        probe_after_s_ = now_s + kPhaseAutoDwellS;
        last_reason_ = Reason::None;
    }
    void disable() {
        enabled_ = false;
        clean_windows_ = bad_windows_ = 0;
    }
    // A pipeline/mode disturbance: observations straddling it do not
    // judge the target. Learned floor survives; span improvement can
    // still retire it in tick().
    void note_disturbance(double now_s) {
        clean_windows_ = bad_windows_ = 0;
        probe_after_s_ = std::max(probe_after_s_, now_s + kPhaseAutoDwellS);
    }

    bool enabled() const { return enabled_; }
    double target_us() const { return target_us_; }
    double learned_floor_us() const { return learned_floor_us_; }
    unsigned clean_windows() const { return clean_windows_; }
    unsigned bad_windows() const { return bad_windows_; }
    Reason last_reason() const { return last_reason_; }
    double floor_us(double span_p95_us) const {
        return std::max(phase_auto_span_floor_us(span_p95_us),
                        learned_floor_us_);
    }

    // One-second emergency path: a severe rate that is already
    // banding/exploding does not wait for the 5 s aggregate. The
    // dwell still applies, so the slew transient right after a step
    // cannot instantly reverse it; 10 s is enough for SCHED to show
    // whether the new target itself is the problem.
    Event tick_second(double now_s, bool eligible, unsigned severe_1s) {
        if (!enabled_ || !eligible ||
            severe_1s < kPhaseAutoEmergencySeverePerSecond ||
            now_s - last_step_s_ < kPhaseAutoEmergencyDwellS)
            return event(Action::None, Reason::None);
        return backoff(now_s, kPhaseAutoEmergencyStepUs, Reason::Emergency);
    }

    // One judged 5 s window.
    Event tick(double now_s, const Observation& o) {
        if (!enabled_) return event(Action::None, Reason::None);
        decay_floor(now_s, o.span_p95_us);
        if (!o.eligible || o.pictures < 100 || o.presented_total < 100) {
            clean_windows_ = bad_windows_ = 0;
            last_reason_ = Reason::Ineligible;
            return event(Action::Hold, Reason::Ineligible);
        }

        const double repeat_frac =
            double(o.presented_repeat) / double(o.presented_total);
        const double burst_frac =
            double(o.presented_burst) / double(o.presented_total);
        const double span_ratio = o.span_p95_us > 0 && o.refresh_us > 0
                                      ? o.span_p95_us / o.refresh_us
                                      : 1.0;
        const bool emergency =
            o.severe >= kPhaseAutoEmergencySevere ||
            repeat_frac >= kPhaseAutoEmergencyRepeatFrac ||
            o.margin_p50_us <= kPhaseAutoEmergencyMarginUs ||
            (span_ratio >= kPhaseAutoEmergencySpanRatio &&
             repeat_frac >= 0.12);
        if (emergency) {
            if (now_s - last_step_s_ < kPhaseAutoEmergencyDwellS) {
                last_reason_ = Reason::Dwell;
                return event(Action::Hold, Reason::Dwell);
            }
            return backoff(now_s, kPhaseAutoEmergencyStepUs,
                           Reason::Emergency, o.span_p95_us);
        }

        // Windows inside the post-step dwell judge the slew, not the
        // target. They neither earn a probe nor count as bad; the
        // emergency path above is the only early exit.
        if (now_s - last_step_s_ < kPhaseAutoDwellS) {
            clean_windows_ = bad_windows_ = 0;
            last_reason_ = Reason::Dwell;
            return event(Action::Hold, Reason::Dwell);
        }

        Reason bad_reason = Reason::None;
        if (o.severe > kPhaseAutoBadSevere) bad_reason = Reason::Severe;
        else if (repeat_frac > kPhaseAutoBadRepeatFrac ||
                 burst_frac > kPhaseAutoBadBurstFrac)
            bad_reason = Reason::Banding;
        else if (o.margin_p50_us < kPhaseAutoBadMarginUs)
            bad_reason = Reason::Margin;
        else if (span_ratio > kPhaseAutoBadSpanRatio)
            bad_reason = Reason::Span;

        if (bad_reason != Reason::None) {
            clean_windows_ = 0;
            last_reason_ = bad_reason;
            if (++bad_windows_ >= kPhaseAutoBadWindows)
                return backoff(now_s, kPhaseAutoStepUs, bad_reason,
                               o.span_p95_us);
            return event(Action::Hold, bad_reason);
        }
        bad_windows_ = 0;

        const bool clean =
            o.settled && std::fabs(o.slack_error_us) <= 1000 &&
            o.severe <= kPhaseAutoCleanSevere &&
            repeat_frac <= kPhaseAutoCleanRepeatFrac &&
            burst_frac <= kPhaseAutoCleanBurstFrac &&
            o.margin_p50_us >= kPhaseAutoCleanMarginUs &&
            span_ratio <= kPhaseAutoCleanSpanRatio;
        if (!clean) {
            // Neutral hysteresis band: not bad enough to retreat,
            // not clean enough to earn a closer probe.
            clean_windows_ = 0;
            last_reason_ = Reason::None;
            return event(Action::Hold, Reason::None);
        }

        if (++clean_windows_ < required_clean_) {
            last_reason_ = Reason::Clean;
            return event(Action::Hold, Reason::Clean);
        }
        if (now_s < probe_after_s_) {
            clean_windows_ = required_clean_;
            last_reason_ = Reason::Cooldown;
            return event(Action::Hold, Reason::Cooldown);
        }

        const double candidate = target_us_ - kPhaseAutoStepUs;
        const double floor = floor_us(o.span_p95_us);
        if (candidate < floor) {
            clean_windows_ = required_clean_;
            last_reason_ = Reason::Floor;
            Event e = event(Action::Hold, Reason::Floor);
            e.floor_us = floor;
            return e;
        }
        // Margin moves ~1:1 with target. Do not probe into a
        // predicted budget violation and then spend a backoff
        // discovering arithmetic.
        if (o.margin_p50_us - kPhaseAutoStepUs < kPhaseAutoBadMarginUs) {
            clean_windows_ = required_clean_;
            last_reason_ = Reason::PredictedMargin;
            return event(Action::Hold, Reason::PredictedMargin);
        }

        Event e = event(Action::Probe, Reason::Clean);
        e.from_us = target_us_;
        target_us_ = candidate;
        e.to_us = target_us_;
        e.floor_us = floor;
        clean_windows_ = bad_windows_ = 0;
        required_clean_ = kPhaseAutoCleanWindows;
        last_step_s_ = now_s;
        probe_after_s_ = now_s + kPhaseAutoDwellS;
        last_reason_ = Reason::Clean;
        e.clean_windows = clean_windows_;
        e.bad_windows = bad_windows_;
        return e;
    }

  private:
    Event event(Action action, Reason reason) const {
        Event e;
        e.action = action;
        e.reason = reason;
        e.from_us = e.to_us = target_us_;
        e.floor_us = learned_floor_us_;
        e.clean_windows = clean_windows_;
        e.bad_windows = bad_windows_;
        return e;
    }
    Event backoff(double now_s, double step_us, Reason reason,
                  double span_p95_us = -1) {
        Event e = event(Action::Backoff, reason);
        e.from_us = target_us_;
        target_us_ = std::min(kPhaseAutoMaxUs, target_us_ + step_us);
        e.to_us = target_us_;
        // Remember the retreat point as the floor. Probing below it
        // again requires memory decay or a measured span improvement.
        learned_floor_us_ = target_us_;
        learned_floor_span_us_ = span_p95_us;
        floor_decay_at_s_ = now_s + kPhaseAutoFloorMemoryS;
        e.floor_us = learned_floor_us_;
        clean_windows_ = bad_windows_ = 0;
        required_clean_ = kPhaseAutoCleanAfterBackoff;
        last_step_s_ = now_s;
        probe_after_s_ = now_s + kPhaseAutoProbeCooldownS;
        last_reason_ = reason;
        e.clean_windows = clean_windows_;
        e.bad_windows = bad_windows_;
        if (e.to_us == e.from_us) e.action = Action::Hold;
        return e;
    }
    void decay_floor(double now_s, double span_p95_us) {
        if (learned_floor_us_ <= 0) return;
        if (learned_floor_span_us_ > 0 && span_p95_us > 0 &&
            span_p95_us < learned_floor_span_us_ - 700) {
            learned_floor_us_ = 0;
            learned_floor_span_us_ = -1;
            floor_decay_at_s_ = 0;
            return;
        }
        if (floor_decay_at_s_ > 0 && now_s >= floor_decay_at_s_) {
            learned_floor_us_ -= kPhaseAutoStepUs;
            if (learned_floor_us_ <= kPhaseAutoMinUs) {
                learned_floor_us_ = 0;
                learned_floor_span_us_ = -1;
                floor_decay_at_s_ = 0;
            } else {
                floor_decay_at_s_ = now_s + kPhaseAutoFloorMemoryS;
            }
        }
    }

    bool enabled_ = false;
    double target_us_ = 6000;
    double learned_floor_us_ = 0;
    double learned_floor_span_us_ = -1;
    double floor_decay_at_s_ = 0;
    double last_step_s_ = 0;
    double probe_after_s_ = 0;
    unsigned clean_windows_ = 0;
    unsigned bad_windows_ = 0;
    unsigned required_clean_ = kPhaseAutoCleanWindows;
    Reason last_reason_ = Reason::None;
};

inline const char* phase_auto_reason_name(PhaseAuto::Reason r) {
    switch (r) {
        case PhaseAuto::Reason::Clean: return "clean";
        case PhaseAuto::Reason::Severe: return "severe";
        case PhaseAuto::Reason::Banding: return "banding";
        case PhaseAuto::Reason::Margin: return "margin";
        case PhaseAuto::Reason::Span: return "span";
        case PhaseAuto::Reason::Emergency: return "emergency";
        case PhaseAuto::Reason::Floor: return "floor";
        case PhaseAuto::Reason::PredictedMargin: return "predicted-margin";
        case PhaseAuto::Reason::Ineligible: return "ineligible";
        case PhaseAuto::Reason::Dwell: return "dwell";
        case PhaseAuto::Reason::Cooldown: return "cooldown";
        case PhaseAuto::Reason::None: return "neutral";
    }
    return "neutral";
}

}  // namespace display
