#pragma once
// Phase AUTO margin regulator (run 77, gated, default MANUAL).
//
// Alex's correction to run 76: do not discover the tearing edge by
// probing into it. The picture already measures distance to that
// edge every window - strip span p95 and the adopt-margin tail - so
// AUTO is a slow outer loop that computes the beam-slack setpoint
// from those measurements and hands it to the existing estimator.
// The estimator remains the only loop actuating trim (median slack,
// SCHED ACQUIRE/TRACK); this loop only writes its setpoint, at most
// one slew-limited step per dwell, and freezes whenever the inner
// loop is acquiring. Cascade control: fast inner, slow outer, no
// competition for trim and no tearing-probe limit cycle.
//
// Setpoint arithmetic, from the 2026-12-12 measured points:
//   - SCHED Phase 0 held clean: target 6.0 ms, span p95 11.7 ms,
//     margin p50 -1..-2.8 ms, severe 1-6/5 s. Span geometry alone
//     therefore prices the target at span_p95 - 5.7 ms: span
//     compression earns a later phase automatically, span growth
//     prices it earlier, no dial guessing either way.
//   - Margin tail: pic margin p10, setpoint -5.2 ms. Margin moves
//     ~1:1 with target, so the margin-priced target is
//     current + (setpoint - tail_ema). At the clean point the tail
//     sits near the setpoint and this term is ~the current target;
//     at true Phase -3 (margin p50 -5..-6, tail far below setpoint)
//     it prices the target back up near 6 ms. The desired target is
//     the MAX of the span price and the margin price: either
//     measurement can demand more headroom, neither can spend the
//     other's. That is the whole regulator - no clean-window credit,
//     no learned floor, no probe.
//   - Banding (span 15.3 ms, 0.92 refresh, severe ~0, repeat
//     16-27%) prices at the 9 ms cap from span alone, which is the
//     correct direction: that failure was phase far from where the
//     span geometry puts it, and the regulator walks it back.
//
// Bounds 3.5..9.0 ms absolute. The floor is Phase -2.5 equivalent;
// reaching it requires span p95 <= 9.2 ms AND a margin tail at
// setpoint there, i.e. measured headroom, never optimism. MANUAL
// (default) is today's dial exactly, stored untouched while AUTO
// runs; AUTO owns an absolute target, not a dial offset, because
// the Slack Floor walk moving 4<->6 ms under an offset would move
// the operating point with it.
//
// Motion rules (the anti-wobble contract):
//   - Observations are 5 s windows, EMA-smoothed (alpha 0.35, ~3
//     windows) so one noisy window cannot move the setpoint.
//   - Deadband 200 us: desired within it of current = hold.
//   - Slew: at most 250 us per step toward desired (500 us for a
//     safety raise when desired is >=1 ms above current or the tail
//     is emergency-deep), then a 15 s dwell. Each step requests
//     SCHED re-acquire (tracking gain would take ~50 s to slew
//     0.5 ms and the outer loop would judge the slew), and the
//     outer loop freezes while ACQUIRE runs and until slack is
//     back within 1 ms of target in TRACK.
//   - Lowering (latency direction) additionally requires the last
//     window not already tearing badly (severe/repeat guard):
//     computed headroom does not override a picture that disagrees.
//     Raising is never guarded - safer is always allowed.
//   - Eligibility: TEAR front, racing live, Camera Lock not
//     engaged, CURRENT estimator, SCHED TRACK, enough pictures,
//     valid span + margin. Anything else freezes the setpoint
//     where it is; it never drifts on stale measurements.
//   - Pipeline config changes clear the EMAs and dwell 20 s: span
//     and margin populations straddling a toggle price nothing.
//   - 1 s emergency: severe >= 20 in one second raises 500 us at
//     once (10 s post-step dwell still applies). This is a guard,
//     not the seeking mechanism.
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace display {

inline constexpr double kPhaseAutoMinUs = 3500;
inline constexpr double kPhaseAutoMaxUs = 9000;
inline constexpr double kPhaseAutoSpanAllowanceUs = 5700;
inline constexpr double kPhaseAutoMarginTailSetpointUs = -5200;
inline constexpr double kPhaseAutoEmaAlpha = 0.35;
inline constexpr double kPhaseAutoDeadbandUs = 200;
inline constexpr double kPhaseAutoSlewUs = 250;
inline constexpr double kPhaseAutoSafetySlewUs = 500;
inline constexpr double kPhaseAutoDwellS = 15;
inline constexpr double kPhaseAutoEmergencyDwellS = 10;
inline constexpr double kPhaseAutoDisturbanceDwellS = 20;
inline constexpr unsigned kPhaseAutoEmergencySeverePerSecond = 20;
inline constexpr double kPhaseAutoEmergencyTailUs = -7000;
// Lowering guard only (never blocks a raise): do not spend computed
// headroom into a window that is already tearing/banding badly.
inline constexpr unsigned kPhaseAutoLowerMaxSevere = 12;
inline constexpr double kPhaseAutoLowerMaxRepeatFrac = 0.08;

// Span-priced target: the Phase-0 geometry generalised. No usable
// span prices at today's 6 ms.
inline double phase_auto_span_target_us(double span_p95_us) {
    if (span_p95_us <= 0) return 6000;
    return std::clamp(span_p95_us - kPhaseAutoSpanAllowanceUs,
                      kPhaseAutoMinUs, kPhaseAutoMaxUs);
}

// Enabling starts at the span-priced Phase-0 equivalent, clamped
// conservative: never inherit a parked manual -3/-6, never start
// at the cap on a fat-span transient either - the regulator walks
// from here on measured windows.
inline double phase_auto_initial_target_us(double span_p95_us) {
    if (span_p95_us <= 0) return 6000;
    return std::clamp(span_p95_us - kPhaseAutoSpanAllowanceUs,
                      5500.0, 7000.0);
}

// Margin-priced target: shift the current target by the tail's
// distance from setpoint (margin moves ~1:1 with target).
inline double phase_auto_margin_target_us(double current_us,
                                          double margin_tail_us) {
    return std::clamp(
        current_us + (kPhaseAutoMarginTailSetpointUs - margin_tail_us),
        kPhaseAutoMinUs, kPhaseAutoMaxUs);
}

class PhaseAuto {
  public:
    enum class Action { None, Adjust, Hold };
    enum class Reason {
        None, Span, Margin, Emergency, Deadband, Dwell, Frozen,
        Guard, Ineligible
    };
    struct Observation {
        bool eligible = false;  // TEAR front, racing, no camlock (either estimator, run 82)
        bool settled = false;   // SCHED TRACK (inner loop holding)
        double span_p95_us = -1;
        double margin_tail_us = 1e18;  // pic margin p10 this window
        double slack_error_us = 0;     // median slack - target
        unsigned severe = 0;           // this 5 s window
        unsigned pictures = 0;
        unsigned presented_total = 0;
        unsigned presented_repeat = 0;  // 2x + 3x+
    };
    struct Event {
        Action action = Action::None;
        Reason reason = Reason::None;
        double from_us = 0;
        double to_us = 0;
        double desired_us = 0;
        double span_ema_us = -1;
        double margin_tail_ema_us = 1e18;
    };

    void enable(double now_s, double span_p95_us) {
        enabled_ = true;
        target_us_ = phase_auto_initial_target_us(span_p95_us);
        desired_us_ = target_us_;
        span_ema_us_ = -1;
        margin_tail_ema_us_ = 1e18;
        last_step_s_ = now_s;
        hold_until_s_ = now_s + kPhaseAutoDwellS;
        last_reason_ = Reason::None;
    }
    void disable() { enabled_ = false; }
    // Pipeline/mode disturbance: populations straddling it price
    // nothing. Clear the EMAs, dwell, then re-measure fresh.
    void note_disturbance(double now_s) {
        span_ema_us_ = -1;
        margin_tail_ema_us_ = 1e18;
        hold_until_s_ = std::max(hold_until_s_,
                                 now_s + kPhaseAutoDisturbanceDwellS);
    }

    bool enabled() const { return enabled_; }
    double target_us() const { return target_us_; }
    double desired_us() const { return desired_us_; }
    double span_ema_us() const { return span_ema_us_; }
    double margin_tail_ema_us() const { return margin_tail_ema_us_; }
    Reason last_reason() const { return last_reason_; }

    // 1 s emergency guard: a severe rate already exploding raises
    // the setpoint 500 us without waiting for the 5 s window. The
    // post-step dwell still applies so a slew transient cannot
    // ratchet it.
    Event tick_second(double now_s, bool eligible, unsigned severe_1s) {
        if (!enabled_ || !eligible ||
            severe_1s < kPhaseAutoEmergencySeverePerSecond ||
            now_s - last_step_s_ < kPhaseAutoEmergencyDwellS)
            return event(Action::None, Reason::None);
        return step(now_s, kPhaseAutoSafetySlewUs, Reason::Emergency);
    }

    // One judged 5 s window: update the measurement EMAs, price the
    // desired setpoint, and slew one bounded step toward it if the
    // inner loop is holding and the dwell has passed.
    Event tick(double now_s, const Observation& o) {
        if (!enabled_) return event(Action::None, Reason::None);
        if (!o.eligible || o.pictures < 100 || o.presented_total < 100 ||
            o.span_p95_us <= 0 || o.margin_tail_us > 1e17) {
            last_reason_ = Reason::Ineligible;
            return event(Action::Hold, Reason::Ineligible);
        }
        // Freeze during ACQUIRE / unheld phase for the latency
        // direction: measurements taken while the inner loop is
        // slewing price the slew, not the setpoint. Run 82: the
        // freeze was total, and flown with LSQ (ineligible) +
        // SCHED stuck ACQUIRE, AUTO held 6.26 ms while slack
        // walked 7.7->3.5 ms and severe rose 0->21 - a regulator
        // that cannot raise headroom while tearing is decoration.
        // EMAs now always update on eligible windows; a frozen
        // inner loop may still receive a safety RAISE (desired
        // above target by >deadband, dwell-bound, slew-limited),
        // never a lowering.
        const bool frozen = !o.settled ||
                            std::fabs(o.slack_error_us) > 1000;
        // Only the tearing side (slack far below target) earns
        // the frozen raise; a merely-unsettled window with slack
        // near/above target still freezes total, EMAs included,
        // so slew garbage cannot price a raise.
        if (frozen && o.slack_error_us > -1000) {
            last_reason_ = Reason::Frozen;
            return event(Action::Hold, Reason::Frozen);
        }

        span_ema_us_ = span_ema_us_ < 0
                           ? o.span_p95_us
                           : span_ema_us_ + kPhaseAutoEmaAlpha *
                                                 (o.span_p95_us - span_ema_us_);
        margin_tail_ema_us_ =
            margin_tail_ema_us_ > 1e17
                ? o.margin_tail_us
                : margin_tail_ema_us_ +
                      kPhaseAutoEmaAlpha *
                          (o.margin_tail_us - margin_tail_ema_us_);

        const double span_price = phase_auto_span_target_us(span_ema_us_);
        const double margin_price =
            phase_auto_margin_target_us(target_us_, margin_tail_ema_us_);
        desired_us_ = std::round(std::max(span_price, margin_price) / 100.0) *
                      100.0;
        const Reason price_reason =
            margin_price > span_price ? Reason::Margin : Reason::Span;

        const double delta = desired_us_ - target_us_;
        if (frozen && delta <= kPhaseAutoDeadbandUs) {
            last_reason_ = Reason::Frozen;
            return event(Action::Hold, Reason::Frozen);
        }
        if (std::fabs(delta) <= kPhaseAutoDeadbandUs) {
            last_reason_ = Reason::Deadband;
            return event(Action::Hold, Reason::Deadband);
        }
        if (now_s < hold_until_s_) {
            last_reason_ = Reason::Dwell;
            return event(Action::Hold, Reason::Dwell);
        }
        if (delta < 0) {
            // Latency direction: computed headroom, but not into a
            // picture already tearing/banding badly.
            const double repeat_frac =
                double(o.presented_repeat) / double(o.presented_total);
            if (o.severe > kPhaseAutoLowerMaxSevere ||
                repeat_frac > kPhaseAutoLowerMaxRepeatFrac) {
                last_reason_ = Reason::Guard;
                return event(Action::Hold, Reason::Guard);
            }
            return step(now_s, std::max(delta, -kPhaseAutoSlewUs),
                        price_reason);
        }
        const bool safety = delta >= 1000 ||
                            margin_tail_ema_us_ <= kPhaseAutoEmergencyTailUs;
        return step(now_s,
                    std::min(delta, safety ? kPhaseAutoSafetySlewUs
                                           : kPhaseAutoSlewUs),
                    price_reason);
    }

  private:
    Event event(Action action, Reason reason) const {
        Event e;
        e.action = action;
        e.reason = reason;
        e.from_us = e.to_us = target_us_;
        e.desired_us = desired_us_;
        e.span_ema_us = span_ema_us_;
        e.margin_tail_ema_us = margin_tail_ema_us_;
        return e;
    }
    Event step(double now_s, double delta_us, Reason reason) {
        Event e = event(Action::Adjust, reason);
        e.from_us = target_us_;
        target_us_ = std::clamp(target_us_ + delta_us, kPhaseAutoMinUs,
                                kPhaseAutoMaxUs);
        e.to_us = target_us_;
        if (e.to_us == e.from_us) e.action = Action::Hold;
        last_step_s_ = now_s;
        hold_until_s_ = now_s + kPhaseAutoDwellS;
        last_reason_ = reason;
        return e;
    }

    bool enabled_ = false;
    double target_us_ = 6000;
    double desired_us_ = 6000;
    double span_ema_us_ = -1;
    double margin_tail_ema_us_ = 1e18;
    double last_step_s_ = 0;
    double hold_until_s_ = 0;
    Reason last_reason_ = Reason::None;
};

inline const char* phase_auto_reason_name(PhaseAuto::Reason r) {
    switch (r) {
        case PhaseAuto::Reason::Span: return "span";
        case PhaseAuto::Reason::Margin: return "margin";
        case PhaseAuto::Reason::Emergency: return "emergency";
        case PhaseAuto::Reason::Deadband: return "deadband";
        case PhaseAuto::Reason::Dwell: return "dwell";
        case PhaseAuto::Reason::Frozen: return "frozen-acquire";
        case PhaseAuto::Reason::Guard: return "guard";
        case PhaseAuto::Reason::Ineligible: return "ineligible";
        case PhaseAuto::Reason::None: return "none";
    }
    return "none";
}

}  // namespace display
