#pragma once
// Span-derived beam target + degraded trip criterion
// (display/ar9311_screen.cpp), as pure logic so the maths is tested
// without a display (tools/test/span_target_test.cpp), like
// display/slack_floor.hpp.
//
// Why: at 1080p the measured strip span (strip 0 decoded to last
// strip decoded) is 10.1-11.6 ms, not the 6.8 ms the beam target was
// designed for. With the loosened 6 ms target the adopt margin
// (beam reach of the last strip's first row, less the whole
// picture's decode end) sits at p50 -2.5..-4.3 ms: negative on
// essentially every picture, torn 58-60/s, while no tear is visible
// and presented cadence is mostly 1x. The old degraded trip
// (torn > 2/s, 2 consecutive seconds) therefore trips on geometry,
// not on link instability: 15 trips, 31% degraded duty, latency
// alternating ~36 ms racing / 52-53 ms degraded. That duty cycle is
// the stutter.
//
// Two fixes, separable on the bench:
//
// 1. The trip criterion distinguishes a visible tear from negative
//    margin bookkeeping. A margin a few ms negative at this span is
//    structural - the last strip lands after the beam passed its
//    first row on every picture, torn or not as far as the eye
//    reads it - and must never trip degraded mode by itself, at any
//    rate. Only a severe tear counts: margin at or below
//    kSevereTearMarginUs (-8 ms, about half a refresh past the
//    boundary - the bottom band a whole refresh stale, which is
//    link/phase instability, not span geometry). Refused pictures
//    (gated mode) keep their old budget. Trip hysteresis is
//    unchanged: 2 consecutive bad seconds, 5 s hold, 10 s restore
//    grace. Structural tears are still counted and logged
//    (torn-all), so the margin distribution stays visible; they
//    just do not suspend racing. Slack Floor's clean-second rule
//    reads the severe count for the same reason: zero structural
//    tears is unearnable at 1080p span and would block every
//    step-down forever, while a severe tear is real pressure.
//
// 2. Span Target (DISPLAY > ADVANCED, default OFF = today's
//    behaviour exactly): the beam target derives from the measured
//    span distribution, target = clamp(span_p95 - 4 ms, 4, 8) ms
//    (phase-compensation-reliability section 4: feasible target is
//    span less the beam-reach allowance; 8 ms cap bounds the
//    latency cost at +2 ms over the loosened 6 ms). p95, not the
//    mean/EWMA: the target must cover the tail that tears, and a
//    mean-derived target re-tears on every above-average picture.
//    The derived value only ever raises the adaptive walk's level
//    (max(level, derived)): a late flip still loosens to 6 ms, and
//    if the walk is above the derived value the walk wins. It
//    quantises to 0.5 ms so the camera-lock anchor is not shifted
//    by distribution noise every second. Genlock keeps its 4/6 ms
//    semantics: the derived raise does not apply while it is on,
//    as Slack Floor steps below 4 ms pause under it. It also does
//    not apply in TEAR front-buffer mode (run 25): flown there
//    with Camera Lock on, Span Target ON worsened the tearing.
//    That flight predates the cam-lock anchor-shift sign fix
//    (display/cam_lock.hpp: a target raise phased strip 0 later
//    by the raise instead of earlier), which may have caused the
//    worsening; the guard stays until front mode is re-measured
//    with the fix, and Phase Target below is the front-mode knob.
//    Gated mode keeps Span Target.
//
// 3. Phase Target (DISPLAY > ADVANCED, run 29): in TEAR
//    front-buffer mode, a dial on the beam target, -6..+8 ms in
//    1 ms steps, replacing run 25's Front Phase fixed +3.0 ms
//    toggle. 0 is today's behaviour exactly (Front Phase OFF);
//    +3 is Front Phase ON exactly, and a stored front_phase=1
//    migrates to +3 (resolve_phase_target_ms below; the legacy
//    key is kept and mirrored at +3 so a rollback build still
//    reads its toggle). Positive phases strip 0 earlier against
//    the beam: pic margin rises ~1 ms per step and latency
//    rises with it. Negative phases strip 0 later: latency
//    falls, margin falls, tearing deepens. The range is set by
//    measurement, not a model: flown front-buffer margin p50
//    -1.9..-4.4 ms (typically -2.5..-3.5), and the aim now is
//    margin p50 +3..+5 ms - the comparator build's 3-5 ms
//    before scanout, low-30s ms average glass at the same 2 ms
//    exposure where this build measured ~42 ms - so +5..+8 is
//    the region under test and -3 is the latency-side control.
//    The screen-lock line logs phase-target with margin
//    p50/min, severe and degraded duty, so each step's A/B is
//    read off one line. Not re-derived live from the margin
//    distribution (a live loop on margin would chase burst
//    noise - severe tears cluster 12-25 in burst windows, 0-5
//    typical). Front mode only: gated/OFF targets are
//    untouched. Camera Lock reads the shifted beam target, so its
//    anchor shifts by the dial through the existing
//    target-moved path. The effective target clamps to
//    0.5..14 ms (the screenlock test hook's range): a negative
//    or refresh-wrapping target would rotate the panel lock's
//    phase forever instead of settling (slack is measured in
//    [0, refresh)), so the dial saturates at the extremes -
//    -4..-6 on the 4 ms level all land on 0.5 ms, +8 on the
//    loosened 6 ms level lands on 14 ms exactly.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

namespace display {

// A tear this deep or deeper is severe (see header). Structural
// margins at 1080p span 10-11.6 ms and target 6 ms measured
// p50 -2.5..-4.3 ms; -8 ms is roughly twice that depth, about
// half a refresh past the boundary.
inline constexpr double kSevereTearMarginUs = -8000;

// Span-derived target: clamp(span_p95 - allowance, base, cap).
inline constexpr double kSpanTargetAllowanceUs = 4000;
inline constexpr double kSpanTargetMinUs = 4000;
inline constexpr double kSpanTargetMaxUs = 8000;
inline constexpr double kSpanTargetStepUs = 500;
// Samples before the p95 means anything (~2 s at 60 fps).
inline constexpr size_t kSpanTargetMinSamples = 120;

// One picture's adopt margin, classified. Clean: the last strip
// beat the beam. Structural: negative but shallow - bookkeeping
// at this span, logged, never trips. Severe: deep enough to be a
// visible, link-driven tear - the degraded budget counts these.
enum class TearClass { Clean, Structural, Severe };
inline TearClass classify_tear(double margin_us) {
    if (margin_us >= 0) return TearClass::Clean;
    if (margin_us <= kSevereTearMarginUs) return TearClass::Severe;
    return TearClass::Structural;
}

// A degraded-mode bad second: severe tears or refused pictures
// over budget. Structural tears are not an input - at 60/s they
// still do not make a bad second. Budgets are the old ones
// (torn > 2, refused > 1), now applied to the severe count.
inline bool degraded_bad_second(unsigned severe_torn, unsigned refused) {
    return severe_torn > 2 || refused > 1;
}

// 4. Tear Fallback (DISPLAY > ADVANCED, run 32) + settle inhibit.
//    Degraded fallback suspends racing into whole-picture timing
//    for the hold (5 s) after 2 consecutive bad seconds; flown
//    2026-12-12, trips clustered at cold start while the margin
//    p50 walked -4.8 -> -1.3 ms during settle (severe 14 ->
//    1-4/window, duty ~6%, latency 28-30 -> 51-53 ms in the
//    hold), so the fallback was firing on the settle transient
//    it then made worse. Two changes, separable on the bench:
//    (a) Tear Fallback ON/OFF, default ON = the trip behaviour
//    above exactly. OFF never trips - TEAR stays front-buffer
//    however deep the severe tears run - and switching OFF
//    mid-hold restores racing at the next tick instead of
//    serving the hold out. Severe/torn counting and logging
//    continue either way, so an OFF pack's log still shows the
//    seconds that would have tripped. (b) Settle inhibit: no
//    trip in the first 10 s after link-up, even with Fallback
//    ON. The anchor is the first judged second (enough 1:1
//    pictures to judge, ~1 s after first pictures) following a
//    gap of over 2.5 s with no judged second - cold start and
//    same-unit relink both land there, where the old grace
//    anchored at mode-set (settings load, long before the link)
//    had already expired. Bad seconds do not accumulate during
//    the inhibit (or the mode-change/restore grace): the count
//    is held at 0, so stale settle tears cannot trip the first
//    second after it lifts - 2 fresh bad seconds are needed.
//    The state machine is pure (run thread only in the screen);
//    the screen mirrors degraded() into the atomic the decoder
//    thread reads.
inline constexpr uint64_t kDegradedGraceUs = 10000000;         // mode change, restore
inline constexpr uint64_t kDegradedSettleInhibitUs = 10000000; // from link-up
inline constexpr uint64_t kJudgedGapUs = 2500000;             // link-up gap

class DegradedFallback {
  public:
    enum class Action { None, Trip, Restore };

    // A judged second arrived. Returns true when this is a
    // link-up (first ever, or after a judged gap) and the settle
    // inhibit (re)started.
    bool note_judged(uint64_t now_us) {
        const bool link_up = last_judged_us_ == 0 ||
                             now_us < last_judged_us_ ||
                             now_us - last_judged_us_ > kJudgedGapUs;
        last_judged_us_ = now_us;
        if (!link_up) return false;
        inhibit_until_us_ = now_us + kDegradedSettleInhibitUs;
        bad_s_ = 0;
        return true;
    }

    // Beam-race mode changed (menu or test hook): degraded
    // clears at once and the grace covers re-convergence. The
    // bad-second count resets too - a stale count from the old
    // mode must not trip the new one after the grace.
    void mode_changed(uint64_t now_us) {
        degraded_ = false;
        bad_s_ = 0;
        grace_until_us_ = now_us + kDegradedGraceUs;
    }

    // One judged second. bad_second is degraded_bad_second over
    // this second's severe/refused counts; hold_s the degraded
    // hold a trip would serve.
    Action tick(uint64_t now_us, bool racing, bool bad_second,
                bool fallback_on, int hold_s) {
        if (racing && degraded_ && (!fallback_on || now_us >= until_us_)) {
            degraded_ = false;
            bad_s_ = 0;
            grace_until_us_ = now_us + kDegradedGraceUs;
            return Action::Restore;
        }
        if (!racing || degraded_) return Action::None;
        if (!fallback_on || now_us < grace_until_us_ ||
            now_us < inhibit_until_us_) {
            bad_s_ = 0;  // no accumulation while trips are held off
            return Action::None;
        }
        if (!bad_second) {
            bad_s_ = 0;
            return Action::None;
        }
        if (++bad_s_ < 2) return Action::None;
        degraded_ = true;
        bad_s_ = 0;
        until_us_ = now_us + uint64_t(hold_s) * 1000000ULL;
        return Action::Trip;
    }

    bool degraded() const { return degraded_; }
    uint64_t until_us() const { return until_us_; }
    unsigned bad_s() const { return bad_s_; }
    bool inhibit_active(uint64_t now_us) const {
        return now_us < inhibit_until_us_;
    }
    double inhibit_remaining_s(uint64_t now_us) const {
        return inhibit_active(now_us)
                   ? double(inhibit_until_us_ - now_us) / 1e6
                   : 0.0;
    }

  private:
    bool degraded_ = false;
    unsigned bad_s_ = 0;  // consecutive bad seconds (trip at 2)
    uint64_t until_us_ = 0;
    uint64_t grace_until_us_ = 0;
    uint64_t inhibit_until_us_ = 0;
    uint64_t last_judged_us_ = 0;
};

// The span distribution: the last ~10 s of span samples (the same
// window shape as the Slack Floor p01 samples). Implausible
// samples (0, or a whole refresh and more - a stall, not a span)
// are dropped, as SpanTracker drops them. Not thread-safe: the
// screen guards it with its own mutex (decoder thread writes,
// run thread reads the p95).
class SpanDistribution {
  public:
    void add(double span_us) {
        if (span_us <= 0 || span_us >= 16667) return;
        samples_.push_back(span_us);
        while (samples_.size() > 600) samples_.pop_front();
    }
    void reset() { samples_.clear(); }
    size_t size() const { return samples_.size(); }
    // The p95, same index convention as the screen lock's log
    // percentiles (sorted[size_t(q * (n - 1))]). -1 until enough
    // samples: a target derived from a handful of pictures is
    // noise, and the walk's level runs meanwhile.
    double p95_us() const { return percentile_us(0.95); }
    // Any percentile, same convention/gate as p95 (run 84 shadow
    // log reads p50/p90/p99; read-only, no control path).
    double percentile_us(double q) const {
        if (samples_.size() < kSpanTargetMinSamples) return -1;
        std::vector<double> sorted(samples_.begin(), samples_.end());
        const size_t i = size_t(q * double(sorted.size() - 1));
        std::nth_element(sorted.begin(), sorted.begin() + i, sorted.end());
        return sorted[i];
    }

  private:
    std::deque<double> samples_;
};

// The derived target for a span p95, quantised to 0.5 ms.
// -1 with no usable p95 (the walk's level stands).
inline double span_derived_target_us(double span_p95_us) {
    if (span_p95_us < 0) return -1;
    const double raw = std::clamp(span_p95_us - kSpanTargetAllowanceUs,
                                  kSpanTargetMinUs, kSpanTargetMaxUs);
    return std::round(raw / kSpanTargetStepUs) * kSpanTargetStepUs;
}

// Phase Target dial (header point 3): -6..+8 ms, 1 ms steps.
// 0 is today (Front Phase OFF), +3 is Front Phase ON.
inline constexpr int kPhaseTargetMinMs = -6;
inline constexpr int kPhaseTargetMaxMs = 8;
inline constexpr int kPhaseTargetLegacyOnMs = 3;
// Effective-target clamp, the screenlock test hook's range
// (/tmp/kestrel-screenlock-target-us accepts 500..14000).
inline constexpr double kPhaseTargetEffMinUs = 500;
inline constexpr double kPhaseTargetEffMaxUs = 14000;

inline int clamp_phase_target_ms(int ms) {
    return std::clamp(ms, kPhaseTargetMinMs, kPhaseTargetMaxMs);
}

// Stored-setting migration: an explicit phase_target_ms always
// wins (0 included - the user turned the dial back to today);
// with none stored, a legacy front_phase=1 becomes +3 and
// anything else 0, so an upgraded unit flies the phase it had.
inline int resolve_phase_target_ms(bool stored_present, int stored_ms,
                                   bool legacy_front_phase_on) {
    if (stored_present) return clamp_phase_target_ms(stored_ms);
    return legacy_front_phase_on ? kPhaseTargetLegacyOnMs : 0;
}

// The live beam target: the walk's level, raised to the span-
// derived value only while Span Target is on and the mode is not
// TEAR front-buffer; plus the Phase Target dial only in TEAR front
// mode, clamped to 0.5..14 ms. Dial 0 with Span Target off (the
// defaults) is the level exactly - today's behaviour, in every mode.
inline double effective_beam_target_us(double level_us, bool span_target_on,
                                       double span_p95_us,
                                       bool front_tear = false,
                                       int phase_target_ms = 0) {
    double target = level_us;
    if (span_target_on && !front_tear) {
        const double derived = span_derived_target_us(span_p95_us);
        if (derived >= 0) target = std::max(target, derived);
    }
    if (front_tear && phase_target_ms != 0)
        target = std::clamp(target + clamp_phase_target_ms(phase_target_ms) * 1000.0,
                            kPhaseTargetEffMinUs, kPhaseTargetEffMaxUs);
    return target;
}

}  // namespace display
