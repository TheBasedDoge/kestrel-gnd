#pragma once
// Panel refresh period: one grid, measured honestly (run 87).
//
// The bug this fixes (camlock-timing-source-bug.md): in TEAR
// front-buffer mode there are no flips, so the per-second tick was
// fed a PREDICTED vblank extrapolated on the nominal integer grid
// (frame_us_ = 16667 us), and the refresh EMA consumed those
// predictions as if they were flip measurements. refresh_us_
// therefore converged to nominal whatever the trimmed panel was
// doing, and the extrapolated vblank V drifted from the real beam
// at trim rate with vblank age (~210 us per second of age at
// -210 ppm), sawtoothing back whenever a UI commit produced a
// real flip. That phantom term sat inside slack, margin, strip
// phase and severe - every estimator input.
//
// Sign (verified against source, NOT the camlock report, whose
// sign was backwards): the kernel trim parameter is
// "positive = slower" (fpvOS patch 0039,
// artosyn_dsi.clock_trim_ppb; divider += div*ppb/1e9, so a
// positive trim lowers the pixel clock and LENGTHENS the period),
// and ClockLock's header agrees ("+1 ppm, a slower screen").
// So period = nominal * (1 + trim_ppm/1e6): trim -210 ppm gives
// 16667 * (1 - 210e-6) = 16663.5 us, not 16670.5. A sign error
// here doubles the phantom instead of removing it, which is why
// the flip-measured cross-check below is logged every window and
// bench proof (<20 ppm agreement, gated mode) gates flight.
//
// Rules:
//  - Predicted ticks never update the refresh EMA. Only real
//    flip-complete vblanks measure period. Estimator cadence is
//    separate: predicted ticks still tick the estimator.
//  - The period used for slack/vblank extrapolation/unwrap/row
//    time is trim-derived (primary; flips are rare in TEAR).
//    Flip-measured is the cross-check, with its age logged - a
//    stale cross-check must not acquit or convict a sign error.
//  - Old-grid vs new-grid predicted vblank delta is dual-logged
//    for the shadow period so the phantom term's size at flown
//    UI cadence is a log fact, not a claim.
#include <cmath>
#include <cstdint>

namespace display {

// Actual panel period in goggle-clock us for a nominal frame
// period and the applied trim. Positive trim = slower panel =
// longer period (see header).
inline double panel_period_us(double nominal_us, double trim_ppm) {
    return nominal_us * (1.0 + trim_ppm / 1e6);
}

// Mismatch between two period estimates, ppm of nominal. The
// 20 ppm warn bar is a bug detector, not a tuned constant: a
// sign error mismatches by ~2*|trim| (330-520 ppm at flown
// trims), a correct sign by crystal/EMA noise only.
inline double period_mismatch_ppm(double a_us, double b_us,
                                  double nominal_us) {
    if (!(nominal_us > 0)) return 0;
    return (a_us - b_us) / nominal_us * 1e6;
}
inline constexpr double kPeriodMismatchWarnPpm = 20.0;

// Refresh measurement from real flips only. Predicted ticks are
// counted (source accounting for the log) and otherwise ignored.
struct RefreshMeasure {
    double ema_us = 0;          // flip-measured period EMA, 0 = none yet
    uint64_t last_flip_us = 0;  // last real flip vblank (goggle clock)
    unsigned real_ticks = 0;    // window counters (caller resets)
    unsigned accepted = 0;      // EMA samples accepted (window)
    double last_k = 0;          // frames in last accepted gap
    unsigned predicted_ticks = 0;
    // Last real flip vs where the previous anchor + trim-derived
    // period predicted it: the bench residual (T2). -1 = none.
    double last_residual_us = -1;
    double last_residual_age_s = -1;
    double max_abs_residual_us = 0;  // window max (caller resets)

    // A real flip-complete vblank. nominal_us is only the
    // missed-vblank divisor (k = round(d/nominal)); the sample
    // itself is measured. period_us is the trim-derived period
    // the prediction used, for the residual.
    void note_real_flip(uint64_t vblank_us, double nominal_us,
                        double period_us, bool video_active,
                        unsigned* missed_vblanks) {
        ++real_ticks;
        if (last_flip_us && vblank_us > last_flip_us) {
            const double d = double(vblank_us - last_flip_us);
            const double k = std::round(d / nominal_us);
            if (k >= 2 && k <= 3 && video_active && missed_vblanks)
                ++*missed_vblanks;
            if (k >= 1) {
                // Run 90: sparse UI flips in TEAR are seconds
                // apart (k>>3); rejecting them froze EMA at
                // nominal and mismatch read -94..-416 ppm
                // while flip-resid stayed small. d/k over a
                // long gap is a precise sample: weight by k.
                const double sample = d / k;
                const double alpha = std::min(1.0, 0.02 * k);
                ema_us = ema_us ? ema_us + alpha * (sample - ema_us)
                                : sample;
                ++accepted; last_k = k;
            }
            if (period_us > 0 && k >= 1) {
                const double predicted =
                    double(last_flip_us) + k * period_us;
                last_residual_us = double(vblank_us) - predicted;
                last_residual_age_s = d / 1e6;
                max_abs_residual_us =
                    std::max(max_abs_residual_us,
                             std::fabs(last_residual_us));
            }
        }
        last_flip_us = vblank_us;
    }
    void note_predicted_tick() { ++predicted_ticks; }
    void reset_window() {
        real_ticks = predicted_ticks = 0; accepted = 0;
        max_abs_residual_us = 0;
    }
    // Age of the flip measurement at now_us, seconds; -1 none.
    double flip_age_s(uint64_t now_us) const {
        if (!last_flip_us || now_us < last_flip_us) return -1;
        return double(now_us - last_flip_us) / 1e6;
    }
    bool fresh(uint64_t now_us, double max_age_s = 5.0) const {
        const double age = flip_age_s(now_us);
        return ema_us > 0 && age >= 0 && age <= max_age_s;
    }
};

// Dual-log accumulator: old nominal-grid predicted vblank vs
// new trim-period predicted vblank, sampled at front ticks.
// Mean/max delta is the phantom term the old source injected.
struct VblankDualLog {
    unsigned n = 0;
    double sum_delta_us = 0;  // new - old
    double max_abs_delta_us = 0;
    double max_age_s = 0;     // vblank age at sample
    void add(double new_vblank_us, double old_vblank_us,
             double age_s) {
        const double d = new_vblank_us - old_vblank_us;
        ++n;
        sum_delta_us += d;
        max_abs_delta_us = std::max(max_abs_delta_us, std::fabs(d));
        max_age_s = std::max(max_age_s, age_s);
    }
    double mean_delta_us() const {
        return n ? sum_delta_us / double(n) : 0;
    }
    void reset() { *this = VblankDualLog{}; }
};

}  // namespace display
