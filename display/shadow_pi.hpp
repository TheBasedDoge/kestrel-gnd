#pragma once
// Shadow measurement + PI audit (run 84): LOG-ONLY. Nothing here
// is read by any control path - the screen feeds it copies of
// values the real loop already computed and prints the result on
// its own 5 s line. Defaults, trim, phase, DVR and display are
// untouched by construction (no outputs but getters for the log).
//
// Why: tonight's log had the camera estimate wandering
// +4.8..-122 ppm, trim swinging, slack error to -2.8 ms, drift
// pinned at the -200 cap and a 44 s ACQUIRE. Two questions the
// current log cannot answer:
//  1. Measurement: is the median-slack rate the noisy part, and
//     would a tail (lower-envelope) capture-stamp estimator read
//     a steadier rate/phase? The ready delay distribution is
//     one-sided (resends/queueing only add delay), so the p05/p10
//     of ready-cap tracks the pipeline floor; its slope over the
//     window is a rate estimate the late tail cannot tilt.
//  2. Control: what would a regular PI (nonlinear P + integral
//     with anti-windup, same slew/drift caps, base feedforward)
//     have commanded on the same error trajectory, vs actual?
//     Open-loop shadow: the integrator is driven by the ACTUAL
//     error, so this compares commands, not counterfactual
//     trajectories. Promotion needs closed-loop backtest first.
//
// TDD phase / resend flags: not available to the display. TDD
// Phase is retired/off (run 25/40, commanded off on connect) and
// no per-picture resend flag reaches the screen (the radio's
// resend map stays in radio/). The log says so explicitly and
// carries a labelled late-tail proxy instead of inventing flags.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <utility>
#include <vector>

namespace display {

class ShadowPi {
  public:
    // ---- PI channel -------------------------------------------------
    // Nonlinear P: today's tracking gain near target (0.02 ppm/us,
    // so small-error behaviour is directly comparable), 0.06
    // beyond a 750 us knee (SCHED acquisition starts at 0.08; a
    // regular PI that is to replace it must close a 2.8 ms error
    // in tens of seconds, not the ~50 s tau of 0.02). Integral:
    // ki = 2.5e-4 ppm/(us*s) puts wn = sqrt(ki) = 0.016 rad/s and
    // zeta = kp/(2*wn) ~ 0.63 at the near gain - damped, and it
    // absorbs a 10 ppm base error at 500 us standing error in
    // ~80 s. I is clamped +-120 ppm (a crystal correction, not a
    // second drift term) with conditional-integration anti-windup:
    // no integration while the drift output is saturated in the
    // direction the error is pushing, nor past the I clamp.
    static constexpr double kKpNear = 0.02;    // ppm/us, |err| <= knee
    static constexpr double kKpFar = 0.06;     // ppm/us beyond knee
    static constexpr double kKneeUs = 750;
    static constexpr double kKi = 0.00025;     // ppm/(us*s)
    static constexpr double kIMaxPpm = 120;
    static double p_term_ppm(double err_us) {
        const double a = std::fabs(err_us);
        const double mag = kKpNear * std::min(a, kKneeUs) +
                           kKpFar * std::max(0.0, a - kKneeUs);
        return std::copysign(mag, err_us);
    }
    struct PiChannel {
        bool init = false;
        double i_ppm = 0, trim_ppm = 0;      // state
        double p_ppm = 0, drift_ppm = 0, want_ppm = 0, err_us = 0;
        unsigned sat_s = 0, slew_s = 0, aw_s = 0, i_clamp_s = 0;
        void reset(double actual_trim) {
            init = true; i_ppm = 0; trim_ppm = actual_trim;
            p_ppm = drift_ppm = 0; want_ppm = actual_trim; err_us = 0;
        }
        // One qualified second. Caps are the ACTUAL loop's caps for
        // the live mode (caller passes them), so the comparison is
        // controller shape, not authority.
        void tick(double dt, double err, double ff_ppm,
                  double drift_cap, double room_slew,
                  double slew_coarse, double slew_fine) {
            err_us = err;
            p_ppm = p_term_ppm(err);
            const double room =
                std::sqrt(2 * room_slew * std::fabs(err)) * 0.7;
            const double cap = std::min(drift_cap, room);
            double i_new = i_ppm + kKi * err * dt;
            const bool i_clamped = std::fabs(i_new) > kIMaxPpm;
            i_new = std::clamp(i_new, -kIMaxPpm, kIMaxPpm);
            const double raw = p_ppm + i_new;
            const bool saturated = std::fabs(raw) > cap;
            // Conditional integration: saturated and the error
            // pushes further into saturation -> hold I.
            if ((saturated && std::copysign(1.0, err) ==
                                  std::copysign(1.0, raw)) ||
                (i_clamped && std::copysign(1.0, err) ==
                                  std::copysign(1.0, i_new))) {
                ++aw_s;
                if (i_clamped) ++i_clamp_s;
                i_new = i_ppm;
            }
            i_ppm = i_new;
            drift_ppm = std::clamp(p_ppm + i_ppm, -cap, cap);
            if (std::fabs(p_ppm + i_ppm) > cap) ++sat_s;
            want_ppm = std::clamp(ff_ppm + drift_ppm, -2500.0, 2500.0);
            const double step =
                (std::fabs(want_ppm - trim_ppm) > 10 ? slew_coarse
                                                     : slew_fine) * dt;
            const double move =
                std::clamp(want_ppm - trim_ppm, -step, step);
            if (std::fabs(move) < std::fabs(want_ppm - trim_ppm))
                ++slew_s;
            trim_ppm += move;
        }
    };

    // ---- Capture-stamp tail estimator -------------------------------
    struct TailStats {
        bool valid = false;
        unsigned n = 0;
        double span_s = 0;
        double rate_p10_ppm = -9999, rate_p05_ppm = -9999,
               rate_med_ppm = -9999;
        double dcap_med_us = -1, dcap_mad_us = -1;
        // Detrended (by the p10 slope) ready-cap residuals,
        // relative to their own p10: the delay-floor spread.
        double resid_p05_us = 0, resid_p50_us = 0, resid_p90_us = 0,
               resid_p99_us = 0;
        double late2_pct = -1, late4_pct = -1;  // resend proxy
    };

    // Per-picture (capture stamp air clock, ready ground clock),
    // same pairs/qualification/event rules as the LSQ shadow feed.
    // Unqualified seconds are counted, never stored; an event-tag
    // change or a config reset clears the population (never mix).
    void feed_pairs(
        const std::vector<std::pair<uint64_t, uint64_t>>& pairs,
        bool qualified, int event_tag) {
        if (event_tag >= 0 && event_ != event_tag) {
            if (event_ >= 0) { clear_pairs(); ++event_resets_; }
            event_ = event_tag;
        }
        if (!qualified) { unqualified_ += unsigned(pairs.size()); return; }
        for (const auto& pr : pairs) {
            if (!pr.first || !pr.second) { ++rej_zero_; continue; }
            const int64_t cap = int64_t(pr.first);
            if (have_last_) {
                const int64_t dcap = cap - last_cap_;
                const int64_t dready =
                    int64_t(pr.second) - int64_t(last_ready_);
                if ((dcap > 40000 && dready > 45000) ||
                    dcap < -1000000) {  // gap / air restart: new epoch
                    clear_pairs();
                    ++epoch_resets_;
                } else if (dcap < 6000 || dcap > 40000 ||
                           dready < 4000 || dready > 45000) {
                    ++rej_interval_;
                    continue;
                }
            }
            samples_.push_back({cap, pr.second});
            last_cap_ = cap; last_ready_ = pr.second; have_last_ = true;
            while (samples_.size() > kMaxSamples) samples_.pop_front();
            while (samples_.size() > 1 &&
                   double(pr.second - samples_.front().ready) >
                       kWindowUs)
                samples_.pop_front();
        }
        recompute_tail();
    }
    void note_config_reset() { clear_pairs(); ++config_resets_; }

    const TailStats& tail() const { return tail_; }
    // Tail-line predicted ready (ground us) for a capture stamp:
    // ready = cap + d_p10(cap), d_p10 the lower-envelope delay.
    // -1 until valid. Phase from the delay floor, not the median.
    double predicted_ready_tail_us(int64_t cap) const {
        if (!tail_.valid) return -1;
        return double(cap) + d_ref_us_ +
               slope_p10_ * double(cap - cap_mid_);
    }
    int64_t last_cap_us() const { return have_last_ ? last_cap_ : 0; }
    uint64_t last_ready_us() const { return have_last_ ? last_ready_ : 0; }

    // ---- Per-second PI tick -----------------------------------------
    struct Tick {
        double t_s = 0;
        bool qualified = false;
        bool escaping = false;      // slack at the 0/refresh wrap
        double err_med_us = 0;      // target - median slack
        double err_tail_us = 0;     // target - slack p10 (1 s)
        double ff_ppm = 0;          // base feedforward
        bool ff_from_base = false;  // false: trim-drift fallback
        double actual_trim_ppm = 0, actual_base_ppm = 0,
               actual_drift_ppm = 0;
        double drift_cap = 200, room_slew = 4;
        double slew_coarse = 4, slew_fine = 1;
    };
    void tick_second(const Tick& in) {
        last_ = in;
        const double dt = have_tick_ ? in.t_s - last_t_s_ : 1.0;
        if (!have_tick_ || dt > 3 || dt <= 0 ||
            !pi_med_.init) {
            // (Re)seed both channels on the actual trim: the
            // shadow never starts from a trim the panel is not at.
            if (have_tick_ && (dt > 3 || dt <= 0)) ++gap_resets_;
            pi_med_.reset(in.actual_trim_ppm);
            pi_tail_.reset(in.actual_trim_ppm);
            have_tick_ = true;
            last_t_s_ = in.t_s;
            if (!in.qualified || in.escaping) { ++held_s_; return; }
        }
        last_t_s_ = in.t_s;
        if (!in.qualified || in.escaping) { ++held_s_; return; }
        ++judged_s_;
        const double step_dt = std::clamp(dt, 0.5, 2.0);
        pi_med_.tick(step_dt, in.err_med_us, in.ff_ppm, in.drift_cap,
                     in.room_slew, in.slew_coarse, in.slew_fine);
        pi_tail_.tick(step_dt, in.err_tail_us, in.ff_ppm, in.drift_cap,
                      in.room_slew, in.slew_coarse, in.slew_fine);
    }

    const PiChannel& pi_med() const { return pi_med_; }
    const PiChannel& pi_tail() const { return pi_tail_; }
    const Tick& last() const { return last_; }
    unsigned judged_s() const { return judged_s_; }
    unsigned held_s() const { return held_s_; }
    unsigned gap_resets() const { return gap_resets_; }
    unsigned event_resets() const { return event_resets_; }
    unsigned config_resets() const { return config_resets_; }
    unsigned epoch_resets() const { return epoch_resets_; }
    unsigned rej_zero() const { return rej_zero_; }
    unsigned rej_interval() const { return rej_interval_; }
    unsigned unqualified() const { return unqualified_; }

  private:
    static constexpr size_t kMaxSamples = 720;      // ~12 s at 60 fps
    static constexpr double kWindowUs = 10000000;   // 10 s
    static constexpr unsigned kMinSamples = 240;    // ~4 s
    static constexpr double kMinSpanUs = 3500000;
    struct Sample { int64_t cap; uint64_t ready; };
    void clear_pairs() {
        samples_.clear(); have_last_ = false; tail_ = TailStats{};
    }
    static double pct(std::vector<double>& sorted, double q) {
        return sorted[size_t(q * double(sorted.size() - 1))];
    }
    // Rate from a delay quantile: d = ready - cap obeys
    // d(cap) = a + (rate_ppm/1e6) * cap + delay_jitter (>= floor).
    // The q-quantile of d in the early half vs the late half,
    // over the halves' median-cap separation, is the q-envelope
    // slope. q=0.10/0.05 ride the floor (resend-proof); q=0.50 is
    // the median comparison on identical samples.
    double quantile_rate(const std::vector<double>& d_early,
                         const std::vector<double>& d_late,
                         double dt_cap, double q) const {
        std::vector<double> e = d_early, l = d_late;
        std::sort(e.begin(), e.end());
        std::sort(l.begin(), l.end());
        return (pct(l, q) - pct(e, q)) / dt_cap * 1e6;
    }
    void recompute_tail() {
        TailStats s;
        s.n = unsigned(samples_.size());
        if (samples_.size() >= 2)
            s.span_s = double(samples_.back().ready -
                              samples_.front().ready) / 1e6;
        tail_ = s;
        if (samples_.size() < kMinSamples ||
            s.span_s * 1e6 < kMinSpanUs)
            return;
        const size_t n = samples_.size(), half = n / 2;
        std::vector<double> d_early, d_late, dcaps;
        d_early.reserve(half); d_late.reserve(n - half);
        for (size_t i = 0; i < n; ++i) {
            const double d = double(samples_[i].ready) -
                             double(samples_[i].cap);
            (i < half ? d_early : d_late).push_back(d);
            if (i) dcaps.push_back(
                double(samples_[i].cap - samples_[i - 1].cap));
        }
        const double cap_early = double(samples_[half / 2].cap);
        const double cap_late = double(samples_[half + (n - half) / 2].cap);
        const double dt_cap = cap_late - cap_early;
        if (dt_cap <= 0) return;
        s.rate_p10_ppm = quantile_rate(d_early, d_late, dt_cap, 0.10);
        s.rate_p05_ppm = quantile_rate(d_early, d_late, dt_cap, 0.05);
        s.rate_med_ppm = quantile_rate(d_early, d_late, dt_cap, 0.50);
        std::sort(dcaps.begin(), dcaps.end());
        s.dcap_med_us = pct(dcaps, 0.5);
        std::vector<double> dev;
        dev.reserve(dcaps.size());
        for (double x : dcaps) dev.push_back(std::fabs(x - s.dcap_med_us));
        std::sort(dev.begin(), dev.end());
        s.dcap_mad_us = pct(dev, 0.5);
        // Detrend by the p10 slope; residuals rel. to their p10.
        slope_p10_ = s.rate_p10_ppm / 1e6;
        cap_mid_ = samples_[n / 2].cap;
        std::vector<double> r;
        r.reserve(n);
        for (const auto& x : samples_)
            r.push_back(double(x.ready) - double(x.cap) -
                        slope_p10_ * double(x.cap - cap_mid_));
        std::vector<double> rs = r;
        std::sort(rs.begin(), rs.end());
        d_ref_us_ = pct(rs, 0.10);
        s.resid_p05_us = pct(rs, 0.05) - d_ref_us_;
        s.resid_p50_us = pct(rs, 0.50) - d_ref_us_;
        s.resid_p90_us = pct(rs, 0.90) - d_ref_us_;
        s.resid_p99_us = pct(rs, 0.99) - d_ref_us_;
        unsigned late2 = 0, late4 = 0;
        for (double x : r) {
            if (x - d_ref_us_ > 2000) ++late2;
            if (x - d_ref_us_ > 4000) ++late4;
        }
        s.late2_pct = 100.0 * late2 / n;
        s.late4_pct = 100.0 * late4 / n;
        s.valid = true;
        tail_ = s;
    }

    std::deque<Sample> samples_;
    bool have_last_ = false;
    int64_t last_cap_ = 0;
    uint64_t last_ready_ = 0;
    int event_ = -1;
    TailStats tail_;
    double slope_p10_ = 0, d_ref_us_ = 0;
    int64_t cap_mid_ = 0;
    PiChannel pi_med_, pi_tail_;
    Tick last_;
    bool have_tick_ = false;
    double last_t_s_ = 0;
    unsigned judged_s_ = 0, held_s_ = 0, gap_resets_ = 0;
    unsigned event_resets_ = 0, config_resets_ = 0, epoch_resets_ = 0;
    unsigned rej_zero_ = 0, rej_interval_ = 0, unqualified_ = 0;
};

}  // namespace display
