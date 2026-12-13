#pragma once
// LSQ-4S estimator (run 30): least-squares regression over the last
// 4 s of per-picture camera timestamps, the comparator build's
// approach, as a selectable alternative to the current estimator
// (display/clock_lock.hpp: 5 s fit over per-second median slack,
// 5% blend, 10 ppm/s base rate limit, drift term on top).
//
// Each sample pairs a picture's capture stamp on the air clock
// (cap_us) with when its ready event landed here (ready_us, ground
// clock; strip-0 decode end in TEAR front mode, the same event the
// slack median judges). The fit is ready = a + b * cap over the
// trailing 4 s window: b - 1 is the camera's rate offset against
// this clock in ppm (a faster camera spaces its ready events
// closer than its capture stamps space, b < 1, negative ppm - the
// same sign as ClockLock's base), and the fitted line predicts a
// ready time for any capture stamp, so phase comes from the fit
// (denoised) instead of one second's median.
//
// Sample qualification: capture stamps must advance by a plausible
// frame interval and ready times likewise; duplicates, steps and
// out-of-order stamps are rejected and counted, never fitted. One
// refit pass drops residuals beyond 3x rms + 0.5 ms (a resend
// burst's late pictures) so a handful of late arrivals cannot tilt
// the slope. The caller clamps the rate to +-300 ppm (a crystal
// offset, not thousands) and counts clamp hits, as today.
//
// Settle state: settled once the window spans >= 3.5 s with
// >= 180 samples, residual rms <= 2.5 ms and a plausible rate
// (|rate| < 300 ppm unclamped - a delay step reads as hundreds of
// ppm and must not report settled, run 35); settle_s is the time
// from the first sample after a reset to that moment, cleared
// whenever the fit unsettles so a re-settle never logs the
// original time. Pure logic, tested without a display
// (tools/test/lsq_estimator_test.cpp).
//
// Gap/epoch handling (run 35, round9 lsq-robustness audit): a
// reject used to leave the qualification anchor stale, so one
// gap over 40 ms (3+ dropped pictures, a fade, an air restart)
// rejected every later sample forever while the pre-gap fit
// still reported valid and actuated. Now a sample that is
// plausibly a new epoch - both stamps advanced past the frame
// interval bounds (a gap), or the capture clock went backwards
// by over a second (an air restart's new epoch) - re-anchors:
// the window clears, the sample is accepted as the first of a
// new fit, and epoch_resets counts it. Staleness is the second
// guard: valid_at(now) is false once the newest sample is over
// 2 s old, so no caller can actuate a fossil fit however the
// feed starves.
//
// Pipeline-delay steps (run 39, round9 P1): the fit assumes the
// ready-cap delay is constant, so a delay step mid-window (video
// mode, Codec Clock, Strips/Early Strip, a Race rung or bitrate
// change) tilts the slope - a 2 ms step at mid-window reads as
// ~+750 ppm with rms still tight. Known config toggles reset the
// fit outright (config_reset(), counted; the screen is told by
// the menu path and skips that second's feed). Unknown steps are
// caught by a residual step detector: the newest 30 samples'
// mean residual against a fit over the rest of the window is the
// step size itself (host sim: a 2 ms step reads ~1.9 ms, 1 ms
// jitter with no step stays under ~0.8 ms, late outliers every
// 5th picture under ~0.5 ms); past 1.2 ms sustained 15 samples
// the window segments to the newest 30 (all post-step by then),
// step_resets counts it, and the fit re-forms from post-step
// samples only. step_stat_us rides the log either way, so the
// bench can prove the threshold against real toggles.
//
// Sigma-gated rate actuation (run 42, round9 P1): `valid` at
// 1.5 s is enough for phase - the fitted line's intercept is
// averaged over ~90 pictures - but not for rate: slope noise
// sigma_ppm = rms / sqrt(Sxx) is ~240 ppm at 1.5 s with 1 ms
// jitter and ~600 ppm at the 2.5 ms settle rms bar, so taking
// the raw rate from first valid actuates noise (the 50 ppm/s
// base rate limit, run 35, only bounds how fast). Now the fit
// reports sigma_ppm and the caller actuates rate only when
// settled or sigma < 100 ppm, blending base toward the fit by
// (span/settle_span)^2 until the window fills (weight 1
// settled). Phase (fitted slack, CamLock anchor) still
// actuates from first valid; a gated second holds base at the
// saved/seeded rate and is counted, never silent.
//
// Batched refit (run 43, round9 P2): add() only qualifies and
// appends - the fit used to refit over ~240 samples (twice,
// with a deque alloc) per picture, 60x/s, though every consumer
// (actuation, fitted slack, CamLock anchor, starvation and
// settle logs) reads it once per judged second, after that
// second's feed. flush() refits once per feed batch (1 Hz in
// production; ClockLock::feed_pictures flushes). fit() is the
// last flushed fit - a caller that adds without flushing reads
// stale state by contract, never a half-updated one. The one
// per-sample behaviour that mattered, the residual step
// detector's 15-sample sustain, is replayed exactly at flush:
// prefix sums over the window give the newest-30-vs-rest
// statistic as of every sample added since the last flush in
// O(1) each, so a step segments at the same sample it would
// have per-picture, keeping the same newest-30. Flushing late
// (>>1 s of samples, window already slid past a step) degrades
// only detector sensitivity - the fit itself is the same
// window either way, and the sigma gate + 50 ppm/s base limit
// bound a missed step's tilt until the window slides clean.
// settle_s is batch-quantized: when the previous flush was
// settled in every respect but span, the crossing was the
// 3.5 s span bound and settle_s reports that, not the flush
// that first observed it.
//
// MAD residual gate (run 44, round9 P2): the one residual pass
// used 3*rms + 0.5 ms, but a heavy late tail inflates rms and
// widens its own gate - 20% of pictures 5 ms late read rms
// ~2.4 ms, gate ~7.7 ms, nothing dropped, fitted phase pulled
// ~1 ms late and settle blocked at the rms bar. The gate is
// now median-centred on the MAD: half-width
// 3 * 1.4826 * MAD + 0.5 ms (1.4826*MAD is the robust sigma,
// so a Gaussian core gets the same 3-sigma gate as before),
// capped at the old 3*rms + 0.5 ms so it never loosens - a
// bimodal/step window (MAD large) keeps the old gate exactly
// and the step detector still owns steps. One safeguard: if
// the MAD gate would drop over 40% of the window the old gate
// runs instead - a minority core must not manufacture a tight
// fit; that window stays wide-rms, unsettled and sigma-gated,
// failing closed as today. mad_us/gate_us ride the fit (and
// the screen-lock line) so the bench can see the gate work:
// rej resid should track the true late-tail rate, and fitmed
// stepping earlier vs run 43 is the phase cost to judge.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>

namespace display {

class LsqEstimator {
  public:
    struct Fit {
        bool valid = false;     // enough samples to act on
        bool settled = false;   // full window, tight residuals
        double rate_ppm = 0;    // (slope - 1) * 1e6, unclamped
        double rms_us = 0;      // residual rms of the fit
        double sigma_ppm = 9999;  // slope noise rms/sqrt(Sxx), ppm
        double mad_us = 0;      // residual MAD of the first pass
        double gate_us = 0;     // residual gate half-width used
        double span_s = 0;      // window span, seconds
        double settle_s = -1;   // first sample -> settled, -1 not yet
        unsigned n = 0;         // samples in the fit
        unsigned rejected = 0;  // qualification + residual rejects, total
        // Rejected by reason (run 33: n 0 rejected 0 hid a starved
        // feed for a whole flight; reasons make starvation loud).
        unsigned rej_zero = 0;      // cap/ready stamp zero
        unsigned rej_dcap = 0;      // capture interval implausible
        unsigned rej_dready = 0;    // ready interval implausible
        unsigned rej_residual = 0;  // residual drops, each sample once
        unsigned epoch_resets = 0;  // gap/restart re-anchors (run 35)
        unsigned config_resets = 0;  // known config toggles (run 39)
        unsigned step_resets = 0;    // residual step segments (run 39)
        double step_stat_us = 0;     // newest-30 mean residual vs rest fit
        int64_t last_cap_us = 0;
        uint64_t last_ready_us = 0;  // newest sample, ground clock
    };

    static constexpr double kWindowUs = 4000000;   // last 4 s
    static constexpr unsigned kMinSamples = 60;    // ~1 s at 60 fps
    static constexpr double kMinSpanUs = 1500000;  // act from 1.5 s
    static constexpr double kSettleSpanUs = 3500000;
    static constexpr unsigned kSettleSamples = 180;
    static constexpr double kSettleRmsUs = 2500;
    static constexpr uint64_t kStaleUs = 2000000;  // valid_at horizon
    static constexpr double kPlausibleRatePpm = 300;  // settled gate
    // Rate actuation gate (run 42): settled, or slope noise
    // under this many ppm. Blend weight grows with span^2 to
    // the settle span (sigma falls ~span^-1.5, so early fits
    // move base least exactly when they know least).
    static constexpr double kRateSigmaGatePpm = 100;
    static bool rate_gate_open(const Fit& f) {
        return f.valid && (f.settled || f.sigma_ppm < kRateSigmaGatePpm);
    }
    // Run 72 (flight 2026-12-12, LSQ actuating): settled used
    // to blend at weight 1 with a 50 ppm/s cap - five times
    // CURRENT's authority (5% blend, 10 ppm/s) - while the
    // flight fit's rms was 1.6 ms, sigma ~91 ppm, so the raw
    // rate swung -247..+376 ppm window to window and base
    // chased noise; margin sat -5 ms, severe tears teens-30
    // the whole flight. Weight is now capped at 0.15/s and
    // scaled down by slope noise past 40 ppm, so at the
    // flight's sigma the effective weight is ~0.19/s
    // (tau ~5 s) and the caller caps estimated-state
    // movement at CURRENT's 10 ppm/s (cold acquisition
    // keeps 50). A clean fit blends at the 0.3 cap.
    static constexpr double kRateBlendMax = 0.3;
    static constexpr double kRateSigmaRefPpm = 40;
    static double rate_blend_weight(const Fit& f) {
        if (!rate_gate_open(f)) return 0;
        const double x = f.span_s * 1e6 / kSettleSpanUs;
        const double w_span = f.settled ? 1.0 : std::min(1.0, x * x);
        const double sig = std::max(1.0, f.sigma_ppm);
        const double w_sigma =
            std::min(1.0, (kRateSigmaRefPpm / sig) *
                              (kRateSigmaRefPpm / sig));
        return std::min(kRateBlendMax, w_span * w_sigma);
    }
    // Step detector (run 39): newest kStepNewSamples against the
    // rest, |mean residual| past kStepThresholdUs for
    // kStepSustainSamples consecutive samples segments the window.
    static constexpr unsigned kStepNewSamples = 30;     // ~0.5 s
    static constexpr unsigned kStepMinSamples = 150;    // ~2.5 s window
    static constexpr double kStepThresholdUs = 1200;
    // Run 72: threshold scales with the last fit's rms
    // (below): at the flight's 1.6 ms rms the fixed 1.2 ms
    // bar false-segmented every few seconds (stepreset
    // 47 -> 54 in ~30 s, settle duty 35-55%), each segment
    // leaving the loop open-loop while the fit re-formed.
    // Sustain stays 15: at 30 the rest window absorbs a
    // true step before the count completes (host batch
    // test). Known config steps reset outright anyway.
    static constexpr unsigned kStepSustainSamples = 15;  // ~0.25 s

    void reset() {
        samples_.clear();
        have_last_ = false;
        first_ready_us_ = 0;
        settle_s_ = -1;
        step_candidate_ = 0;
        step_candidate_sign_ = 0;
        dirty_ = false;
        added_since_flush_ = 0;
        last_epoch_resets_ = epoch_resets_;
        fit_ = Fit{};
        stamp_counters(fit_);
    }

    // A known pipeline config change (video mode, Codec Clock,
    // Strips/Early Strip): the delay the fit assumes constant is
    // about to step, so the window goes now instead of tilting.
    // Counters survive, as on reset(); config_resets names it.
    void config_reset() {
        ++config_resets_;
        reset();
    }

    // One picture. Returns false when the sample is rejected.
    bool add(int64_t cap_us, uint64_t ready_us) {
        if (cap_us <= 0 || ready_us == 0) { ++rej_zero_; return reject(); }
        if (have_last_) {
            const int64_t dcap = cap_us - last_cap_us_;
            const int64_t dready = int64_t(ready_us) - int64_t(last_ready_us_);
            // New epoch, not a bad sample (run 35): both stamps
            // jumped past a frame interval (a gap - the old anchor
            // would reject everything after it forever), or the
            // capture clock restarted far behind (air restart).
            // Re-anchor on this sample instead of rejecting it.
            // A lone cap step with ready still frame-paced, and a
            // one-frame out-of-order cap, stay rejects below.
            if ((dcap > 40000 && dready > 45000) || dcap < -1000000) {
                ++epoch_resets_;
                samples_.clear();
                first_ready_us_ = 0;
                settle_s_ = -1;
                have_last_ = false;
            } else {
                // A frame interval, generously: 60 fps is 16667 us,
                // 90 fps 11111, a dropped picture doubles it. Anything
                // outside is a step, a duplicate or another clock.
                if (dcap < 6000 || dcap > 40000) { ++rej_dcap_; return reject(); }
                if (dready < 4000 || dready > 45000) { ++rej_dready_; return reject(); }
            }
        }
        if (samples_.empty()) first_ready_us_ = ready_us;
        samples_.push_back({cap_us, ready_us});
        last_cap_us_ = cap_us;
        last_ready_us_ = ready_us;
        have_last_ = true;
        while (!samples_.empty() &&
               double(ready_us - samples_.front().ready_us) > kWindowUs)
            samples_.pop_front();
        // Batched refit (run 43, see header): qualification and
        // window eviction are per-picture, the fit is not.
        dirty_ = true;
        ++added_since_flush_;
        return true;
    }

    // Refit once for everything added since the last flush,
    // replaying the step detector per added sample first (see
    // header). No-op when nothing was accepted since the last
    // flush - rejects stamp their counters immediately.
    void flush() {
        if (!dirty_) return;
        dirty_ = false;
        // An epoch re-anchor mid-batch cleared the population
        // the detector candidate was counting against.
        if (epoch_resets_ != last_epoch_resets_) {
            last_epoch_resets_ = epoch_resets_;
            step_candidate_ = 0;
            step_candidate_sign_ = 0;
        }
        replay_step_detector();
        added_since_flush_ = 0;
        refit();
    }

    const Fit& fit() const { return fit_; }

    // Valid and fresh at `now_us` (ground clock): the newest
    // sample no older than kStaleUs. fit().valid alone is the
    // state at the last accepted sample and never ages on its
    // own - callers that actuate must judge staleness (run 35).
    bool valid_at(uint64_t now_us) const {
        return fit_.valid && fit_.last_ready_us &&
               now_us >= fit_.last_ready_us &&
               now_us - fit_.last_ready_us <= kStaleUs;
    }

    // Fitted ready time (ground clock us) for a capture stamp.
    // Only meaningful when fit().valid.
    double predicted_ready_us(int64_t cap_us) const {
        return intercept_ + slope_ * double(cap_us - cap0_);
    }

  private:
    struct Sample {
        int64_t cap_us; uint64_t ready_us;
        bool residual_counted = false;  // counted once (run 35)
    };
    // rejected is always the sum of its reasons (run 35: the
    // residual term used to accumulate per refit, so the total
    // and the reasons disagreed by orders of magnitude).
    void stamp_counters(Fit& f) const {
        f.rej_zero = rej_zero_; f.rej_dcap = rej_dcap_;
        f.rej_dready = rej_dready_; f.rej_residual = rej_residual_;
        f.rejected = rej_zero_ + rej_dcap_ + rej_dready_ + rej_residual_;
        f.epoch_resets = epoch_resets_;
        f.config_resets = config_resets_;
        f.step_resets = step_resets_;
    }
    bool reject() {
        stamp_counters(fit_);
        return false;
    }
    // Residual step detector replay (run 43, see header): the
    // run 39 detector evaluated the newest-30 mean residual
    // against a fit over the rest of the window on every
    // accepted sample, segmenting to the newest 30 after 15
    // sustained samples past 1.2 ms. At flush the same
    // statistic is evaluated as of each sample added since the
    // last flush, from prefix sums over the window (x/y shifted
    // to the front sample, so the sums stay small): rest-fit
    // slope/intercept and the newest-30 mean residual are O(1)
    // per sample-end. Window start as of each end matches the
    // per-picture eviction (ready within kWindowUs of that
    // sample). A trip segments exactly as before - samples
    // before the newest 30 as of the trip sample go, the rest
    // of the batch stays - and the remainder of the batch
    // cannot trip again (30 + <60 samples is under the
    // detector's minimum window), so one segment per flush.
    void replay_step_detector() {
        const size_t n = samples_.size();
        if (n < kStepMinSamples || added_since_flush_ == 0) return;
        const int64_t cap0 = samples_.front().cap_us;
        const uint64_t ready0 = samples_.front().ready_us;
        // Prefix sums of x, y, x^2, x*y (index i = first i samples).
        std::deque<double> px(n + 1, 0), py(n + 1, 0), pxx(n + 1, 0),
            pxy(n + 1, 0);
        for (size_t i = 0; i < n; ++i) {
            const double x = double(samples_[i].cap_us - cap0);
            const double y = double(int64_t(samples_[i].ready_us) -
                                    int64_t(ready0));
            px[i + 1] = px[i] + x;
            py[i + 1] = py[i] + y;
            pxx[i + 1] = pxx[i] + x * x;
            pxy[i + 1] = pxy[i] + x * y;
        }
        auto sum = [](const std::deque<double>& p, size_t a, size_t b) {
            return p[b] - p[a];
        };
        // First end to evaluate: the first sample added since
        // the last flush still in the window. Evictions since
        // then shift indices but not this identity: the first
        // new sample sits at size - added (clamped at 0 after
        // an epoch clear mid-batch).
        const size_t first_new =
            added_since_flush_ < n ? n - added_since_flush_ : 0;
        size_t w = 0;  // window start as of the current end
        for (size_t end = std::max(first_new + 1, size_t(kStepMinSamples));
             end <= n; ++end) {
            while (double(samples_[end - 1].ready_us -
                          samples_[w].ready_us) > kWindowUs)
                ++w;
            if (end - w < kStepMinSamples) continue;
            const size_t rest_end = end - kStepNewSamples;
            const double rn = double(rest_end - w);
            const double mx = sum(px, w, rest_end) / rn;
            const double my = sum(py, w, rest_end) / rn;
            const double den = sum(pxx, w, rest_end) - rn * mx * mx;
            if (den <= 0) continue;
            const double slope =
                (sum(pxy, w, rest_end) - rn * mx * my) / den;
            const double mean_x_new =
                sum(px, rest_end, end) / kStepNewSamples;
            const double mean_y_new =
                sum(py, rest_end, end) / kStepNewSamples;
            const double stat =
                mean_y_new - (my + slope * (mean_x_new - mx));
            const double step_bar =
                std::max(kStepThresholdUs, 0.9 * fit_.rms_us);
            if (std::fabs(stat) > step_bar) {
                const int sign = stat > 0 ? 1 : -1;
                if (sign == step_candidate_sign_) ++step_candidate_;
                else { step_candidate_sign_ = sign; step_candidate_ = 1; }
                if (step_candidate_ >= kStepSustainSamples) {
                    ++step_resets_;
                    samples_.erase(samples_.begin(),
                                   samples_.begin() + rest_end);
                    first_ready_us_ = samples_.front().ready_us;
                    settle_s_ = -1;
                    step_candidate_ = 0;
                    step_candidate_sign_ = 0;
                    return;
                }
            } else {
                step_candidate_ = 0;
                step_candidate_sign_ = 0;
            }
        }
    }
    // Least squares ready = intercept + slope * (cap - cap0) over
    // the kept samples; returns residual rms, or -1 if degenerate.
    double fit_over(const std::deque<Sample>& s, double& slope,
                    double& intercept, int64_t& cap0,
                    double& sxx) const {
        if (s.size() < 2) return -1;
        cap0 = s.front().cap_us;
        double mx = 0, my = 0;
        for (const auto& x : s) {
            mx += double(x.cap_us - cap0);
            my += double(x.ready_us);
        }
        const double n = double(s.size());
        mx /= n; my /= n;
        double num = 0, den = 0;
        for (const auto& x : s) {
            const double dx = double(x.cap_us - cap0) - mx;
            num += dx * (double(x.ready_us) - my);
            den += dx * dx;
        }
        if (den <= 0) return -1;
        sxx = den;
        slope = num / den;
        intercept = my - slope * mx;
        double ss = 0;
        for (const auto& x : s) {
            const double r = double(x.ready_us) -
                             (intercept + slope * double(x.cap_us - cap0));
            ss += r * r;
        }
        return std::sqrt(ss / n);
    }
    void refit() {
        Fit f;
        stamp_counters(f);
        f.n = unsigned(samples_.size());
        if (!samples_.empty()) {
            f.last_cap_us = samples_.back().cap_us;
            f.last_ready_us = samples_.back().ready_us;
            f.span_s = double(samples_.back().ready_us -
                              samples_.front().ready_us) / 1e6;
        }
        double slope = 1, intercept = 0, sxx = 0;
        int64_t cap0 = 0;
        double rms = fit_over(samples_, slope, intercept, cap0, sxx);
        if (rms >= 0 && samples_.size() >= kMinSamples) {
            // One residual-rejection refit: late arrivals from a
            // resend burst sit ms off the line and tilt the slope.
            // MAD gate (run 44, see header): median-centred,
            // robust-sigma half-width, never looser than the old
            // 3*rms + 500, and never dropping over 40% of the
            // window (that falls back to the old gate whole).
            std::deque<double> resid;
            for (const auto& x : samples_)
                resid.push_back(double(x.ready_us) -
                                (intercept +
                                 slope * double(x.cap_us - cap0)));
            std::deque<double> sorted = resid;
            std::sort(sorted.begin(), sorted.end());
            const size_t m = sorted.size();
            const double med = m % 2 ? sorted[m / 2]
                                     : 0.5 * (sorted[m / 2 - 1] +
                                              sorted[m / 2]);
            std::deque<double> dev;
            for (double r : resid) dev.push_back(std::fabs(r - med));
            std::sort(dev.begin(), dev.end());
            const double mad = m % 2 ? dev[m / 2]
                                     : 0.5 * (dev[m / 2 - 1] +
                                              dev[m / 2]);
            const double old_gate = 3 * rms + 500;
            double gate = std::min(old_gate, 3 * 1.4826 * mad + 500);
            double centre = med;
            size_t kept_n = 0;
            for (double r : resid)
                if (std::fabs(r - centre) <= gate) ++kept_n;
            if (kept_n * 5 < m * 3) {  // would drop >40%: fail closed
                gate = old_gate;
                centre = 0;
            }
            f.mad_us = mad;
            f.gate_us = gate;
            std::deque<Sample> kept;
            size_t i = 0;
            for (auto& x : samples_) {
                if (std::fabs(resid[i++] - centre) <= gate)
                    kept.push_back(x);
                // Count each dropped sample once, however many
                // refits re-drop it (run 35).
                else if (!x.residual_counted) {
                    x.residual_counted = true;
                    ++rej_residual_;
                }
            }
            stamp_counters(f);
            if (kept.size() >= kMinSamples && kept.size() < samples_.size()) {
                double s2, i2, sxx2;
                int64_t c2;
                const double rms2 = fit_over(kept, s2, i2, c2, sxx2);
                if (rms2 >= 0) {
                    slope = s2; intercept = i2; cap0 = c2; rms = rms2;
                    sxx = sxx2;
                    f.n = unsigned(kept.size());
                }
            }
        }
        if (rms >= 0) {
            slope_ = slope;
            intercept_ = intercept;
            cap0_ = cap0;
            f.rate_ppm = (slope - 1) * 1e6;
            f.rms_us = rms;
            // Slope standard error: rms (us) over sqrt(Sxx)
            // (us) is dimensionless; x1e6 is ppm.
            f.sigma_ppm = sxx > 0 ? rms / std::sqrt(sxx) * 1e6 : 9999;
            f.valid = f.n >= kMinSamples &&
                      f.span_s * 1e6 >= kMinSpanUs;
            f.settled = f.valid && f.span_s * 1e6 >= kSettleSpanUs &&
                        f.n >= kSettleSamples && rms <= kSettleRmsUs &&
                        std::fabs(f.rate_ppm) < kPlausibleRatePpm;
            if (f.settled && settle_s_ < 0 && first_ready_us_) {
                // Batch quantization (run 43): if the previous
                // flush already met every settle condition but
                // span, the crossing was the span bound itself,
                // up to a batch before this flush observed it.
                const Fit& prev = fit_;
                settle_s_ =
                    (!prev.settled && prev.n >= kSettleSamples &&
                     prev.rms_us <= kSettleRmsUs &&
                     std::fabs(prev.rate_ppm) < kPlausibleRatePpm &&
                     prev.span_s * 1e6 < kSettleSpanUs)
                        ? kSettleSpanUs / 1e6
                        : double(samples_.back().ready_us -
                                 first_ready_us_) / 1e6;
            }
            // Settle latch honesty (run 35): unsettling clears
            // the latched time, so a re-settle is timed fresh
            // from the first sample, not reported as the original.
            if (!f.settled) settle_s_ = -1;
        } else {
            settle_s_ = -1;
        }
        // Step statistic (run 39): mean residual of the newest
        // kStepNewSamples against a fit over the rest of the
        // window. Against the whole-window fit a mid-window step
        // mostly tilts the slope and the residual diff reads a
        // third of the step; against the rest fit it reads the
        // step itself. 0 until the window is long enough.
        f.step_stat_us = 0;
        if (samples_.size() >= kStepMinSamples) {
            const size_t rest_n = samples_.size() - kStepNewSamples;
            const int64_t cap0r = samples_.front().cap_us;
            double mx = 0, my = 0;
            for (size_t i = 0; i < rest_n; ++i) {
                mx += double(samples_[i].cap_us - cap0r);
                my += double(samples_[i].ready_us);
            }
            mx /= double(rest_n); my /= double(rest_n);
            double num = 0, den = 0;
            for (size_t i = 0; i < rest_n; ++i) {
                const double dx = double(samples_[i].cap_us - cap0r) - mx;
                num += dx * (double(samples_[i].ready_us) - my);
                den += dx * dx;
            }
            if (den > 0) {
                const double slope_r = num / den;
                const double intercept_r = my - slope_r * mx;
                double sum = 0;
                for (size_t i = rest_n; i < samples_.size(); ++i)
                    sum += double(samples_[i].ready_us) -
                           (intercept_r +
                            slope_r * double(samples_[i].cap_us - cap0r));
                f.step_stat_us = sum / double(kStepNewSamples);
            }
        }
        f.settle_s = settle_s_;
        fit_ = f;
    }

    std::deque<Sample> samples_;
    bool have_last_ = false;
    int64_t last_cap_us_ = 0;
    uint64_t last_ready_us_ = 0;
    uint64_t first_ready_us_ = 0;
    double settle_s_ = -1;
    double slope_ = 1, intercept_ = 0;
    int64_t cap0_ = 0;
    unsigned rej_zero_ = 0, rej_dcap_ = 0, rej_dready_ = 0, rej_residual_ = 0;
    unsigned epoch_resets_ = 0, config_resets_ = 0, step_resets_ = 0;
    unsigned step_candidate_ = 0;
    int step_candidate_sign_ = 0;
    bool dirty_ = false;               // accepted since last flush
    unsigned added_since_flush_ = 0;   // detector replay range
    unsigned last_epoch_resets_ = 0;   // epoch seen by last flush
    Fit fit_;
};

}  // namespace display
