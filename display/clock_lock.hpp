#pragma once
// AR9311 screens follow the camera by their pixel clock (fpvOS kernel
// parameter artosyn_dsi.clock_trim_ppb), the VRX Pro's Refresh Sync done
// with the one knob the LT9611 bridge takes: its PCR recovers the HDMI clock
// from the DSI stream and follows a clock that moves up to ~5 ppm a second,
// but loses lock over frames of another length or over steps (a re-lock is
// a black screen for a moment: never a step, once the screen is up).
//
// Pure logic, fed once a second, so it is tested without a display
// (tools/test/clock_lock_test.cpp). Slack: how long before the commit
// deadline (the vblank less the screen's lead) a picture is ready, in
// [0, refresh). A trim of +1 ppm (a slower screen) moves every later vblank,
// and so the slack, by +1 us a second against the camera.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <deque>
#include <utility>
#include <vector>

#include "display/lsq_estimator.hpp"

namespace display {

class ClockLock {
  public:
    // Estimator mode (DISPLAY > ADVANCED > Estimator, run 30):
    // Current is today's stack (5 s fit over per-second medians,
    // blended, drift term). Lsq4 is the comparator's approach:
    // least squares over the last 4 s of per-picture camera
    // timestamps (display/lsq_estimator.hpp), rate taken from the
    // fit (clamped +-300 ppm), phase from the fitted line. The
    // LSQ fit runs in shadow in both modes so the log compares
    // settle/rate either way; it only actuates in Lsq4.
    enum class Estimator { Current = 0, Lsq4 = 1 };
    // Which divergence watchdog fired last (run 34): the log names
    // it with the error and drift at the fire, instead of one
    // undifferentiated DIVERGED line for two different faults.
    enum class Watchdog { None = 0, Clamp = 1, OffTarget = 2 };
    // Off-target deadline scaled by drift authority (run 34): the
    // drift term can move slack at most max_drift ppm = us/s, so
    // correcting |err| takes at least |err|/max_drift seconds; the
    // old fixed 20 s fired while correction was still physically
    // in flight (Phase -6 bench: median slack 12.7 ms vs 0.5 ms
    // target, err -12.2 ms, Standard drift cap 200 ppm needs
    // ~61 s, watchdog reset twice mid-correction and the rate
    // re-formed from scratch each time). 1.5x headroom over the
    // authority bound, 20 s floor for small errors.
    static double off_target_deadline_s(double err_us, double max_drift_ppm) {
        if (max_drift_ppm <= 0) return 20.0;
        return std::max(20.0, std::fabs(err_us) / max_drift_ppm * 1.5);
    }
    struct Config {
        // Pictures ready this long before the deadline. The SteadyDigital's
        // arrivals spread about +-2 ms with a tail past 4 ms (decoder waits up
        // to 9 ms): at 4 ms ~0.3 refreshes a second still repeated, at 7 ms
        // ~0.05, and a picture waits about what it did at a random phase.
        // Written from the menu thread (the HUD slack target) and read on the
        // screen thread: atomics, like beam_race_.
        std::atomic<double> target_slack_us{7000};
        // Beam racing (display/ar9311_screen.cpp): the ready event is the
        // first strip, not the whole picture, so the slack is that strip's,
        // and it can sit at the knee above: 4 ms, ~0.3 refreshes a second
        // repeated. The screen switches the lock to this target while beam
        // racing, and back to target_slack_us when it stops. A frame that
        // misses its deadline under beam racing costs the same as a repeat
        // today: the whole picture flips at the next vblank instead.
        // On the VR04 HD the panel is a fixed 60.00 Hz DSI raster
        // (driven 2091x1144, run 35), so the same knee applies;
        // the row time the gate uses is 14.57 us for this panel.
        // Nothing here is VRX Pro tuning - the VRX Pro never uses this
        // lock (its phase lock is VOP2 frame length,
        // display/display_lock.cpp).
        std::atomic<double> beam_slack_us{4000};
        // How fast the trim may move: the PCR followed 1-5 ppm/s ramps clean
        // (0 -> 400 -> 0 at 1, +-200 at 5), re-locked at 7.
        // Atomics, like the slack targets: Fast Settle (below) writes them
        // from the menu thread and update() reads them on the screen thread.
        std::atomic<double> slew_ppm_per_s{4.0};
        // Once the trim is near where it is wanted: 1 ppm/s, the ramp the
        // PCR followed for minutes without a blink. 4 ppm/s is for catching
        // up only (another air unit, a first run). Held at 4 ppm/s, the
        // trim swung +-10 ppm round the camera's rate, and back-to-back
        // 4 ppm jumps (the trim was written once a second) made the PCR
        // slip (0x8397 0x52 -> 0x53) and re-lock every 10-80 s: black. The
        // screen now ramps each second's move over the second as well.
        std::atomic<double> fine_slew_ppm_per_s{1.0};
        double fine_band_ppm = 10;
        std::atomic<double> max_drift_ppm{200};  // fastest the slack is moved
        double max_trim_ppm = 2500;     // the kernel takes +-3000
        // Near the target: drift asked per us of error (0.05 chased the
        // slack's jitter: steps every second).
        std::atomic<double> gain_per_s{0.02};
        // The camera-rate estimate fits the slope of phase(t) - integral(trim)
        // over the last window_s seconds of per-second median slack. 5 s, not
        // 60: the estimate then forms at ~4 s instead of ~60 s, and phase
        // convergence is gated by the ~50 s phase tau and the trim slew, not
        // the estimation window. The 5 s fit is noisier (a 100 ppm rate
        // difference moves the phase only ~0.5 ms over 5 s), but base_ moves
        // only 5% toward each fit (~20 s effective time constant), the trim
        // is slew-limited, and the drift term keeps correcting the phase.
        // min_samples must be <= window_s + 1: samples arrive once a second
        // and the window pops anything older, so with a 5 s window the
        // history never holds 8 samples and the estimate would never form.
        double window_s = 5;            // for the camera-rate estimate
        unsigned min_samples = 4;

        // Atomics are non-copyable, so Config carries an explicit copy:
        // the targets are copied by load/store, the rest by value.
        Config() = default;
        Config(const Config& o)
            : target_slack_us(o.target_slack_us.load()), beam_slack_us(o.beam_slack_us.load()),
              slew_ppm_per_s(o.slew_ppm_per_s.load()), fine_slew_ppm_per_s(o.fine_slew_ppm_per_s.load()),
              fine_band_ppm(o.fine_band_ppm), max_drift_ppm(o.max_drift_ppm.load()),
              max_trim_ppm(o.max_trim_ppm), gain_per_s(o.gain_per_s.load()),
              window_s(o.window_s), min_samples(o.min_samples) {}
        Config& operator=(const Config& o) {
            if (this == &o) return *this;
            target_slack_us.store(o.target_slack_us.load());
            beam_slack_us.store(o.beam_slack_us.load());
            slew_ppm_per_s.store(o.slew_ppm_per_s.load());
            fine_slew_ppm_per_s.store(o.fine_slew_ppm_per_s.load());
            fine_band_ppm = o.fine_band_ppm; max_drift_ppm.store(o.max_drift_ppm.load());
            max_trim_ppm = o.max_trim_ppm; gain_per_s.store(o.gain_per_s.load());
            window_s = o.window_s; min_samples = o.min_samples;
            return *this;
        }
    };

    explicit ClockLock(double trim_ppm = 0) : ClockLock(Config{}, trim_ppm) {}
    ClockLock(Config c, double trim_ppm) : c_(c), trim_(clamp_trim(trim_ppm)), base_(trim_) {}
    // beam_race_ is atomic (set from the menu thread, read on the screen
    // thread): an explicit copy, since an atomic member deletes the
    // implicit one. Copying carries the mode with it; the screen's start
    // reset preserves it separately (clock_lock_start).
    ClockLock(const ClockLock& o)
        : c_(o.c_), trim_(o.trim_), base_(o.base_), have_(o.have_), estimated_(o.estimated_),
          last_t_(o.last_t_), last_slack_(o.last_slack_), phase_(o.phase_), integral_(o.integral_),
          escape_dir_(o.escape_dir_), updates_(o.updates_), history_(o.history_), event_(o.event_), clamp_s_(o.clamp_s_), off_target_s_(o.off_target_s_), diverged_(o.diverged_), drift_ppm_(o.drift_ppm_), fit_clamp_hits_(o.fit_clamp_hits_), base_clamp_hits_(o.base_clamp_hits_), drift_cap_hits_(o.drift_cap_hits_), lsq_(o.lsq_), lsq_event_(o.lsq_event_), lsq_zero_cap_(o.lsq_zero_cap_), lsq_unqualified_(o.lsq_unqualified_), lsq_event_resets_(o.lsq_event_resets_), lsq_watchdog_resets_(o.lsq_watchdog_resets_), lsq_rate_gated_s_(o.lsq_rate_gated_s_), lsq_prior_valid_(o.lsq_prior_valid_), lsq_prior_ppm_(o.lsq_prior_ppm_), lsq_prior_ready_us_(o.lsq_prior_ready_us_), lsq_event_carries_(o.lsq_event_carries_), lsq_prior_s_(o.lsq_prior_s_), lsq_judged_s_(o.lsq_judged_s_), lsq_valid_s_(o.lsq_valid_s_), lsq_settled_s_(o.lsq_settled_s_), lsq_ever_settled_(o.lsq_ever_settled_), lsq_duty_judged_s_(o.lsq_duty_judged_s_), lsq_duty_settled_s_(o.lsq_duty_settled_s_), lsq_since_event_s_(o.lsq_since_event_s_), lsq_await_valid_(o.lsq_await_valid_), lsq_await_settled_(o.lsq_await_settled_), lsq_last_ev_valid_s_(o.lsq_last_ev_valid_s_), lsq_last_ev_settle_s_(o.lsq_last_ev_settle_s_), lsq_max_ev_valid_s_(o.lsq_max_ev_valid_s_), lsq_max_ev_settle_s_(o.lsq_max_ev_settle_s_), last_watchdog_(o.last_watchdog_), last_watchdog_err_us_(o.last_watchdog_err_us_), last_watchdog_drift_ppm_(o.last_watchdog_drift_ppm_), last_watchdog_deadline_s_(o.last_watchdog_deadline_s_), last_watchdog_count_s_(o.last_watchdog_count_s_) {
        beam_race_.store(o.beam_race_.load());
        estimator_.store(o.estimator_.load());
    }
    ClockLock& operator=(const ClockLock& o) {
        if (this == &o) return *this;
        c_ = o.c_;
        trim_ = o.trim_;
        base_ = o.base_;
        have_ = o.have_;
        estimated_ = o.estimated_;
        beam_race_.store(o.beam_race_.load());
        last_t_ = o.last_t_;
        last_slack_ = o.last_slack_;
        phase_ = o.phase_;
        integral_ = o.integral_;
        escape_dir_ = o.escape_dir_;
        updates_ = o.updates_;
        history_ = o.history_;
        event_ = o.event_; clamp_s_ = o.clamp_s_; off_target_s_ = o.off_target_s_; diverged_ = o.diverged_;
        drift_ppm_ = o.drift_ppm_; fit_clamp_hits_ = o.fit_clamp_hits_;
        base_clamp_hits_ = o.base_clamp_hits_; drift_cap_hits_ = o.drift_cap_hits_;
        lsq_ = o.lsq_; lsq_event_ = o.lsq_event_;
        lsq_zero_cap_ = o.lsq_zero_cap_; lsq_unqualified_ = o.lsq_unqualified_; lsq_event_resets_ = o.lsq_event_resets_; lsq_watchdog_resets_ = o.lsq_watchdog_resets_; lsq_rate_gated_s_ = o.lsq_rate_gated_s_;
        lsq_prior_valid_ = o.lsq_prior_valid_; lsq_prior_ppm_ = o.lsq_prior_ppm_;
        lsq_prior_ready_us_ = o.lsq_prior_ready_us_;
        lsq_event_carries_ = o.lsq_event_carries_; lsq_prior_s_ = o.lsq_prior_s_;
        lsq_judged_s_ = o.lsq_judged_s_; lsq_valid_s_ = o.lsq_valid_s_;
        lsq_settled_s_ = o.lsq_settled_s_; lsq_ever_settled_ = o.lsq_ever_settled_;
        lsq_duty_judged_s_ = o.lsq_duty_judged_s_;
        lsq_duty_settled_s_ = o.lsq_duty_settled_s_;
        lsq_since_event_s_ = o.lsq_since_event_s_;
        lsq_await_valid_ = o.lsq_await_valid_;
        lsq_await_settled_ = o.lsq_await_settled_;
        lsq_last_ev_valid_s_ = o.lsq_last_ev_valid_s_;
        lsq_last_ev_settle_s_ = o.lsq_last_ev_settle_s_;
        lsq_max_ev_valid_s_ = o.lsq_max_ev_valid_s_;
        lsq_max_ev_settle_s_ = o.lsq_max_ev_settle_s_;
        last_watchdog_ = o.last_watchdog_; last_watchdog_err_us_ = o.last_watchdog_err_us_;
        last_watchdog_drift_ppm_ = o.last_watchdog_drift_ppm_;
        last_watchdog_deadline_s_ = o.last_watchdog_deadline_s_;
        last_watchdog_count_s_ = o.last_watchdog_count_s_;
        estimator_.store(o.estimator_.load());
        return *this;
    }

    // A second's pictures: their median slack at time t (s). Returns the trim
    // to apply, ppm.
    // qualified=false: this second must not enter the rate fit
    // (transition second, replaced-heavy, too few pictures - the
    // caller judges; phase-reliability design section 2.3). The
    // trim holds; phase/integral bookkeeping continues so the next
    // qualified fit is continuous. event_racing tags the ready
    // event (1 strip-0 queued, 2 strip-0 decode-end in TEAR front
    // mode, 0 whole-picture, -1 unknown): a change clears the fit
    // window - never mix populations in one fit.
    // fitted_slack_us: the LSQ line's predicted slack for the
    // newest picture (caller computes it against the deadline
    // grid), -1 unknown. In Lsq4 mode with a valid fit it is the
    // phase the drift term judges, instead of the median.
    // suppress_off_target (run 34): the caller holds the
    // off-target watchdog while Phase Target != 0 (the dial
    // deliberately parks slack far from the walk target, so
    // off-target is the requested state, not divergence) or
    // Camera Lock is engaged but not yet settled (phase is
    // still acquiring; the panel lock is not the loop moving
    // it). Suppressed seconds do not accumulate, so lifting
    // suppression needs a fresh deadline of bad seconds. The
    // clamp watchdog is never suppressed: base pinned at
    // +-300 is a broken estimate whatever the phase request.
    double update(double t, double slack_us, double refresh_us,
                  bool qualified = true, int event_racing = -1,
                  double fitted_slack_us = -1,
                  bool suppress_off_target = false) {
        if (have_ && (t - last_t_ > 3 || t <= last_t_)) reset();
        double dt = 1;
        if (have_) {
            dt = t - last_t_;
            integral_ += trim_ * dt;  // the trim held since the last sample
            // Unwrap: the slack crosses the refresh boundary while unlocked.
            double d = slack_us - last_slack_;
            while (d > refresh_us / 2) d -= refresh_us;
            while (d < -refresh_us / 2) d += refresh_us;
            phase_ += d;
            // A ready-event step (degraded trip/restore switches the
            // event the slack is of; racing on/off likewise) steps
            // the median by ms in one second - no crystal does that.
            // Clear the fit window so the step cannot read as a
            // ~1000 ppm slope; base_ itself is kept.
            if (std::fabs(d) > 4000) history_.clear();
        } else {
            phase_ = slack_us;
            integral_ = 0;
            have_ = true;
        }
        last_t_ = t;
        last_slack_ = slack_us;
        ++updates_;
        if (event_racing >= 0 && event_ != event_racing) {
            if (event_ >= 0) history_.clear();
            event_ = event_racing;
        }
        // Divergence watchdog: base_ pinned at the clamp >20 s,
        // or the slack outside target +-3 ms past the
        // authority-scaled deadline (off_target_deadline_s)
        // while estimated, means the estimator is not describing
        // this link. Reset to the current trim (bounded), clear
        // the window, and record which watchdog fired with the
        // error/drift/deadline for the caller to log loudly -
        // never silently.
        // The slack judged is the one the drift term judges
        // (run 39, round9 P1): in Lsq4 with a fresh fit that is
        // the fitted slack, not the median - fitted (mean-delay
        // line) vs median differ systematically on a one-sided
        // late tail, and judging the median false-tripped the
        // watchdog on a loop that was holding its fitted phase,
        // then reset nothing the LSQ path reads. In Current (and
        // in the screen's CURRENT fallback, which flips the mode
        // here) the median is the actuating slack and stays
        // judged. The caller logs fitted-median delta so the
        // offset itself is measured, not assumed.
        const bool lsq_actuating =
            estimator_.load() == Estimator::Lsq4 &&
            fitted_slack_us >= 0 &&
            lsq_.valid_at(uint64_t(t * 1e6));
        const double wd_slack = lsq_actuating ? fitted_slack_us : slack_us;
        const double wd_err = target_us() - wd_slack;
        if (estimated_ && std::fabs(base_) >= 299) ++clamp_s_; else clamp_s_ = 0;
        if (estimated_ && !suppress_off_target && std::fabs(wd_err) > 3000)
            ++off_target_s_;
        else off_target_s_ = 0;
        const double off_deadline =
            off_target_deadline_s(wd_err, c_.max_drift_ppm.load());
        if (clamp_s_ > 20 || off_target_s_ > off_deadline) {
            last_watchdog_ = clamp_s_ > 20 ? Watchdog::Clamp
                                           : Watchdog::OffTarget;
            last_watchdog_err_us_ = wd_err;
            last_watchdog_drift_ppm_ = drift_ppm_;
            last_watchdog_deadline_s_ =
                last_watchdog_ == Watchdog::Clamp ? 20.0 : off_deadline;
            last_watchdog_count_s_ =
                last_watchdog_ == Watchdog::Clamp ? clamp_s_ : off_target_s_;
            estimated_ = false;
            history_.clear();
            base_ = std::clamp(trim_, -300.0, 300.0);
            clamp_s_ = off_target_s_ = 0;
            ++diverged_;
            // In Lsq4 the reset must reach the fit (run 39): a
            // fit pinned past the clamp or holding the wrong
            // phase re-pins base_ the next qualified second if
            // it survives. Clearing it holds trim while it
            // re-forms; past 5 judged seconds invalid the
            // screen's starvation watchdog actuates CURRENT
            // until a fresh fit forms - the bounded fallback.
            if (estimator_.load() == Estimator::Lsq4) {
                lsq_.reset();
                ++lsq_watchdog_resets_;
                // A diverged estimate's rate is not a prior
                // (run 43): the forming period after a watchdog
                // reset holds, it does not drift on the rate
                // the watchdog just distrusted.
                lsq_prior_valid_ = false;
            }
        }
        if (!qualified) return trim_;
        if (estimator_.load() == Estimator::Lsq4 &&
            lsq_.valid_at(uint64_t(t * 1e6))) {
            // Phase early, rate sigma-gated (run 42, round9
            // P1): from first valid (1.5 s) the fitted slack
            // below drives the drift term, but base_ moves
            // toward the fit rate only when settled or slope
            // noise sigma < 100 ppm - at 1.5 s sigma is
            // hundreds of ppm on a jittery link, so the raw
            // rate is noise the 50 ppm/s limit (run 35) only
            // bounds. The move blends by (span/settle_span)^2
            // until settled (weight 1), still capped at
            // 50 ppm/s: a pipeline-delay step reads as a huge
            // rate for up to a window and must cost a bounded,
            // brief trim error, never a drive to the clamp.
            // A gated second holds base at the saved/seeded
            // rate (estimated_ unchanged: a cold lock stays
            // not-yet-estimated, so drift rides the trim) and
            // counts itself for the log. Staleness judged
            // too: a fit whose newest sample is over 2 s old
            // never actuates (valid_at).
            const auto& fit = lsq_.fit();
            if (LsqEstimator::rate_gate_open(fit)) {
                const double raw = fit.rate_ppm;
                if (raw > 300.0 || raw < -300.0) ++fit_clamp_hits_;
                const double want = std::clamp(raw, -300.0, 300.0);
                const double w = LsqEstimator::rate_blend_weight(fit);
                // Run 72: estimated-state cap at CURRENT's
                // 10 ppm/s, not 50 - see rate_blend_weight
                // (flight rate noise). Cold acquisition
                // (not yet estimated) keeps 50 so a fresh
                // lock still reaches the camera rate fast;
                // the drift term holds phase meanwhile.
                const double cap = estimated_ ? 10.0 : 50.0;
                base_ += std::clamp(w * (want - base_),
                                    -cap * dt, cap * dt);
                estimated_ = true;
            } else {
                ++lsq_rate_gated_s_;
            }
        } else if (estimator_.load() == Estimator::Lsq4 &&
                   !lsq_prior_usable(t)) {
            // Fit not valid yet (first ~1.5 s, or after a reset)
            // and no carried rate: hold trim, no drift on an
            // unformed estimate. Settle state is in the log;
            // this is the honest acquiring behaviour the A/B
            // measures.
            drift_ppm_ = 0;
            return trim_;
        }
        // Event-tag rate carry (run 43, round9 P2): a degrade
        // trip/restore resets the fit (the ready event steps by
        // ms; populations never mix), but the crystal rate is
        // event-independent. Holding trim with zero drift for
        // the >=1.5 s re-form - exactly while phase is
        // disturbed, and forever unsettled if degrade cycles
        // faster than the window - threw that rate away. Now
        // feed_pictures carries the pre-reset rate as a prior
        // and the forming period actuates it as base with drift
        // on the median slack (the fitted line does not exist
        // yet; the median is this event's own population).
        // Once the fit is valid, phase and the sigma-gated rate
        // blend take over from the prior-held base as before.
        const bool lsq_forming_prior =
            estimator_.load() == Estimator::Lsq4 &&
            !lsq_.valid_at(uint64_t(t * 1e6));
        if (lsq_forming_prior) {
            base_ = lsq_prior_ppm_;
            estimated_ = true;
            ++lsq_prior_s_;
        }
        // phase(t) - integral(trim) falls at the camera's own rate (the trim
        // that would hold the slack): its slope is -base.
        if (estimator_.load() == Estimator::Lsq4) {
            // Phase from the fitted line when it is the
            // actuating fit (valid and fresh, as the watchdog
            // judged); the median otherwise - in particular
            // the forming-on-prior seconds above judge the
            // median even if a stale fitted value was passed.
            if (lsq_actuating) slack_us = fitted_slack_us;
        } else {
        history_.push_back({t, phase_ - integral_});
        while (!history_.empty() && t - history_.front().t > c_.window_s) history_.pop_front();
        if (history_.size() >= c_.min_samples) {
            // Estimator robustness (2026-12-10 flight: camera ppm
            // wandering +-1000-1500, phase rotating, replaced frames
            // even with Beam Racing OFF): a 5 s fit over ms-noise
            // medians has ~1000 ppm slope noise, ready-event steps
            // (degraded trip/restore, racing on/off) step the phase,
            // and the first fit was taken raw. A real camera/panel
            // rate offset is a crystal offset - hundreds of ppm, not
            // thousands - so: clamp the fit to +-300 ppm (phase-reliability design: legitimate trims are tens of ppm), blend the
            // first fit from the current trim instead of taking it
            // raw, and rate-limit base_ movement to 10 ppm/s so one
            // noisy window cannot swing the estimate. The drift term
            // still corrects phase at up to max_drift on top.
            // Trim decomposition (run 25, measured trim -367..-411 ppm
            // with camera/base -120..-200 ppm under Fast Settle): the
            // logged trim is base + drift, and only base is a crystal
            // offset. base stays clamped +-300 - widening it would
            // admit the fit's ~1000 ppm slope noise as a rate. Drift
            // is the phase-correction term (gain * err, Fast cap
            // 500 ppm): -411 with base -200 is drift -211, i.e. a
            // persistent ~-3.5 ms phase error at Fast gain 0.06, not
            // a crystal running -411. So the clamp is not widened;
            // instead fit/base clamp hits and the live drift are
            // counted and logged (screen-lock line), so the next log
            // proves which term is large. The watchdog above is
            // unchanged: base pinned at the clamp >20 s still resets.
            const double raw_fit = -fit_slope();
            if (raw_fit > 300.0 || raw_fit < -300.0) ++fit_clamp_hits_;
            const double fit = std::clamp(raw_fit, -300.0, 300.0);
            if (!estimated_) {
                base_ = trim_ + std::clamp(0.25 * (fit - trim_), -100.0, 100.0);
            } else {
                base_ += std::clamp(0.05 * (fit - base_), -10.0, 10.0);
            }
            if (base_ > 300.0 || base_ < -300.0) ++base_clamp_hits_;
            base_ = std::clamp(base_, -300.0, 300.0);
            estimated_ = true;
        }
        }  // Current estimator fit
        // Toward the target without crossing the deadline: the error is taken
        // inside [0, refresh), never round it. As fast as can still be undone
        // in time at the trim's slew (stopping distance v^2 / 2a), slower near
        // the target. The retune fields are atomics (Fast Settle writes them
        // from the menu thread): one load each, so this second's step uses
        // one consistent preset even if the toggle flips mid-second.
        const double slew = c_.slew_ppm_per_s.load();
        const double fine_slew = c_.fine_slew_ppm_per_s.load();
        const double max_drift = c_.max_drift_ppm.load();
        const double gain = c_.gain_per_s.load();
        double err = target_us() - slack_us;
        // Near the 0 / refresh_us wrap boundary, phase jitter can flip slack
        // across 0 and reverse err's sign every second, pinning the loop on
        // the worst phase. Latch one escape direction until clear of the edge.
        // (Upstream f23dfe8's wrap-escape latch, both presets; its 2:1
        // cadence, per-ratio rates and unconditional slew are not taken.)
        const double edge = refresh_us * 0.15;
        if (slack_us < edge || slack_us > refresh_us - edge) {
            if (escape_dir_ == 0) escape_dir_ = (err >= 0) ? 1 : -1;
            err = escape_dir_ * (refresh_us * 0.5);
        } else if (std::fabs(err) < refresh_us * 0.30) {
            escape_dir_ = 0;
        }
        const double room = std::sqrt(2 * slew * std::fabs(err)) * 0.7;
        const double drift =
            std::copysign(std::min({max_drift, room, gain * std::fabs(err)}), err);
        drift_ppm_ = drift;
        if (std::fabs(drift) >= max_drift) ++drift_cap_hits_;
        const double want = clamp_trim((estimated_ ? base_ : trim_) + drift);
        const bool far = std::fabs(want - trim_) > c_.fine_band_ppm;
        const double step = (far ? slew : fine_slew) * dt;
        trim_ += std::clamp(want - trim_, -step, step);
        return trim_;
    }

    double trim_ppm() const { return trim_; }
    double target_us() const { return beam_race_.load() ? c_.beam_slack_us.load() : c_.target_slack_us.load(); }
    double beam_target_us() const { return c_.beam_slack_us.load(); }
    // Fast Settle (HUD: DISPLAY > ADVANCED > Fast Settle): the
    // clock-lock-gain-test retune, applied LIVE. The retune fields are
    // atomics, read on the screen thread in update(), so the running lock
    // picks the new gain and slew up at its next one-second update - no
    // link-up or restart. Standard is today's values (gain 0.02/s, slew
    // 4/1 ppm/s, drift cap 200 ppm); Fast is the test branch's (gain
    // 0.06/s, slew 40/2 ppm/s, drift cap 500 ppm). The 0.05 estimate blend
    // and the +-2500 ppm trim cap are unchanged in both presets, as are
    // the 5 s window and min_samples 4.
    void set_fast_settle(bool fast) {
        if (fast) {
            c_.gain_per_s.store(0.06);
            c_.slew_ppm_per_s.store(40.0);
            c_.fine_slew_ppm_per_s.store(2.0);
            c_.max_drift_ppm.store(500);
        } else {
            c_.gain_per_s.store(0.02);
            c_.slew_ppm_per_s.store(4.0);
            c_.fine_slew_ppm_per_s.store(1.0);
            c_.max_drift_ppm.store(200);
        }
    }
    // The /tmp/kestrel-screenlock-target-us hook sets whichever target is
    // live: the beam one while racing, the whole-picture one otherwise.
    void set_target_us(double us) {
        if (beam_race_.load()) c_.beam_slack_us.store(us);
        else c_.target_slack_us.store(us);
    }
    // The beam target itself, whichever target is live: Slack Floor
    // raises it from the menu thread (display/slack_floor.hpp),
    // including while degraded mode has the racing flag off and
    // set_target_us would write the whole-picture target instead.
    void set_beam_target_us(double us) { c_.beam_slack_us.store(us); }
    // Beam racing: the lock follows the first strip's ready times, at
    // beam_slack_us instead of target_slack_us. The screen calls this when
    // the mode changes; which event the slack is of is decided by the
    // ready times the screen feeds it (queue_frame pushes strip-0 times
    // while racing, whole-picture times otherwise).
    void set_beam_race(bool on) { beam_race_.store(on); }
    bool beam_race() const { return beam_race_.load(); }
    // The camera's rate as a trim (what holds the slack), once estimated.
    bool estimated() const { return estimated_; }
    double base_ppm() const { return base_; }
    void reset() {
        have_ = false;
        estimated_ = false;
        escape_dir_ = 0;
        clamp_s_ = off_target_s_ = 0;
        history_.clear();
        updates_ = 0;
        lsq_.reset();
        lsq_event_ = -1;
        // A new link/unit/session: no carried rate, and the
        // settle-duty metrics start over (run 43). Cumulative
        // counters (evreset/evcarry/rategated/priors) survive,
        // like diverged_.
        lsq_prior_valid_ = false;
        lsq_judged_s_ = lsq_valid_s_ = lsq_settled_s_ = 0;
        lsq_ever_settled_ = false;
        lsq_duty_judged_s_ = lsq_duty_settled_s_ = 0;
        lsq_since_event_s_ = 0;
        lsq_await_valid_ = lsq_await_settled_ = false;
        lsq_last_ev_valid_s_ = lsq_last_ev_settle_s_ = -1;
        lsq_max_ev_valid_s_ = lsq_max_ev_settle_s_ = -1;
    }
    // The camera's rate known already (an air unit seen before): the trim
    // goes there at the slew, not in a step, and the phase with it. Later
    // estimates refine it.
    void expect_rate(double ppm) {
        reset();
        base_ = std::clamp(ppm, -300.0, 300.0);
        estimated_ = true;
    }
    // Seconds of pictures since the last reset or set_rate. The first
    // estimates swing (+240 ppm seen on the way to +135): an estimate is
    // worth keeping after a couple of minutes.
    unsigned updates() const { return updates_; }
    unsigned diverged() const { return diverged_; }  // watchdog resets so far
    // Last watchdog fire (run 34), for the caller's log line.
    Watchdog last_watchdog() const { return last_watchdog_; }
    double last_watchdog_err_us() const { return last_watchdog_err_us_; }
    double last_watchdog_drift_ppm() const { return last_watchdog_drift_ppm_; }
    double last_watchdog_deadline_s() const { return last_watchdog_deadline_s_; }
    unsigned last_watchdog_count_s() const { return last_watchdog_count_s_; }
    unsigned off_target_s() const { return off_target_s_; }
    // Estimator mode, live from the menu thread. Switching to
    // Lsq4 does not reset the shadow fit (it has been running);
    // switching back resumes the current stack where it was.
    void set_estimator(Estimator m) { estimator_.store(m); }
    Estimator estimator() const { return estimator_.load(); }
    // Per-picture samples for the LSQ fit (shadow in Current
    // mode): (capture stamp air clock us, ready ground clock us).
    // Unqualified seconds and ready-event changes never enter the
    // fit - same population rules as the median fit.
    void feed_pictures(const std::vector<std::pair<uint64_t, uint64_t>>& pairs,
                       bool qualified, int event_racing) {
        if (event_racing >= 0 && lsq_event_ != event_racing) {
            if (lsq_event_ >= 0) {
                capture_lsq_prior(pairs);
                lsq_.reset();
                ++lsq_event_resets_;
                lsq_since_event_s_ = 0;
                lsq_await_valid_ = lsq_await_settled_ = true;
            }
            lsq_event_ = event_racing;
        }
        if (qualified) {
            const unsigned epochs_before = lsq_.fit().epoch_resets;
            for (const auto& pr : pairs) {
                // Zero capture stamps counted, not silently skipped
                // (run 32: every stamp was zero, n stayed 0, rejected
                // stayed 0, nothing in the log said why).
                if (!pr.first) ++lsq_zero_cap_;
                else lsq_.add(int64_t(pr.first), pr.second);
            }
            // Batched refit (run 43): one refit per judged
            // second, after the whole batch is in - every
            // consumer reads the fit after this call.
            lsq_.flush();
            // An epoch re-anchor (gap/air restart) is a new
            // clock population: a carried rate from before it
            // is not this unit's rate any more.
            if (lsq_.fit().epoch_resets != epochs_before)
                lsq_prior_valid_ = false;
        } else {
            lsq_unqualified_ += unsigned(pairs.size());
        }
        note_lsq_judged_second();
    }
    const LsqEstimator::Fit& lsq_fit() const { return lsq_.fit(); }
    // Fit valid and newest sample <=2 s old at now_us (run 35):
    // every actuation/anchor use judges this, not fit().valid.
    bool lsq_valid_at(uint64_t now_us) const {
        return lsq_.valid_at(now_us);
    }
    unsigned lsq_zero_cap() const { return lsq_zero_cap_; }
    unsigned lsq_unqualified() const { return lsq_unqualified_; }
    unsigned lsq_event_resets() const { return lsq_event_resets_; }
    unsigned lsq_watchdog_resets() const { return lsq_watchdog_resets_; }
    // Sigma gate state for the log (run 42): whether this
    // second's fit may move base_, and judged seconds it held.
    bool lsq_rate_gate_open() const {
        return LsqEstimator::rate_gate_open(lsq_.fit());
    }
    unsigned lsq_rate_gated_s() const { return lsq_rate_gated_s_; }
    // Event-tag rate carry (run 43) for the log: carries
    // counted, the live prior (ppm, valid flag), and judged
    // seconds actuated on it while the fit re-formed.
    unsigned lsq_event_carries() const { return lsq_event_carries_; }
    bool lsq_prior_valid() const { return lsq_prior_valid_; }
    double lsq_prior_ppm() const { return lsq_prior_ppm_; }
    unsigned lsq_prior_s() const { return lsq_prior_s_; }
    // Settle metrics (run 43): judged/valid/settled seconds
    // this session, settled duty since first settle (the
    // round9 gate is >90% after first settle; -1 until then),
    // and judged seconds from the last event-tag reset to the
    // fit next reading valid / settled (last and worst, -1
    // until one completes). Counted in feed_pictures, which
    // the screen calls once per judged second - including
    // unqualified and config-skip seconds, which are judged
    // seconds the fit was not settled for.
    unsigned lsq_judged_s() const { return lsq_judged_s_; }
    unsigned lsq_valid_s() const { return lsq_valid_s_; }
    unsigned lsq_settled_s() const { return lsq_settled_s_; }
    double lsq_settled_duty_pct() const {
        return lsq_duty_judged_s_
                   ? 100.0 * lsq_duty_settled_s_ / lsq_duty_judged_s_
                   : -1;
    }
    unsigned lsq_duty_judged_s() const { return lsq_duty_judged_s_; }
    unsigned lsq_duty_settled_s() const { return lsq_duty_settled_s_; }
    int lsq_last_ev_valid_s() const { return lsq_last_ev_valid_s_; }
    int lsq_last_ev_settle_s() const { return lsq_last_ev_settle_s_; }
    int lsq_max_ev_valid_s() const { return lsq_max_ev_valid_s_; }
    int lsq_max_ev_settle_s() const { return lsq_max_ev_settle_s_; }
    // Known pipeline config change (run 39: video mode, Codec
    // Clock, Strips/Early Strip - the screen is told by the menu
    // path): the ready-cap delay is about to step, so both fits
    // start over instead of reading the step as a rate. Base and
    // trim are kept - the crystal did not change, only the
    // pipeline delay did.
    void lsq_config_reset() {
        lsq_.config_reset();
        history_.clear();
        // Scope (run 43): the carry is for degrade/event
        // resets. A config toggle keeps base_/trim as before
        // but does not arm the forming drift - its re-form
        // behaviour is unchanged until benched separately.
        lsq_prior_valid_ = false;
    }
    double lsq_predicted_ready_us(int64_t cap_us) const {
        return lsq_.predicted_ready_us(cap_us);
    }
    // Trim decomposition for the log (see the fit clamp comment):
    // trim = base (crystal, +-300 clamp) + drift (phase term).
    double drift_ppm() const { return drift_ppm_; }
    unsigned fit_clamp_hits() const { return fit_clamp_hits_; }
    unsigned base_clamp_hits() const { return base_clamp_hits_; }
    unsigned drift_cap_hits() const { return drift_cap_hits_; }

  private:
    // Capture the pre-reset rate as the forming prior (run 43,
    // see update()). Source order: the fit rate when it was
    // actuating-grade (valid, fresh against this batch,
    // settled or sigma gate open, plausible) - it is fresher
    // than the blended base; else base_ when estimated (the
    // rate trim was actually holding); else keep an existing
    // prior across a flap (degrade trips back before the fit
    // re-formed - the rate did not change in between), unless
    // it has aged out. No source, no prior: a cold lock forms
    // exactly as before. Carries count only when a prior is
    // live after the reset.
    void capture_lsq_prior(
        const std::vector<std::pair<uint64_t, uint64_t>>& pairs) {
        const auto& fit = lsq_.fit();
        const uint64_t batch_ready =
            pairs.empty() ? fit.last_ready_us : pairs.front().second;
        const bool fit_fresh =
            fit.last_ready_us && batch_ready >= fit.last_ready_us &&
            batch_ready - fit.last_ready_us <= LsqEstimator::kStaleUs;
        if (fit.valid && fit_fresh &&
            LsqEstimator::rate_gate_open(fit) &&
            std::fabs(fit.rate_ppm) < LsqEstimator::kPlausibleRatePpm) {
            lsq_prior_ppm_ = std::clamp(fit.rate_ppm, -300.0, 300.0);
            lsq_prior_ready_us_ = fit.last_ready_us;
            lsq_prior_valid_ = true;
        } else if (estimated_) {
            lsq_prior_ppm_ = std::clamp(base_, -300.0, 300.0);
            lsq_prior_ready_us_ = batch_ready;
            lsq_prior_valid_ = true;
        } else if (lsq_prior_valid_ &&
                   batch_ready >= lsq_prior_ready_us_ &&
                   batch_ready - lsq_prior_ready_us_ > kLsqPriorMaxAgeUs) {
            lsq_prior_valid_ = false;  // flap keep aged out
        }
        if (lsq_prior_valid_) ++lsq_event_carries_;
    }
    // Prior usable at update time t (s, ground clock): live
    // and no older than the cap. The screen's starvation
    // fallback actuates CURRENT past 5 judged seconds without
    // a valid fit, so 10 s only bounds flap-keep resurrection
    // and a fallback that never engaged - a carried rate must
    // not actuate indefinitely on a fit that never re-forms.
    static constexpr uint64_t kLsqPriorMaxAgeUs = 10000000;
    bool lsq_prior_usable(double t) {
        if (!lsq_prior_valid_) return false;
        const uint64_t now_us = uint64_t(t * 1e6);
        if (now_us >= lsq_prior_ready_us_ &&
            now_us - lsq_prior_ready_us_ > kLsqPriorMaxAgeUs) {
            lsq_prior_valid_ = false;
            return false;
        }
        return true;
    }
    // Settle metrics accounting (run 43, see getters): one
    // call per feed_pictures, i.e. per judged second.
    void note_lsq_judged_second() {
        const auto& fit = lsq_.fit();
        ++lsq_judged_s_;
        if (fit.valid) ++lsq_valid_s_;
        if (fit.settled) ++lsq_settled_s_;
        if (lsq_ever_settled_) {
            ++lsq_duty_judged_s_;
            if (fit.settled) ++lsq_duty_settled_s_;
        } else if (fit.settled) {
            lsq_ever_settled_ = true;
            lsq_duty_judged_s_ = 1;
            lsq_duty_settled_s_ = 1;
        }
        if (lsq_await_valid_ || lsq_await_settled_) {
            if (lsq_await_valid_ && fit.valid) {
                lsq_last_ev_valid_s_ = int(lsq_since_event_s_);
                lsq_max_ev_valid_s_ =
                    std::max(lsq_max_ev_valid_s_, lsq_last_ev_valid_s_);
                lsq_await_valid_ = false;
            }
            if (lsq_await_settled_ && fit.settled) {
                lsq_last_ev_settle_s_ = int(lsq_since_event_s_);
                lsq_max_ev_settle_s_ =
                    std::max(lsq_max_ev_settle_s_, lsq_last_ev_settle_s_);
                lsq_await_settled_ = false;
            }
            ++lsq_since_event_s_;
        }
    }
    struct Sample { double t, q; };
    double fit_slope() const {
        double st = 0, sq = 0;
        for (auto &s : history_) { st += s.t; sq += s.q; }
        const double n = double(history_.size()), mt = st / n, mq = sq / n;
        double num = 0, den = 0;
        for (auto &s : history_) { num += (s.t - mt) * (s.q - mq); den += (s.t - mt) * (s.t - mt); }
        return den > 0 ? num / den : 0;
    }
    double clamp_trim(double v) const { return std::clamp(v, -c_.max_trim_ppm, c_.max_trim_ppm); }

    Config c_;
    double trim_, base_;
    bool have_ = false, estimated_ = false;
    std::atomic<bool> beam_race_{false};
    double last_t_ = 0, last_slack_ = 0, phase_ = 0, integral_ = 0;
    int escape_dir_ = 0;
    int event_ = -1; unsigned clamp_s_ = 0, off_target_s_ = 0, diverged_ = 0;
    double drift_ppm_ = 0;
    unsigned fit_clamp_hits_ = 0, base_clamp_hits_ = 0, drift_cap_hits_ = 0;
    unsigned updates_ = 0;
    std::deque<Sample> history_;
    std::atomic<Estimator> estimator_{Estimator::Current};
    LsqEstimator lsq_;
    int lsq_event_ = -1;
    unsigned lsq_zero_cap_ = 0, lsq_unqualified_ = 0, lsq_event_resets_ = 0;
    unsigned lsq_watchdog_resets_ = 0;
    unsigned lsq_rate_gated_s_ = 0;
    // Event-tag rate carry (run 43): prior rate + when its
    // evidence was newest (ground clock us, for the age cap).
    bool lsq_prior_valid_ = false;
    double lsq_prior_ppm_ = 0;
    uint64_t lsq_prior_ready_us_ = 0;
    unsigned lsq_event_carries_ = 0;
    unsigned lsq_prior_s_ = 0;
    // Settle metrics (run 43), per session (reset() clears).
    unsigned lsq_judged_s_ = 0, lsq_valid_s_ = 0, lsq_settled_s_ = 0;
    bool lsq_ever_settled_ = false;
    unsigned lsq_duty_judged_s_ = 0, lsq_duty_settled_s_ = 0;
    unsigned lsq_since_event_s_ = 0;
    bool lsq_await_valid_ = false, lsq_await_settled_ = false;
    int lsq_last_ev_valid_s_ = -1, lsq_last_ev_settle_s_ = -1;
    int lsq_max_ev_valid_s_ = -1, lsq_max_ev_settle_s_ = -1;
    Watchdog last_watchdog_ = Watchdog::None;
    double last_watchdog_err_us_ = 0, last_watchdog_drift_ppm_ = 0;
    double last_watchdog_deadline_s_ = 0;
    unsigned last_watchdog_count_s_ = 0;
};

}  // namespace display
