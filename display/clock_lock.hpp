#pragma once
// AR9311 screens follow the camera by their pixel clock (fpvOS kernel
// parameter artosyn_dsi.clock_trim_ppb), the VRX Pro's Refresh Sync done
// with the one knob the LT9611 bridge takes: its PCR recovers the HDMI clock
// from the DSI stream and follows a clock that moves up to ~5 ppm a second,
// but loses lock over frames of another length or over steps (a re-lock is
// a black screen for a moment: never a step, once the screen is up).
//
// Run 87 simplification: the 4 s LSQ estimator (actuation,
// shadow would-be actuation, and its reseed of SCHED base on
// watchdog/trap) is DELETED. CURRENT/SCHED below is the only
// phase owner; air-stamp constancy lives in display/air_lsq.hpp
// and actuates nothing. Watchdog/trap recovery now reseeds
// base from clamp(trim)/prior only - a stated recovery-path
// change, bench-judged, not a tuning change.
//
// Pure logic, fed once a second, so it is tested without a display
// (tools/test/clock_lock_test.cpp). Slack: how long before the commit
// deadline (the vblank less the screen's lead) a picture is ready, in
// [0, refresh). A trim of +1 ppm (a slower screen) moves every later vblank,
// and so the slack, by +1 us a second against the camera.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <deque>
#include <utility>
#include <vector>


namespace display {

// Circular phase/slack error pinned [-refresh/2, refresh/2):
// +8.333 ms at 60 Hz is next frame, never long way (Alex).
inline double wrap_phase_us(double e, double refresh_us) {
    if (!(refresh_us > 0)) return e;
    e = std::fmod(e + refresh_us * 0.5, refresh_us);
    if (e < 0) e += refresh_us;
    return e - refresh_us * 0.5;
}
// Median of circular slack samples anchored at target: samples
// split across 0/refresh unwrap to target+-refresh/2 first.
inline double circular_percentile_slack_us(std::vector<double> samples,
                                       double refresh_us, double anchor_us, double q) {
    if (samples.empty()) return anchor_us;
    for (double& x : samples) x = anchor_us + wrap_phase_us(x - anchor_us, refresh_us);
    size_t k = size_t(q * double(samples.size() - 1) + 0.5);
    std::nth_element(samples.begin(), samples.begin() + k, samples.end());
    return samples[k];
}
inline double circular_median_slack_us(std::vector<double> samples,
                                       double refresh_us, double anchor_us) {
    return circular_percentile_slack_us(samples, refresh_us, anchor_us, 0.5);
}

class ClockLock {
  public:
    // Which divergence watchdog fired last (run 34): the log names
    // it with the error and drift at the fire, instead of one
    // undifferentiated DIVERGED line for two different faults.
    enum class Watchdog { None = 0, Clamp = 1, OffTarget = 2 };
    // Fast Settle cell (DISPLAY > ADVANCED > Fast Settle):
    // Standard and Fast are today's presets exactly. Sched
    // (run 74, gated, default Standard) is gain-scheduled
    // ACQUISITION only - scheduled gain, delay-compensated
    // braking drift, exponential slew, precision-weighted
    // base prior - over Standard tracking bit-for-bit once
    // settled.
    enum class SettleMode { Standard = 0, Fast = 1, Sched = 2 };
    enum class AcqState { Track = 0, Acquire = 1 };
    enum class AcqReason { None = 0, ColdStart, OperatorMode,
        OperatorTargetStep, OperatorConfig, Watchdog, Reset,
        GapResumeTrack };
    static const char* acq_reason_name(AcqReason r) {
        switch (r) {
            case AcqReason::ColdStart: return "cold-start";
            case AcqReason::OperatorMode: return "operator-mode";
            case AcqReason::OperatorTargetStep: return "operator-target-step";
            case AcqReason::OperatorConfig: return "operator-config";
            case AcqReason::Watchdog: return "watchdog";
            case AcqReason::Reset: return "reset";
            case AcqReason::GapResumeTrack: return "gap-resume-track";
            default: return "none";
        }
    }
    static constexpr double kJumpInnovUs = 1200.0;
    static constexpr double kJumpDriftCapPpm = 500.0;  // run97 Alex: hundreds ppm in seconds fine, native panel no PCR
    static constexpr double kJumpSlewPpmPerS = 250.0;  // recovery seconds; bench kill black/relock only
    static constexpr double kTrackFitWindowS = 45.0;  // SCHED TRACK long fit (canonical)
    static constexpr double kTrackUpdateS = 5.0;
    static constexpr unsigned kSlopeFreezeS = 15;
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
    ClockLock(Config c, double trim_ppm) : c_(c), trim_(clamp_trim(trim_ppm)), base_(trim_) { prev_trim_ppm_ = trim_; }
    // beam_race_ is atomic (set from the menu thread, read on the screen
    // thread): an explicit copy, since an atomic member deletes the
    // implicit one. Copying carries the mode with it; the screen's start
    // reset preserves it separately (clock_lock_start).
    ClockLock(const ClockLock& o)
        : c_(o.c_), trim_(o.trim_), base_(o.base_), have_(o.have_), estimated_(o.estimated_),
          last_t_(o.last_t_), last_slack_(o.last_slack_), phase_(o.phase_), integral_(o.integral_),
          escape_dir_(o.escape_dir_), event_(o.event_),
          clamp_s_(o.clamp_s_), off_target_s_(o.off_target_s_), suppress_s_(o.suppress_s_),
          diverged_(o.diverged_), drift_ppm_(o.drift_ppm_), fit_clamp_hits_(o.fit_clamp_hits_),
          base_clamp_hits_(o.base_clamp_hits_), drift_cap_hits_(o.drift_cap_hits_),
          updates_(o.updates_), history_(o.history_),
          settle_state_(o.settle_state_), last_mode_seen_(o.last_mode_seen_),
          last_err_us_(o.last_err_us_), have_err_(o.have_err_),
          err_ema_us_(o.err_ema_us_), err_ema_valid_(o.err_ema_valid_),
          far_streak_(o.far_streak_), settle_streak_(o.settle_streak_),
          acq_qualified_s_(o.acq_qualified_s_), last_acq_s_(o.last_acq_s_),
          overshoot_us_(o.overshoot_us_), acq_err_sign_(o.acq_err_sign_),
          reacquire_count_(o.reacquire_count_), acquire_entries_(o.acquire_entries_), ever_track_(o.ever_track_), settle_events_(o.settle_events_),
          prior_ppm_(o.prior_ppm_), prior_sigma_ppm_(o.prior_sigma_ppm_),
          prior_valid_(o.prior_valid_), prior_released_(o.prior_released_),
          prior_released_count_(o.prior_released_count_),
          stale_prior_streak_(o.stale_prior_streak_),
          acq_trap_count_(o.acq_trap_count_), acq_giveup_(o.acq_giveup_),
          jump_count_(o.jump_count_), target_delta_count_(o.target_delta_count_),
          last_target_delta_us_(o.last_target_delta_us_),
          trap_grace_s_(o.trap_grace_s_), giveup_clear_streak_(o.giveup_clear_streak_),
          last_jump_innov_us_(o.last_jump_innov_us_),
          jump_correction_us_(o.jump_correction_us_), slope_freeze_s_(o.slope_freeze_s_),
          last_tail_us_(o.last_tail_us_), have_tail_(o.have_tail_),
          last_tail_innov_us_(o.last_tail_innov_us_),
          pending_jump_us_(o.pending_jump_us_), pending_age_s_(o.pending_age_s_),
          pending_since_t_(o.pending_since_t_), pending_settled_(o.pending_settled_),
          relink_check_(o.relink_check_), relink_far_streak_(o.relink_far_streak_),
          drift_ema_ppm_(o.drift_ema_ppm_),
          last_track_update_t_(o.last_track_update_t_), base_updates_(o.base_updates_),
          prev_trim_ppm_(o.prev_trim_ppm_), prev_drift_ppm_(o.prev_drift_ppm_),
          innov_hist_t0_(o.innov_hist_t0_), innov_hist_t1_(o.innov_hist_t1_),
          tail_pending_innov_us_(o.tail_pending_innov_us_), tail_pending_t_(o.tail_pending_t_),
          tail_pending_level_us_(o.tail_pending_level_us_),
          last_tail_segment_t_(o.last_tail_segment_t_), tail_segment_count_(o.tail_segment_count_),
          pulse_cleared_count_(o.pulse_cleared_count_),
          innov_hist0_(o.innov_hist0_), innov_hist1_(o.innov_hist1_), innov_hist_n_(o.innov_hist_n_),
          acq_reason_(o.acq_reason_),
          base_move_ppm_(o.base_move_ppm_),
          last_watchdog_(o.last_watchdog_), last_watchdog_err_us_(o.last_watchdog_err_us_),
          last_watchdog_drift_ppm_(o.last_watchdog_drift_ppm_),
          last_watchdog_deadline_s_(o.last_watchdog_deadline_s_),
          last_watchdog_count_s_(o.last_watchdog_count_s_) {
        beam_race_.store(o.beam_race_.load());
        settle_mode_.store(o.settle_mode_.load());
        pending_target_step_us_.store(o.pending_target_step_us_.load());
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
        event_ = o.event_; clamp_s_ = o.clamp_s_; off_target_s_ = o.off_target_s_;
        suppress_s_ = o.suppress_s_; diverged_ = o.diverged_;
        drift_ppm_ = o.drift_ppm_; fit_clamp_hits_ = o.fit_clamp_hits_;
        base_clamp_hits_ = o.base_clamp_hits_; drift_cap_hits_ = o.drift_cap_hits_;
        last_watchdog_ = o.last_watchdog_; last_watchdog_err_us_ = o.last_watchdog_err_us_;
        last_watchdog_drift_ppm_ = o.last_watchdog_drift_ppm_;
        last_watchdog_deadline_s_ = o.last_watchdog_deadline_s_;
        last_watchdog_count_s_ = o.last_watchdog_count_s_;
        settle_mode_.store(o.settle_mode_.load());
        pending_target_step_us_.store(o.pending_target_step_us_.load());
        settle_state_ = o.settle_state_; last_mode_seen_ = o.last_mode_seen_;
        last_err_us_ = o.last_err_us_; have_err_ = o.have_err_;
        err_ema_us_ = o.err_ema_us_; err_ema_valid_ = o.err_ema_valid_;
        far_streak_ = o.far_streak_; settle_streak_ = o.settle_streak_;
        acq_qualified_s_ = o.acq_qualified_s_; last_acq_s_ = o.last_acq_s_;
        overshoot_us_ = o.overshoot_us_; acq_err_sign_ = o.acq_err_sign_;
        reacquire_count_ = o.reacquire_count_; acquire_entries_ = o.acquire_entries_; ever_track_ = o.ever_track_; settle_events_ = o.settle_events_;
        prior_ppm_ = o.prior_ppm_; prior_sigma_ppm_ = o.prior_sigma_ppm_;
        prior_valid_ = o.prior_valid_; prior_released_ = o.prior_released_;
        prior_released_count_ = o.prior_released_count_;
        stale_prior_streak_ = o.stale_prior_streak_;
        acq_trap_count_ = o.acq_trap_count_; acq_giveup_ = o.acq_giveup_;
        jump_count_ = o.jump_count_; target_delta_count_ = o.target_delta_count_;
        last_target_delta_us_ = o.last_target_delta_us_;
        trap_grace_s_ = o.trap_grace_s_; giveup_clear_streak_ = o.giveup_clear_streak_;
        last_jump_innov_us_ = o.last_jump_innov_us_;
        jump_correction_us_ = o.jump_correction_us_; slope_freeze_s_ = o.slope_freeze_s_;
        last_tail_us_ = o.last_tail_us_; have_tail_ = o.have_tail_;
        last_tail_innov_us_ = o.last_tail_innov_us_;
        pending_jump_us_ = o.pending_jump_us_;
        pending_age_s_ = o.pending_age_s_; pending_since_t_ = o.pending_since_t_;
        pending_settled_ = o.pending_settled_; relink_check_ = o.relink_check_;
        relink_far_streak_ = o.relink_far_streak_; drift_ema_ppm_ = o.drift_ema_ppm_;
        last_track_update_t_ = o.last_track_update_t_; base_updates_ = o.base_updates_;
        prev_trim_ppm_ = o.prev_trim_ppm_; prev_drift_ppm_ = o.prev_drift_ppm_;
        innov_hist_t0_ = o.innov_hist_t0_; innov_hist_t1_ = o.innov_hist_t1_;
        tail_pending_innov_us_ = o.tail_pending_innov_us_; tail_pending_t_ = o.tail_pending_t_;
        tail_pending_level_us_ = o.tail_pending_level_us_;
        last_tail_segment_t_ = o.last_tail_segment_t_; tail_segment_count_ = o.tail_segment_count_;
        pulse_cleared_count_ = o.pulse_cleared_count_;
        innov_hist0_ = o.innov_hist0_; innov_hist1_ = o.innov_hist1_; innov_hist_n_ = o.innov_hist_n_;
        acq_reason_ = o.acq_reason_;
        base_move_ppm_ = o.base_move_ppm_;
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
                  bool suppress_off_target = false,
                  double tail_slack_us = std::numeric_limits<double>::quiet_NaN()) {
        // Pin slack equivalent to target+-refresh/2 (+-8.333ms
        // at 60Hz): beyond wraps next frame, never long way.
        slack_us = target_us() + wrap_phase_us(slack_us - target_us(), refresh_us);
        if (have_ && (t - last_t_ > 3 || t <= last_t_)) {
            // SCHED rearm (run 74): the crystal did not change
            // in the gap - keep an estimated base as the prior
            // instead of disowning it and re-seeding phase from
            // drift-contaminated trim. Other cells: today's
            // reset, bit-for-bit.
            if (sched() && estimated_) resume_preserve_base();
            else reset();
        }
        double dt = 1;
        if (have_) {
            dt = t - last_t_;
            // Run96 ramp integral: caller ramps trim linearly over
            // the second, so applied integral is trapezoid of the
            // ramp endpoints, not end trim (audit integral bias).
            integral_ += 0.5 * (prev_trim_ppm_ + trim_) * dt;
            if (jump_correction_us_ != 0) {
                const double dev_avg = 0.5 * ((prev_trim_ppm_ - base_) +
                                              (trim_ - base_));
                const double before = jump_correction_us_;
                jump_correction_us_ -= dev_avg * dt;
                if (before * jump_correction_us_ <= 0 ||
                    std::fabs(jump_correction_us_) < 10)
                    jump_correction_us_ = 0;  // no overshoot reversal
            }
            // Unwrap: the slack crosses the refresh boundary while unlocked.
            const double d = wrap_phase_us(slack_us - last_slack_, refresh_us);
            phase_ += d;
            // Rebase unwrapped phase/history by whole frames:
            // slope unchanged, representation stays pinned.
            if (refresh_us > 0 && std::fabs(phase_) >= refresh_us) {
                const double shift = std::round(phase_ / refresh_us) * refresh_us;
                phase_ -= shift;
                for (auto& sm : history_) sm.q -= shift;
            }
            // A ready-event step (degraded trip/restore switches the
            // event the slack is of; racing on/off likewise) steps
            // the median by ms in one second - no crystal does that.
            // Clear the fit window so the step cannot read as a
            // ~1000 ppm slope; base_ itself is kept.
            // Run 92 in-link jump detector (crash/rearm is NOT
            // link loss: encoder IDR/scene/bitrate/RF resends
            // step ready times while link stays up). Median
            // slack innovation vs expected drift movement:
            // a step is offset, never slope (Alex). Segment
            // fit history, freeze base/slope, seed prior from
            // kept base, and actuate offset correction as a
            // bounded trim pulse in TRACK (below). No
            // ACQUIRE entry solely on disturbance.
            if (relink_check_ && relink_far_streak_ > 0) {
                if (std::fabs(wrap_phase_us(target_us() - slack_us, refresh_us)) > 2000) {
                    relink_check_ = false; relink_far_streak_ = 0;
                    enter_acquire(AcqReason::GapResumeTrack);
                } else { relink_check_ = false; relink_far_streak_ = 0; }
            }
            const double applied_dev_avg = 0.5 * ((prev_trim_ppm_ - base_) + (trim_ - base_));
            const double innov = wrap_phase_us(d - applied_dev_avg * dt, refresh_us);  // applied trim, not asked drift
            // Run95 tail evidence: p05 slack innovation beside
            // median. Partial-late distribution shift masks in
            // median (f<0.5 tight) but moves tail; tail alone
            // segments/freezes, pulse only confirmed median or
            // cumulative level offset (one offset owner).
            double tail_innov = 0; bool have_tail_innov = false;
            double tail_level = 0; bool have_tail_level = false;
            if (std::isfinite(tail_slack_us)) {
                tail_level = target_us() +
                    wrap_phase_us(tail_slack_us - target_us(), refresh_us);
                have_tail_level = true;
            }
            if (std::isfinite(tail_slack_us) && have_tail_) {
                const double tail_pinned = target_us() +
                    wrap_phase_us(tail_slack_us - target_us(), refresh_us);
                tail_innov = wrap_phase_us(
                    wrap_phase_us(tail_pinned - last_tail_us_, refresh_us) -
                    applied_dev_avg * dt, refresh_us);
                have_tail_innov = true;
                last_tail_innov_us_ = tail_innov;
            }
            const bool event_switch = event_racing >= 0 && event_ >= 0 &&
                                      event_racing != event_;
            const bool track = sched() && settle_state_ == AcqState::Track;  // pulse owner SCHED TRACK only
            auto segment_freeze = [&]() {
                history_.clear();
                slope_freeze_s_ = kSlopeFreezeS;
                if (track && estimated_) seed_prior(base_, 40);
                err_ema_valid_ = false;
                innov_hist_n_ = 0;
            };
            auto fire_jump = [&](double offset_us, double evidence_us) {
                ++jump_count_;
                last_jump_innov_us_ = evidence_us;
                // Correction wrapped +-refresh/2 (+-8.333ms):
                // big jump full offset, next frame, no long way.
                jump_correction_us_ = std::clamp(
                    wrap_phase_us(jump_correction_us_ - offset_us, refresh_us),
                    -refresh_us / 2, refresh_us / 2);
                pending_jump_us_ = 0;
                segment_freeze();
                far_streak_ = 0;
            };
            // Persistent-step latch (run96): gating second
            // segments and latches; level persists -> pulse,
            // returned -> cancel. Age is wall time (link-down
            // seconds count), settled requires a VALID err EMA
            // (invalid-after-segment is not settled), a second
            // same-sign step ACCUMULATES into the latch instead
            // of replacing it (double-step under-correction).
            bool latched_fired = false;
            if (pending_jump_us_ != 0) {
                pending_age_s_ = unsigned(std::max(0.0, t - pending_since_t_));
                if (t - pending_since_t_ > 10) pending_jump_us_ = 0;
            }
            if (pending_jump_us_ != 0 && qualified && !event_switch && track && estimated_ &&
                wrap_phase_us(target_us() - slack_us, refresh_us) * pending_jump_us_ < 0 &&
                std::fabs(wrap_phase_us(target_us() - slack_us, refresh_us)) >=
                    std::min(500.0, std::fabs(pending_jump_us_) / 4) &&
                pending_settled_) {
                if (innov * pending_jump_us_ < 0 && std::fabs(innov) > 600) {
                    pending_jump_us_ = 0;  // returned before pulse
                } else if (std::fabs(innov) <= kJumpInnovUs) {
                    fire_jump(pending_jump_us_, pending_jump_us_);
                    latched_fired = true;
                }
            }
            // Tail-only evidence (run96): one p05 flip is a
            // distribution wobble, not a segment. Confirm on a
            // second same-sign tail innovation within 2.5 s,
            // rate-limit tail segments to one per 30 s, and do
            // NOT count it as a jump (caller must not wipe the
            // Late window for a tail-only segment).
            auto tail_only = [&]() {
                // First shifted second only arms; confirmation is
                // LEVEL persistence next second (innov returns to
                // ~0 once the level has shifted).
                tail_pending_innov_us_ = tail_innov;
                tail_pending_t_ = t;
                tail_pending_level_us_ = tail_level;
            };
            if (tail_pending_innov_us_ != 0 && have_tail_level &&
                t > tail_pending_t_ && t - tail_pending_t_ <= 2.5 &&
                std::fabs(wrap_phase_us(tail_level - tail_pending_level_us_,
                                        refresh_us)) < 600 &&
                t - last_tail_segment_t_ >= 30.0) {
                ++tail_segment_count_;
                last_tail_segment_t_ = t;
                last_jump_innov_us_ = tail_pending_innov_us_;
                tail_pending_innov_us_ = 0;
                segment_freeze();
            } else if (tail_pending_innov_us_ != 0 &&
                       t - tail_pending_t_ > 2.5) {
                tail_pending_innov_us_ = 0;  // flip/flop expired
            }
            if (!latched_fired) {
                // ACQUIRE blind zone closed (run96): 1.2 ms in
                // ACQUIRE segments/freezes like everywhere else;
                // the latch only pulses from settled TRACK.
                const double latch_thresh = kJumpInnovUs;
                if (event_switch) {
                    // Known ready-event step: segment only (the
                    // event block below clears history), never
                    // latch/pulse, no dead history-shift claim.
                    err_ema_valid_ = false;
                    innov_hist_n_ = 0;
                } else if ((!qualified || !track) &&
                    (std::fabs(innov) > latch_thresh ||
                     (have_tail_innov && std::fabs(tail_innov) > latch_thresh))) {
                    if (std::fabs(innov) > latch_thresh) {
                        if (pending_jump_us_ * innov > 0)
                            pending_jump_us_ = wrap_phase_us(
                                pending_jump_us_ + innov, refresh_us);
                        else {
                            pending_jump_us_ = innov;
                            pending_since_t_ = t;
                            pending_age_s_ = 0;
                            pending_settled_ = err_ema_valid_ &&
                                std::fabs(err_ema_us_) <= 1500;
                        }
                        ++jump_count_;
                        last_jump_innov_us_ = innov;
                        segment_freeze();
                    } else {
                        tail_only();
                    }
                } else if (estimated_ && track && qualified &&
                           std::fabs(innov) > kJumpInnovUs &&
                           ((have_err_ && std::fabs(last_err_us_) <= 1500 &&
                             err_ema_valid_ && std::fabs(err_ema_us_) <= 1500) ||
                            jump_correction_us_ * innov > 0 ||
                            (have_tail_innov && tail_innov * innov > 0 &&
                             std::fabs(tail_innov) > kJumpInnovUs))) {
                    fire_jump(innov, innov);
                } else if (qualified && track && have_tail_innov &&
                           std::fabs(tail_innov) > kJumpInnovUs) {
                    if (estimated_ && innov * tail_innov > 0 &&
                        std::fabs(innov) > 300) {
                        fire_jump(innov, tail_innov);  // confirmed level
                    } else {
                        tail_only();  // distribution shift only
                    }
                } else if (qualified && !event_switch && track) {
                    // Cumulative 3 s level shift: same-sign, every
                    // sample (oldest included, timestamped) >300,
                    // span <=3.5 s. Stale innovs never sum.
                    const double oldest = innov_hist1_;
                    const double sum3 = innov + innov_hist0_ + oldest;
                    const bool same_sign = innov_hist_n_ >= 2 &&
                        innov * innov_hist0_ > 0 && innov * oldest > 0 &&
                        t - innov_hist_t1_ <= 3.5;
                    const bool fire = estimated_ && same_sign &&
                        std::fabs(sum3) > kJumpInnovUs &&
                        have_err_ && std::fabs(last_err_us_) <= 1500 &&
                        err_ema_valid_ && std::fabs(err_ema_us_) <= 1500 &&
                        std::fabs(innov) > 300 &&
                        std::fabs(innov_hist0_) > 300 &&
                        std::fabs(oldest) > 300;
                    innov_hist1_ = innov_hist0_; innov_hist_t1_ = innov_hist_t0_;
                    innov_hist0_ = innov; innov_hist_t0_ = t;
                    if (innov_hist_n_ < 2) ++innov_hist_n_;
                    if (fire) fire_jump(sum3, sum3);
                }
            }
        } else {
            if (relink_check_) {
                // Run96: one far sample is not ACQUIRE; require
                // a second consecutive far judged sample.
                if (std::fabs(wrap_phase_us(target_us() - slack_us, refresh_us)) > 2000) {
                    if (++relink_far_streak_ >= 2) {
                        relink_check_ = false; relink_far_streak_ = 0;
                        enter_acquire(AcqReason::GapResumeTrack);
                    } else slope_freeze_s_ = kSlopeFreezeS;
                } else { relink_check_ = false; relink_far_streak_ = 0; }
            }
            phase_ = slack_us;
            integral_ = 0;
            have_ = true;
        }
        last_t_ = t;
        last_slack_ = slack_us;
        if (std::isfinite(tail_slack_us)) {
            last_tail_us_ = target_us() +
                wrap_phase_us(tail_slack_us - target_us(), refresh_us);
            have_tail_ = true;
        }
        ++updates_;
        if (event_racing >= 0 && event_ != event_racing) {
            if (event_ >= 0) {
                history_.clear();
                // Event reset: prior = current base (the crystal
                // is event-independent). No ACQUIRE entry by
                // itself - the sustained-err rule decides.
                if (sched() && estimated_) seed_prior(base_, 40);
            }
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
        const double wd_err = wrap_phase_us(target_us() - slack_us, refresh_us);
        if (qualified && estimated_ && std::fabs(base_) >= 299) ++clamp_s_; else if (qualified) clamp_s_ = 0;
        // Run 79 reliability: suppression (Phase != 0 / camlock
        // acquiring) is bounded. Indefinite suppression hid a
        // pinned slack for whole flights; after 60 suppressed
        // far-off seconds the watchdog judges again. A sane
        // second or lifting suppression re-arms the budget.
        if (qualified && estimated_ && suppress_off_target && std::fabs(wd_err) > 3000)
            ++suppress_s_; else suppress_s_ = 0;
        const bool suppress_eff = suppress_off_target && suppress_s_ <= 60;
        if (qualified && estimated_ && !suppress_eff && std::fabs(wd_err) > 3000)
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
            // Run 87: no shadow reseed (deleted). Base reseeds
            // from clamp(trim) with a wide prior; ACQUIRE
            // re-earns it from qualified medians.
            base_ = std::clamp(trim_, -300.0, 300.0);
            if (sched()) { seed_prior(base_, 150); enter_acquire(AcqReason::Watchdog); }
            clamp_s_ = off_target_s_ = suppress_s_ = 0;
            ++diverged_;
        }
        if (!qualified) { prev_trim_ppm_ = trim_; prev_drift_ppm_ = drift_ppm_; return trim_; }
        base_move_ppm_ = 0;
        // SCHED entry decisions land here, on the screen
        // thread: the menu thread only stores the mode / step
        // in atomics. Flipping to SCHED mid-lock enters
        // ACQUIRE only when phase is actually far (>2.5 ms)
        // or unknown; a known target step >1 ms re-enters at
        // once. Flipping away needs nothing - the preset
        // atomics already carry Standard/Fast.
        {
            const SettleMode mode = settle_mode_.load();
            if (mode != last_mode_seen_) {
                last_mode_seen_ = mode;
                if (mode == SettleMode::Sched) {
                    if (!prior_valid_)
                        seed_prior(estimated_ ? base_ : trim_,
                                   estimated_ ? 40 : 150);
                    if (!have_err_ || std::fabs(last_err_us_) > 2500)
                        enter_acquire(AcqReason::OperatorMode);
                    else settle_state_ = AcqState::Track; ever_track_ = true;
                }
            }
            const double step = pending_target_step_us_.exchange(0);
            if (step != 0) {
                // Known target delta fed into model (Alex):
                // err shifts by delta, fit history q is phase
                // only so slope uncontaminated, no reacquire/
                // trap. Manual/Late/slack deltas all accounted.
                if (err_ema_valid_) err_ema_us_ = wrap_phase_us(err_ema_us_ + step, refresh_us);
                if (have_err_) last_err_us_ = wrap_phase_us(last_err_us_ + step, refresh_us);
                acq_err_sign_ = 0; overshoot_us_ = 0;
                settle_streak_ = 0;
                last_target_delta_us_ = wrap_phase_us(step, refresh_us);
                ++target_delta_count_;
            }
        }
        history_.push_back({t, phase_ - integral_});
        // SCHED keeps 30 s of medians for the acquisition fit;
        // every other cell pops at today's 5 s exactly.
        const double keep_s = sched() ? 60.0 : c_.window_s;  // TRACK long fit SCHED; STANDARD pinned out run93
        while (!history_.empty() && t - history_.front().t > keep_s) history_.pop_front();
        base_move_ppm_ = 0;
        if (slope_freeze_s_ > 0) --slope_freeze_s_;  // jump: slope frozen, offset only
        else if (sched() && settle_state_ == AcqState::Acquire) {
            // Precision-weighted base (run 74): prior and fit
            // combined by 1/sigma^2, recomputed from the prior
            // each second (sliding windows are correlated;
            // incremental blending double-counts). sigma_slope
            // = residual rms / sqrt(Sxx): as the window grows
            // 5->30 s it falls ~15x, so the fit takes over from
            // the prior exactly as it earns it. Movement capped
            // 25 ppm/s in ACQUIRE. A prior the tight fit
            // disagrees with by >80 ppm for 5 s is stale
            // (different unit, stale save): sigma0 releases to
            // 150 and the log says so.
            double rms = 0, sxx = 0; unsigned n = 0;
            const double slope = fit_slope_window(t, 30.0, &rms, &sxx, &n);
            if (n >= c_.min_samples && sxx > 0) {
                const double raw_fit = -slope;
                if (raw_fit > 300.0 || raw_fit < -300.0) ++fit_clamp_hits_;
                const double fit = std::clamp(raw_fit, -300.0, 300.0);
                // Run 78: a fit beyond the clamp is censored,
                // not a point estimate at +-300. When the
                // slack distribution is near-uniform (median
                // pinned near refresh/2, insensitive to
                // phase), phase_ stays bounded while
                // integral(trim) grows, so the raw fit reads
                // phantom base ~= trim (-600 flown) and the
                // clamped -300 "confirmed" a prior seeded at
                // -298/40 forever. Inflate sigma by the
                // censored excess so such a fit earns ~no
                // precision weight.
                const double excess =
                    std::max(std::fabs(raw_fit) - 300.0, 0.0);
                const double sigma =
                    std::max(rms / std::sqrt(sxx), 2.0) + excess;
                // Run92 Late1% log: prior -184/40 released to
                // base -37 during ACQUIRE phase slew (slack
                // 3->13ms, ready distribution shifting) - fit
                // contaminated, not stale crystal. Release
                // only settled-ish err, 15 s streak.
                if (prior_valid_ && !prior_released_ && sigma < 25 &&
                    std::fabs(fit - prior_ppm_) > 80 &&
                    std::fabs(err_ema_us_) < 2500) {
                    if (++stale_prior_streak_ >= 10) {
                        prior_sigma_ppm_ = 150;
                        prior_released_ = true;
                        ++prior_released_count_;
                        stale_prior_streak_ = 0;
                    }
                } else stale_prior_streak_ = 0;
                double combined = fit;
                if (prior_valid_) {
                    const double wp = 1.0 / (prior_sigma_ppm_ * prior_sigma_ppm_);
                    const double wf = 1.0 / (sigma * sigma);
                    combined = (prior_ppm_ * wp + fit * wf) / (wp + wf);
                }
                const double before = base_;
                const double base_cap =
                    (prior_valid_ && !prior_released_) ? 10.0 : 25.0;
                base_ += std::clamp(combined - base_, -base_cap, base_cap);
                if (base_ > 300.0 || base_ < -300.0) ++base_clamp_hits_;
                base_ = std::clamp(base_, -300.0, 300.0);
                base_move_ppm_ = std::fabs(base_ - before);
                estimated_ = true;
            }
        } else if (history_.size() >= c_.min_samples &&
                   (!sched() || window_count(t, c_.window_s) >= c_.min_samples)) {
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
            // SCHED TRACK lands here too, fitting the same last
            // 5 s subset Standard would hold: locked tracking is
            // Standard bit-for-bit (golden-trace test).
            // Run92 SCHED TRACK long fit: 45 s jump-segmented
            // window (history cleared on jump), dispersion
            // gate, base cap 2 ppm/s. Was 5 s Standard
            // bit-for-bit - phase drifted through good zone.
            double track_rms = 0, track_sxx = 0; unsigned track_n = 0;
            const double raw_fit = sched()
                ? -fit_slope_window(t, kTrackFitWindowS, &track_rms, &track_sxx, &track_n)
                : -fit_slope();
            const double track_sigma = (sched() && track_sxx > 0)
                ? track_rms / std::sqrt(track_sxx) : 0;
            const double before = base_;
            // Run96: elapsed-time update gate (caller t is
            // fractional monotonic; fmod(t,5)==0 never fired on
            // device, base frozen). Long 45 s fit, dispersion
            // gate rescaled for it (Sxx~7600, sigma=rms/87:
            // sigma>20 or rms>2500 holds), blend 0.08/5 s
            // (tau ~60 s, was 0.02 tau ~250 s) cap 3 ppm.
            if (sched() && estimated_ &&
                (track_n < 20 || track_sigma > 20.0 || track_rms > 2500.0 ||
                 t - last_track_update_t_ < kTrackUpdateS)) {
                base_move_ppm_ = 0;  // dispersion/cadence gate: hold base
            } else {
            if (raw_fit > 300.0 || raw_fit < -300.0) ++fit_clamp_hits_;
            const double fit = std::clamp(raw_fit, -300.0, 300.0);
            if (!estimated_) {
                base_ = trim_ + std::clamp(0.25 * (fit - trim_), -100.0, 100.0);
            } else if (sched()) {
                base_ += std::clamp(0.08 * (fit - base_), -3.0, 3.0);
                last_track_update_t_ = t;
                ++base_updates_;
            } else {
                base_ += std::clamp(0.05 * (fit - base_), -10.0, 10.0);
            }
            }  // dispersion gate else
            if (base_ > 300.0 || base_ < -300.0) ++base_clamp_hits_;
            base_ = std::clamp(base_, -300.0, 300.0);
            base_move_ppm_ = std::fabs(base_ - before);
            estimated_ = true;
        }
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
        // Run92 circular slack error (Alex): shortest wrap
        // [-refresh/2, refresh/2), target equivalence frame
        // shift - big jump pushes next frame, never long way.
        // Escape latch deleted.
        double err = wrap_phase_us(target_us() - slack_us, refresh_us);
        escape_dir_ = 0;
        // SCHED state machine (run 74): judged
        // on the raw err, not the escape-forced one. Exit to
        // TRACK needs 5 consecutive qualified seconds with
        // |err| <= 500 us AND |drift| <= 25 ppm AND base
        // movement <= 2 ppm/s - err small with drift large
        // means base is still wrong and tracking gain would
        // let err walk back out. Re-enter only on |err| >
        // 2.5 ms for 3 consecutive qualified seconds, so one
        // jitter second or a degrade flap never re-enters.
        // Escape seconds never count toward settle.
        const double raw_err = err;  // circular, settle/watchdog/ema
        const bool sched_acquire = sched();
        if (sched_acquire) {
            err_ema_us_ = err_ema_valid_
                ? wrap_phase_us(err_ema_us_ + 0.3 * wrap_phase_us(raw_err - err_ema_us_, refresh_us), refresh_us) : raw_err;
            err_ema_valid_ = true;
            drift_ema_ppm_ += 0.2 * (drift_ppm_ - drift_ema_ppm_);
            if (settle_state_ == AcqState::Acquire) {
                ++acq_qualified_s_;
                // Run 78 anti-trap: ACQUIRE >60 qualified s,
                // err still >1.5 ms is the
                // median-insensitivity trap (base pinned at
                // the clamp flown; sim shows base can stay
                // correct while drift alone holds trim -500) (slack
                // ~8.5 ms vs 6 target, base -300, drift -300,
                // trim -600, severe 25-40, diverged on the
                // clamp watchdog, repeat). First trap:
                // release the prior, clear the median history,
                // restart ACQUIRE. Second trap: give up
                // acquisition to Standard tracking - drift
                // falls to gain*err (~50 ppm) and trim calms
                // instead of holding -600 against a median
                // that cannot see phase. A later far-err
                // re-acquire starts the count over only via
                // reset/seed; settle to TRACK clears it.
                if (trap_grace_s_ > 0) --trap_grace_s_;
                // Run 90 bound: ACQUIRE never exceeds 35
                // qualified s (run89: 160 s, tearing start).
                // Exit criteria jointly unmet by then = give
                // up to Standard tracking, loud via trap log.
                if (acq_qualified_s_ > 35 && trap_grace_s_ == 0 &&
                    true) {  // any err: bound, no restart
                    ++acq_trap_count_;
                    last_acq_s_ = int(acq_qualified_s_);
                    settle_state_ = AcqState::Track; ever_track_ = true;
                    acq_giveup_ = true;
                    settle_streak_ = far_streak_ = 0;
                }
                {
                    if (acq_err_sign_ == 0 && std::fabs(raw_err) > 500)
                        acq_err_sign_ = raw_err > 0 ? 1 : -1;
                    if (acq_err_sign_ != 0)
                        overshoot_us_ = std::max(
                            overshoot_us_, -acq_err_sign_ * raw_err);
                }
                if (std::fabs(err_ema_us_) <= 500 &&
                    std::fabs(drift_ema_ppm_) <= 40 && base_move_ppm_ <= 2) {
                    if (++settle_streak_ >= 5) {
                        settle_state_ = AcqState::Track; ever_track_ = true;
                        acq_trap_count_ = 0;
                        last_acq_s_ = int(acq_qualified_s_);
                        ++settle_events_;
                        settle_streak_ = far_streak_ = 0;
                    }
                } else settle_streak_ = 0;
            } else {
                // Give-up latch: clear only after 10
                // consecutive in-band seconds, else noisy
                // median re-acquires in cycles (run89 replay).
                if (std::fabs(raw_err) <= 1500) {
                    if (++giveup_clear_streak_ >= 10)
                        acq_giveup_ = false;
                } else giveup_clear_streak_ = 0;
                // Run 92: sustained far err in TRACK never
                // re-enters ACQUIRE automatically. Jump offset
                // pulse + Standard drift correct it; watchdog
                // divergence is the only automatic recovery.
                far_streak_ = 0;
            }
        }
        last_err_us_ = raw_err;
        have_err_ = true;
        double drift;
        double step;
        if (sched_acquire && settle_state_ == AcqState::Acquire) {
            // Scheduled acquisition: gain smoothsteps 0.08
            // in-band to 0.22 far (one sample of delay is
            // critically damped at 0.25, so 0.22 does not ring
            // by construction); drift judges the predicted err
            // (own previous drift, noiseless - the velocity
            // braking term: drift reverses before the crossing
            // instead of after it); the room term at the
            // acquisition slew is the stopping-distance cap, so
            // drift can always be slewed back to zero before
            // the target. Slew approaches want exponentially
            // (clamp(0.5*|want-trim|, 2, 40) ppm/s): full
            // 40 only when far, never overshoots want.
            const double x = std::clamp(
                (std::fabs(err_ema_us_) - 750) / 1750, 0.0, 1.0);
            const double acq_gain = 0.08 + 0.14 * x * x * (3 - 2 * x);
            // Escape latch: sign latched as today, magnitude
            // from the raw err - the flat +-refresh/2 command
            // is bang-bang excitation that defeats the braking
            // term exactly on the deadline side (audit 6.4,
            // scoped to SCHED acquisition; other cells and
            // TRACK keep today's forced err bit-for-bit).
            const double err_use = raw_err;  // circular shortest
            const double err_pred = err_use - 0.7 * drift_ppm_;
            const double room =
                std::sqrt(2 * 40.0 * std::fabs(err_pred)) * 0.7;
            const double drift_cap = acq_trap_count_ >= 1 ? 200.0 : 400.0;
            drift = std::copysign(
                std::min({drift_cap, room, acq_gain * std::fabs(err_pred)}),
                err_pred);
            if (std::fabs(drift) >= drift_cap) ++drift_cap_hits_;
            drift_ppm_ = drift;
            double want =
                clamp_trim((estimated_ ? base_ : trim_) + drift);
            // Run 78: with base censored at the +-300 clamp,
            // drift compounding past +-450 total trim is
            // untrusted (phantom-fit trap held trim -600).
            // Bound want; a genuine crystal that far out
            // still gets 450 of correction and the anti-trap
            // timeout above decides from evidence.
            if (std::fabs(base_) >= 290)
                want = std::clamp(want, -450.0, 450.0);
            step = std::clamp(0.5 * std::fabs(want - trim_), 2.0, 40.0) * dt;
            prev_trim_ppm_ = trim_;
            prev_drift_ppm_ = drift_ppm_;
            trim_ += std::clamp(want - trim_, -step, step);
            return trim_;
        }
        const double room = std::sqrt(2 * slew * std::fabs(err)) * 0.7;
        drift = std::copysign(std::min({max_drift, room, gain * std::fabs(err)}), err);
        // Jump pulse sole offset owner (run97): deviation cap
        // 500 ppm, slew 250 ppm/s (native panel, no PCR;
        // rate; 500/250 was a black-screen bet), braking
        // dev <= sqrt(2*slew*|corr|) so ramp-down integral
        // exactly spends the correction, no overshoot.
        // Accounting is ramp-integral at next update start.
        double jump_drift = 0;
        if (jump_correction_us_ != 0) {
            drift = 0;
            const double brake = std::sqrt(
                2.0 * kJumpSlewPpmPerS * std::fabs(jump_correction_us_));
            jump_drift = std::copysign(
                std::min({kJumpDriftCapPpm, brake,
                          std::fabs(jump_correction_us_) * 0.5}),
                jump_correction_us_);
        }
        drift_ppm_ = drift + jump_drift;
        if (std::fabs(drift) >= max_drift) ++drift_cap_hits_;
        const double want = clamp_trim((estimated_ ? base_ : trim_) + drift + jump_drift);
        const bool far = std::fabs(want - trim_) > c_.fine_band_ppm;
        step = (far ? slew : fine_slew) * dt;
        if (jump_correction_us_ != 0) pulse_active_ = true;
        // Run97 stuck-trim repro: correction cancelling while
        // deviation ~500 left step at 4 ppm/s, slack ran past
        // target and triggered another jump. Keep fast slew
        // until deviation near target.
        if (pulse_active_ && jump_correction_us_ == 0 &&
            std::fabs(trim_ - base_) <= c_.fine_band_ppm)
            pulse_active_ = false;
        if (pulse_active_)
            step = kJumpSlewPpmPerS * dt;
        prev_trim_ppm_ = trim_;
        prev_drift_ppm_ = drift_ppm_;
        trim_ += std::clamp(want - trim_, -step, step);
        return trim_;
    }

    double trim_ppm() const { return trim_; }
    double target_us() const { return beam_race_.load() ? c_.beam_slack_us.load() : c_.target_slack_us.load(); }
    double beam_target_us() const { return c_.beam_slack_us.load(); }
    // Fast Settle (HUD: DISPLAY > ADVANCED > Fast Settle):
    // Standard / Fast / SCHED, applied LIVE. Standard is
    // today's values (gain 0.02/s, slew 4/1 ppm/s, drift cap
    // 200 ppm); Fast is the test branch's (gain 0.06/s, slew
    // 40/2 ppm/s, drift cap 500 ppm). SCHED writes the
    // Standard values into the preset atomics - tracking,
    // the watchdog deadline and every other reader see
    // Standard - and overrides gain/slew/cap locally in
    // update() while ACQUIRE lasts. Stored values outside
    // 0..2 clamp to Standard, never Fast-by-!=0. The state
    // machine entry decision lands on the screen thread at
    // the next qualified second (see update()).
    void set_settle_mode(int mode) {
        const SettleMode m = mode == 1 ? SettleMode::Fast
                             : mode == 2 ? SettleMode::Sched
                                         : SettleMode::Standard;
        settle_mode_.store(m);
        if (m == SettleMode::Fast) {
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
    SettleMode settle_mode() const { return settle_mode_.load(); }
    AcqState settle_state() const { return settle_state_; }
    bool settle_track() const { return settle_state_ == AcqState::Track; }
    unsigned acq_qualified_s() const { return acq_qualified_s_; }
    int last_acq_s() const { return last_acq_s_; }
    double overshoot_us() const { return overshoot_us_; }
    unsigned acquire_entries() const { return acquire_entries_; }
    unsigned reacquire_count() const { return reacquire_count_; }
    unsigned jump_count() const { return jump_count_; }
    double last_target_delta_us() const { return last_target_delta_us_; }
    unsigned target_delta_count() const { return target_delta_count_; }
    double last_jump_innov_us() const { return last_jump_innov_us_; }
    double jump_correction_us() const { return jump_correction_us_; }
    unsigned slope_freeze_s() const { return slope_freeze_s_; }
    unsigned base_updates() const { return base_updates_; }
    unsigned tail_segment_count() const { return tail_segment_count_; }
    unsigned pulse_cleared_count() const { return pulse_cleared_count_; }
    bool acq_giveup() const { return acq_giveup_; }
    double last_tail_innov_us() const { return last_tail_innov_us_; }
    double pending_jump_us() const { return pending_jump_us_; }
    AcqReason acq_reason() const { return acq_reason_; }
    unsigned settle_events() const { return settle_events_; }
    bool prior_valid() const { return prior_valid_; }
    double prior_ppm() const { return prior_ppm_; }
    double prior_sigma_ppm() const { return prior_sigma_ppm_; }
    bool prior_released() const { return prior_released_; }
    unsigned prior_released_count() const { return prior_released_count_; }
    unsigned acq_trap_count() const { return acq_trap_count_; }
    // A known target step (Phase Target dial, slack-target
    // flip), from the menu thread: >1 ms re-enters ACQUIRE
    // at the next qualified second under SCHED.
    void note_target_step(double step_us) {
        // Run93: sum deltas, never max-abs (Phase+Late disarm).
        double cur = pending_target_step_us_.load();
        while (!pending_target_step_us_.compare_exchange_weak(cur, cur + step_us)) {
        }
    }
    bool inner_settled() const {
        return estimated_ && slope_freeze_s_ == 0 &&
               jump_correction_us_ == 0 && have_err_ &&
               std::fabs(last_err_us_) <= 1500 &&
               sched() && settle_state_ == AcqState::Track &&
               !acq_giveup_;
    }
    double last_err_us() const { return last_err_us_; }
    double err_ema_us() const { return err_ema_us_; }
    double phase_us() const { return phase_; }
    // request_reacquire deleted run 92: no caller, automatic
    // ACQUIRE from TRACK is banned (operator/watchdog/cold only).
    // Pipeline config change (run 82): geometry/span stepped.
    // Median history straddles two populations - clear it; SCHED
    // re-acquires from the kept base/prior (crystal unchanged).
    // Called on the screen thread from the tick.
    void note_config_change() {
        history_.clear();
        if (jump_correction_us_ != 0 || pending_jump_us_ != 0)
            ++pulse_cleared_count_;
        jump_correction_us_ = 0; pending_jump_us_ = 0;
        err_ema_valid_ = false;
        if (sched()) enter_acquire(AcqReason::OperatorConfig);
    }
    // Saved default rate at screen start (SCHED): base and
    // trim seed from it estimated, prior sigma 30 - the
    // first noisy fit no longer blends a good prior away.
    // Screen thread (clock_lock_start).
    // Run 80 sane baseline from 2026-12-12 logged flights:
    // this air unit's camera rate measured -160..-260 ppm
    // (good SCHED flight ~-190, frozen-base log prior -211).
    // Centre -210, sigma 60 covers the logged range. Used
    // only when no validated saved rate exists; it is a
    // prior, never marked estimated, and a tight fit releases it like any prior.
    static constexpr double kBaselineRatePpm = -210;
    static constexpr double kBaselineSigmaPpm = 60;
    void seed_baseline_rate() {
        base_ = trim_ = kBaselineRatePpm;
        estimated_ = false;
        seed_prior(base_, kBaselineSigmaPpm);
        enter_acquire(AcqReason::ColdStart);
    }
    void seed_saved_rate(double ppm) {
        base_ = trim_ = clamp_trim(ppm);
        // Run 79: a saved rate at the clamp is censored/poisoned
        // evidence, not a known crystal. Keep it only as a weak
        // prior; do not mark estimated.
        const bool trusted = std::fabs(ppm) < 290;
        estimated_ = true;  // caller vetted; prior distrusts clamp
        seed_prior(base_, trusted ? 30 : 150);
        enter_acquire(AcqReason::ColdStart);
    }
    bool rate_trusted_for_save() const {
        return estimated_ && std::fabs(base_) < 290;
    }
    // Camera-Lock resume / rearm under SCHED: keep the
    // estimated base as the prior (sigma 40) instead of
    // reset() throwing it away exactly when phase is
    // disturbed. History/escape/watchdog clear as reset;
    // trim and base survive.
    void resume_preserve_base() {
        have_ = false;
        escape_dir_ = 0;
        clamp_s_ = off_target_s_ = suppress_s_ = 0;
        history_.clear();
        updates_ = 0;
        have_err_ = false;
        if (std::fabs(base_) >= 290) {
            // Censored base is not a crystal to preserve across
            // rearm/camlock resume (run 79 state-poisoning guard).
            estimated_ = false;
            seed_prior(base_, 150);
        } else seed_prior(base_, 40);
        // Run 92: gap/camlock resume holds trim/base in TRACK,
        // slope frozen briefly, never ACQUIRE hunting.
        settle_state_ = ever_track_ ? AcqState::Track : AcqState::Acquire;
        relink_check_ = true;
        acq_reason_ = AcqReason::GapResumeTrack;
        slope_freeze_s_ = kSlopeFreezeS;
        jump_correction_us_ = 0; pending_jump_us_ = 0; innov_hist_n_ = 0; have_tail_ = false;
    }
    // The /tmp/kestrel-screenlock-target-us hook sets whichever target is
    // live: the beam one while racing, the whole-picture one otherwise.
    void set_target_us(double us) {
        if (beam_race_.load()) c_.beam_slack_us.store(us);
        else c_.target_slack_us.store(us);
    }
    // The beam target itself, whichever target is live: Slack Floor
    // raises it from the menu thread (display/slack_level.hpp),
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
    // Run97 capture-residual base candidate (fit10s, caller
    // update5s): TRACK only, plausibility vs current base,
    // blend 0.08 cap 3 ppm like median TRACK update. Returns
    // applied move ppm (0 = held, loud via caller log).
    double apply_capture_base(double candidate_ppm) {
        if (!sched() || settle_state_ != AcqState::Track || !estimated_ ||
            slope_freeze_s_ > 0 || jump_correction_us_ != 0 ||
            std::fabs(candidate_ppm) > 300.0 ||
            std::fabs(candidate_ppm - base_) > 80.0)
            return 0;
        const double move = std::clamp(0.08 * (candidate_ppm - base_), -3.0, 3.0);
        base_ = std::clamp(base_ + move, -300.0, 300.0);
        ++capture_base_updates_;
        ++base_updates_;
        return move;
    }
    unsigned capture_base_updates() const { return capture_base_updates_; }
    void reset() {
        acq_trap_count_ = 0; acq_giveup_ = false;
        // SCHED: cold prior = trim (sigma 150), enter ACQUIRE.
        // Inert in other cells.
        seed_prior(std::clamp(trim_, -300.0, 300.0), 150);
        enter_acquire(AcqReason::Reset);
        have_err_ = false;
        err_ema_valid_ = false;
        have_ = false;
        estimated_ = false;
        escape_dir_ = 0;
        clamp_s_ = off_target_s_ = suppress_s_ = 0;
        history_.clear();
        updates_ = 0;
        jump_correction_us_ = 0; slope_freeze_s_ = 0; pulse_active_ = false; pending_jump_us_ = 0; innov_hist_n_ = 0; have_tail_ = false;
    }
    // The camera's rate known already (an air unit seen before): the trim
    // goes there at the slew, not in a step, and the phase with it. Later
    // estimates refine it.
    void expect_rate(double ppm) {
        reset();
        base_ = std::clamp(ppm, -300.0, 300.0);
        const bool trusted = std::fabs(ppm) < 290;
        estimated_ = true;
        seed_prior(base_, trusted ? 30 : 150);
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
    // Trim decomposition for the log (see the fit clamp comment):
    // trim = base (crystal, +-300 clamp) + drift (phase term).
    double drift_ppm() const { return drift_ppm_; }
    unsigned fit_clamp_hits() const { return fit_clamp_hits_; }
    unsigned base_clamp_hits() const { return base_clamp_hits_; }
    unsigned drift_cap_hits() const { return drift_cap_hits_; }

  private:
    bool sched() const { return settle_mode_.load() == SettleMode::Sched; }
    void seed_prior(double ppm, double sigma) {
        prior_ppm_ = std::clamp(ppm, -300.0, 300.0);
        // Run 78: a prior at the clamp boundary is censored
        // evidence, never a tight prior. Seeding -298/40
        // from a clamped base self-confirmed against the
        // clamped fit and the stale-prior release (sigma<25)
        // could never fire at flight rms. Floor sigma.
        prior_sigma_ppm_ =
            std::fabs(prior_ppm_) >= 290 ? std::max(sigma, 150.0) : sigma;
        prior_valid_ = true;
        prior_released_ = false;
        stale_prior_streak_ = 0;
    }
    void enter_acquire(AcqReason reason = AcqReason::Reset) {
        // Run96: stale pulse/pending never survives ACQUIRE or
        // watchdog entry to resume later (host overshoot 8526).
        if (jump_correction_us_ != 0 || pending_jump_us_ != 0)
            ++pulse_cleared_count_;
        jump_correction_us_ = 0; pending_jump_us_ = 0;
        ++acquire_entries_;
        if (ever_track_ && settle_state_ == AcqState::Track) ++reacquire_count_;  // cold entry is not a reacquire
        acq_reason_ = reason;
        settle_state_ = AcqState::Acquire;
        acq_qualified_s_ = 0;
        overshoot_us_ = 0;
        acq_err_sign_ = 0;
        settle_streak_ = far_streak_ = 0;
    }
    struct Sample { double t, q; };
    unsigned window_count(double now, double window_s) const {
        unsigned n = 0;
        for (auto &sm : history_) if (sm.t >= now - window_s) ++n;
        return n;
    }
    // Slope over the samples inside [now-window_s, now], with
    // residual rms and Sxx for the SCHED precision weight.
    // Same summation order as fit_slope() over the same set,
    // so SCHED TRACK's 5 s subset is bit-identical to the
    // Standard fit over its popped 5 s history.
    double fit_slope_window(double now, double window_s,
                            double* rms_out, double* sxx_out,
                            unsigned* n_out) const {
        double st = 0, sq = 0; unsigned n = 0;
        for (auto &sm : history_)
            if (sm.t >= now - window_s) { st += sm.t; sq += sm.q; ++n; }
        if (n_out) *n_out = n;
        if (!n) { if (rms_out) *rms_out = 0; if (sxx_out) *sxx_out = 0; return 0; }
        const double mt = st / n, mq = sq / n;
        double num = 0, den = 0;
        for (auto &sm : history_) if (sm.t >= now - window_s) {
            num += (sm.t - mt) * (sm.q - mq);
            den += (sm.t - mt) * (sm.t - mt);
        }
        const double slope = den > 0 ? num / den : 0;
        if (sxx_out) *sxx_out = den;
        if (rms_out) {
            double ss = 0;
            for (auto &sm : history_) if (sm.t >= now - window_s) {
                const double r = sm.q - (mq + slope * (sm.t - mt));
                ss += r * r;
            }
            *rms_out = std::sqrt(ss / n);
        }
        return slope;
    }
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
    int event_ = -1; unsigned clamp_s_ = 0, off_target_s_ = 0, suppress_s_ = 0, diverged_ = 0;
    double drift_ppm_ = 0;
    unsigned fit_clamp_hits_ = 0, base_clamp_hits_ = 0, drift_cap_hits_ = 0;
    unsigned updates_ = 0;
    std::deque<Sample> history_;
    // SCHED acquisition state (run 74). settle_mode_ and
    // pending_target_step_us_ are written from the menu
    // thread; everything else is screen-thread only.
    std::atomic<SettleMode> settle_mode_{SettleMode::Standard};
    std::atomic<double> pending_target_step_us_{0};
    AcqState settle_state_ = AcqState::Track;
    SettleMode last_mode_seen_ = SettleMode::Standard;
    double last_err_us_ = 0; bool have_err_ = false;
    double err_ema_us_ = 0, drift_ema_ppm_ = 0; bool err_ema_valid_ = false;
    unsigned far_streak_ = 0, settle_streak_ = 0;
    unsigned acq_qualified_s_ = 0;
    int last_acq_s_ = -1;
    double overshoot_us_ = 0; int acq_err_sign_ = 0;
    unsigned reacquire_count_ = 0, acquire_entries_ = 0, settle_events_ = 0; bool ever_track_ = false;
    double prior_ppm_ = 0, prior_sigma_ppm_ = 150;
    bool prior_valid_ = false, prior_released_ = false;
    unsigned prior_released_count_ = 0, stale_prior_streak_ = 0;
    unsigned acq_trap_count_ = 0; bool acq_giveup_ = false;
    unsigned trap_grace_s_ = 0;  // target-step trap exemption
    unsigned jump_count_ = 0, target_delta_count_ = 0;
    double last_target_delta_us_ = 0;
    double last_jump_innov_us_ = 0, jump_correction_us_ = 0;
    double last_tail_us_ = 0, last_tail_innov_us_ = 0;
    bool have_tail_ = false;
    double pending_jump_us_ = 0; unsigned pending_age_s_ = 0;
    double pending_since_t_ = 0; bool pending_settled_ = false;
    bool relink_check_ = false; unsigned relink_far_streak_ = 0;
    double last_track_update_t_ = -1e18; unsigned base_updates_ = 0;
    unsigned capture_base_updates_ = 0;
    bool pulse_active_ = false;  // fast slew until deviation near target
    double prev_trim_ppm_ = 0, prev_drift_ppm_ = 0;
    double innov_hist_t0_ = -1e18, innov_hist_t1_ = -1e18;
    double tail_pending_innov_us_ = 0, tail_pending_t_ = -1e18;
    double tail_pending_level_us_ = 0;
    double last_tail_segment_t_ = -1e18; unsigned tail_segment_count_ = 0;
    unsigned pulse_cleared_count_ = 0;
    double innov_hist0_ = 0, innov_hist1_ = 0;
    unsigned innov_hist_n_ = 0;
    unsigned slope_freeze_s_ = 0;
    AcqReason acq_reason_ = AcqReason::None;
    unsigned giveup_clear_streak_ = 0;
    double base_move_ppm_ = 0;
    Watchdog last_watchdog_ = Watchdog::None;
    double last_watchdog_err_us_ = 0, last_watchdog_drift_ppm_ = 0;
    double last_watchdog_deadline_s_ = 0;
    unsigned last_watchdog_count_s_ = 0;
};

}  // namespace display
