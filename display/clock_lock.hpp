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
    // Run98 level-triggered excess-slack recovery. PROVISIONAL
    // bench constants, not measured thresholds: median excess
    // 700 sits between the 500 settle/rearm band and the 1500 inner
    // band, EMA excess 600 is just outside settle, residual
    // 300 stops inside settle so the fast path cannot overshoot
    // into tearing, 3 qualified seconds rejects one noisy median.
    static constexpr double kLevelMagMedianUs = 700.0;
    static constexpr double kLevelMagEmaUs = 600.0;
    static constexpr double kLevelResidualUs = 300.0;
    static constexpr double kLevelMaxMagUs = 4000.0;
    static constexpr double kLevelRearmMagUs = 500.0;
    static constexpr unsigned kLevelStreakS = 3;
    static constexpr unsigned kLevelMaxPer60S = 3;
    enum class PulseReason { None = 0, Jump = 1, Level = 2 };
    enum class PulseCancel { None = 0, Returned, Unqualified, Event,
        Config, Acquire, Timeout, Reset };
    static const char* pulse_reason_name(PulseReason r) {
        return r == PulseReason::Jump ? "jump" :
               r == PulseReason::Level ? "level" : "none";
    }
    static const char* pulse_cancel_name(PulseCancel c) {
        switch (c) {
            case PulseCancel::Returned: return "returned";
            case PulseCancel::Unqualified: return "unqualified";
            case PulseCancel::Event: return "event";
            case PulseCancel::Config: return "config";
            case PulseCancel::Acquire: return "acquire";
            case PulseCancel::Timeout: return "timeout";
            case PulseCancel::Reset: return "reset";
            default: return "none";
        }
    }
    // Run98 consolidated offset candidate (Alex): ONE state
    // machine, TWO evidence channels: median innovation and
    // sustained level. Cumulative/latched are median sub-states.
    // Percentiles are margin/logging only, never SCHED.
    enum class CandidateState { Idle = 0, Armed, Confirmed, Fired, Cancelled };
    static constexpr unsigned kEvMedian = 1, kEvLevel = 2,
                              kEvCumulative = 4,  // reserved, deleted run101 (log compat)
                              kEvLatched = 8;
    enum class StepDisposition { None = 0, Fired, Merged,
                                 Latched, ConsumedReturn };
    static const char* step_disposition_name(StepDisposition d) {
        switch (d) {
            case StepDisposition::Fired: return "fired";
            case StepDisposition::Merged: return "merged";
            case StepDisposition::Latched: return "latched";
            case StepDisposition::ConsumedReturn: return "consumed-return";
            default: return "none";
        }
    }
    struct CandidateInfo {
        CandidateState state = CandidateState::Idle;
        double offset_us = 0;
        unsigned evidence = 0;
        bool settled_prior = false;
        bool segment_tagged = false;
        StepDisposition disposition = StepDisposition::None;
    };
    // Per-judged-second innovation sample for logging: stored
    // every update where innov is computed, sub-threshold and
    // unqualified included. valid=false before the first such
    // second and on a first/gap-resume sample (no predecessor,
    // innov undefined) until the next judged second.
    struct InnovSample {
        bool valid = false;
        double innov_us = 0, dt_s = 0, err_us = 0;
        bool qualified = false;
        // Run104 L8: portion of innov explained by a known
        // target step (known-step credit), signed like innov.
        // innov_us stays raw; candidate decisions saw
        // innov_us - explained_us.
        double explained_us = 0;
    };
    struct PulseStats {
        PulseReason reason = PulseReason::None;
        PulseCancel cancel = PulseCancel::None;
        double excess_us = 0, correction0_us = 0, peak_dev_ppm = 0;
        double duration_s = 0, residual_err_us = 0;
        double err_at_fire_us = 0, innov_at_fire_us = 0;
        double base_start_ppm = 0, base_end_ppm = 0;
        unsigned history_n = 0, history_segments = 0;
    };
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
        // arrivals spread about +-2 ms, some past 4 ms (decoder waits up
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
          event_(o.event_),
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
          jump_count_(o.jump_count_), late_segment_count_(o.late_segment_count_),
          last_innov_(o.last_innov_), target_delta_count_(o.target_delta_count_),
          last_target_delta_us_(o.last_target_delta_us_),
          giveup_clear_streak_(o.giveup_clear_streak_),
          last_jump_innov_us_(o.last_jump_innov_us_),
          jump_correction_us_(o.jump_correction_us_), slope_freeze_s_(o.slope_freeze_s_),
          relink_check_(o.relink_check_), relink_far_streak_(o.relink_far_streak_),
          drift_ema_ppm_(o.drift_ema_ppm_),
          last_track_update_t_(o.last_track_update_t_), base_updates_(o.base_updates_),
          prev_trim_ppm_(o.prev_trim_ppm_), prev_drift_ppm_(o.prev_drift_ppm_),
          pulse_cleared_count_(o.pulse_cleared_count_),
          acq_reason_(o.acq_reason_),
          base_move_ppm_(o.base_move_ppm_),
          last_watchdog_(o.last_watchdog_), last_watchdog_err_us_(o.last_watchdog_err_us_),
          last_watchdog_drift_ppm_(o.last_watchdog_drift_ppm_),
          last_watchdog_deadline_s_(o.last_watchdog_deadline_s_),
          last_watchdog_count_s_(o.last_watchdog_count_s_),
          seg_id_(o.seg_id_), last_segment_step_t_(o.last_segment_step_t_),
          last_segment_fire_t_(o.last_segment_fire_t_),
          level_streak_(o.level_streak_),
          level_armed_(o.level_armed_),
          level_rearm_pending_(o.level_rearm_pending_),
          level_trigger_count_(o.level_trigger_count_),
          level_trigger_times_(o.level_trigger_times_),
          pulse_active_(o.pulse_active_),
          pulse_cancelled_(o.pulse_cancelled_),
          capture_base_updates_(o.capture_base_updates_), median_fit_log_(o.median_fit_log_), capture_veto_(o.capture_veto_), capture_veto_count_(o.capture_veto_count_),
          pulse_reason_(o.pulse_reason_), pulse_start_t_(o.pulse_start_t_),
          pulse_peak_dev_(o.pulse_peak_dev_), pulse_excess_(o.pulse_excess_),
          pulse_correction0_(o.pulse_correction0_),
          pulse_err_at_fire_(o.pulse_err_at_fire_),
          pulse_innov_at_fire_(o.pulse_innov_at_fire_),
          pulse_base_start_(o.pulse_base_start_),
          pulse_done_count_(o.pulse_done_count_),
          pulse_cancel_count_(o.pulse_cancel_count_),
          last_pulse_(o.last_pulse_), last_cancel_(o.last_cancel_),
          last_servo_t_(o.last_servo_t_),
          applied_trim_integral_(o.applied_trim_integral_),
          applied_dev_integral_(o.applied_dev_integral_),
          applied_dt_(o.applied_dt_), last_note_t_(o.last_note_t_),
          last_note_ppm_(o.last_note_ppm_), have_note_(o.have_note_),
          transition_exclude_(o.transition_exclude_),
          cand_(o.cand_), last_candidate_(o.last_candidate_),
          last_disposition_(o.last_disposition_),
          candidate_fire_count_(o.candidate_fire_count_),
          candidate_cancel_count_(o.candidate_cancel_count_),
          level_inhibit_until_t_(o.level_inhibit_until_t_),
          step_credit_us_(o.step_credit_us_),
          step_credit_until_t_(o.step_credit_until_t_),
          pending_explained_us_(o.pending_explained_us_),
          explained_total_us_(o.explained_total_us_),
          off_deadline_latched_s_(o.off_deadline_latched_s_),
          applied_dev_avg_last_(o.applied_dev_avg_last_) {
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
        jump_count_ = o.jump_count_; late_segment_count_ = o.late_segment_count_;
        last_innov_ = o.last_innov_; target_delta_count_ = o.target_delta_count_;
        last_target_delta_us_ = o.last_target_delta_us_;
        giveup_clear_streak_ = o.giveup_clear_streak_;
        last_jump_innov_us_ = o.last_jump_innov_us_;
        jump_correction_us_ = o.jump_correction_us_; slope_freeze_s_ = o.slope_freeze_s_;
        relink_check_ = o.relink_check_;
        relink_far_streak_ = o.relink_far_streak_; drift_ema_ppm_ = o.drift_ema_ppm_;
        last_track_update_t_ = o.last_track_update_t_; base_updates_ = o.base_updates_;
        prev_trim_ppm_ = o.prev_trim_ppm_; prev_drift_ppm_ = o.prev_drift_ppm_;
        pulse_cleared_count_ = o.pulse_cleared_count_;
        acq_reason_ = o.acq_reason_;
        base_move_ppm_ = o.base_move_ppm_;
        seg_id_ = o.seg_id_; last_segment_step_t_ = o.last_segment_step_t_;
        last_segment_fire_t_ = o.last_segment_fire_t_;
        level_streak_ = o.level_streak_;
        level_armed_ = o.level_armed_;
        level_rearm_pending_ = o.level_rearm_pending_;
        level_trigger_count_ = o.level_trigger_count_;
        level_trigger_times_ = o.level_trigger_times_;
        pulse_active_ = o.pulse_active_;
        pulse_cancelled_ = o.pulse_cancelled_;
        capture_base_updates_ = o.capture_base_updates_; median_fit_log_ = o.median_fit_log_; capture_veto_ = o.capture_veto_; capture_veto_count_ = o.capture_veto_count_;
        pulse_reason_ = o.pulse_reason_; pulse_start_t_ = o.pulse_start_t_;
        pulse_peak_dev_ = o.pulse_peak_dev_; pulse_excess_ = o.pulse_excess_;
        pulse_correction0_ = o.pulse_correction0_;
        pulse_err_at_fire_ = o.pulse_err_at_fire_;
        pulse_innov_at_fire_ = o.pulse_innov_at_fire_;
        pulse_base_start_ = o.pulse_base_start_;
        pulse_done_count_ = o.pulse_done_count_;
        pulse_cancel_count_ = o.pulse_cancel_count_;
        last_pulse_ = o.last_pulse_; last_cancel_ = o.last_cancel_;
        last_servo_t_ = o.last_servo_t_;
        applied_trim_integral_ = o.applied_trim_integral_;
        applied_dev_integral_ = o.applied_dev_integral_;
        applied_dt_ = o.applied_dt_; last_note_t_ = o.last_note_t_;
        last_note_ppm_ = o.last_note_ppm_; have_note_ = o.have_note_;
        transition_exclude_ = o.transition_exclude_;
        cand_ = o.cand_; last_candidate_ = o.last_candidate_;
        last_disposition_ = o.last_disposition_;
        candidate_fire_count_ = o.candidate_fire_count_;
        candidate_cancel_count_ = o.candidate_cancel_count_;
        level_inhibit_until_t_ = o.level_inhibit_until_t_;
        step_credit_us_ = o.step_credit_us_;
        step_credit_until_t_ = o.step_credit_until_t_;
        pending_explained_us_ = o.pending_explained_us_;
        explained_total_us_ = o.explained_total_us_;
        off_deadline_latched_s_ = o.off_deadline_latched_s_;
        applied_dev_avg_last_ = o.applied_dev_avg_last_;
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
    // off-target is the requested state, not divergence).
    // Suppressed seconds do not accumulate, so lifting
    // suppression needs a fresh deadline of bad seconds. The
    // clamp watchdog is never suppressed: base pinned at
    // +-300 is a broken estimate whatever the phase request.
    // Run112: suppression is watchdog-only. SCHED level
    // recovery fires at all Phase offsets - err is judged
    // against the (Phase-shifted) target, so a sustained err
    // is a genuine offset from the requested phase, not the
    // requested state. The pending-target-step block and the
    // 10 s post-step inhibit still guard dial/Late moves.
    double update(double t, double slack_us, double refresh_us,
                  bool qualified = true, int event_racing = -1,
                  bool suppress_off_target = false) {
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
        transition_exclude_ = false;
        double applied_dev_avg = 0;
        if (have_) {
            dt = t - last_t_;
            // Run98 applied-trim integral: frame-rate notes/servo
            // accumulate the true piecewise-constant applied trim
            // over the judged second. Fallback (host callers that
            // never note) is the run96 ramp-endpoint trapezoid.
            // Correction spending is the frame servo's job now;
            // update() judges, it does not pace the pulse.
            if (applied_dt_ > 0.5 * dt && dt > 0) {
                // Extrapolate partial coverage by its own
                // average; dividing by full dt under-reads.
                integral_ += applied_trim_integral_ * dt / applied_dt_;
                applied_dev_avg = applied_dev_integral_ / applied_dt_;
            } else {
                integral_ += 0.5 * (prev_trim_ppm_ + trim_) * dt;
                applied_dev_avg =
                    0.5 * ((prev_trim_ppm_ - base_) + (trim_ - base_));
            }
            applied_dev_avg_last_ = applied_dev_avg;
            applied_trim_integral_ = applied_dev_integral_ = applied_dt_ = 0;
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
            const double innov = wrap_phase_us(d - applied_dev_avg * dt, refresh_us);  // applied trim, not asked drift
            const bool event_switch = event_racing >= 0 && event_ >= 0 &&
                                      event_racing != event_;
            const bool track = sched() && settle_state_ == AcqState::Track;  // pulse owner SCHED TRACK only
            // Run98 consolidated offset candidate (Alex): one
            // state machine, two evidence channels (median
            // innovation, sustained level), one fire path, one
            // segment tag per candidate. Strong median fires at
            // once; gating median arms (latched); level is
            // sustained measured-err confirmation both ways
            // (cumulative deleted run101, see below). A pure
            // offset is an intercept step, not a rate change:
            // history is retained, fit is common-slope/separate-
            // intercept, only transition seconds are excluded.
            const double err_now =
                wrap_phase_us(target_us() - slack_us, refresh_us);
            last_innov_ = {true, innov, dt, err_now, qualified};
            // Run104 L8 known-step credit: a known Late/Phase
            // target step, once consumed below, leaves credit
            // = step expiring with the existing 10 s level
            // inhibit (level_inhibit_until_t_). Slack following
            // the step is explained innov, not a disturbance:
            // the candidate machine below sees innov_adj, so an
            // explained follow cannot latch/segment/count/fire
            // (it bypassed the level inhibit before). Unexplained
            // innov behaves exactly as before. Scope: credit
            // applies ONLY to candidate arming/firing/
            // segmentation decisions. Raw innov still drives
            // pulse termination/return-cancel above, err/EMA,
            // and pulse-spend accounting - explaining a follow
            // must not corrupt measured-error bookkeeping.
            // A step noted but not yet consumed (candidate runs
            // before consumption, and unqualified seconds defer
            // consumption) also explains: pending_explained_us_
            // records that part so consumption credits only the
            // unexplained remainder (invariant: credit =
            // sum of known steps - sum of explained follows).
            if (t >= step_credit_until_t_) step_credit_us_ = 0;
            const double pending_step =
                wrap_phase_us(pending_target_step_us_.load(),
                              refresh_us);
            if (pending_step == 0 && pending_explained_us_ != 0) {
                // Net-zero pending (adversarial F1): steps noted
                // and reversed before consumption, follow partly
                // explained against the first. The reversal's
                // follow is still known-step innov, but only
                // inside the same 10 s window: convert the
                // remainder to expiring stored credit instead of
                // a phantom pending_explained_ that would mask
                // an unrelated opposite jump indefinitely and
                // tax the next genuine step.
                // -=, not =: stored credit from an earlier
                // step may coexist (re-review: assignment
                // discarded it and a known return jumped).
                step_credit_us_ -= pending_explained_us_;
                step_credit_until_t_ = t + 10.0;
                pending_explained_us_ = 0;
            }
            const double credit_avail = step_credit_us_ +
                pending_step - pending_explained_us_;
            double explained = 0;
            if (credit_avail * innov > 0)
                explained = std::copysign(
                    std::min(std::fabs(innov),
                             std::fabs(credit_avail)), innov);
            const double innov_adj = innov - explained;
            if (explained != 0) {
                const double from_stored =
                    step_credit_us_ * explained > 0
                        ? std::copysign(std::min(
                              std::fabs(explained),
                              std::fabs(step_credit_us_)), explained)
                        : 0;
                step_credit_us_ -= from_stored;
                pending_explained_us_ += explained - from_stored;
                explained_total_us_ += std::fabs(explained);
            }
            last_innov_.explained_us = explained;
            const double ema_now = err_ema_valid_
                ? wrap_phase_us(err_ema_us_ +
                      0.3 * wrap_phase_us(err_now - err_ema_us_, refresh_us),
                      refresh_us)
                : err_now;
            // Symmetric level catch-up (Alex): excess (err<0,
            // extra latency) and deficit (err>0, tearing side)
            // use the one rule, residual buffer same-sign.
            const double level_mag = std::fabs(err_now);
            const double level_ema_mag = std::fabs(ema_now);
            if (qualified && level_mag < kLevelRearmMagUs)
                level_armed_ = true;
            // Level pulse judged cancel: level returned past
            // target into deficit, or innovation moved slack
            // back beyond the model by >600 us.
            bool level_cancelled = false;
            bool level_return_strong = false;
            bool jump_returned = false;
            // Run101 (Alex): pulse correction is based on
            // measured error, not changes. Termination is
            // measured too: err crossing target, or (Jump)
            // err reaching the +-250 us band, stops spending
            // instead of completing a precomputed integral.
            const double dev_now = trim_ - base_;
            const double predicted_final_err = err_now -
                std::copysign(dev_now * dev_now / (2.0 * kJumpSlewPpmPerS),
                              dev_now);
            if (pulse_reason_ != PulseReason::None &&
                jump_correction_us_ != 0 && qualified &&
                ((err_now * jump_correction_us_ < 0 &&
                  std::fabs(err_now) >= 250.0) ||
                 (pulse_reason_ == PulseReason::Jump &&
                  std::fabs(err_now) <= 750.0 &&
                  (std::fabs(predicted_final_err) <= 250.0 ||
                   predicted_final_err * jump_correction_us_ < 0)) ||
                 (pulse_reason_ == PulseReason::Level &&
                  innov * jump_correction_us_ > 0 &&
                  std::fabs(innov) > 600.0 &&
                  std::fabs(err_now) <= 500.0))) {
                last_err_us_ = err_now;  // residual = terminating sample
                const bool was_level =
                    pulse_reason_ == PulseReason::Level;
                cancel_pulse(PulseCancel::Returned, t, false);
                if (!was_level) jump_returned = true;
                // Consume only a plain return: a strong step-back
                // is a median jump and must fire this second,
                // not strand deficit on slow drift.
                if (was_level) {
                    level_cancelled = std::fabs(innov) <= kJumpInnovUs;
                    level_return_strong = !level_cancelled;
                }
            }
            auto segment_step = [&]() {
                if (cand_.segment_tagged) return;  // one per step
                cand_.segment_tagged = true;
                ++seg_id_;
                transition_exclude_ = true;
                last_segment_step_t_ = cand_.since_t > 0
                    ? cand_.since_t : t;
                last_segment_fire_t_ = t;
            };
            auto candidate_idle = [&]() {
                cand_ = OffsetCandidate{};
            };
            auto candidate_cancel = [&]() {
                if (cand_.state == CandidateState::Armed) {
                    last_candidate_ = {CandidateState::Cancelled,
                        cand_.offset_us, cand_.evidence,
                        cand_.settled_prior, cand_.segment_tagged};
                    ++candidate_cancel_count_;
                }
                candidate_idle();
            };
            // One fire path. offset_us is evidence step;
            // correction_us is FUTURE spend set directly from
            // measured err (Jump: err_now; Level: err-buffer).
            // Stacking replaces unspent remainder, never adds
            // to it (that overshot by the remainder).
            auto fire_candidate = [&](double offset_us, double correction_us,
                                      double evidence_us, PulseReason reason) {
                if (cand_.state == CandidateState::Fired) return;
                // Late window segments ONLY here: a candidate
                // actually fired (any reason). Latched /
                // consumed-return / merged-without-fire steps
                // bump jump_count_ for log continuity but must
                // not reset Late.
                ++late_segment_count_;
                cand_.state = CandidateState::Confirmed;
                if (!cand_.counted) { ++jump_count_; cand_.counted = true; }
                last_jump_innov_us_ = evidence_us;
                jump_correction_us_ = std::clamp(correction_us,
                    -refresh_us / 2, refresh_us / 2);
                segment_step();
                if (cand_.evidence & kEvLevel)
                    for (auto& sm : history_)
                        if (sm.t >= cand_.since_t - 1.0) sm.excluded = true;
                cand_.state = CandidateState::Fired;
                last_disposition_ = pulse_active_
                    ? StepDisposition::Merged : StepDisposition::Fired;
                last_candidate_ = {CandidateState::Fired, offset_us,
                    cand_.evidence, cand_.settled_prior, true,
                    last_disposition_};
                ++candidate_fire_count_;
                pulse_err_at_fire_ = err_now;
                pulse_innov_at_fire_ = evidence_us;
                start_pulse(reason, std::fabs(offset_us), t);
                candidate_idle();
                far_streak_ = 0;
            };
            const bool settled_prior = have_err_ &&
                std::fabs(last_err_us_) <= 1500 && err_ema_valid_ &&
                std::fabs(err_ema_us_) <= 1500;
            bool fired_this_second = level_cancelled ||
                (jump_returned && std::fabs(innov_adj) <= kJumpInnovUs);
            if (level_cancelled) {
                candidate_cancel();
            } else if (event_switch) {
                candidate_cancel();
                err_ema_valid_ = false;
                level_streak_ = 0;
                // Known population change: level catch-up stays
                // disarmed until err is back in the rearm band,
                // so it cannot fire seconds later at the new
                // event's level.
                level_armed_ = false;
                level_rearm_pending_ = false;
            } else {
                // Age out stale candidates.
                if (cand_.state == CandidateState::Armed &&
                    cand_.evidence & kEvLatched &&
                    t - cand_.since_t > 10.0)
                    candidate_cancel();
                bool latch_partial_consumed = false;
                // Latched candidate confirmation / return-cancel.
                // Partial return only shrinks the offset estimate;
                // cancel only when err is actually back in band
                // (run98 review: +700 return on a -6000 latch
                // stranded +5300 err with level max-mag blocked).
                if (cand_.state == CandidateState::Armed &&
                    (cand_.evidence & kEvLatched) && qualified &&
                    innov_adj * cand_.offset_us < 0 &&
                    std::fabs(innov_adj) > 600.0 &&
                    std::fabs(err_now) <= 500.0) {
                    last_disposition_ = StepDisposition::ConsumedReturn;
                    last_jump_innov_us_ = innov_adj;
                    ++jump_count_;  // disposition logged, Late segmented
                    candidate_cancel();  // returned: consume, no re-fire
                    slope_freeze_s_ = 5;
                    fired_this_second = true;
                } else if (cand_.state == CandidateState::Armed &&
                    (cand_.evidence & kEvLatched) && qualified &&
                    innov_adj * cand_.offset_us < 0 &&
                    std::fabs(innov_adj) > 600.0) {
                    cand_.offset_us = wrap_phase_us(
                        cand_.offset_us + innov_adj, refresh_us);
                    // Consumed as candidate accumulation: must not
                    // fall through and re-arm as a fresh latch.
                    // Confirmation below may still fire it now.
                    latch_partial_consumed = true;
                    if (std::fabs(cand_.offset_us) <= 500.0) {
                        candidate_cancel();
                        fired_this_second = true;
                    }
                }
                if (!fired_this_second &&
                    cand_.state == CandidateState::Armed &&
                    (cand_.evidence & kEvLatched) && qualified && track &&
                    estimated_ &&
                    pending_target_step_us_.load() == 0 &&
                    err_now * cand_.offset_us < 0 &&
                    std::fabs(err_now) >=
                        std::min(500.0, std::fabs(cand_.offset_us) / 4)) {
                    if (innov_adj * cand_.offset_us < 0 &&
                        std::fabs(innov_adj) > 600.0 &&
                        std::fabs(err_now) <= 500.0) {
                        candidate_cancel();  // returned before pulse
                        slope_freeze_s_ = 5;
                    } else if (std::fabs(innov_adj) <= kJumpInnovUs) {
                        fire_candidate(cand_.offset_us, err_now,
                                       cand_.offset_us, PulseReason::Jump);
                        fired_this_second = true;
                    }
                }
                if (!fired_this_second && !latch_partial_consumed) {
                    const bool strong_median =
                        std::fabs(innov_adj) > kJumpInnovUs;
                    if (strong_median && (!qualified || !track ||
                        !estimated_ ||
                        pending_target_step_us_.load() != 0)) {
                        // Latch, never drop: ACQUIRE / unqualified /
                        // target-step second steps fire on confirm.
                        // Latched arm while gating; same-sign steps
                        // accumulate into the one candidate.
                        if (cand_.state == CandidateState::Armed &&
                            (cand_.evidence & kEvLatched) &&
                            cand_.offset_us * innov_adj > 0) {
                            cand_.offset_us = wrap_phase_us(
                                cand_.offset_us + innov_adj, refresh_us);
                            // Second step = second level: segment
                            // again so intermediate samples keep
                            // their own intercept (one shared
                            // segment biased slope ~22 ppm).
                            cand_.segment_tagged = false;
                            cand_.since_t = t;
                            ++jump_count_;  // second step counted+logged
                            segment_step();
                        } else {
                            candidate_idle();
                            cand_.state = CandidateState::Armed;
                            cand_.offset_us = innov_adj;
                            cand_.since_t = t;
                            cand_.settled_prior = err_ema_valid_ &&
                                std::fabs(err_ema_us_) <= 1500;
                            cand_.counted = true;
                            ++jump_count_;
                            segment_step();
                        }
                        cand_.evidence |= kEvMedian | kEvLatched;
                        last_jump_innov_us_ = innov_adj;
                        last_disposition_ = StepDisposition::Latched;
                    } else if (strong_median && estimated_ && track &&
                               qualified &&
                               pending_target_step_us_.load() == 0 &&
                               std::fabs(err_now) > 500.0) {
                        // Run101 (Alex): a detected step is NEVER
                        // ignored regardless of lock action.
                        // Opposite-sign step during a pulse merges:
                        // future spend re-sized to measured err.
                        // No settled-prior gate on actuation.
                        if (cand_.state != CandidateState::Armed) {
                            cand_.state = CandidateState::Armed;
                            cand_.since_t = t;
                        }
                        cand_.evidence |= kEvMedian;
                        cand_.settled_prior = settled_prior;
                        if (cand_.counted) {  // new step, reused cand
                            ++jump_count_;
                            cand_.segment_tagged = false;
                        }
                        // After a level-return cancel the prior
                        // err was nonzero: correction is err-based
                        // (bring err to target), not full innov,
                        // which would overshoot by the prior err.
                        // Run101: correction = -err_now always
                        // (measured error); innov is evidence /
                        // segmentation only. Settled prior:
                        // err ~= -innov, behaviour unchanged.
                        fire_candidate(innov_adj, err_now,
                                       innov_adj, PulseReason::Jump);
                    } else if (strong_median && qualified && track &&
                               std::fabs(err_now) <= 500.0) {
                        // Step returned err to band: recorded,
                        // segmented, counted, consumed - not silent.
                        if (cand_.state != CandidateState::Armed) {
                            cand_.state = CandidateState::Armed;
                            cand_.since_t = t;
                        }
                        cand_.evidence |= kEvMedian;
                        cand_.offset_us = innov_adj;
                        if (cand_.counted) cand_.segment_tagged = false;
                        ++jump_count_; cand_.counted = true;  // every step counted
                        last_jump_innov_us_ = innov_adj;
                        if (pulse_active_) {
                            // Merge: re-size remaining spend to
                            // measured err, never keep stale total.
                            jump_correction_us_ = err_now;
                            last_disposition_ = StepDisposition::Merged;
                        } else {
                            last_disposition_ =
                                StepDisposition::ConsumedReturn;
                        }
                        segment_step();
                        last_candidate_ = {CandidateState::Cancelled,
                            innov_adj, cand_.evidence, settled_prior, true,
                            last_disposition_};
                        candidate_idle();
                    } else if (qualified && track) {
                        // Run101: cumulative candidate DELETED
                        // (Alex: avg err 2 s >=2 ms total or
                        // delete). Implemented, it collapsed into
                        // Level: 2 s avg >=1000 pre-empts Level's
                        // 3 s >=700 streak with full correction
                        // and no residual buffer. One sustained-
                        // err channel (Level) remains; innovation
                        // accumulation is gone with it.
                        // Level: sustained err, both signs,
                        // provisional bench constants above.
                        // Run112: not suppressed by Phase offset
                        // (suppress_off_target is watchdog-only).
                        const bool level_ok = estimated_ &&
                            t >= level_inhibit_until_t_ &&
                            level_armed_ && !pulse_active_ &&
                            jump_correction_us_ == 0 &&
                            level_mag >= kLevelMagMedianUs &&
                            level_mag <= kLevelMaxMagUs &&
                            level_ema_mag >= kLevelMagEmaUs &&
                            err_now * ema_now > 0 &&
                            pending_target_step_us_.load() == 0 &&
                            err_ema_valid_;
                        if (level_ok) {
                            ++level_streak_;
                            if (cand_.state != CandidateState::Armed) {
                                cand_.state = CandidateState::Armed;
                                cand_.since_t = t;
                            }
                            cand_.evidence |= kEvLevel;
                            cand_.offset_us = -err_now;
                        } else {
                            level_streak_ = 0;
                            if (cand_.evidence & kEvLevel)
                                candidate_cancel();
                            else
                                cand_.evidence &= ~kEvLevel;
                        }
                        while (!level_trigger_times_.empty() &&
                               t - level_trigger_times_.front() > 60.0)
                            level_trigger_times_.pop_front();
                        const bool level_fire = level_ok &&
                            level_streak_ >= kLevelStreakS &&
                            level_trigger_times_.size() < kLevelMaxPer60S;
                        if (level_fire) {
                            level_armed_ = false;
                            level_streak_ = 0;
                            level_trigger_times_.push_back(t);
                            ++level_trigger_count_;
                            // correction param is offset-equivalent
                            // (fire subtracts it): spend dev integral
                            // = err - sign(err)*buffer, both ways.
                            fire_candidate(-err_now,
                                           err_now - std::copysign(
                                               kLevelResidualUs, err_now),
                                           -err_now, PulseReason::Level);
                        }
                    }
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
            last_innov_ = InnovSample{};  // no predecessor: innov undefined
        }
        last_t_ = t;
        last_slack_ = slack_us;
        ++updates_;
        if (event_racing >= 0 && event_ != event_racing) {
            if (event_ >= 0) {
                if (jump_correction_us_ != 0)
                    cancel_pulse(PulseCancel::Event, t, false);
                // Level disarm lives here too, not only in the
                // candidate block: a judged gap (have_=false on
                // resume) or a weak Returned cancel on the
                // switch second skips that branch, and the new
                // population's level must not arm catch-up.
                // Idempotent with the candidate-branch disarm;
                // cold start (event_=-1) untouched, gap at the
                // same event still refires.
                level_armed_ = false;
                level_rearm_pending_ = false;
                level_streak_ = 0;
                err_ema_valid_ = false;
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
        // Run104 L24: an unqualified second holds the
        // watchdog counts (clamp already held; off-target and
        // suppress reset, starving the watchdog under
        // intermittent qualification). Hold = neither
        // increment nor reset; a qualified sane second still
        // resets. The off-target deadline is latched when the
        // count starts (0->1) with the existing formula and
        // may only grow (err grows past the start / authority
        // drops): recomputing it from current err shrank it
        // mid-correction and fired while err was improving.
        if (!qualified) {
            // hold suppress_s_ / off_target_s_ / deadline
        } else if (estimated_ && suppress_off_target && std::fabs(wd_err) > 3000)
            ++suppress_s_;
        else suppress_s_ = 0;
        const bool suppress_eff = suppress_off_target && suppress_s_ <= 60;
        if (!qualified) {
            // hold
        } else if (estimated_ && !suppress_eff && std::fabs(wd_err) > 3000) {
            const double formula =
                off_target_deadline_s(wd_err, c_.max_drift_ppm.load());
            if (off_target_s_ == 0)
                off_deadline_latched_s_ = formula;
            else
                off_deadline_latched_s_ =
                    std::max(off_deadline_latched_s_, formula);
            ++off_target_s_;
        } else {
            off_target_s_ = 0;
            off_deadline_latched_s_ = 0;
        }
        const double off_deadline = off_deadline_latched_s_;
        if (clamp_s_ > 20 ||
            (off_target_s_ > 0 && off_target_s_ > off_deadline)) {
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
            // Base reseeds with a wide prior; ACQUIRE re-earns
            // it. Mid-pulse trim carries deviation up to
            // +-500: reseed from base, never pulse trim.
            if (pulse_active_ || jump_correction_us_ != 0) {
                cancel_pulse(PulseCancel::Reset, t, false);
                base_ = std::clamp(base_, -300.0, 300.0);
            } else {
                base_ = std::clamp(trim_, -300.0, 300.0);
            }
            if (sched()) { seed_prior(base_, 150); enter_acquire(AcqReason::Watchdog); }
            clamp_s_ = off_target_s_ = suppress_s_ = 0;
            off_deadline_latched_s_ = 0;
            ++diverged_;
        }
        if (!qualified) {
            // Run98: an unqualified second cannot judge a level
            // pulse - cancel correction, servo returns deviation
            // to base at fast slew, fresh streak may retry.
            if (pulse_reason_ == PulseReason::Level &&
                jump_correction_us_ != 0)
                cancel_pulse(PulseCancel::Unqualified, t, false);
            level_streak_ = 0;
            prev_trim_ppm_ = trim_; prev_drift_ppm_ = drift_ppm_;
            return trim_;
        }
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
                // Known target move (Late lowering is deliberate
                // slow tear protection) must not arm level
                // catch-up: reset streak, inhibit 10 s provisional.
                level_streak_ = 0;
                level_inhibit_until_t_ = t + 10.0;
                // Run104 L8: known-step credit (see candidate
                // block). Expiry reuses this same inhibit
                // window; only the part not already explained
                // against the pending step is credited.
                if (t >= step_credit_until_t_) step_credit_us_ = 0;
                step_credit_us_ += wrap_phase_us(step, refresh_us) -
                                   pending_explained_us_;
                pending_explained_us_ = 0;
                step_credit_until_t_ = level_inhibit_until_t_;
                if (cand_.evidence & kEvLevel)
                    cand_ = OffsetCandidate{};
                else
                    cand_.evidence &= ~kEvLevel;  // latched step survives
            }
        }
        history_.push_back({t, phase_ - integral_, seg_id_,
                            transition_exclude_ || pulse_active_ ||
                                jump_correction_us_ != 0 ||
                                (cand_.state == CandidateState::Armed &&
                                 (cand_.evidence & kEvLatched))});
        // SCHED keeps 30 s of medians for the acquisition fit;
        // every other cell pops at today's 5 s exactly.
        const double keep_s = sched() ? 60.0 : c_.window_s;  // TRACK long fit SCHED; STANDARD pinned out run93
        while (!history_.empty() && t - history_.front().t > keep_s) history_.pop_front();
        base_move_ppm_ = 0;
        median_fit_log_.valid = false;
        median_fit_log_.move_ppm = 0;
        if (slope_freeze_s_ > 0) { --slope_freeze_s_; median_fit_log_.gate = "freeze"; }  // gap-resume hold only
        else if (pulse_active_ || jump_correction_us_ != 0 ||
                 (cand_.state == CandidateState::Armed &&
                  (cand_.evidence & kEvLatched))) {
            median_fit_log_.gate = pulse_active_ ? "pulse" : "latched";
            // Run98: base held during pulse / unresolved latched
            // candidate, history retained;
            // step-aware fit resumes after with the full window.
            base_move_ppm_ = 0;
        } else if (sched() && settle_state_ == AcqState::Acquire) {
            median_fit_log_.gate = "acquire";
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
                : -fit_slope_window(t, 1e18, &track_rms, &track_sxx, &track_n);
            const double track_sigma = (sched() && track_sxx > 0)
                ? track_rms / std::sqrt(track_sxx) : 0;
            const double before = base_;
            // Run96: elapsed-time update gate (caller t is
            // fractional monotonic; fmod(t,5)==0 never fired on
            // device, base frozen). Long 45 s fit, dispersion
            // gate rescaled for it (Sxx~7600, sigma=rms/87:
            // sigma>20 or rms>2500 holds), blend 0.08/5 s
            // (tau ~60 s, was 0.02 tau ~250 s) cap 3 ppm.
            median_fit_log_.valid = sched();
            median_fit_log_.fit_ppm = std::clamp(raw_fit, -300.0, 300.0);
            median_fit_log_.raw_fit_ppm = raw_fit;
            median_fit_log_.n = track_n;
            median_fit_log_.rms_us = track_rms;
            median_fit_log_.sigma_ppm = track_sigma;
            median_fit_log_.base_updates = base_updates_;
            if ((track_n < 3 || track_sxx <= 0) ||
                (sched() && estimated_ &&
                 (track_n < 20 || track_sigma > 20.0 || track_rms > 2500.0 ||
                  t - last_track_update_t_ < kTrackUpdateS))) {
                median_fit_log_.gate = !sched() ? "not-sched" :
                    track_n < 20 ? "n" :
                    track_sigma > 20.0 ? "sigma" :
                    track_rms > 2500.0 ? "rms" : "cadence";
                base_move_ppm_ = 0;  // dispersion/cadence gate: hold base
            } else {
            median_fit_log_.gate = sched() ? "ok" : "not-sched";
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
            median_fit_log_.move_ppm = base_ - before;
            median_fit_log_.base_updates = base_updates_;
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
                // Run 90 bound: ACQUIRE never exceeds 35
                // qualified s (run89: 160 s, tearing start).
                // Exit criteria jointly unmet by then = give
                // up to Standard tracking, loud via trap log.
                if (acq_qualified_s_ > 35) {  // any err: bound, no restart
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
        if (pulse_active_ || jump_correction_us_ != 0) {
            // Servo owns trim in every state (incl. ACQUIRE after
            // a config/reset cancel): update judges only.
            drift_ppm_ = jump_correction_us_ != 0
                ? std::copysign(std::min(kJumpDriftCapPpm,
                      std::sqrt(2.0 * kJumpSlewPpmPerS *
                                std::fabs(jump_correction_us_))),
                      jump_correction_us_)
                : trim_ - base_;
            prev_trim_ppm_ = trim_;
            prev_drift_ppm_ = drift_ppm_;
            return trim_;
        }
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
        drift_ppm_ = drift;
        if (std::fabs(drift) >= max_drift) ++drift_cap_hits_;
        const double want = clamp_trim((estimated_ ? base_ : trim_) + drift);
        const bool far = std::fabs(want - trim_) > c_.fine_band_ppm;
        step = (far ? slew : fine_slew) * dt;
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
    // Fired-candidate count (fire_candidate only): the Late
    // segmentation signal. Like jump_count_, monotonic across
    // reset() so callers can delta it.
    unsigned late_segment_count() const { return late_segment_count_; }
    InnovSample last_innov_sample() const { return last_innov_; }
    double last_target_delta_us() const { return last_target_delta_us_; }
    unsigned target_delta_count() const { return target_delta_count_; }
    double last_jump_innov_us() const { return last_jump_innov_us_; }
    double jump_correction_us() const { return jump_correction_us_; }
    unsigned slope_freeze_s() const { return slope_freeze_s_; }
    unsigned base_updates() const { return base_updates_; }
    // Run99 logging truth: the median SCHED TRACK fit, so the
    // dual-owner disagreement D = median-fit - capture-candidate
    // is observable on device. Measurement only; actuation is
    // unchanged (consolidation waits for D data).
    struct MedianFitLog {
        bool valid = false;          // computed this update
        double fit_ppm = 0;          // clamped fit the blend uses
        double raw_fit_ppm = 0;
        unsigned n = 0;
        double rms_us = 0, sigma_ppm = 0;
        const char* gate = "none";   // ok/cadence/n/sigma/rms/pulse/freeze/latched/acquire/not-sched/history
        double move_ppm = 0;         // signed median base move
        unsigned base_updates = 0;
    };
    MedianFitLog median_fit_log() const { return median_fit_log_; }
    const char* capture_veto_reason() const { return capture_veto_; }
    unsigned capture_veto_count() const { return capture_veto_count_; }
    unsigned level_streak() const { return level_streak_; }
    double level_inhibit_left_s(double t) const {
        return level_inhibit_until_t_ > t ? level_inhibit_until_t_ - t : 0;
    }
    unsigned pulse_cleared_count() const { return pulse_cleared_count_; }
    bool acq_giveup() const { return acq_giveup_; }
    double pending_jump_us() const {
        return (cand_.state == CandidateState::Armed &&
                (cand_.evidence & kEvLatched)) ? cand_.offset_us : 0;
    }
    // Run98 frame-rate pulse servo: called every frame tick by
    // the screen (predicted TEAR adopt or real flip). Spends
    // correction by the actual applied deviation integral,
    // braking dev <= sqrt(2*slew*|remaining|), cap/slew
    // unchanged 500/250, fast slew until deviation returns to
    // base, no overshoot reversal. Returns trim to write now.
    double pulse_servo(double t) {
        if (!pulse_active_) { last_servo_t_ = t; return trim_; }
        if (last_servo_t_ < 0) { last_servo_t_ = t; return trim_; }
        const double dt = t - last_servo_t_;
        if (!(dt > 0)) return trim_;
        const double dev_prev = trim_ - base_;
        applied_trim_integral_ += trim_ * dt;
        applied_dev_integral_ += dev_prev * dt;
        applied_dt_ += dt;
        if (jump_correction_us_ != 0) {
            const double before = jump_correction_us_;
            jump_correction_us_ -= dev_prev * dt;
            if (before * jump_correction_us_ <= 0 ||
                std::fabs(jump_correction_us_) < 1.0)
                jump_correction_us_ = 0;  // no overshoot reversal
        }
        if (jump_correction_us_ != 0 && t - pulse_start_t_ > 20.0)
            cancel_pulse(PulseCancel::Timeout, t, false);
        const double desired = jump_correction_us_ != 0
            ? std::copysign(std::min(kJumpDriftCapPpm,
                  std::sqrt(2.0 * kJumpSlewPpmPerS *
                            std::fabs(jump_correction_us_))),
                  jump_correction_us_)
            : 0.0;
        // Stall guard: correction accounting above uses the
        // full dt (trim really was applied), but the written
        // deviation step is capped at 50 ms worth (12.5 ppm) -
        // a tick stall must not land the whole return as one
        // trim step, while 30-50 Hz TEAR adopt cadence still
        // slews at the full approved 250 ppm/s in real time
        // (one-frame cap overshot 500 us at 30 Hz).
        const double step_dt = std::min(dt, 0.05);
        double dev = dev_prev + std::clamp(desired - dev_prev,
            -kJumpSlewPpmPerS * step_dt, kJumpSlewPpmPerS * step_dt);
        dev = std::clamp(dev, -kJumpDriftCapPpm, kJumpDriftCapPpm);
        trim_ = clamp_trim(base_ + dev);
        pulse_peak_dev_ = std::max(pulse_peak_dev_, std::fabs(dev));
        drift_ppm_ = dev;
        last_servo_t_ = t;
        last_note_t_ = t; last_note_ppm_ = trim_; have_note_ = true;
        if (jump_correction_us_ == 0 && dev == 0.0) {
            last_pulse_ = {pulse_reason_, PulseCancel::None,
                pulse_excess_, pulse_correction0_, pulse_peak_dev_,
                t - pulse_start_t_, last_err_us_,
                pulse_err_at_fire_, pulse_innov_at_fire_,
                pulse_base_start_,
                base_, history_n(), history_segments()};
            ++pulse_done_count_;
            // Completion re-arms level: an under-corrected
            // residual (step during pulse, gap resume) must
            // refire via streak/EMA/rate-cap, not strand on
            // slow drift.
            if (level_rearm_pending_ && !pulse_cancelled_)
                level_armed_ = true;
            level_rearm_pending_ = false;
            pulse_active_ = false;
            pulse_reason_ = PulseReason::None;
            drift_ppm_ = 0;
        }
        return trim_;
    }
    // Screen notes every written trim at frame rate; integral
    // is piecewise-constant applied trim (kernel applies at
    // once). Servo already accounts its interval, so a note at
    // the same t adds nothing.
    void note_applied_trim(double t, double ppm) {
        if (have_note_ && t > last_note_t_ &&
            t - last_note_t_ <= 0.5) {
            const double dt = t - last_note_t_;
            applied_trim_integral_ += last_note_ppm_ * dt;
            applied_dev_integral_ += (last_note_ppm_ - base_) * dt;
            applied_dt_ += dt;
        }
        last_note_t_ = t; last_note_ppm_ = ppm; have_note_ = true;
    }
    bool pulse_active() const { return pulse_active_; }
    PulseReason pulse_reason() const { return pulse_reason_; }
    unsigned level_trigger_count() const { return level_trigger_count_; }
    unsigned pulse_done_count() const { return pulse_done_count_; }
    unsigned pulse_cancel_count() const { return pulse_cancel_count_; }
    const PulseStats& last_pulse() const { return last_pulse_; }
    const PulseStats& last_cancel() const { return last_cancel_; }
    double applied_dev_avg_last() const { return applied_dev_avg_last_; }
    unsigned segment_id() const { return seg_id_; }
    double last_segment_step_t() const { return last_segment_step_t_; }
    double last_segment_fire_t() const { return last_segment_fire_t_; }
    unsigned candidate_fire_count() const { return candidate_fire_count_; }
    unsigned candidate_cancel_count() const { return candidate_cancel_count_; }
    CandidateInfo candidate_info() const {
        if (cand_.state == CandidateState::Armed)
            return {cand_.state, cand_.offset_us, cand_.evidence,
                    cand_.settled_prior, cand_.segment_tagged,
                    last_disposition_};
        return last_candidate_;
    }
    unsigned history_n() const { return unsigned(history_.size()); }
    unsigned history_segments() const {
        unsigned n = 0; unsigned prev = 0; bool first = true;
        for (const auto& sm : history_)
            if (first || sm.seg != prev) { ++n; prev = sm.seg; first = false; }
        return n;
    }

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
               jump_correction_us_ == 0 && !pulse_active_ && have_err_ &&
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
        if (jump_correction_us_ != 0 ||
            cand_.state == CandidateState::Armed)
            ++pulse_cleared_count_;
        cancel_pulse(PulseCancel::Config, last_t_, true); clear_applied_integral();
        cand_ = OffsetCandidate{};
        level_streak_ = 0;
        step_credit_us_ = 0;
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
        clamp_s_ = off_target_s_ = suppress_s_ = 0;
        off_deadline_latched_s_ = 0;
        step_credit_us_ = 0;  // pending_explained_ kept: it
        // accounts against the surviving pending step atomic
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
        cancel_pulse(PulseCancel::Reset, last_t_, true); clear_applied_integral(); cand_ = OffsetCandidate{}; level_streak_ = 0;
        last_innov_ = InnovSample{};
    }
    // Set whichever target is live: beam while racing,
    // whole-picture otherwise.
    void set_target_us(double us) {
        if (beam_race_.load()) c_.beam_slack_us.store(us);
        else c_.target_slack_us.store(us);
    }
    // The beam target itself, whichever target is live: constant
    // 4 ms base (display/tear_fallback.hpp) plus Late/Phase,
    // written by the tick including while degraded mode has the
    // racing flag off and set_target_us would write the
    // whole-picture target instead.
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
        // Run99: veto reason is logged, not collapsed into
        // applied-move 0.00. Same gates, same order, same move.
        const char* veto =
            !sched() ? "not-sched" :
            settle_state_ != AcqState::Track ? "not-track" :
            !estimated_ ? "not-estimated" :
            slope_freeze_s_ > 0 ? "freeze" :
            jump_correction_us_ != 0 ? "jump-correction" :
            pulse_active_ ? "pulse" :
            (cand_.state == CandidateState::Armed &&
             (cand_.evidence & kEvLatched)) ? "latched" :
            std::fabs(candidate_ppm) > 300.0 ? "candidate>300" :
            std::fabs(candidate_ppm - base_) > 80.0 ? "disagree>80" :
            "none";
        capture_veto_ = veto;
        const bool vetoed = veto[0] != 'n' || veto[1] != 'o' || veto[2] != 'n' || veto[3] != 'e' || veto[4] != 0;
        if (vetoed) { ++capture_veto_count_; return 0; }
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
        clamp_s_ = off_target_s_ = suppress_s_ = 0;
        off_deadline_latched_s_ = 0;
        step_credit_us_ = 0;  // pending_explained_ kept (above)
        history_.clear();
        updates_ = 0;
        cancel_pulse(PulseCancel::Reset, last_t_, true); clear_applied_integral(); slope_freeze_s_ = 0; cand_ = OffsetCandidate{}; level_streak_ = 0; level_armed_ = true;
        last_innov_ = InnovSample{};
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
    // Run104 L24 latched off-target deadline (0 = no count
    // running); L8 known-step credit + explained total.
    double off_deadline_latched_s() const {
        return off_deadline_latched_s_;
    }
    double step_credit_us() const { return step_credit_us_; }
    double explained_total_us() const { return explained_total_us_; }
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
    void clear_applied_integral() {
        applied_trim_integral_ = applied_dev_integral_ = applied_dt_ = 0;
        have_note_ = false; last_servo_t_ = -1;
    }
    void start_pulse(PulseReason reason, double excess_us, double t) {
        if (reason == PulseReason::Level)
            level_rearm_pending_ = true;
        if (pulse_active_) {
            // Extension: fresh timeout/stats, not the first
            // pulse's. Jump reason dominates level (unqualified
            // cancel applies to level-only corrections).
            if (reason == PulseReason::Jump)
                pulse_reason_ = PulseReason::Jump;
            pulse_start_t_ = t;
            pulse_excess_ = excess_us;
            pulse_correction0_ = std::fabs(jump_correction_us_);
            pulse_peak_dev_ = std::fabs(trim_ - base_);
            pulse_base_start_ = base_;
            pulse_cancelled_ = false;
            return;
        }
        pulse_active_ = true;
        pulse_cancelled_ = false;
        pulse_reason_ = reason;
        pulse_start_t_ = t;
        pulse_peak_dev_ = std::fabs(trim_ - base_);
        pulse_excess_ = excess_us;
        pulse_correction0_ = std::fabs(jump_correction_us_);
        pulse_base_start_ = base_;
        last_servo_t_ = t;
        last_note_t_ = t; last_note_ppm_ = trim_; have_note_ = true;
    }
    void cancel_pulse(PulseCancel why, double t, bool disengage) {
        if (!pulse_active_ && jump_correction_us_ == 0) return;
        if (pulse_cancelled_ && jump_correction_us_ == 0) return;
        pulse_cancelled_ = true;
        last_cancel_ = {pulse_reason_, why, pulse_excess_,
            pulse_correction0_, pulse_peak_dev_,
            pulse_start_t_ >= 0 ? t - pulse_start_t_ : 0,
            last_err_us_, pulse_err_at_fire_, pulse_innov_at_fire_,
            pulse_base_start_, base_,
            history_n(), history_segments()};
        ++pulse_cancel_count_;
        jump_correction_us_ = 0;
        // Re-arm on level origin, not current reason (jump
        // extension upgrades reason); Event never re-arms and
        // clears the pending flag so servo completion of the
        // deviation return cannot undo the event disarm.
        if (why == PulseCancel::Event)
            level_rearm_pending_ = false;
        else if (level_rearm_pending_) {
            level_armed_ = true;  // retry via fresh streak + rate cap
            level_rearm_pending_ = false;
        }
        // Run98 review: servo always owns deviation return, even
        // config/acquire/reset cancels (disengage kept for call
        // compatibility); correction zeroed above, deviation
        // slews back to base at 250 ppm/s, never stranded on
        // ACQUIRE's slow slew. Pulse deactivates in pulse_servo
        // when deviation reaches zero.
        (void)disengage;
        if (std::fabs(trim_ - base_) < 1e-9) {
            pulse_active_ = false;
            pulse_reason_ = PulseReason::None;
            drift_ppm_ = 0;
        }
    }
    void enter_acquire(AcqReason reason = AcqReason::Reset) {
        // Run96: stale pulse/pending never survives ACQUIRE or
        // watchdog entry to resume later (host overshoot 8526).
        if (jump_correction_us_ != 0 ||
            cand_.state == CandidateState::Armed)
            ++pulse_cleared_count_;
        cancel_pulse(PulseCancel::Acquire, last_t_, true); clear_applied_integral();
        cand_ = OffsetCandidate{};
        level_streak_ = 0;
        ++acquire_entries_;
        if (ever_track_ && settle_state_ == AcqState::Track) ++reacquire_count_;  // cold entry is not a reacquire
        acq_reason_ = reason;
        settle_state_ = AcqState::Acquire;
        acq_qualified_s_ = 0;
        overshoot_us_ = 0;
        acq_err_sign_ = 0;
        settle_streak_ = far_streak_ = 0;
    }
    struct Sample { double t, q; unsigned seg = 0; bool excluded = false; };
    unsigned window_count(double now, double window_s) const {
        unsigned n = 0;
        for (auto &sm : history_)
            if (!sm.excluded && sm.t >= now - window_s) ++n;
        return n;
    }
    // Common-slope / separate-intercept fit (run98): within-
    // segment demeaning, so an offset step between segments
    // cannot tilt slope. Single segment = ordinary LSQ exactly.
    // Residual rms/Sxx from this model for dispersion gates.
    double fit_slope_window(double now, double window_s,
                            double* rms_out, double* sxx_out,
                            unsigned* n_out) const {
        // Per-segment means (segments are chronological).
        struct SegMean { unsigned seg; double mt, mq; unsigned n; };
        SegMean segs[64]; unsigned nseg = 0; unsigned n = 0;
        for (auto &sm : history_) {
            if (sm.excluded || sm.t < now - window_s) continue;
            unsigned i = 0;
            while (i < nseg && segs[i].seg != sm.seg) ++i;
            if (i == nseg) {
                if (nseg >= 64) continue;
                segs[nseg++] = {sm.seg, 0, 0, 0};
            }
            segs[i].mt += sm.t; segs[i].mq += sm.q; ++segs[i].n; ++n;
        }
        if (n_out) *n_out = n;
        if (!n) { if (rms_out) *rms_out = 0; if (sxx_out) *sxx_out = 0; return 0; }
        // Segments with <3 samples have no identifiable
        // intercept (noise latch arms, first post-pulse
        // samples): exclude them from the fit rather than
        // merging into the previous intercept, which biases
        // slope. Largest segment always kept.
        unsigned largest = 0;
        for (unsigned i = 1; i < nseg; ++i)
            if (segs[i].n > segs[largest].n) largest = i;
        for (unsigned i = 0; i < nseg; ++i) {
            if (segs[i].n < 3 && i != largest) segs[i].n = 0;
            else { segs[i].mt /= segs[i].n; segs[i].mq /= segs[i].n; }
        }
        auto mean_of = [&](unsigned seg) -> const SegMean* {
            for (unsigned i = 0; i < nseg; ++i)
                if (segs[i].seg == seg)
                    return segs[i].n ? &segs[i] : nullptr;
            return nullptr;
        };
        n = 0;
        for (unsigned i = 0; i < nseg; ++i) n += segs[i].n;
        if (n_out) *n_out = n;
        double num = 0, den = 0;
        for (auto &sm : history_) {
            if (sm.excluded || sm.t < now - window_s) continue;
            const SegMean* m = mean_of(sm.seg);
            if (!m) continue;
            num += (sm.t - m->mt) * (sm.q - m->mq);
            den += (sm.t - m->mt) * (sm.t - m->mt);
        }
        const double slope = den > 0 ? num / den : 0;
        if (sxx_out) *sxx_out = den;
        if (rms_out) {
            double ss = 0;
            for (auto &sm : history_) {
                if (sm.excluded || sm.t < now - window_s) continue;
                const SegMean* m = mean_of(sm.seg);
                if (!m) continue;
                const double r = sm.q - (m->mq + slope * (sm.t - m->mt));
                ss += r * r;
            }
            *rms_out = n ? std::sqrt(ss / n) : 0;
        }
        return slope;
    }
    double fit_slope() const {
        double rms = 0, sxx = 0; unsigned n = 0;
        const double now = history_.empty() ? 0 : history_.back().t;
        return fit_slope_window(now, 1e18, &rms, &sxx, &n);
    }
    double clamp_trim(double v) const { return std::clamp(v, -c_.max_trim_ppm, c_.max_trim_ppm); }

    Config c_;
    double trim_, base_;
    bool have_ = false, estimated_ = false;
    std::atomic<bool> beam_race_{false};
    double last_t_ = 0, last_slack_ = 0, phase_ = 0, integral_ = 0;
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
    unsigned jump_count_ = 0, late_segment_count_ = 0;
    InnovSample last_innov_{};
    unsigned target_delta_count_ = 0;
    double last_target_delta_us_ = 0;
    double last_jump_innov_us_ = 0, jump_correction_us_ = 0;
    bool relink_check_ = false; unsigned relink_far_streak_ = 0;
    double last_track_update_t_ = -1e18; unsigned base_updates_ = 0;
    unsigned capture_base_updates_ = 0;
    MedianFitLog median_fit_log_{};
    const char* capture_veto_ = "none";
    unsigned capture_veto_count_ = 0;
    bool pulse_active_ = false;  // fast slew until deviation near target
    bool pulse_cancelled_ = false;
    double prev_trim_ppm_ = 0, prev_drift_ppm_ = 0;
    unsigned pulse_cleared_count_ = 0;
    // Run98 consolidated candidate + level/servo state.
    struct OffsetCandidate {
        CandidateState state = CandidateState::Idle;
        double offset_us = 0;
        unsigned evidence = 0;
        double since_t = 0;
        bool settled_prior = false;
        bool segment_tagged = false;
        bool counted = false;
    };
    OffsetCandidate cand_;
    CandidateInfo last_candidate_{};
    StepDisposition last_disposition_ = StepDisposition::None;
    unsigned candidate_fire_count_ = 0, candidate_cancel_count_ = 0;
    unsigned seg_id_ = 0;
    double last_segment_step_t_ = 0, last_segment_fire_t_ = 0;
    unsigned level_streak_ = 0;
    bool level_armed_ = true;
    // Level-origin of the running pulse, tracked separately
    // from pulse_reason_: a jump extension upgrades the reason
    // but must not lose the completion/cancel re-arm, and an
    // event cancel must not be undone by servo completion.
    bool level_rearm_pending_ = false;
    double level_inhibit_until_t_ = -1e18;
    // Run104 L8 known-step credit + L24 latched deadline.
    double step_credit_us_ = 0;
    double step_credit_until_t_ = -1e18;
    double pending_explained_us_ = 0;
    double explained_total_us_ = 0;
    double off_deadline_latched_s_ = 0;
    unsigned level_trigger_count_ = 0;
    std::deque<double> level_trigger_times_;
    PulseReason pulse_reason_ = PulseReason::None;
    double pulse_start_t_ = -1, pulse_peak_dev_ = 0;
    double pulse_excess_ = 0, pulse_correction0_ = 0;
    double pulse_err_at_fire_ = 0, pulse_innov_at_fire_ = 0;
    double pulse_base_start_ = 0;
    unsigned pulse_done_count_ = 0, pulse_cancel_count_ = 0;
    PulseStats last_pulse_{}, last_cancel_{};
    double last_servo_t_ = -1;
    double applied_trim_integral_ = 0, applied_dev_integral_ = 0;
    double applied_dt_ = 0, applied_dev_avg_last_ = 0;
    double last_note_t_ = 0, last_note_ppm_ = 0;
    bool have_note_ = false;
    bool transition_exclude_ = false;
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
