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
    // Fast Settle cell (DISPLAY > ADVANCED > Fast Settle):
    // Standard and Fast are today's presets exactly. Sched
    // (run 74, gated, default Standard) is gain-scheduled
    // ACQUISITION only - scheduled gain, delay-compensated
    // braking drift, exponential slew, precision-weighted
    // base prior - over Standard tracking bit-for-bit once
    // settled. CURRENT estimator only; LSQ-4S actuating is
    // bench-only and the state machine is inert under it.
    enum class SettleMode { Standard = 0, Fast = 1, Sched = 2 };
    enum class AcqState { Track = 0, Acquire = 1 };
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
    ClockLock(Config c, double trim_ppm) : c_(c), trim_(clamp_trim(trim_ppm)), base_(trim_), shadow_base_ppm_(trim_) {}
    // beam_race_ is atomic (set from the menu thread, read on the screen
    // thread): an explicit copy, since an atomic member deletes the
    // implicit one. Copying carries the mode with it; the screen's start
    // reset preserves it separately (clock_lock_start).
    ClockLock(const ClockLock& o)
        : c_(o.c_), trim_(o.trim_), base_(o.base_), have_(o.have_), estimated_(o.estimated_),
          last_t_(o.last_t_), last_slack_(o.last_slack_), phase_(o.phase_), integral_(o.integral_),
          escape_dir_(o.escape_dir_), updates_(o.updates_), history_(o.history_), event_(o.event_), clamp_s_(o.clamp_s_), off_target_s_(o.off_target_s_), suppress_s_(o.suppress_s_), diverged_(o.diverged_), drift_ppm_(o.drift_ppm_), fit_clamp_hits_(o.fit_clamp_hits_), base_clamp_hits_(o.base_clamp_hits_), drift_cap_hits_(o.drift_cap_hits_), lsq_(o.lsq_), lsq_event_(o.lsq_event_), lsq_zero_cap_(o.lsq_zero_cap_), lsq_unqualified_(o.lsq_unqualified_), lsq_event_resets_(o.lsq_event_resets_), lsq_watchdog_resets_(o.lsq_watchdog_resets_), lsq_rate_gated_s_(o.lsq_rate_gated_s_), lsq_prior_valid_(o.lsq_prior_valid_), lsq_prior_ppm_(o.lsq_prior_ppm_), lsq_prior_ready_us_(o.lsq_prior_ready_us_), lsq_event_carries_(o.lsq_event_carries_), lsq_prior_s_(o.lsq_prior_s_), lsq_judged_s_(o.lsq_judged_s_), lsq_valid_s_(o.lsq_valid_s_), lsq_settled_s_(o.lsq_settled_s_), lsq_ever_settled_(o.lsq_ever_settled_), lsq_duty_judged_s_(o.lsq_duty_judged_s_), lsq_duty_settled_s_(o.lsq_duty_settled_s_), lsq_since_event_s_(o.lsq_since_event_s_), lsq_await_valid_(o.lsq_await_valid_), lsq_await_settled_(o.lsq_await_settled_), lsq_last_ev_valid_s_(o.lsq_last_ev_valid_s_), lsq_last_ev_settle_s_(o.lsq_last_ev_settle_s_), lsq_max_ev_valid_s_(o.lsq_max_ev_valid_s_), lsq_max_ev_settle_s_(o.lsq_max_ev_settle_s_), last_watchdog_(o.last_watchdog_), last_watchdog_err_us_(o.last_watchdog_err_us_), last_watchdog_drift_ppm_(o.last_watchdog_drift_ppm_), last_watchdog_deadline_s_(o.last_watchdog_deadline_s_), last_watchdog_count_s_(o.last_watchdog_count_s_), settle_state_(o.settle_state_), last_mode_seen_(o.last_mode_seen_), last_err_us_(o.last_err_us_), have_err_(o.have_err_), err_ema_us_(o.err_ema_us_), err_ema_valid_(o.err_ema_valid_), far_streak_(o.far_streak_), settle_streak_(o.settle_streak_), acq_qualified_s_(o.acq_qualified_s_), last_acq_s_(o.last_acq_s_), overshoot_us_(o.overshoot_us_), acq_err_sign_(o.acq_err_sign_), reacquire_count_(o.reacquire_count_), settle_events_(o.settle_events_), prior_ppm_(o.prior_ppm_), prior_sigma_ppm_(o.prior_sigma_ppm_), prior_valid_(o.prior_valid_), prior_released_(o.prior_released_), prior_released_count_(o.prior_released_count_), stale_prior_streak_(o.stale_prior_streak_), acq_trap_count_(o.acq_trap_count_), acq_giveup_(o.acq_giveup_), base_move_ppm_(o.base_move_ppm_), shadow_base_ppm_(o.shadow_base_ppm_), shadow_estimated_(o.shadow_estimated_), shadow_drift_ppm_(o.shadow_drift_ppm_), fitmed_ema_us_(o.fitmed_ema_us_), fitmed_ema_valid_(o.fitmed_ema_valid_) {
        beam_race_.store(o.beam_race_.load());
        estimator_.store(o.estimator_.load());
        settle_mode_.store(o.settle_mode_.load());
        pending_target_step_us_.store(o.pending_target_step_us_.load());
        reacquire_requested_.store(o.reacquire_requested_.load());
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
        event_ = o.event_; clamp_s_ = o.clamp_s_; off_target_s_ = o.off_target_s_; suppress_s_ = o.suppress_s_; diverged_ = o.diverged_;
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
        settle_mode_.store(o.settle_mode_.load());
        pending_target_step_us_.store(o.pending_target_step_us_.load());
        reacquire_requested_.store(o.reacquire_requested_.load());
        settle_state_ = o.settle_state_; last_mode_seen_ = o.last_mode_seen_;
        last_err_us_ = o.last_err_us_; have_err_ = o.have_err_;
        err_ema_us_ = o.err_ema_us_; err_ema_valid_ = o.err_ema_valid_;
        far_streak_ = o.far_streak_; settle_streak_ = o.settle_streak_;
        acq_qualified_s_ = o.acq_qualified_s_; last_acq_s_ = o.last_acq_s_;
        overshoot_us_ = o.overshoot_us_; acq_err_sign_ = o.acq_err_sign_;
        reacquire_count_ = o.reacquire_count_; settle_events_ = o.settle_events_;
        prior_ppm_ = o.prior_ppm_; prior_sigma_ppm_ = o.prior_sigma_ppm_;
        prior_valid_ = o.prior_valid_; prior_released_ = o.prior_released_;
        prior_released_count_ = o.prior_released_count_;
        stale_prior_streak_ = o.stale_prior_streak_;
        acq_trap_count_ = o.acq_trap_count_; acq_giveup_ = o.acq_giveup_;
        base_move_ppm_ = o.base_move_ppm_;
        shadow_base_ppm_ = o.shadow_base_ppm_;
        shadow_estimated_ = o.shadow_estimated_;
        shadow_drift_ppm_ = o.shadow_drift_ppm_;
        fitmed_ema_us_ = o.fitmed_ema_us_; fitmed_ema_valid_ = o.fitmed_ema_valid_;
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
            if (std::fabs(d) > 4000) {
                history_.clear();
                if (sched() && estimated_) seed_prior(base_, 40);
            }
        } else {
            phase_ = slack_us;
            integral_ = 0;
            have_ = true;
        }
        last_t_ = t;
        last_slack_ = slack_us;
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
        // Run 79 reliability: suppression (Phase != 0 / camlock
        // acquiring) is bounded. Indefinite suppression hid a
        // pinned slack for whole flights; after 60 suppressed
        // far-off seconds the watchdog judges again. A sane
        // second or lifting suppression re-arms the budget.
        if (estimated_ && suppress_off_target && std::fabs(wd_err) > 3000)
            ++suppress_s_; else suppress_s_ = 0;
        const bool suppress_eff = suppress_off_target && suppress_s_ <= 60;
        if (estimated_ && !suppress_eff && std::fabs(wd_err) > 3000)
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
            // Run 78: clamp(trim) is not a base estimate when
            // trim itself is base(clamped)+drift - it reseeds
            // the trap the watchdog just fired on (flight:
            // trim -630, base reset to -300, prior -300,
            // re-pinned, diverged again ~40 s later). SCHED
            // reseeds from the LSQ shadow base (timestamp
            // rate, independent of the median) when it has
            // one; seed_prior floors sigma at the clamp.
            base_ = (sched() && shadow_estimated_)
                ? std::clamp(shadow_base_ppm_, -300.0, 300.0)
                : std::clamp(trim_, -300.0, 300.0);
            if (sched()) { seed_prior(base_, 150); enter_acquire(); }
            clamp_s_ = off_target_s_ = suppress_s_ = 0;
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
        if (!qualified) return trim_;  // timers hold (SCHED too)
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
                        enter_acquire();
                    else settle_state_ = AcqState::Track;
                }
            }
            const double step = pending_target_step_us_.exchange(0);
            const bool reacquire = reacquire_requested_.exchange(false);
            if (sched() && (std::fabs(step) > 1000 || reacquire) &&
                settle_state_ == AcqState::Track) {
                ++reacquire_count_;
                enter_acquire();
            }
        }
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
        // SCHED keeps 30 s of medians for the acquisition fit;
        // every other cell pops at today's 5 s exactly.
        const double keep_s = sched() ? 30.0 : c_.window_s;
        while (!history_.empty() && t - history_.front().t > keep_s) history_.pop_front();
        base_move_ppm_ = 0;
        if (sched() && settle_state_ == AcqState::Acquire) {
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
                if (prior_valid_ && !prior_released_ && sigma < 25 &&
                    std::fabs(fit - prior_ppm_) > 80) {
                    if (++stale_prior_streak_ >= 5) {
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
                base_ += std::clamp(combined - base_, -25.0, 25.0);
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
            const double raw_fit = sched()
                ? -fit_slope_window(t, c_.window_s, nullptr, nullptr, nullptr)
                : -fit_slope();
            if (raw_fit > 300.0 || raw_fit < -300.0) ++fit_clamp_hits_;
            const double fit = std::clamp(raw_fit, -300.0, 300.0);
            const double before = base_;
            if (!estimated_) {
                base_ = trim_ + std::clamp(0.25 * (fit - trim_), -100.0, 100.0);
            } else {
                base_ += std::clamp(0.05 * (fit - base_), -10.0, 10.0);
            }
            if (base_ > 300.0 || base_ < -300.0) ++base_clamp_hits_;
            base_ = std::clamp(base_, -300.0, 300.0);
            base_move_ppm_ = std::fabs(base_ - before);
            estimated_ = true;
        }
        }  // Current estimator fit
        // LSQ shadow would-be actuation (run 74, CURRENT only,
        // log-only): shadow base updated with run-72 authority
        // when the rate gate is open, shadow drift from fitted
        // slack clamped median+-600 us as actuating does, and
        // the fitmed |delta| EMA. Open-loop by construction -
        // judge rate agreement and fitmed, not shadow err.
        // Pure arithmetic: it cannot move trim (golden test).
        if (estimator_.load() == Estimator::Current) {
            if (fitted_slack_us >= 0) {
                const double d = std::fabs(fitted_slack_us - slack_us);
                fitmed_ema_us_ = fitmed_ema_valid_
                    ? fitmed_ema_us_ + 0.1 * (d - fitmed_ema_us_) : d;
                fitmed_ema_valid_ = true;
                const double fslack = std::clamp(fitted_slack_us,
                                                 slack_us - 600, slack_us + 600);
                const double serr = target_us() - fslack;
                const double sroom =
                    std::sqrt(2 * c_.slew_ppm_per_s.load() * std::fabs(serr)) * 0.7;
                shadow_drift_ppm_ = std::copysign(
                    std::min({c_.max_drift_ppm.load(), sroom,
                              c_.gain_per_s.load() * std::fabs(serr)}), serr);
            }
            const auto& sfit = lsq_.fit();
            if (lsq_.valid_at(uint64_t(t * 1e6)) &&
                LsqEstimator::rate_gate_open(sfit)) {
                const double want = std::clamp(sfit.rate_ppm, -300.0, 300.0);
                const double w = LsqEstimator::rate_blend_weight(sfit);
                const double cap = shadow_estimated_ ? 10.0 : 50.0;
                shadow_base_ppm_ += std::clamp(w * (want - shadow_base_ppm_),
                                               -cap, cap);
                shadow_base_ppm_ = std::clamp(shadow_base_ppm_, -300.0, 300.0);
                shadow_estimated_ = true;
            }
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
        // SCHED state machine (run 74, CURRENT only): judged
        // on the raw err, not the escape-forced one. Exit to
        // TRACK needs 5 consecutive qualified seconds with
        // |err| <= 500 us AND |drift| <= 25 ppm AND base
        // movement <= 2 ppm/s - err small with drift large
        // means base is still wrong and tracking gain would
        // let err walk back out. Re-enter only on |err| >
        // 2.5 ms for 3 consecutive qualified seconds, so one
        // jitter second or a degrade flap never re-enters.
        // Escape seconds never count toward settle.
        const double raw_err = target_us() - slack_us;
        const bool escaping = slack_us < edge || slack_us > refresh_us - edge;
        const bool sched_acquire = sched() &&
            estimator_.load() == Estimator::Current;
        if (sched_acquire) {
            err_ema_us_ = err_ema_valid_
                ? err_ema_us_ + 0.3 * (raw_err - err_ema_us_) : raw_err;
            err_ema_valid_ = true;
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
                // release the prior, reseed base from the
                // LSQ shadow rate, clear the median history,
                // restart ACQUIRE. Second trap: give up
                // acquisition to Standard tracking - drift
                // falls to gain*err (~50 ppm) and trim calms
                // instead of holding -600 against a median
                // that cannot see phase. A later far-err
                // re-acquire starts the count over only via
                // reset/seed; settle to TRACK clears it.
                if (acq_qualified_s_ > 35 &&
                    std::fabs(err_ema_us_) > 1500) {
                    ++acq_trap_count_;
                    if (acq_trap_count_ == 1) {
                        if (shadow_estimated_)
                            base_ = std::clamp(shadow_base_ppm_,
                                               -300.0, 300.0);
                        seed_prior(base_, 150);
                        prior_released_ = true;
                        ++prior_released_count_;
                        history_.clear();
                        enter_acquire();
                    } else {
                        settle_state_ = AcqState::Track;
                        acq_giveup_ = true;
                        settle_streak_ = far_streak_ = 0;
                    }
                }
                if (!escaping) {
                    if (acq_err_sign_ == 0 && std::fabs(raw_err) > 500)
                        acq_err_sign_ = raw_err > 0 ? 1 : -1;
                    if (acq_err_sign_ != 0)
                        overshoot_us_ = std::max(
                            overshoot_us_, -acq_err_sign_ * raw_err);
                }
                if (!escaping && std::fabs(raw_err) <= 500 &&
                    std::fabs(drift_ppm_) <= 25 && base_move_ppm_ <= 2) {
                    if (++settle_streak_ >= 5) {
                        settle_state_ = AcqState::Track;
                        acq_trap_count_ = 0;
                        last_acq_s_ = int(acq_qualified_s_);
                        ++settle_events_;
                        settle_streak_ = far_streak_ = 0;
                    }
                } else settle_streak_ = 0;
            } else {
                if (std::fabs(raw_err) <= 1500) acq_giveup_ = false;
                if (!acq_giveup_ && std::fabs(raw_err) > 2500) {
                    if (++far_streak_ >= 3) {
                        ++reacquire_count_;
                        enter_acquire();
                    }
                } else far_streak_ = 0;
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
            const double err_use = escaping
                ? escape_dir_ * std::min(std::fabs(raw_err), refresh_us * 0.5)
                : raw_err;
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
    unsigned reacquire_count() const { return reacquire_count_; }
    unsigned settle_events() const { return settle_events_; }
    bool prior_valid() const { return prior_valid_; }
    double prior_ppm() const { return prior_ppm_; }
    double prior_sigma_ppm() const { return prior_sigma_ppm_; }
    bool prior_released() const { return prior_released_; }
    unsigned prior_released_count() const { return prior_released_count_; }
    unsigned acq_trap_count() const { return acq_trap_count_; }
    // LSQ shadow would-be actuation (log-only, CURRENT).
    double lsq_shadow_base_ppm() const { return shadow_base_ppm_; }
    double lsq_shadow_drift_ppm() const { return shadow_drift_ppm_; }
    double fitmed_ema_us() const {
        return fitmed_ema_valid_ ? fitmed_ema_us_ : -1;
    }
    // A known target step (Phase Target dial, slack-target
    // flip), from the menu thread: >1 ms re-enters ACQUIRE
    // at the next qualified second under SCHED.
    void note_target_step(double step_us) {
        double cur = pending_target_step_us_.load();
        while (std::fabs(step_us) > std::fabs(cur) &&
               !pending_target_step_us_.compare_exchange_weak(cur, step_us)) {
        }
    }
    // Phase AUTO setpoint steps are slew-limited (<=0.5 ms), under
    // the >1 ms target-step re-acquire bar above, but they are
    // known deliberate steps: without ACQUIRE, Standard tracking
    // gain would take ~50 s to slew 0.5 ms and the outer loop
    // would judge the slew, not the setpoint. It freezes in
    // ACQUIRE, so this cannot fight the inner loop.
    // Screen thread (the AUTO tick) or menu thread; consumed at
    // the next qualified second. No-op outside SCHED TRACK.
    void request_reacquire() { reacquire_requested_.store(true); }
    // Pipeline config change (run 82): geometry/span stepped.
    // Median history straddles two populations - clear it; SCHED
    // re-acquires from the kept base/prior (crystal unchanged).
    // Called on the screen thread from the tick.
    void note_config_change() {
        history_.clear();
        err_ema_valid_ = false;
        if (sched()) enter_acquire();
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
    // prior, never marked estimated, never seeds shadow,
    // and a tight fit releases it like any prior.
    static constexpr double kBaselineRatePpm = -210;
    static constexpr double kBaselineSigmaPpm = 60;
    void seed_baseline_rate() {
        base_ = trim_ = kBaselineRatePpm;
        estimated_ = false;
        seed_prior(base_, kBaselineSigmaPpm);
        shadow_base_ppm_ = base_;
        shadow_estimated_ = false;
        enter_acquire();
    }
    void seed_saved_rate(double ppm) {
        base_ = trim_ = clamp_trim(ppm);
        // Run 79: a saved rate at the clamp is censored/poisoned
        // evidence, not a known crystal. Keep it only as a weak
        // prior; do not mark estimated or seed the shadow.
        const bool trusted = std::fabs(ppm) < 290;
        estimated_ = true;  // caller vetted; prior/shadow distrust clamp
        seed_prior(base_, trusted ? 30 : 150);
        shadow_base_ppm_ = base_;
        shadow_estimated_ = trusted;
        enter_acquire();
    }
    bool rate_trusted_for_save() const {
        return estimated_ && std::fabs(base_) < 290;
    }
    // Camera-Lock resume / rearm under SCHED: keep the
    // estimated base as the prior (sigma 40) instead of
    // reset() throwing it away exactly when phase is
    // disturbed. History/escape/watchdog clear as reset;
    // trim, base and the LSQ shadow survive.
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
            shadow_estimated_ = false;
            seed_prior(base_, 150);
        } else seed_prior(base_, 40);
        enter_acquire();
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
        acq_trap_count_ = 0; acq_giveup_ = false;
        // SCHED: cold prior = trim (sigma 150), enter ACQUIRE.
        // Inert in other cells.
        seed_prior(std::clamp(trim_, -300.0, 300.0), 150);
        enter_acquire();
        have_err_ = false;
        err_ema_valid_ = false;
        shadow_base_ppm_ = base_;
        shadow_estimated_ = false;
        shadow_drift_ppm_ = 0;
        have_ = false;
        estimated_ = false;
        escape_dir_ = 0;
        clamp_s_ = off_target_s_ = suppress_s_ = 0;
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
        const bool trusted = std::fabs(ppm) < 290;
        estimated_ = true;
        seed_prior(base_, trusted ? 30 : 150);
        shadow_base_ppm_ = base_;
        shadow_estimated_ = trusted;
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
    void set_estimator(Estimator m) { estimator_.store(m); } // run83: screen/ascent clamp to Current; Lsq4 internal test/shadow only, unreachable from menu/startup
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
        if (sched() && estimated_) seed_prior(base_, 40);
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
    void enter_acquire() {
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
    // SCHED acquisition state (run 74). settle_mode_ and
    // pending_target_step_us_ are written from the menu
    // thread; everything else is screen-thread only.
    std::atomic<SettleMode> settle_mode_{SettleMode::Standard};
    std::atomic<double> pending_target_step_us_{0};
    std::atomic<bool> reacquire_requested_{false};
    AcqState settle_state_ = AcqState::Track;
    SettleMode last_mode_seen_ = SettleMode::Standard;
    double last_err_us_ = 0; bool have_err_ = false;
    double err_ema_us_ = 0; bool err_ema_valid_ = false;
    unsigned far_streak_ = 0, settle_streak_ = 0;
    unsigned acq_qualified_s_ = 0;
    int last_acq_s_ = -1;
    double overshoot_us_ = 0; int acq_err_sign_ = 0;
    unsigned reacquire_count_ = 0, settle_events_ = 0;
    double prior_ppm_ = 0, prior_sigma_ppm_ = 150;
    bool prior_valid_ = false, prior_released_ = false;
    unsigned prior_released_count_ = 0, stale_prior_streak_ = 0;
    unsigned acq_trap_count_ = 0; bool acq_giveup_ = false;
    double base_move_ppm_ = 0;
    double shadow_base_ppm_ = 0; bool shadow_estimated_ = false;
    double shadow_drift_ppm_ = 0;
    double fitmed_ema_us_ = 0; bool fitmed_ema_valid_ = false;
    Watchdog last_watchdog_ = Watchdog::None;
    double last_watchdog_err_us_ = 0, last_watchdog_drift_ppm_ = 0;
    double last_watchdog_deadline_s_ = 0;
    unsigned last_watchdog_count_s_ = 0;
};

}  // namespace display
