#pragma once
// Link Fallback (VIDEO > Link Fallback): the ground-computed signal score and
// the R0-R2 rung ladder, as a pure state machine so the score math and
// the switching rules are host-tested without a radio
// (tools/test/link_fallback_test.cpp), like display/tear_fallback.hpp.
// Design: fpv-latency-research round8 design history (pre-rename).
//
// The score is loss-first: resent blocks per known frame and stalled
// frames per known frame dominate (they are what latency actually
// pays), the FEC error ratio corroborates, and the SNR margin to the
// current MCS row's down-threshold only predicts - its term alone can
// never cross a rung threshold, so a thin margin with clean delivery
// does not down-step, and interference (high SNR, high loss) still
// does. Two timescales: a fast score over the last ~200 ms of counter
// deltas drives down-steps (a fade must move the ladder before the
// ring fills; R2 needs 3 confirming windows and any rung change
// inhibits the next for 5 s, run 34); a 3 s EWMA drives up-steps,
// one rung per dwell, with the dwell doubling after an up-step
// that fails within 15 s.
//
// Rungs (steps 1-2 of the design; R3/R4 are later batches):
//   R0 Full:   share 50%, resend cap 2/off 4, Ring Cap 8 ms, focus
//              QP off.
//   R1 Cruise: share 42%, cap 3/off 4, Ring Cap 8 ms, focus QP on.
//   R2 Weak:   share 36%, cap 4/off 2, Ring Cap 8 ms, focus QP on,
//              MCS cap 6, Degraded Hold 5 s, and
//              width cap 20 MHz only as R2b (run 37, below).
// Partial-picture concealment is design step 3 and is NOT here.
//
// Modes: OFF is today's behaviour exactly - the caller does not tick
// the machine, send the rung, or touch any cap. AUTO runs the ladder.
// LOCK R0 locks R0 whatever the score says (the pilot accepts breakup);
// the score still logs. AUTO starts at R0 (max quality, run 107) on
// set-mode and link-up and down-steps on proof: the first
// kUpDwellMs are exempt from the rung-change inhibit for down-steps
// only, so a weak start descends R0->R1->R2 without the inhibit
// stranding it at R1 (monotonic descent - no up-step is possible
// inside the window after a down-step, the dwell sees to that; a
// gradual fade wanting R1 at +100 ms and R2 at +400 ms reaches R2
// at +600 ms, not +5100 ms). A short resend burst at good margin
// (>= kGoodMarginDb, where the score's margin term is already zero)
// is ignored: a burst-classified down-step holds while the
// consecutive want>rung evidence count is <= kR2ConfirmTicks, so a
// 1-sample burst (2 want ticks with the fast-window echo) and a
// 2-sample burst (3 want ticks) never step, while sustained resend
// steps on the 4th want tick. Poor margin, stalls, FEC-driven and
// margin-floor wants are never burst-gated. A score signal that
// goes absent while linked is NOT evidence of a bad link: hold the
// rung, and if absence persists move toward R1 from either side -
// releasing R2's width/MCS caps on a possibly clean link, never
// blind-upshifting to R0. Bogus corroborators (fec ~100%, snr 0)
// are absent inputs, excluded from the score.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string_view>

namespace link_fallback {

// Capability identity after the run108 rename. New air units advertise
// linkfallback=1 and also the pre-rename race=1 token, so old ground
// still actuates them; new ground accepts either token, so it still
// actuates run104/run107 air. The legacy token is a reserved
// compatibility alias only, never a product/menu/log name.
inline bool capability_advertised(std::string_view key, std::string_view value) {
    return value == "1" && (key == "linkfallback" || key == "race");
}

enum class Mode { Off = 0, Auto = 1, LockR0 = 2 };

// What a rung actuates. share_permille is of the MCS-table throughput
// (the air unit derates it at MCS -1/-2, never raises above today);
// mcs_cap -1 and width_cap_mhz 0 mean no link-fallback cap. (Link Fallback slack
// raise deleted run98: 4 ms under constant 6 ms base was dead;
// at run101 4 ms base it would equal base, still dead.)
struct Actuation {
    int share_permille;
    int ring_cap_ms;
    int retx_cap_frames;
    int retx_off_frames;
    bool focus_qp;
    int mcs_cap;
    int width_cap_mhz;
    int degraded_hold_s;
};
inline constexpr Actuation kRungs[3] = {
    {500, 8, 2, 4, false, -1, 0, 30},     // R0 Full
    {420, 8, 3, 4, true, -1, 0, 30},   // R1 Cruise
    {360, 8, 4, 2, true, 6, 20, 5},    // R2 Weak
};

// Down-step thresholds on the fast score, up-step thresholds on the
// slow score (hysteresis 10 points, design section 4).
inline constexpr double kDownToR1 = 15.0;
inline constexpr double kDownToR2 = 35.0;
inline constexpr double kUpToR0 = 5.0;
inline constexpr double kUpToR1 = 25.0;
// A stall rate above this is R2 whatever the weighted score says.
inline constexpr double kStallR2 = 0.02;
// Up-step dwell: at least this between up-steps, doubling after a
// failed up-step, capped. Down-steps skip allowed; R2 confirms
// over kR2ConfirmTicks windows (run 34).
inline constexpr uint64_t kUpDwellMs = 10000;
inline constexpr uint64_t kUpDwellMaxMs = 60000;
inline constexpr uint64_t kUpFailWindowMs = 15000;
// R2 down-step confirmation (run 34): want==R2 must hold this
// many consecutive 100 ms windows before the ladder steps to
// R2. R2 actuates width/MCS caps that re-form the link and
// disturb phase; a single 200 ms fast window crossing on a
// transient (range excursion, interference burst) must not
// pay that. 3 windows = 300 ms sustained collapse, still well
// inside ring-fill time. While confirming from R0 the ladder
// holds (stepping to R1 first would start the rung-change
// inhibit and block the confirmed R2 for 5 s).
inline constexpr unsigned kR2ConfirmTicks = 3;
// Rung-change inhibit (run 34): no tick-driven rung change
// within this long of the last one. Every transition shifts
// arrival phase and the estimator re-settles around it;
// churn at a range boundary was costing more than the caps
// saved. Confirmation still counts during the inhibit, so a
// sustained fade steps the moment it lifts. Mode/link-up
// changes are not inhibited (they set the clock). Run 107:
// down-steps (margin floor included) inside the initial
// kUpDwellMs after an AUTO set-mode/link-up are exempt -
// R0 start must be able to descend on proof - but last_change
// still updates, and up-steps / the score-absent release are
// never exempt.
inline constexpr uint64_t kRungChangeInhibitMs = 5000;
// Score absent this long while linked: hold, absent is not bad.
inline constexpr uint64_t kScoreAbsentMs = 1000;
// Absence this long: move toward R1 (release R2 caps / leave blind R0).
inline constexpr uint64_t kScoreAbsentReleaseMs = 5000;
// R2b width gate (run 37, round9 Link Fallback audits; clock re-based
// run 107): width 40->20 MHz re-forms the link and roughly
// halves the share target again, so it is a separate substate
// of R2, not part of the rung step. Share/MCS/retx actuate on
// the confirmed R2 step (R2a); width (R2b) applies at entry +
// kR2bSustainMs: r2_bad_since is set on entering R2 from below
// (the down-step to R2), already-R2 sustained delivery want==R2
// keeps it, and want!=R2 or a margin-only want resets it.
// Never width from the start alone - AUTO starts R0 and only a
// proven descent earns R2, let alone R2b; a margin-only R2
// never earns width (the gate is delivery still bad, width
// re-forms the link). Release stays on the up-step out of R2.
// 2.5 s is a starting point for bench tuning, not a measured
// optimum: the range walk's width-transition count vs margin
// is the measurement.
inline constexpr uint64_t kR2bSustainMs = 2500;
// Up-step stall gate (run 37): stalls counted over the last
// kStallWindowTicks samples (1 s), replacing stall_rate_ == 0
// on the 200 ms fast window. One stall quantizes to ~8% of
// that window, and periodic stalls with period <200 ms never
// leave a clean window - stuck at R2 on the way back in even
// with slow score under the gate. A 1 s count keeps the
// average-rate protection (tighter to R0, where slow <5
// already bounds it) without the periodicity trap.
inline constexpr unsigned kStallWindowTicks = 10;
inline constexpr unsigned kUpStallMaxToR1 = 2;
inline constexpr unsigned kUpStallMaxToR0 = 1;
// Dwell decay (run 37): the doubled dwell had no decay, so one
// bad minute ratcheted recovery to 60 s/rung for the rest of
// the flight. Halve it after this long with no failed up-step,
// floor kUpDwellMs; failures at a live boundary keep refreshing
// the timer, so anti-flap behaviour there is unchanged.
inline constexpr uint64_t kDwellDecayMs = 30000;
// Link Fallback margin floor (run 102, per-band sustain fixed
// after): margin under kMarginR1Db sustained kMarginSustainMs
// floors the ladder at R1, under kMarginR2Db sustained its OWN
// kMarginSustainMs floors at R2 - crossing 1.9 -> 0.4 dB earns
// only the R1 floor until the <0.5 dB band has itself sustained.
// The R1 timer runs through the R2 band (<0.5 is also <2);
// leaving the R2 band (0.5..2 dB) clears only the R2 timer.
// Recovery (>= kMarginR1Db) and invalid margin both clear both
// timers and the floor: invalid is absent evidence, not low
// margin, and a stale floor must not block up-steps. A valid
// margin floors even when the delivery sample is invalid (no
// resend map): absent score is not bad score and is untouched.
inline constexpr double kMarginR1Db = 2.0;
inline constexpr double kMarginR2Db = 0.5;
inline constexpr uint64_t kMarginSustainMs = 2000;
// Good margin (run 107): at/above this the score's margin term
// is zero - the existing margin-term-zero scale, reused as the
// burst gate's good-margin bar so the two cannot drift apart.
// A valid margin at/above the 90 sentinel range is unknown-row
// bogus, never good (the caller also withholds margin_valid
// there; the ladder check is defence in depth).
inline constexpr double kGoodMarginDb = 6.0;

// One 100 ms sample of the ground's counters. Deltas since the last
// sample; fec_error is the held LDPC error ratio (0..1, updated at
// 500 ms); margin_db is SNR minus the current MCS row's down
// threshold, or a large value when unknown (no predictive term).
struct Sample {
    bool valid = false;         // counters read and advancing
    uint32_t d_resent = 0;      // blocks sent again
    uint32_t d_known = 0;       // frames the resend map knows
    uint32_t d_stall = 0;       // frames nothing confirmed
    double fec_error = 0;       // 0..1
    double margin_db = 99;      // predictive only
    bool fec_valid = true;      // false: absent/bogus, term excluded
    bool margin_valid = true;   // false: absent/bogus, term excluded
};

// The weighted score of one window, 0 clean .. 100 collapse. Loss and
// stall dominate; FEC corroborates (3-8% is normal, so its term only
// starts above 3%); margin predicts (full term at/below 0 dB, none at
// 6 dB or more) and is capped well under the R1 threshold.
inline double score_window(double resent_per_known, double stall_per_known,
                           double fec_error, double margin_db) {
    const double loss = 55.0 * std::min(1.0, resent_per_known / 0.25);
    const double stall = 35.0 * std::min(1.0, stall_per_known / 0.05);
    const double fec = 10.0 * std::min(1.0, std::max(0.0, fec_error - 0.03) / 0.07);
    const double margin = 10.0 * std::min(1.0, std::max(0.0, (kGoodMarginDb - margin_db) / kGoodMarginDb));
    return std::min(100.0, loss + stall + fec + margin);
}

class Ladder {
  public:
    struct Event {
        bool changed = false;
        int from = -1, to = -1;
        const char* why = "";
        bool width_changed = false;  // R2b cap applied/released (run 37)
        // Burst episode end (run 107): set on the tick an episode
        // that started at the first burst-held tick ends - on
        // evidence want<=rung (ignored), on the down-step (not
        // ignored), or on score-absent (not counted, ignored
        // false). Reset aborts an episode with no event. Fields
        // survive the Event being overwritten by an up/down-step
        // on the same tick. ticks counts burst-held ticks; peaks
        // cover burst-classified ticks while the episode was
        // active; inhibited = a held tick was rung-change
        // inhibited (initial exemption not counting as inhibited).
        bool burst_ended = false;
        bool burst_ignored = false;
        unsigned burst_ticks = 0;
        double burst_peak_resent_rate = 0;
        double burst_peak_stall_rate = 0;
        double burst_min_margin_db = 99;
        int burst_peak_want = 0;
        bool burst_inhibited = false;
    };

    Mode mode() const { return mode_; }
    int rung() const { return mode_ == Mode::Off ? -1 : rung_; }
    double fast_score() const { return fast_; }
    double slow_score() const { return slow_; }
    bool score_valid() const { return have_score_; }
    double resent_rate() const { return resent_rate_; }
    unsigned r2_confirm() const { return r2_confirm_; }  // run 34 confirmation count
    unsigned down_confirm() const { return down_confirm_; }  // run 107 want>rung evidence count
    double stall_rate() const { return stall_rate_; }
    bool width_capped() const { return width_capped_; }  // R2b (run 37)
    int margin_floor() const { return margin_floor_; }  // Link Fallback floor rung, 0 = none
    uint64_t dwell_ms() const { return dwell_ms_; }
    unsigned stall_count_1s() const {
        unsigned n = 0;
        for (unsigned i = 0; i < kStallWindowTicks; i++) n += stall_ring_[i];
        return n;
    }

    // Mode change (menu/startup). OFF clears to no rung (internal
    // rung stays 2, rung() reads -1); AUTO starts at R0 max
    // quality and down-steps on proof (run 107); LOCK R0 locks R0.
    Event set_mode(Mode mode, uint64_t now_ms) {
        Event e;
        if (mode == mode_) return e;
        e.changed = true;
        e.from = rung();
        mode_ = mode;
        const bool had_width = width_capped_;
        reset(now_ms);
        rung_ = mode == Mode::Off ? 2 : 0;
        if (mode == Mode::Auto) initial_until_ms_ = now_ms + kUpDwellMs;
        e.width_changed = had_width;
        e.to = rung();
        e.why = mode == Mode::Off ? "off" : mode == Mode::LockR0 ? "lock-r0" : "auto start";
        last_change_ms_ = now_ms;
        return e;
    }

    // The link (re)formed: AUTO restarts at R0 (changed only if
    // it was not already there), LOCK R0 stays locked, OFF untouched.
    Event link_up(uint64_t now_ms) {
        Event e;
        const bool had_width = width_capped_;
        const int old_rung = rung_;
        reset(now_ms);
        e.width_changed = had_width;
        if (mode_ == Mode::Auto) {
            initial_until_ms_ = now_ms + kUpDwellMs;
            rung_ = 0;
            if (old_rung != 0) {
                e.changed = true;
                e.from = old_rung;
                e.to = 0;
                e.why = "link up";
                last_change_ms_ = now_ms;
            }
        }
        return e;
    }

    // One 100 ms tick. linked: the radio link is up (width/profile
    // moves and down-steps wait for it; an outage holds the rung).
    Event tick(const Sample& s, bool linked, uint64_t now_ms) {
        Event e;
        if (mode_ == Mode::Off) return e;
        const bool fresh = s.valid && s.d_known > 0;  // fresh delivery tick
        if (fresh) {
            // Fast window: this sample plus the previous one (~200 ms).
            const double known = double(s.d_known + prev_known_);
            resent_rate_ = double(s.d_resent + prev_resent_) / known;
            stall_rate_ = double(s.d_stall + prev_stall_) / known;
            const double fec = s.fec_valid && s.fec_error < 0.99 ? s.fec_error : 0;
            const double margin = s.margin_valid ? s.margin_db : 99;
            fast_ = score_window(resent_rate_, stall_rate_, fec, margin);
            const double alpha = have_score_ ? 0.1 / 3.1 : 1.0;  // 3 s EWMA
            slow_ += alpha * (fast_ - slow_);
            have_score_ = true;
            last_valid_ms_ = now_ms;
            prev_resent_ = s.d_resent;
            prev_known_ = s.d_known;
            prev_stall_ = s.d_stall;
            stall_ring_[stall_ring_pos_] = s.d_stall;
            stall_ring_pos_ = (stall_ring_pos_ + 1) % kStallWindowTicks;
        } else {
            prev_resent_ = prev_known_ = prev_stall_ = 0;
        }
        if (mode_ == Mode::LockR0) return e;  // locked; score logs only
        if (!linked) return e;              // outage: hold, move nothing
        const bool inhibited =
            now_ms - last_change_ms_ < kRungChangeInhibitMs;
        // Dwell decay (run 37): halve a ratcheted dwell after
        // kDwellDecayMs with no failed up-step, floor kUpDwellMs.
        if (dwell_ms_ > kUpDwellMs && last_fail_ms_ &&
            now_ms - last_fail_ms_ >= kDwellDecayMs) {
            dwell_ms_ = std::max(kUpDwellMs, dwell_ms_ / 2);
            last_fail_ms_ = now_ms;  // next halving needs another quiet span
        }
        // Link Fallback margin floor: evaluated on valid margin
        // alone, before the score-absent path, so a margin-only
        // sample (delivery/resend map absent) can still floor
        // the ladder without touching fast/slow score. Recovery
        // or invalid margin clears timers + floor (see constants).
        update_margin(s, now_ms);
        const bool score_absent =
            !have_score_ || now_ms - last_valid_ms_ > kScoreAbsentMs;
        // Down-steps: skipping allowed, R2 confirmed over
        // kR2ConfirmTicks consecutive windows, any change
        // inhibited for kRungChangeInhibitMs after the last
        // (run 34), down-steps exempt inside the initial window
        // (run 107). Confirmation counts during the inhibit.
        // Absent score contributes no want of its own (absent
        // != bad); only the margin floor can down-step then.
        int want = score_absent ? margin_floor_
                 : fast_ >= kDownToR2 || stall_rate_ > kStallR2 ? 2
                 : fast_ >= kDownToR1 ? 1 : 0;
        margin_want_ = margin_floor_ > 0 &&
                       (score_absent || margin_floor_ > want);
        if (margin_floor_ > want) want = margin_floor_;
        // Confirm counts (run 107): evidence ticks only - a fresh
        // delivery tick or a margin_valid sample. A stale tick
        // (neither) neither increments nor resets, so stale ticks
        // cannot complete a confirm and a gap cannot erase one.
        // down_confirm counts consecutive want>rung evidence and
        // its credit transfers across burst reclassification
        // (margin crossing the good bar mid-confirm neither
        // resets nor double-counts); r2_confirm counts want==R2
        // evidence from below, margin-only floor ticks included.
        const bool evidence = fresh || s.margin_valid;
        if (evidence) {
            down_confirm_ = want > rung_ ? down_confirm_ + 1 : 0;
            r2_confirm_ = want == 2 && rung_ < 2 ? r2_confirm_ + 1 : 0;
        }
        // Burst classification (run 107), per fresh delivery tick:
        // the want is resend-loss-driven (loss term alone crosses
        // the R1 threshold), stalls are not forcing R2, no margin
        // floor is live, and margin is good. Anything else -
        // poor margin, stall burst, FEC-driven, margin floor -
        // steps exactly as before.
        const double loss_term = 55.0 * std::min(1.0, resent_rate_ / 0.25);
        const bool good_margin = s.margin_valid &&
                                 s.margin_db >= kGoodMarginDb &&
                                 s.margin_db < 90;
        const bool burst = fresh && !score_absent && want > rung_ &&
                           margin_floor_ == 0 && stall_rate_ <= kStallR2 &&
                           loss_term >= kDownToR1 && good_margin;
        const bool burst_hold = burst && down_confirm_ <= kR2ConfirmTicks;
        const bool initial_exempt = now_ms < initial_until_ms_;
        // Burst episode (run 107): starts at the first burst-held
        // tick. end_episode snapshots the fields into a pending
        // copy that finish() merges into whatever Event this tick
        // returns, so an up/down-step overwriting the Event on
        // the ending tick cannot lose them.
        Event burst_end;
        bool have_burst_end = false;
        auto end_episode = [&](bool ignored) {
            if (!burst_active_) return;
            burst_active_ = false;
            have_burst_end = true;
            burst_end.burst_ended = true;
            burst_end.burst_ignored = ignored;
            burst_end.burst_ticks = burst_ticks_;
            burst_end.burst_peak_resent_rate = burst_peak_resent_rate_;
            burst_end.burst_peak_stall_rate = burst_peak_stall_rate_;
            burst_end.burst_min_margin_db = burst_min_margin_db_;
            burst_end.burst_peak_want = burst_peak_want_;
            burst_end.burst_inhibited = burst_inhibited_;
        };
        auto finish = [&](Event ev) {
            if (have_burst_end) {
                ev.burst_ended = burst_end.burst_ended;
                ev.burst_ignored = burst_end.burst_ignored;
                ev.burst_ticks = burst_end.burst_ticks;
                ev.burst_peak_resent_rate = burst_end.burst_peak_resent_rate;
                ev.burst_peak_stall_rate = burst_end.burst_peak_stall_rate;
                ev.burst_min_margin_db = burst_end.burst_min_margin_db;
                ev.burst_peak_want = burst_end.burst_peak_want;
                ev.burst_inhibited = burst_end.burst_inhibited;
            }
            return ev;
        };
        if (burst_hold) {
            if (!burst_active_) {
                burst_active_ = true;
                burst_ticks_ = 0;
                burst_peak_resent_rate_ = burst_peak_stall_rate_ = 0;
                burst_min_margin_db_ = 99;
                burst_peak_want_ = 0;
                burst_inhibited_ = false;
            }
            burst_ticks_++;
            if (inhibited && !initial_exempt) burst_inhibited_ = true;
        }
        if (burst && burst_active_) {
            burst_peak_resent_rate_ =
                std::max(burst_peak_resent_rate_, resent_rate_);
            burst_peak_stall_rate_ =
                std::max(burst_peak_stall_rate_, stall_rate_);
            burst_min_margin_db_ =
                std::min(burst_min_margin_db_, s.margin_db);
            burst_peak_want_ = std::max(burst_peak_want_, want);
        }
        // R2b clock (run 107): set on entering R2 from below (the
        // down-step below), kept by already-R2 sustained delivery
        // want==R2, reset by want!=R2 or a margin-only want.
        // Width applies at entry + kR2bSustainMs on a fresh
        // delivery tick - never from the start alone, never on
        // stale evidence.
        if (rung_ == 2 && (want != 2 || margin_want_))
            r2_bad_since_ms_ = 0;
        if (rung_ == 2 && !width_capped_ && r2_bad_since_ms_ && fresh &&
            want == 2 && !margin_want_ &&
            now_ms - r2_bad_since_ms_ >= kR2bSustainMs) {
            width_capped_ = true;
            e.width_changed = true;
            e.why = "R2b width cap (sustained bad)";
        }
        // A stale tick during an active burst hold holds: no step
        // on stale evidence (margin floor is 0 here by construction
        // - stale means margin invalid, which clears the floor -
        // the check stays as defence). Score-absent ends the
        // episode below instead of holding it open forever.
        if (!evidence && burst_active_ && margin_floor_ == 0 &&
            !score_absent)
            return finish(e);
        if (want == 2 && rung_ < 2 && r2_confirm_ < kR2ConfirmTicks)
            return finish(e);  // confirming: hold, do not R1-step into the inhibit
        if (want > rung_ && !burst_hold &&
            !(inhibited && !initial_exempt)) {
            // An up-step that fails inside the window doubles the dwell.
            if (last_up_ms_ && now_ms - last_up_ms_ < kUpFailWindowMs) {
                dwell_ms_ = std::min(kUpDwellMaxMs, dwell_ms_ * 2);
                last_fail_ms_ = now_ms;
            }
            end_episode(false);  // sustained: stepped, not ignored
            e.changed = true;
            e.from = rung_;
            e.to = want;
            e.why = margin_want_ ? "sustained low margin"
                    : want == 2 ? "score/stall confirmed" : "score";
            // Confirm counts kept for the transition log; the next
            // evidence tick resets them.
            rung_ = want;
            if (want == 2) r2_bad_since_ms_ = now_ms;  // R2 entry
            last_change_ms_ = now_ms;
            last_up_ms_ = 0;
            return finish(e);
        }
        if (burst_hold) return finish(e);  // short good-margin burst: ignored so far
        if (evidence && want <= rung_)
            end_episode(true);  // burst cleared without a step
        else if (score_absent)
            end_episode(false);  // delivery went absent: not counted
        if (score_absent) {
            // Absent != bad: hold; persistent absence moves toward
            // R1 (releases R2 width/MCS caps, leaves blind R0),
            // never R0, and never below a live margin floor: an
            // R2 floor holds R2 / keeps confirming or waiting out
            // the inhibit above instead of releasing to R1.
            if (rung_ != 1 && margin_floor_ <= 1 &&
                now_ms - last_valid_ms_ > kScoreAbsentReleaseMs &&
                !inhibited) {
                e.changed = true;
                e.from = rung_;
                e.to = 1;
                e.why = "score absent release";
                e.width_changed = e.width_changed || width_capped_;
                width_capped_ = false;
                rung_ = 1;
                last_change_ms_ = now_ms;
            }
            return finish(e);
        }
        // Up-steps: one rung per dwell, slow score under the
        // hysteresis threshold, no recent stalls.
        if (rung_ > 0 && !inhibited && now_ms - last_change_ms_ >= dwell_ms_ &&
            now_ms - last_up_ms_ >= dwell_ms_) {
            const double gate = rung_ == 2 ? kUpToR1 : kUpToR0;
            const unsigned stall_max =
                rung_ == 2 ? kUpStallMaxToR1 : kUpStallMaxToR0;
            if (slow_ < gate && stall_count_1s() <= stall_max && rung_ - 1 >= margin_floor_) {
                const bool width_was = width_capped_;
                e.changed = true;
                e.from = rung_;
                e.to = rung_ - 1;
                e.why = "recovered";
                e.width_changed = e.width_changed || width_was;
                width_capped_ = false;
                rung_--;
                last_change_ms_ = now_ms;
                last_up_ms_ = now_ms;
                if (rung_ == 0) dwell_ms_ = kUpDwellMs;  // earned clean
            }
        }
        return finish(e);
    }

  private:
    void clear_margin() {
        margin_r1_timing_ = margin_r2_timing_ = false;
        margin_floor_ = 0;
        margin_want_ = false;
    }
    // Per-band sustain timers (see kMarginR1Db comment). Invalid
    // margin (incl. NaN) clears timers + floor, same as recovery.
    void update_margin(const Sample& s, uint64_t now_ms) {
        if (!s.margin_valid || !(s.margin_db < kMarginR1Db)) {
            clear_margin();
            return;
        }
        if (!margin_r1_timing_) {
            margin_r1_timing_ = true;
            margin_r1_since_ms_ = now_ms;
        }
        if (s.margin_db < kMarginR2Db) {
            if (!margin_r2_timing_) {
                margin_r2_timing_ = true;
                margin_r2_since_ms_ = now_ms;
            }
        } else {
            margin_r2_timing_ = false;  // R2 band left; R1 timer runs on
        }
        margin_floor_ =
            margin_r2_timing_ &&
                    now_ms - margin_r2_since_ms_ >= kMarginSustainMs
                ? 2
            : now_ms - margin_r1_since_ms_ >= kMarginSustainMs ? 1 : 0;
    }
    void reset(uint64_t now_ms) {
        fast_ = slow_ = 0;
        have_score_ = false;
        last_valid_ms_ = now_ms;
        last_up_ms_ = 0;
        dwell_ms_ = kUpDwellMs;
        prev_resent_ = prev_known_ = prev_stall_ = 0;
        resent_rate_ = stall_rate_ = 0;
        r2_confirm_ = 0;
        down_confirm_ = 0;
        initial_until_ms_ = 0;  // set by AUTO set-mode/link-up after reset
        burst_active_ = false;   // reset aborts an episode, no event
        burst_ticks_ = 0;
        burst_peak_resent_rate_ = burst_peak_stall_rate_ = 0;
        burst_min_margin_db_ = 99;
        burst_peak_want_ = 0;
        burst_inhibited_ = false;
        width_capped_ = false;
        r2_bad_since_ms_ = 0;
        clear_margin();  // no stale floor/timers across mode/link reset
        last_fail_ms_ = 0;
        for (unsigned i = 0; i < kStallWindowTicks; i++) stall_ring_[i] = 0;
        stall_ring_pos_ = 0;
    }
    Mode mode_ = Mode::Off;
    int rung_ = 2;
    double fast_ = 0, slow_ = 0;
    double resent_rate_ = 0, stall_rate_ = 0;
    bool have_score_ = false;
    uint64_t last_valid_ms_ = 0, last_change_ms_ = 0, last_up_ms_ = 0;
    uint64_t dwell_ms_ = kUpDwellMs;
    uint32_t prev_resent_ = 0, prev_known_ = 0, prev_stall_ = 0;
    unsigned r2_confirm_ = 0;
    unsigned down_confirm_ = 0;    // consecutive want>rung evidence (run 107)
    uint64_t initial_until_ms_ = 0;  // down-step inhibit exemption end (run 107)
    bool burst_active_ = false;    // burst episode open (run 107)
    unsigned burst_ticks_ = 0;
    double burst_peak_resent_rate_ = 0, burst_peak_stall_rate_ = 0;
    double burst_min_margin_db_ = 99;
    int burst_peak_want_ = 0;
    bool burst_inhibited_ = false;
    bool width_capped_ = false;    // R2b substate (run 37)
    uint64_t r2_bad_since_ms_ = 0; // R2 entry time, R2b clock (run 107)
    uint64_t margin_r1_since_ms_ = 0, margin_r2_since_ms_ = 0;
    bool margin_r1_timing_ = false, margin_r2_timing_ = false;
    bool margin_want_ = false; int margin_floor_ = 0;
    uint64_t last_fail_ms_ = 0;    // last failed up-step (dwell decay)
    uint32_t stall_ring_[kStallWindowTicks] = {};
    unsigned stall_ring_pos_ = 0;
};

// SNR margin: the MCS rows' down thresholds in dB (system/gnd/
// link_range.hpp rows; NOT hud/osd_detail.hpp kMcsDownDb, which is
// raw snr_dw/100, not dB). mcs_label is the label (-2..11); returns
// a large margin where the row is unknown.
inline double margin_db(double snr_db, int mcs_label) {
    // label: -1  0   3   5   6    8    10
    static const struct { int label; double down_db; } rows[] = {
        {-1, -0.9}, {0, 2.6}, {3, 5.2}, {5, 8.3}, {6, 11.2}, {8, 14.2}, {10, 16.1},
    };
    double down = 99;
    for (const auto& r : rows)
        if (mcs_label >= r.label) down = r.down_db;
    return down > 90 ? 99 : snr_db - down;
}

}  // namespace link_fallback
