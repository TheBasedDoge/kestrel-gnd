#pragma once
// Race Mode (VIDEO > Race Mode): the ground-computed signal score and
// the R0-R2 rung ladder, as a pure state machine so the score math and
// the switching rules are host-tested without a radio
// (tools/test/race_mode_test.cpp), like display/tear_fallback.hpp.
// Design: fpv-latency-research round8 race-mode-design.md.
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
//   R0 Race:   share 50%, resend cap 2/off 4, Ring Cap 8 ms, focus
//              QP off.
//   R1 Cruise: share 42%, cap 3/off 4, Ring Cap 8 ms, focus QP on.
//   R2 Weak:   share 36%, cap 4/off 2, Ring Cap 8 ms, focus QP on,
//              MCS cap 6, Degraded Hold 5 s, and
//              width cap 20 MHz only as R2b (run 37, below).
// Partial-picture concealment is design step 3 and is NOT here.
//
// Modes: OFF is today's behaviour exactly - the caller does not tick
// the machine, send the rung, or touch any cap. AUTO runs the ladder.
// RACE locks R0 whatever the score says (the pilot accepts breakup);
// the score still logs. Link-up starts AUTO at R2 (unknown signal,
// never R0 blind) and walks up on proof. A score signal that goes
// absent while linked is NOT evidence of a bad link: hold the rung,
// and if absence persists move toward R1 from either side -
// releasing R2's width/MCS caps on a possibly clean link, never
// blind-upshifting to R0. Bogus corroborators (fec ~100%, snr 0)
// are absent inputs, excluded from the score.
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace race {

enum class Mode { Off = 0, Auto = 1, Race = 2 };

// What a rung actuates. share_permille is of the MCS-table throughput
// (the air unit derates it at MCS -1/-2, never raises above today);
// mcs_cap -1 and width_cap_mhz 0 mean no race cap. (Race slack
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
    {500, 8, 2, 4, false, -1, 0, 30},     // R0 Race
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
// changes are not inhibited (they set the clock).
inline constexpr uint64_t kRungChangeInhibitMs = 5000;
// Score absent this long while linked: fall to R2.
inline constexpr uint64_t kScoreAbsentMs = 1000;
// Absence this long: move toward R1 (release R2 caps / leave blind R0).
inline constexpr uint64_t kScoreAbsentReleaseMs = 5000;
// R2b width gate (run 37, round9 race audits): width 40->20 MHz
// re-forms the link and roughly halves the share target again, so
// it is a separate substate of R2, not part of the rung step.
// Share/MCS/retx actuate on the confirmed R2 step (R2a); width
// (R2b) needs want==R2 sustained this long with the score still
// bad, and never comes from the initial link-up/set-mode R2 on
// its own - a clean close-in start must not narrow (before run
// 37 every AUTO link-up capped width 500 ms in). Bad windows
// since link-up clear the initial flag, so a link that forms
// into a genuine collapse still earns R2b after the sustain.
// Release stays on the up-step out of R2. 2.5 s is a starting
// point for bench tuning, not a measured optimum: the range
// walk's width-transition count vs margin is the measurement.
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
    const double margin = 10.0 * std::min(1.0, std::max(0.0, (6.0 - margin_db) / 6.0));
    return std::min(100.0, loss + stall + fec + margin);
}

class Ladder {
  public:
    struct Event {
        bool changed = false;
        int from = -1, to = -1;
        const char* why = "";
        bool width_changed = false;  // R2b cap applied/released (run 37)
    };

    Mode mode() const { return mode_; }
    int rung() const { return mode_ == Mode::Off ? -1 : rung_; }
    double fast_score() const { return fast_; }
    double slow_score() const { return slow_; }
    bool score_valid() const { return have_score_; }
    double resent_rate() const { return resent_rate_; }
    unsigned r2_confirm() const { return r2_confirm_; }  // run 34 confirmation count
    double stall_rate() const { return stall_rate_; }
    bool width_capped() const { return width_capped_; }  // R2b (run 37)
    int margin_floor() const { return margin_floor_; }  // Link Fallback floor rung, 0 = none
    uint64_t dwell_ms() const { return dwell_ms_; }
    unsigned stall_count_1s() const {
        unsigned n = 0;
        for (unsigned i = 0; i < kStallWindowTicks; i++) n += stall_ring_[i];
        return n;
    }

    // Mode change (menu/startup). OFF clears to no rung; AUTO starts
    // at R2 until the score proves better; RACE locks R0.
    Event set_mode(Mode mode, uint64_t now_ms) {
        Event e;
        if (mode == mode_) return e;
        e.changed = true;
        e.from = rung();
        mode_ = mode;
        const bool had_width = width_capped_;
        reset(now_ms);
        rung_ = mode == Mode::Race ? 0 : 2;
        initial_r2_ = mode == Mode::Auto;
        e.width_changed = had_width;
        e.to = rung();
        e.why = mode == Mode::Off ? "off" : mode == Mode::Race ? "race locked" : "auto start";
        last_change_ms_ = now_ms;
        return e;
    }

    // The link (re)formed: AUTO restarts at R2, RACE stays locked.
    Event link_up(uint64_t now_ms) {
        Event e;
        const bool had_width = width_capped_;
        reset(now_ms);
        initial_r2_ = mode_ == Mode::Auto;
        e.width_changed = had_width;  // initial R2 is R2a: never width
        if (mode_ == Mode::Auto && rung_ != 2) {
            e.changed = true;
            e.from = rung_;
            e.to = 2;
            e.why = "link up";
            rung_ = 2;
            last_change_ms_ = now_ms;
        }
        return e;
    }

    // One 100 ms tick. linked: the radio link is up (width/profile
    // moves and down-steps wait for it; an outage holds the rung).
    Event tick(const Sample& s, bool linked, uint64_t now_ms) {
        Event e;
        if (mode_ == Mode::Off) return e;
        if (s.valid && s.d_known > 0) {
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
        if (mode_ == Mode::Race) return e;  // locked; score logs only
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
        // (run 34). Confirmation counts during the inhibit.
        // Absent score contributes no want of its own (absent
        // != bad); only the margin floor can down-step then.
        int want = score_absent ? margin_floor_
                 : fast_ >= kDownToR2 || stall_rate_ > kStallR2 ? 2
                 : fast_ >= kDownToR1 ? 1 : 0;
        margin_want_ = margin_floor_ > 0 &&
                       (score_absent || margin_floor_ > want);
        if (margin_floor_ > want) want = margin_floor_;
        // R2b evidence (run 37): continuous want==R2. A bad window
        // clears the initial-R2 flag (link formed into collapse);
        // a clean initial R2 never accumulates sustain.
        if (want == 2 && !margin_want_) {
            initial_r2_ = false;
            if (!r2_bad_since_ms_) r2_bad_since_ms_ = now_ms;
        } else {
            // Margin-only R2 never earns R2b width cap: R2b gate
            // is delivery score still bad, width re-forms link.
            r2_bad_since_ms_ = 0;
        }
        if (rung_ == 2 && !width_capped_ && !initial_r2_ &&
            r2_bad_since_ms_ && now_ms - r2_bad_since_ms_ >= kR2bSustainMs) {
            width_capped_ = true;
            e.width_changed = true;
            e.why = "R2b width cap (sustained bad)";
        }
        if (want == 2 && rung_ < 2) ++r2_confirm_;
        else r2_confirm_ = 0;
        if (want == 2 && rung_ < 2 && r2_confirm_ < kR2ConfirmTicks)
            return e;  // confirming: hold, do not R1-step into the inhibit
        if (want > rung_ && !inhibited) {
            // An up-step that fails inside the window doubles the dwell.
            if (last_up_ms_ && now_ms - last_up_ms_ < kUpFailWindowMs) {
                dwell_ms_ = std::min(kUpDwellMaxMs, dwell_ms_ * 2);
                last_fail_ms_ = now_ms;
            }
            e = {true, rung_, want, margin_want_ ? "sustained low margin" : want == 2 ? "score/stall confirmed" : "score"};  // confirm count kept for the transition log; next tick resets it
            rung_ = want;
            last_change_ms_ = now_ms;
            last_up_ms_ = 0;
            return e;
        }
        if (score_absent) {
            // Absent != bad: hold; persistent absence moves toward
            // R1 (releases R2 width/MCS caps, leaves blind R0),
            // never R0, and never below a live margin floor: an
            // R2 floor holds R2 / keeps confirming or waiting out
            // the inhibit above instead of releasing to R1.
            if (rung_ != 1 && margin_floor_ <= 1 &&
                now_ms - last_valid_ms_ > kScoreAbsentReleaseMs &&
                !inhibited) {
                e = {true, rung_, 1, "score absent release"};
                e.width_changed = width_capped_;
                width_capped_ = false;
                rung_ = 1;
                last_change_ms_ = now_ms;
            }
            return e;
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
                e = {true, rung_, rung_ - 1, "recovered"};
                e.width_changed = width_was;
                width_capped_ = false;
                rung_--;
                last_change_ms_ = now_ms;
                last_up_ms_ = now_ms;
                if (rung_ == 0) dwell_ms_ = kUpDwellMs;  // earned clean
            }
        }
        return e;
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
        width_capped_ = false;
        initial_r2_ = false;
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
    bool width_capped_ = false;    // R2b substate (run 37)
    bool initial_r2_ = false;      // link-up/set-mode R2, no bad window yet
    uint64_t r2_bad_since_ms_ = 0; // continuous want==R2 since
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

}  // namespace race
