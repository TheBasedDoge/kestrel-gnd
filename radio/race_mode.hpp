#pragma once
// Race Mode (VIDEO > Race Mode): the ground-computed signal score and
// the R0-R2 rung ladder, as a pure state machine so the score math and
// the switching rules are host-tested without a radio
// (tools/test/race_mode_test.cpp), like display/slack_floor.hpp.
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
//              QP off, Slack Floor user value permitted.
//   R1 Cruise: share 42%, cap 3/off 4, Ring Cap 8 ms, focus QP on,
//              effective Slack Floor raised to 4.0 ms.
//   R2 Weak:   share 36%, cap 4/off 2, Ring Cap 8 ms, focus QP on,
//              Slack Floor 4.0, MCS cap 6, width cap 20 MHz,
//              Degraded Hold 5 s.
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
// mcs_cap -1 and width_cap_mhz 0 mean no race cap; slack_floor_min_us
// 0 means the user's Slack Floor stands.
struct Actuation {
    int share_permille;
    int ring_cap_ms;
    int retx_cap_frames;
    int retx_off_frames;
    bool focus_qp;
    int slack_floor_min_us;
    int mcs_cap;
    int width_cap_mhz;
    int degraded_hold_s;
};
inline constexpr Actuation kRungs[3] = {
    {500, 8, 2, 4, false, 0, -1, 0, 30},     // R0 Race
    {420, 8, 3, 4, true, 4000, -1, 0, 30},   // R1 Cruise
    {360, 8, 4, 2, true, 4000, 6, 20, 5},    // R2 Weak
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
    };

    Mode mode() const { return mode_; }
    int rung() const { return mode_ == Mode::Off ? -1 : rung_; }
    double fast_score() const { return fast_; }
    double slow_score() const { return slow_; }
    bool score_valid() const { return have_score_; }
    double resent_rate() const { return resent_rate_; }
    unsigned r2_confirm() const { return r2_confirm_; }  // run 34 confirmation count
    double stall_rate() const { return stall_rate_; }

    // Mode change (menu/startup). OFF clears to no rung; AUTO starts
    // at R2 until the score proves better; RACE locks R0.
    Event set_mode(Mode mode, uint64_t now_ms) {
        Event e;
        if (mode == mode_) return e;
        e.changed = true;
        e.from = rung();
        mode_ = mode;
        reset(now_ms);
        rung_ = mode == Mode::Race ? 0 : 2;
        e.to = rung();
        e.why = mode == Mode::Off ? "off" : mode == Mode::Race ? "race locked" : "auto start";
        last_change_ms_ = now_ms;
        return e;
    }

    // The link (re)formed: AUTO restarts at R2, RACE stays locked.
    Event link_up(uint64_t now_ms) {
        Event e;
        reset(now_ms);
        if (mode_ == Mode::Auto && rung_ != 2) {
            e = {true, rung_, 2, "link up"};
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
        } else {
            prev_resent_ = prev_known_ = prev_stall_ = 0;
        }
        if (mode_ == Mode::Race) return e;  // locked; score logs only
        if (!linked) return e;              // outage: hold, move nothing
        const bool inhibited =
            now_ms - last_change_ms_ < kRungChangeInhibitMs;
        if (!have_score_ || now_ms - last_valid_ms_ > kScoreAbsentMs) {
            r2_confirm_ = 0;
            // Absent != bad: hold; persistent absence moves toward R1
            // (releases R2 width/MCS caps, leaves blind R0), never R0.
            if (rung_ != 1 && now_ms - last_valid_ms_ > kScoreAbsentReleaseMs &&
                !inhibited) {
                e = {true, rung_, 1, "score absent release"};
                rung_ = 1;
                last_change_ms_ = now_ms;
            }
            return e;
        }
        // Down-steps: skipping allowed, R2 confirmed over
        // kR2ConfirmTicks consecutive windows, any change
        // inhibited for kRungChangeInhibitMs after the last
        // (run 34). Confirmation counts during the inhibit.
        int want = fast_ >= kDownToR2 || stall_rate_ > kStallR2 ? 2
                 : fast_ >= kDownToR1 ? 1 : 0;
        if (want == 2 && rung_ < 2) ++r2_confirm_;
        else r2_confirm_ = 0;
        if (want == 2 && rung_ < 2 && r2_confirm_ < kR2ConfirmTicks)
            return e;  // confirming: hold, do not R1-step into the inhibit
        if (want > rung_ && !inhibited) {
            // An up-step that fails inside the window doubles the dwell.
            if (last_up_ms_ && now_ms - last_up_ms_ < kUpFailWindowMs)
                dwell_ms_ = std::min(kUpDwellMaxMs, dwell_ms_ * 2);
            e = {true, rung_, want, want == 2 ? "score/stall confirmed" : "score"};  // confirm count kept for the transition log; next tick resets it
            rung_ = want;
            last_change_ms_ = now_ms;
            last_up_ms_ = 0;
            return e;
        }
        // Up-steps: one rung per dwell, slow score under the
        // hysteresis threshold, no recent stalls.
        if (rung_ > 0 && !inhibited && now_ms - last_change_ms_ >= dwell_ms_ &&
            now_ms - last_up_ms_ >= dwell_ms_) {
            const double gate = rung_ == 2 ? kUpToR1 : kUpToR0;
            if (slow_ < gate && stall_rate_ == 0) {
                e = {true, rung_, rung_ - 1, "recovered"};
                rung_--;
                last_change_ms_ = now_ms;
                last_up_ms_ = now_ms;
                if (rung_ == 0) dwell_ms_ = kUpDwellMs;  // earned clean
            }
        }
        return e;
    }

  private:
    void reset(uint64_t now_ms) {
        fast_ = slow_ = 0;
        have_score_ = false;
        last_valid_ms_ = now_ms;
        last_up_ms_ = 0;
        dwell_ms_ = kUpDwellMs;
        prev_resent_ = prev_known_ = prev_stall_ = 0;
        resent_rate_ = stall_rate_ = 0;
        r2_confirm_ = 0;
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
