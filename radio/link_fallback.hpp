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
// deltas drives down-steps; a 3 s EWMA drives up-steps, one rung per
// dwell, with the dwell doubling after an up-step that fails within
// 15 s.
//
// Down-step confirmation (run 109, after Alex: burst stepdown "might
// still be too fast"): every delivery down-step confirms over fresh
// delivery evidence in leaky integrators, not only burst-classified
// wants. A judged tick whose current sample is itself bad (current-
// sample score >= kDownToR1) and whose window wants a weaker rung
// adds one tick of credit to its class integrator; a judged clean
// tick leaks 0.1 tick from each, so isolated bursts decay away while
// periodic bursts with sustained aggregate loss accumulate duty and
// eventually step. Burst-class and general-class credit are separate
// integrators with separate thresholds, so one margin-jitter tick
// across the good-margin bar cannot spend burst credit at the
// general threshold. The echo tick of the overlapping fast window is
// clean current evidence: it leaks, it never completes a
// confirmation. General wants (poor/unknown margin, stall/FEC/margin
// contributions) confirm over kDownConfirmTicks bad ticks; a pure
// resend burst at fresh good margin confirms over
// kBurstConfirmTicks, because a false down-step costs at least the
// 10 s recovery dwell while stalls <= 2% mean the picture is still
// flowing. R2 is staged: delivery want==R2 steps directly to R2
// only when stall-forced, severe-loss-alone, or margin-floor driven;
// mixed stall/FEC contributions that merely sum past the R2
// threshold step to R1 first and earn R2 on a second confirmation
// stage from R1, so sustained mixed evidence is never trapped at
// R1. Confirm credit expires after kConfirmExpireMs with no judged
// delivery sample (sparse delivery seconds apart still accumulates
// duty), margin-only ticks never complete a delivery
// confirmation, and tiny known-frame denominators accumulate before
// judgement so one resent block cannot quantise into a want.
// Timelines are judged-tick counts, not wall-clock guarantees:
// housekeeping stretch and tiny denominators stretch them.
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
// only, so a weak start descends without the inhibit stranding it
// (monotonic descent - no up-step is possible inside the window
// after a down-step, the dwell sees to that). A short link flap
// (relink within kFlapPriorMs from a weaker rung) restarts at R1
// instead of erasing weak-link memory to R0 (run 109); a fresh start
// or long outage still starts R0. A score signal that goes absent
// while linked is NOT evidence of a bad link: hold the rung, and if
// absence persists move toward R1 from either side - releasing R2's
// width/MCS caps on a possibly clean link, never blind-upshifting to
// R0. Bogus corroborators (fec ~100%, snr 0) are absent inputs,
// excluded from the score.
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
// failed up-step, capped. Down-steps confirm (below) and any rung
// change inhibits the next for kRungChangeInhibitMs (run 34).
inline constexpr uint64_t kUpDwellMs = 10000;
inline constexpr uint64_t kUpDwellMaxMs = 60000;
inline constexpr uint64_t kUpFailWindowMs = 15000;
// Down-step confirmation (run 109): leaky integrators in tenths of
// a tick, one per evidence class (burst / general, plus R2 twins).
// A judged bad tick adds kConfirmUnit to its class; a judged clean
// tick leaks kConfirmLeak from each. General delivery wants step at
// kDownConfirmTicks bad ticks (the old R2 confirmation scale, now
// applied to R1 too - a single 200 ms window crossing on a transient
// must not pay a >=10 s recovery dwell). Pure resend bursts at fresh
// good margin step at kBurstConfirmTicks judged bad ticks (800 ms at
// nominal cadence), a bench-tunable starting point chosen from the
// false-step cost asymmetry (detection ~0.8 s vs >=10 s at reduced
// quality), not a measured optimum; burst episode logs carry peak
// confirm so the bench can tune it. Leak 0.1 tick per clean tick:
// full burst credit decays over ~80 clean judged ticks (inside one
// recovery dwell), and duty of classified bad ticks (window want
// plus current-bad) above ~1/11 accumulates, so periodic bursts
// step while isolated ones decay.
inline constexpr unsigned kDownConfirmTicks = 3;
inline constexpr unsigned kBurstConfirmTicks = 8;
inline constexpr int kConfirmUnit = 10;
inline constexpr int kConfirmLeak = 1;
// Confirm credit expires after this long with no judged delivery
// sample (the score-absent release scale, unmeasured starting
// point): stale credit must not complete after genuine absence,
// but sparse delivery - severe samples seconds apart with
// zero-known/stale/margin-only ticks between, the real caller
// cadence on a stalling link - still accumulates duty, because
// those intermediate ticks carry no clean frames. A delivery
// sample whose deltas cover a housekeeping stall is aggregated
// fresh evidence, not stale.
inline constexpr uint64_t kConfirmGapMs = 1000;
inline constexpr uint64_t kConfirmExpireMs = 5000;
// Good-margin burst classification needs margin aligned to the
// delivery sample: producer stamp age at most this (3 ticks; the
// producer updates whenever frames are seen, so this allows two
// missed updates without classifying on seconds-old margin).
inline constexpr uint64_t kMarginFreshMs = 300;
// FEC is a held ratio updated at 500 ms cadence; older than two
// update periods it is absent evidence, excluded from the score.
inline constexpr uint64_t kFecFreshMs = 1000;
// Tiny denominators accumulate before judgement: one resent block in
// a window of K known frames moves the loss term by 220/K points, so
// below ~10 known a single block can quantise past the R1 threshold.
// Accumulate deltas until this many known frames or kPendingMaxMs,
// whichever first, so a near-dead link is still judged within 1 s.
inline constexpr uint32_t kMinKnownFrames = 10;
inline constexpr uint64_t kPendingMaxMs = 1000;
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
// Flap prior (run 109): relink within this of unlinking, from a
// weaker rung, restarts at R1 (no width) instead of erasing weak-link
// memory to R0. The dwell scale: inside one recovery dwell the link
// has not earned max quality back. Longer outages and explicit
// set-mode starts still start R0 (Alex run107 direction). The R1
// restart rung is an unmeasured starting point for bench tuning.
inline constexpr uint64_t kFlapPriorMs = kUpDwellMs;
// R2b width gate (run 37, clock re-based run 107, re-arm run 109):
// width 40->20 MHz re-forms the link and roughly halves the share
// target again, so it is a separate substate of R2, not part of the
// rung step. Share/MCS/retx actuate on the confirmed R2 step (R2a);
// width (R2b) applies after kR2bSustainMs of sustained delivery
// want==R2: the clock sets on entering R2 and re-arms on the first
// sustained-bad tick after a dip (one clean/absent/margin-only tick
// no longer forfeits width for the whole R2 stay), and resets on a
// judged want!=R2 tick, a margin-only want, or a long evidence gap.
// Never width from the start alone; a margin-only R2 never earns
// width (the gate is delivery still bad, width re-forms the link).
// Release stays on the up-step out of R2. 2.5 s is a starting point
// for bench tuning, not a measured optimum.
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
// The floor's 2 s sustain is its confirmation; floor steps bypass
// the delivery confirm integrator (run 109) but not the inhibit.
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
// Ages are producer-stamp ages at tick time (run 109).
struct Sample {
    bool valid = false;         // counters read and advancing
    uint32_t d_resent = 0;      // blocks sent again
    uint32_t d_known = 0;       // frames the resend map knows
    uint32_t d_stall = 0;       // frames nothing confirmed
    double fec_error = 0;       // 0..1
    double margin_db = 99;      // predictive only
    bool fec_valid = true;      // false: absent/bogus, term excluded
    bool margin_valid = true;   // false: absent/bogus, term excluded
    uint64_t margin_age_ms = 99999; // SNR/label producer stamp age; absent until set
    uint64_t fec_age_ms = 99999;    // FEC producer stamp age; absent until set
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
        // Burst episode end (run 107, duty semantics run 109): an
        // episode opens on the first burst-classified bad tick and
        // stays open while confirm credit survives, across clean
        // ticks and reclassification. It ends ignored when credit
        // decays to zero, not ignored on the down-step, or not
        // counted on score-absent/reset. Fields survive the Event
        // being overwritten by an up/down-step on the same tick.
        // ticks counts burst-classified bad ticks; peaks cover
        // burst-classified ticks while the episode was active;
        // peak_confirm_x10 is the duty integrator peak in tenths of
        // a tick; inhibited = a held tick was rung-change inhibited
        // (initial exemption not counting as inhibited).
        bool burst_ended = false;
        bool burst_ignored = false;
        unsigned burst_ticks = 0;
        double burst_peak_resent_rate = 0;
        double burst_peak_stall_rate = 0;
        double burst_min_margin_db = 99;
        int burst_peak_want = 0;
        int burst_peak_confirm_x10 = 0;
        bool burst_inhibited = false;
    };

    Mode mode() const { return mode_; }
    int rung() const { return mode_ == Mode::Off ? -1 : rung_; }
    double fast_score() const { return fast_; }
    double slow_score() const { return slow_; }
    bool score_valid() const { return have_score_; }
    double resent_rate() const { return resent_rate_; }
    int confirm_x10() const {  // run 109 duty credit, deeper class
        return std::max(confirm_general_x10_, confirm_burst_x10_);
    }
    int r2_confirm_x10() const {  // run 109 R2 credit, deeper class
        return std::max(r2_general_x10_, r2_burst_x10_);
    }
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
    // it was not already there), except a short flap from a weaker
    // rung restarts at R1 with the flap prior (run 109). LOCK R0
    // stays locked, OFF untouched.
    Event link_up(uint64_t now_ms) {
        Event e;
        const bool had_width = width_capped_;
        const int old_rung = rung_;
        const bool flap_prior = mode_ == Mode::Auto && unlinked_since_ms_ &&
                                now_ms - unlinked_since_ms_ <= kFlapPriorMs &&
                                rung_at_unlink_ > 0;
        reset(now_ms);
        e.width_changed = had_width;
        if (mode_ == Mode::Auto) {
            initial_until_ms_ = now_ms + kUpDwellMs;
            rung_ = flap_prior ? 1 : 0;
            if (old_rung != rung_) {
                e.changed = true;
                e.from = old_rung;
                e.to = rung_;
                e.why = flap_prior ? "link up (flap prior R1)" : "link up";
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
        // Tiny-denominator accumulation (run 109): deltas pend until
        // enough known frames or the pending age bound, then judge
        // as one sample. Pending deltas survive zero-known, stale,
        // and margin-only intermediates (they are already-read
        // counter evidence); margin/FEC are captured at each
        // contribution's arrival, so classification uses evidence
        // aligned to the delivery, not the judgement tick's aged
        // producer stamps. Burst-good requires every contribution
        // fresh-good; the score margin is the worst contribution.
        bool judged = false;
        uint32_t j_resent = 0, j_known = 0, j_stall = 0;
        double j_margin_db = 99, j_fec_error = 0;
        bool j_margin_valid = false, j_fec_valid = false;
        uint64_t j_margin_age_ms = 99999;
        auto take_pending = [&]() {
            judged = true;
            j_resent = pend_resent_; j_known = pend_known_; j_stall = pend_stall_;
            j_margin_db = pend_margin_db_;
            j_margin_valid = pend_margin_valid_;
            j_margin_age_ms = pend_margin_age_ms_;
            j_fec_error = pend_fec_error_;
            j_fec_valid = pend_fec_valid_;
            clear_pending();
        };
        if (s.valid && s.d_known > 0) {
            if (!pend_known_) {
                pend_since_ms_ = now_ms;
                pend_margin_db_ = 99;
                pend_margin_valid_ = true;
                pend_margin_age_ms_ = 0;
                pend_fec_error_ = 0;
                pend_fec_valid_ = true;
            }
            pend_resent_ += s.d_resent;
            pend_known_ += s.d_known;
            pend_stall_ += s.d_stall;
            pend_margin_valid_ = pend_margin_valid_ && s.margin_valid;
            if (s.margin_valid)
                pend_margin_db_ = std::min(pend_margin_db_, s.margin_db);
            pend_margin_age_ms_ = std::max(pend_margin_age_ms_, s.margin_age_ms);
            const bool fec_usable = s.fec_valid && s.fec_error < 0.99 &&
                                    s.fec_age_ms <= kFecFreshMs;
            pend_fec_valid_ = pend_fec_valid_ && fec_usable;
            if (fec_usable)
                pend_fec_error_ = std::max(pend_fec_error_, s.fec_error);
            if (pend_known_ >= kMinKnownFrames ||
                now_ms - pend_since_ms_ >= kPendingMaxMs)
                take_pending();
        }
        if (!judged && pend_known_ &&
            now_ms - pend_since_ms_ >= kPendingMaxMs)
            take_pending();
        const double fec = judged && j_fec_valid ? j_fec_error : 0;
        const double margin = judged && j_margin_valid ? j_margin_db : 99;
        double cur_score = 0;
        const bool evidence_gap = have_score_ &&
                                  now_ms - last_valid_ms_ > kConfirmGapMs;
        const bool expire_gap = have_score_ &&
                                now_ms - last_valid_ms_ > kConfirmExpireMs;
        if (judged && evidence_gap)
            prev_resent_ = prev_known_ = prev_stall_ = 0;
        if (judged) {
            // Fast window: this judged sample plus the previous one.
            const double known = double(j_known + prev_known_);
            resent_rate_ = double(j_resent + prev_resent_) / known;
            stall_rate_ = double(j_stall + prev_stall_) / known;
            fast_ = score_window(resent_rate_, stall_rate_, fec, margin);
            cur_score = score_window(double(j_resent) / j_known,
                                     double(j_stall) / j_known, fec, margin);
            const double alpha = have_score_ ? 0.1 / 3.1 : 1.0;  // 3 s EWMA
            slow_ += alpha * (fast_ - slow_);
            have_score_ = true;
            last_valid_ms_ = now_ms;
            prev_resent_ = j_resent;
            prev_known_ = j_known;
            prev_stall_ = j_stall;
            stall_ring_[stall_ring_pos_] = j_stall;
            stall_ring_pos_ = (stall_ring_pos_ + 1) % kStallWindowTicks;
        } else if (!s.valid) {
            prev_resent_ = prev_known_ = prev_stall_ = 0;
        }
        if (!linked) {
            if (!unlinked_since_ms_) {
                unlinked_since_ms_ = now_ms;
                rung_at_unlink_ = rung_;
            }
            return e;  // outage: hold, move nothing
        }
        unlinked_since_ms_ = 0;
        rung_at_unlink_ = -1;
        if (mode_ == Mode::LockR0) return e;  // locked; score logs only
        const bool inhibited =
            now_ms - last_change_ms_ < kRungChangeInhibitMs;
        const bool initial_exempt = now_ms < initial_until_ms_;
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
        // Burst episode bookkeeping helpers (run 107/109).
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
            burst_end.burst_peak_confirm_x10 = burst_peak_confirm_x10_;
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
                ev.burst_peak_confirm_x10 = burst_end.burst_peak_confirm_x10;
                ev.burst_inhibited = burst_end.burst_inhibited;
            }
            return ev;
        };
        // Confirm credit expires after kConfirmExpireMs with no
        // judged delivery sample (run 109): stale credit neither
        // completes nor survives genuine absence, while sparse
        // delivery seconds apart still accumulates duty.
        if (expire_gap) {
            confirm_general_x10_ = confirm_burst_x10_ = 0;
            r2_general_x10_ = r2_burst_x10_ = 0;
            r2_bad_since_ms_ = 0;
            end_episode(false);  // delivery went absent: not counted
        }
        // Delivery want with R2 staging (run 109): raw want==R2
        // steps directly to R2 only when stall-forced or
        // severe-loss-alone; mixed contributions stage through R1
        // and earn R2 on a second stage from R1. The raw want
        // drives bad-tick credit and episode peaks; the staged want
        // is the step target from R0. Absent score contributes no
        // want of its own; only the margin floor can down-step.
        const double loss_term = 55.0 * std::min(1.0, resent_rate_ / 0.25);
        const int want_raw = score_absent ? margin_floor_
                 : fast_ >= kDownToR2 || stall_rate_ > kStallR2 ? 2
                 : fast_ >= kDownToR1 ? 1 : 0;
        const bool r2_eligible = !score_absent && want_raw == 2 &&
                                 (stall_rate_ > kStallR2 || loss_term >= kDownToR2);
        int want = want_raw;
        if (want == 2 && !r2_eligible && margin_floor_ < 2) want = 1;
        margin_want_ = margin_floor_ > 0 &&
                       (score_absent || margin_floor_ > want);
        if (margin_floor_ > want) want = margin_floor_;
        // Burst classification (run 107, freshness run 109): pure
        // resend loss at fresh good margin, stalls not forcing, no
        // margin floor live. Unknown/stale margin is general class:
        // confirmation-required, never an instant bypass.
        const bool good_margin = judged && j_margin_valid &&
                                 j_margin_db >= kGoodMarginDb &&
                                 j_margin_db < 90 &&
                                 j_margin_age_ms <= kMarginFreshMs;
        const bool burst_class = judged && !score_absent && want_raw > rung_ &&
                                 margin_floor_ == 0 &&
                                 stall_rate_ <= kStallR2 &&
                                 loss_term >= kDownToR1 && good_margin;
        // Leaky confirm integrators (run 109), judged ticks only,
        // split by evidence class so burst credit cannot spend at
        // the general threshold on one class-flip tick. Margin-only
        // and stale ticks neither add nor leak credit. R2 credit
        // accumulates on any raw want==R2 bad tick (eligible or
        // mixed); entering R1 resets it, which is what makes mixed
        // R2 a second confirmation stage instead of a trap.
        const bool bad_tick = judged && !score_absent && want_raw > rung_ &&
                              cur_score >= kDownToR1;
        if (judged && !score_absent) {
            const int cap = int(kBurstConfirmTicks) * kConfirmUnit;
            if (bad_tick) {
                int& credit = burst_class ? confirm_burst_x10_
                                          : confirm_general_x10_;
                credit = std::min(cap, credit + kConfirmUnit);
                if (want_raw == 2) {
                    int& r2_credit = burst_class ? r2_burst_x10_
                                                 : r2_general_x10_;
                    r2_credit = std::min(cap, r2_credit + kConfirmUnit);
                }
            } else {
                confirm_general_x10_ = std::max(0, confirm_general_x10_ - kConfirmLeak);
                confirm_burst_x10_ = std::max(0, confirm_burst_x10_ - kConfirmLeak);
                r2_general_x10_ = std::max(0, r2_general_x10_ - kConfirmLeak);
                r2_burst_x10_ = std::max(0, r2_burst_x10_ - kConfirmLeak);
            }
        }
        if (burst_class && bad_tick) {
            if (!burst_active_) {
                burst_active_ = true;
                burst_ticks_ = 0;
                burst_peak_resent_rate_ = burst_peak_stall_rate_ = 0;
                burst_min_margin_db_ = 99;
                burst_peak_want_ = 0;
                burst_peak_confirm_x10_ = 0;
                burst_inhibited_ = false;
                burst_since_ms_ = now_ms;
            }
            burst_ticks_++;
            burst_peak_resent_rate_ =
                std::max(burst_peak_resent_rate_, resent_rate_);
            burst_peak_stall_rate_ =
                std::max(burst_peak_stall_rate_, stall_rate_);
            burst_min_margin_db_ =
                std::min(burst_min_margin_db_, j_margin_db);
            burst_peak_want_ = std::max(burst_peak_want_, want_raw);
            burst_peak_confirm_x10_ =
                std::max(burst_peak_confirm_x10_, confirm_burst_x10_);
            if (inhibited && !initial_exempt) burst_inhibited_ = true;
        }
        if (burst_active_ && confirm_x10() == 0 && !bad_tick)
            end_episode(true);  // credit decayed: burst ignored
        // R2b clock (run 107, re-arm run 109): sustained delivery
        // want==R2 earns width after kR2bSustainMs; a judged dip, a
        // margin-only want, or a long evidence gap resets it, and the
        // next sustained-bad tick re-arms it.
        if (rung_ == 2 && !width_capped_) {
            if (judged && !score_absent && want_raw == 2 && !margin_want_) {
                if (!r2_bad_since_ms_) r2_bad_since_ms_ = now_ms;
                if (now_ms - r2_bad_since_ms_ >= kR2bSustainMs) {
                    width_capped_ = true;
                    e.width_changed = true;
                    e.why = "R2b width cap (sustained bad)";
                }
            } else if (margin_want_ || (judged && want_raw != 2) ||
                       now_ms - last_valid_ms_ > kConfirmExpireMs) {
                r2_bad_since_ms_ = 0;
            }
        }
        // Down-step decision. Delivery steps need a current-bad
        // judged tick with its class credit at the class threshold;
        // from R0 an eligible R2 want holds for its R2 integrator
        // rather than stepping R1 into the inhibit, and a mixed R2
        // want steps R1 first, then R2 from R1 once the second
        // stage confirms. Margin-floor steps ride their 2 s
        // sustain. Both respect the inhibit outside the initial
        // exemption.
        const int general_thresh = int(kDownConfirmTicks) * kConfirmUnit;
        const int burst_thresh = int(kBurstConfirmTicks) * kConfirmUnit;
        const bool general_met = confirm_general_x10_ >= general_thresh;
        const bool burst_met = confirm_burst_x10_ >= burst_thresh;
        const bool r2_general_met = r2_general_x10_ >= general_thresh;
        const bool r2_burst_met = r2_burst_x10_ >= burst_thresh;
        int step_to = -1;
        const char* step_why = "";
        if (bad_tick && (general_met || burst_met)) {
            const bool r2_met = (general_met && r2_general_met) ||
                                (burst_met && r2_burst_met);
            if (rung_ < 2 && want_raw == 2 && r2_met &&
                (r2_eligible || rung_ == 1)) {
                step_to = 2;
                step_why = stall_rate_ > kStallR2 ? "stall confirmed"
                         : burst_met && now_ms - burst_since_ms_ > 1000
                             ? "resend duty sustained"
                         : burst_met ? "resend sustained"
                                       : "score confirmed";
            } else if (rung_ < 1 && want >= 1 && !r2_eligible) {
                step_to = 1;
                step_why = burst_met && now_ms - burst_since_ms_ > 1000
                             ? "resend duty sustained"
                         : burst_met ? "resend sustained"
                                       : "score confirmed";
            }
        }
        if (margin_floor_ > rung_ && margin_floor_ > step_to) {
            step_to = margin_floor_;
            step_why = "sustained low margin";
        }
        if (step_to > rung_ && !(inhibited && !initial_exempt)) {
            // An up-step that fails inside the window doubles the dwell.
            if (last_up_ms_ && now_ms - last_up_ms_ < kUpFailWindowMs) {
                dwell_ms_ = std::min(kUpDwellMaxMs, dwell_ms_ * 2);
                last_fail_ms_ = now_ms;
            }
            end_episode(false);  // sustained: stepped, not ignored
            e.changed = true;
            e.from = rung_;
            e.to = step_to;
            e.why = step_why;
            rung_ = step_to;
            if (step_to == 2) r2_bad_since_ms_ = now_ms;  // R2 entry
            if (step_to == 1) r2_general_x10_ = r2_burst_x10_ = 0;
            last_change_ms_ = now_ms;
            last_up_ms_ = 0;
            return finish(e);
        }
        if (score_absent) {
            // Episode survives sparse-delivery gaps; it ends not
            // counted only once absence passes the expiry bound.
            if (!have_score_ || now_ms - last_valid_ms_ > kConfirmExpireMs)
                end_episode(false);
            // Absent != bad: hold; persistent absence moves toward
            // R1 (releases R2 width/MCS caps, leaves blind R0),
            // never R0, and never below a live margin floor: an
            // R2 floor holds R2 instead of releasing to R1.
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
                r2_general_x10_ = r2_burst_x10_ = 0;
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
                if (rung_ == 1) r2_general_x10_ = r2_burst_x10_ = 0;
                last_change_ms_ = now_ms;
                last_up_ms_ = now_ms;
                if (rung_ == 0) dwell_ms_ = kUpDwellMs;  // earned clean
            }
        }
        return finish(e);
    }

  private:
    void clear_pending() {
        pend_resent_ = pend_known_ = pend_stall_ = 0;
        pend_since_ms_ = 0;
        pend_margin_db_ = 99;
        pend_margin_valid_ = false;
        pend_margin_age_ms_ = 99999;
        pend_fec_error_ = 0;
        pend_fec_valid_ = false;
    }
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
        clear_pending();
        resent_rate_ = stall_rate_ = 0;
        confirm_general_x10_ = confirm_burst_x10_ = 0;
        r2_general_x10_ = r2_burst_x10_ = 0;
        initial_until_ms_ = 0;  // set by AUTO set-mode/link-up after reset
        burst_active_ = false;   // reset aborts an episode, no event
        burst_ticks_ = 0;
        burst_peak_resent_rate_ = burst_peak_stall_rate_ = 0;
        burst_min_margin_db_ = 99;
        burst_peak_want_ = 0;
        burst_peak_confirm_x10_ = 0;
        burst_inhibited_ = false;
        burst_since_ms_ = 0;
        width_capped_ = false;
        r2_bad_since_ms_ = 0;
        unlinked_since_ms_ = 0;
        rung_at_unlink_ = -1;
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
    uint32_t pend_resent_ = 0, pend_known_ = 0, pend_stall_ = 0;
    uint64_t pend_since_ms_ = 0;
    double pend_margin_db_ = 99, pend_fec_error_ = 0;
    bool pend_margin_valid_ = false, pend_fec_valid_ = false;
    uint64_t pend_margin_age_ms_ = 99999;
    int confirm_general_x10_ = 0;  // leaky general-class credit (run 109)
    int confirm_burst_x10_ = 0;    // leaky burst-class credit (run 109)
    int r2_general_x10_ = 0;       // leaky general R2 credit (run 109)
    int r2_burst_x10_ = 0;         // leaky burst R2 credit (run 109)
    uint64_t initial_until_ms_ = 0;  // down-step inhibit exemption end (run 107)
    bool burst_active_ = false;    // burst episode open (run 107)
    unsigned burst_ticks_ = 0;
    double burst_peak_resent_rate_ = 0, burst_peak_stall_rate_ = 0;
    double burst_min_margin_db_ = 99;
    int burst_peak_want_ = 0;
    int burst_peak_confirm_x10_ = 0;
    bool burst_inhibited_ = false;
    uint64_t burst_since_ms_ = 0;
    bool width_capped_ = false;    // R2b substate (run 37)
    uint64_t r2_bad_since_ms_ = 0; // R2 sustained-bad clock (run 107/109)
    uint64_t unlinked_since_ms_ = 0;  // flap prior (run 109)
    int rung_at_unlink_ = -1;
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
