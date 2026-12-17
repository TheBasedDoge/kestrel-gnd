#pragma once
// Late survivorship ledger (run113): who counts in the Late
// strip denominator, decided at screen offer, exactly once.
//
// Run112 made Late = late STRIPS (present phase < 0, missing
// slots late, pooled strip-quantile pricing, pic_* diagnostic
// only, unreachable iff missing > q strict, tail-n gate
// bench-tunable). That semantics is preserved unchanged here.
// What run112 could not prove is the denominator: feeding was
// anchored at whole-picture adopt, so a picture whose early
// unit was never shown, whose whole was overwritten in
// latest_, that straddled a segment reset, or that was
// offered while degraded and adopted after restore could
// vanish from both numerator and denominator - survivorship,
// the fraction staying flat while true lateness rises. The
// reset path seeded one pending picture missing into the NEW
// segment (early_reset_counted_pts_), which both invented a
// slot in the wrong epoch and suppressed its real adopt.
//
// This ledger anchors entry at screen offer (queue_frame,
// early or whole whichever first per pts) while TEAR-live
// (beam_tear && racing_live). From entry, every expected
// strip slot resolves exactly once - present judged by phase,
// absent missing by named class - across adopt / supersede /
// overwrite / drop / epoch-end. Duplicate resolution is a
// counted diagnostic, never a double feed. Pictures that
// never reach the screen are inferred from the pts/pic-seq
// gap at the next offer and counted never_offered. Pending
// entries at a segment close are excluded_epoch in the
// CLOSING segment's snapshot, never seeded missing into the
// next segment; a straddle adopt afterwards is a duplicate
// diagnostic, not a feed.
//
// Non-TEAR / gated / degraded offers never enter: excluded,
// counted with their slots, not in the denominator. An
// entered entry whose whole arrives after a degraded trip
// still resolves at adopt regardless of current mode - entry
// is the commitment, mode at resolution is not. Degraded
// suspension itself does not segment (that would exclude the
// very entry the trip straddles); TEAR-live mode toggles,
// config, jump, late-segment, link-loss gap, source change
// and flush do.
//
// Seq is the air header's 16-bit picture counter (hdr_seq
// uint16, joiner masks pic&0xffff, 0 = unknown stamp): all
// delta arithmetic is modulo 65536, unwrapped against the
// last known seq, so 65535 -> (0 unknown) -> 1 is delta 2
// with one gap picture, never a segment break. A backwards
// delta of magnitude <= kSeqGapMax is reorder (the picture
// was already counted never_offered when the gap was
// revealed): excluded_reorder diagnostic, no break, no
// double count. Larger backwards is an epoch break, entered
// or excluded alike (an excluded backwards break re-anchors
// in a fresh segment; it never extends the old anchor span
// by ~65536 pictures). The reorder window itself can swallow
// an epoch restart (seq 500, then a new epoch at seq 1..499
// all read reorder), so kReorderStreamMin consecutive
// distinct reorder pictures at cadence (each next seq
// within kReorderStreamMaxStep of the run's last - a restart
// stream is consecutive pictures, small losses aside) are
// taken as the new epoch's stream: segment break at the
// first buffered picture, buffered offers replayed into the
// new segment, stream entered from there. A single late
// arrival (or a non-increasing run) stays reorder-excluded.
// Near-consecutiveness is load-bearing: restart 50, 51 then
// an old-epoch straggler first offered at seq 150 is three
// increasing reorder pictures, but 150 is not the restart
// stream's next picture - completing the run on it replayed
// a false stream and invented gap 52-149, whose recorded
// gap range then swallowed the real 52-54 as reorder. A
// far-step picture therefore neither completes nor clears
// the run in progress; it starts its own candidate run (a
// genuine restart whose third picture is far because the
// intervening pictures were lost still stream-detects on
// its own cadence triple), and the real next restart
// picture completes the original run.
// But three late arrivals of gap-counted pictures are also
// strictly increasing (gap 160-162 revealed by 163, then
// 160, 161, 162 turn up): those seqs are already accounted
// in this segment (never_offered, or excluded-gap at a
// segment start), so they are late arrivals by construction,
// never stream evidence - the ledger tracks gap-accounted
// seq ranges (unwrapped, so wrap-safe; pruned to the reorder
// window, so bounded) and a reorder picture inside one is
// excluded_reorder only, not counted toward the stream run
// and not clearing it. Genuine restart seqs are resolved or
// below anchor_first, never gap-accounted, so they still
// stream-detect. A pts-inferred gap (unknown-seq offer, pts
// jump) records its ranges too - the presumed seqs (offset
// from the last known seq's pts) and the pts range itself -
// or the gap pictures' known-seq late arrivals read as
// plain forward seqs and enter a second time on top of the
// never_offered slots. An unknown-seq picture counted as a
// presumed filler in the span whose other half reveals its
// seq is the gap's endpoint, not a filler: gap sizing
// corrects for the presumption on every path that learns
// the seq (entered update, excluded->entered, excluded
// halves), or the gap undercounts by one and the anchor
// reads +1 pic. Seq-surviving closes (config / jump /
// late-segment / tear-toggle) keep seq tracking, so they
// keep the presumed fillers and their anchor accounting
// with it: forgetting pics_since_seq_ while keeping the
// last known seq re-gapped the presumed span as fresh
// never_offered in the new segment (seq 10, unknown pts
// 14 counting gap 11-13, config close, seq 15 re-counting
// 11-14). Epoch-reset closes (source change / link loss /
// flush / seq break) clear seq tracking, fillers and
// anchor together.
//
// Reconciliation has two independent anchors. Slot recon
// (expected vs counted+pending) is bookkeeping by
// construction; the seq-span anchor is not: expected
// pictures = first..last unwrapped seq (the span survives
// seq-surviving closes with the fillers; the mismatch is
// baselined at the close, so each segment's snapshot and
// live read count only its own accounting) plus
// unknown-seq pictures presumed next, accounted =
// entered + gap + excluded (deduped halves) + excluded_gap.
// Caller losses that slot recon balances to 0 - double
// entries, double-counted halves, gap-then-late-arrival -
// read nonzero anchor-mismatch pics/slots, loud in the log.
// A resolution that never arrives leaks pending, named by
// pending-oldest-age; dropped queue events are counted by
// the screen and graded loud.
//
// Pure and host-testable: no threads, no globals, no clock of
// its own (callers pass t_s). The screen queues offer /
// overwrite / drop events from the decoder thread under its
// existing mutex and drains them on the run thread before
// frame pick and before tick window reads; adopt / supersede
// / shown resolve directly on the run thread. Nothing here
// reads a debug flag: population feeding is identical with
// Debug on or off by construction (there is no flag to read).
#include <algorithm>
#include <cstdint>
#include <deque>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "display/late_fraction.hpp"

namespace display {

enum class LateSegReason {
    Config,        // pipeline config / late-mode arm (existing sites)
    Jump,          // offset-jump late segment (existing site)
    LateSegment,   // late_segment_pending (arm / link-fallback step)
    TearToggle,    // TEAR-live mode toggle (beam race mode change)
    LinkLoss,      // link-loss gap
    SourceChange,  // another air unit
    Flush,         // request_flush / epoch end
    SeqBreak,      // seq delta > bound, backwards, pts==0 reuse
};
inline const char* late_seg_reason_name(LateSegReason r) {
    switch (r) {
        case LateSegReason::Config: return "config";
        case LateSegReason::Jump: return "jump";
        case LateSegReason::LateSegment: return "late-segment";
        case LateSegReason::TearToggle: return "tear-toggle";
        case LateSegReason::LinkLoss: return "link-loss";
        case LateSegReason::SourceChange: return "source-change";
        case LateSegReason::Flush: return "flush";
        case LateSegReason::SeqBreak: return "seq-break";
    }
    return "?";
}

struct LatePopulation {
    // BENCH-TUNABLE invented bound (labelled, not measured):
    // a seq delta in (1, kSeqGapMax] infers the intervening
    // pictures never_offered; beyond it (or backwards) the
    // counter epoch is assumed broken - segment break, no
    // invented slots, loud counter. 600 ~ 10 s at 60 fps,
    // chosen to sit past the link-loss gap that segments
    // anyway; bench may retune, the shape stays.
    static constexpr int64_t kSeqGapMax = 600;
    static constexpr int64_t kSeqModulus = 65536;  // hdr_seq uint16
    // Nominal picture rate for backdating gap feeds over the
    // seconds they occurred in (labelled nominal, not
    // measured): a 600-picture gap dumped into the discovery
    // second would spike that second's missing fraction and
    // vanish from the seconds that actually lost them.
    static constexpr double kNominalFps = 60.0;
    // Resolved-key ring bound: duplicate diagnostics remember
    // this many resolved (pts, seq) pairs (~2 min at 60 fps).
    // Older duplicates fall to unknown-resolution diagnostics;
    // either way nothing double-feeds.
    static constexpr size_t kResolvedRing = 8192;
    // BENCH-TUNABLE invented bound (labelled, not measured):
    // this many consecutive distinct reorder pictures with
    // strictly increasing seq read as an epoch-restart stream
    // the reorder window would otherwise swallow whole, not
    // as late arrivals. 3 is the smallest run a single late
    // arrival or a swapped pair cannot fake; bench may
    // retune, the shape (buffer, break, replay, enter) stays.
    static constexpr int kReorderStreamMin = 3;
    // BENCH-TUNABLE invented bound (labelled, not measured):
    // largest seq step between consecutive pictures of a
    // restart-stream run. A restart stream is cadence
    // pictures; a step past this is a straggler from the old
    // epoch (or a heavily lost stretch), never the run's
    // next picture. 3 tolerates two lost pictures between
    // run pictures; bench may retune, the shape (far step
    // neither completes nor clears the run) stays.
    static constexpr int64_t kReorderStreamMaxStep =
        kReorderStreamMin;
    // Candidate reorder runs kept at once (the restart run
    // plus interleaved stragglers' own runs). Evicting the
    // oldest only delays stream detection to the next
    // cadence triple; its pictures stay excluded_reorder.
    static constexpr size_t kReorderRunMax = 4;
    // Gap-accounted seq ranges kept for late-arrival
    // recognition: pruned to seqs within kSeqGapMax behind
    // the last known seq (older seqs can no longer classify
    // reorder), which bounds disjoint ranges to ~301; the
    // hard cap is a belt on top. The gap-late dedupe ring
    // (early+whole halves of one late picture count once)
    // is likewise bounded; eviction only risks a repeated
    // excluded_reorder diagnostic, never a segment break,
    // because the range check still recognises the seq.
    static constexpr size_t kGapRangeMax = 512;
    static constexpr size_t kGapLateDedupeMax = 512;

    struct Offer {
        double t_s = 0;
        uint64_t pts = 0;
        int64_t seq = -1;     // pic_seq, -1 unknown (0 treated unknown by caller)
        int expected = 0;     // slices->expected, 0/invalid = fallback
        bool early = false;
        bool tear_live = false;  // beam_tear && racing_live at offer
        // Slice snapshot at offer (rows/done final for whole,
        // strip-0 only for early); resolution judging reads it.
        uint32_t rows[4] = {};
        uint64_t done_us[4] = {};
        uint32_t height = 0;
        uint64_t dec_end_us = 0;  // early: strip-0 done stamp
    };
    enum class OfferResult {
        Entered,    // new entry anchored
        Updated,    // open entry: whole after early (or vice versa)
        Excluded,   // non-TEAR-live offer, counted, not entered
        Duplicate,  // same pts+seq already resolved / same half re-offered
        Reorder,    // backwards seq <= bound: already gap-counted
    };

    struct Entry {
        uint64_t pts = 0;
        int64_t seq = -1;
        int expected = 4;
        double t_offer_s = 0;
        bool early_offered = false, whole_offered = false;
        bool shown = false;
        // Seq-span anchor contribution of this picture, so a
        // whole-offer strip-count change (2 -> 4) adjusts the
        // anchor slots with the entry instead of leaving the
        // anchor blind to the new slots.
        bool anchor_counted = false;
        int anchor_slots = 0;
        // Unknown-seq entry counted in pics_since_seq_ as a
        // presumed next seq. When its whole reveals the seq,
        // it is the gap's endpoint, not a filler picture in
        // the span, so gap sizing must not subtract it.
        bool presumed_since_seq = false;
        // Assigned refresh (RefreshAssigner, run thread at
        // drain): known once assignment_known, censored when
        // ambiguous, boundary = cliff roll / alias unwrap.
        bool assignment_known = false;
        bool ambiguous = false, boundary = false;
        double assigned_vblank_us = 0;
        uint32_t rows[4] = {};
        uint64_t done_us[4] = {};
        uint32_t height = 0;
        uint64_t dec_end_us = 0;
    };

    enum class ResolveKind {
        Adopted,        // whole adopt (judged present + absent class)
        Superseded,     // shown early replaced by next early shown
        Overwritten,    // latest_/held overwritten or dropped pre-pick
        Ambiguous,      // alias-ambiguous: all slots missing, never early
        Unjudged,       // adopted but no slot judgeable
        SlicesMissing,  // adopted whole, no slices: pic margin judged
        BoundaryInvalid,// no assigned refresh: all slots missing
    };
    struct Resolution {
        double t_s = 0;
        uint64_t pts = 0;
        ResolveKind kind = ResolveKind::Adopted;
        int expected = 0;  // 0 = entry's; mismatch is loud (recon)
        double phase_us[4] = {};
        bool have[4] = {};  // present slots judged by phase
        LateMissingClass absent_class = LateMissingClass::Unjudged;
        double worst_us = 0;  // pic diagnostic (adopted/slices-missing)
        bool judged = false;  // pic diagnostic worst is real
        bool boundary = false;
    };

    // Closing-segment record, retained for the log: what the
    // segment expected, counted, missed by class, excluded,
    // and whether the books balance (mismatch != 0 is loud).
    struct SegmentSnapshot {
        uint64_t seg_id = 0;
        LateSegReason reason = LateSegReason::Config;
        double t_start_s = 0, t_close_s = 0;
        uint64_t expected_slots = 0;   // entered + gap pictures
        uint64_t counted_slots = 0;    // present + missing fed
        uint64_t present_slots = 0;
        uint64_t missing_by_class[kLateMissingClasses] = {};
        uint64_t excluded_offers = 0;  // deduped excluded pictures
        uint64_t excluded_slots = 0;   // their slots (not denominator)
        uint64_t excluded_gap_slots = 0;  // gap revealed by excluded offer
        uint64_t excluded_reorder = 0;    // late arrivals, diag only
        uint64_t excluded_epoch_slots = 0;  // pending at close
        uint64_t pending_open = 0;     // entries open at close
        int64_t mismatch = 0;          // expected - counted - excluded_epoch
        int64_t anchor_mismatch_pics = 0;   // seq-span vs accounted
        int64_t anchor_mismatch_slots = 0;
        bool valid = false;
    };

    LateFraction& fraction() { return late_; }
    const LateFraction& fraction() const { return late_; }
    uint64_t seg_id() const { return seg_id_; }
    double seg_start_s() const { return seg_start_s_; }
    int expected_strips() const { return last_known_expected_; }
    uint64_t expected_slots() const { return expected_slots_; }
    uint64_t counted_slots() const { return counted_slots_; }
    uint64_t present_slots() const { return present_slots_; }
    uint64_t missing_by_class(LateMissingClass c) const {
        return missing_by_class_[int(c)];
    }
    uint64_t excluded_offers() const { return excluded_offers_; }
    uint64_t excluded_slots() const { return excluded_slots_; }
    uint64_t excluded_gap_slots() const { return excluded_gap_slots_; }
    uint64_t excluded_reorder() const { return excluded_reorder_; }
    // Seq-span anchor (see header): independent of slot
    // recon. The baselines absorb the closing segment's
    // mismatch at a seq-surviving close (its snapshot
    // carries it), so the live read is this segment's own.
    int64_t anchor_mismatch_pics() const {
        if (!anchor_started_) return 0;
        const int64_t expected =
            (anchor_last_ - anchor_first_ + 1) + pics_since_seq_;
        return expected - int64_t(anchor_accounted_pics_) -
               anchor_baseline_pics_;
    }
    int64_t anchor_mismatch_slots() const {
        if (!anchor_started_) return 0;
        return int64_t(anchor_expected_slots_) -
               int64_t(anchor_accounted_slots_) -
               anchor_baseline_slots_;
    }
    // Oldest pending entry's offer time (-1: none pending).
    // A resolution that never arrives leaks here, loud by age.
    double pending_oldest_offer_s() const {
        double oldest = -1;
        for (const auto& kv : open_)
            if (oldest < 0 || kv.second.t_offer_s < oldest)
                oldest = kv.second.t_offer_s;
        return oldest;
    }
    size_t pending_open() const { return open_.size(); }
    uint64_t pending_open_slots() const { return pending_slots_; }
    // Live reconciliation: expected slots must be counted,
    // still pending, or (at close) excluded_epoch. Anything
    // else is a ledger/caller bug and reads nonzero here.
    int64_t mismatch() const {
        return int64_t(expected_slots_) - int64_t(counted_slots_) -
               int64_t(pending_slots_);
    }
    // Diagnostics (cumulative, never reset by segment close:
    // a wiring fault must stay visible across epochs).
    uint64_t duplicate_resolutions() const { return dup_resolutions_; }
    uint64_t unknown_resolutions() const { return unknown_resolutions_; }
    uint64_t duplicate_offers() const { return dup_offers_; }
    uint64_t seq_breaks() const { return seq_breaks_; }
    uint64_t gap_pictures() const { return gap_pictures_; }
    uint64_t expected_fallbacks() const { return expected_fallbacks_; }
    uint64_t assignment_duplicates() const { return assignment_dups_; }
    const SegmentSnapshot& last_closed() const { return last_closed_; }
    // A close that happened inside offer() (seq break): the
    // caller takes it once to log the segment-close line.
    bool take_closed_snapshot(SegmentSnapshot& out) {
        if (!closed_pending_) return false;
        out = last_closed_;
        closed_pending_ = false;
        return true;
    }
    bool is_open(uint64_t pts) const { return open_.count(pts) != 0; }
    bool entry_snapshot(uint64_t pts, Entry& out) const {
        const auto it = open_.find(pts);
        if (it == open_.end()) return false;
        out = it->second;
        return true;
    }
    // Open entries with no assigned refresh yet, in offer
    // order. Normally just the picture an offer just entered;
    // an epoch-restart replay enters its buffered pictures
    // inside one offer() call, and the screen assigns every
    // one of them (cadence order = offer order) at drain.
    std::vector<Entry> unassigned_open() const {
        std::vector<Entry> out;
        for (const auto& kv : open_)
            if (!kv.second.assignment_known) out.push_back(kv.second);
        std::sort(out.begin(), out.end(),
                  [](const Entry& a, const Entry& b) {
                      if (a.t_offer_s != b.t_offer_s)
                          return a.t_offer_s < b.t_offer_s;
                      return a.seq < b.seq;
                  });
        return out;
    }

    OfferResult offer(const Offer& o) {
        const auto open_it = open_.find(o.pts);
        if (open_it != open_.end()) {
            Entry& e = open_it->second;
            // Pts reuse while open with a new seq is a new
            // picture, not this entry's other half: resolve
            // the old entry (superseded_absent; the screen
            // pre-resolves per-slot from its snapshot, this
            // is the ledger backstop) and fall through to
            // enter the new one. Never vanished, never merged.
            if (o.seq > 0 && e.seq > 0 && o.seq != e.seq) {
                Resolution r;
                r.t_s = o.t_s;
                r.pts = o.pts;
                r.kind = ResolveKind::Superseded;
                resolve(r);
            } else {
                // Entered already: the other half (whole
                // after a degraded trip included) updates
                // the entry regardless of current mode.
                const bool half = o.early ? e.early_offered
                                          : e.whole_offered;
                if (half) {
                    // Same-half re-offer: duplicate diag, but
                    // refresh snapshot stamps (done stamps
                    // may have landed since the first offer).
                    ++dup_offers_;
                    copy_snapshot(e, o);
                    clear_reorder_runs();
                    return OfferResult::Duplicate;
                }
                if (o.early) e.early_offered = true;
                else e.whole_offered = true;
                if (e.seq <= 0 && o.seq > 0) {
                    // Seq learned on the other half: account
                    // it (gap + anchor + seq tracking) once,
                    // here, or the next picture's delta would
                    // gap-count this entered picture again.
                    account_known_seq_on_update(e, o);
                    e.seq = o.seq;
                }
                // Whole picture's expected is the picture's
                // truth; a strip-count change lands here.
                // Anchor slots move with the entry (2 -> 4
                // must not leave the anchor blind).
                if (!o.early && valid_expected(o.expected) &&
                    o.expected != e.expected) {
                    const int delta = o.expected - e.expected;
                    expected_slots_ = uint64_t(
                        int64_t(expected_slots_) + delta);
                    pending_slots_ = uint64_t(
                        int64_t(pending_slots_) + delta);
                    if (e.anchor_counted) {
                        anchor_expected_slots_ = uint64_t(
                            int64_t(anchor_expected_slots_) + delta);
                        anchor_accounted_slots_ = uint64_t(
                            int64_t(anchor_accounted_slots_) + delta);
                        e.anchor_slots = o.expected;
                    }
                    e.expected = o.expected;
                    note_expected(o.expected);
                }
                if (!o.early) copy_snapshot(e, o);
                clear_reorder_runs();
                return OfferResult::Updated;
            }
        }
        const bool resolved_dup = resolved_contains(o.pts, o.seq);
        ExcludedRecord* excl = find_excluded(o.pts, o.seq);
        if (resolved_dup || excl) {
            // Already resolved, or the other half of an
            // excluded picture (deduped by pts, seq unknown
            // on either half included: one picture once).
            // A TEAR-live whole whose early was excluded is
            // NOT here: it falls through and the entered
            // path below un-counts the exclusion.
            if (!o.tear_live || resolved_dup) {
                // A resolved duplicate is an old-epoch
                // straggler re-offered: like a gap-accounted
                // straggler it neither counts toward a
                // restart run nor clears one in progress.
                if (!resolved_dup) clear_reorder_runs();
                if (excl && !resolved_dup) {
                    if (excl->seq <= 0 && o.seq > 0) {
                        // Seq learned on the excluded whole:
                        // gap + anchor + seq tracking once,
                        // presumed-filler correction included,
                        // or the next picture reveals the gap
                        // mislabelled and a class late.
                        account_known_seq_on_excluded_update(
                            *excl, o);
                        excl->seq = o.seq;
                    }
                    // Excluded whole's expected is the
                    // picture's truth, anchor included.
                    if (!o.early && valid_expected(o.expected) &&
                        o.expected != excl->exp) {
                        const int delta = o.expected - excl->exp;
                        excluded_slots_ = uint64_t(
                            int64_t(excluded_slots_) + delta);
                        if (excl->anchor_counted) {
                            anchor_expected_slots_ = uint64_t(
                                int64_t(anchor_expected_slots_) +
                                delta);
                            anchor_accounted_slots_ = uint64_t(
                                int64_t(anchor_accounted_slots_) +
                                delta);
                        }
                        excl->exp = o.expected;
                        note_expected(o.expected);
                    }
                }
                ++dup_offers_;
                return OfferResult::Duplicate;
            }
        }
        const int exp = valid_expected(o.expected)
                            ? o.expected
                            : last_known_expected_;
        // Late arrival of a gap-accounted picture, checked
        // before seq classification: a pts-inferred gap's
        // pictures are still FORWARD seqs from the last known
        // seq (seq 10, unknown pts 14 counts 11-13
        // never_offered, then seq 11 arrives delta +1), so
        // classification alone would enter them a second
        // time. Gap-accounted seq/pts ranges route them to
        // reorder instead. An excluded picture entering on
        // this half is exempt: it was accounted at its first
        // half, and the entered path below un-counts it.
        if (!(excl && o.tear_live) && gap_accounted(o))
            return handle_reorder(o);
        // Seq classification shared by entered/excluded:
        // forward gap, reorder, epoch break, or plain next.
        SeqStep step = classify_seq(o);
        if (step.kind == SeqStep::Reorder)
            return handle_reorder(o);
        if (excl && o.tear_live && excl->seq <= 0 &&
            excl->presumed_since_seq && step.seq_known &&
            step.delta > 0 && step.delta <= kSeqGapMax &&
            pics_since_seq_ > 0) {
            // Excluded unknown early counted in
            // pics_since_seq_ as a presumed filler, TEAR
            // whole reveals it is the gap's endpoint, not a
            // filler: the other unknown pictures fill the
            // span, this one ends it. Without the correction
            // the gap undercounts by one (seq 10, unknown
            // excluded early, whole seq 12 counted gap 0 and
            // lost seq 11; whole seq 15 counted 3, not 4).
            const int64_t g =
                step.delta - 1 - (pics_since_seq_ - 1);
            step.gap_pics = g > 0 ? uint64_t(g) : 0;
            step.kind = g > 0 ? SeqStep::Gap : SeqStep::Next;
        }
        // A normally-accounted distinct picture breaks any
        // reorder run: consecutiveness is offer-stream order.
        clear_reorder_runs();
        if (step.kind == SeqStep::Break &&
            (o.tear_live || step.backwards_break ||
             step.pts_zero_break)) {
            // Epoch break. Excluded backwards breaks segment
            // too: re-anchor fresh instead of extending the
            // anchor span by ~65536 unaccounted pictures
            // (excluded 1000 -> 5 poisoned the next TEAR
            // picture's anchor by 64540).
            ++seq_breaks_;
            close_segment(LateSegReason::SeqBreak, o.t_s,
                          /*leave_pending=*/true);
            // New segment: this offer anchors it fresh.
            return account_and_maybe_enter(o, exp, SeqStep{});
        }
        // An excluded huge FORWARD seq jump still never
        // breaks the segment: it extends the anchor span
        // unaccounted, reading loud anchor-mismatch, and the
        // next TEAR offer deltas normally from the excluded
        // seq (a corrupt/future stamp, not an epoch restart).
        return account_and_maybe_enter(o, exp, step);
    }

    // Assigned refresh for an entered entry (run thread, at
    // drain). Exactly once; a second assignment is a counted
    // diagnostic and the first stands (cadence state must
    // never be re-seeded by a re-offer).
    bool set_assignment(uint64_t pts, double vblank_us,
                        bool ambiguous, bool boundary) {
        const auto it = open_.find(pts);
        if (it == open_.end()) { ++unknown_resolutions_; return false; }
        Entry& e = it->second;
        if (e.assignment_known) { ++assignment_dups_; return false; }
        e.assignment_known = true;
        e.assigned_vblank_us = vblank_us;
        e.ambiguous = ambiguous;
        e.boundary = boundary;
        return true;
    }
    bool mark_shown(uint64_t pts) {
        const auto it = open_.find(pts);
        if (it == open_.end()) return false;
        it->second.shown = true;
        return true;
    }

    // Resolve every slot of an entry exactly once. Present
    // slots feed their phase; absent slots feed missing by
    // class. Ambiguous/boundary-invalid censor present phases
    // too (never judged early on a guessed refresh).
    bool resolve(const Resolution& r) {
        const auto it = open_.find(r.pts);
        if (it == open_.end()) {
            if (resolved_contains(r.pts, -1)) ++dup_resolutions_;
            else ++unknown_resolutions_;
            return false;
        }
        const Entry e = it->second;
        open_.erase(it);
        pending_slots_ -= uint64_t(e.expected);
        const int exp = valid_expected(r.expected) ? r.expected
                                                   : e.expected;
        const bool censor = r.kind == ResolveKind::Ambiguous ||
                            r.kind == ResolveKind::BoundaryInvalid;
        const LateMissingClass absent =
            r.kind == ResolveKind::Ambiguous
                ? LateMissingClass::Ambiguous
            : r.kind == ResolveKind::BoundaryInvalid
                ? LateMissingClass::BoundaryInvalid
            : r.kind == ResolveKind::SlicesMissing
                ? LateMissingClass::SlicesMissing
            : r.kind == ResolveKind::Superseded
                ? LateMissingClass::SupersededAbsent
            : r.kind == ResolveKind::Overwritten
                ? LateMissingClass::Overwritten
                : r.absent_class;
        int present = 0;
        if (!censor)
            for (int i = 0; i < exp; ++i)
                if (r.have[i]) {
                    late_.add_strip(r.t_s, r.phase_us[i], true, i);
                    ++present;
                }
        const int absent_n = exp - present;
        // Picture diagnostic beside the strip feed (pic_*):
        // superseded/overwritten pictures are pic_superseded,
        // censored/unjudged are pic_missing, judged adopts
        // (incl. slices-missing margin) are pic_adopted.
        switch (r.kind) {
            case ResolveKind::Superseded:
            case ResolveKind::Overwritten:
                late_.add_superseded(r.t_s, absent_n, absent);
                break;
            case ResolveKind::Adopted:
            case ResolveKind::SlicesMissing:
                if (r.judged) {
                    late_.add_adopted(r.t_s, r.worst_us, r.boundary);
                    late_.add_missing_strips(r.t_s, absent_n, absent);
                } else {
                    late_.add_missing(r.t_s, absent_n, absent);
                }
                break;
            case ResolveKind::Ambiguous:
            case ResolveKind::BoundaryInvalid:
            case ResolveKind::Unjudged:
                late_.add_missing(r.t_s, absent_n, absent);
                break;
        }
        counted_slots_ += uint64_t(exp);
        present_slots_ += uint64_t(present);
        missing_by_class_[int(absent)] += uint64_t(absent_n);
        // Anchor accounted slots are the slots actually
        // counted: a resolution expected that disagrees with
        // the entry reads anchor-mismatch loud, beside the
        // recon mismatch, never blind.
        if (e.anchor_counted && exp != e.anchor_slots)
            anchor_accounted_slots_ = uint64_t(
                int64_t(anchor_accounted_slots_) + exp -
                e.anchor_slots);
        remember_resolved(e.pts, e.seq);
        return true;
    }

    // Close the segment: pending entries are excluded_epoch
    // in the closing snapshot (never missing seeded into the
    // next segment), buckets reset, snapshot retained. The
    // old early_reset_counted seed-missing mechanism is
    // deleted; exactly-once here replaces it.
    // leave_pending: only the internal seq-break close sets
    // it, so the drain takes + prints that snapshot once.
    // Direct callers print the returned snapshot themselves;
    // the pending flag is cleared here so a later drain
    // never reprints it or resets the assigner mid-segment.
    SegmentSnapshot close_segment(LateSegReason reason, double t_s,
                                  bool leave_pending = false) {
        SegmentSnapshot s;
        s.seg_id = seg_id_;
        s.reason = reason;
        s.t_start_s = seg_start_s_;
        s.t_close_s = t_s;
        s.expected_slots = expected_slots_;
        s.counted_slots = counted_slots_;
        s.present_slots = present_slots_;
        for (int i = 0; i < kLateMissingClasses; ++i)
            s.missing_by_class[i] = missing_by_class_[i];
        s.excluded_offers = excluded_offers_;
        s.excluded_slots = excluded_slots_;
        s.excluded_gap_slots = excluded_gap_slots_;
        s.excluded_reorder = excluded_reorder_;
        s.anchor_mismatch_pics = anchor_mismatch_pics();
        s.anchor_mismatch_slots = anchor_mismatch_slots();
        s.excluded_epoch_slots = pending_slots_;
        s.pending_open = open_.size();
        s.mismatch = int64_t(expected_slots_) -
                     int64_t(counted_slots_) -
                     int64_t(pending_slots_);
        s.valid = true;
        for (const auto& kv : open_)
            remember_resolved(kv.second.pts, kv.second.seq);
        open_.clear();
        pending_slots_ = 0;
        expected_slots_ = counted_slots_ = present_slots_ = 0;
        for (auto& m : missing_by_class_) m = 0;
        excluded_offers_ = excluded_slots_ = 0;
        excluded_gap_slots_ = 0;
        excluded_reorder_ = 0;
        // Seq epoch survives config/jump/late-segment/tear
        // closes (excluded offers kept it current); a new
        // source, link loss, flush or seq break restarts it,
        // and the resolved ring with it (pts reuse epoch).
        const bool epoch_reset =
            reason == LateSegReason::SourceChange ||
            reason == LateSegReason::LinkLoss ||
            reason == LateSegReason::Flush ||
            reason == LateSegReason::SeqBreak;
        if (epoch_reset || !anchor_started_) {
            anchor_started_ = false;
            anchor_accounted_pics_ = 0;
            anchor_expected_slots_ = anchor_accounted_slots_ = 0;
            pics_since_seq_ = 0;
            anchor_baseline_pics_ = anchor_baseline_slots_ = 0;
        } else {
            // Seq-surviving close: the presumed fillers
            // (pics_since_seq_) and the anchor span /
            // accounting survive with the last known seq,
            // or the next known seq re-gaps the presumed
            // span as fresh never_offered in the new
            // segment (seq 10, unknown pts 14 counting gap
            // 11-13, config close, seq 15 re-counting
            // 11-14; excluded presumed 11 across a jump
            // close re-gapping at seq 12 alike). The
            // baselines absorb the closing segment's
            // mismatch - its snapshot above carries it - so
            // the new segment's anchor read counts only its
            // own accounting, fillers included as accounted.
            anchor_baseline_pics_ += s.anchor_mismatch_pics;
            anchor_baseline_slots_ += s.anchor_mismatch_slots;
        }
        excluded_.clear();
        clear_reorder_runs();
        late_.segment_reset(reset_reason(reason));
        ++seg_id_;
        seg_start_s_ = t_s;
        have_seg_start_ = true;
        if (epoch_reset) {
            have_last_seq_ = false;
            last_seq_raw_ = -1;
            last_seq_unwrapped_ = 0;
            have_last_pts_ = false;
            last_pts_ = 0;
            resolved_.clear();
            resolved_order_.clear();
            gap_ranges_.clear();
            pts_gap_ranges_.clear();
            gap_late_seen_.clear();
            // Seq-surviving closes keep the gap ranges, like
            // the resolved ring: the seq epoch (and which
            // seqs it already accounted as gap pictures)
            // survives config/jump/tear closes, so a late
            // gap arrival after such a close is still a late
            // arrival, not a restart stream in the new
            // segment. Only an epoch reset forgets them.
            // Straddle entries just remembered above belong
            // to the closing epoch; their late adopt reads
            // unknown-resolution, still a counted diagnostic
            // and still no feed into the new segment.
        }
        last_closed_ = s;
        closed_pending_ = leave_pending;
        return s;
    }

  private:
    static bool valid_expected(int n) { return n >= 1 && n <= 4; }
    static LateFraction::ResetReason reset_reason(LateSegReason r) {
        switch (r) {
            case LateSegReason::Jump:
                return LateFraction::ResetReason::Jump;
            case LateSegReason::TearToggle:
                return LateFraction::ResetReason::TearToggle;
            case LateSegReason::SourceChange:
                return LateFraction::ResetReason::SourceChange;
            case LateSegReason::Flush:
                return LateFraction::ResetReason::Flush;
            case LateSegReason::SeqBreak:
                return LateFraction::ResetReason::SeqBreak;
            case LateSegReason::LinkLoss:
                return LateFraction::ResetReason::Link;
            case LateSegReason::Config:
            case LateSegReason::LateSegment:
                return LateFraction::ResetReason::Config;
        }
        return LateFraction::ResetReason::Config;
    }
    void note_expected(int n) {
        last_known_expected_ = n;
        late_.set_expected_strips(n);
    }
    // Per-entry expected from slices->expected; invalid
    // (slices missing / out of range) falls back to the
    // last-known count, counted loud, never silently 0/4.
    int expected_for(const Offer& o) {
        if (valid_expected(o.expected)) {
            note_expected(o.expected);
            return o.expected;
        }
        ++expected_fallbacks_;
        return last_known_expected_;
    }
    static void copy_snapshot(Entry& e, const Offer& o) {
        for (int i = 0; i < 4; ++i) {
            e.rows[i] = o.rows[i];
            e.done_us[i] = o.done_us[i];
        }
        e.height = o.height;
        e.dec_end_us = o.dec_end_us;
    }
    // Seq classification (modulo 65536, unwrapped):
    //  Next    delta 0 (same seq, other picture check is the
    //          caller's dedupe) or 1, or unknown seq
    //  Gap     forward delta in (1, kSeqGapMax]: gap_pics
    //          intervening pictures to account
    //  Reorder backwards magnitude in [1, kSeqGapMax]
    //  Break   forward/backwards beyond the bound, or
    //          pts==0 returning after nonzero
    struct SeqStep {
        enum Kind { Next, Gap, Reorder, Break } kind = Next;
        int64_t delta = 0;     // forward unwrapped delta
        uint64_t gap_pics = 0;
        bool seq_known = false;
        // Break direction by signed (shortest) delta:
        // backwards = epoch restart, segments even when the
        // offer is excluded; forward = future/corrupt stamp,
        // excluded offers stay loud in the anchor instead.
        bool backwards_break = false;
        bool pts_zero_break = false;
    };
    SeqStep classify_seq(const Offer& o) const {
        SeqStep st;
        if (o.pts == 0 && have_last_pts_ && last_pts_ != 0) {
            st.kind = SeqStep::Break;
            st.pts_zero_break = true;
            return st;
        }
        if (o.seq <= 0 || !have_last_seq_) {
            // Unknown seq: pts fallback gap inference only
            // (pic-number pts); never a break from an
            // unknown pts scale, never reorder.
            if (o.seq <= 0 && have_last_pts_ && o.pts > last_pts_) {
                const int64_t d = int64_t(o.pts - last_pts_);
                if (d > 1 && d <= kSeqGapMax) {
                    st.kind = SeqStep::Gap;
                    st.delta = d;
                    st.gap_pics = uint64_t(d - 1);
                }
            }
            return st;
        }
        st.seq_known = true;
        int64_t delta = (o.seq - last_seq_raw_) % kSeqModulus;
        if (delta < 0) delta += kSeqModulus;  // 0..65535
        if (delta == 0) return st;  // same seq
        if (delta <= kSeqGapMax) {
            st.delta = delta;
            if (delta > 1) {
                st.kind = SeqStep::Gap;
                // Unknown-seq pictures since the last known
                // seq already fill part of the span (the
                // seq-0 wrap picture is one of them).
                const int64_t gap = delta - 1 - pics_since_seq_;
                st.gap_pics = gap > 0 ? uint64_t(gap) : 0;
                if (st.gap_pics == 0) st.kind = SeqStep::Next;
            }
            return st;
        }
        const int64_t backwards = kSeqModulus - delta;
        if (backwards <= kSeqGapMax) {
            st.kind = SeqStep::Reorder;
            st.delta = -backwards;
            return st;
        }
        st.kind = SeqStep::Break;
        st.delta = delta;
        st.backwards_break = backwards < delta;
        return st;
    }
    // Reorder stream / epoch-restart detection (see header).
    // Buffered offers are a run's offers in stream order,
    // halves included; distinct pictures are what count
    // toward kReorderStreamMin and excluded_reorder (a
    // picture's early+whole halves are one picture, and the
    // whole half must not reset the run or a real restart
    // stream with both halves offered would never trigger).
    // A run only extends at cadence: the next distinct seq
    // within kReorderStreamMaxStep of the run's last. A
    // far-step or non-increasing picture starts its own
    // candidate run instead of completing or clearing the
    // run in progress, so an interleaved old-epoch straggler
    // (restart 50, 51, straggler 150) cannot poison the
    // restart, and a genuine restart stream separated by a
    // lost stretch still detects on its own cadence triple.
    struct ReorderRun {
        std::deque<Offer> offers;
        int distinct = 0;
        int64_t last_seq = -1;
    };
    void clear_reorder_runs() { reorder_runs_.clear(); }
    // Gap-accounted seq ranges (unwrapped inclusive ranges,
    // ascending, disjoint): every seq this segment already
    // counted as a gap picture - never_offered in-segment
    // and excluded-gap alike (both are accounted; neither
    // may re-enter as stream evidence when it turns up).
    // Pts-inferred gaps record their presumed seqs here and
    // their pts range in pts_gap_ranges_ alike.
    void prune_gap_ranges() {
        if (!have_last_seq_) return;
        const int64_t floor = last_seq_unwrapped_ - kSeqGapMax;
        while (!gap_ranges_.empty() &&
               gap_ranges_.front().second < floor)
            gap_ranges_.pop_front();
        while (gap_ranges_.size() > kGapRangeMax)
            gap_ranges_.pop_front();
    }
    void push_gap_range(int64_t lo, int64_t hi) {
        if (hi < lo) return;
        if (!gap_ranges_.empty() &&
            lo <= gap_ranges_.back().second + 1)
            gap_ranges_.back().second =
                std::max(gap_ranges_.back().second, hi);
        else
            gap_ranges_.push_back({lo, hi});
        prune_gap_ranges();
    }
    void record_gap_range(const Offer& o, uint64_t gap_pics) {
        if (!have_last_seq_ || gap_pics == 0) return;
        if (o.seq <= 0) {
            // Pts-inferred gap: the gap pictures are the pts
            // range ending at this offer's pts - 1, presumed
            // seqs offset from the last known seq's pts (pts
            // is the picture number, so the offset is exact
            // in-epoch). Record both ranges, or the gap
            // pictures' late arrivals - forward seqs from the
            // last known seq - enter a second time.
            if (o.pts > gap_pics) {
                const uint64_t lo_pts = o.pts - gap_pics;
                const uint64_t hi_pts = o.pts - 1;
                if (!pts_gap_ranges_.empty() &&
                    lo_pts <= pts_gap_ranges_.back().second + 1)
                    pts_gap_ranges_.back().second = std::max(
                        pts_gap_ranges_.back().second, hi_pts);
                else
                    pts_gap_ranges_.push_back({lo_pts, hi_pts});
                while (pts_gap_ranges_.size() > kGapRangeMax)
                    pts_gap_ranges_.pop_front();
                if (lo_pts > last_seq_pts_) {
                    const int64_t lo = last_seq_unwrapped_ +
                        int64_t(lo_pts - last_seq_pts_);
                    push_gap_range(lo,
                                   lo + int64_t(gap_pics) - 1);
                }
            }
            return;
        }
        int64_t delta = (o.seq - last_seq_raw_) % kSeqModulus;
        if (delta < 0) delta += kSeqModulus;
        if (delta <= 1 || delta > kSeqGapMax) return;
        // Gap pictures are the contiguous seqs ending at
        // this offer's seq - 1 (unknown-seq fillers presumed
        // earliest in the span, so the counted gap is the
        // tail of it). Deriving lo from the count keeps the
        // range exact on the known-seq-whole path too, where
        // the revealing picture itself sat in pics_since_seq_.
        const int64_t hi = last_seq_unwrapped_ + delta - 1;
        const int64_t lo = hi - int64_t(gap_pics) + 1;
        if (lo <= last_seq_unwrapped_)
            return;  // span overlaps accounted seqs: not a gap
        push_gap_range(lo, hi);
    }
    bool gap_accounted(const Offer& o) const {
        // Pts range first: a pts-gap picture is accounted
        // whatever seq stamp it turns up with (known,
        // unknown, or forward of the last known seq). Ranges
        // far behind the last pts are stale (pts reuse in a
        // later epoch), never late arrivals.
        for (const auto& r : pts_gap_ranges_) {
            if (o.pts < r.first || o.pts > r.second) continue;
            if (have_last_pts_ && last_pts_ > r.second &&
                last_pts_ - r.second > uint64_t(kSeqGapMax))
                continue;
            return true;
        }
        if (o.seq <= 0 || !have_last_seq_) return false;
        int64_t delta = (o.seq - last_seq_raw_) % kSeqModulus;
        if (delta < 0) delta += kSeqModulus;
        // Backwards candidate: seq-gap late arrival.
        // Forwards candidate within the gap bound: a
        // pts-inferred gap's presumed seqs sit ahead of the
        // last known seq until a known seq advances past
        // them, and their late arrivals are forward deltas.
        int64_t cand;
        if (delta >= 1 && delta <= kSeqGapMax)
            cand = last_seq_unwrapped_ + delta;
        else if (kSeqModulus - delta >= 1 &&
                 kSeqModulus - delta <= kSeqGapMax)
            cand = last_seq_unwrapped_ - (kSeqModulus - delta);
        else
            return false;
        for (const auto& r : gap_ranges_) {
            if (cand < r.first) return false;  // ascending
            if (cand <= r.second) return true;
        }
        return false;
    }
    OfferResult handle_reorder(const Offer& o) {
        if (gap_accounted(o)) {
            // Late arrival of a picture already counted as a
            // gap picture in this segment: excluded_reorder
            // diagnostic only. Never stream evidence - it
            // does not count toward kReorderStreamMin and
            // does not clear a run in progress (an old-epoch
            // straggler interleaved in a genuine restart
            // stream negates nothing). Halves of one late
            // picture count once, however interleaved.
            for (const auto& seen : gap_late_seen_)
                if (seen.first == o.pts && seen.second == o.seq)
                    return OfferResult::Reorder;
            gap_late_seen_.push_back({o.pts, o.seq});
            while (gap_late_seen_.size() > kGapLateDedupeMax)
                gap_late_seen_.pop_front();
            ++excluded_reorder_;
            return OfferResult::Reorder;
        }
        // Other half of a buffered run picture (halves may
        // interleave with the next picture's early): one
        // picture, no distinct count, no run reset.
        for (auto& run : reorder_runs_)
            for (const auto& b : run.offers)
                if (o.pts == b.pts && o.seq == b.seq) {
                    run.offers.push_back(o);
                    return OfferResult::Reorder;
                }
        // Extend the candidate run this picture continues at
        // cadence (smallest positive seq step within the
        // bound, modulo the counter wrap); a far-step or
        // non-increasing picture starts its own run.
        ReorderRun* best = nullptr;
        int64_t best_step = kReorderStreamMaxStep + 1;
        for (auto& run : reorder_runs_) {
            int64_t step = (o.seq - run.last_seq) % kSeqModulus;
            if (step < 0) step += kSeqModulus;
            if (step >= 1 && step <= kReorderStreamMaxStep &&
                step < best_step) {
                best = &run;
                best_step = step;
            }
        }
        if (!best) {
            reorder_runs_.push_back(ReorderRun{});
            while (reorder_runs_.size() > kReorderRunMax)
                reorder_runs_.pop_front();
            best = &reorder_runs_.back();
        }
        best->offers.push_back(o);
        ++best->distinct;
        best->last_seq = o.seq;
        if (best->distinct < kReorderStreamMin) {
            // Late arrival (or restart stream not yet proven):
            // diagnostic only, no break, no double count,
            // anchor unchanged.
            ++excluded_reorder_;
            return OfferResult::Reorder;
        }
        // Epoch-restart stream: break at the first buffered
        // picture (the epoch actually restarted there, and
        // the new segment starts there for gap-backdate
        // clamping), un-count the buffered pictures'
        // excluded_reorder (interleaved stragglers' runs stay
        // counted in the closing snapshot), replay the run
        // into the new segment and enter the stream from
        // there.
        std::deque<Offer> buffered = best->offers;
        const int distinct = best->distinct;
        clear_reorder_runs();
        excluded_reorder_ -= uint64_t(distinct - 1);
        ++seq_breaks_;
        close_segment(LateSegReason::SeqBreak,
                      buffered.front().t_s,
                      /*leave_pending=*/true);
        OfferResult res = OfferResult::Reorder;
        for (const Offer& b : buffered) res = offer(b);
        return res;
    }
    // Gap pictures revealed at offer time, classified by
    // nominal occurrence: backdated at nominal fps, clamped
    // at the segment start. A gap picture nominally before
    // seg_start_s_ belongs to the closing segment's epoch:
    // excluded-gap, anchor-accounted, never never_offered
    // fed into the new segment's buckets (which the close
    // just reset). The initial segment has no close behind
    // it, so nothing clamps there.
    void account_gap_pictures(const Offer& o, int exp,
                              uint64_t gap_pics) {
        // Record the accounted seqs before seq tracking
        // advances past them: in-segment never_offered and
        // excluded-gap pictures alike, so a late arrival of
        // any of them reads reorder, never restart stream.
        record_gap_range(o, gap_pics);
        gap_pictures_ += gap_pics;
        uint64_t in_segment = 0;
        for (uint64_t k = 1; k <= gap_pics; ++k) {
            const double t = o.t_s -
                double(gap_pics + 1 - k) / kNominalFps;
            if (o.tear_live &&
                !(have_seg_start_ && t < seg_start_s_)) {
                ++in_segment;
                late_.add_missing(
                    t, exp, LateMissingClass::NeverOffered);
            }
        }
        if (in_segment > 0) {
            expected_slots_ += in_segment * uint64_t(exp);
            counted_slots_ += in_segment * uint64_t(exp);
            missing_by_class_[
                int(LateMissingClass::NeverOffered)] +=
                in_segment * uint64_t(exp);
        }
        excluded_gap_slots_ +=
            (gap_pics - in_segment) * uint64_t(exp);
        if (anchor_started_) {
            anchor_accounted_pics_ += gap_pics;
            anchor_accounted_slots_ += gap_pics * uint64_t(exp);
        }
    }
    // Seq learned on an entered entry's other half (unknown
    // early, known whole): gap + anchor + seq tracking once.
    // Reorder/break seqs leave tracking untouched (the entry
    // is already the commitment; a whole revealing an epoch
    // restart mid-entry must not segment its own picture
    // away) and read loud in the anchor if they mislead it.
    void clear_presumed_since_seq() {
        // pics_since_seq_ just reset by a known seq: no open
        // entry or excluded record is a presumed filler in
        // the span any more, so a later seq reveal on any of
        // them must not apply the presumed-filler correction
        // a second time.
        for (auto& kv : open_) kv.second.presumed_since_seq = false;
        for (auto& rec : excluded_) rec.presumed_since_seq = false;
    }
    void account_known_seq_on_update(Entry& e, const Offer& o) {
        SeqStep step = classify_seq(o);
        if (step.kind == SeqStep::Reorder ||
            step.kind == SeqStep::Break)
            return;
        if (e.presumed_since_seq && step.delta > 0) {
            // This entry was counted in pics_since_seq_ as a
            // presumed filler, but it is the revealing
            // picture itself: the other unknown pictures
            // fill the span, this one ends it. Without the
            // correction the gap undercounts by one (seq 10,
            // unknown early, whole seq 15 counted gap 12-14
            // and left seq 11 unaccounted, anchor loud).
            const int64_t g =
                step.delta - 1 - (pics_since_seq_ - 1);
            step.gap_pics = g > 0 ? uint64_t(g) : 0;
            step.kind = g > 0 ? SeqStep::Gap : SeqStep::Next;
        }
        const int exp = valid_expected(o.expected) ? o.expected
                                                   : e.expected;
        if (!anchor_started_ && !have_last_seq_) {
            // First known seq in the segment is this picture.
            anchor_started_ = true;
            anchor_first_ = anchor_last_ = o.seq;
            anchor_expected_slots_ += uint64_t(e.expected);
            anchor_accounted_pics_ += 1;
            anchor_accounted_slots_ += uint64_t(e.expected);
            e.anchor_counted = true;
            e.anchor_slots = e.expected;
        } else if (anchor_started_ && e.anchor_counted) {
            if (step.gap_pics > 0) {
                // Entry was the TEAR-live commitment; a
                // degraded whole revealing the gap does not
                // reclassify it excluded.
                Offer g = o;
                g.tear_live = true;
                account_gap_pictures(g, exp, step.gap_pics);
            }
            if (step.delta > 0) {
                anchor_last_ += step.delta;
                // This picture's expected slots were already
                // anchor-counted at entry (presumed seq);
                // only the gap pictures are fresh expected.
                anchor_expected_slots_ +=
                    step.gap_pics * uint64_t(exp);
            }
        } else {
            return;  // anchor started without this picture: loud
        }
        last_seq_raw_ = o.seq;
        last_seq_unwrapped_ = anchor_last_;
        last_seq_pts_ = o.pts;
        have_last_seq_ = true;
        pics_since_seq_ = 0;
        clear_presumed_since_seq();
        prune_gap_ranges();
        last_pts_ = o.pts;
        have_last_pts_ = true;
    }
    // Account one distinct picture (entered or excluded)
    // plus any gap it reveals, against the seq-span anchor.
    // Gap pictures revealed by a TEAR-live offer count
    // never_offered in the denominator, backdated over the
    // seconds they occurred; revealed by an excluded offer
    // they count excluded_gap slots, accounted in the
    // anchor, never in the denominator.
    OfferResult account_and_maybe_enter(const Offer& o, int exp,
                                        const SeqStep& step) {
        // Anchor start with seq tracking but no span yet
        // (the span normally survives seq-surviving closes
        // with the presumed fillers; this is the belt for a
        // span that never started): a gap or an unknown-seq
        // picture anchors the span at the first picture
        // after the last known seq, so pre-segment gap
        // pictures are excluded-gap anchor-accounted in the
        // snapshot instead of vanishing from both span and
        // denominator. The extension below then adds the
        // fresh span slots.
        if (!anchor_started_ && have_last_seq_ &&
            (step.gap_pics > 0 || o.seq <= 0)) {
            anchor_started_ = true;
            anchor_first_ = last_seq_unwrapped_ + 1;
            anchor_last_ = last_seq_unwrapped_;
        }
        if (step.gap_pics > 0)
            account_gap_pictures(o, exp, step.gap_pics);
        // Anchor span extension / start.
        if (o.seq > 0) {
            if (!anchor_started_) {
                anchor_started_ = true;
                anchor_first_ = anchor_last_ =
                    have_last_seq_
                        ? last_seq_unwrapped_ + step.delta
                        : o.seq;
                anchor_expected_slots_ += uint64_t(exp);
            } else if (step.delta > 0) {
                anchor_last_ += step.delta;
                // Unknown-seq pictures already presumed part
                // of this span in expected slots.
                const int64_t fresh = step.delta - pics_since_seq_;
                if (fresh > 0)
                    anchor_expected_slots_ +=
                        uint64_t(fresh) * uint64_t(exp);
            }
            last_seq_raw_ = o.seq;
            last_seq_unwrapped_ = anchor_last_;
            last_seq_pts_ = o.pts;
            have_last_seq_ = true;
            pics_since_seq_ = 0;
            clear_presumed_since_seq();
            prune_gap_ranges();
        } else if (anchor_started_) {
            // Unknown-seq picture presumed the next seq; gap
            // pictures a pts jump revealed are also since the
            // last known seq, so the next known delta does
            // not gap-count them a second time.
            pics_since_seq_ += int64_t(step.gap_pics) + 1;
            anchor_expected_slots_ +=
                (step.gap_pics + 1) * uint64_t(exp);
        }
        last_pts_ = o.pts;
        have_last_pts_ = true;
        if (anchor_started_) {
            ++anchor_accounted_pics_;
            anchor_accounted_slots_ += uint64_t(exp);
        }
        if (!o.tear_live) {
            ++excluded_offers_;
            excluded_slots_ += uint64_t(exp);
            remember_excluded(o.pts, o.seq, exp, anchor_started_,
                              o.seq <= 0 && anchor_started_);
            return OfferResult::Excluded;
        }
        bool from_excluded = false;
        if (ExcludedRecord* excl = find_excluded(o.pts, o.seq)) {
            from_excluded = true;
            // Counted excluded on its first half, entered on
            // this one (degraded early, restored whole;
            // unknown seq on either half dedupes by pts):
            // un-count the exclusion at its ORIGINAL exp so
            // the picture counts once, in the denominator,
            // and a strip-count change between halves moves
            // the anchor expected slots to the whole truth.
            const ExcludedRecord rec = *excl;
            forget_excluded(o.pts, o.seq);
            if (excluded_offers_ > 0) --excluded_offers_;
            excluded_slots_ -=
                excluded_slots_ >= uint64_t(rec.exp)
                    ? uint64_t(rec.exp) : excluded_slots_;
            if (rec.anchor_counted) {
                if (anchor_accounted_pics_ > 0)
                    --anchor_accounted_pics_;
                anchor_accounted_slots_ -=
                    anchor_accounted_slots_ >= uint64_t(rec.exp)
                        ? uint64_t(rec.exp)
                        : anchor_accounted_slots_;
                anchor_expected_slots_ = uint64_t(
                    int64_t(anchor_expected_slots_) + exp -
                    rec.exp);
                if (o.seq <= 0) {
                    // This unknown-seq offer was presumed the
                    // NEXT seq in account above; it is the
                    // excluded picture itself, so revert the
                    // presumption (span + expected slots).
                    if (pics_since_seq_ > 0) --pics_since_seq_;
                    anchor_expected_slots_ -=
                        anchor_expected_slots_ >= uint64_t(exp)
                            ? uint64_t(exp)
                            : anchor_expected_slots_;
                }
            }
        }
        const OfferResult res =
            enter(o, expected_for(o), anchor_started_);
        // Unknown-seq entry just counted in pics_since_seq_
        // above (excluded->entered reverted that count, so
        // it is not presumed): mark it for gap sizing when
        // its other half reveals the seq.
        if (o.seq <= 0 && anchor_started_ && !from_excluded)
            open_[o.pts].presumed_since_seq = true;
        return res;
    }
    OfferResult enter(const Offer& o, int exp, bool anchor_counted) {
        Entry e;
        e.pts = o.pts;
        e.seq = o.seq;
        e.expected = exp;
        e.t_offer_s = o.t_s;
        e.early_offered = o.early;
        e.whole_offered = !o.early;
        e.anchor_counted = anchor_counted;
        e.anchor_slots = anchor_counted ? exp : 0;
        copy_snapshot(e, o);
        open_.emplace(o.pts, e);
        expected_slots_ += uint64_t(exp);
        pending_slots_ += uint64_t(exp);
        return OfferResult::Entered;
    }
    using ResolvedKey = std::pair<uint64_t, int64_t>;
    struct KeyHash {
        size_t operator()(const ResolvedKey& k) const {
            return std::hash<uint64_t>{}(k.first * 0x9e3779b97f4a7c15ull ^
                                         uint64_t(k.second + 1));
        }
    };
    bool resolved_contains(uint64_t pts, int64_t seq) const {
        if (seq >= 0) return resolved_.count({pts, seq}) != 0;
        // Seq unknown: any resolved entry with this pts in
        // the ring counts (duplicate diagnostic either way).
        for (const auto& k : resolved_order_)
            if (k.first == pts) return true;
        return false;
    }
    // Excluded pictures, deduped by pts with seq unknown on
    // either half matching (excluded unknown-seq early +
    // TEAR known-seq whole is one picture). The record keeps
    // the exp and anchor contribution it was counted with,
    // so un-counting on entry is exact even across a
    // strip-count change between halves. Two known seqs on
    // one pts are two pictures (pts reuse), never merged.
    struct ExcludedRecord {
        uint64_t pts = 0;
        int64_t seq = -1;
        int exp = 0;
        bool anchor_counted = false;
        // Unknown-seq excluded picture counted in
        // pics_since_seq_ as a presumed filler; when its
        // other half reveals the seq it is the gap's
        // endpoint, so gap sizing corrects for it (entered
        // and excluded-whole paths alike). Cleared when a
        // known seq resets pics_since_seq_.
        bool presumed_since_seq = false;
    };
    ExcludedRecord* find_excluded(uint64_t pts, int64_t seq) {
        // Reverse: the other half is the recent record.
        for (auto it = excluded_.rbegin(); it != excluded_.rend();
             ++it)
            if (it->pts == pts &&
                (seq <= 0 || it->seq <= 0 || it->seq == seq))
                return &*it;
        return nullptr;
    }
    void remember_excluded(uint64_t pts, int64_t seq, int exp,
                           bool anchor_counted,
                           bool presumed_since_seq) {
        if (find_excluded(pts, seq)) return;
        excluded_.push_back({pts, seq, exp, anchor_counted,
                             presumed_since_seq});
        while (excluded_.size() > kResolvedRing)
            excluded_.pop_front();
    }
    void forget_excluded(uint64_t pts, int64_t seq) {
        for (auto it = excluded_.begin(); it != excluded_.end();
             ++it)
            if (it->pts == pts &&
                (seq <= 0 || it->seq <= 0 || it->seq == seq)) {
                excluded_.erase(it);
                return;
            }
    }
    // Seq learned on an excluded picture's other half
    // (unknown excluded early, known excluded whole): gap +
    // anchor + seq tracking once, presumed-filler correction
    // included - the excluded twin of
    // account_known_seq_on_update. Without it the gap is
    // revealed by the NEXT picture instead, mislabelled in
    // the gap range (the excluded picture's own seq recorded
    // gap-accounted, the true first gap seq unrecorded) and
    // classified by that picture's mode, not this one's.
    // Reorder/break seqs leave tracking untouched and read
    // loud in the anchor if they mislead it.
    void account_known_seq_on_excluded_update(
        ExcludedRecord& rec, const Offer& o) {
        SeqStep step = classify_seq(o);
        if (step.kind == SeqStep::Reorder ||
            step.kind == SeqStep::Break)
            return;
        if (rec.presumed_since_seq && step.delta > 0 &&
            pics_since_seq_ > 0) {
            const int64_t g =
                step.delta - 1 - (pics_since_seq_ - 1);
            step.gap_pics = g > 0 ? uint64_t(g) : 0;
            step.kind = g > 0 ? SeqStep::Gap : SeqStep::Next;
        }
        const int exp = valid_expected(o.expected) ? o.expected
                                                   : rec.exp;
        if (!anchor_started_ && !have_last_seq_) {
            // First known seq in the segment is this picture.
            anchor_started_ = true;
            anchor_first_ = anchor_last_ = o.seq;
            anchor_expected_slots_ += uint64_t(rec.exp);
            anchor_accounted_pics_ += 1;
            anchor_accounted_slots_ += uint64_t(rec.exp);
            rec.anchor_counted = true;
        } else if (anchor_started_ && rec.anchor_counted) {
            if (step.gap_pics > 0)
                account_gap_pictures(o, exp, step.gap_pics);
            if (step.delta > 0) {
                anchor_last_ += step.delta;
                // This picture's slots were already
                // anchor-counted at its first half (presumed
                // seq); only the gap pictures are fresh.
                anchor_expected_slots_ +=
                    step.gap_pics * uint64_t(exp);
            }
        } else {
            return;  // anchor started without this picture: loud
        }
        last_seq_raw_ = o.seq;
        last_seq_unwrapped_ = anchor_last_;
        last_seq_pts_ = o.pts;
        have_last_seq_ = true;
        pics_since_seq_ = 0;
        clear_presumed_since_seq();
        prune_gap_ranges();
        last_pts_ = o.pts;
        have_last_pts_ = true;
    }
    void remember_resolved(uint64_t pts, int64_t seq) {
        const ResolvedKey k{pts, seq};
        if (!resolved_.insert(k).second) return;
        resolved_order_.push_back(k);
        while (resolved_order_.size() > kResolvedRing) {
            resolved_.erase(resolved_order_.front());
            resolved_order_.pop_front();
        }
    }

    LateFraction late_;
    std::unordered_map<uint64_t, Entry> open_;
    std::unordered_set<ResolvedKey, KeyHash> resolved_;
    std::deque<ResolvedKey> resolved_order_;
    std::deque<ExcludedRecord> excluded_;
    uint64_t seg_id_ = 0;
    double seg_start_s_ = 0;
    bool have_seg_start_ = false;  // a close set seg_start_s_
    // Candidate reorder runs (epoch-restart stream
    // detection); see handle_reorder.
    std::deque<ReorderRun> reorder_runs_;
    // Gap-accounted seqs (unwrapped ranges), pts-inferred
    // gap pts ranges + late-arrival half dedupe; see
    // record_gap_range / handle_reorder.
    std::deque<std::pair<int64_t, int64_t>> gap_ranges_;
    std::deque<std::pair<uint64_t, uint64_t>> pts_gap_ranges_;
    std::deque<std::pair<uint64_t, int64_t>> gap_late_seen_;
    int last_known_expected_ = 4;
    uint64_t expected_slots_ = 0, counted_slots_ = 0;
    uint64_t present_slots_ = 0, pending_slots_ = 0;
    uint64_t missing_by_class_[kLateMissingClasses] = {};
    uint64_t excluded_offers_ = 0, excluded_slots_ = 0;
    uint64_t excluded_gap_slots_ = 0, excluded_reorder_ = 0;
    // Seq-span anchor. The span, pics_since_seq_ presumed
    // fillers and accounting survive seq-surviving closes
    // with seq tracking (epoch-reset closes clear them);
    // the baselines make the mismatch read per-segment.
    bool anchor_started_ = false;
    int64_t anchor_first_ = 0, anchor_last_ = 0;
    int64_t pics_since_seq_ = 0;
    uint64_t anchor_accounted_pics_ = 0;
    uint64_t anchor_expected_slots_ = 0, anchor_accounted_slots_ = 0;
    int64_t anchor_baseline_pics_ = 0, anchor_baseline_slots_ = 0;
    bool have_last_seq_ = false, have_last_pts_ = false;
    int64_t last_seq_raw_ = -1;        // 1..65535, 0 unknown
    int64_t last_seq_unwrapped_ = 0;   // modulo-unwrapped
    uint64_t last_seq_pts_ = 0;  // pts of the last known seq
    uint64_t last_pts_ = 0;
    uint64_t dup_resolutions_ = 0, unknown_resolutions_ = 0;
    uint64_t dup_offers_ = 0, seq_breaks_ = 0, gap_pictures_ = 0;
    uint64_t expected_fallbacks_ = 0, assignment_dups_ = 0;
    SegmentSnapshot last_closed_;
    bool closed_pending_ = false;
};

}  // namespace display
