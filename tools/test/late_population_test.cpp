// Late survivorship ledger (display/late_population.hpp,
// run113): entry at screen offer while TEAR-live, exactly-once
// per picture/strip, seq-gap never_offered, segment-close
// excluded_epoch (never seeded missing into the next
// segment), class-tagged missing, watchdog on missing-heavy
// windows. Each named timeline is a run112 vanishing shape.
#include "display/late_population.hpp"
#include "display/late_target.hpp"

#include <cmath>
#include <cstdio>
#include <string>

namespace {
int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { ++failures; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

using namespace display;
using Pop = LatePopulation;
using Kind = Pop::ResolveKind;
using Cls = LateMissingClass;

Pop::Offer offer(double t, uint64_t pts, int64_t seq,
                 bool early = true, bool tear_live = true,
                 int expected = 4) {
    Pop::Offer o;
    o.t_s = t; o.pts = pts; o.seq = seq;
    o.early = early; o.tear_live = tear_live;
    o.expected = expected; o.height = 1080;
    o.dec_end_us = uint64_t(t * 1e6);
    for (int i = 0; i < 4; ++i) {
        o.rows[i] = uint32_t(i * 270);
        o.done_us[i] = early && i > 0 ? 0 : o.dec_end_us;
    }
    return o;
}
Pop::Resolution resolve(double t, uint64_t pts, Kind kind,
                        int present = 4, double phase = 3000) {
    Pop::Resolution r;
    r.t_s = t; r.pts = pts; r.kind = kind;
    r.judged = present > 0;
    r.worst_us = phase;
    for (int i = 0; i < present && i < 4; ++i) {
        r.have[i] = true; r.phase_us[i] = phase;
    }
    return r;
}
unsigned missing_by(const LateFraction::Window& w, Cls c) {
    return w.strip_missing_by[int(c)];
}
}  // namespace

int main() {
    // never_early_shown_gap_counts_missing: seq 11,12 never
    // reach the screen (early never shown, whole never
    // offered); the seq-13 offer counts them never_offered.
    {
        Pop pop;
        CHECK(pop.offer(offer(0, 10, 10)) == Pop::OfferResult::Entered,
              "gap: first entered");
        CHECK(pop.resolve(resolve(0, 10, Kind::Adopted)), "gap: adopt");
        CHECK(pop.offer(offer(0.05, 13, 13)) == Pop::OfferResult::Entered,
              "gap: seq13 entered");
        const auto w = pop.fraction().window(0.99, 10);
        CHECK(pop.gap_pictures() == 2 &&
                  missing_by(w, Cls::NeverOffered) == 8 &&
                  w.strip_missing == 8 && w.strip_total == 12,
              "never_early_shown_gap_counts_missing gap %llu missing %u total %u",
              (unsigned long long)pop.gap_pictures(),
              w.strip_missing, w.strip_total);
        CHECK(pop.mismatch() == 0, "gap recon mismatch %lld",
              (long long)pop.mismatch());
    }

    // degraded_trip_between_early_and_whole_counts_once:
    // entered TEAR-live, whole arrives degraded (excluded
    // class must NOT apply - same entry), adopt resolves
    // once; a second resolve is a diagnostic only.
    {
        Pop pop;
        pop.offer(offer(0, 1, 1, true, true));
        CHECK(pop.offer(offer(0.01, 1, 1, false, false)) ==
                  Pop::OfferResult::Updated,
              "degraded trip: whole updates entered entry");
        CHECK(pop.excluded_offers() == 0, "degraded trip: not excluded");
        CHECK(pop.resolve(resolve(0.01, 1, Kind::Adopted)),
              "degraded trip: adopt resolves");
        CHECK(!pop.resolve(resolve(0.02, 1, Kind::Adopted)),
              "degraded trip: second resolve refused");
        const auto w = pop.fraction().window(0.99, 10);
        CHECK(w.strip_total == 4 && w.strip_n == 4 &&
                  pop.duplicate_resolutions() == 1,
              "degraded_trip_between_early_and_whole_counts_once total %u dup %llu",
              w.strip_total,
              (unsigned long long)pop.duplicate_resolutions());
    }

    // early_overwritten_by_own_whole: same entry completing,
    // no overwritten missing, no duplicate entry.
    {
        Pop pop;
        pop.offer(offer(0, 5, 5, true));
        CHECK(pop.offer(offer(0.01, 5, 5, false)) ==
                  Pop::OfferResult::Updated,
              "own whole: updated");
        pop.resolve(resolve(0.01, 5, Kind::Adopted));
        const auto w = pop.fraction().window(0.99, 10);
        CHECK(w.strip_total == 4 && w.strip_missing == 0 &&
                  pop.duplicate_offers() == 0,
              "early_overwritten_by_own_whole total %u missing %u",
              w.strip_total, w.strip_missing);
    }

    // early_overwritten_by_next_early_per_slot: strip 0 was
    // present (judged), strips 1-3 absent overwritten - not
    // all-4 missing, not vanished.
    {
        Pop pop;
        pop.offer(offer(0, 1, 1, true));
        pop.set_assignment(1, 20000, false, false);
        CHECK(pop.resolve(resolve(0.01, 1, Kind::Overwritten, 1)),
              "overwrite per-slot resolve");
        pop.offer(offer(0.02, 2, 2, true));
        const auto w = pop.fraction().window(0.99, 10);
        CHECK(w.strip_n == 1 && w.strip_missing == 3 &&
                  missing_by(w, Cls::Overwritten) == 3 &&
                  w.pic_superseded == 1,
              "early_overwritten_by_next_early_per_slot n %u missing %u",
              w.strip_n, w.strip_missing);
    }

    // nonfront_early_superseded: early shown via the commit
    // path (not front), next early shown before whole adopt:
    // present strip judged, absent superseded_absent.
    {
        Pop pop;
        pop.offer(offer(0, 1, 1, true));
        pop.set_assignment(1, 20000, false, false);
        CHECK(pop.mark_shown(1), "nonfront shown marked");
        pop.offer(offer(0.02, 2, 2, true));
        pop.mark_shown(2);
        CHECK(pop.resolve(resolve(0.02, 1, Kind::Superseded, 1)),
              "nonfront supersede resolve");
        const auto w = pop.fraction().window(0.99, 10);
        CHECK(w.strip_n == 1 &&
                  missing_by(w, Cls::SupersededAbsent) == 3,
              "nonfront_early_superseded n %u sup-absent %u",
              w.strip_n, missing_by(w, Cls::SupersededAbsent));
    }

    // partial_present_not_missing: 3 present + 1 absent is
    // 1 missing slot, never the whole picture missing.
    {
        Pop pop;
        pop.offer(offer(0, 1, 1, false));
        pop.resolve(resolve(0, 1, Kind::Adopted, 3));
        const auto w = pop.fraction().window(0.99, 10);
        CHECK(w.strip_n == 3 && w.strip_missing == 1 &&
                  missing_by(w, Cls::Unjudged) == 1 &&
                  std::fabs(w.strip_late_frac - 0.25) < 1e-9,
              "partial_present_not_missing n %u missing %u frac %.3f",
              w.strip_n, w.strip_missing, w.strip_late_frac);
    }

    // strip_count_change_uses_picture_expected: each picture
    // contributes its own expected slots; gap pictures use
    // the current entry's expected; whole-offer expected
    // correction adjusts the entry before resolve.
    {
        Pop pop;
        pop.offer(offer(0, 1, 1, false, true, 2));
        pop.resolve(resolve(0, 1, Kind::Adopted, 2));
        pop.offer(offer(0.02, 2, 2, true, true, 2));
        CHECK(pop.offer(offer(0.03, 2, 2, false, true, 4)) ==
                  Pop::OfferResult::Updated,
              "strip count: whole updates");
        pop.resolve(resolve(0.03, 2, Kind::Adopted, 4));
        pop.offer(offer(0.05, 4, 4, true, true, 2));  // gap seq 3
        const auto w = pop.fraction().window(0.99, 10);
        CHECK(w.strip_total == 2 + 4 + 2 &&
                  missing_by(w, Cls::NeverOffered) == 2 &&
                  pop.mismatch() == 0,
              "strip_count_change_uses_picture_expected total %u gap-missing %u",
              w.strip_total, missing_by(w, Cls::NeverOffered));
        // Invalid expected falls back to last-known, counted.
        Pop pop2;
        pop2.offer(offer(0, 1, 1, false, true, 0));
        CHECK(pop2.expected_fallbacks() == 1 &&
                  pop2.expected_slots() == 4,
              "expected fallback counted, last-known used");
    }

    // reset_straddle_not_missing_in_new_segment: pending at
    // close is excluded_epoch in the closing snapshot; the
    // straddle adopt feeds nothing into the new segment.
    {
        Pop pop;
        pop.offer(offer(0, 1, 1, true));
        const auto snap = pop.close_segment(LateSegReason::Config, 0.01);
        CHECK(snap.excluded_epoch_slots == 4 &&
                  snap.pending_open == 1 && snap.mismatch == 0 &&
                  snap.counted_slots == 0,
              "reset straddle snapshot excl-epoch %llu mismatch %lld",
              (unsigned long long)snap.excluded_epoch_slots,
              (long long)snap.mismatch);
        CHECK(!pop.resolve(resolve(0.02, 1, Kind::Adopted)),
              "reset straddle adopt refused");
        const auto w = pop.fraction().window(0.99, 10);
        CHECK(w.strip_total == 0 && w.strip_missing == 0 &&
                  pop.expected_slots() == 0 && pop.mismatch() == 0,
              "reset_straddle_not_missing_in_new_segment total %u",
              w.strip_total);
    }

    // pts_zero_and_reuse_epoch: pts 0 is a real picture (the
    // old sentinel vanished it); reuse after an epoch close
    // enters fresh; pts returning to 0 mid-epoch breaks.
    {
        Pop pop;
        CHECK(pop.offer(offer(0, 0, 1, false)) ==
                  Pop::OfferResult::Entered,
              "pts0 entered, not sentinel");
        pop.resolve(resolve(0, 0, Kind::Adopted));
        pop.close_segment(LateSegReason::SourceChange, 0.01);
        CHECK(pop.offer(offer(0.02, 0, 1, false)) ==
                  Pop::OfferResult::Entered,
              "pts0 reuse epoch entered");
        pop.resolve(resolve(0.02, 0, Kind::Adopted));
        const auto w = pop.fraction().window(0.99, 10);
        CHECK(w.strip_total == 4 && pop.mismatch() == 0,
              "pts_zero_and_reuse_epoch total %u", w.strip_total);
        Pop pop2;
        pop2.offer(offer(0, 7, 7, false));
        pop2.resolve(resolve(0, 7, Kind::Adopted));
        pop2.offer(offer(0.02, 0, 8, false));
        CHECK(pop2.seq_breaks() == 1 &&
                  pop2.last_closed().reason == LateSegReason::SeqBreak,
              "pts0 mid-epoch return breaks segment");
    }

    // flush_link_loss_resolve_pending: pending entries
    // resolve as excluded_epoch at flush/link-loss close,
    // books balance, new segment starts empty.
    {
        Pop pop;
        pop.offer(offer(0, 1, 1, true));
        pop.offer(offer(0.01, 2, 2, true));
        pop.resolve(resolve(0.01, 1, Kind::Superseded, 1));
        const auto snap = pop.close_segment(LateSegReason::Flush, 0.02);
        CHECK(snap.pending_open == 1 &&
                  snap.excluded_epoch_slots == 4 &&
                  snap.counted_slots == 4 && snap.mismatch == 0,
              "flush_link_loss_resolve_pending pending %llu excl %llu counted %llu",
              (unsigned long long)snap.pending_open,
              (unsigned long long)snap.excluded_epoch_slots,
              (unsigned long long)snap.counted_slots);
        CHECK(pop.pending_open() == 0 && pop.mismatch() == 0,
              "flush new segment empty");
    }

    // gated_degraded_segmented: non-TEAR-live offers are
    // excluded counted (slots named, denominator untouched),
    // seq tracking prevents a fake gap on restore, and a
    // TEAR toggle close snapshots the exclusions.
    {
        Pop pop;
        for (int i = 1; i <= 5; ++i)
            CHECK(pop.offer(offer(i * 0.01, i, i, false, false)) ==
                      Pop::OfferResult::Excluded,
                  "gated/degraded offer excluded");
        CHECK(pop.excluded_offers() == 5 &&
                  pop.excluded_slots() == 20 &&
                  pop.expected_slots() == 0,
              "gated_degraded excluded counted offers %llu slots %llu",
              (unsigned long long)pop.excluded_offers(),
              (unsigned long long)pop.excluded_slots());
        CHECK(pop.offer(offer(0.06, 6, 6, true, true)) ==
                  Pop::OfferResult::Entered,
              "restore entered");
        CHECK(pop.gap_pictures() == 0,
              "no invented gap across excluded stretch");
        const auto snap =
            pop.close_segment(LateSegReason::TearToggle, 0.07);
        CHECK(snap.excluded_offers == 5 &&
                  snap.excluded_epoch_slots == 4 &&
                  snap.mismatch == 0,
              "gated_degraded_segmented snapshot");
    }

    // debug_off_identical (population API level): the ledger
    // takes no debug flag, so identical timelines feed
    // identical populations whatever the harness's debug
    // state - there is no flag in the API to diverge on.
    {
        auto run_timeline = [](bool debug_on) {
            (void)debug_on;  // API has no debug input
            Pop pop;
            for (int i = 1; i <= 60; ++i) {
                pop.offer(offer(i / 60.0, i, i, true));
                if (i % 7 == 0)
                    pop.resolve(resolve(i / 60.0, i,
                                        Kind::Superseded, 1));
                else
                    pop.resolve(resolve(i / 60.0, i,
                                        Kind::Adopted, 4,
                                        i % 5 == 0 ? -1000 : 3000));
            }
            return pop;
        };
        Pop a = run_timeline(true), b = run_timeline(false);
        const auto wa = a.fraction().window(1.99, 10);
        const auto wb = b.fraction().window(1.99, 10);
        CHECK(wa.strip_total == wb.strip_total &&
                  wa.strip_n == wb.strip_n &&
                  wa.strip_missing == wb.strip_missing &&
                  wa.strip_late == wb.strip_late &&
                  a.mismatch() == b.mismatch() &&
                  a.counted_slots() == b.counted_slots(),
              "debug_off_identical total %u/%u missing %u/%u",
              wa.strip_total, wb.strip_total,
              wa.strip_missing, wb.strip_missing);
    }

    // alias_ambiguous_missing_once: censored all-slots
    // missing ambiguous, present phases never judged early,
    // duplicate resolution feeds nothing more.
    {
        Pop pop;
        pop.offer(offer(0, 1, 1, true));
        pop.set_assignment(1, 20000, true, false);
        auto r = resolve(0.01, 1, Kind::Ambiguous, 4, 15000);
        CHECK(pop.resolve(r), "ambiguous resolve");
        CHECK(!pop.resolve(r), "ambiguous duplicate refused");
        const auto w = pop.fraction().window(0.99, 10);
        CHECK(w.strip_n == 0 && w.strip_missing == 4 &&
                  missing_by(w, Cls::Ambiguous) == 4 &&
                  w.strip_late_frac == 1.0 && w.pic_missing == 1,
              "alias_ambiguous_missing_once n %u missing %u frac %.2f",
              w.strip_n, w.strip_missing, w.strip_late_frac);
    }

    // recon_mismatch_loud: a resolution whose expected
    // disagrees with the entry leaves mismatch != 0 in the
    // live ledger and the closing snapshot; the next segment
    // reads 0 again (transition both ways is loggable).
    {
        Pop pop;
        pop.offer(offer(0, 1, 1, false, true, 4));
        auto r = resolve(0, 1, Kind::Adopted, 2);
        r.expected = 2;  // caller judged 2 of 4 slots
        pop.resolve(r);
        CHECK(pop.mismatch() == 2,
              "recon_mismatch_loud live mismatch %lld",
              (long long)pop.mismatch());
        const auto snap = pop.close_segment(LateSegReason::Jump, 0.01);
        CHECK(snap.mismatch == 2 && pop.mismatch() == 0,
              "recon mismatch snapshot %lld, new segment 0",
              (long long)snap.mismatch);
    }

    // watchdog_missing_over_10pct: missing-heavy window is
    // fit-invalid (missing cap unchanged) but watchdog-valid,
    // and the sign watchdog disarms on it. Fit gates hold.
    {
        LateFraction lf;
        lf.set_expected_strips(4);
        // 60 s at 60 fps x 4 strips; 20% of slots missing.
        for (int i = 0; i < 3600; ++i) {
            const double t = i / 60.0;
            if (i % 5 == 0)
                lf.add_missing(t, 4, Cls::NeverOffered);
            else {
                for (int si = 0; si < 4; ++si)
                    lf.add_strip(t, 3000, true, si);
                lf.add_adopted(t, 3000, false);
            }
        }
        const auto w = lf.window(59.99, 60);
        CHECK(!w.valid && w.watchdog_valid &&
                  w.strip_missing_frac > 0.10 &&
                  w.strip_late_frac > 0.03,
              "watchdog window valid %d watchdog %d missing-frac %.3f late %.3f",
              w.valid, w.watchdog_valid, w.strip_missing_frac,
              w.strip_late_frac);
        LateTarget lt;
        lt.set_mode(1);
        // Drive offset negative on a clean fit first.
        LateTarget::Input in;
        in.tear_racing = true; in.inner_settled = true;
        in.strip_window_valid = true; in.strip_watchdog_valid = true;
        in.strip_fill = 1.0; in.strip_total = 14400;
        in.strip_late_frac = 0.0;
        in.strip_fit_valid = true;
        in.strip_fit_raw_offset_us = -1000;
        in.strip_fit_n = 2400; in.strip_fit_fill = 1.0;
        in.strip_fit_tail_n = 100;
        for (int i = 0; i < 4; ++i) { in.now_s = i * 5; lt.tick(in); }
        CHECK(lt.offset_us() < 0, "watchdog setup offset %.0f",
              lt.offset_us());
        // Missing-heavy: fit-invalid, watchdog-valid, late
        // far above target with negative offset -> disarm.
        in.now_s = 20;
        in.strip_window_valid = w.valid;
        in.strip_watchdog_valid = w.watchdog_valid;
        in.strip_fill = w.strip_fill;
        in.strip_total = w.strip_total;
        in.strip_late_frac = w.strip_late_frac;
        in.strip_fit_valid = false;
        const auto out = lt.tick(in);
        CHECK(out.state == LateTarget::State::WatchdogDisarm,
              "watchdog_missing_over_10pct state %s",
              LateTarget::state_name(out.state));
        // Fit gate unchanged: missing >10% still holds fit.
        LateTarget lt2;
        lt2.set_mode(5);
        in.strip_fit_valid = true;
        in.strip_fit_missing_frac = 0.20;
        in.strip_fit_unreachable = false;
        in.strip_late_frac = 0.05;
        const auto out2 = lt2.tick(in);
        CHECK(out2.state == LateTarget::State::Holding &&
                  std::string(out2.hold_reason) == "fit-missing-heavy",
              "fit missing-heavy gate unchanged: %s", out2.hold_reason);
    }

    // seq_break_no_invented_slots: delta past the
    // bench-tunable bound and backwards seq both break the
    // segment with no never_offered invention.
    {
        Pop pop;
        pop.offer(offer(0, 1, 1, false));
        pop.resolve(resolve(0, 1, Kind::Adopted));
        pop.offer(offer(20, 2, 2 + Pop::kSeqGapMax + 1, false));
        CHECK(pop.seq_breaks() == 1 && pop.gap_pictures() == 0 &&
                  pop.last_closed().reason == LateSegReason::SeqBreak &&
                  pop.last_closed().counted_slots == 4,
              "seq_break_no_invented_slots breaks %llu gap %llu",
              (unsigned long long)pop.seq_breaks(),
              (unsigned long long)pop.gap_pictures());
        Pop::SegmentSnapshot closed;
        CHECK(pop.take_closed_snapshot(closed) &&
                  closed.reason == LateSegReason::SeqBreak,
              "seq break snapshot takeable for log line");
        Pop pop2;
        pop2.offer(offer(0, 10, 10, false));
        pop2.resolve(resolve(0, 10, Kind::Adopted));
        // Backwards magnitude 5 <= bound is reorder now
        // (gap_picture_late_arrival_not_double_counted);
        // large backwards still breaks.
        CHECK(pop2.offer(offer(0.02, 11, 5, false)) ==
                  Pop::OfferResult::Reorder &&
                  pop2.seq_breaks() == 0,
              "small backwards seq is reorder, no break");
        Pop pop2b;
        pop2b.offer(offer(0, 1000, 1000, false));
        pop2b.resolve(resolve(0, 1000, Kind::Adopted));
        pop2b.offer(offer(0.02, 11, 5, false));  // backwards 995
        CHECK(pop2b.seq_breaks() == 1 && pop2b.gap_pictures() == 0,
              "large backwards seq breaks, no invented slots");
        // Boundary: delta == bound infers, bound+1 breaks.
        Pop pop3;
        pop3.offer(offer(0, 1, 1, false));
        pop3.resolve(resolve(0, 1, Kind::Adopted));
        pop3.offer(offer(10, 2, 1 + Pop::kSeqGapMax, false));
        CHECK(pop3.seq_breaks() == 0 &&
                  pop3.gap_pictures() ==
                      uint64_t(Pop::kSeqGapMax - 1),
              "seq delta at bound infers gap %llu",
              (unsigned long long)pop3.gap_pictures());
    }

    // duplicate_resolution_no_double: second resolution and
    // re-offer of a resolved picture feed nothing.
    {
        Pop pop;
        pop.offer(offer(0, 1, 1, false));
        pop.resolve(resolve(0, 1, Kind::Adopted, 4, -500));
        const auto w1 = pop.fraction().window(0.99, 10);
        CHECK(!pop.resolve(resolve(0.01, 1, Kind::Adopted)),
              "duplicate resolution refused");
        CHECK(pop.offer(offer(0.02, 1, 1, false)) ==
                  Pop::OfferResult::Duplicate,
              "resolved re-offer duplicate");
        const auto w2 = pop.fraction().window(0.99, 10);
        CHECK(w1.strip_total == w2.strip_total &&
                  w1.strip_late == w2.strip_late &&
                  pop.duplicate_resolutions() == 1 &&
                  pop.duplicate_offers() == 1 &&
                  pop.mismatch() == 0,
              "duplicate_resolution_no_double total %u/%u",
              w1.strip_total, w2.strip_total);
    }

    // Whole-only adopt + boundary-invalid + slices-missing
    // classes (screen paths the ledger must name).
    {
        Pop pop;
        pop.offer(offer(0, 1, 1, false));  // whole first, no early
        pop.set_assignment(1, 20000, false, false);
        CHECK(pop.resolve(resolve(0, 1, Kind::Adopted)),
              "whole-only adopt resolves");
        pop.offer(offer(0.02, 2, 2, true));
        pop.set_assignment(2, 0, false, false);  // no anchor
        pop.resolve(resolve(0.02, 2, Kind::BoundaryInvalid, 0));
        pop.offer(offer(0.04, 3, 3, false));
        auto r = resolve(0.04, 3, Kind::SlicesMissing, 0);
        r.judged = true; r.worst_us = -2000;
        pop.resolve(r);
        const auto w = pop.fraction().window(0.99, 10);
        CHECK(missing_by(w, Cls::BoundaryInvalid) == 4 &&
                  missing_by(w, Cls::SlicesMissing) == 4 &&
                  w.pic_adopted == 2 && w.pic_missing == 1 &&
                  pop.mismatch() == 0,
              "boundary/slices classes bnd %u slices %u",
              missing_by(w, Cls::BoundaryInvalid),
              missing_by(w, Cls::SlicesMissing));
    }


    // seq_wrap_65535_to_1_no_break: hdr_seq is uint16,
    // seq 0 reads unknown. 65535 -> unknown(0) -> 1 is
    // delta 2 with the unknown picture filling the span;
    // 65535 -> 1 directly is delta 2, one gap picture.
    {
        Pop pop;
        pop.offer(offer(0, 100, 65535, false));
        pop.resolve(resolve(0, 100, Kind::Adopted));
        pop.offer(offer(0.01, 101, -1, false));  // seq 0 unknown
        pop.resolve(resolve(0.01, 101, Kind::Adopted));
        CHECK(pop.offer(offer(0.02, 102, 1, false)) ==
                  Pop::OfferResult::Entered &&
                  pop.seq_breaks() == 0 && pop.gap_pictures() == 0 &&
                  pop.anchor_mismatch_pics() == 0,
              "seq_wrap_65535_to_1_no_break breaks %llu gap %llu anchor %lld",
              (unsigned long long)pop.seq_breaks(),
              (unsigned long long)pop.gap_pictures(),
              (long long)pop.anchor_mismatch_pics());
        Pop pop2;
        pop2.offer(offer(0, 100, 65535, false));
        pop2.resolve(resolve(0, 100, Kind::Adopted));
        pop2.offer(offer(0.02, 102, 1, false));
        const auto w = pop2.fraction().window(0.99, 10);
        CHECK(pop2.seq_breaks() == 0 && pop2.gap_pictures() == 1 &&
                  missing_by(w, Cls::NeverOffered) == 4 &&
                  pop2.anchor_mismatch_pics() == 0,
              "seq wrap direct: one gap pic, no break");
    }

    // direct_close_not_replayed_at_drain: direct close
    // returns its snapshot for printing and clears the
    // pending flag; only internal seq-break closes leave a
    // snapshot for the drain to take, exactly once.
    {
        Pop pop;
        pop.offer(offer(0, 1, 1, true));
        const auto snap = pop.close_segment(LateSegReason::Config, 0.01);
        Pop::SegmentSnapshot taken;
        CHECK(snap.valid && !pop.take_closed_snapshot(taken),
              "direct_close_not_replayed_at_drain");
        pop.offer(offer(0.02, 2, 2, false));
        pop.resolve(resolve(0.02, 2, Kind::Adopted));
        pop.offer(offer(20, 3, 2 + Pop::kSeqGapMax + 1, false));
        CHECK(pop.take_closed_snapshot(taken) &&
                  taken.reason == LateSegReason::SeqBreak &&
                  !pop.take_closed_snapshot(taken),
              "seq-break snapshot taken exactly once");
    }

    // Anchor independence: double-accounted picture (same
    // seq, different pts, entered twice) balances slot
    // recon but reads anchor-mismatch -1 pic / -4 slots.
    {
        Pop pop;
        pop.offer(offer(0, 1, 10, false));
        pop.resolve(resolve(0, 1, Kind::Adopted));
        pop.offer(offer(0.01, 2, 10, false));  // same seq again
        pop.resolve(resolve(0.01, 2, Kind::Adopted));
        CHECK(pop.mismatch() == 0 &&
                  pop.anchor_mismatch_pics() == -1 &&
                  pop.anchor_mismatch_slots() == -4,
              "anchor catches double account recon %lld anchor %lld/%lld",
              (long long)pop.mismatch(),
              (long long)pop.anchor_mismatch_pics(),
              (long long)pop.anchor_mismatch_slots());
        // Pending leak is named by oldest offer time.
        Pop pop2;
        pop2.offer(offer(5.0, 1, 1, true));
        CHECK(pop2.pending_oldest_offer_s() == 5.0,
              "pending-oldest-age anchor");
    }

    // gap_picture_late_arrival_not_double_counted: seq 12
    // counted never_offered when 13 reveals the gap; its
    // late arrival is excluded_reorder diag only.
    {
        Pop pop;
        pop.offer(offer(0, 11, 11, false));
        pop.resolve(resolve(0, 11, Kind::Adopted));
        pop.offer(offer(0.03, 13, 13, false));
        pop.resolve(resolve(0.03, 13, Kind::Adopted));
        const auto w1 = pop.fraction().window(0.99, 10);
        CHECK(pop.offer(offer(0.04, 12, 12, false)) ==
                  Pop::OfferResult::Reorder &&
                  pop.seq_breaks() == 0 &&
                  pop.excluded_reorder() == 1,
              "gap late arrival reorder, no break");
        const auto w2 = pop.fraction().window(0.99, 10);
        CHECK(w1.strip_total == w2.strip_total &&
                  w2.strip_missing == 4 &&
                  pop.anchor_mismatch_pics() == 0 &&
                  pop.mismatch() == 0,
              "gap_picture_late_arrival_not_double_counted total %u/%u",
              w1.strip_total, w2.strip_total);
    }

    // gap_revealed_by_excluded_offer_counted: excluded
    // offer reveals seq gap -> excluded_gap slots, anchor
    // accounted, denominator untouched; excluded future-seq
    // jump does not break or poison the next TEAR delta.
    {
        Pop pop;
        pop.offer(offer(0, 1, 1, false, false));
        pop.offer(offer(0.05, 4, 4, false, false));  // gap 2,3
        CHECK(pop.excluded_gap_slots() == 8 &&
                  pop.excluded_offers() == 2 &&
                  pop.expected_slots() == 0 &&
                  pop.anchor_mismatch_pics() == 0,
              "gap_revealed_by_excluded_offer_counted gap-slots %llu anchor %lld",
              (unsigned long long)pop.excluded_gap_slots(),
              (long long)pop.anchor_mismatch_pics());
        CHECK(pop.offer(offer(0.06, 5, 5, true, true)) ==
                  Pop::OfferResult::Entered &&
                  pop.gap_pictures() == 2 &&
                  pop.anchor_mismatch_pics() == 0,
              "restore after excluded gap: no invented gap");
        Pop pop2;
        pop2.offer(offer(0, 1, 1, false, false));
        pop2.offer(offer(0.01, 2, 10001, false, false));  // huge jump
        CHECK(pop2.seq_breaks() == 0 &&
                  pop2.anchor_mismatch_pics() > 0,
              "excluded future-seq: no break, anchor loud %lld",
              (long long)pop2.anchor_mismatch_pics());
        CHECK(pop2.offer(offer(0.02, 3, 10002, true, true)) ==
                  Pop::OfferResult::Entered &&
                  pop2.seq_breaks() == 0,
              "TEAR delta normal after excluded jump");
    }

    // excluded_halves_counted_once: early+whole excluded
    // halves dedupe to one picture; degraded early then
    // restored TEAR whole counts once, in the denominator.
    {
        Pop pop;
        pop.offer(offer(0, 1, 1, true, false));
        CHECK(pop.offer(offer(0.01, 1, 1, false, false)) ==
                  Pop::OfferResult::Duplicate &&
                  pop.excluded_offers() == 1 &&
                  pop.excluded_slots() == 4 &&
                  pop.anchor_mismatch_pics() == 0,
              "excluded_halves_counted_once offers %llu",
              (unsigned long long)pop.excluded_offers());
        Pop pop2;
        pop2.offer(offer(0, 1, 1, true, false));   // degraded early
        CHECK(pop2.offer(offer(0.01, 1, 1, false, true)) ==
                  Pop::OfferResult::Entered &&
                  pop2.excluded_offers() == 0 &&
                  pop2.anchor_mismatch_pics() == 0,
              "excluded early + TEAR whole counts once entered");
        pop2.resolve(resolve(0.01, 1, Kind::Adopted));
        CHECK(pop2.mismatch() == 0 &&
                  pop2.anchor_mismatch_pics() == 0,
              "excluded->entered books balance");
    }

    // offer_after_tear_toggle_lands_in_new_segment
    // (ledger/event level): offers sequenced before the
    // close resolve/exclude in the old segment, the offer
    // after it enters the new segment - the screen deque
    // preserves this order exactly.
    {
        Pop pop;
        pop.offer(offer(0, 1, 1, true, true));
        const auto snap =
            pop.close_segment(LateSegReason::TearToggle, 0.01);
        CHECK(snap.excluded_epoch_slots == 4 && pop.seg_id() == 1,
              "toggle close excludes pending in old segment");
        CHECK(pop.offer(offer(0.02, 2, 2, true, true)) ==
                  Pop::OfferResult::Entered &&
                  pop.pending_open() == 1 &&
                  pop.expected_slots() == 4 &&
                  pop.anchor_mismatch_pics() == 0,
              "offer_after_tear_toggle_lands_in_new_segment");
    }

    // gap_pictures_bucketed_at_occurrence: gap revealed at
    // t=1.0 spread back over the past second at nominal
    // 60 fps, not dumped into the discovery second.
    {
        Pop pop;
        pop.offer(offer(0, 1, 1, false));
        pop.resolve(resolve(0, 1, Kind::Adopted));
        pop.offer(offer(1.0, 61, 61, false));  // gap 59 pics
        const auto w1 = pop.fraction().window(1.0, 1);
        const auto w10 = pop.fraction().window(1.0, 10);
        CHECK(w10.strip_missing == 59 * 4 &&
                  w1.strip_missing <= 8,
              "gap_pictures_bucketed_at_occurrence 1s missing %u 10s %u",
              w1.strip_missing, w10.strip_missing);
    }

    // pts_reuse_while_open_not_vanished: same pts, new seq
    // while open resolves the old entry superseded_absent
    // and enters the new; same-half re-offer refreshes
    // snapshot stamps.
    {
        Pop pop;
        pop.offer(offer(0, 7, 10, true));
        CHECK(pop.offer(offer(0.02, 7, 11, true)) ==
                  Pop::OfferResult::Entered &&
                  pop.pending_open() == 1,
              "pts reuse enters new picture");
        const auto w = pop.fraction().window(0.99, 10);
        CHECK(missing_by(w, Cls::SupersededAbsent) == 4 &&
                  pop.mismatch() == 0 &&
                  pop.anchor_mismatch_pics() == 0,
              "pts_reuse_while_open_not_vanished sup-absent %u anchor %lld",
              missing_by(w, Cls::SupersededAbsent),
              (long long)pop.anchor_mismatch_pics());
        Pop::Entry e;
        auto again = offer(0.03, 7, 11, true);
        again.done_us[0] = 123456;
        CHECK(pop.offer(again) == Pop::OfferResult::Duplicate &&
                  pop.entry_snapshot(7, e) &&
                  e.done_us[0] == 123456,
              "same-half re-offer refreshes snapshot stamps");
    }

    // seq_epoch_restart_stream_not_swallowed_by_reorder:
    // seq 500 resolved, new epoch seq 1.. all read reorder
    // (backwards <= bound). Three consecutive distinct
    // reorder pictures strictly increasing (halves merged)
    // break the segment at the first buffered picture,
    // replay them entered, and the stream continues; a
    // single late arrival stays reorder, no double count.
    {
        Pop pop;
        pop.offer(offer(0, 500, 500, false));
        pop.resolve(resolve(0, 500, Kind::Adopted));
        CHECK(pop.offer(offer(0.01, 1001, 1, true)) ==
                  Pop::OfferResult::Reorder &&
                  pop.offer(offer(0.011, 1001, 1, false)) ==
                      Pop::OfferResult::Reorder &&
                  pop.offer(offer(0.02, 1002, 2, true)) ==
                      Pop::OfferResult::Reorder &&
                  pop.offer(offer(0.021, 1002, 2, false)) ==
                      Pop::OfferResult::Reorder &&
                  pop.seq_breaks() == 0 &&
                  pop.excluded_reorder() == 2 &&
                  pop.pending_open() == 0,
              "epoch restart: first two distinct reorder, halves merged");
        CHECK(pop.offer(offer(0.03, 1003, 3, true)) ==
                  Pop::OfferResult::Entered &&
                  pop.seq_breaks() == 1 &&
                  pop.pending_open() == 3 &&
                  pop.unassigned_open().size() == 3,
              "seq_epoch_restart_stream_not_swallowed_by_reorder "
              "breaks %llu pending %zu",
              (unsigned long long)pop.seq_breaks(),
              pop.pending_open());
        Pop::SegmentSnapshot closed;
        CHECK(pop.take_closed_snapshot(closed) &&
                  closed.reason == LateSegReason::SeqBreak &&
                  closed.excluded_reorder == 0 &&
                  closed.counted_slots == 4,
              "epoch restart closing snapshot: buffered not reorder");
        pop.offer(offer(0.031, 1003, 3, false));
        CHECK(pop.offer(offer(0.04, 1004, 4, true)) ==
                  Pop::OfferResult::Entered,
              "epoch restart stream continues entered");
        for (uint64_t pts = 1001; pts <= 1004; ++pts)
            pop.resolve(resolve(0.05, pts, Kind::Adopted));
        const auto w = pop.fraction().window(0.99, 10);
        CHECK(w.strip_total == 16 && w.strip_missing == 0 &&
                  pop.expected_slots() == 16 &&
                  pop.mismatch() == 0 &&
                  pop.anchor_mismatch_pics() == 0 &&
                  pop.anchor_mismatch_slots() == 0,
              "epoch restart books balance total %u anchor %lld/%lld",
              w.strip_total,
              (long long)pop.anchor_mismatch_pics(),
              (long long)pop.anchor_mismatch_slots());
        // Single late arrival: reorder only, then the normal
        // stream clears the run - no break, no double count.
        Pop pop2;
        pop2.offer(offer(0, 11, 11, false));
        pop2.resolve(resolve(0, 11, Kind::Adopted));
        pop2.offer(offer(0.03, 13, 13, false));
        pop2.resolve(resolve(0.03, 13, Kind::Adopted));
        CHECK(pop2.offer(offer(0.04, 12, 12, false)) ==
                  Pop::OfferResult::Reorder &&
                  pop2.offer(offer(0.05, 14, 14, false)) ==
                      Pop::OfferResult::Entered &&
                  pop2.seq_breaks() == 0,
              "single late arrival reorder, no epoch break");
        pop2.resolve(resolve(0.05, 14, Kind::Adopted));
        const auto w2 = pop2.fraction().window(0.99, 10);
        CHECK(w2.strip_total == 16 && w2.strip_missing == 4 &&
                  pop2.anchor_mismatch_pics() == 0,
              "single late arrival not double counted total %u",
              w2.strip_total);
        // Excluded restart stream segments too, replayed
        // excluded in the new segment; TEAR then enters.
        Pop pop3;
        pop3.offer(offer(0, 500, 500, false));
        pop3.resolve(resolve(0, 500, Kind::Adopted));
        pop3.offer(offer(0.01, 1001, 1, false, false));
        pop3.offer(offer(0.02, 1002, 2, false, false));
        CHECK(pop3.offer(offer(0.03, 1003, 3, false, false)) ==
                  Pop::OfferResult::Excluded &&
                  pop3.seq_breaks() == 1 &&
                  pop3.excluded_offers() == 3 &&
                  pop3.offer(offer(0.04, 1004, 4, true, true)) ==
                      Pop::OfferResult::Entered &&
                  pop3.anchor_mismatch_pics() == 0,
              "excluded epoch-restart stream re-anchors");
    }

    // gap_backdate_clamped_at_segment_close: gap revealed
    // after a config close backdates across it; pictures
    // nominally before seg_start are excluded-gap
    // anchor-accounted, never never_offered in the new
    // segment. Only the in-segment tail feeds missing.
    {
        Pop pop;
        pop.offer(offer(0, 1, 1, false));
        pop.resolve(resolve(0, 1, Kind::Adopted));
        pop.close_segment(LateSegReason::Config, 1.0);
        CHECK(pop.offer(offer(1.11, 61, 61, false)) ==
                  Pop::OfferResult::Entered,
              "gap clamp: seq61 entered");
        // Gap 59 pics nominal t 0.13..1.10; 6 at/after the
        // 1.0 close, 53 before it.
        const auto w = pop.fraction().window(1.99, 10);
        CHECK(pop.gap_pictures() == 59 &&
                  missing_by(w, Cls::NeverOffered) == 6 * 4 &&
                  pop.excluded_gap_slots() == 53 * 4 &&
                  pop.expected_slots() == 6 * 4 + 4 &&
                  pop.counted_slots() == 6 * 4 &&
                  pop.mismatch() == 0 &&
                  pop.anchor_mismatch_pics() == 0 &&
                  pop.anchor_mismatch_slots() == 0,
              "gap_backdate_clamped_at_segment_close never %u "
              "excluded-gap %llu anchor %lld/%lld",
              missing_by(w, Cls::NeverOffered),
              (unsigned long long)pop.excluded_gap_slots(),
              (long long)pop.anchor_mismatch_pics(),
              (long long)pop.anchor_mismatch_slots());
        pop.resolve(resolve(1.11, 61, Kind::Adopted));
        const auto snap =
            pop.close_segment(LateSegReason::Config, 1.2);
        CHECK(snap.excluded_gap_slots == 53 * 4 &&
                  snap.mismatch == 0 &&
                  snap.anchor_mismatch_pics == 0 &&
                  snap.anchor_mismatch_slots == 0,
              "gap clamp snapshot excluded-gap anchor-accounted");
    }

    // excluded_seq_break_reanchors_not_poisons: excluded
    // 1000 -> 5 is a backwards epoch break even though the
    // offer is excluded; it segments and re-anchors instead
    // of extending the anchor span by 64541, and the next
    // TEAR picture anchors clean (no 64540 poison).
    {
        Pop pop;
        CHECK(pop.offer(offer(0, 1000, 1000, false, false)) ==
                  Pop::OfferResult::Excluded,
              "excluded break: seq1000 excluded");
        CHECK(pop.offer(offer(0.01, 5, 5, false, false)) ==
                  Pop::OfferResult::Excluded &&
                  pop.seq_breaks() == 1 &&
                  pop.excluded_offers() == 1 &&
                  pop.excluded_slots() == 4,
              "excluded_seq_break_reanchors_not_poisons breaks %llu",
              (unsigned long long)pop.seq_breaks());
        Pop::SegmentSnapshot closed;
        CHECK(pop.take_closed_snapshot(closed) &&
                  closed.reason == LateSegReason::SeqBreak &&
                  closed.excluded_offers == 1 &&
                  closed.anchor_mismatch_pics == 0,
              "excluded break closing snapshot clean");
        CHECK(pop.offer(offer(0.02, 6, 6, true, true)) ==
                  Pop::OfferResult::Entered &&
                  pop.anchor_mismatch_pics() == 0 &&
                  pop.anchor_mismatch_slots() == 0,
              "TEAR after excluded break anchors clean %lld/%lld",
              (long long)pop.anchor_mismatch_pics(),
              (long long)pop.anchor_mismatch_slots());
        pop.resolve(resolve(0.02, 6, Kind::Adopted));
        CHECK(pop.mismatch() == 0 &&
                  pop.anchor_mismatch_pics() == 0,
              "excluded break books balance");
    }

    // excluded_unknown_early_tear_known_whole_counts_once:
    // halves dedupe by pts when seq is unknown on either
    // half; the picture enters once, exclusion un-counted,
    // anchor exact. Reverse half order too.
    {
        Pop pop;
        pop.offer(offer(0, 10, 10, false));
        pop.resolve(resolve(0, 10, Kind::Adopted));
        CHECK(pop.offer(offer(0.01, 11, -1, true, false)) ==
                  Pop::OfferResult::Excluded,
              "unknown early excluded");
        CHECK(pop.offer(offer(0.02, 11, 11, false, true)) ==
                  Pop::OfferResult::Entered &&
                  pop.excluded_offers() == 0 &&
                  pop.excluded_slots() == 0 &&
                  pop.anchor_mismatch_pics() == 0 &&
                  pop.anchor_mismatch_slots() == 0,
              "excluded_unknown_early_tear_known_whole_counts_once "
              "anchor %lld/%lld",
              (long long)pop.anchor_mismatch_pics(),
              (long long)pop.anchor_mismatch_slots());
        pop.resolve(resolve(0.02, 11, Kind::Adopted));
        const auto w = pop.fraction().window(0.99, 10);
        CHECK(w.strip_total == 8 && w.strip_missing == 0 &&
                  pop.mismatch() == 0 &&
                  pop.anchor_mismatch_pics() == 0,
              "unknown-early picture counted once total %u",
              w.strip_total);
        Pop pop2;
        pop2.offer(offer(0, 10, 10, false));
        pop2.resolve(resolve(0, 10, Kind::Adopted));
        pop2.offer(offer(0.01, 11, 11, true, false));
        CHECK(pop2.offer(offer(0.02, 11, -1, false, true)) ==
                  Pop::OfferResult::Entered &&
                  pop2.excluded_offers() == 0 &&
                  pop2.anchor_mismatch_pics() == 0 &&
                  pop2.anchor_mismatch_slots() == 0,
              "known excluded early + unknown TEAR whole once "
              "anchor %lld/%lld",
              (long long)pop2.anchor_mismatch_pics(),
              (long long)pop2.anchor_mismatch_slots());
    }

    // Anchor slots follow a whole-offer strip-count change
    // 2 -> 4 on every path: entered update, excluded ->
    // entered, excluded halves. Anchor mismatch stays 0
    // (it was blind to the new slots before).
    {
        Pop pop;
        pop.offer(offer(0, 1, 1, true, true, 2));
        CHECK(pop.offer(offer(0.01, 1, 1, false, true, 4)) ==
                  Pop::OfferResult::Updated &&
                  pop.expected_slots() == 4 &&
                  pop.anchor_mismatch_pics() == 0 &&
                  pop.anchor_mismatch_slots() == 0,
              "anchor whole-update 2->4 slots %lld",
              (long long)pop.anchor_mismatch_slots());
        pop.resolve(resolve(0.01, 1, Kind::Adopted, 4));
        CHECK(pop.mismatch() == 0 &&
                  pop.anchor_mismatch_slots() == 0,
              "anchor whole-update books balance");
        Pop pop2;
        pop2.offer(offer(0, 1, 1, true, false, 2));
        CHECK(pop2.offer(offer(0.01, 1, 1, false, true, 4)) ==
                  Pop::OfferResult::Entered &&
                  pop2.excluded_offers() == 0 &&
                  pop2.excluded_slots() == 0 &&
                  pop2.anchor_mismatch_slots() == 0 &&
                  pop2.expected_slots() == 4,
              "anchor excluded->entered 2->4");
        Pop pop3;
        pop3.offer(offer(0, 1, 1, true, false, 2));
        CHECK(pop3.offer(offer(0.01, 1, 1, false, false, 4)) ==
                  Pop::OfferResult::Duplicate &&
                  pop3.excluded_offers() == 1 &&
                  pop3.excluded_slots() == 4 &&
                  pop3.anchor_mismatch_slots() == 0,
              "anchor excluded halves 2->4");
        // Unknown-seq early entered, known-seq whole: seq
        // accounted on update, next picture not gap-counted.
        Pop pop4;
        pop4.offer(offer(0, 10, 10, false));
        pop4.resolve(resolve(0, 10, Kind::Adopted));
        pop4.offer(offer(0.01, 11, -1, true, true));
        CHECK(pop4.offer(offer(0.02, 11, 11, false, true)) ==
                  Pop::OfferResult::Updated &&
                  pop4.offer(offer(0.03, 12, 12, false)) ==
                      Pop::OfferResult::Entered &&
                  pop4.gap_pictures() == 0 &&
                  pop4.anchor_mismatch_pics() == 0 &&
                  pop4.anchor_mismatch_slots() == 0,
              "unknown early known whole seq accounted once");
    }

    // tear_toggle_offer_race_lands_new_segment (feasible
    // level: ledger/deque order - the screen stamps
    // tear_live and enqueues the offer under the same
    // mutex_ the toggle stores beam_tear_ and enqueues
    // CloseSegment under, so deque order IS toggle order;
    // source wiring gated in run103_gate_test). An offer
    // sequenced before the close resolves/excludes in the
    // old segment; the first offer after it, stamped with
    // the new mode, enters the new segment.
    {
        Pop pop;
        pop.offer(offer(0, 1, 1, true, true));  // pre-toggle TEAR
        const auto snap =
            pop.close_segment(LateSegReason::TearToggle, 0.01);
        CHECK(snap.excluded_epoch_slots == 4 && pop.seg_id() == 1,
              "toggle race: pre-close offer in closing segment");
        CHECK(pop.offer(offer(0.02, 2, 2, true, true)) ==
                  Pop::OfferResult::Entered &&
                  pop.expected_slots() == 4 &&
                  pop.anchor_mismatch_pics() == 0,
              "tear_toggle_offer_race_lands_new_segment");
        pop.resolve(resolve(0.02, 2, Kind::Adopted));
        const auto w = pop.fraction().window(0.99, 10);
        CHECK(w.strip_total == 4 && pop.mismatch() == 0,
              "toggle race new segment only total %u",
              w.strip_total);
        Pop pop2;
        pop2.offer(offer(0, 1, 1, false, false));  // gated pre-toggle
        const auto snap2 =
            pop2.close_segment(LateSegReason::TearToggle, 0.01);
        CHECK(snap2.excluded_offers == 1 &&
                  pop2.offer(offer(0.02, 2, 2, true, true)) ==
                      Pop::OfferResult::Entered &&
                  pop2.excluded_offers() == 0 &&
                  pop2.anchor_mismatch_pics() == 0,
              "toggle race gated->TEAR lands new segment entered");
    }

    // three_late_arrivals_of_gap_counted_pics_no_false_segment:
    // seq 100-159 present, 163 entered revealing gap
    // 160-162 never_offered, then 160, 161, 162 arrive -
    // three consecutive increasing reorder pictures, exactly
    // the epoch-restart stream shape. They were already
    // gap-counted in this segment, so they are late arrivals
    // (excluded_reorder), never stream evidence: no segment
    // break, window total/missing unchanged, no double
    // count, and the next normal seq does not re-gap.
    {
        Pop pop;
        for (int seq = 100; seq <= 159; ++seq) {
            const double t = (seq - 100) / 60.0;
            pop.offer(offer(t, seq, seq, false));
            pop.resolve(resolve(t, seq, Kind::Adopted));
        }
        pop.offer(offer(63 / 60.0, 163, 163, false));
        pop.resolve(resolve(63 / 60.0, 163, Kind::Adopted));
        const auto w1 = pop.fraction().window(1.99, 10);
        CHECK(pop.gap_pictures() == 3 && w1.strip_total == 256 &&
                  w1.strip_missing == 12 &&
                  missing_by(w1, Cls::NeverOffered) == 12,
              "gap-counted setup total %u missing %u gap %llu",
              w1.strip_total, w1.strip_missing,
              (unsigned long long)pop.gap_pictures());
        const uint64_t seg_before = pop.seg_id();
        for (int seq = 160; seq <= 162; ++seq)
            CHECK(pop.offer(offer(64 / 60.0, seq, seq, false)) ==
                      Pop::OfferResult::Reorder,
                  "gap-counted late arrival %d reorder", seq);
        const auto w2 = pop.fraction().window(1.99, 10);
        CHECK(pop.seg_id() == seg_before && pop.seq_breaks() == 0 &&
                  pop.excluded_reorder() == 3 &&
                  w2.strip_total == w1.strip_total &&
                  w2.strip_missing == w1.strip_missing &&
                  pop.expected_slots() == 256 &&
                  pop.counted_slots() == 256 &&
                  pop.mismatch() == 0 &&
                  pop.anchor_mismatch_pics() == 0 &&
                  pop.anchor_mismatch_slots() == 0,
              "three_late_arrivals_of_gap_counted_pics_no_false_segment "
              "seg %llu breaks %llu excl-reorder %llu total %u/%u "
              "missing %u/%u anchor %lld/%lld",
              (unsigned long long)pop.seg_id(),
              (unsigned long long)pop.seq_breaks(),
              (unsigned long long)pop.excluded_reorder(),
              w2.strip_total, w1.strip_total,
              w2.strip_missing, w1.strip_missing,
              (long long)pop.anchor_mismatch_pics(),
              (long long)pop.anchor_mismatch_slots());
        CHECK(pop.offer(offer(65 / 60.0, 164, 164, false)) ==
                  Pop::OfferResult::Entered &&
                  pop.gap_pictures() == 3,
              "next normal seq after gap late arrivals: no re-gap");
        pop.resolve(resolve(65 / 60.0, 164, Kind::Adopted));
        const auto w3 = pop.fraction().window(1.99, 10);
        CHECK(w3.strip_total == 260 && w3.strip_missing == 12 &&
                  pop.mismatch() == 0 &&
                  pop.anchor_mismatch_pics() == 0,
              "gap late arrivals books balance total %u missing %u",
              w3.strip_total, w3.strip_missing);
        // Halves of one gap-counted late picture count once.
        Pop poph;
        poph.offer(offer(0, 100, 100, false));
        poph.resolve(resolve(0, 100, Kind::Adopted));
        poph.offer(offer(0.07, 104, 104, false));  // gap 101-103
        poph.resolve(resolve(0.07, 104, Kind::Adopted));
        CHECK(poph.offer(offer(0.08, 101, 101, true)) ==
                  Pop::OfferResult::Reorder &&
                  poph.offer(offer(0.08, 102, 102, true)) ==
                      Pop::OfferResult::Reorder &&
                  poph.offer(offer(0.09, 101, 101, false)) ==
                      Pop::OfferResult::Reorder &&
                  poph.offer(offer(0.09, 103, 103, false)) ==
                      Pop::OfferResult::Reorder &&
                  poph.seq_breaks() == 0 &&
                  poph.excluded_reorder() == 3,
              "gap late halves interleaved count once excl %llu",
              (unsigned long long)poph.excluded_reorder());
        // Genuine restart seqs below anchor_first are not
        // gap-accounted and still stream-detect, even with a
        // gap range live in the same segment.
        Pop popr;
        for (int seq = 100; seq <= 159; ++seq) {
            const double t = (seq - 100) / 60.0;
            popr.offer(offer(t, seq, seq, false));
            popr.resolve(resolve(t, seq, Kind::Adopted));
        }
        popr.offer(offer(63 / 60.0, 163, 163, false));
        popr.resolve(resolve(63 / 60.0, 163, Kind::Adopted));
        popr.offer(offer(64 / 60.0, 10050, 50, false));
        popr.offer(offer(65 / 60.0, 10051, 51, false));
        // A gap-counted straggler interleaved in the restart
        // stream neither counts toward the run nor clears it.
        CHECK(popr.offer(offer(65.5 / 60.0, 160, 160, false)) ==
                  Pop::OfferResult::Reorder &&
                  popr.excluded_reorder() == 3,
              "gap straggler interleaved in restart stream "
              "(2 buffered run + 1 gap late)");
        CHECK(popr.offer(offer(66 / 60.0, 10052, 52, false)) ==
                  Pop::OfferResult::Entered &&
                  popr.seq_breaks() == 1 &&
                  popr.pending_open() == 3 &&
                  popr.last_closed().excluded_reorder == 1,
              "restart below anchor_first still stream-detects "
              "breaks %llu pending %zu",
              (unsigned long long)popr.seq_breaks(),
              popr.pending_open());
        // Gap revealed by a known-seq whole on an unknown-seq
        // early: the early is seq 15 itself, not a filler, so
        // the gap is 11-14 (4 pics, anchor exact), and all
        // four late arrivals read reorder.
        Pop popu;
        popu.offer(offer(0, 10, 10, false));
        popu.resolve(resolve(0, 10, Kind::Adopted));
        popu.offer(offer(0.01, 11, -1, true));
        CHECK(popu.offer(offer(0.02, 11, 15, false)) ==
                  Pop::OfferResult::Updated &&
                  popu.gap_pictures() == 4 &&
                  popu.anchor_mismatch_pics() == 0 &&
                  popu.anchor_mismatch_slots() == 0,
              "gap on known-seq whole update gap %llu anchor %lld",
              (unsigned long long)popu.gap_pictures(),
              (long long)popu.anchor_mismatch_pics());
        popu.resolve(resolve(0.02, 11, Kind::Adopted));
        for (int seq = 11; seq <= 14; ++seq)
            CHECK(popu.offer(offer(0.03, seq, seq, false)) ==
                      Pop::OfferResult::Reorder,
                  "whole-revealed gap late arrival %d reorder", seq);
        CHECK(popu.seq_breaks() == 0 &&
                  popu.excluded_reorder() == 4 &&
                  popu.mismatch() == 0 &&
                  popu.anchor_mismatch_pics() == 0,
              "whole-revealed gap late arrivals no false segment");
        // Seq-surviving close (config): gap ranges survive
        // with the seq epoch, like the resolved ring, so
        // late gap arrivals in the new segment still read
        // late, not restart stream.
        Pop popc;
        popc.offer(offer(0, 159, 159, false));
        popc.resolve(resolve(0, 159, Kind::Adopted));
        popc.offer(offer(0.07, 163, 163, false));  // gap 160-162
        popc.resolve(resolve(0.07, 163, Kind::Adopted));
        popc.close_segment(LateSegReason::Config, 0.08);
        const uint64_t seg_c = popc.seg_id();
        for (int seq = 160; seq <= 162; ++seq)
            CHECK(popc.offer(offer(0.09, seq, seq, false)) ==
                      Pop::OfferResult::Reorder,
                  "post-close gap late arrival %d reorder", seq);
        CHECK(popc.seg_id() == seg_c && popc.seq_breaks() == 0 &&
                  popc.excluded_reorder() == 3 &&
                  popc.offer(offer(0.10, 164, 164, false)) ==
                      Pop::OfferResult::Entered &&
                  popc.gap_pictures() == 3,
              "gap ranges survive seq-surviving close");
    }

    // excluded_gap_late_arrivals_no_false_segment: gap
    // pictures backdated before a segment start are
    // excluded-gap, anchor-accounted in the new segment;
    // three of them arriving late, increasing, are late
    // arrivals, not a restart stream. Wrap-crossing gap
    // ranges recognise late arrivals on both sides of
    // 65535 -> 1 too.
    {
        Pop pop;
        pop.offer(offer(0, 1, 1, false));
        pop.resolve(resolve(0, 1, Kind::Adopted));
        pop.close_segment(LateSegReason::Config, 1.0);
        pop.offer(offer(1.11, 61, 61, false));  // gap 2-60
        pop.resolve(resolve(1.11, 61, Kind::Adopted));
        const auto w1 = pop.fraction().window(1.99, 10);
        const uint64_t seg_before = pop.seg_id();
        for (int seq = 10; seq <= 12; ++seq)  // excluded-gap seqs
            CHECK(pop.offer(offer(1.12, seq, seq, false)) ==
                      Pop::OfferResult::Reorder,
                  "excluded-gap late arrival %d reorder", seq);
        const auto w2 = pop.fraction().window(1.99, 10);
        CHECK(pop.seg_id() == seg_before && pop.seq_breaks() == 0 &&
                  pop.excluded_reorder() == 3 &&
                  pop.excluded_gap_slots() == 53 * 4 &&
                  w2.strip_total == w1.strip_total &&
                  w2.strip_missing == w1.strip_missing &&
                  pop.mismatch() == 0 &&
                  pop.anchor_mismatch_pics() == 0 &&
                  pop.offer(offer(1.13, 62, 62, false)) ==
                      Pop::OfferResult::Entered &&
                  pop.gap_pictures() == 59,
              "excluded_gap_late_arrivals_no_false_segment "
              "seg %llu excl-reorder %llu excl-gap %llu",
              (unsigned long long)pop.seg_id(),
              (unsigned long long)pop.excluded_reorder(),
              (unsigned long long)pop.excluded_gap_slots());
        Pop popw;
        popw.offer(offer(0, 100, 65533, false));
        popw.resolve(resolve(0, 100, Kind::Adopted));
        popw.offer(offer(0.08, 105, 2, false));  // gap 65534,65535,0,1
        popw.resolve(resolve(0.08, 105, Kind::Adopted));
        CHECK(popw.gap_pictures() == 4 &&
                  popw.offer(offer(0.09, 101, 65534, false)) ==
                      Pop::OfferResult::Reorder &&
                  popw.offer(offer(0.09, 102, 65535, false)) ==
                      Pop::OfferResult::Reorder &&
                  popw.offer(offer(0.10, 104, 1, false)) ==
                      Pop::OfferResult::Reorder &&
                  popw.seq_breaks() == 0 &&
                  popw.excluded_reorder() == 3 &&
                  popw.anchor_mismatch_pics() == 0,
              "wrap gap late arrivals no false segment breaks %llu",
              (unsigned long long)popw.seq_breaks());
    }


    // interleaved_pre_anchor_straggler_no_false_stream:
    // anchored 160, 163 (gap 161-162), epoch restart 50, 51,
    // then an old-epoch picture first offered at seq 150.
    // Three increasing reorder pictures, but 150 is not at
    // cadence with 50/51: it must not complete the run
    // (replay invented gap 52-149, recorded gap-accounted,
    // and the real 52-54 were swallowed as reorder). The
    // real 52 completes the restart run; 53, 54 enter.
    {
        Pop pop;
        pop.offer(offer(0, 160, 160, false));
        pop.resolve(resolve(0, 160, Kind::Adopted));
        pop.offer(offer(0.05, 163, 163, false));
        pop.resolve(resolve(0.05, 163, Kind::Adopted));
        CHECK(pop.gap_pictures() == 2 &&
                  pop.expected_slots() == 16,
              "straggler setup gap %llu expected %llu",
              (unsigned long long)pop.gap_pictures(),
              (unsigned long long)pop.expected_slots());
        CHECK(pop.offer(offer(0.06, 10050, 50, false)) ==
                  Pop::OfferResult::Reorder &&
                  pop.offer(offer(0.07, 10051, 51, false)) ==
                      Pop::OfferResult::Reorder &&
                  pop.offer(offer(0.08, 150, 150, false)) ==
                      Pop::OfferResult::Reorder &&
                  pop.seq_breaks() == 0 &&
                  pop.pending_open() == 0 &&
                  pop.gap_pictures() == 2 &&
                  pop.excluded_reorder() == 3,
              "interleaved straggler 150 does not complete "
              "50/51 run breaks %llu gap %llu excl-reorder %llu",
              (unsigned long long)pop.seq_breaks(),
              (unsigned long long)pop.gap_pictures(),
              (unsigned long long)pop.excluded_reorder());
        CHECK(pop.offer(offer(0.09, 10052, 52, false)) ==
                  Pop::OfferResult::Entered &&
                  pop.seq_breaks() == 1 &&
                  pop.pending_open() == 3 &&
                  pop.gap_pictures() == 2,
              "real 52 completes restart run, no invented "
              "52-149 gap breaks %llu pending %zu gap %llu",
              (unsigned long long)pop.seq_breaks(),
              pop.pending_open(),
              (unsigned long long)pop.gap_pictures());
        Pop::SegmentSnapshot closed;
        CHECK(pop.take_closed_snapshot(closed) &&
                  closed.reason == LateSegReason::SeqBreak &&
                  closed.excluded_reorder == 1 &&
                  closed.expected_slots == 16 &&
                  closed.counted_slots == 16 &&
                  closed.mismatch == 0 &&
                  closed.anchor_mismatch_pics == 0,
              "straggler closing snapshot excl-reorder %llu "
              "(150 only) counted %llu",
              (unsigned long long)closed.excluded_reorder,
              (unsigned long long)closed.counted_slots);
        CHECK(pop.offer(offer(0.10, 10053, 53, false)) ==
                  Pop::OfferResult::Entered &&
                  pop.offer(offer(0.11, 10054, 54, false)) ==
                      Pop::OfferResult::Entered,
              "real 53/54 entered, not swallowed reorder");
        for (uint64_t pts = 10050; pts <= 10054; ++pts)
            pop.resolve(resolve(0.12, pts, Kind::Adopted));
        const auto w = pop.fraction().window(0.99, 10);
        CHECK(w.strip_total == 20 && w.strip_missing == 0 &&
                  pop.expected_slots() == 20 &&
                  pop.mismatch() == 0 &&
                  pop.anchor_mismatch_pics() == 0 &&
                  pop.anchor_mismatch_slots() == 0 &&
                  pop.gap_pictures() == 2,
              "interleaved_pre_anchor_straggler_no_false_stream "
              "total %u missing %u gap %llu anchor %lld/%lld",
              w.strip_total, w.strip_missing,
              (unsigned long long)pop.gap_pictures(),
              (long long)pop.anchor_mismatch_pics(),
              (long long)pop.anchor_mismatch_slots());
        // Step bound: step kReorderStreamMaxStep+1 does not
        // extend a run; step == bound (two lost pictures
        // between run pictures) still stream-detects, with
        // the lost pictures gap-counted on replay.
        Pop popb;
        popb.offer(offer(0, 500, 500, false));
        popb.resolve(resolve(0, 500, Kind::Adopted));
        popb.offer(offer(0.01, 10050, 50, false));
        CHECK(popb.offer(offer(0.02, 10054, 54, false)) ==
                  Pop::OfferResult::Reorder &&
                  popb.offer(offer(0.03, 10051, 51, false)) ==
                      Pop::OfferResult::Reorder &&
                  popb.seq_breaks() == 0,
              "far-step 54 does not extend 50 run");
        CHECK(popb.offer(offer(0.04, 10052, 52, false)) ==
                  Pop::OfferResult::Entered &&
                  popb.seq_breaks() == 1 &&
                  popb.pending_open() == 3 &&
                  popb.last_closed().excluded_reorder == 1,
              "51/52 complete the 50 run past far-step 54");
        Pop pops;
        pops.offer(offer(0, 500, 500, false));
        pops.resolve(resolve(0, 500, Kind::Adopted));
        pops.offer(offer(0.01, 10050, 50, false));
        pops.offer(offer(0.06, 10053, 53, false));
        CHECK(pops.offer(offer(0.11, 10056, 56, false)) ==
                  Pop::OfferResult::Entered &&
                  pops.seq_breaks() == 1 &&
                  pops.pending_open() == 3 &&
                  pops.gap_pictures() == 4 &&
                  pops.expected_slots() == 28 &&
                  pops.mismatch() == 0 &&
                  pops.anchor_mismatch_pics() == 0,
              "cadence step at bound stream-detects, lost "
              "51/52/54/55 gap-counted gap %llu",
              (unsigned long long)pops.gap_pictures());
        // Genuine restart separated by a lost stretch: the
        // far pictures form their own cadence run and detect
        // there; 50/51 stay excluded_reorder in the closing
        // snapshot, the stream is not swallowed whole.
        Pop popg;
        popg.offer(offer(0, 500, 500, false));
        popg.resolve(resolve(0, 500, Kind::Adopted));
        popg.offer(offer(0.01, 10050, 50, false));
        popg.offer(offer(0.02, 10051, 51, false));
        popg.offer(offer(0.03, 10150, 150, false));
        popg.offer(offer(0.04, 10151, 151, false));
        CHECK(popg.offer(offer(0.05, 10152, 152, false)) ==
                  Pop::OfferResult::Entered &&
                  popg.seq_breaks() == 1 &&
                  popg.pending_open() == 3 &&
                  popg.gap_pictures() == 0 &&
                  popg.last_closed().excluded_reorder == 2,
              "lost-stretch restart detects on its own run "
              "breaks %llu pending %zu",
              (unsigned long long)popg.seq_breaks(),
              popg.pending_open());
        // Resolved-duplicate straggler interleaved in a
        // restart run neither counts toward it nor clears it.
        Pop popd;
        popd.offer(offer(0, 500, 500, false));
        popd.resolve(resolve(0, 500, Kind::Adopted));
        popd.offer(offer(0.01, 1001, 1, false));
        popd.offer(offer(0.02, 1002, 2, false));
        CHECK(popd.offer(offer(0.025, 500, 500, false)) ==
                  Pop::OfferResult::Duplicate &&
                  popd.offer(offer(0.03, 1003, 3, false)) ==
                      Pop::OfferResult::Entered &&
                  popd.seq_breaks() == 1 &&
                  popd.pending_open() == 3 &&
                  popd.last_closed().excluded_reorder == 0,
              "resolved_duplicate_straggler_keeps_restart_run "
              "breaks %llu pending %zu",
              (unsigned long long)popd.seq_breaks(),
              popd.pending_open());
    }

    // excluded_unknown_early_tear_known_whole_gap_once: the
    // unknown excluded early was counted as a presumed
    // filler in the span; the TEAR whole reveals it is the
    // gap's endpoint, so gap sizing corrects for the
    // presumption. Whole seq 12 gaps seq 11 (was gap 0, 11
    // lost, anchor +1); whole seq 15 gaps 11-14 (was 3).
    {
        Pop pop;
        pop.offer(offer(0, 10, 10, false));
        pop.resolve(resolve(0, 10, Kind::Adopted));
        CHECK(pop.offer(offer(0.01, 11, -1, true, false)) ==
                  Pop::OfferResult::Excluded,
              "unknown early excluded");
        CHECK(pop.offer(offer(0.02, 11, 12, false, true)) ==
                  Pop::OfferResult::Entered &&
                  pop.gap_pictures() == 1 &&
                  pop.excluded_offers() == 0 &&
                  pop.anchor_mismatch_pics() == 0 &&
                  pop.anchor_mismatch_slots() == 0,
              "excluded unknown early + whole12 gaps 11 "
              "gap %llu anchor %lld/%lld",
              (unsigned long long)pop.gap_pictures(),
              (long long)pop.anchor_mismatch_pics(),
              (long long)pop.anchor_mismatch_slots());
        pop.resolve(resolve(0.02, 11, Kind::Adopted));
        const auto w = pop.fraction().window(0.99, 10);
        CHECK(w.strip_total == 12 && w.strip_missing == 4 &&
                  missing_by(w, Cls::NeverOffered) == 4 &&
                  pop.mismatch() == 0,
              "whole12 books balance total %u missing %u",
              w.strip_total, w.strip_missing);
        CHECK(pop.offer(offer(0.03, 11, 11, false)) ==
                  Pop::OfferResult::Reorder &&
                  pop.excluded_reorder() == 1 &&
                  pop.seq_breaks() == 0,
              "gap seq 11 late arrival reorder, range exact");
        Pop pop15;
        pop15.offer(offer(0, 10, 10, false));
        pop15.resolve(resolve(0, 10, Kind::Adopted));
        pop15.offer(offer(0.08, 11, -1, true, false));
        CHECK(pop15.offer(offer(0.09, 11, 15, false, true)) ==
                  Pop::OfferResult::Entered &&
                  pop15.gap_pictures() == 4 &&
                  pop15.anchor_mismatch_pics() == 0 &&
                  pop15.anchor_mismatch_slots() == 0,
              "excluded unknown early + whole15 gaps 11-14 "
              "gap %llu anchor %lld",
              (unsigned long long)pop15.gap_pictures(),
              (long long)pop15.anchor_mismatch_pics());
        pop15.resolve(resolve(0.09, 11, Kind::Adopted));
        const auto w15 = pop15.fraction().window(0.99, 10);
        CHECK(w15.strip_total == 24 && w15.strip_missing == 16 &&
                  pop15.mismatch() == 0,
              "whole15 books balance total %u missing %u",
              w15.strip_total, w15.strip_missing);
        for (int seq = 11; seq <= 14; ++seq)
            CHECK(pop15.offer(offer(0.10, seq, seq, false)) ==
                      Pop::OfferResult::Reorder,
                  "whole15 gap late arrival %d reorder", seq);
        CHECK(pop15.seq_breaks() == 0 &&
                  pop15.excluded_reorder() == 4 &&
                  pop15.anchor_mismatch_pics() == 0,
              "whole15 gap late arrivals no false segment");
        // Whole seq 11: no gap, anchor exact (presumed
        // filler was the next seq after all).
        Pop pop11;
        pop11.offer(offer(0, 10, 10, false));
        pop11.resolve(resolve(0, 10, Kind::Adopted));
        pop11.offer(offer(0.01, 11, -1, true, false));
        CHECK(pop11.offer(offer(0.02, 11, 11, false, true)) ==
                  Pop::OfferResult::Entered &&
                  pop11.gap_pictures() == 0 &&
                  pop11.anchor_mismatch_pics() == 0 &&
                  pop11.anchor_mismatch_slots() == 0,
              "excluded unknown early + whole11 no gap");
        // Excluded halves twin: unknown excluded early,
        // known excluded whole learns the seq once - gap
        // excluded-gap at reveal, range exact, next TEAR
        // picture does not re-gap or reclassify it.
        Pop pope;
        pope.offer(offer(0, 10, 10, false));
        pope.resolve(resolve(0, 10, Kind::Adopted));
        pope.offer(offer(0.01, 11, -1, true, false));
        CHECK(pope.offer(offer(0.02, 11, 15, false, false)) ==
                  Pop::OfferResult::Duplicate &&
                  pope.gap_pictures() == 4 &&
                  pope.excluded_gap_slots() == 16 &&
                  pope.excluded_offers() == 1 &&
                  pope.expected_slots() == 4 &&
                  pope.anchor_mismatch_pics() == 0 &&
                  pope.anchor_mismatch_slots() == 0,
              "excluded unknown early + excluded whole15 "
              "gap %llu excluded-gap %llu anchor %lld",
              (unsigned long long)pope.gap_pictures(),
              (unsigned long long)pope.excluded_gap_slots(),
              (long long)pope.anchor_mismatch_pics());
        CHECK(pope.offer(offer(0.03, 16, 16, false)) ==
                  Pop::OfferResult::Entered &&
                  pope.gap_pictures() == 4,
              "next TEAR seq after excluded whole: no re-gap");
        pope.resolve(resolve(0.03, 16, Kind::Adopted));
        for (int seq = 11; seq <= 14; ++seq)
            CHECK(pope.offer(offer(0.04, seq, seq, false)) ==
                      Pop::OfferResult::Reorder,
                  "excluded-gap late arrival %d reorder", seq);
        const auto we = pope.fraction().window(0.99, 10);
        CHECK(we.strip_total == 8 && we.strip_missing == 0 &&
                  pope.seq_breaks() == 0 &&
                  pope.excluded_reorder() == 4 &&
                  pope.mismatch() == 0 &&
                  pope.anchor_mismatch_pics() == 0,
              "excluded whole gap books balance total %u",
              we.strip_total);
    }

    // pts_gap_late_arrivals_not_double_counted: seq 10,
    // unknown-seq offer at pts 14 counts pts/seq 11-13
    // never_offered (total 20). Their known-seq late
    // arrivals are forward deltas from seq 10, so seq
    // classification alone entered them a second time
    // (total 32); the recorded pts-gap ranges route them
    // to reorder instead.
    {
        Pop pop;
        pop.offer(offer(0, 10, 10, false));
        pop.resolve(resolve(0, 10, Kind::Adopted));
        CHECK(pop.offer(offer(0.06, 14, -1, false)) ==
                  Pop::OfferResult::Entered &&
                  pop.gap_pictures() == 3,
              "pts gap setup gap %llu",
              (unsigned long long)pop.gap_pictures());
        pop.resolve(resolve(0.06, 14, Kind::Adopted));
        const auto w1 = pop.fraction().window(0.99, 10);
        CHECK(w1.strip_total == 20 && w1.strip_missing == 12 &&
                  missing_by(w1, Cls::NeverOffered) == 12 &&
                  pop.anchor_mismatch_pics() == 0,
              "pts gap counted once total %u missing %u",
              w1.strip_total, w1.strip_missing);
        CHECK(pop.offer(offer(0.07, 11, 11, true)) ==
                  Pop::OfferResult::Reorder &&
                  pop.offer(offer(0.07, 11, 11, false)) ==
                      Pop::OfferResult::Reorder &&
                  pop.excluded_reorder() == 1,
              "pts-gap late halves count once excl %llu",
              (unsigned long long)pop.excluded_reorder());
        CHECK(pop.offer(offer(0.08, 12, 12, false)) ==
                  Pop::OfferResult::Reorder &&
                  pop.offer(offer(0.09, 13, 13, false)) ==
                      Pop::OfferResult::Reorder,
              "pts-gap late arrivals 12/13 reorder");
        const auto w2 = pop.fraction().window(0.99, 10);
        CHECK(w2.strip_total == 20 && w2.strip_missing == 12 &&
                  pop.excluded_reorder() == 3 &&
                  pop.expected_slots() == 20 &&
                  pop.counted_slots() == 20 &&
                  pop.mismatch() == 0 &&
                  pop.anchor_mismatch_pics() == 0 &&
                  pop.anchor_mismatch_slots() == 0 &&
                  pop.seq_breaks() == 0,
              "pts_gap_late_arrivals_not_double_counted "
              "total %u missing %u excl-reorder %llu anchor %lld/%lld",
              w2.strip_total, w2.strip_missing,
              (unsigned long long)pop.excluded_reorder(),
              (long long)pop.anchor_mismatch_pics(),
              (long long)pop.anchor_mismatch_slots());
        CHECK(pop.offer(offer(0.10, 15, 15, false)) ==
                  Pop::OfferResult::Entered &&
                  pop.gap_pictures() == 3,
              "next seq after pts-gap late arrivals: no re-gap");
        pop.resolve(resolve(0.10, 15, Kind::Adopted));
        const auto w3 = pop.fraction().window(0.99, 10);
        CHECK(w3.strip_total == 24 && w3.strip_missing == 12 &&
                  pop.mismatch() == 0 &&
                  pop.anchor_mismatch_pics() == 0,
              "pts gap books balance total %u missing %u",
              w3.strip_total, w3.strip_missing);
        // Unknown-seq late arrival inside the pts range is
        // reorder too; pts offset from seq (seq 10 at pts
        // 100) still maps the presumed seqs exactly.
        Pop popu;
        popu.offer(offer(0, 100, 10, false));
        popu.resolve(resolve(0, 100, Kind::Adopted));
        popu.offer(offer(0.06, 104, -1, false));
        popu.resolve(resolve(0.06, 104, Kind::Adopted));
        CHECK(popu.offer(offer(0.07, 102, -1, false)) ==
                  Pop::OfferResult::Reorder &&
                  popu.offer(offer(0.08, 101, 11, false)) ==
                      Pop::OfferResult::Reorder &&
                  popu.offer(offer(0.09, 103, 13, false)) ==
                      Pop::OfferResult::Reorder &&
                  popu.excluded_reorder() == 3 &&
                  popu.seq_breaks() == 0 &&
                  popu.anchor_mismatch_pics() == 0,
              "pts-gap offset/unknown late arrivals reorder "
              "excl %llu",
              (unsigned long long)popu.excluded_reorder());
        const auto wu = popu.fraction().window(0.99, 10);
        CHECK(wu.strip_total == 20 && wu.strip_missing == 12,
              "pts-gap offset total unchanged %u", wu.strip_total);
        // Excluded pts-gap reveal: gap excluded-gap,
        // denominator untouched, late arrivals reorder.
        Pop pope;
        pope.offer(offer(0, 10, 10, false));
        pope.resolve(resolve(0, 10, Kind::Adopted));
        CHECK(pope.offer(offer(0.06, 14, -1, false, false)) ==
                  Pop::OfferResult::Excluded &&
                  pope.gap_pictures() == 3 &&
                  pope.excluded_gap_slots() == 12 &&
                  pope.expected_slots() == 4,
              "excluded pts gap excluded-gap %llu",
              (unsigned long long)pope.excluded_gap_slots());
        for (int seq = 11; seq <= 13; ++seq)
            CHECK(pope.offer(offer(0.07, seq, seq, false)) ==
                      Pop::OfferResult::Reorder,
                  "excluded pts-gap late arrival %d reorder", seq);
        CHECK(pope.offer(offer(0.08, 15, 15, false)) ==
                  Pop::OfferResult::Entered &&
                  pope.gap_pictures() == 3 &&
                  pope.excluded_reorder() == 3 &&
                  pope.anchor_mismatch_pics() == 0,
              "excluded pts-gap stream resumes entered");
        pope.resolve(resolve(0.08, 15, Kind::Adopted));
        const auto we = pope.fraction().window(0.99, 10);
        CHECK(we.strip_total == 8 && we.strip_missing == 0 &&
                  pope.mismatch() == 0,
              "excluded pts-gap books balance total %u",
              we.strip_total);
    }

    // seq_surviving_close_preserves_presumed_fillers: seq 10,
    // unknown pts 14 counts gap 11-13 never_offered and is
    // itself the presumed seq 14. A seq-surviving close
    // (config/jump/late-segment/tear-toggle) keeps seq
    // tracking, so it must also keep the presumed fillers:
    // resuming at seq 15 is the next picture, not a fresh
    // gap re-counting 11-14 never_offered in the new
    // segment. Excluded variant: unknown excluded presumed
    // 11, jump close, seq 12 resumes with no gap. Anchor
    // accounting survives with the fillers (unknown-next and
    // gap-after-close read anchor 0, not a spurious span).
    // An epoch-reset close still clears seq tracking whole:
    // seq 12 after it anchors a fresh epoch, entered.
    {
        const LateSegReason surviving[] = {
            LateSegReason::Config, LateSegReason::Jump,
            LateSegReason::LateSegment, LateSegReason::TearToggle};
        for (const auto reason : surviving) {
            Pop pop;
            pop.offer(offer(0, 10, 10, false));
            pop.resolve(resolve(0, 10, Kind::Adopted));
            CHECK(pop.offer(offer(0.06, 14, -1, false)) ==
                          Pop::OfferResult::Entered &&
                      pop.gap_pictures() == 3,
                  "presumed fillers setup (%s) gap %llu",
                  late_seg_reason_name(reason),
                  (unsigned long long)pop.gap_pictures());
            pop.resolve(resolve(0.06, 14, Kind::Adopted));
            const auto snap = pop.close_segment(reason, 0.07);
            CHECK(snap.counted_slots == 20 && snap.mismatch == 0 &&
                      snap.anchor_mismatch_pics == 0 &&
                      snap.anchor_mismatch_slots == 0,
                  "presumed fillers closing snapshot (%s) counted %llu "
                  "anchor %lld/%lld",
                  late_seg_reason_name(reason),
                  (unsigned long long)snap.counted_slots,
                  (long long)snap.anchor_mismatch_pics,
                  (long long)snap.anchor_mismatch_slots);
            CHECK(pop.offer(offer(0.14, 15, 15, false)) ==
                          Pop::OfferResult::Entered &&
                      pop.gap_pictures() == 3 &&
                      pop.expected_slots() == 4 &&
                      pop.excluded_gap_slots() == 0 &&
                      pop.anchor_mismatch_pics() == 0 &&
                      pop.anchor_mismatch_slots() == 0 &&
                      pop.mismatch() == 0,
                  "seq_surviving_close_preserves_presumed_fillers (%s) "
                  "gap %llu expected %llu excluded-gap %llu anchor %lld/%lld",
                  late_seg_reason_name(reason),
                  (unsigned long long)pop.gap_pictures(),
                  (unsigned long long)pop.expected_slots(),
                  (unsigned long long)pop.excluded_gap_slots(),
                  (long long)pop.anchor_mismatch_pics(),
                  (long long)pop.anchor_mismatch_slots());
            pop.resolve(resolve(0.14, 15, Kind::Adopted));
            pop.offer(offer(0.15, 16, 16, false));
            pop.resolve(resolve(0.15, 16, Kind::Adopted));
            const auto w = pop.fraction().window(0.99, 10);
            CHECK(w.strip_total == 8 && w.strip_missing == 0 &&
                      pop.gap_pictures() == 3 &&
                      pop.anchor_mismatch_pics() == 0,
                  "presumed fillers new segment only (%s) total %u "
                  "missing %u gap %llu",
                  late_seg_reason_name(reason), w.strip_total,
                  w.strip_missing,
                  (unsigned long long)pop.gap_pictures());
        }
        // Excluded presumed filler across a jump close.
        Pop pope;
        pope.offer(offer(0, 10, 10, false));
        pope.resolve(resolve(0, 10, Kind::Adopted));
        CHECK(pope.offer(offer(0.01, 11, -1, true, false)) ==
                      Pop::OfferResult::Excluded &&
                  pope.excluded_offers() == 1 &&
                  pope.gap_pictures() == 0 &&
                  pope.anchor_mismatch_pics() == 0,
              "excluded presumed filler setup");
        const auto snape =
            pope.close_segment(LateSegReason::Jump, 0.02);
        CHECK(snape.excluded_offers == 1 &&
                  snape.anchor_mismatch_pics == 0 &&
                  snape.anchor_mismatch_slots == 0,
              "excluded presumed filler closing snapshot");
        CHECK(pope.offer(offer(0.05, 12, 12, false)) ==
                      Pop::OfferResult::Entered &&
                  pope.gap_pictures() == 0 &&
                  pope.expected_slots() == 4 &&
                  pope.excluded_gap_slots() == 0 &&
                  pope.anchor_mismatch_pics() == 0 &&
                  pope.anchor_mismatch_slots() == 0,
              "excluded presumed filler not re-gapped gap %llu "
              "expected %llu anchor %lld/%lld",
              (unsigned long long)pope.gap_pictures(),
              (unsigned long long)pope.expected_slots(),
              (long long)pope.anchor_mismatch_pics(),
              (long long)pope.anchor_mismatch_slots());
        pope.resolve(resolve(0.05, 12, Kind::Adopted));
        const auto we = pope.fraction().window(0.99, 10);
        CHECK(we.strip_total == 4 && we.strip_missing == 0 &&
                  pope.mismatch() == 0,
              "excluded presumed filler books balance total %u "
              "missing %u",
              we.strip_total, we.strip_missing);
        // Unknown-seq next picture after the close: the
        // preserved fillers are anchor-accounted, so the
        // anchor reads 0 and seq 16 still does not re-gap.
        Pop popu;
        popu.offer(offer(0, 10, 10, false));
        popu.resolve(resolve(0, 10, Kind::Adopted));
        popu.offer(offer(0.06, 14, -1, false));
        popu.resolve(resolve(0.06, 14, Kind::Adopted));
        popu.close_segment(LateSegReason::Config, 0.07);
        CHECK(popu.offer(offer(0.08, 15, -1, false)) ==
                      Pop::OfferResult::Entered &&
                  popu.gap_pictures() == 3 &&
                  popu.anchor_mismatch_pics() == 0 &&
                  popu.anchor_mismatch_slots() == 0,
              "unknown next after surviving close anchor %lld/%lld",
              (long long)popu.anchor_mismatch_pics(),
              (long long)popu.anchor_mismatch_slots());
        popu.resolve(resolve(0.08, 15, Kind::Adopted));
        CHECK(popu.offer(offer(0.09, 16, 16, false)) ==
                      Pop::OfferResult::Entered &&
                  popu.gap_pictures() == 3 &&
                  popu.anchor_mismatch_pics() == 0,
              "seq after unknown-next: no re-gap gap %llu",
              (unsigned long long)popu.gap_pictures());
        popu.resolve(resolve(0.09, 16, Kind::Adopted));
        const auto wu = popu.fraction().window(0.99, 10);
        CHECK(wu.strip_total == 8 && wu.strip_missing == 0 &&
                  popu.mismatch() == 0,
              "unknown-next books balance total %u missing %u",
              wu.strip_total, wu.strip_missing);
        // Gap revealed after the close counts only the
        // pictures after the presumed filler (12-14), once.
        Pop popg;
        popg.offer(offer(0, 10, 10, false));
        popg.resolve(resolve(0, 10, Kind::Adopted));
        popg.offer(offer(0.01, 11, -1, false));
        popg.resolve(resolve(0.01, 11, Kind::Adopted));
        popg.close_segment(LateSegReason::Jump, 0.02);
        CHECK(popg.offer(offer(0.09, 15, 15, false)) ==
                      Pop::OfferResult::Entered &&
                  popg.gap_pictures() == 3 &&
                  popg.expected_slots() == 16 &&
                  popg.anchor_mismatch_pics() == 0 &&
                  popg.anchor_mismatch_slots() == 0,
              "gap after surviving close counts 12-14 only gap %llu "
              "expected %llu anchor %lld/%lld",
              (unsigned long long)popg.gap_pictures(),
              (unsigned long long)popg.expected_slots(),
              (long long)popg.anchor_mismatch_pics(),
              (long long)popg.anchor_mismatch_slots());
        popg.resolve(resolve(0.09, 15, Kind::Adopted));
        const auto wg = popg.fraction().window(0.99, 10);
        CHECK(wg.strip_total == 16 && wg.strip_missing == 12 &&
                  missing_by(wg, Cls::NeverOffered) == 12 &&
                  popg.mismatch() == 0,
              "gap after surviving close books balance total %u "
              "missing %u",
              wg.strip_total, wg.strip_missing);
        // Epoch-reset closes still clear seq tracking and
        // the presumed fillers with it: seq 12 anchors a
        // fresh epoch (entered, no reorder, no gap), where
        // preserved tracking would read it backwards of the
        // presumed seq 14.
        const LateSegReason epoch_reset[] = {
            LateSegReason::Flush, LateSegReason::LinkLoss,
            LateSegReason::SourceChange, LateSegReason::SeqBreak};
        for (const auto reason : epoch_reset) {
            Pop pop;
            pop.offer(offer(0, 10, 10, false));
            pop.resolve(resolve(0, 10, Kind::Adopted));
            pop.offer(offer(0.06, 14, -1, false));
            pop.resolve(resolve(0.06, 14, Kind::Adopted));
            pop.close_segment(reason, 0.07);
            CHECK(pop.offer(offer(0.14, 15, 12, false)) ==
                          Pop::OfferResult::Entered &&
                      pop.gap_pictures() == 3 &&
                      pop.expected_slots() == 4 &&
                      pop.excluded_reorder() == 0 &&
                      pop.anchor_mismatch_pics() == 0 &&
                      pop.anchor_mismatch_slots() == 0,
                  "epoch-reset close still clears (%s) gap %llu "
                  "expected %llu anchor %lld/%lld",
                  late_seg_reason_name(reason),
                  (unsigned long long)pop.gap_pictures(),
                  (unsigned long long)pop.expected_slots(),
                  (long long)pop.anchor_mismatch_pics(),
                  (long long)pop.anchor_mismatch_slots());
            pop.resolve(resolve(0.14, 15, Kind::Adopted));
            const auto w = pop.fraction().window(0.99, 10);
            CHECK(w.strip_total == 4 && w.strip_missing == 0 &&
                      pop.mismatch() == 0,
                  "epoch-reset fresh segment only (%s) total %u "
                  "missing %u",
                  late_seg_reason_name(reason), w.strip_total,
                  w.strip_missing);
        }
    }

    if (failures) std::printf("%d failures\n", failures);
    else std::printf("late_population_test PASS\n");
    return failures ? 1 : 0;
}
