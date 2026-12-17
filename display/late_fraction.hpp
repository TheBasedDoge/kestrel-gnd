#pragma once
// Late-strip fraction (run112 consistency cutover): the target
// quantity is late STRIPS everywhere. One definition: a present
// strip is late iff its phase < 0 (beam already passed the
// strip's first row when it finished decoding, anchor-unwrapped);
// a missing strip (superseded / slices-missing / stranded /
// unjudged picture's slots) counts late in the fraction and in
// the pricing floor, never silently dropped, or the fraction
// inherits survivorship and can stay flat while true lateness
// rises. Denominator is all strip slots judged in the window
// (present + missing), per strip, not per refresh or picture.
//
// Pricing is the direct pooled strip-phase quantile: offset s
// with P(strip phase + s < 0) + missing/strip_total = q, i.e.
// s = -quantile_p(present strip phases) with
// p = (q*strip_total - missing)/strip_n. The run96-101 residual
// decomposition (per-strip median-subtracted jitter quantile +
// worst-strip level net of a lock-offset average) is DELETED:
// it priced a hybrid quantity (worst-strip level, pooled jitter,
// picture-fraction watchdog/fallback) that no single late
// fraction actually measured, so tail in one strip could be
// priced by another strip's level (phantom overprice) or diluted
// away. Direct pooled pricing is exactly the strip late fraction
// the controller regulates; a lock parking shift moves strip
// phases and the price together, and the Late offset absorbs it
// (that is the quantity being regulated, stated not hidden).
//
// Unreachable iff missing_frac > q (strict): missing strips
// alone exceed the late budget at any offset; the controller
// holds loud, never demands the +6 ms clamp. Equality
// (missing_frac == q) is reachable: present strips must then be
// 0% late, priced at the present-phase minimum (p = 0).
// strip_tail_n[c] = q*strip_total - missing is the effective
// present-late budget count behind candidate c; near the missing
// floor it collapses toward 0 and the quantile is noise, so
// LateTarget holds loud below its tail-count gate.
//
// Picture fields (pic_*) are DIAGNOSTIC ONLY: worst-strip phase
// per adopted picture, never-adopted pictures late. Nothing
// actuating may consume them; LateTarget has no picture input.
// They stay so logs can show picture-vs-strip divergence (e.g.
// strip3-only tail: picture late 4x strip late).
//
// Windows 15/30/60 s (fit reads 10 s) from per-second histogram
// buckets: O(1) update, O(buckets x bins) readout at the 5 s log
// cadence. Candidate percentages 1/2/5/10% span a decade;
// 10% is shadow-only (actuation candidates 1/2/5). Shadow
// raw/applied are strip-quantile candidates: applied slews
// 100 us per 5 s readout toward raw outside a binomial-noise
// deadband (2 sigma of the strip fraction via density at the
// quantile, capped 50..500 us); unreachable candidates hold
// applied (price undefined, flagged, never chased to +6 ms).
// Raw clamps to [-4, +6] ms relative to today's operating point
// (escape-zone guard); clamp hits count.
//
// Segmentation: pipeline config changes and offset-jump steps
// reset the buckets; degraded/non-TEAR time feeds no strips, so
// strip fill drops and the window reads invalid rather than
// diluted. Nothing here writes trim, base, prior, target or
// saved state.
//
// Run113: who feeds this is the survivorship ledger
// (display/late_population.hpp), anchored at screen offer
// while TEAR-live, exactly-once per picture/strip across
// adopt/supersede/overwrite/drop/epoch-end, seq-gap pictures
// counted never_offered, pending at a segment close excluded
// in the closing segment (never seeded missing into the
// next). This header only buckets what the ledger feeds,
// class-tagged; window validity keeps the missing<=10% fit
// cap, watchdog_valid drops it (see Window).
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace display {

// Why a strip slot is missing (run113 survivorship ledger,
// display/late_population.hpp). Every missing slot carries
// exactly one class so the denominator's holes are named in
// the log, never lumped or silently dropped. Excluded
// pictures (non-TEAR/gated/degraded offers, epoch-straddle
// pending) are NOT missing classes: they never enter the
// denominator and are counted in the ledger snapshot instead.
enum class LateMissingClass {
    NeverOffered = 0,   // seq gap: picture never reached screen
    SupersededAbsent,   // shown early, absent at supersede
    Overwritten,        // latest_/held overwritten before pick
    Ambiguous,          // alias-ambiguous assigned refresh: censored
    Unjudged,           // adopted, slot absent/unjudged
    SlicesMissing,      // adopted whole, no slice stamps
    BoundaryInvalid,    // no assigned refresh to judge against
    Count
};
inline const char* late_missing_class_name(LateMissingClass c) {
    switch (c) {
        case LateMissingClass::NeverOffered: return "never_offered";
        case LateMissingClass::SupersededAbsent: return "superseded_absent";
        case LateMissingClass::Overwritten: return "overwritten";
        case LateMissingClass::Ambiguous: return "ambiguous";
        case LateMissingClass::Unjudged: return "unjudged";
        case LateMissingClass::SlicesMissing: return "slices_missing";
        case LateMissingClass::BoundaryInvalid: return "boundary_invalid";
        case LateMissingClass::Count: return "count";
    }
    return "?";
}
static constexpr int kLateMissingClasses =
    int(LateMissingClass::Count);

struct LateFraction {
    static constexpr double kBinLoUs = -14000.0;
    // Cap = one frame period (Early Strip measurement, Alex
    // 2026-12-15): raising Early percent shifts strip phase
    // medians into 11-14 ms, which the old +10 ms cap piled
    // into the top bin, so the phase cost of an Early change
    // was unmeasurable ground-side. This measures phase shift
    // only - it is NOT a stale-row/seam safety detector; tear
    // mitigation stays manual (raise Early if seen).
    static constexpr double kBinHiUs = 16700.0;
    static constexpr double kBinWidthUs = 100.0;
    static constexpr int kBins = 307;  // (hi-lo)/width
    static_assert(kBinHiUs - kBinLoUs == kBins * kBinWidthUs,
                  "histogram grid must tile [lo, hi) exactly");
    static constexpr int kBuckets = 64;  // per-second ring, >60 s
    static constexpr double kCandidates[4] = {0.01, 0.02, 0.05, 0.10};
    static constexpr double kOffsetClampLoUs = -4000.0;
    static constexpr double kOffsetClampHiUs = 6000.0;
    static constexpr double kSlewUsPerTick = 100.0;  // per 5 s readout

    struct Bucket {
        int64_t sec = -1;
        // Picture diagnostic population (pic_* readout only).
        uint16_t pic_hist[kBins] = {};
        unsigned pic_adopted = 0, pic_superseded = 0;
        unsigned pic_boundary = 0, pic_missing = 0;
        unsigned pic_late_adopted = 0;
        double pic_depth_sum_us = 0;  // sum of -worst over late adopted
        // Strip population: the regulated quantity.
        uint16_t strip_hist[kBins] = {};
        uint16_t strip_hist_by[4][kBins] = {};  // per-strip medians (log)
        unsigned strip_n_by[4] = {};
        unsigned strip_n = 0, strip_missing = 0, strip_late = 0;
        unsigned strip_missing_by[kLateMissingClasses] = {};
    };

    // One adopted picture's worst-strip phase (unwrapped).
    // Diagnostic only (pic_*); never feeds pricing or control.
    void add_adopted(double t_s, double worst_phase_us, bool boundary) {
        Bucket& b = bucket_for(t_s);
        int bin = int((worst_phase_us - kBinLoUs) / kBinWidthUs);
        if (bin < 0) { bin = 0; ++clamp_lo_; }
        if (bin >= kBins) { bin = kBins - 1; ++clamp_hi_; }
        ++b.pic_hist[bin];
        ++b.pic_adopted;
        if (boundary) ++b.pic_boundary;
        if (worst_phase_us < 0) {
            ++b.pic_late_adopted;
            b.pic_depth_sum_us += -worst_phase_us;
        }
    }
    // Per-strip phase (capture-row beam reach - decode done):
    // population all strips; present strip late iff phase < 0;
    // missing strip counts in the late floor, never dropped.
    void add_strip(double t_s, double phase_us, bool have, int strip = -1,
                   LateMissingClass absent = LateMissingClass::Unjudged) {
        Bucket& b = bucket_for(t_s);
        if (!have) {
            ++b.strip_missing;
            ++b.strip_missing_by[int(absent)];
            return;
        }
        int bin = int((phase_us - kBinLoUs) / kBinWidthUs);
        // Saturation is loud, never a silent clamp: counted
        // like add_adopted's clamp_lo/clamp_hi (cumulative,
        // not cleared by segment_reset). strip_clamp_hi > 0
        // means phase >= +16.7 ms piled into the top bin.
        if (bin < 0) { bin = 0; ++strip_clamp_lo_; }
        if (bin >= kBins) { bin = kBins - 1; ++strip_clamp_hi_; }
        ++b.strip_hist[bin]; ++b.strip_n;
        if (phase_us < 0) ++b.strip_late;
        if (strip >= 0 && strip < 4) {
            ++b.strip_hist_by[strip][bin]; ++b.strip_n_by[strip];
        }
    }
    // Every source picture contributes strip slots.
    // Superseded/missing/slices-missing/stranded pictures add
    // missing strips (= late floor), never vanish. The strip
    // count is explicit with no default (run113: the old
    // strips=0 default let a caller count a picture in the
    // pic diagnostic while its slots vanished from the strip
    // denominator - the survivorship trap this run deletes).
    void add_missing_strips(double t_s, int strips,
                            LateMissingClass cls) {
        if (strips <= 0) return;
        Bucket& b = bucket_for(t_s);
        b.strip_missing += unsigned(strips);
        b.strip_missing_by[int(cls)] += unsigned(strips);
    }
    void add_superseded(double t_s, int strips,
                        LateMissingClass cls =
                            LateMissingClass::SupersededAbsent) {
        ++bucket_for(t_s).pic_superseded;
        add_missing_strips(t_s, strips, cls);
    }
    void set_expected_strips(int n) {
        if (n >= 1 && n <= 4) expected_strips_ = n;
    }
    int expected_strips() const { return expected_strips_; }
    // Unjudged/boundary-invalid/stranded pictures count
    // missing (pic diagnostic and strip slots), never vanish.
    // pic_adopted+pic_superseded+pic_missing = pic_total.
    void add_missing(double t_s, int strips, LateMissingClass cls) {
        ++bucket_for(t_s).pic_missing;
        add_missing_strips(t_s, strips, cls);
    }

    enum class ResetReason { Config, Jump, Link, TearToggle,
                             SourceChange, Flush, SeqBreak };
    void segment_reset(ResetReason reason) {
        for (auto& b : buckets_) b = Bucket{};
        ++resets_;
        last_reset_ = reason;
        applied_valid_ = false;
    }
    unsigned resets() const { return resets_; }
    unsigned clamp_lo() const { return clamp_lo_; }
    unsigned clamp_hi() const { return clamp_hi_; }
    // Per-strip counterparts (add_strip): coordinator logs
    // these beside clamp_lo/clamp_hi so >16.7 ms saturation
    // is visible in the log, not inferred from a piled median.
    unsigned strip_clamp_lo() const { return strip_clamp_lo_; }
    unsigned strip_clamp_hi() const { return strip_clamp_hi_; }

    struct Window {
        // Strip window validity (the actuating population):
        // at least half the expected slots judged, some
        // present, missing not heavy. A diluted or
        // missing-heavy window prices nothing.
        bool valid = false;
        // Watchdog validity (run113): at least half the
        // expected slots judged, with NO missing<=10% cap.
        // A missing-heavy window prices nothing (valid=false,
        // fit gates unchanged) but the sign watchdog must
        // still fire on it - missing slots are late, and a
        // window that is mostly missing with a negative
        // offset is exactly the fighting failure it exists
        // for. valid implies watchdog_valid.
        bool watchdog_valid = false;
        // --- Strip population / pricing (actuating) ---
        unsigned strip_total = 0;    // present + missing slots
        unsigned strip_n = 0;        // present strips
        unsigned strip_missing = 0;  // missing slots (late floor)
        unsigned strip_missing_by[kLateMissingClasses] = {};
        unsigned strip_late = 0;     // present strips, phase < 0
        // (strip_late + strip_missing) / strip_total: the
        // regulated fraction. 0 when strip_total == 0.
        double strip_late_frac = 0;
        double strip_missing_frac = 0;
        double strip_fill = 0;  // strip_total / expected slots
        double strip_median_us = 0;
        double strip_median_by_us[4] = {};  // log identity only
        unsigned strip_n_by[4] = {};
        int worst_strip = -1;  // lowest median; log identity only
        // Direct pooled strip-quantile price per candidate
        // (+ = capture earlier / more slack, us relative to
        // today's operating point).
        double strip_quantile_us[4] = {};
        double strip_raw_offset_us[4] = {};
        bool strip_raw_clamped[4] = {};
        bool strip_raw_valid[4] = {};  // strip_n > 0
        // Unreachable iff strip_missing_frac > q (strict;
        // equality reachable at p = 0). Raw reads the +6 ms
        // clamp sentinel; the controller must HOLD on this
        // flag, never demand the +6 ms.
        bool strip_unreachable[4] = {};
        // Effective present-late budget count behind each
        // candidate: q*strip_total - strip_missing (<= 0 at
        // or past the missing floor). LateTarget's tail gate
        // reads the actuating candidate's value.
        double strip_tail_n[4] = {};
        // --- Picture diagnostic only (pic_*): never consumed
        // by LateTarget or any actuating path. ---
        unsigned pic_total = 0, pic_adopted = 0, pic_superseded = 0;
        unsigned pic_boundary = 0, pic_missing = 0;
        unsigned pic_late = 0;  // late adopted + superseded + missing
        double pic_late_frac = 0;
        double pic_fill = 0;  // pic_total / (60 * window_s)
        double pic_depth_mean_us = 0;  // late adopted only
        double pic_depth_p90_us = 0;
        double pic_median_worst_us = 0;
        double pic_raw_offset_us[4] = {};
        bool pic_raw_clamped[4] = {};
        bool pic_raw_valid[4] = {};
    };

    Window window(double now_s, int window_s) const {
        Window w;
        uint32_t pic_hist[kBins] = {};
        uint32_t strip_hist[kBins] = {};
        uint32_t strip_hist_by[4][kBins] = {};
        double pic_depth_sum = 0;
        unsigned pic_late_adopted = 0;
        for (const auto& b : buckets_) {
            if (b.sec < 0) continue;
            const double age = now_s - double(b.sec);
            if (age < 0 || age >= window_s) continue;
            for (int i = 0; i < kBins; ++i) {
                pic_hist[i] += b.pic_hist[i];
                strip_hist[i] += b.strip_hist[i];
                for (int si = 0; si < 4; ++si)
                    strip_hist_by[si][i] += b.strip_hist_by[si][i];
            }
            for (int si = 0; si < 4; ++si) w.strip_n_by[si] += b.strip_n_by[si];
            w.strip_n += b.strip_n;
            w.strip_missing += b.strip_missing;
            for (int ci = 0; ci < kLateMissingClasses; ++ci)
                w.strip_missing_by[ci] += b.strip_missing_by[ci];
            w.strip_late += b.strip_late;
            w.pic_adopted += b.pic_adopted;
            w.pic_superseded += b.pic_superseded;
            w.pic_missing += b.pic_missing;
            w.pic_boundary += b.pic_boundary;
            pic_late_adopted += b.pic_late_adopted;
            pic_depth_sum += b.pic_depth_sum_us;
        }
        w.strip_total = w.strip_n + w.strip_missing;
        w.strip_missing_frac = w.strip_total
            ? double(w.strip_missing) / double(w.strip_total) : 0;
        w.strip_late_frac = w.strip_total
            ? double(w.strip_late + w.strip_missing) /
                  double(w.strip_total)
            : 0;
        w.strip_fill = window_s > 0
            ? double(w.strip_total) /
                  (60.0 * window_s * expected_strips_) : 0;
        w.watchdog_valid = window_s > 0 &&
            w.strip_total >= unsigned(30 * window_s * expected_strips_);
        w.valid = w.watchdog_valid && w.strip_n > 0 &&
            double(w.strip_missing) <= 0.10 * double(w.strip_total);
        if (w.strip_n)
            w.strip_median_us = phase_quantile(strip_hist, w.strip_n, 0.5);
        for (int si = 0; si < 4; ++si) {
            if (!w.strip_n_by[si]) continue;
            const double med = phase_quantile(
                strip_hist_by[si], w.strip_n_by[si], 0.5);
            w.strip_median_by_us[si] = med;
            if (w.worst_strip < 0 || med < w.strip_median_by_us[w.worst_strip])
                w.worst_strip = si;
        }
        // Direct pooled strip-quantile pricing (see header).
        for (int c = 0; c < 4; ++c) {
            const double q = kCandidates[c];
            w.strip_tail_n[c] =
                q * double(w.strip_total) - double(w.strip_missing);
            // Strict >: equality is reachable (p = 0 prices
            // the present-phase minimum). The epsilon only
            // absorbs binary rounding of q*strip_total.
            w.strip_unreachable[c] = w.strip_total > 0 &&
                double(w.strip_missing) >
                    q * double(w.strip_total) + 1e-9;
            if (!w.strip_n) continue;
            w.strip_raw_valid[c] = true;
            if (w.strip_unreachable[c]) {
                w.strip_quantile_us[c] = -kOffsetClampHiUs;
                w.strip_raw_offset_us[c] = kOffsetClampHiUs;
                w.strip_raw_clamped[c] = true;
                continue;
            }
            const double p = std::max(0.0, w.strip_tail_n[c]) /
                             double(w.strip_n);
            w.strip_quantile_us[c] =
                phase_quantile(strip_hist, w.strip_n, std::min(p, 1.0));
            const double s = -w.strip_quantile_us[c];
            w.strip_raw_offset_us[c] =
                std::clamp(s, kOffsetClampLoUs, kOffsetClampHiUs);
            w.strip_raw_clamped[c] =
                s < kOffsetClampLoUs || s > kOffsetClampHiUs;
        }
        // Picture diagnostic readout (pic_* only).
        w.pic_total = w.pic_adopted + w.pic_superseded + w.pic_missing;
        w.pic_late = pic_late_adopted + w.pic_superseded + w.pic_missing;
        w.pic_fill = window_s > 0
            ? double(w.pic_total) / (60.0 * window_s) : 0;
        if (!w.pic_total) return w;
        w.pic_late_frac = double(w.pic_late) / double(w.pic_total);
        if (pic_late_adopted) {
            w.pic_depth_mean_us = pic_depth_sum / double(pic_late_adopted);
            w.pic_depth_p90_us =
                depth_quantile(pic_hist, pic_late_adopted, 0.90);
        }
        if (w.pic_adopted)
            w.pic_median_worst_us =
                phase_quantile(pic_hist, w.pic_adopted, 0.5);
        for (int c = 0; c < 4 && w.pic_adopted; ++c) {
            // Diagnostic picture-quantile price, same shape as
            // the strip price but on worst-strip-per-picture.
            const double p = (kCandidates[c] * double(w.pic_total) -
                              double(w.pic_superseded + w.pic_missing)) /
                             double(w.pic_adopted);
            w.pic_raw_valid[c] = true;
            if (p <= 0) {
                w.pic_raw_offset_us[c] = kOffsetClampHiUs;
                w.pic_raw_clamped[c] = true;
                continue;
            }
            if (p >= 1) {
                w.pic_raw_offset_us[c] = kOffsetClampLoUs;
                w.pic_raw_clamped[c] = true;
                continue;
            }
            const double s = -phase_quantile(pic_hist, w.pic_adopted, p);
            w.pic_raw_offset_us[c] =
                std::clamp(s, kOffsetClampLoUs, kOffsetClampHiUs);
            w.pic_raw_clamped[c] =
                s < kOffsetClampLoUs || s > kOffsetClampHiUs;
        }
        return w;
    }

    // Slew/deadband applied shadow offset per candidate
    // (strip-quantile candidates), updated once per 5 s readout
    // from the 60 s window. Returns the 60 s window judged.
    Window tick_candidates(double now_s) {
        Window w = window(now_s, 60);
        if (!w.valid) { applied_valid_ = false; return w; }
        // Density at each strip quantile for the deadband
        // conversion: recomputed from the same buckets.
        uint32_t strip_hist[kBins] = {};
        for (const auto& b : buckets_) {
            if (b.sec < 0) continue;
            const double age = now_s - double(b.sec);
            if (age < 0 || age >= 60) continue;
            for (int i = 0; i < kBins; ++i) strip_hist[i] += b.strip_hist[i];
        }
        for (int c = 0; c < 4; ++c) {
            if (!w.strip_raw_valid[c]) continue;
            if (w.strip_raw_clamped[c]) ++clamp_hits_[c];
            // Unreachable: price undefined, hold applied loud
            // via strip_unreachable; never chase the +6 ms
            // sentinel as if it were a price.
            if (w.strip_unreachable[c]) continue;
            if (!applied_valid_) {
                applied_us_[c] = w.strip_raw_offset_us[c];
                continue;
            }
            const double q = kCandidates[c];
            const double sigma_frac =
                std::sqrt(q * (1.0 - q) / double(w.strip_total));
            const double density =
                density_at(strip_hist, w.strip_n, w.strip_quantile_us[c]);
            double deadband = density > 0
                                  ? 2.0 * sigma_frac / density
                                  : 500.0;
            deadband = std::clamp(deadband, 50.0, 500.0);
            deadband_us_[c] = deadband;
            const double delta = w.strip_raw_offset_us[c] - applied_us_[c];
            if (std::fabs(delta) > deadband)
                applied_us_[c] +=
                    std::clamp(delta, -kSlewUsPerTick, kSlewUsPerTick);
        }
        applied_valid_ = true;
        return w;
    }
    double applied_us(int c) const { return applied_us_[c]; }
    double deadband_us(int c) const { return deadband_us_[c]; }
    unsigned clamp_hits(int c) const { return clamp_hits_[c]; }

  private:
    Bucket& bucket_for(double t_s) {
        const int64_t sec = int64_t(std::floor(t_s));
        Bucket& b = buckets_[size_t(((sec % kBuckets) + kBuckets) %
                                    kBuckets)];
        if (b.sec != sec) {
            b = Bucket{};
            b.sec = sec;
        }
        return b;
    }
    // Phase value at cumulative fraction p (bin-centre
    // interpolation within the crossing bin). p = 0 reads the
    // lowest occupied bin's low edge (present-phase minimum,
    // within one bin); p = 1 the highest occupied bin's top.
    static double phase_quantile(const uint32_t* hist, unsigned n,
                                 double p) {
        if (!n) return 0;
        const double want = p * double(n);
        double cum = 0;
        for (int i = 0; i < kBins; ++i) {
            if (cum + hist[i] >= want && hist[i]) {
                const double frac =
                    std::clamp((want - cum) / double(hist[i]), 0.0, 1.0);
                return kBinLoUs + (double(i) + frac) * kBinWidthUs;
            }
            cum += hist[i];
        }
        return kBinHiUs;
    }
    // Depth (-phase) quantile among late adopted pictures
    // (pic diagnostic).
    static double depth_quantile(const uint32_t* hist,
                                 unsigned late_adopted, double p) {
        if (!late_adopted) return 0;
        const int zero_bin = int((0.0 - kBinLoUs) / kBinWidthUs);
        // Deepest-first cumulation: depth quantile p is the
        // value p of depths are <=, i.e. (1-p) are deeper.
        const double want = (1.0 - p) * double(late_adopted);
        double cum = 0;
        for (int i = 0; i < zero_bin; ++i) {
            if (cum + hist[i] >= want && hist[i]) {
                const double frac = (want - cum) / double(hist[i]);
                const double phase =
                    kBinLoUs + (double(i) + frac) * kBinWidthUs;
                return -phase;
            }
            cum += hist[i];
        }
        return 0;
    }
    // Distribution density (fraction per us) at a phase value,
    // smoothed over +-2 bins.
    static double density_at(const uint32_t* hist, unsigned n,
                             double phase_us) {
        if (!n) return 0;
        int bin = int((phase_us - kBinLoUs) / kBinWidthUs);
        bin = std::clamp(bin, 0, kBins - 1);
        unsigned count = 0;
        int bins = 0;
        for (int i = std::max(0, bin - 2);
             i <= std::min(kBins - 1, bin + 2); ++i) {
            count += hist[i];
            ++bins;
        }
        return double(count) / (double(n) * bins * kBinWidthUs);
    }

    Bucket buckets_[kBuckets];
    unsigned resets_ = 0;
    ResetReason last_reset_ = ResetReason::Link;
    unsigned clamp_lo_ = 0, clamp_hi_ = 0;
    unsigned strip_clamp_lo_ = 0, strip_clamp_hi_ = 0;
    double applied_us_[4] = {};
    double deadband_us_[4] = {};
    unsigned clamp_hits_[4] = {};
    bool applied_valid_ = false;
    int expected_strips_ = 4;
};

}  // namespace display
