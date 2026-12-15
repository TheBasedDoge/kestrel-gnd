#pragma once
// Late-fraction shadow (run 87, log-only, Alex's design): the
// phase target as a percentage of late pictures, not a ms offset.
//
// One definition of late: worst-strip phase < 0 (beam already
// passed some strip's first row when it finished decoding,
// anchor-unwrapped, boundary pictures included), OR the picture
// was never adopted (early shown, whole superseded by the next
// picture) - never-adopted counts late, never silently dropped,
// or the fraction inherits adopt-only survivorship and can stay
// flat while true lateness rises. Denominator is all source
// pictures judged in the window (adopted + superseded), per
// picture, not per refresh: repeats do not dilute it.
//
// Regulating late fraction to q is regulating the q-quantile of
// worst-strip phase to 0, so the would-be offset is read
// directly off the distribution - no integral loop on late %.
// Candidate percentages 1/2/5/10% span a decade; they are
// preference candidates for Alex to pick from after seeing the
// ms price and late depth per scene, not measured constants.
// None actuates in run 87.
//
// Windows 15/30/60 s from per-second histogram buckets: O(1)
// update per picture (one bin increment, no allocation, no
// sort), O(buckets x bins) readout at the existing 5 s log
// cadence. 15 s is diagnostic (counting noise: 900 pics, 2%
// target, binomial sd ~0.47 pp); the candidate target reads
// 60 s, 30 s beside it. Would-be offset slew/deadband: deadband
// sized from binomial noise (2 sigma of the fraction, converted
// to us by the distribution density at the quantile, capped
// 50..500 us), slew 100 us per 5 s readout (1.2 ms/min - slow
// by design, Alex: target changes slowly). Raw quantile and
// applied (slew/deadband) offset both log; their difference is
// controller lag, stated not hidden.
//
// Segmentation: pipeline config changes and offset-jump steps
// reset the buckets (pre-step samples would contaminate the
// quantile for a full window); degraded/non-TEAR time feeds no
// pictures, so fill fraction drops and the window reads invalid
// rather than diluted. Would-be offset clamps to [-4, +6] ms
// relative to today's operating point (escape-zone guard:
// pushing slack target toward 0.5 or 14 ms is the boundary
// regime where measurement itself degrades); clamp hits count.
//
// Nothing here writes trim, base, prior, target or saved state.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace display {

struct LateFraction {
    static constexpr double kBinLoUs = -14000.0;
    // Cap = one frame period (Early Strip measurement, Alex
    // 2026-12-15): raising Early percent shifts strip phase
    // medians into 11-14 ms, which the old +10 ms cap piled
    // into the top bin, so the phase cost of an Early change
    // was unmeasurable ground-side. This measures phase shift
    // only - it is NOT a stale-row/seam safety detector; tear
    // mitigation stays manual (raise Early if seen). Bin lo
    // and width unchanged, so every phase < +10 ms lands in
    // exactly its old bin and Late pricing there is identical;
    // phases in [10, 16.7) ms now measure true instead of
    // piling at ~9.95 ms (priced level follows the true
    // median; residual jitter quantile unchanged in shape).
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
        uint16_t hist[kBins] = {};
        unsigned adopted = 0, superseded = 0, boundary = 0, missing = 0;
        uint16_t strip_hist[kBins] = {};
        uint16_t strip_hist_by[4][kBins] = {};  // run96 per-strip
        unsigned strip_n_by[4] = {};
        unsigned strip_n = 0, strip_missing = 0;
        // Run100 lock offset: per-judged-second samples of
        // (median slack - commanded target), stored in the
        // same buckets as the strip population so window()
        // averages exactly the seconds it already sums and
        // segment_reset clears both together.
        double lock_offset_sum_us = 0;
        unsigned lock_offset_n = 0;
        unsigned late_adopted = 0;
        double depth_sum_us = 0;  // sum of -worst over late adopted
    };

    // One adopted picture's worst-strip phase (unwrapped).
    void add_adopted(double t_s, double worst_phase_us, bool boundary) {
        Bucket& b = bucket_for(t_s);
        int bin = int((worst_phase_us - kBinLoUs) / kBinWidthUs);
        if (bin < 0) { bin = 0; ++clamp_lo_; }
        if (bin >= kBins) { bin = kBins - 1; ++clamp_hi_; }
        ++b.hist[bin];
        ++b.adopted;
        if (boundary) ++b.boundary;
        if (worst_phase_us < 0) {
            ++b.late_adopted;
            b.depth_sum_us += -worst_phase_us;
        }
    }
    // Early shown, whole never adopted before the next picture:
    // counted late (see header).
    // Per-strip phase (capture-row beam reach - decode done):
    // population all strips, missing strip counts late floor.
    void add_strip(double t_s, double phase_us, bool have, int strip = -1) {
        Bucket& b = bucket_for(t_s);
        if (!have) { ++b.strip_missing; return; }
        int bin = int((phase_us - kBinLoUs) / kBinWidthUs);
        // Saturation is loud, never a silent clamp: counted
        // like add_adopted's clamp_lo/clamp_hi (cumulative,
        // not cleared by segment_reset). strip_clamp_hi > 0
        // means phase >= +16.7 ms piled into the top bin.
        if (bin < 0) { bin = 0; ++strip_clamp_lo_; }
        if (bin >= kBins) { bin = kBins - 1; ++strip_clamp_hi_; }
        ++b.strip_hist[bin]; ++b.strip_n;
        if (strip >= 0 && strip < 4) {
            ++b.strip_hist_by[strip][bin]; ++b.strip_n_by[strip];
        }
    }
    // Run96 denominator: EVERY source picture contributes strip
    // slots. Superseded/missing/slices-missing/stranded pictures
    // add missing strips (=late floor), never vanish.
    // Run100 (Alex): lock offset sample for one judged
    // second, median slack minus the commanded target live
    // that second. The residual fit subtracts the window
    // average of these from the worst-strip median, so Late
    // prices the jitter tail relative to the commanded
    // target, independent of where the lock actually parked:
    // a lock shift of +delta moves the worst median and this
    // offset by the same +delta and cancels. One sample per
    // judged second, equal weight per second.
    void add_lock_offset(double t_s, double offset_us) {
        Bucket& b = bucket_for(t_s);
        b.lock_offset_sum_us += offset_us;
        ++b.lock_offset_n;
    }
    void add_missing_strips(double t_s, int strips) {
        if (strips > 0) bucket_for(t_s).strip_missing += unsigned(strips);
    }
    void add_superseded(double t_s, int strips = 0) {
        ++bucket_for(t_s).superseded;
        add_missing_strips(t_s, strips);
    }
    void set_expected_strips(int n) {
        if (n >= 1 && n <= 4) expected_strips_ = n;
    }
    int expected_strips() const { return expected_strips_; }
    // Run93 denominator reconciliation: unjudged/boundary-invalid/
    // stranded pictures count missing AND late (conservative),
    // never vanish. adopted+superseded+missing = total.
    void add_missing(double t_s, int strips = 0) {
        ++bucket_for(t_s).missing;
        add_missing_strips(t_s, strips);
    }

    enum class ResetReason { Config, Jump, Link };
    void segment_reset(ResetReason reason) {
        for (auto& b : buckets_) b = Bucket{};
        ++resets_;
        last_reset_ = reason;
        applied_valid_ = false;
    }
    unsigned resets() const { return resets_; }
    ResetReason last_reset() const { return last_reset_; }
    unsigned clamp_lo() const { return clamp_lo_; }
    unsigned clamp_hi() const { return clamp_hi_; }
    // Per-strip counterparts (add_strip): coordinator logs
    // these beside clamp_lo/clamp_hi so >16.7 ms saturation
    // is visible in the log, not inferred from a piled median.
    unsigned strip_clamp_lo() const { return strip_clamp_lo_; }
    unsigned strip_clamp_hi() const { return strip_clamp_hi_; }

    struct Window {
        bool valid = false;
        unsigned total = 0, adopted = 0, superseded = 0, boundary = 0, missing = 0;
        unsigned late = 0;             // late adopted + superseded
        double late_frac = 0;
        double fill = 0;               // total / (60 * window_s)
        double depth_mean_us = 0;      // late adopted only
        double depth_p90_us = 0;
        double median_worst_us = 0;    // offset state readout
        // Would-be offset per candidate (+ = capture earlier /
        // more slack, us relative to today's operating point).
        double raw_offset_us[4] = {};
        unsigned strip_total = 0, strip_n = 0, strip_missing = 0;
        double strip_raw_offset_us[4] = {};
        double strip_quantile_us[4] = {};
        double strip_median_us = 0;
        // Run96 capture-residual decomposition: per-strip
        // median-subtracted jitter quantile + worst-strip
        // median (lock/geometry level) separately. Run100:
        // the worst-strip median enters net of the lock
        // offset (avg median slack - commanded target over
        // the window), so the fit is independent of lock
        // parking error.
        double strip_median_by_us[4] = {};
        unsigned strip_n_by[4] = {};
        double residual_quantile_us[4] = {};
        double residual_raw_offset_us[4] = {};
        double lock_worst_median_us = 0;
        // Run100: window average of per-judged-second
        // (median slack - commanded target), equal weight
        // per second-bucket. lock_offset_n counts seconds
        // with a sample; valid=false (n=0) means the offset
        // is undefined, never a faked zero - the fit holds
        // loud instead of pricing on the old definition.
        // priced_level_us = worst median - lock offset, the
        // level Late actually prices.
        double lock_offset_us = 0;
        unsigned lock_offset_n = 0;
        bool lock_offset_valid = false;
        double priced_level_us = 0;
        int worst_strip = -1;  // run99 log identity
        double strip_missing_frac = 0;
        double strip_fill = 0;  // strip_total / expected slots
        bool strip_raw_clamped[4] = {};
        // Run101 missing-floor truth: pp<=0 means missing strips
        // alone meet/exceed the candidate late budget, so the
        // target is mathematically unreachable at any offset.
        // residual_raw still reads +6000 (unchanged pricing
        // surface), but the controller must HOLD on this flag,
        // never demand the +6 ms. Reachable pricing unchanged.
        bool residual_unreachable[4] = {};
        bool raw_clamped[4] = {};
        bool raw_valid[4] = {};
    };

    Window window(double now_s, int window_s) const {
        Window w;
        uint32_t hist[kBins] = {};
        uint32_t strip_hist[kBins] = {};
        uint32_t strip_hist_by[4][kBins] = {};
        double depth_sum = 0;
        unsigned late_adopted = 0;
        double lock_offset_bucket_mean_sum = 0;
        for (const auto& b : buckets_) {
            if (b.sec < 0) continue;
            const double age = now_s - double(b.sec);
            if (age < 0 || age >= window_s) continue;
            for (int i = 0; i < kBins; ++i) {
                hist[i] += b.hist[i]; strip_hist[i] += b.strip_hist[i];
                for (int si = 0; si < 4; ++si)
                    strip_hist_by[si][i] += b.strip_hist_by[si][i];
            }
            for (int si = 0; si < 4; ++si) w.strip_n_by[si] += b.strip_n_by[si];
            w.strip_n += b.strip_n; w.strip_missing += b.strip_missing;
            w.adopted += b.adopted;
            w.superseded += b.superseded;
            w.missing += b.missing;
            w.boundary += b.boundary;
            if (b.lock_offset_n) {
                // Equal weight per second, even if a bucket
                // somehow took two samples.
                lock_offset_bucket_mean_sum +=
                    b.lock_offset_sum_us / b.lock_offset_n;
                ++w.lock_offset_n;
            }
            late_adopted += b.late_adopted;
            depth_sum += b.depth_sum_us;
        }
        w.total = w.adopted + w.superseded + w.missing;
        w.strip_total = w.strip_n + w.strip_missing;
        w.strip_missing_frac = w.strip_total
            ? double(w.strip_missing) / double(w.strip_total) : 0;
        w.strip_fill = window_s > 0
            ? double(w.strip_total) /
                  (60.0 * window_s * expected_strips_) : 0;
        if (w.lock_offset_n) {
            w.lock_offset_us = lock_offset_bucket_mean_sum /
                               double(w.lock_offset_n);
            w.lock_offset_valid = true;
        }
        if (w.strip_n) w.strip_median_us = phase_quantile(strip_hist, w.strip_n, 0.5);
        {
            bool have_worst = false;
            uint32_t resid_hist[kBins] = {};
            unsigned resid_n = 0;
            for (int si = 0; si < 4; ++si) {
                if (!w.strip_n_by[si]) continue;
                const double med = phase_quantile(
                    strip_hist_by[si], w.strip_n_by[si], 0.5);
                w.strip_median_by_us[si] = med;
                if (!have_worst || med < w.lock_worst_median_us) {
                    w.lock_worst_median_us = med; have_worst = true;
                    w.worst_strip = si;
                }
                const int shift = int(std::lround(med / kBinWidthUs));
                for (int i = 0; i < kBins; ++i) {
                    const int j = i - shift;
                    if (j >= 0 && j < kBins) {
                        resid_hist[j] += strip_hist_by[si][i];
                        resid_n += strip_hist_by[si][i];
                    }
                }
            }
            // Run100: price the worst-strip level net of the
            // lock's parking offset. Sign: lock parks +delta
            // high => worst median +delta and lock offset
            // +delta, difference unchanged, raw invariant.
            // The opposite sign would double-count (-2delta).
            if (have_worst)
                w.priced_level_us = w.lock_worst_median_us -
                                    w.lock_offset_us;
            for (int c = 0; c < 4; ++c) {
                if (!resid_n || !have_worst) continue;
                const double pp = (kCandidates[c] * double(w.strip_total) -
                                   double(w.strip_missing)) / double(resid_n);
                if (pp <= 0) {
                    w.residual_quantile_us[c] = -kOffsetClampHiUs;
                    w.residual_raw_offset_us[c] = kOffsetClampHiUs;
                    w.strip_raw_clamped[c] = true;
                    w.residual_unreachable[c] = true;
                    continue;
                }
                if (pp >= 1) {
                    w.residual_raw_offset_us[c] = kOffsetClampLoUs;
                    w.strip_raw_clamped[c] = true;
                    continue;
                }
                w.residual_quantile_us[c] =
                    phase_quantile(resid_hist, resid_n, pp);
                w.residual_raw_offset_us[c] = std::clamp(
                    -(w.priced_level_us + w.residual_quantile_us[c]),
                    kOffsetClampLoUs, kOffsetClampHiUs);
            }
        }
        for (int c = 0; c < 4; ++c) {
            if (!w.strip_n) continue;
            const double p = (kCandidates[c] * double(w.strip_total) -
                              double(w.strip_missing)) / double(w.strip_n);
            if (p <= 0) {
                w.strip_raw_offset_us[c] = kOffsetClampHiUs;
                w.strip_quantile_us[c] = -kOffsetClampHiUs;
                w.strip_raw_clamped[c] = true;
                continue;
            }
            if (p >= 1) {
                w.strip_raw_offset_us[c] = kOffsetClampLoUs;
                w.strip_raw_clamped[c] = true;
                continue;
            }
            w.strip_quantile_us[c] = phase_quantile(strip_hist, w.strip_n, p);
            w.strip_raw_offset_us[c] = std::clamp(-w.strip_quantile_us[c],
                                                  kOffsetClampLoUs, kOffsetClampHiUs);
        }
        w.late = late_adopted + w.superseded + w.missing;
        w.fill = window_s > 0 ? double(w.total) / (60.0 * window_s) : 0;
        // Invalid when the window is mostly degraded/link-down
        // time: a diluted fraction prices nothing.
        w.valid = w.total >= unsigned(30 * window_s) && w.adopted > 0 && double(w.missing) <= 0.10 * double(w.total);  // missing-heavy window holds, never drives clamp
        if (!w.total) return w;
        w.late_frac = double(w.late) / double(w.total);
        if (late_adopted) {
            w.depth_mean_us = depth_sum / double(late_adopted);
            w.depth_p90_us = depth_quantile(hist, late_adopted, 0.90);
        }
        w.median_worst_us = phase_quantile(hist, w.adopted, 0.5);
        for (int c = 0; c < 4; ++c) {
            // Offset s with P(worst + s < 0) + sup/total = q:
            // adopted quantile at p = (q*total - sup)/adopted,
            // s = -that phase. p <= 0: even zero adopted-late
            // exceeds q (superseded floor) - clamp, flagged.
            const double p = (kCandidates[c] * double(w.total) -
                              double(w.superseded + w.missing)) /
                             double(w.adopted);
            if (p <= 0) {
                w.raw_offset_us[c] = kOffsetClampHiUs;
                w.raw_clamped[c] = true;
                w.raw_valid[c] = true;
                continue;
            }
            if (p >= 1) {
                w.raw_offset_us[c] = kOffsetClampLoUs;
                w.raw_clamped[c] = true;
                w.raw_valid[c] = true;
                continue;
            }
            double s = -phase_quantile(hist, w.adopted, p);
            w.raw_valid[c] = true;
            if (s < kOffsetClampLoUs || s > kOffsetClampHiUs) {
                s = std::clamp(s, kOffsetClampLoUs, kOffsetClampHiUs);
                w.raw_clamped[c] = true;
            }
            w.raw_offset_us[c] = s;
        }
        return w;
    }

    // Slew/deadband applied would-be offset per candidate,
    // updated once per 5 s readout from the 60 s window.
    // Returns the 60 s window judged.
    Window tick_candidates(double now_s) {
        Window w = window(now_s, 60);
        if (!w.valid) { applied_valid_ = false; return w; }
        // Density at each quantile for the deadband conversion:
        // recomputed from the same buckets (readout cadence).
        uint32_t hist[kBins] = {};
        for (const auto& b : buckets_) {
            if (b.sec < 0) continue;
            const double age = now_s - double(b.sec);
            if (age < 0 || age >= 60) continue;
            for (int i = 0; i < kBins; ++i) hist[i] += b.hist[i];
        }
        for (int c = 0; c < 4; ++c) {
            if (!w.raw_valid[c]) continue;
            if (w.raw_clamped[c]) ++clamp_hits_[c];
            if (!applied_valid_) {
                applied_us_[c] = w.raw_offset_us[c];
                continue;
            }
            const double q = kCandidates[c];
            const double sigma_frac =
                std::sqrt(q * (1.0 - q) / double(w.total));
            const double density =
                density_at(hist, w.adopted, -w.raw_offset_us[c]);
            double deadband = density > 0
                                  ? 2.0 * sigma_frac / density
                                  : 500.0;
            deadband = std::clamp(deadband, 50.0, 500.0);
            deadband_us_[c] = deadband;
            const double delta = w.raw_offset_us[c] - applied_us_[c];
            if (std::fabs(delta) > deadband)
                applied_us_[c] +=
                    std::clamp(delta, -kSlewUsPerTick, kSlewUsPerTick);
        }
        applied_valid_ = true;
        return w;
    }
    bool applied_valid() const { return applied_valid_; }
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
    // Phase value at cumulative fraction p of adopted pictures
    // (bin-centre interpolation within the crossing bin).
    static double phase_quantile(const uint32_t* hist, unsigned n,
                                 double p) {
        if (!n) return 0;
        const double want = p * double(n);
        double cum = 0;
        for (int i = 0; i < kBins; ++i) {
            if (cum + hist[i] >= want && hist[i]) {
                const double frac = (want - cum) / double(hist[i]);
                return kBinLoUs + (double(i) + frac) * kBinWidthUs;
            }
            cum += hist[i];
        }
        return kBinHiUs;
    }
    // Depth (-phase) quantile among late adopted pictures.
    static double depth_quantile(const uint32_t* hist,
                                 unsigned late_adopted, double p) {
        if (!late_adopted) return 0;
        // Bins below 0, deepest first.
        const int zero_bin = int((0.0 - kBinLoUs) / kBinWidthUs);
        // Deepest-first cumulation: depth quantile p is the
        // value p of depths are <=, i.e. (1-p) are deeper.
        // (Run 87 review: p*n here inverted p90 to ~p10.)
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
