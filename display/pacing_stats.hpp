#pragma once
// Frame-pacing measurement for the AR9311 screen lock log
// (display/ar9311_screen.cpp), as pure accumulators so the maths is
// tested without a display (tools/test/pacing_stats_test.cpp), like
// display/tear_fallback.hpp. LOGGING ONLY: nothing here feeds a control
// loop. It exists because the Dec 10 flight felt good at ~50 ms
// whole-picture and stuttery at 30-33 ms racing - cadence variance,
// not average latency, is the suspect, and until now the log could
// not show it. Three measurements, all printed on the 5 s screen-lock
// line so racing and whole-picture packs compare directly:
//
//   - PacingStats: intervals between consecutive ready stamps (the
//     same stamps the lock judges: strip 0 while racing, the whole
//     picture otherwise - the log's beam state says which). Per 5 s
//     window: n, interval p50/p95, standard deviation, late count
//     (interval > 1.5 periods: a refresh with no new picture) and
//     burst count (< 0.5 periods: two pictures in one refresh, one
//     of them replaced or repeated). Intervals spanning a gap
//     (> 4 periods: link drop, mode change) are counted as gaps and
//     excluded, never averaged in as one huge interval.
//   - DegradedDuty: cumulative judged seconds vs degraded seconds
//     since process start (or the last air-unit change), plus trip
//     count. The phase-reliability design budgets degraded duty
//     < 10% of a pack; this is the number that proves or refutes it.
//   - SpanTracker: the strip span (first strip decoded to last
//     strip decoded, EWMA) as the screen sees it from an early
//     picture's bottom ETA less its strip-0 decode stamp - the same
//     EWMA the beam gate races. Measured 10.3-11.3 ms in Dec 10 logs
//     against a 6.8 ms design assumption; logging it per line makes
//     span-vs-target geometry checkable per pack and per mode
//     (540p60 should shrink it). Stale (> 10 s) or never sampled
//     reads -1, never a frozen old value.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace display {

class PacingStats {
  public:
    struct Window {
        unsigned n = 0;          // intervals in the window
        double p50_us = -1;
        double p95_us = -1;
        double sd_us = -1;       // population standard deviation
        double mean_us = -1, max_us = -1;
        unsigned late = 0;       // interval > 1.5 periods
        unsigned burst = 0;      // interval < 0.5 periods
        unsigned gaps = 0;       // discontinuities excluded
    };

    // One ready stamp. period_us is the panel refresh; a stamp after
    // a discontinuity (or the first ever) only re-arms the previous.
    void add_ready(uint64_t stamp_us, double period_us) {
        if (period_us <= 0) { discontinuity(); return; }
        if (have_prev_ && stamp_us > prev_us_) {
            const double interval = double(stamp_us - prev_us_);
            if (interval > 4 * period_us) {
                ++gaps_;
            } else {
                intervals_.push_back(interval);
                if (interval > 1.5 * period_us) ++late_;
                else if (interval < 0.5 * period_us) ++burst_;
            }
        }
        prev_us_ = stamp_us;
        have_prev_ = true;
    }

    // The ready event changed meaning (racing on/off, degraded,
    // another air unit): the next stamp starts a fresh interval.
    void discontinuity() { have_prev_ = false; }

    // The window since the last finalize; intervals clear, the
    // previous stamp survives so the boundary interval is counted
    // in exactly one window.
    Window finalize() {
        Window w;
        w.n = unsigned(intervals_.size());
        w.late = late_;
        w.burst = burst_;
        w.gaps = gaps_;
        if (!intervals_.empty()) {
            std::vector<double> sorted = intervals_;
            std::sort(sorted.begin(), sorted.end());
            const auto at = [&](double q) {
                return sorted[size_t(q * double(sorted.size() - 1))];
            };
            w.p50_us = at(0.5);
            w.p95_us = at(0.95);
            double mean = 0;
            for (const double x : intervals_) mean += x;
            mean /= double(intervals_.size());
            double var = 0;
            for (const double x : intervals_) var += (x - mean) * (x - mean);
            w.sd_us = std::sqrt(var / double(intervals_.size()));
            w.mean_us = mean;
            w.max_us = sorted.back();
        }
        intervals_.clear();
        late_ = burst_ = gaps_ = 0;
        return w;
    }

  private:
    uint64_t prev_us_ = 0;
    bool have_prev_ = false;
    std::vector<double> intervals_;
    unsigned late_ = 0, burst_ = 0, gaps_ = 0;
};

// Presented cadence: intervals between flips that put a new picture
// up (wait_flip vblank stamps), bucketed in refresh periods. This is
// the cadence the eye reads, as opposed to PacingStats' ready
// intervals: 1x is locked, 2x is a repeated refresh + dropped
// picture, burst is two pictures inside one refresh.
class PresentedStats {
  public:
    struct Window {
        unsigned burst = 0, one = 0, two = 0, many = 0, gaps = 0;
        // Run99 measurement only: presented-interval SD/mean/max.
        // Buckets alone hide sub-1.5-period judder and phase
        // sweep; the eye reads this cadence, so log its spread.
        unsigned n = 0;
        double mean_us = -1, sd_us = -1, max_us = -1;
    };
    void add_flip(uint64_t stamp_us, double period_us) {
        if (period_us <= 0) { have_prev_ = false; return; }
        if (have_prev_ && stamp_us > prev_us_) {
            const double interval = double(stamp_us - prev_us_);
            const double k = interval / period_us;
            if (k > 4) ++gaps_;
            else {
                intervals_.push_back(interval);
                if (k < 0.5) ++burst_;
                else if (k < 1.5) ++one_;
                else if (k < 2.5) ++two_;
                else ++many_;
            }
        }
        prev_us_ = stamp_us;
        have_prev_ = true;
    }
    void discontinuity() { have_prev_ = false; }
    Window finalize() {
        Window w;
        w.burst = burst_; w.one = one_; w.two = two_;
        w.many = many_; w.gaps = gaps_;
        w.n = unsigned(intervals_.size());
        if (!intervals_.empty()) {
            double mean = 0, mx = 0;
            for (const double x : intervals_) {
                mean += x; mx = std::max(mx, x);
            }
            mean /= double(intervals_.size());
            double var = 0;
            for (const double x : intervals_)
                var += (x - mean) * (x - mean);
            w.mean_us = mean;
            w.sd_us = std::sqrt(var / double(intervals_.size()));
            w.max_us = mx;
        }
        intervals_.clear();
        burst_ = one_ = two_ = many_ = gaps_ = 0;
        return w;
    }

  private:
    uint64_t prev_us_ = 0;
    bool have_prev_ = false;
    std::vector<double> intervals_;
    unsigned burst_ = 0, one_ = 0, two_ = 0, many_ = 0, gaps_ = 0;
};

class DegradedDuty {
  public:
    // One judged second (the lock tick reached a verdict), and
    // whether racing was degraded during it.
    void judged_second(bool degraded) {
        ++judged_s_;
        if (degraded) ++degraded_s_;
    }
    void trip() { ++trips_; }
    void reset() { judged_s_ = degraded_s_ = 0; trips_ = 0; }
    uint64_t judged_s() const { return judged_s_; }
    uint64_t degraded_s() const { return degraded_s_; }
    unsigned trips() const { return trips_; }
    // -1 before the first judged second: no duty to report yet.
    double duty_pct() const {
        return judged_s_ ? 100.0 * double(degraded_s_) / double(judged_s_) : -1;
    }

  private:
    uint64_t judged_s_ = 0, degraded_s_ = 0;
    unsigned trips_ = 0;
};

class SpanTracker {
  public:
    // One span sample (us) at now_us. Implausible samples (0, or a
    // whole refresh and more - that is a stall, not a span) are
    // dropped, never averaged in.
    void add(double span_us, uint64_t now_us) {
        if (span_us <= 0 || span_us >= 16667) return;
        ewma_us_ = samples_ ? ewma_us_ + 0.25 * (span_us - ewma_us_) : span_us;
        ++samples_;
        last_us_ = now_us;
    }
    void reset() { ewma_us_ = 0; samples_ = 0; last_us_ = 0; }
    // The EWMA, or -1 when never sampled or stale: a span from a
    // previous mode/link must not pose as the current geometry.
    double span_us(uint64_t now_us) const {
        if (!samples_ || now_us < last_us_ || now_us - last_us_ > 10000000)
            return -1;
        return ewma_us_;
    }
    unsigned samples() const { return samples_; }

  private:
    double ewma_us_ = 0;
    unsigned samples_ = 0;
    uint64_t last_us_ = 0;
};

}  // namespace display
