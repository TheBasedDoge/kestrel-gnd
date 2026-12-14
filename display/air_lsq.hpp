#pragma once
// Air-side LSQ decomposition (Alex's design): two measurements
// that must not contaminate each other. AirLsq4s period
// actuates indirectly via capture-fit base candidate (run97);
// ClockSkewLong is shadow/log only.
//
// 1. AirLsq4s - purely air-side base measurement. Fits ONLY the
//    air capture stamps (cap_air_us, air clock) against picture
//    index over a 4 s window: cap = a + period*k. No goggle
//    ready/decode/TDD/resend timestamp enters, so goggle clock
//    skew and pipeline jitter cannot tilt it. Residuals are the
//    camera's own period jitter (plus air stamp quantisation).
//    period_ppm is period vs nominal 1/60 s, in air-clock terms:
//    it conflates camera crystal and air clock crystal, which no
//    ground-side math can separate - that is the honest label.
//
// 2. ClockSkewLong - air-to-goggle clock difference, separate
//    estimator, 60 s window. d = ready_goggle - cap_air over the
//    paired stamps; the lower envelope (p10 of each half, run
//    84's tail method stretched to 60 s) rides the delay floor a
//    resend/TDD tail cannot tilt. Slope = clock skew ppm
//    (goggle clock gaining on air clock, plus any true pipeline
//    delay drift - indistinguishable, labelled as such).
//
// Skew actuates nothing; air period feeds capture base only.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <utility>
#include <vector>

namespace display {

struct AirLsq4s {
    static constexpr double kNominalPeriodUs = 1000000.0 / 60.0;
    static constexpr uint64_t kWindowUs = 4000000;
    struct Result {
        bool valid = false;
        unsigned n = 0;
        double span_s = 0, period_us = 0, period_ppm = 0;
        double resid_rms_us = 0, resid_p95_us = 0, resid_max_us = 0;
        unsigned gaps = 0, resets = 0, steps = 0;
        double last_step_us = 0;
    };
    // cap_air_us stamps, air clock. Zero = missing, skipped.
    // A stamp that does not advance, or jumps implausibly,
    // resets the segment (epoch/link change), counted.
    void feed(uint64_t cap_air_us) {
        if (!cap_air_us) return;
        if (!caps_.empty()) {
            const int64_t d = int64_t(cap_air_us) - int64_t(caps_.back().second);
            if (d <= 0 || d > 200000) {  // epoch change / long gap
                caps_.clear();
                ++resets_;
                index_ = 0;
            } else {
                // Infer dropped pictures from the interval so the
                // index axis stays true across a lost picture.
                const long steps = std::lround(double(d) / kNominalPeriodUs);
                const double dev = double(d) - steps * kNominalPeriodUs;
                if (steps < 1 || std::fabs(dev) > 2000.0) {
                    // Big jump in air stamps: an offset/epoch step,
                    // not a slope change (Alex: jumps jump
                    // directly). Reset the segment - intercept
                    // steps at once, slope re-forms clean - and
                    // count it separately from period.
                    if (steps >= 1 && std::fabs(dev) <= 0.4 * kNominalPeriodUs) {
                        ++steps_;
                        last_step_us_ = dev;
                    }
                    caps_.clear();
                    ++resets_;
                    index_ = 0;
                } else {
                    if (steps > 1) gaps_ += unsigned(steps - 1);
                    index_ += uint64_t(steps);
                }
            }
        }
        caps_.push_back({index_, cap_air_us});
        while (caps_.size() > 1 &&
               cap_air_us - caps_.front().second > kWindowUs)
            caps_.pop_front();
    }
    void reset() { caps_.clear(); index_ = 0; ++resets_; }
    Result result() const {
        Result r;
        r.gaps = gaps_;
        r.resets = resets_;
        r.steps = steps_;
        r.last_step_us = last_step_us_;
        r.n = unsigned(caps_.size());
        if (caps_.size() < 120) return r;
        const double span = double(caps_.back().second - caps_.front().second);
        r.span_s = span / 1e6;
        if (span < 2.0e6) return r;
        // Least squares cap = a + period*k, k rebased to window start.
        const double k0 = double(caps_.front().first);
        const double c0 = double(caps_.front().second);
        double sk = 0, sc = 0, skk = 0, skc = 0;
        const double n = double(caps_.size());
        for (const auto& [k, c] : caps_) {
            const double kk = double(k) - k0, cc = double(c) - c0;
            sk += kk; sc += cc; skk += kk * kk; skc += kk * cc;
        }
        const double denom = n * skk - sk * sk;
        if (!(denom > 0)) return r;
        const double period = (n * skc - sk * sc) / denom;
        const double a = (sc - period * sk) / n;
        std::vector<double> resid;
        resid.reserve(caps_.size());
        double ss = 0;
        for (const auto& [k, c] : caps_) {
            const double e = (double(c) - c0) - (a + period * (double(k) - k0));
            resid.push_back(std::fabs(e));
            ss += e * e;
        }
        std::sort(resid.begin(), resid.end());
        r.valid = true;
        r.period_us = period;
        r.period_ppm = (period / kNominalPeriodUs - 1.0) * 1e6;
        r.resid_rms_us = std::sqrt(ss / n);
        r.resid_p95_us = resid[size_t(0.95 * double(resid.size() - 1))];
        r.resid_max_us = resid.back();
        return r;
    }

  private:
    std::deque<std::pair<uint64_t, uint64_t>> caps_;  // (index, cap_air_us)
    uint64_t index_ = 0;
    unsigned gaps_ = 0, resets_ = 0, steps_ = 0;
    double last_step_us_ = 0;
};

// Long-average acquired/tracking base candidate (Alex: SCHED
// acquired should average longer; clock drift is slow). Ready
// period in goggle-clock terms from the decomposition:
// period_ppm_long ~= air period ppm + clock skew ppm (product
// term negligible at these magnitudes). Compare against actual
// base (5 s fit, 0.05/s blend in TRACK): if base60 is steadier
// and phase holds, TRACK slope authority can move to it later.
// Shadow only; sign is period-vs-nominal, base_ sign convention
// may differ - judge magnitude/stability, not equality, until
// device logs pin the relationship.
inline double long_period_ppm(double air_period_ppm, double skew_ppm) {
    return air_period_ppm + skew_ppm +
           air_period_ppm * skew_ppm / 1e6;
}

struct ClockSkewLong {
    static constexpr uint64_t kWindowUs = 60000000;  // 60 s
    struct Result {
        bool valid = false;
        unsigned n = 0;
        double span_s = 0, skew_ppm = 0;
        double floor_us = 0;      // p10 of d, recent half (offset+floor delay)
        double resid_p95_us = 0;  // detrended delay spread above floor
        unsigned resets = 0, steps = 0, outliers = 0;
        double last_step_us = 0;
    };
    // Paired stamps: air capture, goggle ready (strip-0 decode
    // end in TEAR). Either zero = skipped.
    void feed(uint64_t cap_air_us, uint64_t ready_goggle_us) {
        if (!cap_air_us || !ready_goggle_us) return;
        if (!pairs_.empty() && cap_air_us <= pairs_.back().first) {
            pairs_.clear();
            recent_d_.clear();
            pending_.clear();
            ++resets_;
        }
        // Step vs slope (Alex: big jumps jump directly, they do
        // not change the slope): a sustained shift of the delay
        // floor is an offset step (RF/resend/transport), handled
        // by resetting the segment so skew re-forms on the new
        // floor; transient bursts are outliers the lower
        // envelope already ignores, counted here.
        const double d = double(int64_t(ready_goggle_us) -
                                int64_t(cap_air_us));
        if (recent_d_.size() >= 120) {
            std::vector<double> sorted(recent_d_.begin(), recent_d_.end());
            const size_t fi = size_t(0.10 * double(sorted.size() - 1));
            std::nth_element(sorted.begin(), sorted.begin() + fi, sorted.end());
            const double floor = sorted[fi];
            if (std::fabs(d - floor) > 3000.0) {
                ++outliers_;
                pending_.push_back({cap_air_us, ready_goggle_us});
                if (pending_.size() >= 60) {
                    // 1 s sustained at the new level: step.
                    std::vector<double> pd;
                    for (const auto& pr : pending_)
                        pd.push_back(double(int64_t(pr.second) -
                                            int64_t(pr.first)));
                    std::sort(pd.begin(), pd.end());
                    const double new_floor =
                        pd[size_t(0.10 * double(pd.size() - 1))];
                    if (std::fabs(new_floor - floor) > 3000.0) {
                        ++steps_;
                        last_step_us_ = new_floor - floor;
                        pairs_.clear();
                        recent_d_.clear();
                        for (const auto& pr : pending_) {
                            pairs_.push_back(pr);
                            recent_d_.push_back(double(
                                int64_t(pr.second) - int64_t(pr.first)));
                        }
                    }
                    pending_.clear();
                }
                return;  // held out of the fit either way
            }
            pending_.clear();
        }
        recent_d_.push_back(d);
        while (recent_d_.size() > 180) recent_d_.pop_front();
        pairs_.push_back({cap_air_us, ready_goggle_us});
        while (pairs_.size() > 1 &&
               cap_air_us - pairs_.front().first > kWindowUs)
            pairs_.pop_front();
    }
    void reset() { pairs_.clear(); recent_d_.clear(); pending_.clear(); ++resets_; }
    unsigned steps() const { return steps_; }
    Result result() const {
        Result r;
        r.resets = resets_;
        r.steps = steps_;
        r.outliers = outliers_;
        r.last_step_us = last_step_us_;
        r.n = unsigned(pairs_.size());
        if (pairs_.size() < 600) return r;  // ~10 s minimum to judge
        const double span = double(pairs_.back().first - pairs_.front().first);
        r.span_s = span / 1e6;
        // Full-window gate (run 87 measurement review): a 10 s
        // span read "valid" skew60 was phantom precision; the
        // 60 s estimator is valid only near full window. Span/n
        // still log so the forming state is visible.
        if (span < 55.0e6) return r;
        // Lower-envelope slope: p10 of d in each half over the
        // median-cap separation (run 84 tail method, 60 s span).
        const size_t half = pairs_.size() / 2;
        const auto p10_d = [&](size_t lo, size_t hi) {
            std::vector<double> d;
            d.reserve(hi - lo);
            for (size_t i = lo; i < hi; ++i)
                d.push_back(double(int64_t(pairs_[i].second) -
                                   int64_t(pairs_[i].first)));
            const size_t di = size_t(0.10 * double(d.size() - 1));
            std::nth_element(d.begin(), d.begin() + di, d.end());
            return d[di];
        };
        const double d_early = p10_d(0, half);
        const double d_late = p10_d(half, pairs_.size());
        const double cap_early = double(pairs_[half / 2].first);
        const double cap_late =
            double(pairs_[half + (pairs_.size() - half) / 2].first);
        if (!(cap_late > cap_early)) return r;
        const double slope = (d_late - d_early) / (cap_late - cap_early);
        // Plausibility (boundary audit S2): an epoch jump could
        // read ~166,000 ppm "valid". Crystals do not do that;
        // refuse rather than log a fantasy skew.
        if (std::fabs(slope * 1e6) > 2000.0) return r;
        r.valid = true;
        r.skew_ppm = slope * 1e6;
        r.floor_us = d_late;
        // Detrended delay above the floor line, p95: pipeline
        // jitter the skew estimate does not absorb.
        std::vector<double> resid;
        resid.reserve(pairs_.size());
        const double cap0 = double(pairs_.front().first);
        const double floor0 = d_early - slope * (cap_early - cap0);
        for (const auto& [cap, ready] : pairs_) {
            const double d = double(int64_t(ready) - int64_t(cap));
            resid.push_back(d - (floor0 + slope * (double(cap) - cap0)));
        }
        std::sort(resid.begin(), resid.end());
        r.resid_p95_us = resid[size_t(0.95 * double(resid.size() - 1))];
        return r;
    }

  private:
    std::deque<std::pair<uint64_t, uint64_t>> pairs_;
    std::deque<double> recent_d_;
    std::vector<std::pair<uint64_t, uint64_t>> pending_;
    unsigned resets_ = 0, steps_ = 0, outliers_ = 0;
    double last_step_us_ = 0;
};

// Window-to-window constancy of the fitted air period (Alex:
// "the lsq part basically was constant" - this verifies it on
// device). One sample per 5 s log window, last 12 kept (~60 s):
// range and sd of period_ppm across windows. The skew estimator
// is the part expected to move; this should not.
struct PeriodConstancy {
    static constexpr size_t kKeep = 12;
    void add(double period_ppm) {
        v_.push_back(period_ppm);
        while (v_.size() > kKeep) v_.pop_front();
    }
    struct Stats { unsigned n = 0; double min = 0, max = 0, sd = 0; };
    Stats stats() const {
        Stats st;
        st.n = unsigned(v_.size());
        if (v_.empty()) return st;
        st.min = st.max = v_.front();
        double mean = 0;
        for (double x : v_) { mean += x; st.min = std::min(st.min, x); st.max = std::max(st.max, x); }
        mean /= double(v_.size());
        double ss = 0;
        for (double x : v_) ss += (x - mean) * (x - mean);
        st.sd = std::sqrt(ss / double(v_.size()));
        return st;
    }
  private:
    std::deque<double> v_;
};

}  // namespace display
