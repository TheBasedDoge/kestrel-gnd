#pragma once
// Capture-residual drift fit (canonical, run97): per-strip
// decode-done (goggle clock) against strip capture time
// (air clock cap + row readout offset), LSQ over a 10 s
// window, value updated every 5 s by the caller. Intercept
// absorbs clock offset + mean pipeline delay; residuals are
// strip timing deviation. Slope b = d(done)/d(cap); ready
// period = b * air capture period, so base candidate =
// (ready_period/nominal - 1) ppm (trim sign). Robust two-pass: second
// pass drops residuals beyond max(3 sigma, 2 ms) so resend
// tails cannot tilt slope. Jump/step in delay shifts
// intercept, not slope: caller segments on jump.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <vector>

namespace display {

struct CaptureFit {
    static constexpr double kWindowS = 10.0;
    static constexpr double kNominalPeriodUs = 1000000.0 / 60.0;
    struct Result {
        bool valid = false;
        unsigned n = 0, used = 0, outliers = 0;
        double span_s = 0, slope_ppm = 0;      // (b-1)*1e6
        double resid_rms_us = 0, resid_p95_us = 0, resid_q99_us = 0;
        double base_candidate_ppm = 0;         // needs air period
        bool base_valid = false;
    };
    void feed(double cap_air_us, uint64_t done_goggle_us, int strip = 0) {
        if (!(cap_air_us > 0) || !done_goggle_us) return;
        if (!samples_.empty() && cap_air_us <= samples_.back().cap - 200000.0) {
            samples_.clear();  // epoch/link change
            ++resets_;
        }
        samples_.push_back({cap_air_us, double(done_goggle_us), strip});
        while (samples_.size() > 1 &&
               cap_air_us - samples_.front().cap > kWindowS * 1e6)
            samples_.pop_front();
    }
    void segment() { samples_.clear(); ++resets_; }
    unsigned resets() const { return resets_; }
    // air_period_us: LSQ capture period (air clock), 0 unknown.
    Result result(double air_period_us) const {
        Result r;
        r.n = unsigned(samples_.size());
        if (samples_.size() < 600) return r;
        const double span = samples_.back().cap - samples_.front().cap;
        r.span_s = span / 1e6;
        if (span < 9.0e6) return r;
        const double x0 = samples_.front().cap;
        const double y0 = samples_.front().done;
        auto fit = [&](const std::vector<char>& keep, double& a, double& b,
                       unsigned& used) {
            // Strip fixed effects: per-strip mean delay (encode
            // span) must not tilt slope via row-cap offsets.
            double mx[8] = {}, my[8] = {}; unsigned mn[8] = {};
            for (size_t i = 0; i < samples_.size(); ++i) {
                if (!keep.empty() && !keep[i]) continue;
                const int st = std::clamp(samples_[i].strip, 0, 7);
                mx[st] += (samples_[i].cap - x0) / 1e6;
                my[st] += samples_[i].done - y0; ++mn[st];
            }
            for (int st = 0; st < 8; ++st)
                if (mn[st]) { mx[st] /= mn[st]; my[st] /= mn[st]; }
            double sx = 0, sy = 0, sxx = 0, sxy = 0;
            used = 0;
            for (size_t i = 0; i < samples_.size(); ++i) {
                if (!keep.empty() && !keep[i]) continue;
                const int st = std::clamp(samples_[i].strip, 0, 7);
                const double x = (samples_[i].cap - x0) / 1e6 - mx[st];
                const double y = samples_[i].done - y0 - my[st];
                sx += x; sy += y; sxx += x * x; sxy += x * y; ++used;
            }
            const double n = double(used);
            const double den = n * sxx - sx * sx;
            if (used < 300 || !(den > 0)) return false;
            b = (n * sxy - sx * sy) / den;   // us per s = ppm
            a = (sy - b * sx) / n;
            return true;
        };
        double a = 0, b = 0;
        unsigned used = 0;
        if (!fit({}, a, b, used)) return r;
        // Per-strip intercept offsets for residuals.
        double off[8] = {}; unsigned on[8] = {};
        for (size_t i = 0; i < samples_.size(); ++i) {
            const int st = std::clamp(samples_[i].strip, 0, 7);
            off[st] += (samples_[i].done - y0) - b * (samples_[i].cap - x0) / 1e6;
            ++on[st];
        }
        for (int st = 0; st < 8; ++st) if (on[st]) off[st] /= on[st];
        std::vector<double> resid(samples_.size());
        double ss = 0;
        for (size_t i = 0; i < samples_.size(); ++i) {
            const int st = std::clamp(samples_[i].strip, 0, 7);
            const double x = (samples_[i].cap - x0) / 1e6;
            resid[i] = (samples_[i].done - y0) - (off[st] + b * x);
            ss += resid[i] * resid[i];
        }
        const double sigma = std::sqrt(ss / double(samples_.size()));
        const double gate = std::max(3.0 * sigma, 2000.0);
        std::vector<char> keep(samples_.size(), 1);
        for (size_t i = 0; i < samples_.size(); ++i)
            if (std::fabs(resid[i]) > gate) { keep[i] = 0; ++r.outliers; }
        if (r.outliers && !fit(keep, a, b, used)) return r;
        r.used = used;
        std::vector<double> abs_resid;
        abs_resid.reserve(used);
        ss = 0;
        for (size_t i = 0; i < samples_.size(); ++i) {
            if (!keep[i]) continue;
            const int st = std::clamp(samples_[i].strip, 0, 7);
            const double x = (samples_[i].cap - x0) / 1e6;
            const double e = (samples_[i].done - y0) - (off[st] + b * x);
            abs_resid.push_back(std::fabs(e));
            ss += e * e;
        }
        std::sort(abs_resid.begin(), abs_resid.end());
        r.resid_rms_us = std::sqrt(ss / double(used));
        r.resid_p95_us = abs_resid[size_t(0.95 * double(abs_resid.size() - 1))];
        r.resid_q99_us = abs_resid[size_t(0.99 * double(abs_resid.size() - 1))];
        r.slope_ppm = b - 1e6;  // delay drift ppm
        if (std::fabs(r.slope_ppm) > 2000.0 || r.resid_rms_us > 3000.0) return r;
        r.valid = true;
        if (air_period_us > 0) {
            const double ready_period =
                air_period_us * (b / 1e6);
            r.base_candidate_ppm =
                (ready_period / kNominalPeriodUs - 1.0) * 1e6;  // trim sign: shorter ready period = negative trim
            r.base_valid = std::fabs(r.base_candidate_ppm) <= 300.0;
        }
        return r;
    }

  private:
    struct Sample { double cap, done; int strip; };
    std::deque<Sample> samples_;
    unsigned resets_ = 0;
};

}  // namespace display
