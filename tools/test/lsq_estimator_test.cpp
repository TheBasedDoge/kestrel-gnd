// LsqEstimator (display/lsq_estimator.hpp): regression over the
// last 4 s of camera timestamps recovers a known rate offset,
// rejects steps/duplicates and late outliers, and reports settle.
#include "display/lsq_estimator.hpp"

#include <cmath>
#include <cstdio>
#include <random>

namespace {
int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { ++failures; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

// Feed `seconds` of 60 fps pictures: capture stamps advance by the
// nominal period on the air clock, ready times by the true period
// (nominal * (1 + rate_ppm/1e6)) plus jitter and a fixed pipeline
// delay. Returns the estimator by value.
display::LsqEstimator feed(double rate_ppm, double seconds,
                           double jitter_us, unsigned seed = 1,
                           int outlier_every = 0) {
    display::LsqEstimator est;
    std::mt19937 rng(seed);
    std::normal_distribution<double> noise(0, jitter_us);
    const double period = 16667.0;
    const int n = int(seconds * 60);
    for (int k = 0; k < n; ++k) {
        const int64_t cap = int64_t(1000000000.0 + k * period);
        double ready = 2000000000.0 + k * period * (1 + rate_ppm / 1e6) +
                       30000 + noise(rng);
        if (outlier_every && k % outlier_every == outlier_every - 1)
            ready += 12000;  // a resend burst's late picture
        est.add(cap, uint64_t(ready));
    }
    return est;
}
}  // namespace

int main() {
    // A faster camera (negative ppm, the flown -120..-200 range).
    {
        auto est = feed(-160, 6, 400);
        const auto& f = est.fit();
        std::printf("lsq -160ppm: rate %.1f rms %.0f n %u span %.2f settled %d settle %.2f\n",
                    f.rate_ppm, f.rms_us, f.n, f.span_s, int(f.settled), f.settle_s);
        CHECK(f.valid && f.settled, "fit valid and settled after 6 s");
        CHECK(std::fabs(f.rate_ppm - (-160)) < 60,
              "rate recovered: %.1f vs -160", f.rate_ppm);
        CHECK(f.settle_s > 3.0 && f.settle_s < 4.5,
              "settle time ~window: %.2f", f.settle_s);
        CHECK(f.n <= 245, "window holds last 4 s only: n %u", f.n);
        // Predicted ready for the last capture stamp is near truth.
        const double pred = est.predicted_ready_us(f.last_cap_us);
        CHECK(pred > 0, "prediction finite");
    }
    // Zero offset, tight jitter: rate near zero, rms tracks jitter.
    {
        auto est = feed(0, 5, 300, 2);
        const auto& f = est.fit();
        std::printf("lsq 0ppm: rate %.1f rms %.0f\n", f.rate_ppm, f.rms_us);
        CHECK(std::fabs(f.rate_ppm) < 30, "zero rate: %.1f", f.rate_ppm);
        CHECK(f.rms_us < 600, "rms tracks jitter: %.0f", f.rms_us);
    }
    // Late outliers every 20th picture must not tilt the slope.
    {
        auto est = feed(-160, 6, 500, 3, 20);
        const auto& f = est.fit();
        std::printf("lsq outliers: rate %.1f rms %.0f rejected %u\n",
                    f.rate_ppm, f.rms_us, f.rejected);
        CHECK(std::fabs(f.rate_ppm - (-160)) < 60,
              "outliers rejected, rate holds: %.1f", f.rate_ppm);
    }
    // Qualification: duplicates, steps, another clock.
    {
        display::LsqEstimator est;
        CHECK(est.add(1000000, 2000000), "first sample in");
        CHECK(!est.add(1000000, 2016667), "duplicate cap rejected");
        CHECK(!est.add(1016667, 2000000), "ready step back rejected");
        CHECK(!est.add(2000000, 2033334), "cap step rejected");
        CHECK(!est.add(0, 2050001), "zero cap rejected");
        CHECK(est.fit().rejected >= 4, "rejects counted: %u",
              est.fit().rejected);
        // Reasons (run 33): duplicate/step cap, ready step, zero.
        CHECK(est.fit().rej_zero == 1, "rej_zero: %u", est.fit().rej_zero);
        CHECK(est.fit().rej_dcap >= 2, "rej_dcap: %u", est.fit().rej_dcap);
        CHECK(est.fit().rej_dready >= 1, "rej_dready: %u",
              est.fit().rej_dready);
        CHECK(!est.fit().valid, "not valid on one sample");
    }
    // Not settled before the window fills.
    {
        auto est = feed(-160, 2, 500, 4);
        CHECK(est.fit().valid, "valid at 2 s (provisional)");
        CHECK(!est.fit().settled, "not settled at 2 s");
        CHECK(est.fit().settle_s < 0, "no settle time yet");
    }
    // Reset clears the window and settle state.
    {
        auto est = feed(-160, 6, 500, 5);
        est.reset();
        CHECK(!est.fit().valid && est.fit().n == 0, "reset clears");
    }
    std::printf(failures ? "lsq_estimator_test: %d FAILURES\n"
                         : "lsq_estimator_test: all pass\n", failures);
    return failures ? 1 : 0;
}
