// display/air_lsq.hpp decomposition (run 86): camera jitter
// with constant clock skew must land in the 4 s air LSQ only;
// clock skew drift with a clean camera must land in the 60 s
// skew estimator only.
#include "display/air_lsq.hpp"

#include <cmath>
#include <cstdio>
#include <random>

static int fails = 0;
#define CHECK(cond) do { if (!(cond)) { \
    std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond); ++fails; } } while (0)

int main() {
    std::mt19937 rng(42);
    std::normal_distribution<double> jitter(0, 300);  // camera, us
    std::normal_distribution<double> pipe(0, 800);    // pipeline, us
    const double period = 1000000.0 / 60.0;

    // Case 1: jittery camera (sigma 300 us), camera period
    // +100 ppm, constant clock offset, zero skew drift, noisy
    // pipeline. Air LSQ: period ~+100 ppm, resid RMS ~300.
    // Skew: ~0 ppm despite pipeline noise.
    {
        display::AirLsq4s air;
        display::ClockSkewLong skew;
        const uint64_t cap0 = 100000000, off = 5000000;
        for (int k = 0; k < 3600; ++k) {  // 60 s
            const double cap = cap0 + k * period * 1.0001 + jitter(rng);
            const double ready = cap + off + 20000 +
                                 std::fabs(pipe(rng));  // one-sided late
            air.feed(uint64_t(cap));
            skew.feed(uint64_t(cap), uint64_t(ready));
        }
        const auto a = air.result();
        const auto s = skew.result();
        std::printf("case1 air valid %d n %u period %+.1f ppm rms %.0f p95 %.0f; "
                    "skew valid %d n %u span %.0f skew %+.1f ppm\n",
                    a.valid, a.n, a.period_ppm, a.resid_rms_us,
                    a.resid_p95_us, s.valid, s.n, s.span_s, s.skew_ppm);
        CHECK(a.valid && std::fabs(a.period_ppm - 100) < 30);
        CHECK(a.resid_rms_us > 200 && a.resid_rms_us < 450);
        CHECK(s.valid && std::fabs(s.skew_ppm) < 30);
    }
    // Case 2: clean camera (sigma 20 us, period -210 ppm),
    // goggle clock gaining +200 ppm on air. Air LSQ must report
    // the clean camera, untouched by skew; skew estimator must
    // report ~+200 ppm.
    {
        display::AirLsq4s air;
        display::ClockSkewLong skew;
        std::normal_distribution<double> clean(0, 20);
        const uint64_t cap0 = 200000000, off = 9000000;
        for (int k = 0; k < 3600; ++k) {
            const double cap = cap0 + k * period * (1 - 210e-6) + clean(rng);
            const double ready = cap + off + 20000 +
                                 (cap - cap0) * 200e-6 + std::fabs(pipe(rng));
            air.feed(uint64_t(cap));
            skew.feed(uint64_t(cap), uint64_t(ready));
        }
        const auto a = air.result();
        const auto s = skew.result();
        std::printf("case2 air valid %d period %+.1f ppm rms %.0f; "
                    "skew valid %d skew %+.1f ppm resid-p95 %.0f\n",
                    a.valid, a.period_ppm, a.resid_rms_us,
                    s.valid, s.skew_ppm, s.resid_p95_us);
        CHECK(a.valid && std::fabs(a.period_ppm + 210) < 30);
        CHECK(a.resid_rms_us < 80);
        CHECK(s.valid && std::fabs(s.skew_ppm - 200) < 40);
    }
    // Gaps/epochs: dropped picture keeps index; epoch jump resets.
    {
        display::AirLsq4s air;
        for (int k = 0; k < 300; ++k) {
            if (k == 150) continue;  // one dropped
            air.feed(300000000 + uint64_t(k * period));
        }
        const auto a = air.result();
        CHECK(a.valid && a.gaps == 1 && std::fabs(a.period_ppm) < 30);
        air.feed(1000);  // epoch restart
        CHECK(!air.result().valid);
    }
    // Constancy: stable period -> tiny range/sd; drift shows.
    {
        display::PeriodConstancy pc;
        for (int i = 0; i < 12; ++i) pc.add(-210 + (i % 2 ? 1 : -1));
        const auto st = pc.stats();
        CHECK(st.n == 12 && st.max - st.min == 2 && st.sd < 1.5);
        for (int i = 0; i < 12; ++i) pc.add(-210 + i * 10);
        CHECK(pc.stats().max - pc.stats().min > 80);
    }
    // Jump vs slope: +5 ms offset step at 30 s, constant slope.
    // Skew must stay ~0, step counted ~+5000, offset jumps.
    {
        display::ClockSkewLong skew;
        const uint64_t cap0 = 400000000, off = 7000000;
        for (int k = 0; k < 7200; ++k) {  // 120 s
            const double cap = cap0 + k * period;
            const double step = k >= 1800 ? 5000 : 0;
            const double burst = (k % 600 == 300) ? 8000 : 0;  // resend burst
            skew.feed(uint64_t(cap),
                      uint64_t(cap + off + 20000 + step + burst +
                               std::fabs(pipe(rng))));
        }
        const auto s = skew.result();
        std::printf("jump skew valid %d skew %+.1f ppm steps %u last %+.0f outliers %u\n",
                    s.valid, s.skew_ppm, s.steps, s.last_step_us, s.outliers);
        CHECK(s.valid && std::fabs(s.skew_ppm) < 40);
        CHECK(s.steps == 1 && std::fabs(s.last_step_us - 5000) < 1500);
        CHECK(s.outliers > 0);
    }
    // Air stamp jump: +5 ms at 2 s, period constant. Slope
    // re-forms clean, step counted, period not dragged.
    {
        display::AirLsq4s air;
        for (int k = 0; k < 600; ++k) {
            const double cap = 500000000 + k * period * (1 - 210e-6) +
                               (k >= 120 ? 5000 : 0);
            air.feed(uint64_t(cap));
        }
        const auto a = air.result();
        std::printf("air jump valid %d period %+.1f ppm steps %u last %+.0f\n",
                    a.valid, a.period_ppm, a.steps, a.last_step_us);
        CHECK(a.valid && std::fabs(a.period_ppm + 210) < 40);
        CHECK(a.steps == 1 && std::fabs(a.last_step_us - 5000) < 500);
    }
    // Long base candidate: air -210 + skew +200 -> period ~-10.
    CHECK(std::fabs(display::long_period_ppm(-210, 200) + 10) < 1);
    if (fails) { std::printf("%d failures\n", fails); return 1; }
    std::printf("air_lsq_test: all pass\n");
    return 0;
}
