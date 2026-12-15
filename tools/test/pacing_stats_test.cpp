// Frame-pacing measurement (display/pacing_stats.hpp): logging-only
// accumulators for the screen-lock line. No display needed.
#include "display/pacing_stats.hpp"

#include <cmath>
#include <cstdio>

namespace {
int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { ++failures; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)
bool near(double a, double b, double eps = 1.0) { return std::fabs(a - b) <= eps; }
}  // namespace

int main() {
    using display::DegradedDuty;
    using display::PacingStats;
    using display::PresentedStats;
    constexpr double P = 16667;

    // Perfect cadence: every interval one period, no late/burst.
    {
        PacingStats p;
        for (int i = 0; i <= 60; ++i) p.add_ready(uint64_t(i * P), P);
        const auto w = p.finalize();
        CHECK(w.n == 60 && near(w.p50_us, P) && near(w.p95_us, P) &&
              near(w.sd_us, 0) && w.late == 0 && w.burst == 0 && w.gaps == 0,
              "perfect cadence n=%u p50=%.0f sd=%.0f late=%u burst=%u",
              w.n, w.p50_us, w.sd_us, w.late, w.burst);
        // Window cleared; the boundary stamp survives.
        p.add_ready(uint64_t(61 * P), P);
        CHECK(p.finalize().n == 1, "boundary interval counted once");
    }
    // Jittery racing: alternating short/long intervals, a missed
    // refresh (2 periods = late) and a burst pair (0.2 period).
    {
        PacingStats p;
        uint64_t t = 0;
        p.add_ready(t, P);
        for (int i = 0; i < 30; ++i) { t += 12000; p.add_ready(t, P); t += 21334; p.add_ready(t, P); }
        t += 33334; p.add_ready(t, P);   // late
        t += 3333; p.add_ready(t, P);    // burst
        const auto w = p.finalize();
        CHECK(w.late == 1 && w.burst == 1, "late=%u burst=%u", w.late, w.burst);
        CHECK(w.sd_us > 4000, "jitter sd=%.0f", w.sd_us);
        CHECK(w.p95_us >= 21334, "p95=%.0f", w.p95_us);
    }
    // A link gap is excluded, not one huge interval; a discontinuity
    // (mode change) likewise.
    {
        PacingStats p;
        p.add_ready(0, P);
        p.add_ready(uint64_t(P), P);
        p.add_ready(uint64_t(P) + 5000000, P);  // 5 s gap
        p.add_ready(uint64_t(P) + 5000000 + uint64_t(P), P);
        auto w = p.finalize();
        CHECK(w.n == 2 && w.gaps == 1 && near(w.p95_us, P),
              "gap n=%u gaps=%u p95=%.0f", w.n, w.gaps, w.p95_us);
        p.discontinuity();
        p.add_ready(99999999, P);
        p.add_ready(99999999 + uint64_t(P), P);
        w = p.finalize();
        CHECK(w.n == 1 && w.gaps == 0, "discontinuity n=%u gaps=%u", w.n, w.gaps);
    }
    // Empty window reads -1, never 0 posing as perfect.
    {
        PacingStats p;
        const auto w = p.finalize();
        CHECK(w.n == 0 && w.p50_us == -1 && w.sd_us == -1, "empty window");
    }
    // Degraded duty: cumulative, trips, reset.
    {
        DegradedDuty d;
        CHECK(d.duty_pct() == -1, "no judged seconds yet");
        for (int i = 0; i < 90; ++i) d.judged_second(false);
        d.trip();
        for (int i = 0; i < 10; ++i) d.judged_second(true);
        CHECK(near(d.duty_pct(), 10, 0.01) && d.trips() == 1 &&
              d.judged_s() == 100 && d.degraded_s() == 10,
              "duty=%.1f trips=%u", d.duty_pct(), d.trips());
        d.reset();
        CHECK(d.duty_pct() == -1 && d.trips() == 0, "reset");
    }
    // Presented intervals: locked 1x, a repeat 2x, a burst, a gap.
    {
        PresentedStats p;
        uint64_t t = 0;
        p.add_flip(t, P);
        for (int i = 0; i < 59; ++i) { t += uint64_t(P); p.add_flip(t, P); }
        t += 2 * uint64_t(P); p.add_flip(t, P);
        t += 3000; p.add_flip(t, P);
        t += 5000000; p.add_flip(t, P);
        const auto w = p.finalize();
        CHECK(w.one == 59 && w.two == 1 && w.burst == 1 && w.gaps == 1 && w.many == 0,
              "presented 1x=%u 2x=%u burst=%u gaps=%u", w.one, w.two, w.burst, w.gaps);
    }
    if (failures) std::printf("%d failures\n", failures);
    else std::printf("pacing_stats: all checks passed\n");
    return failures ? 1 : 0;
}
