#include "display/capture_fit.hpp"
#include <cmath>
#include <cstdio>
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { ++fails; std::printf("FAIL "); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)
int main() {
    // Air period 16663.5 us (-210 ppm), delay drift +20 ppm:
    // ready period = 16663.5*1.00002, base candidate ~ -170.
    display::CaptureFit f;
    const double period = 16663.5;
    for (int pic = 0; pic < 660; ++pic)
        for (int strip = 0; strip < 4; ++strip) {
            const double cap = 1e9 + pic * period + strip * 4000.0;
            const double done = 2e9 + (cap - 1e9) * 1.00002 + strip * 500.0 +
                                ((pic * 7 + strip * 13) % 5 - 2) * 100.0;
            f.feed(cap, uint64_t(done), strip);
        }
    auto r = f.result(period);
    std::printf("capture fit valid %d n %u used %u slope %.1f rms %.0f base %.1f\n",
                r.valid, r.n, r.used, r.slope_ppm, r.resid_rms_us, r.base_candidate_ppm);
    CHECK(r.valid && r.base_valid, "fit valid");
    CHECK(std::fabs(r.slope_ppm - 20) < 5, "slope %.1f", r.slope_ppm);
    CHECK(std::fabs(r.base_candidate_ppm + 170) < 10, "base %.1f", r.base_candidate_ppm);
    // Outlier tail cannot tilt slope.
    display::CaptureFit g;
    for (int pic = 0; pic < 660; ++pic)
        for (int strip = 0; strip < 4; ++strip) {
            const double cap = 1e9 + pic * period + strip * 4000.0;
            double done = 2e9 + (cap - 1e9) + strip * 500.0;
            if (pic > 600 && strip == 3) done += 8000;
            g.feed(cap, uint64_t(done), strip);
        }
    auto r2 = g.result(period);
    std::printf("outlier fit slope %.1f outliers %u base %.1f\n", r2.slope_ppm, r2.outliers, r2.base_candidate_ppm);
    CHECK(r2.valid && std::fabs(r2.slope_ppm) < 10, "outlier slope %.1f", r2.slope_ppm);
    std::printf(fails ? "capture_fit FAIL %d\n" : "capture_fit PASS\n", fails);
    return fails ? 1 : 0;
}
