// display/strip_phase.hpp: sign, percentiles, worst strip,
// missing/invalid handling. Run 86, log-only measurement.
#include "display/strip_phase.hpp"

#include <cmath>
#include <cstdio>

static int fails = 0;
#define CHECK(cond) do { if (!(cond)) { \
    std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond); ++fails; } } while (0)
#define NEAR(a, b) (std::fabs((a) - (b)) < 2.0)

int main() {
    // 1080p panel, row time 14.8148 us, vblank at 1,000,000.
    const uint64_t V = 1000000;
    const double row_us = 14.8148;
    double p;
    // Strip 0 done 6 ms before vblank: phase +6000 (ahead).
    CHECK(display::strip_phase_us(V, 0, 1080, 1080, row_us, V - 6000, p));
    CHECK(NEAR(p, 6000));
    // Last strip (row 816) reach = V + 816*14.8148 = V+12089;
    // done 2 ms after reach: phase -2000 (beam passed, tears).
    CHECK(display::strip_phase_us(V, 816, 1080, 1080, row_us,
                                  V + 12089 + 2000, p));
    CHECK(NEAR(p, -2000));
    // Refusals: no stamp, row past picture, stale epoch.
    CHECK(!display::strip_phase_us(V, 0, 1080, 1080, row_us, 0, p));
    CHECK(!display::strip_phase_us(V, 1080, 1080, 1080, row_us, V, p));
    CHECK(!display::strip_phase_us(V, 0, 1080, 1080, row_us, V - 50000, p));
    CHECK(!display::strip_phase_us(0, 0, 1080, 1080, row_us, V, p));

    // Accumulation: 100 pictures, strips at rows 0/304/560/816,
    // done offsets chosen so phases are s0 +6000, s1 +4000,
    // s2 +1000, s3 -2000, with s3 drifting -10 us/picture.
    display::StripPhaseStats st;
    const uint32_t rows[4] = {0, 304, 560, 816};
    for (int k = 0; k < 100; ++k) {
        uint64_t done[4];
        const double want[4] = {6000, 4000, 1000, -2000 - 10.0 * k};
        for (int i = 0; i < 4; ++i) {
            const uint64_t reach = display::beam_reach_us(
                V, rows[i], 1080, 1080, row_us);
            done[i] = uint64_t(int64_t(reach) - int64_t(want[i]));
        }
        if (k == 50) done[2] = 0;  // one missing strip 2
        st.add_picture(V, rows, done, 4, 1080, 1080, row_us);
    }
    CHECK(st.pictures == 100);
    CHECK(st.missing[2] == 1);
    CHECK(st.invalid == 0);
    const auto s0 = st.summary(0), s3 = st.summary(3);
    CHECK(s0.valid && s0.n == 100 && NEAR(s0.p50, 6000));
    CHECK(st.summary(2).n == 99);
    // s3 phases -2000..-2990: p05 near the late end, p95 near -2050.
    CHECK(s3.p05 < -2900 && s3.p05 > -3000);
    CHECK(s3.p95 > -2100 && s3.p95 < -2000);
    CHECK(NEAR(s3.min, -2990));
    double wp;
    CHECK(st.worst_strip(&wp) == 3);
    CHECK(NEAR(wp, s3.p05));

    // Empty / bad expected: honest na, no invented zeros.
    display::StripPhaseStats empty;
    CHECK(!empty.summary(0).valid);
    CHECK(empty.worst_strip() == -1);
    const uint64_t done[4] = {V, V, V, V};
    empty.add_picture(V, rows, done, 7, 1080, 1080, row_us);
    CHECK(empty.invalid == 1 && empty.pictures == 1);
    empty.clear();
    CHECK(empty.pictures == 0 && empty.invalid == 0);

    if (fails) { std::printf("%d failures\n", fails); return 1; }
    std::printf("strip_phase_test: all pass\n");
    return 0;
}
