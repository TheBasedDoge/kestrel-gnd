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

    // Boundary: phase crossing 0 (done at reach -/+), uniform
    // and bimodal distributions, vblank-roll boundary pics.
    {
        display::StripPhaseStats b;
        const uint32_t r1[1] = {816};
        const uint64_t reach = display::beam_reach_us(V, 816, 1080, 1080, row_us);
        for (int k = -50; k < 50; ++k) {  // uniform -5000..+4900
            const uint64_t done[1] = {uint64_t(int64_t(reach) + k * 100)};
            b.add_picture(V, r1, done, 1, 1080, 1080, row_us);
        }
        const auto bs = b.summary(0);
        CHECK(bs.valid && bs.n == 100);
        CHECK(bs.p50 > -200 && bs.p50 < 200);       // crosses 0 cleanly
        CHECK(bs.p05 < -4000 && bs.p95 > 4000);     // no wrap corruption
        CHECK(b.boundary_pics == 0);
        // Vblank roll: strip0 done 1 ms before next vblank, v
        // rolled a refresh ahead -> phase0 ~+15.7 ms, counted bnd.
        display::StripPhaseStats roll;
        const uint32_t r0[1] = {0};
        const uint64_t done_roll[1] = {V - 500};
        roll.add_picture(V + 16667, r0, done_roll, 1, 1080, 1080, row_us);
        CHECK(roll.boundary_pics == 1);
        CHECK(roll.summary(0).p50 > 400 && roll.summary(0).p50 < 600);  // unwrapped +500, not +17167
        // Phase0 11 ms is normal (Phase +3..+8), not boundary.
        display::StripPhaseStats norm;
        const uint64_t done_norm[1] = {V - 11000};
        norm.add_picture(V, r0, done_norm, 1, 1080, 1080, row_us);
        CHECK(norm.boundary_pics == 0);
        CHECK(NEAR(norm.summary(0).p50, 11000));
        // Cliff sweep: dec0 at vblank-801/-800/-799 us. Anchor
        // vblank_for rolls only inside the 800 us cliff; unwrapped
        // phase0 must be continuous across it.
        for (int64_t off : {-801, -800, -799}) {
            const uint64_t dec0 = uint64_t(int64_t(V) + off);
            const uint64_t anchor =
                display::commit_vblank_for_us(V - 16667, 16667, dec0);
            display::StripPhaseStats cs;
            const uint64_t dd[1] = {dec0};
            cs.add_picture(anchor, r0, dd, 1, 1080, 1080, row_us);
            CHECK(cs.summary(0).p50 > 700 && cs.summary(0).p50 < 900);
        }
        // Bimodal: half -4000, half +4000 -> p05/p95 at modes.
        display::StripPhaseStats bi;
        for (int k = 0; k < 100; ++k) {
            const uint64_t done[1] = {uint64_t(int64_t(reach) +
                                        (k % 2 ? -4000 : 4000))};
            bi.add_picture(V, r1, done, 1, 1080, 1080, row_us);
        }
        CHECK(NEAR(bi.summary(0).p05, -4000));
        CHECK(NEAR(bi.summary(0).p95, 4000));
    }
    // Early Strip range vs the +16.7 ms late_fraction cap:
    // phase0 14/16.6 ms is normal (no boundary unwrap, valid),
    // so Early medians reach add_strip unclamped; phase0 past
    // one refresh still unwraps as boundary. A later strip at
    // +18 ms (inside the +-20 ms validity band, past the cap)
    // is judged true here and counted by strip_clamp_hi
    // downstream - loud, not refused or silently piled.
    // +21 ms is refused invalid. No strip_phase change needed.
    {
        const uint32_t r0[1] = {0};
        for (int64_t want : {14000, 16600}) {
            display::StripPhaseStats e;
            const uint64_t dd[1] = {uint64_t(int64_t(V) - want)};
            const auto pic = e.add_picture(V, r0, dd, 1, 1080, 1080, row_us);
            CHECK(pic.judged && !pic.boundary && e.boundary_pics == 0);
            CHECK(NEAR(pic.phase_us[0], double(want)));
        }
        display::StripPhaseStats over;
        const uint64_t dd_over[1] = {uint64_t(int64_t(V) - 17000)};
        const auto pic_over =
            over.add_picture(V, r0, dd_over, 1, 1080, 1080, row_us);
        CHECK(pic_over.boundary && over.boundary_pics == 1);
        CHECK(pic_over.phase_us[0] > 300 && pic_over.phase_us[0] < 400);

        const uint32_t r03[2] = {0, 816};
        const uint64_t reach3 =
            display::beam_reach_us(V, 816, 1080, 1080, row_us);
        display::StripPhaseStats late3;
        const uint64_t dd3[2] = {V - 14000, reach3 - 18000};
        const auto pic3 =
            late3.add_picture(V, r03, dd3, 2, 1080, 1080, row_us);
        CHECK(pic3.judged && !pic3.boundary && pic3.have[1]);
        CHECK(NEAR(pic3.phase_us[1], 18000));
        const uint64_t dd3bad[2] = {V - 14000, reach3 - 21000};
        const auto pic3bad =
            late3.add_picture(V, r03, dd3bad, 2, 1080, 1080, row_us);
        CHECK(pic3bad.judged && !pic3bad.have[1] && late3.invalid == 1);
    }
    if (fails) { std::printf("%d failures\n", fails); return 1; }
    std::printf("strip_phase_test: all pass\n");
    return 0;
}
