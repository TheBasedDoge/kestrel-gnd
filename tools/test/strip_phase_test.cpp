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
        // Vblank roll: strip0 done 500 us before vblank, anchor
        // rolled a refresh ahead -> assigner boundary, assigned
        // back to V, counted bnd (run 112: unwrap lives in the
        // assigner, add_picture judges the assigned vblank).
        display::StripPhaseStats roll;
        display::RefreshAssigner roll_assign;
        const uint32_t r0[1] = {0};
        const uint64_t done_roll[1] = {V - 500};
        const auto ra = roll_assign.assign(V + 16667, V - 500, 16667, 2000);
        CHECK(ra.boundary && !ra.alias_unwrapped && !ra.ambiguous);
        CHECK(NEAR(ra.vblank_us, double(V)));
        roll.add_picture(ra.vblank_us, r0, done_roll, 1, 1080, 1080, row_us,
                         16667, true, ra.boundary);
        CHECK(roll.boundary_pics == 1);
        CHECK(roll.summary(0).p50 > 400 && roll.summary(0).p50 < 600);  // assigned +500, not +17167
        // Phase0 11 ms is normal (Phase +3..+8), not boundary.
        display::StripPhaseStats norm;
        const uint64_t done_norm[1] = {V - 11000};
        norm.add_picture(V, r0, done_norm, 1, 1080, 1080, row_us);
        CHECK(norm.boundary_pics == 0);
        CHECK(NEAR(norm.summary(0).p50, 11000));
        // Alias timeline, cliff sweep: dec0 at vblank-801/-800/
        // -799 us on consecutive refreshes through one assigner.
        // Anchor vblank_for rolls only inside the 800 us cliff;
        // assigned phase0 must be continuous across it, boundary
        // only on the rolled picture.
        {
            display::RefreshAssigner ca;
            int64_t k = 0;
            for (int64_t off : {-801, -800, -799}) {
                const int64_t true_v = int64_t(V) + k * 16667;
                const uint64_t dec0 = uint64_t(true_v + off);
                const uint64_t anchor = display::commit_vblank_for_us(
                    uint64_t(true_v - 16667), 16667, dec0);
                const auto as = ca.assign(anchor, dec0, 16667, 800);
                CHECK(!as.ambiguous && !as.alias_unwrapped);
                CHECK(as.boundary == (off == -799));
                CHECK(NEAR(as.vblank_us, double(true_v)));
                display::StripPhaseStats cs;
                const uint64_t dd[1] = {dec0};
                const auto pic = cs.add_picture(
                    as.vblank_us, r0, dd, 1, 1080, 1080, row_us,
                    16667, true, as.boundary);
                CHECK(pic.judged && pic.boundary == as.boundary);
                CHECK(pic.phase_us[0] > 700 && pic.phase_us[0] < 900);
                ++k;
            }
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
    // phase0 14/16.6 ms is normal (no boundary, valid), so
    // Early medians reach add_strip unclamped; raw past one
    // refresh is the assigner's cliff boundary. A later strip at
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
        // Raw 17 ms past v_next: assigner boundary assigns the
        // previous refresh, phase0 +333 judged, not +17000.
        display::StripPhaseStats over;
        display::RefreshAssigner over_assign;
        const uint64_t dd_over[1] = {uint64_t(int64_t(V) - 17000)};
        const auto oa = over_assign.assign(V, V - 17000, 16667, 2000);
        CHECK(oa.boundary && NEAR(oa.vblank_us, double(V - 16667)));
        const auto pic_over = over.add_picture(
            oa.vblank_us, r0, dd_over, 1, 1080, 1080, row_us,
            16667, true, oa.boundary);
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
    // ---- RefreshAssigner alias timelines (run 112) ----
    {
        const double P = 16667;
        const int64_t Vi = int64_t(V);
        const uint32_t r0[1] = {0};

        // First picture ambiguous: cold candidate (raw 15 ms vs
        // expected 6 ms) censors, never judges early; a cold
        // non-candidate judges immediately. reset() re-arms the
        // cold state; invalid input is ambiguous, state intact.
        {
            display::RefreshAssigner a;
            const auto c = a.assign(V, V - 15000, P, 6000);
            CHECK(c.ambiguous && !c.boundary && !c.alias_unwrapped);
            CHECK(a.tentative());
            a.reset();
            CHECK(a.assign(V, V - 15000, P, 6000).ambiguous);
            display::RefreshAssigner b;
            const auto n = b.assign(V, V - 6000, P, 6000);
            CHECK(!n.ambiguous && NEAR(n.vblank_us, double(V)));
            CHECK(b.assign(0, V - 6000, P, 6000).ambiguous);
            // State survived the invalid call: slip still unwraps.
            const auto s = b.assign(V + 2 * 16667, V + 16667 + 1000, P, 6000);
            CHECK(s.alias_unwrapped && NEAR(s.vblank_us, double(V + 16667)));
        }

        // Early cold-start censor then judge: phase0 15 ms
        // steady, expected 6 ms. First censored (tentative
        // seed), cadence-consistent followers judge genuine.
        {
            display::RefreshAssigner a;
            display::StripPhaseStats st;
            for (int64_t k = 0; k < 3; ++k) {
                const int64_t tv = Vi + k * 16667;
                const uint64_t done = uint64_t(tv - 15000);
                const auto as = a.assign(tv, done, P, 6000);
                if (k == 0) {
                    CHECK(as.ambiguous);  // caller censors, no add_picture
                    continue;
                }
                CHECK(!as.ambiguous && !as.alias_unwrapped && !as.boundary);
                CHECK(NEAR(as.vblank_us, double(tv)));
                const uint64_t dd[1] = {done};
                const auto pic = st.add_picture(as.vblank_us, r0, dd, 1,
                                                1080, 1080, row_us);
                CHECK(pic.judged && NEAR(pic.phase_us[0], 15000));
            }
            CHECK(st.pictures == 2 && !a.tentative());
        }

        // Residual pinned: slip-steady from cold (true phase0
        // -1 ms, expected 2 ms) censors once, then cadence
        // reads it as genuine Early +15.667 ms. Indistinguish-
        // able from steady Early without a prior picture.
        {
            display::RefreshAssigner a;
            for (int64_t k = 0; k < 3; ++k) {
                const int64_t tv = Vi + k * 16667;  // true refresh
                const auto as = a.assign(tv + 16667, uint64_t(tv + 1000),
                                         P, 2000);
                if (k == 0) { CHECK(as.ambiguous); continue; }
                CHECK(!as.ambiguous && !as.alias_unwrapped);
                CHECK(NEAR(as.vblank_us - double(tv + 1000), 15667));
            }
        }

        // Post-vblank slip 1 ms late strip counted -1 ms, whole
        // slip consecutive, then recovery: seeded normal phase0
        // +2 ms, strip 0 lands 1 ms after its vblank three
        // pictures running - each alias-unwraps to the true
        // refresh and judges -1000, never +15667 early.
        {
            display::RefreshAssigner a;
            display::StripPhaseStats st;
            const auto seed = a.assign(V, V - 2000, P, 2000);
            CHECK(!seed.ambiguous && NEAR(seed.vblank_us, double(V)));
            for (int64_t k = 1; k <= 3; ++k) {
                const int64_t tv = Vi + k * 16667;
                const uint64_t done = uint64_t(tv + 1000);
                const auto as = a.assign(tv + 16667, done, P, 2000);
                CHECK(as.alias_unwrapped && !as.boundary && !as.ambiguous);
                CHECK(NEAR(as.vblank_us, double(tv)));
                const uint64_t dd[1] = {done};
                const auto pic = st.add_picture(as.vblank_us, r0, dd, 1,
                                                1080, 1080, row_us);
                CHECK(pic.judged && NEAR(pic.phase_us[0], -1000));
                CHECK(NEAR(pic.worst_us, -1000));
            }
            const int64_t tv = Vi + 4 * 16667;  // recovery, +2 ms
            const auto rec = a.assign(tv, uint64_t(tv - 2000), P, 2000);
            CHECK(!rec.ambiguous && !rec.alias_unwrapped);
            CHECK(NEAR(rec.vblank_us, double(tv)));
        }

        // Gradual drift crossing down through zero: phase0
        // 1500 -> 500 -> -500 -> -1500. Crossing into slip
        // alias-unwraps each picture; no early misjudge.
        {
            display::RefreshAssigner a;
            const int64_t phases[4] = {1500, 500, -500, -1500};
            for (int64_t k = 0; k < 4; ++k) {
                const int64_t tv = Vi + k * 16667;
                const int64_t v_next = phases[k] < 0 ? tv + 16667 : tv;
                const auto as = a.assign(v_next, uint64_t(tv - phases[k]),
                                         P, 2000);
                CHECK(!as.ambiguous && NEAR(as.vblank_us, double(tv)));
                CHECK(as.alias_unwrapped == (phases[k] < 0));
            }
        }

        // Gradual drift crossing up into Early: phase0 8 ms ->
        // 16.6 ms in 1 ms steps, expected 6 ms (candidate past
        // 14.333 ms). Cadence tracks the drift, so candidates
        // judge genuine Early, ending steady at 16.6 ms.
        {
            display::RefreshAssigner a;
            int64_t k = 0;
            for (int64_t phase = 8000; phase <= 16000; phase += 1000, ++k) {
                const int64_t tv = Vi + k * 16667;
                const auto as = a.assign(tv, uint64_t(tv - phase), P, 6000);
                CHECK(!as.ambiguous && !as.alias_unwrapped && !as.boundary);
                CHECK(NEAR(as.vblank_us, double(tv)));
            }
            for (int i = 0; i < 2; ++i, ++k) {  // steady 16.6 ms candidate
                const int64_t tv = Vi + k * 16667;
                const auto as = a.assign(tv, uint64_t(tv - 16600), P, 6000);
                CHECK(!as.ambiguous && !as.alias_unwrapped);
                CHECK(NEAR(as.vblank_us - double(tv - 16600), 16600));
            }
        }

        // Early-high genuine 16.6 steady with expected margin
        // at the Early setting: never a candidate, judges from
        // the first (cold) picture.
        {
            display::RefreshAssigner a;
            for (int64_t k = 0; k < 3; ++k) {
                const int64_t tv = Vi + k * 16667;
                const auto as = a.assign(tv, uint64_t(tv - 16600), P, 16600);
                CHECK(!as.ambiguous && !as.alias_unwrapped && !as.boundary);
                CHECK(NEAR(as.vblank_us, double(tv)));
            }
        }

        // Phase +8, expected 14 ms: never a candidate (thresh-
        // old 22.3 ms), cold picture judges; a cliff-rolled
        // anchor is boundary, assigned phase0 still 14 ms.
        {
            display::RefreshAssigner a;
            const auto n = a.assign(V, V - 14000, P, 14000);
            CHECK(!n.ambiguous && !n.boundary && NEAR(n.vblank_us, double(V)));
            const int64_t tv = Vi + 16667;
            const auto rolled =
                a.assign(tv + 16667, uint64_t(tv - 14000), P, 14000);
            CHECK(rolled.boundary && !rolled.alias_unwrapped);
            CHECK(!rolled.ambiguous && NEAR(rolled.vblank_us, double(tv)));
            CHECK(NEAR(rolled.vblank_us - double(tv - 14000), 14000));
        }

        // Split-age bands: slipped picture whose top bands tear
        // (phase -1 ms) while lower bands are still ahead of
        // the beam (+1/+2 ms). Assigned refresh judges each
        // band as-is; worst is strip 0 at -1000.
        {
            display::RefreshAssigner a;
            CHECK(!a.assign(V, V - 2000, P, 2000).ambiguous);
            const int64_t tv = Vi + 16667;
            const auto as = a.assign(tv + 16667, uint64_t(tv + 1000), P, 2000);
            CHECK(as.alias_unwrapped && NEAR(as.vblank_us, double(tv)));
            const double want[4] = {-1000, -1000, 1000, 2000};
            uint64_t done[4];
            for (int i = 0; i < 4; ++i) {
                const uint64_t reach = display::beam_reach_us(
                    uint64_t(tv), rows[i], 1080, 1080, row_us);
                done[i] = uint64_t(int64_t(reach) - int64_t(want[i]));
            }
            display::StripPhaseStats st;
            const auto pic = st.add_picture(as.vblank_us, rows, done, 4,
                                            1080, 1080, row_us,
                                            P, true, as.boundary);
            CHECK(pic.judged && !pic.boundary && pic.worst_strip == 0);
            CHECK(NEAR(pic.worst_us, -1000));
            for (int i = 0; i < 4; ++i)
                CHECK(pic.have[i] && NEAR(pic.phase_us[i], want[i]));
        }
        // Cadence-break expiry (verifier round1): steady normal,
        // gap, genuine Early-high candidate censors once instead
        // of sticky alias-unwrap forever.
        {
            display::RefreshAssigner a;
            CHECK(!a.assign(V, V - 4000, P, 4800).ambiguous);
            const uint64_t done = V + 10 * 16667 - 15000;
            const auto as = a.assign(V + 10 * 16667, done, P, 4800);
            CHECK(as.ambiguous && !as.alias_unwrapped);
            const auto as2 = a.assign(V + 11 * 16667, done + 16667, P, 4800);
            CHECK(!as2.ambiguous && !as2.alias_unwrapped);
        }
    }
    if (fails) { std::printf("%d failures\n", fails); return 1; }
    std::printf("strip_phase_test: all pass\n");
    return 0;
}
