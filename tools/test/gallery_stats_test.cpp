// Host test of the stats screen's builder (hud/gallery_stats): the air
// radio's resends (Open8030's resend map) binned by the column of the frame
// they happened in, and the E2E Timestamps OSD block's aggregation
// (run 67: glass p50/p95 per band, stage p50, clock counts, n).
//   g++ -std=c++17 -I. -o gallery_stats_test tools/test/gallery_stats_test.cpp hud/gallery_stats.cpp && ./gallery_stats_test
#include "hud/gallery_stats.hpp"
#include <cstdio>
#include <vector>

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; std::printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)

int main() {
    const uint64_t now = 1000000000ULL;                 // a column is 10 s / 240 = 41.6 ms
    std::vector<StatsFrame> frames;
    for (int i = 0; i < 1000; i++) {                    // pictures every 10 ms over the window
        StatsFrame f;
        f.t_us = now - 10000000ULL + (uint64_t)i * 10000;
        f.stage[1] = 5.0f;
        frames.push_back(f);
    }
    const std::vector<StatsFlip> flips;
    std::vector<StatsResend> rs = {
        { now - 20000000ULL, 2 },                       // before the window: not counted
        { now - 5000000ULL, 1 }, { now - 5000000ULL + 3250, 2 },   // one column, 3 blocks
        { now - 1000000ULL, 3 },                        // a stalled frame
        { now + 5000, 1 },                              // after now: not counted
    };
    StatsView v;
    build_stats(frames.data(), frames.size(), flips.data(), 0, now, 10, false, v, 0, rs.data(), rs.size());
    CHECK(v.resent_blocks == 3 && v.resent_frames == 2 && v.stall_frames == 1);
    unsigned cols = 0, stalls = 0, sum = 0;
    for (int c = 0; c < StatsView::kCols; c++) { if (v.resent[c]) cols++; sum += v.resent[c]; stalls += v.stall[c]; }
    CHECK(cols == 1 && sum == 3 && stalls == 1);
    // E2E OSD aggregation: 100 pictures, glass bands rising
    // 20/24/28 ms + 0.1*i, stages fixed, queue unsaid (-1),
    // clock exact on 90, verified on 10. Plus 10 pictures
    // with no summary: n=100 of 110.
    {
        std::vector<StatsFrame> ef;
        for (int i = 0; i < 110; i++) {
            StatsFrame f;
            f.t_us = now - 9000000ULL + (uint64_t)i * 80000;
            f.stage[1] = 5.0f;
            if (i < 100) {
                f.e2e.valid = true;
                f.e2e.glass_ms[0] = 20.0f + 0.1f * i;
                f.e2e.glass_ms[1] = 24.0f + 0.1f * i;
                f.e2e.glass_ms[2] = 28.0f + 0.1f * i;
                f.e2e.stage_ms[0] = 8.0f; f.e2e.stage_ms[1] = -1.0f;
                f.e2e.stage_ms[2] = 4.5f; f.e2e.stage_ms[3] = 0.1f;
                f.e2e.stage_ms[4] = 3.4f; f.e2e.stage_ms[5] = 0.3f;
                f.e2e.stage_ms[6] = 6.2f;
                f.e2e.clock_q = i < 90 ? 3 : 2;   // exact, then verified
            }
            ef.push_back(f);
        }
        StatsView ev;
        build_stats(ef, flips, now, 10, false, ev);
        CHECK(ev.e2e_n == 100 && ev.e2e_pics == 110);
        // 0.1 ms histogram bins, centre of the bin: p50 of
        // 20.0..29.9 is the 50th sample's bin, p95 the 95th.
        CHECK(ev.e2e_glass_p50[0] > 24.8f && ev.e2e_glass_p50[0] < 25.2f);
        CHECK(ev.e2e_glass_p50[2] > 32.8f && ev.e2e_glass_p50[2] < 33.2f);
        CHECK(ev.e2e_glass_p95[0] > 29.3f && ev.e2e_glass_p95[0] < 29.7f);
        CHECK(ev.e2e_glass_p95[1] > ev.e2e_glass_p50[1]);
        CHECK(ev.e2e_stage_n[0] == 100 && ev.e2e_stage_n[1] == 0);
        CHECK(ev.e2e_stage_p50[0] > 7.9f && ev.e2e_stage_p50[0] < 8.2f);
        CHECK(ev.e2e_stage_p50[4] > 3.3f && ev.e2e_stage_p50[4] < 3.6f);
        CHECK(ev.e2e_clock_n[3] == 90 && ev.e2e_clock_n[2] == 10 &&
              ev.e2e_clock_n[0] == 0 && ev.e2e_clock_n[1] == 0);
    }
    // No summaries (OFF/LOG): the block's numbers stay empty.
    {
        StatsView ev;
        build_stats(frames, flips, now, 10, false, ev);
        CHECK(ev.e2e_n == 0 && ev.e2e_glass_n[0] == 0 && ev.e2e_stage_n[0] == 0);
    }
    // Without resends: nothing, as before.
    StatsView w;
    build_stats(frames, flips, now, 10, false, w);
    CHECK(w.resent_blocks == 0 && w.stall_frames == 0);
    if (fails) { std::printf("gallery_stats_test: %d failed\n", fails); return 1; }
    std::puts("gallery stats: resends binned, window edges, stalled frames, e2e osd block");
    return 0;
}
