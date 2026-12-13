// E2E Timestamps (run 64 stage 1, run 67 OSD): the unified
// percentile dialect, the gate semantics (OSD implies LOG)
// and the slice stage split (queue/radio, dec wait/work,
// parse honesty). Header-only, no display.
#include "base/e2e_stats.hpp"
#include "base/slice_times.hpp"

#include <cstdio>
#include <string>

namespace {
int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { ++failures; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)
}  // namespace

int main() {
    // Percentiles: index q*(n-1), the air/pacing rule.
    {
        e2e::Series s;
        CHECK(s.finalize() == 0 && s.pct(500) == -1, "empty series");
        for (uint32_t v : {5000u, 1000u, 3000u, 2000u, 4000u}) s.add(v);
        CHECK(s.finalize() == 5, "n");
        CHECK(s.pct(0) == 1000 && s.pct(100) == 1000 && s.pct(500) == 3000 &&
              s.pct(900) == 4000 && s.pct(990) == 4000 && s.pct(1000) == 5000,
              "pct dialect %lld %lld %lld", (long long)s.pct(100),
              (long long)s.pct(500), (long long)s.pct(990));
        s.clear();
        CHECK(s.n() == 0, "clear");
    }
    CHECK(e2e::mode().load() == 0 && !e2e::log_on() && !e2e::osd_on(), "gate default OFF");
    e2e::mode().store(1);
    CHECK(e2e::log_on() && !e2e::osd_on(), "LOG is not OSD");
    e2e::mode().store(2);
    CHECK(e2e::log_on() && e2e::osd_on(), "OSD implies LOG");
    e2e::mode().store(0);
    CHECK(e2e::clamp_mode(-1) == 0 && e2e::clamp_mode(1) == 1 &&
          e2e::clamp_mode(2) == 2 && e2e::clamp_mode(9) == 2, "clamp_mode");
    CHECK(std::string(e2e::mode_name(0)) == "OFF" &&
          std::string(e2e::mode_name(1)) == "LOG" &&
          std::string(e2e::mode_name(2)) == "OSD", "mode_name");

    // Stage split: cap 1000, out 9000 (enc 8000), here 15000
    // (rf 6000 = queue 2000 + radio 4000), fed 16000
    // (dec_wait 1000), done 19000 (dec_work 3000), lit at
    // vblank 20000 row 0 (disp 1000). Parse 300 inside wait.
    auto row_us = [](int) { return 0.0; };
    {
        SliceTimes st;
        st.height = 1080;
        st.frame_cap_us = 1000;
        st.exposure_us = 2000;
        auto& sl = st.s[0];
        sl.row = 0; sl.cap_us = 1000; sl.out_us = 9000; sl.here_us = 15000;
        sl.in_us.store(16000); sl.done_us.store(19000);
        sl.queue_us = 2000; sl.write_prev_us = 1200; sl.parse_us = 300;
        st.n.store(1);
        st.shown(20000, 0, 1080);
        SliceLatency l;
        CHECK(slice_latency(st, 0, 16667, 1080, row_us, l), "slice_latency");
        CHECK(l.enc == 8000 && l.rf == 6000 && l.queue == 2000 && l.radio == 4000 &&
              l.rf_wait == 2000 && !l.queue_clamped,
              "rf split enc=%u rf=%u q=%d radio=%d", l.enc, l.rf, l.queue, l.radio);
        CHECK(l.dec == 4000 && l.dec_wait == 1000 && l.dec_work == 3000 &&
              l.dec_wait_known && l.parse == 300 && l.write_prev == 1200,
              "dec split wait=%u work=%u parse=%d", l.dec_wait, l.dec_work, l.parse);
        CHECK(l.disp == 1000 && l.total() == 19000, "total %u", l.total());
    }
    // Unknowns stay unknown: no queue/parse/feed stamps.
    {
        SliceTimes st;
        st.height = 1080;
        auto& sl = st.s[0];
        sl.row = 0; sl.cap_us = 1000; sl.out_us = 9000; sl.here_us = 15000;
        sl.done_us.store(19000);
        st.n.store(1);
        st.shown(20000, 0, 1080);
        SliceLatency l;
        CHECK(slice_latency(st, 0, 16667, 1080, row_us, l), "unknown slice");
        CHECK(l.queue == -1 && l.radio == -1 && l.parse == -1 &&
              !l.dec_wait_known && l.dec_wait == 0 && l.dec_work == l.dec,
              "unknowns q=%d parse=%d known=%d", l.queue, l.parse, (int)l.dec_wait_known);
    }
    // Queue past rf clamps, never a negative radio.
    {
        SliceTimes st;
        st.height = 1080;
        auto& sl = st.s[0];
        sl.row = 0; sl.cap_us = 1000; sl.out_us = 9000; sl.here_us = 15000;
        sl.done_us.store(19000);
        sl.queue_us = 9000;
        st.n.store(1);
        st.shown(20000, 0, 1080);
        SliceLatency l;
        CHECK(slice_latency(st, 0, 16667, 1080, row_us, l), "clamp slice");
        CHECK(l.queue == 6000 && l.radio == 0 && l.queue_clamped,
              "clamp q=%d radio=%d", l.queue, l.radio);
    }
    std::printf(failures ? "%d failures\n" : "e2e_stats_test ok\n", failures);
    return failures != 0;
}
