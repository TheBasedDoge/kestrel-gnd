// Per-strip hold decision (hal/tear_hold.hpp, run105): each strip
// k>=1 judged on its own predicted done vs beam reach of its last
// row in the current refresh; threshold geometry-derived (depends
// on strip count), strip 0 never held, every guard fail-opens.
#include "display/commit_timing.hpp"
#include "hal/tear_hold.hpp"

#include <cmath>
#include <cstdio>

namespace {
int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { ++failures; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

using hal::TearHoldQuery;
using hal::tear_hold_decide;
using hal::tear_hold_poll_ms;

// 1080p60 on the VR04 raster: period 16667, row time 16667/1144.
const double kPeriod = 16667.0;
const double kRow = kPeriod / 1144.0;
const double kV = 1000000.0;  // predicted vblank

// 4 strips, joins 320/576/832, excursion: strip0 done V-11ms.
TearHoldQuery query(int strip, uint64_t predicted_done) {
    static const uint32_t first[4] = {0, 320, 576, 832};
    static const uint32_t last[4] = {319, 575, 831, 1079};
    TearHoldQuery q;
    q.now_us = predicted_done - 3600;
    q.strip0_done_us = uint64_t(kV) - 11000;
    q.predicted_done_us = predicted_done;
    q.first_row = first[strip];
    q.last_row = last[strip];
    q.source_height = 1080;
    q.strip = strip;
    q.strips = 4;
    q.front_slot = true;
    return q;
}
}  // namespace

int main() {
    // Last strip: predicted whole done before vblank holds,
    // releases at vblank; reach-last offset is the full period
    // (bottom row), reach-first ~11.8 ms is the margin threshold.
    {
        auto d = tear_hold_decide(query(3, uint64_t(kV) - 1400),
                                  kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == uint64_t(kV), "last strip not held to vblank");
        CHECK(d.reach_first_offset_us > 11500 && d.reach_first_offset_us < 12200,
              "4-strip last first-row reach not ~11.8ms: %.0f",
              d.reach_first_offset_us);
        // Current reach of bottom row 1079 is V-0.94ms (blanking
        // after it), so split is ~0.45ms here, not 1.4.
        CHECK(d.split_us > 350 && d.split_us < 550,
              "last split not ~0.45ms: %.0f", d.split_us);
        // Boundary: predicted done at current bottom reach feeds now.
        d = tear_hold_decide(query(3, uint64_t(kV) - 900), kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == 0, "last predicted done past bottom reach held");
    }
    // Strip 2 independent: beam reaches its last row (831) in the
    // current refresh at V-4.9ms. Predicted done before that
    // holds; after feeds now, even though the last strip holds.
    {
        auto d = tear_hold_decide(query(2, uint64_t(kV) - 6000),
                                  kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == uint64_t(kV), "strip2 split not held");
        d = tear_hold_decide(query(2, uint64_t(kV) - 4100),
                             kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == 0, "strip2 no-split held");
    }
    // Strip 1: current reach of row 575 is V-8.3ms; only a deeper
    // excursion holds it. Released at V it finishes V+3.6ms,
    // beam reaches its first row V+4.7ms.
    {
        auto d = tear_hold_decide(query(1, uint64_t(kV) - 9000),
                                  kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == uint64_t(kV), "strip1 deep split not held");
        CHECK(d.reach_first_offset_us > 4400 && d.reach_first_offset_us < 4900,
              "strip1 first-row reach not ~4.7ms: %.0f",
              d.reach_first_offset_us);
        d = tear_hold_decide(query(1, uint64_t(kV) - 7000),
                             kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == 0, "strip1 no-split held");
    }
    // Strip 0 never held, however early.
    {
        auto d = tear_hold_decide(query(0, uint64_t(kV) - 12000),
                                  kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == 0, "strip0 held");
    }
    // Margin threshold depends on strip count: 2 strips, last
    // strip first row 576, reach-first ~8.4 ms; 1 strip no hold.
    {
        auto q = query(1, uint64_t(kV) - 1400);
        q.strips = 2; q.first_row = 576; q.last_row = 1079;
        auto d = tear_hold_decide(q, kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == uint64_t(kV), "2-strip last not held");
        CHECK(d.reach_first_offset_us > 8000 && d.reach_first_offset_us < 8800,
              "2-strip reach-first not ~8.4ms: %.0f", d.reach_first_offset_us);
        q.strips = 1; q.strip = 0; q.first_row = 0;
        d = tear_hold_decide(q, kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == 0, "1 strip held");
    }
    // Strip-0 refresh guard: strip0 done at/before previous
    // vblank shows clean current - no holds. Just after holds.
    {
        auto q = query(3, uint64_t(kV) - 1400);
        q.strip0_done_us = uint64_t(kV - kPeriod);
        CHECK(tear_hold_decide(q, kV, kPeriod, kRow, 1080, true).release_us == 0,
              "strip0 at previous vblank: held");
        q.strip0_done_us = uint64_t(kV - kPeriod) + 1;
        CHECK(tear_hold_decide(q, kV, kPeriod, kRow, 1080, true).release_us ==
                  uint64_t(kV),
              "strip0 just after previous vblank: not held");
    }
    // Fail-open guards, each alone.
    {
        auto q = query(3, uint64_t(kV) - 1400);
        CHECK(tear_hold_decide(q, kV, kPeriod, kRow, 1080, false).release_us == 0,
              "held while not tear-live");
        q.front_slot = false;
        CHECK(tear_hold_decide(q, kV, kPeriod, kRow, 1080, true).release_us == 0,
              "held in back slot");
        q = query(3, uint64_t(kV) - 1400); q.strip0_done_us = 0;
        CHECK(tear_hold_decide(q, kV, kPeriod, kRow, 1080, true).release_us == 0,
              "held with strip0 not decoded");
        q = query(3, uint64_t(kV) - 1400);
        CHECK(tear_hold_decide(q, 0, kPeriod, kRow, 1080, true).release_us == 0,
              "held with no vblank");
        CHECK(tear_hold_decide(q, double(q.now_us), kPeriod, kRow, 1080, true)
                      .release_us == 0,
              "held with vblank not in future");
        CHECK(tear_hold_decide(q, kV, 0, kRow, 1080, true).release_us == 0,
              "held with no period");
        CHECK(tear_hold_decide(q, kV, kPeriod, 0, 1080, true).release_us == 0,
              "held with no row time");
        q.source_height = 0;
        CHECK(tear_hold_decide(q, kV, kPeriod, kRow, 1080, true).release_us == 0,
              "held with no source height");
    }
    // Hold age bounded under one period.
    {
        auto q = query(3, uint64_t(kV) - 16400);
        q.strip0_done_us = uint64_t(kV) - 16000;
        CHECK(tear_hold_decide(q, kV, kPeriod, kRow, 1080, true).release_us == 0,
              "hold age >= period not bounded");
    }
    // Poll timeout shrinks to nearest release, capped, floor 1.
    CHECK(tear_hold_poll_ms(1000, 0, 5) == 5, "no hold changed poll");
    CHECK(tear_hold_poll_ms(1000, 3500, 5) == 3, "poll not shrunk");
    CHECK(tear_hold_poll_ms(1000, 100000, 5) == 5, "poll past normal");
    CHECK(tear_hold_poll_ms(1000, 1000, 5) == 1, "due poll not 1");
    CHECK(tear_hold_poll_ms(1000, 900, 5) == 1, "overdue poll not 1");
    // Next-grid vblank has no cliff; commit form rolls.
    CHECK(display::next_vblank_period_us(1000000, kPeriod, 1016200) ==
              1000000 + kPeriod,
          "next vblank rolled at cliff");
    CHECK(display::commit_vblank_for_period_us(1000000, kPeriod, 1016200) ==
              1000000 + 2 * kPeriod,
          "commit vblank did not roll at cliff");
    CHECK(display::next_vblank_period_us(0, kPeriod, 1000) == 0,
          "next vblank with no anchor");
    CHECK(display::next_vblank_period_us(1000000, kPeriod, 2000001) == 0,
          "next vblank with stale anchor");
    // Anchor chain at fractional period (-210 ppm): re-anchoring
    // at v-period each adopt must not accumulate truncation.
    {
        const double period = 16667.0 * (1.0 - 210e-6);
        double anchor = 1000000.0;
        for (int i = 0; i < 3600; i++) {
            const uint64_t now =
                uint64_t(1000000.0 + i * period + period - 11000);
            const double v =
                display::next_vblank_period_us(anchor, period, now);
            anchor = v - period;
        }
        const double expect = 1000000.0 + 3599 * period;
        CHECK(std::fabs(anchor - expect) < 1.0,
              "anchor chain drifted %.2f us over 3600 adopts",
              anchor - expect);
    }

    if (failures) std::printf("tear_hold_test: %d failures\n", failures);
    return failures ? 1 : 0;
}
