// Per-strip hold decision (hal/tear_hold.hpp, run105/106): the
// assigned refresh V* is the anchor-grid vblank nearest
// strip0_done + expected_margin; e0 > 0 (early excursion) +
// split holds strip k>=1 to V*, late pictures refuse loud
// (refused_late) instead of delaying a refresh, strip 0 never
// held, every guard fail-opens.
#include "display/commit_timing.hpp"
#include "hal/tear_hold.hpp"

#include <cmath>
#include <cstdio>

namespace {
int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { ++failures; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

using hal::TearHoldQuery;
using hal::tear_hold_decide;
using hal::tear_hold_timer;

// 1080p60 on the VR04 raster: period 16667, row time 16667/1144.
const double kPeriod = 16667.0;
const double kRow = kPeriod / 1144.0;
const double kV = 1000000.0;  // a grid vblank (the anchor)
// On-target expectation: base 4 ms + commit lead 2 ms.
const double kExpected = 6000.0;

// 4 strips, joins 320/576/832, excursion: strip0 done V-11ms
// (e0 = +5ms against V). Expected strip offsets: span 11.1ms.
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
    q.expected_margin_us = kExpected;
    q.expected_offset_us = 3700.0 * strip;
    return q;
}
}  // namespace

int main() {
    // Last strip: predicted whole done before the previous
    // refresh's bottom reach holds, releases at V*; reach-first
    // ~11.8 ms. e0/e_k against expectation.
    {
        auto d = tear_hold_decide(query(3, uint64_t(kV) - 1400),
                                  kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == uint64_t(kV), "last strip not held to V*");
        CHECK(d.assigned_vblank_us == kV, "V* not V: %.0f",
              d.assigned_vblank_us);
        CHECK(std::fabs(d.e0_us - 5000) < 1, "e0 not +5ms: %.0f", d.e0_us);
        // Expected strip3 done V-6+11.1 = V+5.1ms; predicted
        // V-1.4ms is 6.5ms early against expectation.
        CHECK(std::fabs(d.e_k_us - 6500) < 1, "e_k not +6.5ms: %.0f",
              d.e_k_us);
        CHECK(d.reach_first_offset_us > 11500 && d.reach_first_offset_us < 12200,
              "4-strip last first-row reach not ~11.8ms: %.0f",
              d.reach_first_offset_us);
        // Previous refresh reach of bottom row 1079 is V-0.94ms
        // (blanking after it), so split is ~0.45ms here.
        CHECK(d.split_us > 350 && d.split_us < 550,
              "last split not ~0.45ms: %.0f", d.split_us);
        // Boundary: predicted done at previous bottom reach
        // feeds now, and that is no-split, not refused-late.
        d = tear_hold_decide(query(3, uint64_t(kV) - 900), kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == 0 && !d.refused_late,
              "last predicted done past bottom reach held/refused");
        // Unknown expected offset: e_k stays 0, hold unaffected.
        auto q = query(3, uint64_t(kV) - 1400);
        q.expected_offset_us = 0;
        d = tear_hold_decide(q, kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == uint64_t(kV) && d.e_k_us == 0,
              "unknown offset changed hold/e_k");
    }
    // Strip 2 independent: beam reaches its last row (831) in
    // the previous refresh at V-4.9ms. Predicted done before
    // that holds; after feeds now, even though strip 3 holds.
    {
        auto d = tear_hold_decide(query(2, uint64_t(kV) - 6000),
                                  kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == uint64_t(kV), "strip2 split not held");
        d = tear_hold_decide(query(2, uint64_t(kV) - 4100),
                             kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == 0 && !d.refused_late, "strip2 no-split held");
    }
    // Strip 1: previous reach of row 575 is V-8.3ms; only a
    // deeper excursion holds it. Released at V it finishes
    // V+3.6ms, beam reaches its first row V+4.7ms.
    {
        auto q1 = query(1, uint64_t(kV) - 9000);
        q1.now_us = uint64_t(kV) - 10800;  // after strip0 done
        auto d = tear_hold_decide(q1, kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == uint64_t(kV), "strip1 deep split not held");
        CHECK(d.reach_first_offset_us > 4400 && d.reach_first_offset_us < 4900,
              "strip1 first-row reach not ~4.7ms: %.0f",
              d.reach_first_offset_us);
        d = tear_hold_decide(query(1, uint64_t(kV) - 7000),
                             kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == 0, "strip1 no-split held");
    }
    // Early excursion strip0 V-12ms (e0 +6ms) holds strips 2/3
    // to V; strip 1 needs the deeper split above.
    {
        auto q2 = query(2, uint64_t(kV) - 5100);
        q2.strip0_done_us = uint64_t(kV) - 12000;
        q2.now_us = uint64_t(kV) - 8700;
        auto d = tear_hold_decide(q2, kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == uint64_t(kV) && std::fabs(d.e0_us - 6000) < 1,
              "excursion strip2 not held / e0 wrong");
        auto q3 = query(3, uint64_t(kV) - 1400);
        q3.strip0_done_us = uint64_t(kV) - 12000;
        d = tear_hold_decide(q3, kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == uint64_t(kV), "excursion strip3 not held");
    }
    // Strip 0 never held, however early, and not refused-late.
    {
        auto q = query(0, uint64_t(kV) - 6400);
        q.now_us = uint64_t(kV) - 10000;
        auto d = tear_hold_decide(q, kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == 0 && !d.refused_late, "strip0 held/refused");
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
    // Late picture (run106 bug): strip0 done V+2ms, strips fed
    // after V. Run105 held strip1 (fed V+3, pred V+6.7) and
    // strip3 (fed V+10, pred V+13.6) to V+P. Now V* = V,
    // e0 = -8ms, every strip refused-late, none held.
    {
        const struct { int k; uint64_t now, pred; } late[3] = {
            {1, uint64_t(kV) + 3000, uint64_t(kV) + 6700},
            {2, uint64_t(kV) + 6500, uint64_t(kV) + 10100},
            {3, uint64_t(kV) + 10000, uint64_t(kV) + 13600},
        };
        for (const auto& c : late) {
            auto q = query(c.k, c.pred);
            q.strip0_done_us = uint64_t(kV) + 2000;
            q.now_us = c.now;
            auto d = tear_hold_decide(q, kV, kPeriod, kRow, 1080, true);
            CHECK(d.release_us == 0 && d.refused_late,
                  "late picture strip%d held/not refused-late", c.k);
            CHECK(d.assigned_vblank_us == kV &&
                      std::fabs(d.e0_us + 8000) < 1,
                  "late picture strip%d V*/e0 wrong: %.0f/%+.0f",
                  c.k, d.assigned_vblank_us, d.e0_us);
        }
    }
    // Late against expectation but fed before V* (e0 < 0):
    // refused-late even though now < V*.
    {
        auto q = query(3, uint64_t(kV) + 600);
        q.strip0_done_us = uint64_t(kV) - 4000;  // e0 = -2ms
        q.now_us = uint64_t(kV) - 3000;
        auto d = tear_hold_decide(q, kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == 0 && d.refused_late &&
                  std::fabs(d.e0_us + 2000) < 1,
              "e0<0 before V* held/not refused-late");
    }
    // Normal picture strip0 V-6ms (e0 = 0): strip fed after V
    // refused (run105 strip0 guard kept, now refused-late);
    // strip fed before V also refused, e0 not > 0. 1us early
    // (e0 = +1) with split holds.
    {
        auto q = query(2, uint64_t(kV) + 4600);
        q.strip0_done_us = uint64_t(kV) - 6000;
        q.now_us = uint64_t(kV) + 1000;
        auto d = tear_hold_decide(q, kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == 0 && d.refused_late,
              "normal late strip after V held");
        q = query(3, uint64_t(kV) + 1600);
        q.strip0_done_us = uint64_t(kV) - 6000;
        q.now_us = uint64_t(kV) - 2000;
        d = tear_hold_decide(q, kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == 0 && d.refused_late && d.e0_us == 0,
              "normal e0=0 strip held");
        q = query(3, uint64_t(kV) - 1400);
        q.strip0_done_us = uint64_t(kV) - 6001;
        d = tear_hold_decide(q, kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == uint64_t(kV) && d.e0_us == 1,
              "e0=+1us split strip not held");
    }
    // Wrap boundaries (even period for exact ties): e0 in
    // [-P/2, P/2), tie resolves to -P/2 / earlier grid point.
    {
        const double period = 16000.0, row = period / 1144.0;
        // strip0 V+2ms: e0 = -8ms = -P/2 exactly, V* = V.
        auto q = query(3, uint64_t(kV) + 13600);
        q.strip0_done_us = uint64_t(kV) + 2000;
        q.now_us = uint64_t(kV) + 10000;
        auto d = tear_hold_decide(q, kV, period, row, 1080, true);
        CHECK(d.assigned_vblank_us == kV && d.e0_us == -8000 &&
                  d.refused_late && !d.release_us,
              "wrap -P/2 tie wrong: V* %.0f e0 %+.0f",
              d.assigned_vblank_us, d.e0_us);
        // strip0 V-14ms: +P/2 from V ties with -P/2 from V-P;
        // earlier grid point wins, refused-late.
        q = query(3, uint64_t(kV) - 6400);
        q.strip0_done_us = uint64_t(kV) - 14000;
        q.now_us = uint64_t(kV) - 10000;
        d = tear_hold_decide(q, kV, period, row, 1080, true);
        CHECK(d.assigned_vblank_us == kV - period && d.e0_us == -8000 &&
                  d.refused_late && !d.release_us,
              "wrap +P/2 tie wrong: V* %.0f e0 %+.0f",
              d.assigned_vblank_us, d.e0_us);
        // 1us inside +P/2: V* = V, e0 = +7999, split holds.
        q = query(3, uint64_t(kV) - 1400);
        q.strip0_done_us = uint64_t(kV) - 13999;
        q.now_us = uint64_t(kV) - 5000;
        d = tear_hold_decide(q, kV, period, row, 1080, true);
        CHECK(d.assigned_vblank_us == kV && d.e0_us == 7999 &&
                  d.release_us == uint64_t(kV),
              "wrap just inside +P/2 wrong: V* %.0f e0 %+.0f",
              d.assigned_vblank_us, d.e0_us);
    }
    // Phase +8: expected margin 14ms (eff 12 + lead 2). On
    // target e0 = 0 refused; excursion holds; a strip 2ms late
    // against expectation (e_k = -2ms) still splits and holds -
    // e_k is never gated on.
    {
        auto q = query(3, uint64_t(kV) - 2900);
        q.expected_margin_us = 14000;
        q.strip0_done_us = uint64_t(kV) - 14000;
        q.now_us = uint64_t(kV) - 6500;
        auto d = tear_hold_decide(q, kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == 0 && d.refused_late && d.e0_us == 0,
              "Phase+8 on-target held");
        q.strip0_done_us = uint64_t(kV) - 20000;  // e0 +6ms
        q.predicted_done_us = uint64_t(kV) - 8900;
        q.now_us = uint64_t(kV) - 12500;
        d = tear_hold_decide(q, kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == uint64_t(kV) && d.e0_us == 6000,
              "Phase+8 excursion not held");
        auto q1 = query(1, uint64_t(kV) - 9000);
        q1.expected_margin_us = 14000;
        q1.expected_offset_us = 3000;  // expected done V-11ms
        q1.strip0_done_us = uint64_t(kV) - 15000;  // e0 +1ms
        q1.now_us = uint64_t(kV) - 12600;
        d = tear_hold_decide(q1, kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == uint64_t(kV) &&
                  std::fabs(d.e_k_us + 2000) < 1 && d.split_us > 0,
              "Phase+8 e_k=-2ms split strip not held: e_k %+.0f split %.0f",
              d.e_k_us, d.split_us);
    }
    // Late-shifted expectations (eff clamped 2.5..10ms, +lead):
    // expected 4.5ms and 12ms follow the same rule, no hardcoded
    // 6ms anywhere.
    {
        auto q = query(3, uint64_t(kV));
        q.expected_margin_us = 4500;
        q.strip0_done_us = uint64_t(kV) - 4500;
        q.now_us = uint64_t(kV) - 3600;
        auto d = tear_hold_decide(q, kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == 0 && d.refused_late && d.e0_us == 0,
              "Late-min expected on-target held");
        q.strip0_done_us = uint64_t(kV) - 10500;  // e0 +6ms
        q.predicted_done_us = uint64_t(kV) - 1400;
        q.now_us = uint64_t(kV) - 5000;
        d = tear_hold_decide(q, kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == uint64_t(kV) && d.e0_us == 6000,
              "Late-min expected excursion not held");
        q.expected_margin_us = 12000;
        q.strip0_done_us = uint64_t(kV) - 18000;  // e0 +6ms
        q.predicted_done_us = uint64_t(kV) - 6900;
        q.now_us = uint64_t(kV) - 10500;
        d = tear_hold_decide(q, kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == uint64_t(kV) && d.e0_us == 6000,
              "Late-max expected excursion not held");
    }
    // Individually late strip in an early picture: predicted
    // done past the beam's first-row reach in V* (phase_k < 0)
    // refuses late, however early strip 0 was.
    {
        auto q = query(1, uint64_t(kV) + 5000);  // reach-first V+4.7ms
        q.strip0_done_us = uint64_t(kV) - 12000;  // e0 +6ms
        q.now_us = uint64_t(kV) - 1000;
        auto d = tear_hold_decide(q, kV, kPeriod, kRow, 1080, true);
        CHECK(d.release_us == 0 && d.refused_late && d.e0_us == 6000,
              "individually late strip held/not refused-late");
    }
    // Anchor is a grid point, not necessarily V* itself.
    {
        auto q = query(3, uint64_t(kV) - 10000);
        q.strip0_done_us = uint64_t(kV) - 17000;
        q.now_us = uint64_t(kV) - 13600;
        auto d = tear_hold_decide(q, kV - 5000, kPeriod, kRow, 1080, true);
        CHECK(d.assigned_vblank_us == kV - 5000 &&
                  d.release_us == uint64_t(kV) - 5000 && d.e0_us == 6000,
              "off-V anchor grid wrong: V* %.0f", d.assigned_vblank_us);
    }
    // Toggle off: eligible shape refuses as refused_toggle,
    // e0 not computed; ineligible shape stays plain.
    {
        auto q = query(3, uint64_t(kV) - 1400);
        auto d = tear_hold_decide(q, kV, kPeriod, kRow, 1080, true, false);
        CHECK(d.release_us == 0 && d.refused_toggle && !d.refused_late &&
                  d.period_us == 0,
              "toggle off not refused_toggle");
        d = tear_hold_decide(q, kV, kPeriod, kRow, 1080, false, false);
        CHECK(d.release_us == 0 && !d.refused_toggle,
              "toggle off + not tear-live flagged");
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
              "held with no anchor");
        CHECK(tear_hold_decide(q, kV, 0, kRow, 1080, true).release_us == 0,
              "held with no period");
        CHECK(tear_hold_decide(q, kV, kPeriod, 0, 1080, true).release_us == 0,
              "held with no row time");
        q.source_height = 0;
        CHECK(tear_hold_decide(q, kV, kPeriod, kRow, 1080, true).release_us == 0,
              "held with no source height");
        q = query(3, uint64_t(kV) - 1400); q.expected_margin_us = 0;
        CHECK(tear_hold_decide(q, kV, kPeriod, kRow, 1080, true).release_us == 0,
              "held with unknown expected margin");
        q = query(3, uint64_t(kV) - 1400);
        q.now_us = q.strip0_done_us - 1;
        CHECK(tear_hold_decide(q, kV, kPeriod, kRow, 1080, true).release_us == 0,
              "held with now before strip0 done");
    }
    // Timer arming at us boundaries: no release disarms, due
    // (at/past) disarms as due, future arms abstime exactly.
    {
        auto t = tear_hold_timer(1000, 0);
        CHECK(!t.arm && !t.due, "no release armed/due");
        t = tear_hold_timer(1000, 1000);
        CHECK(!t.arm && t.due, "release at now not due");
        t = tear_hold_timer(1000, 999);
        CHECK(!t.arm && t.due, "overdue release not due");
        t = tear_hold_timer(1000, 1001);
        CHECK(t.arm && !t.due && t.abstime_us == 1001,
              "1us future not armed exactly");
        t = tear_hold_timer(1000, 100000);
        CHECK(t.arm && t.abstime_us == 100000, "future release not armed");
    }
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
