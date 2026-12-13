// Camera Lock ground sender (display/cam_lock.hpp): anchor arithmetic,
// the never-recompute rule, target shifts, the 15 s fallback guard, and
// default-OFF equivalence (never engaged, never sends).
#include "display/cam_lock.hpp"

#include <cmath>
#include <cstdio>

static int checks, failures;
#define CHECK(c) do { checks++; if (!(c)) { failures++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

using display::CamLockSender;
using Action = CamLockSender::Action;

int main() {
    const double P = 16666.7;
    // Default OFF: ticking a never-engaged sender sends nothing, ever.
    {
        CamLockSender s;
        for (uint64_t t = 0; t < 120000000; t += 1000000)
            CHECK(s.tick(t, 4000) == Action::None);
        CHECK(!s.engaged() && !s.grid().enable);
    }
    // Anchor: pts_median + (median_slack - target). Slack 6 ms against
    // a 4 ms target: capture 2 ms later.
    {
        CamLockSender s;
        CHECK(s.engage(1000000, 5000000000LL, 6000, 4000, P) == Action::Send);
        CHECK(s.anchor_air_us() == 5000002000LL);
        const auto g = s.grid();
        CHECK(g.enable && g.period_q8 == uint32_t(std::llround(P * 256)));
        CHECK(g.anchor_low == uint32_t(5000002000LL));
        // Never recompute from fresh medians: wild slack samples move
        // nothing; only the 2.5 s re-send of the SAME grid goes out.
        CHECK(s.tick(2000000, 9000) == Action::None);
        CHECK(s.anchor_air_us() == 5000002000LL);
        CHECK(s.tick(3500000, 9000) == Action::Send);
        CHECK(s.grid().anchor_low == g.anchor_low);
        // Settle: median inside target +-0.5 ms.
        CHECK(s.tick(4500000, 4300) == Action::None);
        CHECK(s.settled() && s.settle_s() > 3.0 && s.settle_s() < 4.0);
        // Settled: no fallback however long, re-sends continue.
        CHECK(s.tick(60000000, 4100) == Action::Send);
        CHECK(s.engaged());
    }
    // Target shift: anchor moves by exactly the delta, guard restarts.
    {
        CamLockSender s;
        s.engage(0, 1000000000LL, 4000, 4000, P);
        CHECK(s.tick(1000000, 4000) == Action::None);
        CHECK(s.settled());
        // Slack Floor step 4 -> 3 ms: capture 1 ms later.
        CHECK(s.shift(2000000, +1000, 3000, P) == Action::Send);
        CHECK(s.anchor_air_us() == 1000001000LL);
        CHECK(!s.settled());
        CHECK(s.tick(3000000, 3100) == Action::None);
        CHECK(s.settled());
        // Commit Lead 2.0 -> 1.2 ms: slack reads +0.8 ms, anchor +0.8.
        CHECK(s.shift(4000000, +800, 3000, P) == Action::Send);
        CHECK(s.anchor_air_us() == 1000001800LL);
    }
    // Anchor-shift sign (run 25): a target RAISE captures earlier
    // (negative anchor delta), a step down captures later, a lead
    // drop captures later by the lead delta. The caller once passed
    // the target delta itself, phasing strip 0 later on every raise.
    CHECK(display::cam_lock_anchor_shift_us(6000, 4000, 2000, 2000) == -2000);
    CHECK(display::cam_lock_anchor_shift_us(3000, 4000, 2000, 2000) == +1000);
    CHECK(display::cam_lock_anchor_shift_us(4000, 4000, 2000, 1200) == +800);
    CHECK(display::cam_lock_anchor_shift_us(7000, 4000, 2000, 1200) == -2200);
    CHECK(display::cam_lock_anchor_shift_us(4000, 4000, 2000, 2000) == 0);

    // Fallback guard: not in band by 15 s -> Fallback, disengaged.
    {
        CamLockSender s;
        s.engage(0, 1000000000LL, 9000, 4000, P);
        for (uint64_t t = 1000000; t <= 15000000; t += 1000000)
            CHECK(s.tick(t, 9000) != Action::Fallback);
        CHECK(s.tick(16000001, 9000) == Action::Fallback);
        CHECK(!s.engaged());
        CHECK(s.tick(17000000, 4000) == Action::None);
    }
    // Settled watchdog (run 73): settled latches on a band crossing,
    // then the median sits 5 ms off target (2026-12-12 flight: slack
    // ~8 ms vs 3 ms target, trim frozen, tearing all flight). Five
    // consecutive 1 s ticks >1.5 ms off -> Fallback, lost_settle set.
    {
        CamLockSender s;
        s.engage(0, 1000000000LL, 8000, 3000, P);
        CHECK(s.tick(1000000, 3200) == Action::None);
        CHECK(s.settled());
        for (uint64_t t = 2000000; t <= 5000000; t += 1000000)
            CHECK(s.tick(t, 8000) != Action::Fallback);
        // Run 75: first settled-then-lost re-anchors once (anchor
        // may date from a transient median); still engaged.
        CHECK(s.tick(6000000, 8000) == Action::Reanchor);
        CHECK(s.engaged() && !s.settled() && s.lost_settle());
        // Re-anchor engage preserves the spent retry; settling then
        // losing again by the same amount is the calibration-
        // constant signature and falls back.
        s.engage(7000000, 1000000000LL, 8000, 3000, P, false);
        CHECK(s.tick(8000000, 3200) == Action::None);
        CHECK(s.settled());
        for (uint64_t t = 9000000; t <= 12000000; t += 1000000)
            CHECK(s.tick(t, 8000) != Action::Fallback);
        CHECK(s.tick(13000000, 8000) == Action::Fallback);
        CHECK(!s.engaged() && !s.settled() && s.lost_settle());
        // A fresh toggle-on engage earns a new retry.
        s.engage(20000000, 1000000000LL, 8000, 3000, P);
        CHECK(s.tick(21000000, 3200) == Action::None);
        for (uint64_t t = 22000000; t <= 25000000; t += 1000000)
            s.tick(t, 8000);
        CHECK(s.tick(26000000, 8000) == Action::Reanchor);
    }
    // Brief excursions and in-band ticks reset the lost counter:
    // 4 bad, 1 good, 4 bad is still holding; the 5th bad falls back.
    {
        CamLockSender s;
        s.engage(0, 1000000000LL, 3000, 3000, P);
        CHECK(s.tick(1000000, 3000) == Action::None);
        CHECK(s.settled());
        uint64_t t = 2000000;
        for (int i = 0; i < 4; i++, t += 1000000)
            CHECK(s.tick(t, 5000) != Action::Fallback);
        CHECK(s.tick(t, 3400) != Action::Fallback); t += 1000000;
        for (int i = 0; i < 4; i++, t += 1000000)
            CHECK(s.tick(t, 5000) != Action::Fallback);
        CHECK(s.engaged());
        CHECK(s.tick(t, 5000) == Action::Reanchor);
        CHECK(s.lost_settle());
    }
    // Settled and staying within 1.5 ms (outside the 0.5 ms settle
    // band) holds indefinitely - no fallback churn on jitter.
    {
        CamLockSender s;
        s.engage(0, 1000000000LL, 3000, 3000, P);
        CHECK(s.tick(1000000, 3000) == Action::None);
        for (uint64_t t = 2000000; t < 120000000; t += 1000000)
            CHECK(s.tick(t, 4400) != Action::Fallback);
        CHECK(s.engaged() && s.settled() && !s.lost_settle());
    }
    // Wrap: median slack near the refresh boundary against a 4 ms
    // target is far, not settled; against a target it wraps to, it is.
    CHECK(std::fabs(CamLockSender::wrap_us(16000 - 4000, P) - (16000 - 4000 - P)) < 1e-9);
    CHECK(std::fabs(CamLockSender::wrap_us(4100 - 4000, P) - 100) < 1e-9);
    // Disable grid is enable=0.
    CHECK(!CamLockSender::disable_grid().enable);

    printf("%d checks, %d failed\n", checks, failures);
    return failures != 0;
}
