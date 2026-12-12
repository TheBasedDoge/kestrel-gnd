// Host test of the Codec Clock thermal soak state
// (base/thermal_soak.hpp, run 45): the 100 C revert latches (one
// write, one line, however long the SoC stays hot), the soak line's
// actual MHz stays truthful after it, peak/raised seconds track the
// soak, a missing temperature is said once, and a setting change
// clears the latch.
#include <cstdio>

#include "base/thermal_soak.hpp"

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; std::printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)
using Action = ThermalSoak::Action;

int main() {
    ThermalSoak s;
    // DEFAULT: never anything, hot or not, sensor or not.
    CHECK(s.tick(0, true, 12000) == Action::None);
    CHECK(s.tick(0, false, 0) == Action::None);

    // 500 MHz soak: log every 10 valid ticks, peak and raised track.
    for (int i = 0; i < 9; i++) CHECK(s.tick(500, true, 6000 + i * 100) == Action::None);
    CHECK(s.tick(500, true, 7500) == Action::Log);
    CHECK(s.actual_mhz() == 500 && !s.reverted());
    CHECK(s.peak_x100() == 7500);
    CHECK(s.raised_s() == 10);

    // Missing temperature: said once, ticks do not advance the log
    // cadence, and it is said again after a valid reading intervenes.
    CHECK(s.tick(500, false, 0) == Action::LogUnavailable);
    CHECK(s.tick(500, false, 0) == Action::None);
    CHECK(s.tick(500, true, 7600) == Action::None);
    CHECK(s.tick(500, false, 0) == Action::LogUnavailable);

    // 100 C exactly reverts, once: staying hot neither re-reverts
    // nor spams, and the actual clock reads 300 from then on.
    CHECK(s.tick(500, true, 10000) == Action::Revert);
    CHECK(s.reverted() && s.actual_mhz() == 300);
    const int raised_at_revert = s.raised_s();
    // One valid tick (7600) already counted toward the cadence and
    // the revert tick itself does not: 8 more, then the log.
    for (int i = 0; i < 8; i++) CHECK(s.tick(500, true, 10100) == Action::None);
    CHECK(s.tick(500, true, 9900) == Action::Log);   // cadence kept
    CHECK(s.actual_mhz() == 300);                    // still latched cool
    CHECK(s.peak_x100() == 10100);
    CHECK(s.raised_s() == raised_at_revert);         // frozen at revert

    // A setting change clears the latch and the soak counters.
    CHECK(s.tick(400, true, 8000) == Action::None);
    CHECK(!s.reverted() && s.actual_mhz() == 400);
    CHECK(s.peak_x100() == 8000 && s.raised_s() == 1);
    CHECK(s.tick(400, true, 10050) == Action::Revert);

    // 300 MHz at 100 C: already there, no revert, soak line truthful.
    ThermalSoak t;
    for (int i = 0; i < 9; i++) CHECK(t.tick(300, true, 10000) == Action::None);
    CHECK(t.tick(300, true, 10000) == Action::Log);
    CHECK(t.actual_mhz() == 300 && !t.reverted() && t.raised_s() == 0);

    if (fails) return 1;
    std::printf("thermal_soak_test: ok\n");
    return 0;
}
