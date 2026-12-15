// Host test of the Strip Overlap commanded-vs-running echo
// (radio/overlap_echo.hpp, run104 L16): profile->rows mapping,
// mismatch sustained over 2 s faults once, recovery and
// not-applicable clear without faulting, no-evidence never faults.
#include <cstdio>

#include "radio/overlap_echo.hpp"

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; std::printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)
using Event = radio::OverlapEcho::Event;

int main() {
    CHECK(radio::overlap_rows_for_profile(0) == 16);
    CHECK(radio::overlap_rows_for_profile(1) == 8);
    CHECK(radio::overlap_rows_for_profile(2) == 0);
    CHECK(radio::overlap_rows_for_profile(7) == 16);   // garbage -> 16
    CHECK(radio::overlap_rows_for_profile(-1) == 16);

    radio::OverlapEcho e;
    const int64_t t0 = 1000000;
    // Matching running rows: never faults, however long.
    CHECK(e.check(true, 1, 8, t0) == Event::None);
    CHECK(e.check(true, 1, 8, t0 + 10000000) == Event::None);
    // Mismatch (commanded 8 rows, air coding 16): quiet inside
    // 2 s, one Fault past it, no repeat while it persists.
    CHECK(e.check(true, 1, 16, t0 + 11000000) == Event::None);
    CHECK(e.check(true, 1, 16, t0 + 12999999) == Event::None);
    CHECK(e.check(true, 1, 16, t0 + 13000001) == Event::Fault);
    CHECK(e.fault());
    CHECK(e.check(true, 1, 16, t0 + 20000000) == Event::None);
    // Recovery is said once.
    CHECK(e.check(true, 1, 8, t0 + 21000000) == Event::Recovered);
    CHECK(!e.fault());
    CHECK(e.check(true, 1, 8, t0 + 22000000) == Event::None);
    // Brief mismatch under the bound never faults (recreate lag).
    CHECK(e.check(true, 2, 8, t0 + 23000000) == Event::None);
    CHECK(e.check(true, 2, 0, t0 + 24000000) == Event::None);
    CHECK(e.check(true, 2, 0, t0 + 30000000) == Event::None);
    // Not applicable (HELD/unlinked/strips<=1) clears a fault
    // as Recovered and never starts a mismatch run.
    CHECK(e.check(true, 0, 0, t0 + 31000000) == Event::None);
    CHECK(e.check(true, 0, 0, t0 + 34000000) == Event::Fault);
    CHECK(e.check(false, 0, 0, t0 + 35000000) == Event::Recovered);
    CHECK(e.check(false, 0, 0, t0 + 40000000) == Event::None);
    // No fresh header (observed -1) is no evidence, not a fault.
    CHECK(e.check(true, 1, -1, t0 + 41000000) == Event::None);
    CHECK(e.check(true, 1, -1, t0 + 50000000) == Event::None);
    // Observation singleton round-trips.
    radio::overlap_observe(8, 4, 123456);
    CHECK(radio::overlap_observed_rows().load() == 8);
    CHECK(radio::overlap_observed_us().load() == 123456);
    CHECK(radio::overlap_observed_strips().load() == 4);

    if (fails) std::printf("%d overlap_echo checks FAILED\n", fails);
    return fails ? 1 : 0;
}
