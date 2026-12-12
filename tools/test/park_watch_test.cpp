// Host test of the observing-only park watch (radio/park_watch.hpp,
// run 54): a disabled bb watchdog still names a parked radio loop
// once per episode and its recovery, at the armed deadline, and
// never before the loop has started or on a slow-but-live pass.
#include <cstdio>

#include "radio/park_watch.hpp"

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; std::printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)
using Event = ParkWatch::Event;

int main() {
    ParkWatch w;
    // Not started yet (alive stamp 0): never a park, however late.
    CHECK(w.tick(1000, 0, 20) == Event::None);
    // Live loop: silence under the threshold is nothing.
    CHECK(w.tick(100, 100, 20) == Event::None);
    CHECK(w.tick(119, 100, 20) == Event::None);
    // At the threshold exactly: parked, once.
    CHECK(w.tick(120, 100, 20) == Event::Parked);
    CHECK(w.parked());
    CHECK(w.tick(150, 100, 20) == Event::None);
    CHECK(w.tick(200, 100, 20) == Event::None);
    // Loop back round at 180: the next tick sees a fresh alive
    // stamp and reports the true 80 s park.
    CHECK(w.tick(181, 180, 20) == Event::Recovered);
    CHECK(!w.parked());
    CHECK(w.last_park_s() == 80);
    // A second episode reports again (not latched off).
    CHECK(w.tick(300, 180, 20) == Event::Parked);
    CHECK(w.tick(310, 305, 20) == Event::Recovered);
    CHECK(w.last_park_s() == 125);
    // Clock nonsense (alive stamp ahead of now) is ignored.
    CHECK(w.tick(100, 200, 20) == Event::None);

    if (fails) std::printf("%d fails\n", fails);
    return fails != 0;
}
