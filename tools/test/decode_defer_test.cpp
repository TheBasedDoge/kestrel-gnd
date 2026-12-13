// Decode Defer shadow (hal/decode_defer.hpp): classification
// of the previous bottom strip at a newer strip 0/1 feed, and
// the centre/bottom flight overlap test.
#include "hal/decode_defer.hpp"

#include <cstdio>

static int checks, failures;
#define CHECK(c) do { checks++; if (!(c)) { failures++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

using namespace decode_defer;

int main() {
    // Mode clamp: OFF/SHADOW only, no actuation value exists.
    CHECK(clamp_mode(-1) == 0 && clamp_mode(0) == 0);
    CHECK(clamp_mode(1) == 1 && clamp_mode(2) == 0);

    // Newer picture 101 fed; previous bottom is 100's.
    CHECK(classify(101, 100, false, -1) == Kind::QueuedUnfed);
    CHECK(classify(101, 100, true, -1) == Kind::Keyframe);
    CHECK(classify(101, -1, false, 100) == Kind::InFlight);
    CHECK(classify(101, -1, false, -1) == Kind::DoneAbsent);
    // Backlog deeper than one picture: older, never deferred,
    // even where the previous bottom is also in flight.
    CHECK(classify(101, 99, false, -1) == Kind::Older);
    CHECK(classify(101, 99, false, 100) == Kind::Older);
    CHECK(classify(101, 90, true, -1) == Kind::Older);
    // Queued bottom is this picture's or a later one (out-of-
    // order arrival): the previous bottom is gone.
    CHECK(classify(101, 101, false, -1) == Kind::DoneAbsent);
    CHECK(classify(101, 102, false, 100) == Kind::InFlight);
    // A queued previous bottom wins over an older flight: it is
    // the deferrable one.
    CHECK(classify(101, 100, false, 99) == Kind::QueuedUnfed);
    // First picture: no previous bottom exists.
    CHECK(classify(0, -1, false, -1) == Kind::DoneAbsent);

    // Overlap: centre flight [1000, 4500].
    CHECK(overlaps(1000, 4500, 2000, 5500));    // bottom inside/after
    CHECK(overlaps(1000, 4500, 0, 2000));       // bottom before/inside
    CHECK(overlaps(1000, 4500, 1500, 2500));    // bottom contained
    CHECK(overlaps(1000, 4500, 0, 9000));       // centre contained
    CHECK(!overlaps(1000, 4500, 4500, 8000));   // bottom fed at reap
    CHECK(!overlaps(1000, 4500, 0, 1000));      // bottom reaped at feed
    CHECK(!overlaps(1000, 4500, 5000, 8500));   // bottom after
    CHECK(!overlaps(1000, 4500, 0, 900));       // bottom before

    printf("%d checks, %d failed\n", checks, failures);
    return failures != 0;
}
