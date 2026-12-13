// BUFFER DVR probe logic (run 85): the mode resolution that must not
// move the stored default, the copy/encode duration distribution the
// bench gates read, the MP4 tick rule, and the bounded-queue verdict.
// Header-only; the recorder thread itself needs the goggle.
#include "dvr/buffer_stats.hpp"
#include "dvr/settings.hpp"

#include <cstdio>

static int checks, failures;
#define CHECK(c) do { checks++; if (!(c)) { failures++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

using namespace dvr::buffer_probe;
using dvr::setting::StreamMode;
using dvr::setting::resolve_stream_mode;

int main() {
    // Mode resolution: an old settings file (strip bool only) reads
    // exactly as before; BUFFER is opt-in and wins a hand-edited both.
    CHECK(resolve_stream_mode(false, false) == StreamMode::Whole);
    CHECK(resolve_stream_mode(true, false) == StreamMode::Strip);
    CHECK(resolve_stream_mode(false, true) == StreamMode::Buffer);
    CHECK(resolve_stream_mode(true, true) == StreamMode::Buffer);
    CHECK(int(StreamMode::Whole) == 0 && int(StreamMode::Strip) == 1 &&
          int(StreamMode::Buffer) == 2);
    // Defaults unchanged: BUFFER and its HUD are off unless picked.
    CHECK(dvr::setting::dvr_buffer.def == false);
    CHECK(dvr::setting::dvr_buffer_hud.def == false);
    CHECK(dvr::setting::dvr_strip_tracks.def == false);

    // Durations: empty reads 0; percentiles are nearest-rank.
    Durations d;
    CHECK(d.count() == 0 && d.p50() == 0 && d.p95() == 0 && d.max() == 0);
    for (uint32_t us = 100; us <= 10000; us += 100) d.add(us);  // 100 samples
    CHECK(d.count() == 100);
    CHECK(d.p50() == 5000);
    CHECK(d.p95() == 9500);
    CHECK(d.max() == 10000);
    // The ring is bounded and recent: past the cap the oldest samples
    // leave the distribution, count and max keep the whole run.
    Durations ring;
    for (size_t i = 0; i < Durations::kCap; ++i) ring.add(9000);
    for (size_t i = 0; i < Durations::kCap; ++i) ring.add(1000);
    CHECK(ring.count() == 2 * Durations::kCap);
    CHECK(ring.p95() == 1000);
    CHECK(ring.max() == 9000);
    ring.clear();
    CHECK(ring.count() == 0 && ring.p95() == 0 && ring.max() == 0);

    // Ticks: nominal at 60 fps (1500), snap within a quarter interval,
    // a dropped picture's gap kept, nonsense clamped.
    CHECK(ticks_for_delta(0, 1000000, 1500) == 1500);          // first picture
    CHECK(ticks_for_delta(1000000, 1000000, 1500) == 1500);    // no advance
    CHECK(ticks_for_delta(1000000, 1016667, 1500) == 1500);    // one interval
    CHECK(ticks_for_delta(1000000, 1015000, 1500) == 1500);    // within a quarter
    CHECK(ticks_for_delta(1000000, 1033333, 1500) == 2999);    // one dropped
    CHECK(ticks_for_delta(1000000, 2000000, 1500) == 90000);   // 1 s stall kept
    CHECK(ticks_for_delta(1000000, 9000000, 1500) == 90000);   // clamped at 1 s
    CHECK(ticks_for_delta(1000000, 1000500, 1500) == 90);      // clamped at 1 ms

    // The hand-off: only while accepting, only with room - else drop.
    CHECK(queue_accepts(true, 0, 2));
    CHECK(queue_accepts(true, 1, 2));
    CHECK(!queue_accepts(true, 2, 2));
    CHECK(!queue_accepts(false, 0, 2));

    printf("buffer_dvr_test: %d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
