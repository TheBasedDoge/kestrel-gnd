// DVR mode logging (base/dvr_mode.hpp, run 69): the settings
// record's dvr-mode field must name the cell a window ran
// under - off/stream/strip/buffer/screen.
#include "base/dvr_mode.hpp"

#include <cstdio>
#include <cstring>

static int checks, failures;
#define CHECK(c) do { checks++; if (!(c)) { failures++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

using namespace bus;

int main() {
    // Not recording is off, whatever the source switches say.
    CHECK(resolve_dvr_mode(false, false, false) == DvrMode::Off);
    CHECK(resolve_dvr_mode(false, true, false) == DvrMode::Off);
    CHECK(resolve_dvr_mode(false, false, true) == DvrMode::Off);
    CHECK(resolve_dvr_mode(false, true, true) == DvrMode::Off);
    // Recording: stream whole by default, strip tracks when
    // asked, screen outranks both.
    CHECK(resolve_dvr_mode(true, false, false) == DvrMode::Stream);
    CHECK(resolve_dvr_mode(true, false, true) == DvrMode::Strip);
    CHECK(resolve_dvr_mode(true, true, false) == DvrMode::Screen);
    CHECK(resolve_dvr_mode(true, true, true) == DvrMode::Screen);
    // BUFFER (run 85): its own cell, outranking strip tracks (it has
    // the showing picture), under screen; off when not recording.
    CHECK(resolve_dvr_mode(true, false, false, true) == DvrMode::Buffer);
    CHECK(resolve_dvr_mode(true, false, true, true) == DvrMode::Buffer);
    CHECK(resolve_dvr_mode(true, true, false, true) == DvrMode::Screen);
    CHECK(resolve_dvr_mode(false, false, false, true) == DvrMode::Off);
    // Names are the log tokens.
    CHECK(std::strcmp(dvr_mode_name(DvrMode::Off), "off") == 0);
    CHECK(std::strcmp(dvr_mode_name(DvrMode::Stream), "stream") == 0);
    CHECK(std::strcmp(dvr_mode_name(DvrMode::Strip), "strip") == 0);
    CHECK(std::strcmp(dvr_mode_name(DvrMode::Buffer), "buffer") == 0);
    CHECK(std::strcmp(dvr_mode_name(DvrMode::Screen), "screen") == 0);
    // Merging sinks: recording beats off, screen > buffer > strip > stream.
    CHECK(merge_dvr_mode(DvrMode::Off, DvrMode::Off) == DvrMode::Off);
    CHECK(merge_dvr_mode(DvrMode::Off, DvrMode::Stream) == DvrMode::Stream);
    CHECK(merge_dvr_mode(DvrMode::Stream, DvrMode::Strip) == DvrMode::Strip);
    CHECK(merge_dvr_mode(DvrMode::Strip, DvrMode::Buffer) == DvrMode::Buffer);
    CHECK(merge_dvr_mode(DvrMode::Buffer, DvrMode::Screen) == DvrMode::Screen);
    CHECK(merge_dvr_mode(DvrMode::Strip, DvrMode::Screen) == DvrMode::Screen);
    CHECK(merge_dvr_mode(DvrMode::Screen, DvrMode::Stream) == DvrMode::Screen);

    printf("dvr_mode_test: %d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
