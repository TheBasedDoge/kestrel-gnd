#pragma once
// What REC is recording right now, for the log (run 69,
// round13/gates3.md idea 8): the settings record must say which
// DVR cell a latency window ran under - off, the received stream
// whole, the stream as strip tracks, the showing picture
// re-encoded on the goggle (BUFFER, run 85), or the screen
// re-encode - or the bench cells cannot be read
// back from the log. Pure logic, host-tested
// (tools/test/dvr_mode_test.cpp); dvr/dvr_sink.hpp resolves it
// from the recorder's state, radio/ logs it.

namespace bus {

enum class DvrMode : int { Off = 0, Stream = 1, Strip = 2, Buffer = 3, Screen = 4 };

inline const char* dvr_mode_name(DvrMode mode) {
    switch (mode) {
        case DvrMode::Stream: return "stream";
        case DvrMode::Strip:  return "strip";
        case DvrMode::Buffer: return "buffer";
        case DvrMode::Screen: return "screen";
        case DvrMode::Off:    return "off";
    }
    return "off";
}

// One sink's answer: not recording is Off whatever the source
// switches say; a screen recording outranks BUFFER, which
// outranks strip tracks (the recorder that has the pictures
// wins, dvr/dvr_sink.hpp). BUFFER never asks the air unit for
// whole pictures, exactly like strip tracks.
inline DvrMode resolve_dvr_mode(bool recording, bool screen, bool strip_tracks,
                                bool buffer = false) {
    if (!recording) return DvrMode::Off;
    if (screen) return DvrMode::Screen;
    if (buffer) return DvrMode::Buffer;
    if (strip_tracks) return DvrMode::Strip;
    return DvrMode::Stream;
}

// Several sinks: a recording answer beats Off; between two
// recording answers the higher enum wins (screen > buffer > strip >
// stream), so a stray whole-picture sink never masks the mode
// that owns the pictures.
inline DvrMode merge_dvr_mode(DvrMode a, DvrMode b) {
    return static_cast<int>(a) >= static_cast<int>(b) ? a : b;
}

}  // namespace bus
