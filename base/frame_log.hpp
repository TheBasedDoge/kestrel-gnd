#pragma once
#include <cstddef>
#include <string>

// A per-radio-frame log on the card, written by its own thread so nothing
// that feeds it waits on the card (the radio's stats thread). Text is kept in
// memory and written, then synced, every 2 s; a card more than 1 MB behind
// loses text, never time. A new path closes the old file and starts the new one
// (with its header line).
//
// Run111 (C19/C20): the companion is bounded like its SD log - at 64 MiB
// (bench-tunable, matching the SD log's roll) it rolls to a numbered
// segment (<base>.1.frames.csv, .2, ...), which sd_log's prune deletes
// with the family; a new SD log path (its own rollover) starts a fresh
// companion as before. Write and fsync failures are checked and loud
// once per file, and a chunk whose fsync fails is counted dropped in
// the next pass's note, never accounted landed.
namespace frame_log {
// Whether a writer pass has anything to sync (run 57): the thread woke
// every 2 s and fsynced even with nothing written - and the file stays
// open after Debug Info goes off (no new path is ever appended), so an
// idle goggle fsynced the card for good. Pure; host-pinned.
inline bool should_sync(std::size_t wrote, std::size_t lost) {
    return wrote > 0 || lost > 0;
}
// Segment naming (run111 C19): segment 0 is the path as given
// (<base>.frames.csv), segment N>0 inserts .N before .frames.csv, so
// sd_log's companion sweep can name the whole family from the base.
// A path without the suffix gets .N appended. Pure; host-pinned.
inline std::string segment_path(const std::string& path, unsigned segment) {
    if (segment == 0) return path;
    const std::string suffix = ".frames.csv";
    const std::string tag = "." + std::to_string(segment);
    if (path.size() > suffix.size() &&
        path.compare(path.size() - suffix.size(), suffix.size(), suffix) == 0)
        return path.substr(0, path.size() - suffix.size()) + tag + suffix;
    return path + tag;
}
// Roll due at the cap. Pure; host-pinned.
inline bool should_roll(std::size_t file_bytes, std::size_t cap_bytes) {
    return cap_bytes > 0 && file_bytes >= cap_bytes;
}
// Chunk accounting (run111 C20): of `chunk` bytes, `wrote` reached the
// file; they count landed only if the fsync after them succeeded. The
// rest - unwritten remainder, or the whole written part on fsync
// failure - is dropped and noted next pass, never silently landed.
// Pure; host-pinned.
struct Accounting { std::size_t landed; std::size_t dropped; };
inline Accounting account_chunk(std::size_t wrote, std::size_t chunk,
                                bool fsync_ok) {
    if (wrote > chunk) wrote = chunk;
    return fsync_ok ? Accounting{wrote, chunk - wrote}
                    : Accounting{0, chunk};
}
// Segment family bound (run111 C19): rolling to segment N deletes
// segment N-keep, so one companion family is at most `keep` segments
// even if frames outrun the SD log's own roll for days. -1: nothing
// to delete yet. Pure; host-pinned.
inline int segment_to_prune(unsigned segment, unsigned keep) {
    return keep > 0 && segment >= keep ? (int)(segment - keep) : -1;
}
void append(const std::string& path, const std::string& header, std::string lines);
}  // namespace frame_log
