#pragma once
#include <cstddef>
#include <string>

// A per-radio-frame log on the card, written by its own thread so nothing
// that feeds it waits on the card (the radio's stats thread). Text is kept in
// memory and written, then synced, every 2 s; a card more than 1 MB behind
// loses text, never time. A new path closes the old file and starts the new one
// (with its header line).
namespace frame_log {
// Whether a writer pass has anything to sync (run 57): the thread woke
// every 2 s and fsynced even with nothing written - and the file stays
// open after Debug Info goes off (no new path is ever appended), so an
// idle goggle fsynced the card for good. Pure; host-pinned.
inline bool should_sync(std::size_t wrote, std::size_t lost) {
    return wrote > 0 || lost > 0;
}
void append(const std::string& path, const std::string& header, std::string lines);
}
