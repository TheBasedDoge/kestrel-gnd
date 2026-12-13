#pragma once

#include <cstdint>
#include <string>
#include <vector>

// The DVR folder as the web gallery and the goggle's own gallery both see it.
namespace dvr_lib {

// A recording name that is safe to touch: a plain file name, nothing that
// could climb out of the DVR folder.
bool safe_name(const std::string& n);
bool ends_with(const std::string& s, const char* suffix);

void set_dir(const std::string& dir);                 // main(): the dvr_dir setting
std::string dir();                                    // it ("/media/dvr" until set)
std::string thumb_dir();                              // <dir>/.thumbs
std::string thumb_path(const std::string& name);      // <dir>/.thumbs/<name>.jpg
// A recording's companions, by every part that makes, reads or deletes them
// (the galleries, the Ascent's thumbnails and telemetry, the card's clean-up):
// its thumbnail in a given folder, and its telemetry sidecar beside the video.
inline std::string thumb_dir(const std::string& folder) { return folder + "/.thumbs"; }
inline std::string thumb_path(const std::string& folder, const std::string& name) {
    return thumb_dir(folder) + "/" + name + ".jpg";
}
inline std::string telemetry_path(const std::string& video) { return video + ".telemetry.jsonl"; }

// Length of an MP4 in seconds, or -1 (a recording still being written, or one
// that was cut short and has no readable length).
double mp4_duration(const std::string& path);

// A strip-tracks recording (DVR > Stream Mode > STRIP TRACKS): one .mp4 with
// one HEVC track per strip. Its comment names the layout; this reads it by
// box headers, without opening the demuxer.
bool is_strip_tracks(const std::string& path);

// The comment's per-track layout: which strip each file track is (a track
// made late is out of strip order), and each track's first sample's capture
// time in microseconds - the anchor that pairs strips by capture instead of
// by index. False when the file is not strip-tracks, or predates the layout
// (then the caller pairs by index, in file order, with zero starts).
struct StripTrackInfo {
    std::vector<unsigned> track_order;  // file track -> strip index
    std::vector<uint64_t> start_us;     // file track -> first sample's capture time
    std::vector<unsigned> coded;        // file track -> strip coded height (empty: older file)
};
bool strip_track_info(const std::string& path, StripTrackInfo& info);

// Make a thumbnail of a recording in the background, if it has none yet. A
// no-op for one that is queued or being made.
void request_thumbnail(const std::string& name);

struct Recording {
    std::string name;
    uint64_t    size;
    int64_t     mtime;
};

// Delete a recording and its thumbnail, as the web gallery does: 0 when it is
// gone, else the errno (EINVAL: not a recording name, EBUSY: `active`, the one
// being written, ENOENT: not there, or what unlink said).
int delete_recording(const std::string& name, const std::string& active);

// The recordings (.mp4 and .h265), newest first.
std::vector<Recording> list_recordings();

// The "YYYYMMDD_HHMMSS" in a recording's name, or its mtime in that form.
std::string stamp_of(const Recording& r);

} // namespace dvr_lib
