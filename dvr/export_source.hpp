#pragma once
#include "dvr/mp4_api.hpp"
#include <cstdint>
#include <string>
#include <vector>
namespace dvr {
// Sequential, bounded access to native HEVC recordings. No frame payload cache.
// Single-track: one whole-picture track (export). Multi-track: one HEVC
// track per strip, top to bottom (DVR > Stream Mode > STRIP TRACKS); the
// public fields below then describe track 0, and track() gives the rest.
class ExportSource {
  public:
    enum class Mode { Single, Multi };
    explicit ExportSource(const std::string &path, Mode mode = Mode::Single);
    ~ExportSource();
    ExportSource(const ExportSource &) = delete;
    ExportSource &operator=(const ExportSource &) = delete;
    unsigned width = 0, height = 0, count = 0, timescale = 0;
    uint64_t duration_us = 0;
    std::vector<std::vector<uint8_t>> parameters;
    struct Sample {
        std::vector<uint8_t> bytes;
        uint64_t us = 0;
        unsigned ticks = 0;
        uint8_t nal = 0;
        bool key = false;
    };
    Sample sample(unsigned index) const { return track_sample(0, index); }
    // One track's index entries. A strip track's samples are its strip's
    // pictures; its timestamps are relative to its first sample (the
    // recorder's durations), so a dropped strip picture shows as a 2x gap
    // in that track's timeline, not as a renumbered index.
    struct Track {
        unsigned width = 0, height = 0, count = 0, timescale = 0;
        uint64_t duration_us = 0;
        std::vector<std::vector<uint8_t>> parameters;  // VPS/SPS/PPS, Annex-B
        std::vector<uint64_t> offsets;                 // file offset of each sample's data
        unsigned length = 0;                           // NAL length field, bytes
    };
    unsigned track_count() const { return unsigned(tracks_.size()); }
    const Track &track(unsigned k) const { return tracks_.at(k); }
    Sample track_sample(unsigned k, unsigned i) const;
    // Reused-buffer form: combine reads one sample per strip per picture
    // for the whole file; allocating packet+Annex-B copies per picture
    // churns the heap beside CMA decoder buffers. Capacity is retained.
    void track_sample_into(unsigned k, unsigned i, Sample &out) const;
    uint64_t timestamp_us(unsigned k, unsigned i) const;
    unsigned max_sample_bytes(unsigned k) const;
    // Sample timestamps of track k, in microseconds, relative to the track's
    // first sample. Absolute capture times need the track's start stamp (the
    // file's comment; see dvr_lib::strip_track_info).
    std::vector<uint64_t> timestamps_us(unsigned k) const;

  private:
    void load_track(unsigned k, bool continuous);
    void close();
    int fd_ = -1;
    uint64_t file_size_ = 0;
    MP4D_demux_t mp4_{};
    Mode mode_ = Mode::Single;
    std::vector<Track> tracks_;
};
} // namespace dvr
