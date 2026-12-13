#include "export_source.hpp"
#include "base/video_codec.hpp"
#include <algorithm>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <stdexcept>
#include <sys/stat.h>
#include <unistd.h>
namespace dvr {
namespace {
void require(bool ok, const char *why) {
    if (!ok)
        throw std::runtime_error(why);
}
void read_at(int fd, uint64_t off, void *ptr, size_t n) {
    auto *p = static_cast<uint8_t *>(ptr);
    while (n) {
        auto k = pread(fd, p, n, off);
        if (k < 0 && errno == EINTR)
            continue;
        require(k > 0, "Cannot read recording");
        p += k;
        off += k;
        n -= k;
    }
}
uint32_t be(const uint8_t *b) {
    return uint32_t(b[0]) << 24 | uint32_t(b[1]) << 16 | uint32_t(b[2]) << 8 | b[3];
}
// minimp4 does not apply composition offsets. Refuse reordered imports rather
// than silently burn telemetry into the wrong picture. Native DVR has no ctts.
void check_boxes(int fd, uint64_t begin, uint64_t end, unsigned depth = 0) {
    require(depth < 8, "MP4 nesting too deep");
    for (auto at = begin; at < end;) {
        require(end - at >= 8, "Truncated MP4 box");
        uint8_t b[16];
        read_at(fd, at, b, 8);
        uint64_t size = be(b);
        unsigned header = 8;
        if (size == 1) {
            require(end - at >= 16, "Truncated MP4 size");
            read_at(fd, at + 8, b + 8, 8);
            size = uint64_t(be(b + 8)) << 32 | be(b + 12);
            header = 16;
        }
        if (!size)
            size = end - at;
        require(size >= header && size <= end - at, "Invalid MP4 box bounds");
        require(memcmp(b + 4, "ctts", 4) != 0, "Export does not support reordered video");
        if (!memcmp(b + 4, "moov", 4) || !memcmp(b + 4, "trak", 4) || !memcmp(b + 4, "mdia", 4) ||
            !memcmp(b + 4, "minf", 4) || !memcmp(b + 4, "stbl", 4))
            check_boxes(fd, at + header, at + size, depth + 1);
        at += size;
    }
}
} // namespace
void ExportSource::close() {
    MP4D_close(&mp4_);
    if (fd_ >= 0)
        ::close(fd_);
    fd_ = -1;
}
ExportSource::~ExportSource() { close(); }
ExportSource::ExportSource(const std::string &path, Mode mode) : mode_(mode) {
    try {
        fd_ = open(path.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW | O_NONBLOCK);
        require(fd_ >= 0, "Cannot open recording");
        struct stat st{};
        require(!fstat(fd_, &st) && S_ISREG(st.st_mode) && st.st_size >= 16,
                "Recording is not a complete regular file");
        file_size_ = uint64_t(st.st_size);
        check_boxes(fd_, 0, st.st_size);
        require(MP4D_open(
                    &mp4_,
                    [](int64_t off, void *p, size_t n, void *ctx) -> int {
                        try {
                            read_at(*static_cast<int *>(ctx), off, p, n);
                            return 0;
                        } catch (...) {
                            return 1;
                        }
                    },
                    &fd_, st.st_size),
                "Cannot read MP4 index");
        require(mp4_.track_count >= 1 && mp4_.track_count <= 4,
                "Export requires one video track, or one per strip");
        if (mode_ == Mode::Single)
            require(mp4_.track_count == 1, "Export requires a native HEVC recording without audio");
        if (mode_ == Mode::Multi)
            require(mp4_.track_count >= 2, "Strip combine needs one track per strip");
        for (unsigned k = 0; k < mp4_.track_count; ++k) {
            require(mp4_.track[k].object_type_indication == MP4_OBJECT_TYPE_HEVC,
                    "Export requires a native HEVC recording without audio");
            load_track(k, mode_ == Mode::Single);
        }
        if (mode_ == Mode::Multi)
            for (unsigned k = 1; k < tracks_.size(); ++k)
                require(tracks_[k].width == tracks_[0].width, "Strip tracks have different widths");
        // The public fields describe track 0: the whole picture, or the top strip.
        const Track &t0 = tracks_[0];
        width = t0.width;
        height = t0.height;
        count = t0.count;
        timescale = t0.timescale;
        duration_us = t0.duration_us;
        parameters = t0.parameters;
    } catch (...) {
        close();
        throw;
    }
}
void ExportSource::load_track(unsigned k, bool continuous) {
    const auto &t = mp4_.track[k];
    Track tr;
    tr.width = t.SampleDescription.video.width;
    tr.height = t.SampleDescription.video.height;
    require(tr.width && tr.height && tr.width <= 1920 && tr.height <= 1080 && !(tr.width % 2) && !(tr.height % 2),
            "Unsupported recording dimensions");
    tr.count = t.sample_count;
    tr.timescale = t.timescale;
    require(tr.count, "MP4 track has no samples");
    require(tr.count <= 250000 && tr.timescale && t.dsi_bytes >= 23 && t.timestamp && t.duration && t.timestamp_count >= tr.count,
            "Invalid MP4 timing");
    const auto *cfg = t.dsi;
    tr.length = (cfg[21] & 3) + 1;
    unsigned at = 23;
    bool seen[3]{};
    for (unsigned a = 0; a < cfg[22]; ++a) {
        require(at + 3 <= t.dsi_bytes, "Truncated HEVC configuration");
        unsigned type = cfg[at++] & 63, n = (cfg[at] << 8) | cfg[at + 1];
        at += 2;
        for (unsigned i = 0; i < n; ++i) {
            require(at + 2 <= t.dsi_bytes, "Truncated HEVC parameter");
            unsigned len = (cfg[at] << 8) | cfg[at + 1];
            at += 2;
            require(len >= 2 && at + len <= t.dsi_bytes, "Invalid HEVC parameter");
            if (type >= 32 && type <= 34) {
                require(((cfg[at] >> 1) & 63) == type, "HEVC parameter type mismatch");
                seen[type - 32] = true;
                std::vector<uint8_t> p{0, 0, 0, 1};
                p.insert(p.end(), cfg + at, cfg + at + len);
                tr.parameters.push_back(std::move(p));
            }
            at += len;
        }
    }
    require(seen[0] && seen[1] && seen[2], "Missing HEVC parameters");
    require(t.chunk_count && t.sample_to_chunk_count && t.chunk_offset && t.sample_to_chunk &&
                t.entry_size && t.sample_to_chunk[0].first_chunk == 1,
            "Invalid MP4 sample index");
    tr.offsets.resize(tr.count);
    unsigned sample = 0, group = 0;
    for (unsigned chunk = 0; chunk < t.chunk_count && sample < tr.count; ++chunk) {
        if (group + 1 < t.sample_to_chunk_count && chunk + 1 == t.sample_to_chunk[group + 1].first_chunk)
            ++group;
        unsigned n = t.sample_to_chunk[group].samples_per_chunk;
        require(n > 0, "Empty MP4 chunk");
        uint64_t off = t.chunk_offset[chunk];
        for (unsigned j = 0; j < n && sample < tr.count; ++j, ++sample) {
            const auto size = t.entry_size[sample];
            require(size >= 4 && size <= 1024 * 1024 && off <= file_size_ &&
                        size <= file_size_ - off,
                    "Invalid MP4 sample bounds");
            // A strip track may hold a picture across a long gap (a stalled
            // strip encoder); a whole-picture recording may not.
            const uint64_t max_duration = continuous ? tr.timescale : 10 * tr.timescale;
            require(t.duration[sample] > 0 && t.duration[sample] <= max_duration,
                    "Unsupported frame duration");
            if (continuous)
                require(t.timestamp[sample] ==
                            (sample ? uint64_t(t.timestamp[sample - 1]) + t.duration[sample - 1] : 0),
                        "Discontinuous MP4 timing");
            else
                // A strip track may drop pictures: its timeline has gaps,
                // but never goes backwards or repeats a timestamp.
                require(!sample || t.timestamp[sample] > t.timestamp[sample - 1],
                        "Discontinuous MP4 timing");
            tr.offsets[sample] = off;
            off += size;
        }
    }
    require(sample == tr.count, "Incomplete MP4 index");
    tr.duration_us = (uint64_t(t.timestamp[tr.count - 1]) + t.duration[tr.count - 1]) * 1000000 / tr.timescale;
    tracks_.push_back(std::move(tr));
}
std::vector<uint64_t> ExportSource::timestamps_us(unsigned k) const {
    require(k < tracks_.size(), "Export track out of range");
    const auto &t = mp4_.track[k];
    const Track &tr = tracks_[k];
    std::vector<uint64_t> out;
    out.reserve(tr.count);
    for (unsigned i = 0; i < tr.count; ++i)
        out.push_back((uint64_t(t.timestamp[i]) - t.timestamp[0]) * 1000000 / tr.timescale);
    return out;
}
uint64_t ExportSource::timestamp_us(unsigned k, unsigned i) const {
    require(k < tracks_.size() && i < tracks_[k].count, "Export sample out of range");
    const auto &t = mp4_.track[k];
    return (uint64_t(t.timestamp[i]) - t.timestamp[0]) * 1000000 / tracks_[k].timescale;
}
unsigned ExportSource::max_sample_bytes(unsigned k) const {
    require(k < tracks_.size(), "Export track out of range");
    unsigned m = 0;
    for (unsigned i = 0; i < tracks_[k].count; ++i)
        m = std::max(m, unsigned(mp4_.track[k].entry_size[i]));
    return m;
}
ExportSource::Sample ExportSource::track_sample(unsigned k, unsigned i) const {
    Sample s;
    track_sample_into(k, i, s);
    return s;
}
void ExportSource::track_sample_into(unsigned k, unsigned i, Sample &s) const {
    require(k < tracks_.size(), "Export track out of range");
    const Track &tr = tracks_[k];
    require(i < tr.count, "Export sample out of range");
    const auto &t = mp4_.track[k];
    // Packet scratch retained across calls (combine is single-threaded
    // per source; export likewise). Bounded by the 1 MiB sample cap.
    thread_local std::vector<uint8_t> packet;
    packet.resize(t.entry_size[i]);
    read_at(fd_, tr.offsets[i], packet.data(), packet.size());
    s.bytes.clear();
    s.key = false;
    s.us = (uint64_t(t.timestamp[i]) - t.timestamp[0]) * 1000000 / tr.timescale;
    // Round cumulative boundaries, not each frame, to avoid fractional-rate drift.
    s.ticks = ((uint64_t(t.timestamp[i]) + t.duration[i]) * 90000 + tr.timescale / 2) / tr.timescale -
              (uint64_t(t.timestamp[i]) * 90000 + tr.timescale / 2) / tr.timescale;
    require(s.ticks > 0, "Unsupported video timestamp precision");
    bool picture = false;
    for (size_t p = 0; p < packet.size();) {
        require(packet.size() - p >= tr.length, "Truncated MP4 NAL length");
        unsigned len = 0;
        for (unsigned j = 0; j < tr.length; ++j)
            len = (len << 8) | packet[p++];
        require(len >= 2 && len <= packet.size() - p, "Invalid MP4 NAL length");
        const auto type = (packet[p] >> 1) & 63;
        if (type <= 31) {
            s.nal = type;
            s.key |= hevc_irap(type);
            picture = true;
        }
        s.bytes.insert(s.bytes.end(), {0, 0, 0, 1});
        s.bytes.insert(s.bytes.end(), packet.begin() + p, packet.begin() + p + len);
        p += len;
    }
    require(picture, "Recording sample has no picture");
    // A whole-picture recording starts at a keyframe; a strip track may
    // start mid-GOP (recording began between IDRs), and the combiner skips
    // until each strip's decoder has its first keyframe.
    if (mode_ == Mode::Single)
        require(i || s.key, "Recording does not start at a keyframe");
}
} // namespace dvr
