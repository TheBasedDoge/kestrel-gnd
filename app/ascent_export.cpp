// Offline export has its own LVGL instance and bounded hardware session. HDMI
// stays owned by kestrel-gnd. Decoder references are never modified.
#include "dvr/ascent_export_writer.hpp"
#include "dvr/dvr_library.hpp"
#include "dvr/export_source.hpp"
#include "dvr/strip_combine.hpp"
#include "dvr/telemetry_track.hpp"
#include "hal/artosyn/dma_surface.hpp"
#include "hal/artosyn/wave5_strips.hpp"
#include "hal/v4l2/vdec_v4l2.hpp"
#include "hud/lvgl/display.hpp"
#include "hud/lvgl/preferences.hpp"
#include "hud/lvgl/view.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <deque>
#include <array>
#include <cstdio>
#include <filesystem>
#include <sys/statvfs.h>
#include <memory>
#include <sys/prctl.h>
#include <thread>
using namespace kestrel_ui;
namespace {
volatile sig_atomic_t canceled = 0;
uint32_t video_ms = 0;
void signal_stop(int) { canceled = 1; }
void require(bool ok, const char *message) {
    if (!ok)
        throw std::runtime_error(message);
}
struct Sink final : hal::FrameSink {
    std::mutex mutex;
    std::condition_variable wake;
    std::shared_ptr<DecodedUnit> frame;
    void queue_frame(std::shared_ptr<DecodedUnit> f) override {
        std::lock_guard<std::mutex> lock(mutex);
        if (frame)
            throw std::runtime_error("Unexpected reordered decoder output");
        frame = std::move(f);
        wake.notify_all();
    }
    void request_flush() override {
        std::lock_guard<std::mutex> lock(mutex);
        frame.reset();
        wake.notify_all();
    }
    std::shared_ptr<DecodedUnit> take(VdecV4l2 &decoder) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        std::unique_lock<std::mutex> lock(mutex);
        while (!frame) {
            require(!canceled, "Export canceled");
            require(!decoder.failed(), "Export decoder failed");
            require(std::chrono::steady_clock::now() < deadline,
                    "Export decoder timeout (unsupported or damaged recording)");
            wake.wait_for(lock, std::chrono::milliseconds(20));
        }
        return std::exchange(frame, {});
    }
};
struct Decode {
    std::atomic<bool> stop{false};
    std::shared_ptr<Sink> sink = std::make_shared<Sink>();
    VdecV4l2 decoder;
    std::thread thread;
    explicit Decode(const char *device)
        : decoder(VideoCodec::H265, device, sink, &stop, true), thread([&] { decoder.run_frame(); }) {}
    ~Decode() {
        stop = true;
        decoder.cleanup();
        if (thread.joinable())
            thread.join();
    }
};
// Combine's sink: a queue, not one slot. A strip's decoder may skip a
// picture (a corrupt slice, a reference it never got) while the others do
// not, so the combiner takes the frame at a picture's time, keeps a later
// one for the next picture, and holds the previous picture when a strip has
// none - it never throws on a missing picture the way export's Sink does.
struct QueueSink final : hal::FrameSink {
    std::mutex mutex;
    std::condition_variable wake;
    std::deque<std::shared_ptr<DecodedUnit>> frames;
    std::atomic<uint64_t> queued{0}, dropped_queue{0};
    void queue_frame(std::shared_ptr<DecodedUnit> f) override {
        std::lock_guard<std::mutex> lock(mutex);
        // Cap: unbounded queue pins capture buffers (combine OOM audit).
        while (frames.size() >= 2) { frames.pop_front(); ++dropped_queue; }
        frames.push_back(std::move(f));
        ++queued;
        wake.notify_all();
    }
    void request_flush() override {
        std::lock_guard<std::mutex> lock(mutex);
        frames.clear();
        wake.notify_all();
    }
    // The frame at `us`, or null when the decoder skipped past it (a later
    // picture is already queued, and stays queued) or the deadline passed.
    std::shared_ptr<DecodedUnit> take_at(VdecV4l2 &decoder, uint64_t us, std::chrono::milliseconds deadline) {
        const auto end = std::chrono::steady_clock::now() + deadline;
        std::unique_lock<std::mutex> lock(mutex);
        for (;;) {
            require(!canceled, "Combine canceled");
            require(!decoder.failed(), "Combine decoder failed");
            while (!frames.empty() && frames.front()->pts < us)
                frames.pop_front();
            if (!frames.empty() && frames.front()->pts == us) {
                auto f = std::move(frames.front());
                frames.pop_front();
                return f;
            }
            if (!frames.empty() && frames.front()->pts > us)
                return nullptr;
            if (std::chrono::steady_clock::now() >= end)
                return nullptr;
            wake.wait_for(lock, std::chrono::milliseconds(20));
        }
    }
};
struct CombineDecode {
    std::atomic<bool> stop{false};
    std::shared_ptr<QueueSink> sink = std::make_shared<QueueSink>();
    VdecV4l2 decoder;
    std::thread thread;
    CombineDecode(const char *device, unsigned packet_bytes)
        : decoder(VideoCodec::H265, device, sink, &stop, true, packet_bytes),
          thread([&] { decoder.run_frame(); }) {}
    ~CombineDecode() {
        stop = true;
        decoder.cleanup();
        if (thread.joinable())
            thread.join();
    }
};
// Join one picture's strips into the output surface, in strip order, each
// strip's full coded rows at its origin: later strips overwrite the
// overlaps (2*ov rows per join), which is exactly how the live joiner
// fills the slot buffer. The
// decoder's frames are CPU-readable (mmap'd capture buffers); the output is
// a dumb buffer, so this is a plain row copy, no GE2D. The encoder's planes
// start at the coded height (DmaSurface::yuv), not at the layout's hp -
// the join writes the chroma planes there, or the encoder reads padding.
void join_strips(const std::array<std::shared_ptr<DecodedUnit>, 4> &frames, unsigned nframes,
                 const hal::StripLayout &layout, const std::vector<unsigned> &coded_by_strip,
                 hal::DmaSurface &output, unsigned coded) {
    const uint32_t stride = output.stride;
    output.sync(DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE);
    for (size_t s = 0; s < nframes; ++s) {
        const auto &f = frames[s];
        const unsigned origin = layout.origin[s];
        const unsigned h = coded_by_strip[s];
        for (unsigned r = 0; r < h; ++r)
            memcpy(output.data + size_t(origin + r) * stride,
                   f->data[0] + size_t(r) * f->linesize[0], f->width);
        for (unsigned p = 1; p < 3; ++p) {
            const size_t base = p == 1 ? size_t(stride) * coded : size_t(stride) * coded * 5 / 4;
            for (unsigned r = 0; r < h / 2; ++r)
                memcpy(output.data + base + size_t(origin / 2 + r) * (stride / 2),
                       f->data[p] + size_t(r) * f->linesize[p], f->width / 2);
        }
    }
    output.sync(DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE);
}
uint64_t meminfo_kb(const char *key) {
    FILE *f = fopen("/proc/meminfo", "r");
    if (!f) return 0;
    char line[128]; uint64_t v = 0;
    while (fgets(line, sizeof line, f))
        if (!strncmp(line, key, strlen(key))) { sscanf(line + strlen(key), "%llu", (unsigned long long *)&v); break; }
    fclose(f);
    return v;
}
uint64_t rss_kb() {
    FILE *f = fopen("/proc/self/status", "r");
    if (!f) return 0;
    char line[128]; uint64_t v = 0;
    while (fgets(line, sizeof line, f))
        if (!strncmp(line, "VmRSS:", 6)) { sscanf(line + 6, "%llu", (unsigned long long *)&v); break; }
    fclose(f);
    return v;
}
void run_combine(int argc, char **argv) {
    require(argc == 6, "Usage: kestrel-export --combine INPUT OUTPUT.part DECODER ENCODER");
    const std::string input = argv[2];
    // The file's comment anchors each track: which strip it is, and its
    // first sample's capture time. Without it (a recording from before the
    // layout was written) the tracks are taken in file order, from the same
    // start - right for every recording the layout was written for, and for
    // older ones only when no strip was dropped at the very start.
    dvr_lib::StripTrackInfo info;
    const bool have_info = dvr_lib::strip_track_info(input, info);
    dvr::ExportSource source(input, dvr::ExportSource::Mode::Multi);
    const unsigned n = source.track_count();
    require(n >= 2 && n <= 4, "Strip combine needs 2 to 4 strip tracks");
    std::vector<unsigned> strip_of(n);   // file track -> strip index
    std::vector<uint64_t> start_us(n, 0);
    if (have_info) {
        require(info.track_order.size() == n && info.start_us.size() == n,
                "Strip track layout does not match the recording");
        strip_of = info.track_order;
        start_us = info.start_us;
    } else {
        for (unsigned k = 0; k < n; ++k) strip_of[k] = k;
    }
    {
        std::vector<bool> seen(n, false);
        for (unsigned s : strip_of) {
            require(s < n, "Strip track layout names a strip out of range");
            require(!seen[s], "Strip track layout names a strip twice");
            seen[s] = true;
        }
    }
    std::vector<unsigned> file_of_strip(n);  // strip index -> file track
    for (unsigned k = 0; k < n; ++k) file_of_strip[strip_of[k]] = k;
    // The strips, in strip order: each file track's height is its strip's
    // coded height, and StripLayout::make gives the origins the live
    // joiner uses. The overlap is inferred from the coded heights
    // (dvr::combine_overlap): it is 16 at the default Strip Overlap but
    // 8 in the MILD/STRONG profiles, and recordings made before the
    // comment named the coded heights carry no other record of it.
    std::vector<unsigned> coded_by_strip(n), visible_by_strip(n);
    for (unsigned k = 0; k < n; ++k) {
        coded_by_strip[strip_of[k]] = source.track(k).height;
        visible_by_strip[strip_of[k]] = source.track(k).height;
        if (have_info && !info.coded.empty())
            require(info.coded[k] == source.track(k).height,
                    "Strip track coded height does not match the recording");
    }
    unsigned picture_height = 0;
    const int ov = dvr::combine_overlap(coded_by_strip, source.width, &picture_height);
    if (ov < 0) {
        std::string coded;
        for (unsigned s = 0; s < n; ++s) coded += (s ? "/" : "") + std::to_string(coded_by_strip[s]);
        throw std::runtime_error("Strip tracks do not make a whole picture (coded " + coded +
                                 " at width " + std::to_string(source.width) + ")");
    }
    hal::StripLayout layout;
    require(hal::StripLayout::make(int(n), ov, source.width, visible_by_strip.data(), coded_by_strip.data(),
                                   &layout) &&
                layout.h == picture_height,
            "Strip tracks do not make a whole picture");
    const unsigned width = source.width, height = layout.h;
    // Streaming plan (O(tracks) state): no stamps/plan vectors.
    unsigned counts[4]{};
    size_t total_est = 0;
    uint64_t first_stamp = ~uint64_t(0), last_stamp = 0;
    unsigned max_sample = 0;
    for (unsigned k = 0; k < n; ++k) {
        counts[k] = source.track(k).count;
        total_est = std::max(total_est, size_t(counts[k]));
        first_stamp = std::min(first_stamp, start_us[k] + source.timestamp_us(k, 0));
        last_stamp = std::max(last_stamp, start_us[k] + source.timestamp_us(k, counts[k] - 1));
        max_sample = std::max(max_sample, source.max_sample_bytes(k));
    }
    require(total_est > 0, "Strip recording has no pictures");
    const unsigned fps = std::clamp<unsigned>(
        total_est > 1 && last_stamp > first_stamp
            ? std::lround(double(total_est - 1) * 1000000 / (last_stamp - first_stamp))
            : 60, 1, 120);
    const unsigned coded = (height + 15) & ~15u;
    // Allocation budget, logged before decoders allocate. Capture pool
    // minimum and encoder references are driver truth (logged by v4l2
    // lines); model assumes 4 capture buffers/strip + 9 MB encoder.
    // Fed packet = sample Annex-B expansion + prepended params on IDR:
    // size with headroom or keyframes silently drop (audit blocker).
    const unsigned packet_bytes = std::clamp(max_sample + max_sample / 8 + 131072, 262144u, 1572864u);
    size_t capture_est = 0;
    for (unsigned s2 = 0; s2 < n; ++s2)
        capture_est += size_t(width) * coded_by_strip[s2] * 3 / 2 * 4;
    const size_t output_est = size_t(width) * coded * 3 / 2;
    const size_t model = size_t(n) * packet_bytes + capture_est + output_est + 9 * 1024 * 1024;
    const uint64_t cma_free = meminfo_kb("CmaFree:") * 1024;
    fprintf(stderr,
            "combine budget: tracks=%u pics~%zu max_sample=%u packet=%u input=%zu capture_est=%zu "
            "output=%zu model=%zu cma_free=%llu cma_total=%llu rss_kb=%llu\n",
            n, total_est, max_sample, packet_bytes, size_t(n) * packet_bytes, capture_est,
            output_est, model, (unsigned long long)cma_free,
            (unsigned long long)(meminfo_kb("CmaTotal:") * 1024),
            (unsigned long long)rss_kb());
    auto make_planner = [&] {
        return dvr::CombinePlanner(n, counts, [&](unsigned k, unsigned i) {
            return start_us[k] + source.timestamp_us(k, i);
        });
    };
    const auto started = std::chrono::steady_clock::now();
    size_t emitted = 0, skipped = 0;
    uint64_t queue_drops = 0;
    bool sequential = !cma_free || cma_free < model;  // run97: CmaFree=0 exhausted/parse-miss, never parallel
    if (sequential) {
        // Sequential fallback: one decoder at a time into a joined-raw
        // temp file, then encode. Bounded by one capture pool; slower
        // and needs SD space, but combine existence does not depend on
        // fitting 4 decoder pools + encoder in CMA at once.
        fprintf(stderr, "combine: CMA free below model, sequential-strip fallback\n");
        size_t total = 0;
        { auto pl = make_planner(); dvr::CombinePicture pic; while (pl.next(pic)) ++total; }
        const size_t frame_bytes = size_t(width) * coded * 3 / 2;
        const std::string raw_path = std::string(argv[3]) + ".rawtmp";
        struct RawGuard { std::string p; ~RawGuard() { unlink(p.c_str()); } } guard{raw_path};
        struct statvfs vfs{};
        require(!statvfs(std::filesystem::path(raw_path).parent_path().c_str(), &vfs) &&
                    uint64_t(vfs.f_bavail) * vfs.f_frsize > uint64_t(total) * frame_bytes,
                "Combine needs more free space for sequential fallback (or combine on PC)");
        FILE *raw = fopen(raw_path.c_str(), "w+b");
        require(raw, "Combine cannot create sequential temp file");
        std::vector<uint8_t> ready(total, 0);
        std::vector<uint8_t> strip_ready(total, 0);
        dvr::ExportSource::Sample sample;
        for (unsigned s2 = 0; s2 < n; ++s2) {
            const unsigned k = file_of_strip[s2];
            std::fill(strip_ready.begin(), strip_ready.end(), 0);
            auto dec = std::make_unique<CombineDecode>(argv[4], packet_bytes);
            for (auto &par : source.track(k).parameters)
                dec->decoder.feed_packet_to_decoder(const_cast<uint8_t*>(par.data()), par.size(), 0, 0, (par[4] >> 1) & 63, 0, 0);
            std::shared_ptr<DecodedUnit> held;
            unsigned stalls = 0;
            auto pl = make_planner();
            dvr::CombinePicture pic;
            size_t pi = 0;
            for (; pl.next(pic); ++pi) {
                require(!canceled, "Combine canceled");
                const int idx = pic.sample[k];
                if (idx >= 0) {
                    source.track_sample_into(k, unsigned(idx), sample);
                    const uint64_t qb = dec->sink->queued.load();
                    dec->decoder.feed_packet_to_decoder(sample.bytes.data(), sample.bytes.size(),
                                                        sample.us, 0, sample.nal, 0, 0, sample.key);
                    if (dec->decoder.keyframe_in()) {
                        auto f = dec->sink->take_at(dec->decoder, sample.us, std::chrono::seconds(1));
                        if (f) { held = f; stalls = 0; }
                        else if (dec->sink->queued.load() > qb) stalls = 0;
                        else if (++stalls >= 30)
                            throw std::runtime_error("Combine decoder stalled on strip " + std::to_string(k));
                    }
                }
                if (!held) continue;
                strip_ready[pi] = 1;
                const unsigned origin = layout.origin[s2], h = coded_by_strip[s2];
                for (unsigned r = 0; r < h; ++r) {
                    fseeko(raw, off_t(pi * frame_bytes + size_t(origin + r) * width), SEEK_SET);
                    require(fwrite(held->data[0] + size_t(r) * held->linesize[0], 1, width, raw) == width,
                            "Combine sequential temp write failed");
                }
                for (unsigned plane = 1; plane < 3; ++plane) {
                    const size_t base = plane == 1 ? size_t(width) * coded : size_t(width) * coded * 5 / 4;
                    for (unsigned r = 0; r < h / 2; ++r) {
                        fseeko(raw, off_t(pi * frame_bytes + base + size_t(origin / 2 + r) * (width / 2)), SEEK_SET);
                        require(fwrite(held->data[plane] + size_t(r) * held->linesize[plane], 1, width / 2, raw) == width / 2,
                                "Combine sequential temp write failed");
                    }
                }
                if (pi % 60 == 0)
                    printf("EXPORT PROGRESS %d\n", int(std::min<size_t>(99, (s2 * total + pi) * 80 / (size_t(n) * total))));
            }
            queue_drops += dec->sink->dropped_queue.load();
            dec.reset();
            for (size_t i = 0; i < total; ++i) ready[i] = (s2 == 0 ? strip_ready[i] : (ready[i] && strip_ready[i]));
        }
        hal::DmaSurface output(width, coded * 3 / 2, 8);
        auto destination = output.yuv(width, height, coded);
        dvr::AscentExportWriter encoder;
        encoder.init(argv[5], argv[3], width, height, fps);
        std::vector<uint8_t> frame(frame_bytes);
        auto pl = make_planner();
        dvr::CombinePicture pic;
        size_t pi = 0;
        uint64_t base_us = 0;
        for (; pl.next(pic); ++pi) {
            require(!canceled, "Combine canceled");
            if (!ready[pi]) { ++skipped; continue; }
            if (!emitted) base_us = pic.us;
            fseeko(raw, off_t(pi * frame_bytes), SEEK_SET);
            require(fread(frame.data(), 1, frame_bytes, raw) == frame_bytes, "Combine sequential temp read failed");
            output.sync(DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE);
            for (unsigned r = 0; r < coded; ++r)
                memcpy(output.data + size_t(r) * output.stride, frame.data() + size_t(r) * width, width);
            for (unsigned plane = 1; plane < 3; ++plane) {
                const size_t src = plane == 1 ? size_t(width) * coded : size_t(width) * coded * 5 / 4;
                const size_t dst = plane == 1 ? size_t(output.stride) * coded : size_t(output.stride) * coded * 5 / 4;
                for (unsigned r = 0; r < coded / 2; ++r)
                    memcpy(output.data + dst + size_t(r) * (output.stride / 2),
                           frame.data() + src + size_t(r) * (width / 2), width / 2);
            }
            output.sync(DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE);
            encoder.frame(destination, output.bytes, pic.us - base_us, pic.ticks);
            ++emitted;
            if (pi % 60 == 0)
                printf("EXPORT PROGRESS %d\n", int(80 + std::min<size_t>(19, pi * 20 / total)));
        }
        fclose(raw);
        require(emitted > 0, "Strip recording produced no whole picture");
        encoder.finish();
    } else {
        hal::DmaSurface output(width, coded * 3 / 2, 8);
        auto destination = output.yuv(width, height, coded);
        output.sync(DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE);
        memset(output.data, 0, output.bytes);
        output.sync(DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE);
        dvr::AscentExportWriter encoder;
        encoder.init(argv[5], argv[3], width, height, fps);
        std::array<std::unique_ptr<CombineDecode>, 4> decoders;
        for (unsigned k = 0; k < n; ++k) {
            decoders[k] = std::make_unique<CombineDecode>(argv[4], packet_bytes);
            for (auto &par : source.track(k).parameters)
                decoders[k]->decoder.feed_packet_to_decoder(const_cast<uint8_t*>(par.data()), par.size(), 0, 0, (par[4] >> 1) & 63, 0, 0);
        }
        std::array<std::shared_ptr<DecodedUnit>, 4> held;
        std::array<unsigned, 4> stalls{};
        std::array<dvr::ExportSource::Sample, 4> samples;
        auto planner = make_planner();
        dvr::CombinePicture pic;
        size_t pi = 0;
        uint64_t base_us = 0;
        int percent = -1;
        auto reported = started;
        for (; planner.next(pic); ++pi) {
            require(!canceled, "Combine canceled");
            std::array<std::shared_ptr<DecodedUnit>, 4> frames;
            bool ready = true;
            for (unsigned k = 0; k < n; ++k) {
                const int idx = pic.sample[k];
                if (idx < 0) {
                    frames[k] = held[k];
                } else {
                    auto &sample = samples[k];
                    source.track_sample_into(k, unsigned(idx), sample);
                    auto &dec = decoders[k]->decoder;
                    auto &sink = decoders[k]->sink;
                    const uint64_t queued_before = sink->queued.load();
                    dec.feed_packet_to_decoder(sample.bytes.data(), sample.bytes.size(), sample.us, 0,
                                               sample.nal, 0, 0, sample.key);
                    if (!dec.keyframe_in()) {
                        frames[k] = held[k];
                    } else {
                        auto f = sink->take_at(dec, sample.us, std::chrono::seconds(1));
                        if (f) { held[k] = f; stalls[k] = 0; frames[k] = f; }
                        else if (sink->queued.load() > queued_before) { stalls[k] = 0; frames[k] = held[k]; }
                        else if (++stalls[k] >= 30)
                            throw std::runtime_error("Combine decoder stalled on strip " + std::to_string(k));
                        else frames[k] = held[k];
                    }
                }
                if (!frames[k]) ready = false;
            }
            if (!ready) { ++skipped; continue; }
            for (unsigned k = 0; k < n; ++k)
                require(frames[k]->width == width && frames[k]->height == coded_by_strip[strip_of[k]] &&
                            frames[k]->data[0] && frames[k]->data[1] && frames[k]->data[2] &&
                            frames[k]->linesize[0] >= int(width) && frames[k]->linesize[1] >= int(width / 2) &&
                            frames[k]->linesize[2] >= int(width / 2),
                        "Combine decoder picture mismatch");
            std::array<std::shared_ptr<DecodedUnit>, 4> ordered;
            for (unsigned s2 = 0; s2 < n; ++s2) ordered[s2] = frames[file_of_strip[s2]];
            join_strips(ordered, n, layout, coded_by_strip, output, coded);
            if (!emitted) base_us = pic.us;
            encoder.frame(destination, output.bytes, pic.us - base_us, pic.ticks);
            ++emitted;
            const int progress = int(std::min<size_t>(99, (pi + 1) * 100 / total_est));
            if (progress != percent || std::chrono::steady_clock::now() - reported >= std::chrono::seconds(1)) {
                reported = std::chrono::steady_clock::now();
                percent = progress;
                printf("EXPORT PROGRESS %d\n", percent);
            }
        }
        for (unsigned k = 0; k < n; ++k) queue_drops += decoders[k]->sink->dropped_queue.load();
        require(emitted > 0, "Strip recording produced no whole picture");
        require(!canceled, "Combine canceled");
        encoder.finish();
    }
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    fprintf(stderr, "combine: %zu frames (%zu skipped, held strip, queue_drops=%llu, sequential=%d) %.3fs %.2ffps rss_kb=%llu cma_free=%llu\n",
            emitted, skipped, (unsigned long long)queue_drops, int(sequential), seconds,
            emitted / seconds, (unsigned long long)rss_kb(),
            (unsigned long long)(meminfo_kb("CmaFree:") * 1024));
    puts("EXPORT DONE");
}
// The HUD of the last sample shown: decoded again only when its bytes change
// (samples last many frames).
struct HudCache {
    std::shared_ptr<const media::TimedTelemetry> sample;
    std::vector<uint8_t> bytes;
    std::shared_ptr<const HudData> data;
};
void hud_sample(Model &m, HudCache &cache, std::shared_ptr<const media::TimedTelemetry> s, uint64_t us) {
    auto &b = m.backend;
    b.playback_position_us = us;
    b.playback_hud.reset();
    b.playback_osd_fresh = false;
    b.playback_dx = b.playback_dy = b.playback_bank = 0;
    b.playback_warning = 0;
    b.playback_clock.clear();
    // A snapshot that failed while recording is stored empty (ascent_main):
    // the last good one stays on screen while it is fresh enough.
    if (s && s->sample.hud.empty())
        s = cache.sample;
    if (!s || us < s->us || us - s->us > 2500000)
        return;
    const auto &sample = s->sample;
    if (s != cache.sample) {
        cache.sample = s;
        if (sample.hud != cache.bytes) {
            cache.data = std::make_shared<HudData>(hud_ipc::decode_data(sample.hud));
            cache.bytes = sample.hud;
        }
    }
    b.playback_hud = cache.data;
    b.playback_grid = sample.grid;
    auto get = [&](const char *key) {
        const auto i = sample.values.find(key);
        return i == sample.values.end() ? 0. : i->second;
    };
    b.playback_osd_fresh = get("osd.fresh") != 0;
    b.playback_dx = std::clamp(get("motion.dx"), -1., 1.);
    b.playback_dy = std::clamp(get("motion.dy"), -1., 1.);
    b.playback_bank = std::clamp(get("motion.bank_rad"), -1., 1.);
    b.playback_warning = int(std::clamp(get("link.warning"), 0., 2.));
    const auto clock = sample.text.find("clock");
    if (clock != sample.text.end())
        b.playback_clock = clock->second;
}
void run(int argc, char **argv) {
    require(argc == 8, "Usage: kestrel-export INPUT OUTPUT.part ASSETS PREFERENCES DECODER ENCODER STYLE");
    dvr::ExportSource source(argv[1]);
    require((source.width == 1920 && source.height == 1080) || (source.width == 1280 && source.height == 720),
            "Export supports 720p and 1080p recordings");
    dvr::TelemetryReader telemetry(argv[1]);
    require(telemetry.available(), "Recorded HUD data is missing or invalid");
    const auto profile =
        std::filesystem::path(argv[3]) / (std::to_string(source.width) + "x" + std::to_string(source.height));
    require(std::filesystem::is_directory(profile), "Export UI assets unavailable for recording dimensions");
    // Initialize render objects before starting the decoder thread: LVGL belongs
    // exclusively to this thread. The UI process uses a separate LVGL instance.
    Display display(source.width, source.height, "");
    Model model;
    if (std::string(argv[4]) != "-")
        model.set_preferences(load_preferences(argv[4]));
    model.show_hud = true;
    model.scene = SceneMode::GalleryPlayback;
    model.playback_controls_visible = false;
    model.backend.media.playing = true;
    model.backend.playback_busy = true;
    model.hud_style = argv[7];
    Controller controller(model);
    InlineHud hud(source.width, source.height, profile.string(),
                  model.hud_style == "vector" ? HudStyle::Vector : HudStyle::Canopy);
    View view(controller, source.width, source.height, profile.string(), &hud);
    const unsigned coded = (source.height + 15) & ~15u;
    hal::Ge2dCompositor compositor;
    hal::DmaSurface output(source.width, coded * 3 / 2, 8), overlay(source.width, source.height, 32);
    auto destination = output.yuv(source.width, source.height, coded);
    hal::Ge2dOverlay panel;
    panel.image.width = source.width;
    panel.image.height = source.height;
    panel.image.fd[0] = overlay.fd;
    panel.image.stride[0] = overlay.stride;
    panel.image.format = AR_GE2D_ARGB8888;
    // Padding is initialized once; neither composition nor CPU copies video.
    output.sync(DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE);
    memset(output.data, 0, output.bytes);
    output.sync(DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE);
    dvr::AscentExportWriter encoder;
    require(source.duration_us > 0, "Invalid recording duration");
    unsigned fps =
        std::clamp<unsigned>(std::lround(double(source.count) * 1000000 / source.duration_us), 1, 120);
    encoder.init(argv[6], argv[2], source.width, source.height, fps);
    Decode decode(argv[5]);
    for (auto &p : source.parameters)
        decode.decoder.feed_packet_to_decoder(p.data(), p.size(), 0, 0, (p[4] >> 1) & 63, 0, 0);
    HudCache hud_cache;
    bool had_hud = false;
    int percent = -1;
    uint64_t presented = ~uint64_t(0);
    const auto started = std::chrono::steady_clock::now();
    auto reported = started;
    for (unsigned i = 0; i < source.count; ++i) {
        require(!canceled, "Export canceled");
        auto sample = source.sample(i);
        decode.decoder.feed_packet_to_decoder(sample.bytes.data(), sample.bytes.size(), sample.us, 0,
                                              sample.nal, 0, 0, sample.key);
        auto frame = decode.sink->take(decode.decoder);
        require(frame->pts == sample.us && frame->width == source.width && frame->height == source.height &&
                    frame->has_prime_fd,
                "Export decoder picture/timestamp mismatch");
        auto recorded = telemetry.at(sample.us);
        require(telemetry.error().empty(), "Recorded HUD data is damaged");
        hud_sample(model, hud_cache, recorded, sample.us);
        had_hud |= bool(model.backend.playback_hud);
        video_ms = 1000 + sample.us / 1000;
        view.update(1000000 + sample.us);
        lv_timer_handler();
        lv_refr_now(display.lv_display());
        if (presented != display.presentations) {
            // Only CPU-rendered UI pixels are copied, and only where LVGL
            // drew (the first frame is all of it). Video stays in DMA-BUFs.
            const auto damage = display.take_damage();
            overlay.sync(DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE);
            for (const auto &d : damage)
                for (int y = d.y; y < d.y + d.height; ++y)
                    memcpy(overlay.data + size_t(y) * overlay.stride + size_t(d.x) * 4,
                           display.pixels().data() + size_t(y) * source.width + d.x, size_t(d.width) * 4);
            overlay.sync(DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE);
            presented = display.presentations;
        }
        ar_ge2d_image input{};
        input.width = source.width;
        input.height = source.height;
        input.format = AR_GE2D_YUV420;
        for (int p = 0; p < 3; ++p) {
            input.fd[p] = frame->prime_fd;
            input.stride[p] = frame->pitches[p];
            input.offset[p] = frame->offsets[p];
        }
        compositor.compose(input, destination, {panel});
        frame.reset(); // decoder may reuse only after GE2D completes
        encoder.frame(destination, output.bytes, sample.us, sample.ticks);
        const int progress = uint64_t(i + 1) * 100 / source.count;
        if (progress != percent || std::chrono::steady_clock::now() - reported >= std::chrono::seconds(1)) {
            reported = std::chrono::steady_clock::now();
            percent = progress;
            printf("EXPORT PROGRESS %d\n", std::min(99, percent));
        }
    }
    require(had_hud, "Recording contains no usable HUD snapshots");
    require(!canceled, "Export canceled");
    encoder.finish();
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    fprintf(stderr, "export: %u frames %.3fs %.2ffps; DMA decode/composition/encode; CPU video copies=0\n",
            source.count, seconds, source.count / seconds);
    puts("EXPORT DONE");
}
} // namespace
int main(int argc, char **argv) {
    // Dies with kestrel-gnd's export thread: an orphan would keep GE2D (one
    // opener at a time) and a decoder instance. Its partial file is removed
    // by the next ExportJob.
    const pid_t parent = getppid();
    if (prctl(PR_SET_PDEATHSIG, SIGKILL) || getppid() != parent)
        return 1;
    setpriority(PRIO_PROCESS, 0, 10);
    setvbuf(stdout, nullptr, _IOLBF, 0);
    signal(SIGTERM, signal_stop);
    signal(SIGINT, signal_stop);
    // Combine has no HUD: it never touches LVGL (which the live receiver
    // owns while the goggles run) - it decodes, joins and encodes.
    if (argc >= 2 && std::string(argv[1]) == "--combine") {
        try {
            run_combine(argc, argv);
        } catch (const std::exception &e) {
            printf("EXPORT ERROR %s\n", e.what());
            return 1;
        }
        return 0;
    }
    lv_init();
    lv_tick_set_cb([] { return video_ms; });
    int result = 0;
    try {
        run(argc, argv);
    } catch (const std::exception &e) {
        printf("EXPORT ERROR %s\n", e.what());
        result = 1;
    }
    lv_deinit();
    return result;
}
