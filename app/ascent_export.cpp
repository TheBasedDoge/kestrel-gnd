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
#include <filesystem>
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
    std::atomic<uint64_t> queued{0};
    void queue_frame(std::shared_ptr<DecodedUnit> f) override {
        std::lock_guard<std::mutex> lock(mutex);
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
    explicit CombineDecode(const char *device)
        : decoder(VideoCodec::H265, device, sink, &stop, true), thread([&] { decoder.run_frame(); }) {}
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
void join_strips(const std::vector<std::shared_ptr<DecodedUnit>> &frames,
                 const hal::StripLayout &layout, const std::vector<unsigned> &coded_by_strip,
                 hal::DmaSurface &output, unsigned coded) {
    const uint32_t stride = output.stride;
    output.sync(DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE);
    for (size_t s = 0; s < frames.size(); ++s) {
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
    // Absolute capture times per track, then the pairing plan.
    std::vector<std::vector<uint64_t>> stamps(n);
    for (unsigned k = 0; k < n; ++k) {
        auto rel = source.timestamps_us(k);
        stamps[k].reserve(rel.size());
        for (uint64_t t : rel) stamps[k].push_back(start_us[k] + t);
    }
    const auto plan = dvr::combine_plan(stamps);
    require(!plan.empty(), "Strip recording has no pictures");
    // The output's frame rate comes from the plan's span, not one track's
    // duration (a strip that held a picture across a gap inflates its track).
    const unsigned fps = std::clamp<unsigned>(
        plan.size() > 1
            ? std::lround(double(plan.size() - 1) * 1000000 / (plan.back().us - plan[0].us))
            : std::lround(double(source.track(0).count) * 1000000 / source.track(0).duration_us),
        1, 120);
    const unsigned coded = (height + 15) & ~15u;
    hal::DmaSurface output(width, coded * 3 / 2, 8);
    auto destination = output.yuv(width, height, coded);
    // Padding is initialized once; the join writes every row of the picture.
    output.sync(DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE);
    memset(output.data, 0, output.bytes);
    output.sync(DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE);
    dvr::AscentExportWriter encoder;
    encoder.init(argv[5], argv[3], width, height, fps);
    std::vector<std::unique_ptr<CombineDecode>> decoders;
    for (unsigned k = 0; k < n; ++k) {
        auto d = std::make_unique<CombineDecode>(argv[4]);
        // By value: the decoder takes a mutable pointer and copies the sets.
        for (auto p : source.track(k).parameters)
            d->decoder.feed_packet_to_decoder(p.data(), p.size(), 0, 0, (p[4] >> 1) & 63, 0, 0);
        decoders.push_back(std::move(d));
    }
    // A strip's last decoded picture, held while it has none for this
    // picture (a dropped strip, or a decoder still waiting for its first
    // keyframe). Holding it pins its capture buffer until it is replaced.
    std::vector<std::shared_ptr<DecodedUnit>> held(n);
    // A decoder that took a packet but produced nothing for 30 pictures in a
    // row is wedged, not waiting for a keyframe (that case never waits: the
    // packet is dropped and keyframe_in() stays false). Fail instead of
    // grinding through the file a second at a time.
    std::vector<unsigned> stalls(n, 0);
    size_t emitted = 0, skipped = 0;
    int percent = -1;
    const auto started = std::chrono::steady_clock::now();
    auto reported = started;
    for (size_t pi = 0; pi < plan.size(); ++pi) {
        require(!canceled, "Combine canceled");
        const auto &pic = plan[pi];
        std::vector<std::shared_ptr<DecodedUnit>> frames(n);
        bool ready = true;
        for (unsigned k = 0; k < n; ++k) {
            const int idx = pic.sample[k];
            if (idx < 0) {
                frames[k] = held[k];  // hold the strip's previous picture
            } else {
                auto sample = source.track_sample(k, unsigned(idx));
                auto &dec = decoders[k]->decoder;
                auto &sink = decoders[k]->sink;
                const uint64_t queued_before = sink->queued.load();
                dec.feed_packet_to_decoder(sample.bytes.data(), sample.bytes.size(), sample.us, 0,
                                           sample.nal, 0, 0, sample.key);
                if (!dec.keyframe_in()) {
                    // Dropped before the first keyframe (or while the decoder
                    // waits for one after a corrupt picture): this strip has
                    // nothing for this picture yet; hold, or skip if none.
                    frames[k] = held[k];
                } else {
                    auto f = sink->take_at(dec, sample.us, std::chrono::seconds(1));
                    if (f) {
                        held[k] = f;
                        stalls[k] = 0;
                        frames[k] = f;
                    } else if (sink->queued.load() > queued_before) {
                        // The decoder produced, just not this picture (it skipped a
                        // corrupt one): alive, not stalled. Hold the previous.
                        stalls[k] = 0;
                        frames[k] = held[k];
                    } else if (++stalls[k] >= 30) {
                        throw std::runtime_error("Combine decoder stalled on strip " + std::to_string(k));
                    } else {
                        frames[k] = held[k];
                    }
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
        std::vector<std::shared_ptr<DecodedUnit>> ordered(n);
        for (unsigned s = 0; s < n; ++s) ordered[s] = frames[file_of_strip[s]];
        join_strips(ordered, layout, coded_by_strip, output, coded);
        // Relative to the first picture out, as export's sample times are:
        // the output file's timeline starts at 0.
        encoder.frame(destination, output.bytes, pic.us - plan[0].us, pic.ticks);
        ++emitted;
        const int progress = int((pi + 1) * 100 / plan.size());
        if (progress != percent || std::chrono::steady_clock::now() - reported >= std::chrono::seconds(1)) {
            reported = std::chrono::steady_clock::now();
            percent = progress;
            printf("EXPORT PROGRESS %d\n", std::min(99, percent));
        }
    }
    require(emitted > 0, "Strip recording produced no whole picture");
    require(!canceled, "Combine canceled");
    encoder.finish();
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    fprintf(stderr, "combine: %zu frames (%zu skipped, held strip) %.3fs %.2ffps; decode/join/encode on CPU rows\n",
            emitted, skipped, seconds, emitted / seconds);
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
