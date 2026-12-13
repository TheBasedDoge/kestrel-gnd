#include "dvr/buffer_recorder.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <stdexcept>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <unistd.h>
#include <utility>
#include <vector>

#include "dvr/ascent_export_writer.hpp"
#include "dvr/buffer_stats.hpp"
#include "dvr/writer.hpp"
#include "hal/artosyn/dma_surface.hpp"
#include "hal/artosyn/ge2d_compositor.hpp"

namespace dvr {
namespace {

uint64_t now_us() {
    using namespace std::chrono;
    return uint64_t(duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count());
}

// The probe's fixed geometry: the goggle's 1080p60 picture. A different
// video size is a clean REC-start error, not a silent rescale - the
// ring and encoder are allocated before the first picture, so their
// size cannot wait to learn it.
constexpr unsigned kWidth = 1920, kHeight = 1080, kFps = 60;
constexpr unsigned kCodedHeight = (kHeight + 15) & ~15u;  // 1088, the export's
constexpr int kBitrate = 25000000;  // ~25 Mbit/s: DVR quality, not export's 8
constexpr size_t kRing = 1;         // synchronous encode: spare surfaces were unusable CMA (adversarial DVR)
// DRM_FORMAT_YUV420 ('YU12') without the backend header (layers rule:
// dvr/ names no DRM header; the screen compares the same value).
constexpr uint32_t kYuv420Fourcc =
    uint32_t('Y') | uint32_t('U') << 8 | uint32_t('1') << 16 | uint32_t('2') << 24;

}  // namespace

BufferRecorder::BufferRecorder(std::string directory,
                               std::function<std::string()> find_encoder)
    : directory_(std::move(directory)), find_encoder_(std::move(find_encoder)),
      worker_([this] { run(); }) {}

BufferRecorder::~BufferRecorder() {
    stop();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        shutdown_ = true;
    }
    wake_.notify_one();
    worker_.join();
}

BufferRecorder::State BufferRecorder::state() const {
    std::lock_guard<std::mutex> lock(mutex_);
    State s = state_;
    s.dropped = dropped_.load();
    return s;
}

void BufferRecorder::set_error(const std::string& error) {
    std::lock_guard<std::mutex> lock(mutex_);
    state_.error = error;
}

void BufferRecorder::toggle() {
    std::lock_guard<std::mutex> lock(mutex_);
    Item item;
    if (requested_.load()) {
        requested_.store(false);
        accepting_.store(false);
        // Finishing from the ask, not from the drain: export/playback
        // guards read it, and the encoder/GE2D are still held until
        // the worker finalizes.
        if (state_.recording) state_.finishing = true;
        item.kind = Item::Stop;
    } else {
        requested_.store(true);
        state_.error.clear();
        state_.frames = 0;
        dropped_.store(0);
        item.kind = Item::Start;
    }
    queue_.push_back(std::move(item));
    wake_.notify_one();
}

void BufferRecorder::stop() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!requested_.exchange(false)) return;
    accepting_.store(false);
    if (state_.recording) state_.finishing = true;
    Item item;
    item.kind = Item::Stop;
    queue_.push_back(std::move(item));
    wake_.notify_one();
}

void BufferRecorder::offer(std::shared_ptr<DecodedUnit> frame) {
    // The fast path when BUFFER is not recording: one atomic read, no
    // lock, on the decoder thread's way to the screen.
    if (!accepting_.load(std::memory_order_relaxed)) return;
    if (!frame || frame->early || !frame->has_prime_fd || frame->prime_fd < 0 ||
        frame->drm_pixel_format != kYuv420Fourcc || frame->width != kWidth ||
        frame->height != kHeight) {
        dropped_.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!buffer_probe::queue_accepts(accepting_.load(std::memory_order_relaxed),
                                         queued_frames_, kQueueCap)) {
            dropped_.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        Item item;
        item.kind = Item::Frame;
        item.frame = std::move(frame);
        queue_.push_back(std::move(item));
        ++queued_frames_;
    }
    wake_.notify_one();
}

void BufferRecorder::run() {
    pthread_setname_np(pthread_self(), "dvr_buffer");
    // Ordinary scheduling at nice 10, set here rather than inherited:
    // this thread must stay below radio/screen/strips whatever thread
    // REC was pressed on. Failure is logged, not fatal.
    sched_param sp{};
    if (pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp) != 0 ||
        setpriority(PRIO_PROCESS, 0, 10) != 0)
        printf("DVR buffer: could not take low priority (%s) - it may contend\n",
               strerror(errno));

    // One recording's hardware, made at Start and freed at Stop so an
    // idle BUFFER mode holds no CMA, no GE2D opener and no encoder.
    std::unique_ptr<hal::Ge2dCompositor> ge2d;
    std::vector<std::unique_ptr<hal::DmaSurface>> ring;
    std::unique_ptr<AscentExportWriter> encoder;
    std::string file;
    size_t ring_next = 0;
    uint64_t prev_pts = 0, submitted = 0, invalid = 0;
    uint64_t started_us = 0, logged_us = 0;
    buffer_probe::Durations copy_us, encode_us;

    auto log_stats = [&](const char* when) {
        const uint64_t now = now_us();
        const double secs = started_us && now > started_us ? (now - started_us) / 1e6 : 0;
        printf("dvr-buffer: %s frames=%u submitted=%llu dropped=%llu invalid=%llu "
               "copy_us p50=%u p95=%u max=%u enc_us p50=%u p95=%u max=%u "
               "enc_fps=%.1f bytes=%zu file=%s\n",
               when, encoder ? encoder->frames : 0,
               (unsigned long long)submitted,
               (unsigned long long)dropped_.load(),
               (unsigned long long)invalid, copy_us.p50(), copy_us.p95(), copy_us.max(),
               encode_us.p50(), encode_us.p95(), encode_us.max(),
               secs > 0 && encoder ? encoder->frames / secs : 0.0,
               encoder ? encoder->bytes : size_t(0), file.c_str());
        fflush(stdout);
    };

    // Finalize and free one recording. Never throws: a failure here is
    // the recording's error, already (or now) in the state.
    auto finish = [&](bool keep_error) {
        accepting_.store(false);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            state_.recording = false;
            state_.finishing = encoder != nullptr;
        }
        unsigned frames = 0;
        if (encoder) {
            try {
                encoder->finish();
            } catch (const std::exception& e) {
                if (!keep_error) set_error(std::string("BUFFER DVR: ") + e.what());
                printf("dvr-buffer: finalize failed: %s\n", e.what());
            }
            frames = encoder->frames;
        }
        log_stats("stop");
        encoder.reset();
        ring.clear();
        ge2d.reset();
        const bool empty = frames == 0 && !file.empty();
        if (empty) unlink(file.c_str());
        {
            std::lock_guard<std::mutex> lock(mutex_);
            state_.frames = frames;
            state_.finishing = false;
            if (empty) state_.file.clear();
        }
        printf("DVR: buffer recording %s %s - %u pictures, %llu dropped\n",
               file.c_str(), empty ? "removed (empty)" : "closed", frames,
               (unsigned long long)dropped_.load());
        fflush(stdout);
        file.clear();
        prev_pts = 0;
        submitted = 0;
        invalid = 0;
        started_us = 0;
    };

    for (;;) {
        Item item;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            wake_.wait(lock, [&] { return shutdown_ || !queue_.empty(); });
            if (queue_.empty()) break;  // shutdown
            item = std::move(queue_.front());
            queue_.pop_front();
            if (item.kind == Item::Frame && queued_frames_) --queued_frames_;
        }
        try {
            if (item.kind == Item::Start) {
                if (encoder) finish(false);  // a start over a live one: close it first
                copy_us.clear();
                encode_us.clear();
                ring_next = 0;
                // HUD first, before allocating anything: refused clean,
                // never silently video-only (see the header).
                if (hud_.load())
                    throw std::runtime_error(
                        "BUFFER HUD is not wired yet (no UI DMA-BUF exposed) - "
                        "turn DVR > Buffer HUD off to record video only");
                if (directory_.empty())
                    throw std::runtime_error("No recording folder configured");
                purge_oldest_recordings(directory_, kDvrMinFreeBytes);
                struct statvfs space {};
                if (statvfs(directory_.c_str(), &space))
                    throw std::runtime_error(std::string("Recording folder: ") +
                                             strerror(errno));
                if (uint64_t(space.f_bavail) * space.f_frsize < (64u << 20))
                    throw std::runtime_error("Less than 64 MiB recording space remains");
                const std::string node = find_encoder_ ? find_encoder_() : std::string();
                if (node.empty())
                    throw std::runtime_error(
                        "BUFFER DVR needs the HEVC encoder - none found");
                if (access("/dev/ar9311-ge2d", R_OK | W_OK) != 0)
                    throw std::runtime_error(
                        "BUFFER DVR needs GE2D (/dev/ar9311-ge2d) - unavailable");
                // Allocate everything now, on this thread: GE2D opener,
                // the ring (CMA - the allocation most likely to fail),
                // then the encoder and file.
                ge2d = std::make_unique<hal::Ge2dCompositor>();
                for (size_t i = 0; i < kRing; ++i) {
                    auto surface =
                        std::make_unique<hal::DmaSurface>(kWidth, kCodedHeight * 3 / 2, 8);
                    surface->sync(DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE);
                    memset(surface->data, 0, surface->bytes);
                    surface->sync(DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE);
                    ring.push_back(std::move(surface));
                }
                std::time_t wall = std::time(nullptr);
                std::tm tm {};
                localtime_r(&wall, &tm);
                char stamp[32];
                std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &tm);
                int fd = -1;
                for (int suffix = 0; suffix < 1000; ++suffix) {
                    file = directory_ + "/fpvOS_" + stamp +
                           (suffix ? "_" + std::to_string(suffix) : "") + ".mp4";
                    fd = open(file.c_str(), O_RDWR | O_CREAT | O_EXCL | O_CLOEXEC, 0644);
                    if (fd >= 0 || errno != EEXIST) break;
                }
                if (fd < 0) {
                    const std::string why = strerror(errno);
                    file.clear();
                    throw std::runtime_error("Create recording: " + why);
                }
                close(fd);  // the writer reopens it (O_TRUNC, no O_CREAT)
                encoder = std::make_unique<AscentExportWriter>();
                encoder->init(node.c_str(), file.c_str(), int(kWidth), int(kHeight),
                              kFps, kBitrate);
                if (encoder->mux)
                    MP4E_set_text_comment(
                        encoder->mux,
                        "kestrel buffer dvr: showing picture re-encoded on the "
                        "goggle, video only, strips and beam racing stayed on");
                started_us = logged_us = now_us();
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    state_.recording = true;
                    state_.finishing = false;
                    state_.file = file;
                    state_.frames = 0;
                }
                accepting_.store(true);
                printf("DVR: buffer recording to %s - showing picture re-encode, "
                       "strips and beam racing stay on (probe: copy/enc gates in "
                       "the dvr-buffer log lines)\n",
                       file.c_str());
                fflush(stdout);
                continue;
            }
            if (item.kind == Item::Stop) {
                // Queued pictures go with the stop: draining them would
                // encode showing slots already overwritten.
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    std::deque<Item> keep;
                    for (auto& queued : queue_)
                        if (queued.kind != Item::Frame) keep.push_back(std::move(queued));
                        else dropped_.fetch_add(1, std::memory_order_relaxed);
                    queue_ = std::move(keep);
                    queued_frames_ = 0;
                }
                if (encoder) finish(false);
                continue;
            }
            // A picture.
            if (!encoder || !ge2d || ring.empty()) {
                ++invalid;
                continue;
            }
            const DecodedUnit& frame = *item.frame;
            ar_ge2d_image input {};
            input.width = frame.width;
            input.height = frame.height;
            input.format = AR_GE2D_YUV420;
            for (int p = 0; p < 3; ++p) {
                input.fd[p] = frame.prime_fd;
                input.stride[p] = frame.pitches[p];
                input.offset[p] = frame.offsets[p];
            }
            hal::DmaSurface& surface = *ring[ring_next];
            const ar_ge2d_image output = surface.yuv(kWidth, kHeight, kCodedHeight);
            const uint64_t copy_begin = now_us();
            ge2d->compose(input, output, {});  // video only; HUD refused at start
            const uint64_t copy_end = now_us();
            copy_us.add(uint32_t(copy_end - copy_begin));
            // The showing slot may already be overwritten past this
            // point; the ring copy is the encoder's, stable until it
            // releases it. frame goes out of scope with the item.
            const uint64_t pts = frame.pts;
            item.frame.reset();
            ring_next = (ring_next + 1) % ring.size();
            const unsigned nominal = 90000 / kFps;
            const unsigned ticks =
                buffer_probe::ticks_for_delta(prev_pts, pts, nominal);
            prev_pts = pts;
            const uint64_t enc_begin = now_us();
            encoder->frame(output, surface.bytes, pts, ticks);
            encode_us.add(uint32_t(now_us() - enc_begin));
            ++submitted;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                state_.frames = encoder->frames;
            }
            if (copy_end - logged_us >= 5000000) {
                logged_us = copy_end;
                log_stats("run");
            }
        } catch (const std::exception& e) {
            // Clean failure: REC stops, the error is the menu's, the
            // display never hears about it beyond that.
            printf("dvr-buffer: %s - recording stopped\n", e.what());
            fflush(stdout);
            requested_.store(false);
            accepting_.store(false);
            set_error(std::string("BUFFER DVR: ") + e.what());
            if (encoder || ge2d || !ring.empty() || !file.empty())
                finish(true);
            else {
                std::lock_guard<std::mutex> lock(mutex_);
                state_.recording = false;
                state_.finishing = false;
            }
        }
    }
    if (encoder) finish(false);
}

}  // namespace dvr
