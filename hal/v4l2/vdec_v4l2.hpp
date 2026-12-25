#include <atomic>
#pragma once
#include "hal/vdec.hpp"
#include "base/video_codec.hpp"
#include <deque>
#include <array>
#include <string>
#include <vector>

// Stateful V4L2 decoder. Only run_frame() touches the device; the radio
// submits complete access units into a bounded queue and never waits for it.
class VdecV4l2 final : public Vdec {
  public:
    // Offline callers submit one picture at a time and can use smaller pools.
    VdecV4l2(VideoCodec codec, std::string device, std::shared_ptr<hal::FrameSink> sink, std::atomic<bool> *stop, bool offline = false, unsigned offline_packet_bytes = 2 * 1024 * 1024);
    ~VdecV4l2();
    void feed_packet_to_decoder(void *, int, int64_t, uint64_t, uint8_t, uint32_t, uint32_t,
                                bool = false) override;
    // Queued by reference while the pool has room to spare, else copied.
    void feed_picture(const bus::PictureRef &, int64_t, uint64_t, uint8_t, uint32_t, uint32_t) override;
    void run_frame() override;
    void cleanup() override;
    bool keyframe_in() const override { return ready_.load(); }
    uint64_t last_frame_us() const override { return last_frame_us_.load(); }
    uint64_t frames() const { return frames_.load(); }
    uint64_t dropped() const { return dropped_.load(); }
    uint64_t held() const { return held_.load(); }       // pictures queued by reference
    uint64_t copied() const { return copied_.load(); }   // pictures fed by reference but copied
    bool failed() const override { return failed_.load(); }
    // Resuming restamps what waited: a pause is not age (the stale rule).
    void pause_input(bool on) override;

  private:
    // What goes into one OUTPUT buffer: bytes (a keyframe's parameter sets,
    // then the picture where it was copied), then pic's picture where held.
    struct Packet {
        std::vector<uint8_t> bytes;
        bus::PictureRef pic;
        int64_t pts = 0;
        timing_stats timing{};
        size_t size() const { return bytes.size() + (pic ? pic->len : 0); }
    };
    void enqueue(const uint8_t *data, int len, const bus::PictureRef *pic, int64_t pts, uint64_t recv,
                 uint8_t nal, uint32_t enc, uint32_t proc, bool key);
    void decode();
    bool offline_;
    unsigned offline_packet_bytes_;
    VideoCodec codec_;
    std::string device_;
    std::shared_ptr<hal::FrameSink> sink_;
    std::atomic<bool> *stop_;
    bus::StdPiMutex mutex_;   // the radio thread (FIFO 40) queues, the decoder thread (20) takes
    std::deque<Packet> packets_;
    // Signalled for each packet queued: the decoder thread, waiting on its
    // device, takes a picture at once instead of at the next 5 ms poll.
    int wake_fd_ = -1;
    void wake();
    std::array<std::vector<uint8_t>, 3> parameters_;
    std::atomic<bool> ready_{false}, failed_{false}, quit_{false};
    std::atomic<bool> paused_{false};
    std::atomic<uint64_t> frames_{0}, dropped_{0}, last_frame_us_{0};
    std::atomic<uint64_t> overflows_{0}, oversized_{0}, capture_errors_{0}, peak_pending_{0}, peak_wait_us_{0};
    std::atomic<uint64_t> held_{0}, copied_{0};
};
