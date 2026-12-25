#pragma once
// Strips on the AR9311 receivers, decoded in place: each strip's stream has a
// Wave5 decoder instance of its own, and every instance writes its rows
// straight into one whole-picture buffer (fpvOS kernel patch 0037: the
// display planes at offsets of ours) - no copy between the decoders and the
// screen, which takes the picture once its last strip is written.
//
// Each picture gets a buffer before its first strip is decoded, and each
// strip's decoder is given exactly that buffer before it is given the strip:
// with the offsets set the driver decodes with one capture buffer queued (the
// references stay in its compressed buffers), and the firmware cannot write
// a picture anywhere else. So the strips of a picture always share a buffer,
// whatever a decoder lost; a strip missing costs its picture only. One strip
// in a decoder at a time (the firmware picks among several free buffers by
// its own order, not the queue's) - a strip decodes in about 3.5 ms, a
// picture's strips come 16 ms apart.
//
// Memory: the codec has memory of its own (a reserved region, apart from the
// receiver's RAM and from CMA, which the screen's planes all but fill), too
// little for a second whole-picture decoder beside the strips'. While strips
// run the whole-picture decoder lets go of the hardware and its buffers
// (MainDecoder) and the strips' decoders and whole-picture buffers - the
// compressed buffers of a decoder instance, exported - take their place; it
// gets them back when the air unit sends whole pictures again (stopped()).
//
// One thread drives every strip decoder; the radio thread only queues
// packets (decoder(k)'s Vdec) and says what each strip's header said.
#include <array>
#include <atomic>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "base/bus.hpp"
#include "base/e2e_stats.hpp"
#include "hal/decode_defer.hpp"
#include "base/video_codec.hpp"
#include "hal/strip_joiner.hpp"
#include "hal/vdec.hpp"

namespace hal {

// Where each strip's decoded rows go in the whole picture's buffer. Strip k
// is visible[k] rows (coded[k] written, its coded height), codes ov rows past
// each of its joins, and its shown rows stack under the strips above it: its
// row 0 is written at origin[k], ov rows above its first shown row (but strip
// 0's). Where two strips' written rows overlap, the one written last stays
// (the lower, normally: it comes later). The planes are hp rows tall, enough
// for every strip's coded rows; the picture shown is w x h.
struct StripLayout {
    static constexpr int kMax = 4;
    int n = 0;
    uint32_t w = 0, h = 0, hp = 0;
    uint32_t origin[kMax] = {};
    uint32_t off[kMax][3] = {};   // Y, Cb, Cr byte offsets of strip k's planes
    uint32_t plane[3] = {};       // the whole picture's Y, Cb, Cr offsets
    size_t bytes() const { return (size_t)w * hp * 3 / 2; }
    // false where the strips cannot share a buffer (odd rows, a width the
    // planes' 32-byte alignment does not allow, nothing shown).
    static bool make(int n, int ov, uint32_t w, const uint32_t visible[], const uint32_t coded[], StripLayout* out);
};

class Wave5Strips final : public StripJoiner {
public:
    static constexpr int kMax = StripLayout::kMax;
    struct MainDecoder {
        std::function<void(bool)> hold;   // let go of the hardware and its buffers (true), or take them again
        std::function<bool()> released;   // has let go
        // A recording is playing: the screen and the decoder are its own, so
        // the strips stop (their decoders closed, their packets dropped) until
        // it ends. Not given: never.
        std::function<bool()> playing;
    };
    // device: the decoder's node; out: where whole pictures go.
    Wave5Strips(VideoCodec codec, std::string device, std::shared_ptr<FrameSink> out, MainDecoder main);
    ~Wave5Strips() override;
    // Whether the decoder driver has the display offsets (patch 0037).
    static bool available(const std::string& device);

    std::unique_ptr<Vdec> decoder(int k) override;
    void arriving(int k, int64_t pic, bool last, int ov) override;
    void strip(int, bool, int, std::shared_ptr<DecodedUnit>) override {}   // joined in place: never handed one
    void drop() override;
    void stopped() override;

    // decoder(k)'s, from the radio thread.
    void feed(int k, const uint8_t* data, int len, int64_t pts, uint64_t recv, uint8_t nal, uint32_t enc,
              uint32_t proc, bool key, SliceTimesPtr times);
    bool keyframe_in(int k) const;
    uint64_t last_frame_us() const { return last_frame_us_.load(); }

private:
    struct Packet {
        std::vector<uint8_t> bytes;
        int64_t pts = 0;
        timing_stats timing{};
    };
    // A strip's stream as it comes (the radio thread's, under mtx_).
    struct In {
        std::deque<Packet> packets;
        std::array<std::vector<uint8_t>, 3> params;
        bool ready = false;   // a keyframe in: what follows decodes
    };
    // A strip's decoder (the thread's).
    struct Dev {
        int fd = -1;
        void* out = nullptr;
        size_t out_size = 0;
        bool out_busy = false, out_on = false, cap_on = false;
        bool src = false;      // its stream's size known (the source change)
        bool registered = false;  // its first picture out: the firmware has the buffers
        bool exact = false;       // and drained: a buffer of ours before each strip
        unsigned boot_fed = 0, boot_out = 0;   // strips in and out before that
        uint64_t first_fed_us = 0;  // its first strip in
        uint64_t boot_us = 0;     // the capture stream started, or its last picture before exact
        uint32_t width = 0, visible = 0, coded = 0;
        int min_bufs = 0;
        int64_t waiting = -1;  // a strip waiting for a buffer (counted once)
        int64_t flight = -1;   // the strip being decoded, and its buffer
        int flight_slot = -1;
        uint64_t flight_us = 0;
        // Decode Defer shadow (run 68): the last completed
        // flight's interval, for centre-reap overlap. Written
        // SHADOW only; OFF never touches them.
        uint64_t last_fed_us = 0, last_reap_us = 0;
        timing_stats timing{};
    };
    // A whole-picture buffer.
    struct Slot {
        int fd = -1;
        uint8_t* map = nullptr;
        std::shared_ptr<int> owner;   // the pictures from it hold this (frame_ref): busy while they do
        int64_t pic = -1;             // the picture being written into it; -1: none
        unsigned queued = 0;          // strips whose decoder has it now
        unsigned got = 0;             // strips written
        bool given_up = false;        // never to be shown (a strip lost or too late)
        bool early_sent = false;      // its first strip already offered to the screen
        // When the rest of the picture should be decoded (CLOCK_MONOTONIC
        // us, UINT64_MAX = unknown): the screen's beam gate reads it.
        std::shared_ptr<std::atomic<uint64_t>> bottom_eta;
        // Per-strip hold (run105): strip k's packet held at feed
        // until hold_release_us[k] (0 = none), independently per
        // strip; its queued bit is the reservation so no take
        // path retakes this slot. hold_mask = strips held or fed
        // and not yet captured. hold_us is the last strip's hold
        // duration (span sample honesty); hold_fed_release_us[k]
        // + reach-first give the held strip's phase at capture.
        uint64_t hold_release_us[kMax] = {}, hold_since_us[kMax] = {};
        uint64_t hold_deadline_us[kMax] = {};  // release + period
        uint64_t hold_fed_release_us[kMax] = {};
        double hold_reach_first_us[kMax] = {};
        uint64_t hold_us = 0;
        unsigned hold_mask = 0;
        timing_stats t[kMax]{};
        uint64_t done_us[kMax] = {};
    };
    struct Said {
        int64_t pic = -1;
        bool last = false;
        int ov = 0;
    };

    void run();
    void begin();
    void teardown(bool for_good, bool exiting = false);
    bool open_dev(int k);
    void close_dev(Dev& d);
    void boot_feed(int k);
    void boot_drained(int k, uint64_t now);
    bool exact_feed(int k);
    void source_change(int k);
    bool setup();
    bool alloc_slots(int count);
    void free_slots();
    void service(int k);
    void captured(int k, unsigned index, int64_t pic, bool error);
    void finish(Slot& s);
    void emit_early(Slot& s, uint64_t now);
    void retire_before(int64_t pic);
    int slot_for(int64_t pic, int k);
    bool slot_free(const Slot& s) const { return s.pic < 0 && !s.queued && !s.hold_mask && s.owner && s.owner.use_count() == 1; }
    void wake();
    void log_stats();
    void disarm_hold_timer();  // run thread: cancel + drain timerfd

    const VideoCodec codec_;
    const std::string device_;
    std::shared_ptr<FrameSink> out_;
    MainDecoder main_;

    // In, Said and the requests below. Inherits priority: the radio thread
    // (FIFO 40) hands strips over under it, and the strips thread (20) may be
    // preempted inside it by the screen (30).
    mutable bus::StdPiMutex mtx_;
    In in_[kMax];
    Said said_[kMax][32];
    int seen_n_ = 0, seen_ov_ = 0;
    bool stop_req_ = false, drop_req_ = false, quit_ = false;
    bool paused_ = false;   // stopped for a playback (main_.playing), under mtx_
    int wake_fd_ = -1;

    // The thread's.
    std::thread thread_;
    bool active_ = false;          // strips running: the whole-picture decoder held
    bool flushed_ = false;         // the screen let go of the whole-picture decoder's pictures
    uint64_t begin_us_ = 0, retry_after_us_ = 0, alloc_since_us_ = 0;
    int n_ = 0, ov_ = 0;           // the layout set up for
    Dev dev_[kMax];
    std::vector<Slot> slot_;
    int slot_count_ = 0;
    StripLayout layout_;
    int alloc_fd_ = -1;            // the decoder instance whose compressed buffers they are
    uint32_t epoch_ = 0;
    bool clean_ = false;           // a whole picture shown since the start
    int64_t newest_ = -1;          // the newest picture shown
    std::atomic<uint64_t> last_frame_us_{0};
    unsigned long joined_ = 0, incomplete_ = 0, waits_ = 0, decodes_ = 0, errors_ = 0;
    // Consecutive stall teardowns with no joined picture between
    // (run 54): strips re-set-up after a 1 s stall with no backoff
    // and no bound, unlike the whole decoder (10 s, one retry) and
    // the air encoder (5 s, 5 faults a minute then exit). The streak
    // rides the stall log line so a thrash loop is readable as one;
    // a backoff is gated on seeing it in a real log.
    unsigned stall_streak_ = 0;
    // Given-up reasons (incomplete_ split): slot reused for a newer
    // picture, decode error, retired by a shown newer picture,
    // packets dropped upstream.
    unsigned long incomplete_slot_ = 0, incomplete_error_ = 0,
                  incomplete_retire_ = 0, incomplete_dropped_ = 0;
    // Per-strip hold window counters (run105, log_stats): holds
    // per strip, held phase min per strip (reach-first - done,
    // negative = tore in next refresh), split sum keeps the
    // excursion visible after holds move measured margin back.
    unsigned long hold_count_[kMax] = {};
    double hold_phase_min_us_[kMax] = {1e18, 1e18, 1e18, 1e18};
    unsigned long hold_displaced_ = 0, hold_early_ = 0,
                  hold_refused_next_ = 0, hold_expired_ = 0,
                  hold_refused_stale_ = 0, hold_blocked_ = 0,
                  hold_refused_late_ = 0, hold_refused_toggle_ = 0,
                  hold_releases_ = 0, hold_release_late_ = 0;
    // e0 over decided hold queries (run106): excursion/late
    // distribution against the assigned refresh.
    double hold_e0_sum_ = 0, hold_e0_min_ = 1e18, hold_e0_max_ = -1e18;
    unsigned long hold_e0_n_ = 0;
    uint64_t hold_late_max_us_ = 0, hold_deadline_joiner_us_ = 0;
    // Microsecond release timer (run106, hal/tear_hold.hpp):
    // timerfd in the run loop's poll set, armed abstime at the
    // nearest hold release, disarmed when none/due. Run thread
    // only; -1 = creation failed, poll timeout shrinks instead.
    int hold_timer_fd_ = -1;
    uint64_t hold_timer_armed_us_ = 0;  // abstime armed, 0 = disarmed
    unsigned long hold_timer_wakes_ = 0;
    int64_t hold_blocked_pic_ = -1;
    uint64_t last_reap_ewma_us_ = 0;  // measured last-strip flight->reap
    int64_t hold_pic_ = -1;  // picture with held strips pending
    double hold_split_sum_ = 0;
    int64_t hold_displaced_pic_ = -1;
    // The stagger between the first and last strip's decode, for the next
    // picture's early ETA (an EWMA over finished pictures).
    uint64_t span_ewma_us_ = 0;
    unsigned span_samples_ = 0;
    // Largest strip packet (one NAL unit) offered to feed() since begin(),
    // for the kPacketBytes 512 -> 256 KB decision (memory-savings.md §5).
    // feed() runs on the video thread, log_stats() on this thread: atomic.
    // A running max, not a 5 s window: the decision needs the peak over a
    // flight. Reset in begin().
    std::atomic<size_t> max_packet_bytes_{0};
    // This thread's loops in 5 s, and what woke each: a packet, or decoder k
    // (its poll events, ORed): a busy loop shows as loops far above ~2 per strip.
    unsigned long loops_ = 0, woke_[kMax + 1] = {};
    short woke_ev_[kMax + 1] = {};
    uint64_t decode_us_ = 0, log_us_ = 0;
    // E2E stage 1: queue->reap per strip (flight_us -> DQBUF
    // reap), sampled only while E2E LOG is on.
    e2e::Series reap_[kMax];
    // Decode Defer shadow (run 68, hal/decode_defer.hpp):
    // sampled only while SHADOW, printed in log_stats' window,
    // reset with it. Classes at strip 0's feed (pics_ is that
    // denominator); strip 1's deferrable count apart, as the
    // qreorder shadow counts strip 1. Centre reap split by
    // bottom-flight overlap - a correlation, never a gain.
    unsigned long defer_pics_ = 0, defer_queued_ = 0, defer_inflight_ = 0,
                  defer_done_ = 0, defer_older_ = 0, defer_keyframe_ = 0,
                  defer_given_up_ = 0, defer_strip1_queued_ = 0,
                  defer_strip1_pics_ = 0;
    e2e::Series defer_age_, defer_concurrency_;
    e2e::Series defer_centre_overlap_, defer_centre_clean_;
};

}  // namespace hal
