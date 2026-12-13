#pragma once
// BUFFER DVR (run 85, round14/dvr-buffer-direct.md): REC re-encodes the
// showing picture on the goggle instead of recording the received
// stream, so the air unit is never asked for whole pictures and strips
// + TEAR stay on. A complete decoded picture is handed over from the
// preview sink (app/ascent_main.cpp); this recorder's own low-priority
// thread GE2D-copies it into a small DMA ring and queues the copy to
// the V4L2 HEVC encoder (the export writer's), muxing MP4 directly.
//
// The rules that keep it off the latency path:
//  - offer() never waits: not recording, a full queue, or an early
//    (partial) picture is a counted drop. No lock the screen, radio or
//    strip threads hold is taken here, and none of theirs is held.
//  - Everything (GE2D, ring surfaces, encoder, file) is allocated at
//    REC start on the recorder thread and freed at stop; a failure
//    there is a clean menu error, never a mid-flight allocation on a
//    display thread. CMA is nearly all taken, so this can fail - that
//    is a bench gate, said out loud, not papered over.
//  - The showing slot is never leased: in TEAR the next picture's
//    strips overwrite it band by band, so a copy that starts late
//    records tear bands exactly as shown. Holding it would break TEAR.
//  - The worker is SCHED_OTHER at nice 10, below radio/screen/strips.
//
// Probe limits, explicit (not faked): video only - the HUD toggle is
// refused at REC start until the UI plane's DMA-BUF is exposed; no
// telemetry sidecar; the MP4 is not fragmented, so a power cut loses
// the clip (the stream recorder's fragmented+recover path is the
// follow-up); file writes are synchronous on this thread, so a card
// stall drops pictures (counted) instead of freezing the display.
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "hal/picture.hpp"

namespace dvr {

class BufferRecorder {
public:
    struct State {
        bool recording = false;   // allocated and taking pictures
        bool finishing = false;   // stop asked, encoder draining/finalizing
        std::string file, error;
        uint64_t frames = 0;      // pictures the encoder wrote
        uint64_t dropped = 0;     // offered but not taken (queue full/invalid)
    };

    // directory: where recordings go (the stream recorder's folder, so
    // the gallery, purge and naming rules are the same). find_encoder
    // names the HEVC encoder node at REC start (the app's backend
    // knowledge; dvr/ names no backend header - the layers rule).
    // Nothing is allocated here; the worker thread only waits.
    BufferRecorder(std::string directory, std::function<std::string()> find_encoder);
    ~BufferRecorder();
    BufferRecorder(const BufferRecorder&) = delete;
    BufferRecorder& operator=(const BufferRecorder&) = delete;

    // The HUD composite for the next recording (default off). Latched
    // at REC start; changing it mid-recording waits for the next one.
    void set_hud(bool on) { hud_.store(on); }

    // REC pressed. Start/stop are queued to the worker; neither waits
    // for allocation, the encoder, or the card.
    void toggle();
    void stop();
    bool is_recording() const { return requested_.load(); }
    State state() const;

    // A complete decoded picture, from the decoder/strips thread.
    // Never blocks, never throws: a picture it cannot take is dropped
    // and counted. Early (partial) pictures are not offered by the
    // caller and are refused here too.
    void offer(std::shared_ptr<DecodedUnit> frame);

private:
    struct Item {
        enum Kind { Start, Stop, Frame } kind = Frame;
        std::shared_ptr<DecodedUnit> frame;
    };
    // One picture may wait for the copy: the one being encoded is in a
    // ring surface, not here. A deeper queue would only copy staler
    // showing slots (TEAR overwrites them band by band) and hold more
    // of the slot pool (gated) - drops are the honest signal, and the
    // bench gate reads them.
    static constexpr size_t kQueueCap = 1;

    void run();
    void set_error(const std::string& error);

    const std::string directory_;
    const std::function<std::string()> find_encoder_;
    std::atomic<bool> requested_{false};
    std::atomic<bool> accepting_{false};  // allocated; offer() may queue
    std::atomic<bool> hud_{false};
    std::atomic<uint64_t> dropped_{0};
    mutable std::mutex mutex_;
    std::condition_variable wake_;
    std::deque<Item> queue_;
    size_t queued_frames_ = 0;
    bool shutdown_ = false;
    State state_;  // under mutex_; dropped_ is merged in state()
    std::thread worker_;
};

}  // namespace dvr
