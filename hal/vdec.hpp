#ifndef VDEC_H  // Check if VDEC_H is not defined
#define VDEC_H  // Define VDEC_H

#include <cstdint>
#include <unordered_map>
#include <functional>
#include <memory>
#include <mutex>

#include "base/bus.hpp"
#include "base/slice_times.hpp"
#include "hal/picture.hpp"
#include "hal/tear_hold.hpp"

namespace hal {

// Where a decoder's pictures go: the renderer, for the live video.
class FrameSink {
public:
    virtual ~FrameSink() = default;
    virtual void queue_frame(std::shared_ptr<DecodedUnit> du) = 0;
    // Before the decoder frees its buffers (a new resolution): the sink lets
    // go of the pictures it holds, and returns once it has.
    virtual void request_flush() = 0;
    // TEAR front-buffer (Ar9311Screen, beam_race mode 2): the strips
    // joiner decodes each new picture into the buffer currently being
    // scanned out (front_owner's frame_ref), bands landing mid-scanout,
    // no vblank flip latch. False/empty = back-buffer as always
    // (OFF/gated/degraded). Queried per picture by the joiner.
    virtual bool front_tear() const { return false; }
    virtual std::weak_ptr<void> front_owner() const { return {}; }
    // Per-strip hold (run105/106, hal/tear_hold.hpp): the joiner
    // asks before feeding strip k>=1 of a front-buffer picture;
    // release_us 0 = feed now (every guard fail-opens there).
    virtual TearHoldDecision tear_hold(const TearHoldQuery&) const { return {}; }
    // The tear-hold toggle (run106): the joiner releases held
    // strips immediately when this goes off mid-hold. Default
    // on; the screen owns the setting's consumer state.
    virtual bool tear_hold_enabled() const { return true; }
};

// The screen a hardware decoder decodes for: the DRM device its buffers are
// made on, and the screen recording, which may hold pictures after they are
// shown.
class Scanout {
public:
    virtual ~Scanout() = default;
    virtual int scanout_fd() const = 0;
    virtual bool screen_recording() const = 0;
    virtual void drop_screen_pictures() = 0;
};

}  // namespace hal

struct timing_stats {
    uint64_t recv_start_us;
    uint64_t decode_start_us;
    uint32_t tx_encode_delay_us;
    uint32_t tx_processing_delay_us;
    bool is_keyframe;
    SliceTimesPtr slices = nullptr;   // each slice's own timing, where the source has it
};
using timing_stats_t = timing_stats;

class Vdec {
    protected:
        std::unordered_map<int64_t, timing_stats_t> decoding_stats;
        std::mutex decoding_stats_mutex;
        std::function<void()> idr_request_callback;
        bool idr_requested = false;
        SliceTimesPtr next_slice_times_;   // for the next picture fed (set_next_slice_times)
        
    public:
        // Feed a compressed packet (e.g., from RTP) to the decoder
        virtual void feed_packet_to_decoder(void* data_p, int data_len, int64_t pts, uint64_t recv_ts, uint8_t nal_type, uint32_t encode_delay_us, uint32_t processing_delay_us, bool is_key_override = false) = 0;

        // A whole picture as the radio built it, in its pool buffer (the
        // arguments otherwise as feed_packet_to_decoder). A decoder that
        // queues pictures may hold the reference instead of copying the
        // bytes; the rest take them as a packet, as always.
        virtual void feed_picture(const bus::PictureRef& pic, int64_t pts, uint64_t recv_ts, uint8_t nal_type, uint32_t encode_delay_us, uint32_t processing_delay_us) {
            feed_packet_to_decoder(pic->data(), int(pic->len), pts, recv_ts, nal_type, encode_delay_us, processing_delay_us);
        }

        // Streamed pictures: the decoder starts on a picture's first slice and
        // takes the rest as it arrives (stream_append), instead of waiting for
        // all of it. Only where the whole chain can (VdecRK with fpvOS's MPP
        // and kernel); elsewhere stream_supported() stays false and pictures
        // go whole through feed_packet_to_decoder.
        virtual bool stream_supported() const { return false; }
        // The first slice of a picture of `slices` slices; the same arguments
        // as feed_packet_to_decoder otherwise.
        virtual void stream_start(void* data_p, int data_len, int64_t pts, uint64_t recv_ts, uint8_t nal_type, uint32_t encode_delay_us, uint32_t processing_delay_us, int slices) {
            (void)slices;
            feed_packet_to_decoder(data_p, data_len, pts, recv_ts, nal_type, encode_delay_us, processing_delay_us);
        }
        // A later slice of picture `pts`, start code included; `last` for its
        // last. False if the decoder did not take it.
        virtual bool stream_append(const void* data, int len, int64_t pts, bool last) { (void)data; (void)len; (void)pts; (void)last; return false; }
        // Picture `pts` gets no more slices: decode it as far as it got.
        virtual void stream_end(int64_t pts) { (void)pts; }

        // Whether the decoder itself holds parameter sets to decode against: a
        // keyframe went in with them, and pictures have come out since (or it
        // is too soon to tell). False until then, and again after the decoder
        // was reset or took a run of slices without a picture out - a source
        // then holds slices back and asks for a keyframe.
        virtual bool keyframe_in() const { return true; }
        // A terminal backend failure; composition roots can stop cleanly.
        virtual bool failed() const { return false; }
        // Last completed frame (CLOCK_MONOTONIC us), when the backend tracks it.
        virtual uint64_t last_frame_us() const { return 0; }
        // An intentionally paused file source is not a stalled live decoder.
        virtual void pause_input(bool) {}

        // While another decoder runs on the same hardware (a gallery clip, the
        // background video), live pictures go whole: a streamed one holds the
        // decoder between its slices. Counted by the other decoders' owners.
        static std::atomic<int>& stream_holds() { static std::atomic<int> n{0}; return n; }

        // The next picture fed (feed_packet_to_decoder or stream_start) has
        // these slices; the decoder stamps when each one's rows are decoded.
        void set_next_slice_times(SliceTimesPtr st) { next_slice_times_ = std::move(st); }

        // Clean up decoder resources
        virtual void cleanup() = 0;

        // Run a single frame decode step
        virtual void run_frame() = 0;

        static void* run_frame_thread(void* arg) {
            static_cast<Vdec*>(arg)->run_frame();
            return nullptr;
        }
};

#endif // VDEC_H  // End of the header guard
