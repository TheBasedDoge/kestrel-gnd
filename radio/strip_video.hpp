#pragma once
// Strips: kestrel-air's pictures in strips (KA_SLICE_STRIP), each strip its
// own stream - its parameter sets, a picture of the strip's rows - so the
// top of a picture is on the radio while the camera still reads its bottom.
// Each strip into a VideoOut and a decoder of its own; the decoded strips
// joined into whole pictures again (hal::StripJoiner), which alone reach the
// screen. The radio's figures are kept per picture, as for one stream: the
// capture timed once, the arrival from its top strip's first byte to its
// bottom strip's last. Runs on the radio thread, as VideoOut.
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <pthread.h>
#include "hal/strip_joiner.hpp"
#include "radio/late_strip.hpp"
#include "radio/video_out.hpp"
namespace radio {
class StripVideo {
public:
    static constexpr int kMax = 4;
    // A hardware decoder whose pictures go to sink, running until *stop.
    using MakeDecoder = std::function<std::unique_ptr<Vdec>(std::function<void(std::shared_ptr<DecodedUnit>)> sink,
                                                            std::atomic<bool>* stop)>;
    StripVideo(VideoCodec codec, bool decode_enabled, Model& model, VideoOut::Source& src, MakeDecoder make,
               std::unique_ptr<hal::StripJoiner> joiner);
    ~StripVideo();
    StripVideo(const StripVideo&) = delete;
    StripVideo& operator=(const StripVideo&) = delete;
    // One NAL of video, as VideoOut::nal takes it; hdr says which strip
    // (idx) of which picture, and whether it is the picture's last.
    bool nal(const uint8_t* nal, size_t len, uint64_t recv_us, VideoOut::SliceHeader& hdr);
    // A strip's recorder (dvr/dvr_strip_sink.hpp), one per strip: attached to
    // the strip's VideoOut when it is made, or at once if it already is. A
    // sink takes nothing unless strip-tracks recording is on.
    void set_strip_sink(int k, bus::VideoSink* s);
    void end_of_read();
    void drop_picture();
    // The air unit sends whole pictures again: the picture being joined goes,
    // and the joiner is told (one decoding the strips itself lets go).
    void whole_pictures();
    void relearn();
private:
    // What each strip's VideoOut tells the radio, kept per picture.
    class Src : public VideoOut::Source {
    public:
        Src(StripVideo& sv, int k) : sv_(sv), k_(k) {}
        void picture_start(uint64_t recv_us, VideoOut::PictureTiming& t) override { sv_.picture_start(k_, recv_us, t); }
        void picture_done(const VideoOut::PictureDone& d) override { sv_.picture_done(k_, d); }
        bool ask_keyframe(const char* why) override { return sv_.src_.ask_keyframe(why); }
        void request_keyframe() override { sv_.src_.request_keyframe(); }
    private:
        StripVideo& sv_;
        const int k_;
    };
    struct Strip {
        std::unique_ptr<Src> src;
        std::shared_ptr<Vdec> dec;
        std::unique_ptr<VideoOut> out;
        pthread_t thread = 0;
    };
    // What strip k's header said of picture pic as it arrived (the radio
    // thread), for its decoder's thread once the picture is decoded.
    struct Said {
        int64_t pic = -1;
        bool last = false;
        int ov = 0;
    };
    static constexpr int kSaid = 32;
    bus::StdPiMutex said_m_;
    Said said_[kMax][kSaid];
    bool said_of(int k, int64_t pic, Said& out);
    void picture_start(int k, uint64_t recv_us, VideoOut::PictureTiming& t);
    void picture_done(int k, const VideoOut::PictureDone& d);
    bool make_strip(int k);
    const VideoCodec codec_;
    const bool decode_enabled_;
    Model& model_;
    VideoOut::Source& src_;
    MakeDecoder make_;
    std::unique_ptr<hal::StripJoiner> joiner_;
    std::atomic<bool> stop_{false};
    Strip strip_[kMax];
    bus::VideoSink* strip_sinks_[kMax] = {};   // one recorder per strip, or null
    std::atomic<int> n_{0};          // strips a picture has (the last one's index + 1)
    late_strip::Anchor anchor_;      // newest picture, unwrapped; re-bases on counter restart (run 70)
    int64_t pending_pic_ = -1;       // picture of the NAL being handed to a strip's VideoOut
    // Capture timing / top-strip arrival, keyed by picture (run 66):
    // a late bottom strip of N arrives after strip 0 of N+1, so one
    // global slot would time/complete the wrong picture. Two slots
    // (N and N+1) are all reorder can interleave.
    struct Timed { int64_t pic = -1; uint64_t recv_us = 0; VideoOut::PictureTiming t; };
    Timed timed_[2];
    struct Done { int64_t pic = -1; VideoOut::PictureDone d; };
    Done done_[2];
};
}  // namespace radio
