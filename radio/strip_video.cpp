#include "radio/strip_video.hpp"
#include "radio/late_strip.hpp"
#include "radio/overlap_echo.hpp"
#include <cstdio>

namespace radio {

StripVideo::StripVideo(VideoCodec codec, bool decode_enabled, Model& model, VideoOut::Source& src, MakeDecoder make,
                       std::unique_ptr<hal::StripJoiner> joiner)
    : codec_(codec), decode_enabled_(decode_enabled), model_(model), src_(src), make_(std::move(make)),
      joiner_(std::move(joiner)) {}

StripVideo::~StripVideo() {
    stop_ = true;
    for (Strip& s : strip_)
        if (s.thread) pthread_join(s.thread, nullptr);
    for (Strip& s : strip_) {
        s.out.reset();
        s.dec.reset();
    }
}

// Strip k's VideoOut and decoder, made when its first slice comes. Whole
// pictures only (no stream decode): a picture of a strip is one slice, and a
// streamed one would hold the hardware decoder from the other strips.
bool StripVideo::make_strip(int k) {
    Strip& s = strip_[k];
    if (s.out) return true;
    static const char* const tags[kMax] = {"strip0", "strip1", "strip2", "strip3"};
    std::unique_ptr<Vdec> dec;
    if (decode_enabled_) dec = joiner_->decoder(k);
    if (decode_enabled_ && !dec) {
        dec = make_([this, k](std::shared_ptr<DecodedUnit> du) {
                        // What its header said when it came, not what the
                        // strips coming now say (the count may have changed).
                        Said said;
                        if (du && said_of(k, (int64_t)du->pts, said))
                            joiner_->strip(k, said.last, said.ov, std::move(du));
                    },
                    &stop_);
        if (!dec) return false;
    }
    s.dec = std::shared_ptr<Vdec>(std::move(dec));
    s.src.reset(new Src(*this, k));
    s.out.reset(new VideoOut(tags[k], codec_, s.dec, decode_enabled_, false, model_, *s.src));
    if (strip_sinks_[k]) s.out->add_sink(strip_sinks_[k]);
    if (s.dec && pthread_create(&s.thread, nullptr, Vdec::run_frame_thread, s.dec.get())) {
        perror("strips: decoder thread");
        s.thread = 0;
        s.out.reset();
        s.dec.reset();
        return false;
    }
    printf("strips: strip %d decoded on its own%s\n", k, s.dec ? "" : " (decoding off)");
    return true;
}

void StripVideo::set_strip_sink(int k, bus::VideoSink* s) {
    if (k < 0 || k >= kMax) return;
    strip_sinks_[k] = s;
    if (s && strip_[k].out) strip_[k].out->add_sink(s);
}

bool StripVideo::nal(const uint8_t* nal, size_t len, uint64_t recv_us, VideoOut::SliceHeader& hdr) {
    const int k = hdr.idx;
    if (k < 0 || k >= kMax || !make_strip(k)) return false;
    // The packet's own picture number (run 66): the header has its
    // low 16 bits, unwrapped against the newest picture anchor. A
    // late bottom strip of N keeps N; it does not drag the anchor
    // back, and only a forward picture advances it. Per-strip decode
    // order is untouched either way - strip k of N still precedes
    // strip k of N+1; only cross-strip interleave changes.
    int64_t this_pic = anchor_.pic;
    if (hdr.hseq >= 0) {
        bool rebased = false;
        this_pic = anchor_.packet((uint16_t)hdr.hseq, k, rebased);
        if (rebased) {
            // Counter restarted (run 70): timing keyed to the old
            // numbering must not be reused for the new pictures -
            // that reuse, via empty timing, zeroed cap_air_us for
            // a whole flight and starved LSQ/camlock.
            for (auto& s : timed_) s.pic = -1;
            for (auto& s : done_) s.pic = -1;
            printf("strips: picture counter restarted at %lld - anchor re-based, capture timing resumes\n",
                   (long long)this_pic);
        }
    }
    // Strip count only from a forward/current picture's last strip:
    // a late last strip says nothing about the current picture.
    if (hdr.last && this_pic == anchor_.pic) n_ = k + 1;
    {
        std::lock_guard<std::mutex> lk(said_m_);
        Said& s = said_[k][(uint64_t)this_pic % kSaid];
        s.pic = this_pic;
        s.last = hdr.last;
        s.ov = hdr.strip_ov;
    }
    // Run104 L16: running overlap rows for the commanded-vs-
    // running echo (radio/overlap_echo.hpp), judged in ascent.
    overlap_observe(hdr.strip_ov, n_, (int64_t)recv_us);
    joiner_->arriving(k, this_pic, hdr.last, hdr.strip_ov);
    // To the strip's own stream a picture is one slice, which ends it.
    VideoOut::SliceHeader h = hdr;
    h.idx = 0;
    h.last = true;
    h.ends = true;
    h.pic = this_pic;
    pending_pic_ = this_pic;
    const bool taken = strip_[k].out->nal(nal, len, recv_us, h);
    // What the strip's VideoOut used up (with a slice), used up here too.
    hdr.hseq = h.hseq;
    hdr.out_us = h.out_us;
    hdr.queue_us = h.queue_us;
    hdr.write_prev_us = h.write_prev_us;
    hdr.parse_us = h.parse_us;
    if (h.idx < 0) { hdr.idx = -1; hdr.last = false; hdr.ends = false; }
    return taken;
}

bool StripVideo::said_of(int k, int64_t pic, Said& out) {
    if (pic < 0) return false;
    std::lock_guard<std::mutex> lk(said_m_);
    const Said& s = said_[k][(uint64_t)pic % kSaid];
    if (s.pic != pic) return false;   // long gone: not this picture's
    out = s;
    return true;
}

void StripVideo::picture_start(int k, uint64_t recv_us, VideoOut::PictureTiming& t) {
    (void)k;
    // The first strip of a picture to arrive has its capture timed by
    // the radio; the rest have the same capture - keyed by the
    // packet's picture (pending_pic_), so a late strip of N reuses
    // N's timing after N+1 has been timed, and never consumes
    // N+1's capture figure. A late picture never timed (its strip 0
    // lost) is unmeasured rather than mistimed.
    const int64_t pic = pending_pic_;
    Timed& slot = timed_[(uint64_t)(pic < 0 ? 0 : pic) % 2];
    if (slot.pic != pic) {
        if (pic != anchor_.pic) { t = VideoOut::PictureTiming{}; t.pic_seq = (int)(pic & 0xffff); return; }
        src_.picture_start(recv_us, t);
        t.pic_seq = (int)(pic & 0xffff);
        slot.pic = pic;
        slot.recv_us = recv_us;
        slot.t = t;
        return;
    }
    t = slot.t;
    if (t.measured || t.air_us) t.air_us += (uint32_t)(recv_us - slot.recv_us);
}

void StripVideo::picture_done(int k, const VideoOut::PictureDone& d) {
    // One picture for the radio's figures: from its top strip's first
    // byte to its bottom strip's last - keyed by the picture the
    // strip belonged to (d.pic), so N completing late after N+1's
    // strip 0 still reports N's figures, exactly once.
    const int64_t pic = d.pic >= 0 ? d.pic : anchor_.pic;
    Done& slot = done_[(uint64_t)(pic < 0 ? 0 : pic) % 2];
    if (k == 0) {
        slot.d = d;
        slot.pic = pic;
    }
    if (k != n_.load() - 1) return;
    VideoOut::PictureDone p = d;
    if (slot.pic == pic) {
        p.measured = slot.d.measured;
        p.first_recv_us = slot.d.first_recv_us;
        p.air_us = slot.d.air_us;
        p.enc_us = slot.d.enc_us;
        slot.pic = -1;
    }
    src_.picture_done(p);
}

void StripVideo::end_of_read() {
    for (Strip& s : strip_)
        if (s.out) s.out->end_of_read();
}

void StripVideo::drop_picture() {
    for (Strip& s : strip_)
        if (s.out) s.out->drop_picture();
    if (joiner_) joiner_->drop();
    for (auto& s : timed_) s.pic = -1;
    for (auto& s : done_) s.pic = -1;
    pending_pic_ = -1;
}

void StripVideo::whole_pictures() {
    drop_picture();
    if (joiner_) joiner_->stopped();
}

void StripVideo::relearn() {
    for (Strip& s : strip_)
        if (s.out) s.out->relearn();
}

}  // namespace radio
