// The goggle's gallery, drawn. gallery.hpp has the logic (which key does what,
// the animation, where each tile sits); this draws that, on the OSD plane, in
// place of the HUD, and runs the decoder that plays a recording.
//
// How the live picture comes into it: it is not drawn here at all. It stays on
// the video plane, which the display controller scales, and the gallery moves
// that plane to the live tile's rectangle (display::Tile, with the frame) and leaves
// that rectangle clear in this frame, so the picture shows through the hole.
// Everything else - the backdrop, the recordings' thumbnails, text - is on the
// OSD plane around it.

#include "base/e2e_stats.hpp"
#include "base/frame_mode.hpp"
#include "hud/osd.hpp"
#include "dvr/dvr.hpp"
#include "dvr/dvr_library.hpp"
#include "hud/hud_theme.hpp"
#include "hud/gallery_stats.hpp"
#include "system/gnd/radio.hpp"
#include "hal/picture.hpp"
#include "base/time_util.h"

#include <sys/stat.h>
#include <algorithm>
#include <cmath>
#include <cstdio>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libswscale/swscale.h>
}

namespace {

// How the stats charts' shapes are built into the batch (see flush in
// render_gallery): separate triangles, or a strip.
enum ShapeMode { kTriangles, kStrip };

// A recording's thumbnail (a JPEG, see dvr_library) as BGRA, the byte order the
// OSD's shader expects of every texture it draws.
bool decode_thumbnail(const std::string& path, std::vector<uint8_t>& bgra, int& w, int& h) {
    AVFormatContext* fmt = nullptr;
    if (avformat_open_input(&fmt, path.c_str(), nullptr, nullptr) < 0) return false;
    AVCodecContext* cc = nullptr;
    AVFrame* frame = av_frame_alloc();
    AVPacket* pkt = av_packet_alloc();
    SwsContext* sws = nullptr;
    bool ok = false;
    do {
        if (avformat_find_stream_info(fmt, nullptr) < 0) break;
        const int vs = av_find_best_stream(fmt, AVMEDIA_TYPE_VIDEO, -1, -1, nullptr, 0);
        if (vs < 0) break;
        const AVCodec* dec = avcodec_find_decoder(fmt->streams[vs]->codecpar->codec_id);
        if (!dec) break;
        cc = avcodec_alloc_context3(dec);
        if (!cc || avcodec_parameters_to_context(cc, fmt->streams[vs]->codecpar) < 0 ||
            avcodec_open2(cc, dec, nullptr) < 0) break;
        bool got = false;
        while (!got && av_read_frame(fmt, pkt) >= 0) {
            if (pkt->stream_index == vs && avcodec_send_packet(cc, pkt) == 0)
                got = avcodec_receive_frame(cc, frame) == 0;
            av_packet_unref(pkt);
        }
        if (!got) { avcodec_send_packet(cc, nullptr); got = avcodec_receive_frame(cc, frame) == 0; }
        if (!got || frame->width < 2 || frame->height < 2) break;
        w = frame->width;
        h = frame->height;
        sws = sws_getContext(w, h, (AVPixelFormat)frame->format, w, h, AV_PIX_FMT_BGRA,
                             SWS_BILINEAR, nullptr, nullptr, nullptr);
        if (!sws) break;
        bgra.assign((size_t)w * h * 4, 0);
        uint8_t* dst[4] = { bgra.data(), nullptr, nullptr, nullptr };
        int dst_ls[4] = { w * 4, 0, 0, 0 };
        sws_scale(sws, frame->data, frame->linesize, 0, h, dst, dst_ls);
        ok = true;
    } while (0);
    sws_freeContext(sws);
    av_packet_free(&pkt);
    av_frame_free(&frame);
    avcodec_free_context(&cc);
    avformat_close_input(&fmt);
    return ok;
}

// The largest rectangle of aspect `aspect` that fits inside r (centre-based).
Gallery::Rect fit(const Gallery::Rect& r, float aspect) {
    if (aspect <= 0) return r;
    float w = r.w, h = r.w / aspect;
    if (h > r.h) { h = r.h; w = r.h * aspect; }
    return { r.x, r.y, w, h };
}

constexpr size_t kMaxThumbs = 24;

} // namespace

// The recording's thumbnail as a texture, or 0 if it has none (yet). Loaded the
// first time a tile near the screen asks, one per frame at most (`may_load`),
// and the stalest dropped past kMaxThumbs. A thumbnail that is still being made
// (dvr_library does that, one at a time) is looked for again a little later.
render::ImageId OSD::gallery_thumb(const std::string& name, int& w, int& h, bool may_load, bool& loaded) {
    loaded = false;
    auto it = gallery_thumbs_.find(name);
    if (it != gallery_thumbs_.end() && it->second.tex) {
        it->second.used = gallery_frame_;
        w = it->second.w;
        h = it->second.h;
        return it->second.tex;
    }
    if (!may_load) return 0;
    const uint64_t now = get_time_us();
    if (it != gallery_thumbs_.end() && now < it->second.next_try_us) return 0;

    GalleryThumb& th = gallery_thumbs_[name];
    th.next_try_us = now + 700000;
    std::vector<uint8_t> px;
    int tw = 0, thh = 0;
    struct stat st;
    const std::string path = dvr_lib::thumb_path(name);
    if (stat(path.c_str(), &st) != 0 || !decode_thumbnail(path, px, tw, thh)) return 0;

    if (gallery_thumbs_.size() > kMaxThumbs) {
        auto victim = gallery_thumbs_.end();
        for (auto v = gallery_thumbs_.begin(); v != gallery_thumbs_.end(); ++v)
            if (v->first != name && v->second.tex &&
                (victim == gallery_thumbs_.end() || v->second.used < victim->second.used))
                victim = v;
        if (victim != gallery_thumbs_.end()) {
            canvas_->free_image(victim->second.tex);
            gallery_thumbs_.erase(victim);
        }
    }
    GalleryThumb& slot = gallery_thumbs_[name];   // (the erase may have moved things)
    slot.tex = canvas_->make_image(tw, thh, px.data());
    slot.w = tw;
    slot.h = thh;
    slot.used = gallery_frame_;
    w = tw;
    h = thh;
    loaded = true;
    return slot.tex;
}

// Keep the recording decoder in step with what the gallery wants playing. On
// the render thread, and not under osd_mutex: stopping a player joins its
// decode thread, which signals a render.
void OSD::service_clip_player(const Gallery::Snapshot& s) {
    const std::string want = gallery_.play_name();
    if (want != clip_playing_) {
        if (clip_player_) { clip_player_->stop(); clip_player_.reset(); }
        clip_playing_ = want;
        clip_have_frame_ = false;
        if (!want.empty()) {
            const std::string path = dvr_lib::dir() + "/" + want;
            clip_player_.reset(new BgVideoPlayer(path.c_str(), dev, false));
            if (s.items)
                for (const auto& it : *s.items)
                    if (it.name == want) clip_player_->set_duration_ms((int)(it.duration * 1000));
            clip_player_->on_new_frame = [this]() { signal_render(prof::kWakeOther); };
            clip_player_->start();
        }
    }
    if (!clip_player_) return;
    clip_player_->set_paused(gallery_.play_paused());
    const int seek = gallery_.take_seek_ms();
    if (seek) clip_player_->seek_by_ms(seek);
    if (clip_player_->ended() && !clip_player_->seek_pending()) gallery_.playback_ended();
    if (import_drm_frame(clip_player_.get(), clip_ext_tex_)) clip_have_frame_ = true;
}

// The picture the display is showing, as a texture of its own: the same decoded frame the
// video plane has, imported by file descriptor (no copy). The import holds its own
// reference to the memory, so the picture itself is let go of as soon as this returns.
bool OSD::import_live_picture() {
    if (!canvas_->video_supported() || !live_ext_tex_) return false;
    std::shared_ptr<DecodedUnit> pic = dev->shown_picture();
    if (!pic || !pic->has_prime_fd || pic->prime_fd < 0 || !pic->drm_pixel_format || !pic->pitches[0])
        return live_ext_have_;
    if (live_ext_have_ && pic->pts == live_ext_pts_ && pic->buf_epoch == live_ext_epoch_) return true;
    render::VideoFrame f;
    f.fd = pic->prime_fd;
    f.width = (int)pic->width;
    f.height = (int)pic->height;
    f.fourcc = pic->drm_pixel_format;
    for (int i = 0; i < 2; i++) { f.offset[i] = pic->offsets[i]; f.pitch[i] = pic->pitches[i]; }
    f.modifier = pic->modifiers[0];
    unsigned err = 0;
    if (!canvas_->import_video(live_ext_tex_, f, &err)) {
        static bool warned = false;
        if (!warned) { warned = true; fprintf(stderr, "[OSD] live picture import failed: 0x%x\n", err); }
        return live_ext_have_;
    }
    live_ext_have_ = true;
    live_ext_pts_ = pic->pts;
    live_ext_epoch_ = pic->buf_epoch;
    return true;
}

// Top up the history the stats screen reads: what has been added to the latency ring and
// the flip log since last time, copied - not the whole window, which at 100 fps for three
// minutes is 18000 pictures and used to be copied under the lock the video path takes on
// every frame. Old entries are let go of from the front, in chunks.
void OSD::stats_history_update(uint64_t now) {
    const uint64_t keep_us = 190ULL * 1000000ULL;
    const uint64_t cutoff = now > keep_us ? now - keep_us : 0;
    static std::vector<StatsFrame> fresh;
    static std::vector<display::FlipSample> fresh_flips;
    static std::vector<StatsResend> fresh_resends;
    fresh.clear();
    fresh_flips.clear();
    fresh_resends.clear();

    // Not looked at for longer than the history reaches: start over.
    if (stats_frames_t_ && now > stats_frames_t_ + keep_us) {
        stats_frames_.clear(); stats_frames_head_ = 0; stats_frames_t_ = 0;
        stats_flips_.clear();  stats_flips_head_ = 0;  stats_flips_t_ = 0;
        stats_resends_.clear(); stats_resends_head_ = 0; stats_resends_t_ = 0;
    }
    pthread_mutex_lock(&osd_mutex);
    drain_latency_frames();
    const size_t cnt = osd_vars.latency_ring.size();
    for (size_t i = 0; i < cnt; i++) {                // newest first, until what is already held
        const LatencyFrame& f = osd_vars.latency_ring.at(cnt - 1 - i);
        if (f.t_us == 0 || f.t_us <= stats_frames_t_ || f.t_us < cutoff) break;
        StatsFrame sf;
        sf.t_us = f.t_us;
        sf.stage[0] = f.processing_ms; sf.stage[1] = f.net_ms;
        sf.stage[2] = f.dec_ms; sf.stage[3] = f.disp_ms;
        sf.wait[0] = f.processing_wait_ms; sf.wait[1] = f.net_wait_ms;
        sf.wait[2] = f.dec_wait_ms; sf.wait[3] = f.disp_wait_ms;
        sf.video_mbps = f.video_mbps; sf.link_mbps = f.rf_mbps;
        sf.lost = f.lost; sf.snr = f.snr; sf.mcs = f.mcs; sf.bw = f.bw_idx; sf.air_dbm = f.air_dbm; sf.freq_mhz = f.freq_mhz; sf.dist_m = f.dist_m; sf.air = f.air; sf.key = f.key; sf.skipped = f.skipped;
        sf.shown_us = f.shown_us; sf.cap_us = f.cap_us;
        sf.nslices = f.nslices;
        for (int s = 0; s < kLatSlices; s++) { sf.slice_ms[s] = f.slice_ms[s]; sf.sl[s] = f.sl[s]; }
        sf.e2e = f.e2e;
        fresh.push_back(sf);
    }
    // The air radio's resends since the newest held: the HUD keeps them as
    // the radio publishes them (sync_radio).
    {
        size_t i = resend_hist_.size();
        while (i > 0 && resend_hist_[i - 1].t_us > stats_resends_t_) i--;
        fresh_resends.insert(fresh_resends.end(), resend_hist_.begin() + (long)i, resend_hist_.end());
    }
    pthread_mutex_unlock(&osd_mutex);
    if (!fresh.empty()) {
        stats_frames_t_ = fresh.front().t_us;         // newest first
        stats_frames_.insert(stats_frames_.end(), fresh.rbegin(), fresh.rend());
    }
    dev->append_flip_log_after(stats_flips_t_, fresh_flips);
    if (!fresh_flips.empty()) {
        stats_flips_t_ = fresh_flips.back().t_us;
        stats_flips_.reserve(stats_flips_.size() + fresh_flips.size());
        for (const auto& f : fresh_flips) stats_flips_.push_back({ f.t_us, f.gap_us });
    }
    if (!fresh_resends.empty()) {
        stats_resends_t_ = fresh_resends.back().t_us;
        stats_resends_.insert(stats_resends_.end(), fresh_resends.begin(), fresh_resends.end());
    }
    // A first fill (an open, after gallery_release) takes minutes at once: that
    // much scratch is not kept for the tenths of a second that follow.
    if (fresh.capacity() > 4096) std::vector<StatsFrame>().swap(fresh);
    if (fresh_flips.capacity() > 4096) std::vector<display::FlipSample>().swap(fresh_flips);
    if (fresh_resends.capacity() > 4096) std::vector<StatsResend>().swap(fresh_resends);
    // Forget what is older than any window shows.
    while (stats_frames_head_ < stats_frames_.size() && stats_frames_[stats_frames_head_].t_us < cutoff) stats_frames_head_++;
    while (stats_flips_head_ < stats_flips_.size() && stats_flips_[stats_flips_head_].t_us < cutoff) stats_flips_head_++;
    if (stats_frames_head_ > 4096 && stats_frames_head_ * 2 > stats_frames_.size()) {
        stats_frames_.erase(stats_frames_.begin(), stats_frames_.begin() + (long)stats_frames_head_);
        stats_frames_head_ = 0;
    }
    if (stats_flips_head_ > 4096 && stats_flips_head_ * 2 > stats_flips_.size()) {
        stats_flips_.erase(stats_flips_.begin(), stats_flips_.begin() + (long)stats_flips_head_);
        stats_flips_head_ = 0;
    }
    while (stats_resends_head_ < stats_resends_.size() && stats_resends_[stats_resends_head_].t_us < cutoff) stats_resends_head_++;
    if (stats_resends_head_ > 4096 && stats_resends_head_ * 2 > stats_resends_.size()) {
        stats_resends_.erase(stats_resends_.begin(), stats_resends_.begin() + (long)stats_resends_head_);
        stats_resends_head_ = 0;
    }
}

// Rebuild the stats screen's numbers for the window, from the history above. Every frame
// for the 10 s window; the longer ones move a column in 250 ms and 750 ms, so a few
// rebuilds a second is smooth (the chart scrolls by the fraction in between) and each is a
// pass over the whole window. And once a window changes, at once.
void OSD::stats_refresh(int window_idx, uint64_t now) {
    static const int kWin[5] = { 2, 5, 10, 60, 180 };
    const int ws = kWin[std::max(0, std::min(4, window_idx))];
    const uint64_t every = ws <= 10 ? 0 : ws <= 60 ? 50000 : 250000;
    if (stats_view_window_ == ws && now - stats_view_us_ < every) return;
    const uint64_t pt_start = prof::enabled() ? get_time_us() : 0;
    stats_history_update(now);
    const uint64_t pt_copied = prof::enabled() ? get_time_us() : 0;

    // Only the part of the history this window reaches into.
    const uint64_t win_us = (uint64_t)ws * 1000000ULL;
    const uint64_t t0 = now > win_us + win_us / StatsView::kCols ? now - win_us - win_us / StatsView::kCols : 0;
    const StatsFrame* fb = stats_frames_.data() + stats_frames_head_;
    const size_t fn = stats_frames_.size() - stats_frames_head_;
    const StatsFrame* f0 = std::lower_bound(fb, fb + fn, t0, [](const StatsFrame& f, uint64_t t) { return f.t_us < t; });
    const StatsFlip* lb = stats_flips_.data() + stats_flips_head_;
    const size_t ln = stats_flips_.size() - stats_flips_head_;
    const StatsFlip* l0 = std::lower_bound(lb, lb + ln, t0, [](const StatsFlip& f, uint64_t t) { return f.t_us < t; });
    const StatsResend* rb = stats_resends_.data() + stats_resends_head_;
    const size_t rn = stats_resends_.size() - stats_resends_head_;
    const StatsResend* r0 = std::lower_bound(rb, rb + rn, t0, [](const StatsResend& r, uint64_t t) { return r.t_us < t; });
    build_stats(f0, (size_t)(fb + fn - f0), l0, (size_t)(lb + ln - l0), now, ws, dev->flips_are_frames(), stats_view_,
                dev->frame_period_us(), r0, (size_t)(rb + rn - r0));
    stats_view_.resend_known = link_view().resend_known;
    stats_view_.freq_mhz = osd_vars.radio_link.state == 2 ? osd_vars.radio_link.tx_freq : 0;
    stats_view_.bw_idx = osd_vars.radio_link.state == 2 ? osd_vars.radio_link.bw_step : -1;
    stats_view_.frame_us = osd_vars.radio_link.state == 2 ? osd_vars.radio_link.frame_us : 0;
    stats_view_.vtx_temp_c = vtx_temp_valid && osd_vars.radio_link.state == 2 ? vtx_cpu_c.load() : -1;
    stats_view_.vrx_temp_c = vrx_temp_cached_ > 0 ? vrx_temp_cached_ : -1;
    {
        // The screen: its mode with the mode's exact refresh, and the refresh
        // it really runs at - measured from its flips, the frame period's (the
        // mode's, or Refresh Sync's) without them.
        const display::Mode md = dev->mode();
        const double period = dev->frame_period_us();
        const float hz = dev->measured_refresh_hz();
        stats_view_.screen_w = md.w;
        stats_view_.screen_h = md.h;
        stats_view_.screen_mode_hz = (float)dev->mode_refresh_hz();
        stats_view_.screen_hz = hz > 0 ? hz : period > 0 ? (float)(1e6 / period) : 0.0f;
    }
    stats_view_window_ = ws;
    stats_view_us_ = now;
    if (stats_shown_us_ == 0 || now - stats_shown_us_ >= 500000 || stats_shown_.window_s != ws) {
        stats_shown_ = stats_view_;
        stats_shown_us_ = now;
    }
    if (prof::enabled()) {
        const uint64_t pt_end = get_time_us();
        static uint64_t n = 0, sum_copy = 0, max_copy = 0, sum_build = 0, max_total = 0, last_print = 0;
        n++;
        sum_copy += pt_copied - pt_start; max_copy = std::max(max_copy, pt_copied - pt_start);
        sum_build += pt_end - pt_copied;
        max_total = std::max(max_total, pt_end - pt_start);
        if (pt_end - last_print > 2000000) {
            if (last_print)
                printf("PROF stats rebuild %ds window (2 s): n=%llu pictures %zu flips %zu | history update avg %.2f max %.2f ms | build avg %.2f ms | total max %.2f ms\n",
                       ws, (unsigned long long)n, (size_t)(fb + fn - f0), (size_t)(lb + ln - l0),
                       sum_copy / 1000.0 / n, max_copy / 1000.0, sum_build / 1000.0 / n, max_total / 1000.0);
            n = sum_copy = max_copy = sum_build = max_total = 0;
            last_print = pt_end;
        }
    }
}

// KESTREL_PROF: every two seconds, how the last ten seconds of display flips were
// spaced - the evidence behind the smoothness figure.
void OSD::stats_prof(uint64_t now) {
    static uint64_t last = 0;
    if (now - last < 2000000) return;
    last = now;
    static std::vector<display::FlipSample> raw;
    dev->copy_flip_log(now > 10000000 ? now - 10000000 : 0, raw);
    static const float edge[8] = { 10, 14, 20, 30, 45, 70, 120, 1e9f };
    int h[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
    for (const auto& f : raw) {
        const float ms = (float)f.gap_us / 1000.0f;
        int b = 0;
        while (ms >= edge[b]) b++;
        h[b]++;
    }
    if (getenv("KESTREL_PROF_RAWFLIPS")) {
        printf("PROF raw gaps(us):");
        const size_t n0 = raw.size() > 40 ? raw.size() - 40 : 0;
        for (size_t i = n0; i < raw.size(); i++) printf(" %u", (unsigned)raw[i].gap_us);
        printf("\n");
    }
    {
        uint32_t a[6];
        dev->take_hud_age_hist(a);
        {
        static uint64_t f0 = 0, t0p = 0;
        const uint64_t f = latency_frames_total_.load(), tn = get_time_us();
        if (t0p) printf("PROF video pictures rendered: %.1f/s\n", (double)(f - f0) * 1e6 / (double)(tn - t0p));
        f0 = f; t0p = tn;
    }
    printf("PROF OSD frame wait before commit (2 s): <5:%u <10:%u <20:%u <35:%u <60:%u more:%u ms\n", a[0], a[1], a[2], a[3], a[4], a[5]);
    }
    {
        static uint64_t cons0 = 0, sup0 = 0;
        const display::HudFrames hf = dev->hud_frames();
        const uint64_t c = hf.consumed, s = hf.superseded;
        printf("PROF OSD frames shown %llu, never shown (replaced before a flip carried them) %llu (2 s)\n",
               (unsigned long long)(c - cons0), (unsigned long long)(s - sup0));
        cons0 = c; sup0 = s;
    }
    printf("PROF frame start since last flip (2 s): <1:%d <2:%d <4:%d <8:%d <12:%d <17:%d more:%d ms\n",
           since_flip_hist_[0], since_flip_hist_[1], since_flip_hist_[2], since_flip_hist_[3], since_flip_hist_[4], since_flip_hist_[5], since_flip_hist_[6]);
    for (int& c : since_flip_hist_) c = 0;
    printf("PROF gallery frame intervals (2 s): <14:%d <19:%d <25:%d <40:%d <70:%d more:%d\n",
           gallery_dt_hist_[0], gallery_dt_hist_[1], gallery_dt_hist_[2], gallery_dt_hist_[3], gallery_dt_hist_[4], gallery_dt_hist_[5]);
    for (int& c : gallery_dt_hist_) c = 0;
    printf("PROF flips 10 s: n=%zu gaps <10:%d <14:%d <20:%d <30:%d <45:%d <70:%d <120:%d more:%d  gallery=%d frames-mode=%d\n",
           raw.size(), h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7], gallery_.active() ? 1 : 0, dev->flips_are_frames() ? 1 : 0);
    fflush(stdout);
}

// The frame just drawn is what is on the screen: copy it, then open the gallery.
// Called from render_frame after the HUD (or the idle screen) is drawn and before
// it is swapped out, so the copy is exactly what the pilot is looking at - and
// the gallery's first frame, with the live tile still filling the screen with
// this copy in it, is the same picture. The video itself stays on its own plane.
void OSD::gallery_capture_frame(int W, int H) {
    gallery_capture_ = false;
    if (gallery_.active()) return;
    gallery_snap_valid_ = canvas_->snapshot(gallery_snap_tex_, W, H);
    // Everything the first frames draw is made now, not in the middle of the
    // zoom, where building it made the first steps of the motion jump.
    gallery_prewarm();
    gallery_.open(DvrRecorder::instance().current_file());
    signal_render(prof::kWakeAnim);
}

// The gallery has closed: what it holds goes - the thumbnails (up to 24 at
// 640x360), the two screen-size textures (the copy of the screen it opened on,
// the stats screen's slow layer) and the stats history, about 40 MB at 1080p
// that stayed for the rest of the session. The next open makes them again.
void OSD::gallery_release() {
    for (auto& th : gallery_thumbs_) canvas_->free_image(th.second.tex);
    gallery_thumbs_.clear();
    canvas_->free_image(gallery_snap_tex_);
    gallery_snap_tex_ = 0;
    gallery_snap_valid_ = false;
    canvas_->free_image(stats_layer_tex_);
    stats_layer_tex_ = 0;
    stats_layer_valid_ = false;
    std::vector<StatsFrame>().swap(stats_frames_);
    std::vector<StatsFlip>().swap(stats_flips_);
    std::vector<StatsResend>().swap(stats_resends_);
    stats_frames_head_ = stats_flips_head_ = stats_resends_head_ = 0;
    stats_frames_t_ = stats_flips_t_ = stats_resends_t_ = 0;
    stats_view_window_ = -1;   // rebuilt at once from what is topped up again
}

void OSD::gallery_prewarm() {
    static const char* const words[] = {
        "GALLERY", "LIVE", "LAST FRAME", "NO VIDEO", "NO PREVIEW YET", "READING THE CARD",
        "NO RECORDINGS YET", "Receiving video", "Video stopped", "No video yet", "<", ">",
        "LEFT / RIGHT  BROWSE        ENTER  OPEN        BACK  LIVE",
        "LEFT / RIGHT  SEEK 5 S        ENTER  PAUSE        BACK  GALLERY",
        "PAUSED", "ENDED - ENTER TO REPLAY", "1 / 1", "0:00",
        "LEFT / RIGHT  BROWSE      ENTER  PLAY      DOWN  DELETE      BACK  LIVE",
        "CANCEL", "DELETE",
        "STATS", "Per-slice latency to its row lit, pacing and link, live", "LATENCY", "SMOOTH", "SHOWN/DECODED", "fps", "LOST",
        "MCS / SNR", "VIDEO", "LINK USE", "VTX TEMP", "VRX TEMP", "worst", "latency distribution",
        "Exp", "Read", "Enc", "RF", "Dec", "Disp", "ms", "I", "Mb", "link", "p50", "p99", "now", "air power", "bandwidth", "channel", "frame spacing", "a frame late",
        "0", "20", "40", "60", "80", "100", "-10 s", "-1 min", "-3 min", "WAITING FOR VIDEO",
        "frame spacing", "n/a (needs vsync)", "skipped", "resent", "RESENT", "--", "slices timelines", "slice timeline",
        "| vblank  : mid-screen", "SCREEN MODE", "CURRENT",
        "1080p", "720p",
    };
    for (const char* w : words) canvas_->cache_text(w);
}

// One frame of the gallery. False once it has closed (the HUD draws instead).
bool OSD::render_gallery(int W, int H) {
    const uint64_t now = get_time_us();
    gallery_frame_++;
    static uint64_t prev_frame_us = 0;
    const float sdt = prev_frame_us ? std::min(0.05f, (float)(now - prev_frame_us) / 1e6f) : 1.0f / 60.0f;
    if (prof::enabled() && prev_frame_us) {
        const uint64_t dt = now - prev_frame_us;
        const int b = dt < 14000 ? 0 : dt < 19000 ? 1 : dt < 25000 ? 2 : dt < 40000 ? 3 : dt < 70000 ? 4 : 5;
        gallery_dt_hist_[b]++;
    }
    if (prof::enabled()) {
        const uint64_t lf = last_flip_seen_us_.load(std::memory_order_relaxed);
        const uint64_t d = now > lf ? now - lf : 0;
        since_flip_hist_[d < 1000 ? 0 : d < 2000 ? 1 : d < 4000 ? 2 : d < 8000 ? 3 : d < 12000 ? 4 : d < 17000 ? 5 : 6]++;
    }
    prev_frame_us = now;
    // The chart scrolls with time, and a frame's start time is not when it reaches the
    // screen: it jitters by a few milliseconds, which at the chart's speed is a pixel
    // back and forth. It runs on a clock that advances by the average frame interval
    // and is only gently pulled toward the real time.
    if (stats_clock_us_ == 0 || (now > stats_clock_us_ ? now - stats_clock_us_ : stats_clock_us_ - now) > 150000) {
        stats_clock_us_ = now;
        stats_dt_us_ = 16667.0;
    } else {
        stats_dt_us_ += ((double)sdt * 1e6 - stats_dt_us_) * 0.04;
        const uint64_t nxt = stats_clock_us_ + (uint64_t)(stats_dt_us_ + 0.08 * ((double)now - (double)stats_clock_us_ - stats_dt_us_));
        stats_clock_us_ = std::max(stats_clock_us_ + 1, nxt);
    }
    const uint64_t stats_clock = stats_clock_us_;
    const bool animating = gallery_.update(now);
    const Gallery::Snapshot s = gallery_.snapshot();
    service_clip_player(s);
    if (!gallery_.active()) { gallery_release(); return false; }
    if (!s.items) return false;

    const auto& items = *s.items;
    const int n = (int)items.size();
    const int live_i = Gallery::live_index(items);
    int stats_i = -1;
    for (int i = 0; i < n; i++) if (items[i].stats) stats_i = i;
    const bool stats_sel = stats_i >= 0 && s.sel == stats_i;
    const float u = (float)H / 1080.0f;                  // 1.0 at 1080p
    const float k = s.k, pt = s.play_t;
    const float strip_a = k * (1.0f - pt);               // what belongs to the strip alone
    // The stats screen open (or opening): its live picture is the video plane
    // itself, moved into its slot - not a copy drawn here, which showed the
    // picture already on screen a frame or two later than the live view does.
    const bool pip_on_plane = stats_sel && pt > 0.003f;
    const HudTheme& th = hud_theme_current();
    const float ink[3]    = { th.text[0],  th.text[1],  th.text[2]  };
    const float quiet[3]  = { th.quiet[0], th.quiet[1], th.quiet[2] };
    const float accent[3] = { th.accent[0], th.accent[1], th.accent[2] };
    const float ground[3] = { th.ground[0], th.ground[1], th.ground[2] };
    const float data[3]   = { th.data[0],  th.data[1],  th.data[2]  };
    const float tile_bg[3] = { ground[0] * 0.55f, ground[1] * 0.55f, ground[2] * 0.55f };

    // What the live picture is doing. Read the same way the HUD reads it.
    VideoState vs;
    uint64_t last_frame_us;
    pthread_mutex_lock(&osd_mutex);
    vs = video_state_;
    last_frame_us = last_fpv_frame_us_;
    pthread_mutex_unlock(&osd_mutex);
    // TRANSITION is live too: the warp into the live picture is the HUD's, and the
    // HUD is not drawn while the gallery is open - a picture that went live while
    // the gallery was up stayed in TRANSITION, and the live tile stayed empty, until
    // Back. The HUD finishes the transition when it is drawn again.
    const bool live_pic = (vs == VideoState::LIVE || vs == VideoState::TRANSITION);
    // A picture stamped after `now` was read is fresh (the age would wrap).
    const bool live_fresh = live_pic && (now <= last_frame_us || now - last_frame_us < 1500000ULL);

    int px, py, pw, ph;
    dev->picture_rect(W, H, px, py, pw, ph);
    const Gallery::Rect full{ px + pw * 0.5f, py + ph * 0.5f, (float)pw, (float)ph };

    // ---- pixels, y up, premultiplied alpha ----
    canvas_->viewport(W, H);
    canvas_->unclip();
    canvas_->blend_over();
    const float mvp[16] = { 2.0f / W, 0, 0, 0,  0, 2.0f / H, 0, 0,  0, 0, 1, 0,  -1, -1, 0, 1 };
    canvas_->set_transform(mvp);
    canvas_->set_fade(1.0f);

    // The charts' coloured triangles, gathered here and drawn in one go: x, y, then the
    // premultiplied colour, per vertex, as a single strip (flush() in the stats code builds
    // it). Anything drawn the ordinary way first draws what is gathered, so the order of
    // drawing is the order of the code.
    std::vector<float> fbatch;
    auto gflush = [&]() {
        if (fbatch.empty()) return;
        canvas_->triangles(fbatch.data(), (int)(fbatch.size() / 6), mvp, true);
        fbatch.clear();
    };
    // Everything below is laid out from the top left with y down; these turn it
    // into GL's y up at the last step.
    auto fill = [&](float x, float y, float w, float h, const float* c, float a) {
        if (a <= 0.003f || w <= 0 || h <= 0) return;
        gflush();
        const float gy = H - (y + h);
        const float v[] = { x, gy, 0, 0, 0,  x + w, gy, 0, 1, 0,  x, gy + h, 0, 0, 1,  x + w, gy + h, 0, 1, 1 };
        // The shader multiplies (colour, alpha) by alpha: pre-scale the colour so
        // what lands is (c * a, a), a plain premultiplied fill.
        const float sa = std::sqrt(a);
        canvas_->solid_quad(v, c[0] * sa, c[1] * sa, c[2] * sa, sa);
    };
    auto tex_quad = [&](render::ImageId tex, const Gallery::Rect& r, float a) {
        if (!tex || a <= 0.003f) return;
        gflush();
        const float x = r.x - r.w * 0.5f, gy = H - (r.y + r.h * 0.5f);
        const float v[] = { x, gy, 0, 0, 1,  x + r.w, gy, 0, 1, 1,  x, gy + r.h, 0, 0, 0,  x + r.w, gy + r.h, 0, 1, 0 };
        canvas_->image_quad(tex, v, 1, 1, 1, a);
    };
    auto ext_quad = [&](const Gallery::Rect& r, render::ImageId ext_tex) {
        if (!canvas_->video_supported() || !ext_tex) return;
        gflush();
        const float x = r.x - r.w * 0.5f, gy = H - (r.y + r.h * 0.5f);
        const float v[] = { x, gy, 0, 0, 1,  x + r.w, gy, 0, 1, 1,  x, gy + r.h, 0, 0, 0,  x + r.w, gy + r.h, 0, 1, 0 };
        canvas_->video_quad(ext_tex, v, mvp, 0.0f);
        canvas_->set_transform(mvp);
    };
    // The copy of the screen, premultiplied as the OSD plane holds it, drawn
    // over the rectangle r (centre-based, y down) that the whole screen maps to.
    auto pm_quad = [&](render::ImageId tex, const Gallery::Rect& r, float a) {
        if (!tex) return;
        gflush();
        const float x = r.x - r.w * 0.5f, gy = H - (r.y + r.h * 0.5f);
        const float v[] = { x, gy, 0, 0, 0,  x + r.w, gy, 0, 1, 0,  x, gy + r.h, 0, 0, 1,  x + r.w, gy + r.h, 0, 1, 1 };
        canvas_->copy_quad(tex, v, mvp, a);
        canvas_->set_transform(mvp);
    };
    auto snap_quad = [&](const Gallery::Rect& r, float a) { pm_quad(gallery_snap_tex_, r, a); };
    // align: 0 left, 1 centre, 2 right of x. `baseline` is where the letters sit.
    auto text = [&](const std::string& str, float x, float baseline, float font_px, int align,
                    const float* c, float a) {
        if (str.empty() || a <= 0.003f) return;
        gflush();
        const float scale = font_px * 1.6f;                 // the texture is drawn at 40 px in 64
        canvas_->text_quad(str.c_str(), x, H - (baseline + 0.25f * scale), scale, align, c, a);
    };
    auto text_width = [&](const std::string& str, float font_px) {
        return canvas_->text_width(str.c_str(), font_px * 1.6f);
    };
    auto pill = [&](const std::string& str, float x, float y, float font_px, const float* bg, float bg_a,
                    const float* fg, float a) {
        const float pad = 0.5f * font_px, w = text_width(str, font_px) + 2 * pad, h = font_px * 1.7f;
        fill(x, y, w, h, bg, bg_a * a);
        text(str, x + pad, y + h * 0.5f + font_px * 0.36f, font_px, 0, fg, a);
        return w;
    };
    auto ring = [&](const Gallery::Rect& r, float t, const float* c, float a) {
        const float x = r.x - r.w * 0.5f, y = r.y - r.h * 0.5f;
        fill(x - t, y - t, r.w + 2 * t, t, c, a);
        fill(x - t, y + r.h, r.w + 2 * t, t, c, a);
        fill(x - t, y, t, r.h, c, a);
        fill(x + r.w, y, t, r.h, c, a);
    };

    // ---- the stats screen and its tile ----
    // The screen is laid out in a 680 x 383 box and scaled to whatever rectangle it is
    // drawn in, so one piece of code draws it full screen and while it grows out of
    // (or shrinks back into) its tile on the strip.
    //
    // It is drawn in two layers. What only changes when its numbers do (twice a second)
    // or when a scale moves - the text, the axes, the legend, the histogram - goes into
    // a texture of its own that is used as it is until then; what moves with time - the
    // charts - is drawn every frame, as one batch of coloured triangles. A frame that
    // drew all of it, every time, took ~10 ms, and one that is not done well before the
    // next video flip misses it and reaches the screen a whole frame late.
    static const float kStageCol[StatsFrame::kStages][3] = {
        {1.00f, 0.42f, 0.42f}, {0.10f, 0.83f, 0.64f},
        {0.95f, 0.79f, 0.30f}, {1.00f, 0.54f, 0.30f} };
    static const char* const kWinTime[5]   = { "-2 s", "-5 s", "-10 s", "-1 min", "-3 min" };
    float stats_fr = 0.0f;       // how far the chart has scrolled past its last rebuild, in columns
    const float lime[3]  = { 0.70f, 1.00f, 0.00f };
    const float violet[3] = { 0.78f, 0.58f, 1.00f };   // the air unit's TX power
    const float amber[3] = { 0.95f, 0.79f, 0.30f };
    const float red[3]   = { 1.00f, 0.30f, 0.30f };
    const float magenta[3] = { 1.00f, 0.42f, 0.86f };  // blocks the air radio sent again
    const float white[3] = { 1.0f, 1.0f, 1.0f };
    const float panel[3] = { ground[0] * 0.45f, ground[1] * 0.45f, ground[2] * 0.45f };

    // Shapes are built as positions in vb, then given a colour and appended to the batch
    // (see gflush) by flush(): rectangles (six vertices each) and strips alike.
    std::vector<float> vb;
    auto flush = [&](ShapeMode mode, const float* c, float a) {
        if (a > 0.003f && vb.size() >= 15) {
            const float r = c[0] * a, g = c[1] * a, bl = c[2] * a;      // premultiplied
            auto push = [&](const float* p) {
                fbatch.push_back(p[0]); fbatch.push_back(p[1]);
                fbatch.push_back(r); fbatch.push_back(g); fbatch.push_back(bl); fbatch.push_back(a);
            };
            // Joined to what the batch holds by degenerate triangles: the last vertex again,
            // and the first of the new piece.
            auto join = [&](const float* p) {
                if (fbatch.empty()) return;
                const size_t n = fbatch.size();
                for (int k = 0; k < 6; k++) fbatch.push_back(fbatch[n - 6 + k]);
                push(p);
            };
            if (mode == kTriangles) {         // rectangles: TL TR BL TR BR BL
                for (size_t i = 0; i + 30 <= vb.size(); i += 30) {
                    const float* q = &vb[i];
                    join(q);
                    push(q); push(q + 5); push(q + 10); push(q + 20);
                }
            } else {                            // one triangle strip
                join(&vb[0]);
                for (size_t i = 0; i + 5 <= vb.size(); i += 5) push(&vb[i]);
            }
        }
        vb.clear();
    };
    auto vtx = [&](float x, float y_down) {
        vb.push_back(x); vb.push_back((float)H - y_down); vb.push_back(0); vb.push_back(0); vb.push_back(0);
    };
    auto rect_v = [&](float x, float y, float w, float h) {
        vtx(x, y); vtx(x + w, y); vtx(x, y + h); vtx(x + w, y); vtx(x + w, y + h); vtx(x, y + h);
    };
    auto dashed_h = [&](float xa, float xb, float y, float t, float dash, float gap) {
        for (float x = xa; x < xb; x += dash + gap) rect_v(x, y - t * 0.5f, std::min(dash, xb - x), t);
    };
    auto dashed_v = [&](float x, float ya, float yb, float t, float dash, float gap) {
        for (float y = ya; y < yb; y += dash + gap) rect_v(x - t * 0.5f, y, t, std::min(dash, yb - y));
    };

    // Positions in the screen's box, shared by the two layers.
    const float kx0 = 42, kx1 = 418, kchY = 84, kchH = 128, kbase = kchY + kchH;   // latency chart
    const float klb = 300, klh = 46;                                              // link lane, under the chart
    const float krow = klb + 6, krh = 11, krp = 13;                               // link settings rows under it (MCS, channel, bandwidth, power)
    const float khx = 464, khy = 156, khw = 208, khh = 56;                        // histogram

    // ---- the layer that changes twice a second ----
    auto stats_layer_static = [&](float ox, float oy, float m, float A) {
        const StatsView& sh = stats_shown_;
        const int wi = sh.window_s >= 180 ? 4 : sh.window_s >= 60 ? 3 : sh.window_s >= 10 ? 2 : sh.window_s >= 5 ? 1 : 0;
        auto X = [&](float a) { return ox + a * m; };
        auto Yd = [&](float a) { return oy + a * m; };
        const float fs = m * 0.8f;                  // font px per font unit of the 680 x 383 box
        char b[96];
        fill(ox, oy, 680.0f * m, 383.0f * m, panel, A);

        // header: the figures that say how the picture is doing (the latency
        // is in the right column, over its distribution). The left column is
        // one edge top to bottom, the charts' (kx0): the header, its second
        // row, the charts, their titles and keys; axis figures and units sit
        // in the margin left of it, right-aligned.
        auto chip = [&](float x, const char* label, const char* val) {
            text(label, X(x), Yd(16), 11 * fs, 0, quiet, A);
            text(val, X(x), Yd(40), 16 * fs, 0, ink, A);
        };
        // Pictures a second, now (not the window's average): shown, of those
        // decoded - the ones overtaken before their refresh are never shown.
        snprintf(b, sizeof(b), "%.0f/%.0f", sh.fps_now, sh.fps_dec_now);
        chip(kx0, "SHOWN/DECODED", b);
        text("fps", X(kx0) + text_width(b, 16 * fs) + 3 * m, Yd(40), 10 * fs, 0, quiet, A);
        snprintf(b, sizeof(b), "%.1f", sh.video_now);      // the video's, Mbps
        chip(130, "BITRATE", b);
        text("Mbps", X(130) + text_width(b, 16 * fs) + 3 * m, Yd(40), 10 * fs, 0, quiet, A);
        text("SMOOTH", X(190), Yd(16), 11 * fs, 0, quiet, A);
        // The pictures shown on target (the frame spacing below).
        fill(X(190), Yd(28), 9 * m, 9 * m, !sh.pacing ? quiet : sh.on_target_pct >= 99.0f ? lime : sh.on_target_pct >= 95.0f ? amber : red, A);
        if (sh.pacing) snprintf(b, sizeof(b), "%.1f%%", sh.on_target_pct); else snprintf(b, sizeof(b), "--");
        text(b, X(204), Yd(40), 16 * fs, 0, ink, A);
        if (sh.freq_mhz > 0) snprintf(b, sizeof(b), "%d / %d", ar_mcs_label(sh.mcs_now), (int)sh.snr_now);
        else snprintf(b, sizeof(b), "--");
        chip(262, "MCS / SNR", b);
        // The channel, how wide the video link is on it now, and the radio's
        // TDD frame (a picture waits for its video blocks in it).
        if (sh.freq_mhz > 0) snprintf(b, sizeof(b), "%d", sh.freq_mhz); else snprintf(b, sizeof(b), "--");
        chip(338, "CHANNEL", b);
        float cx = X(338) + text_width(b, 16 * fs);
        if (sh.freq_mhz > 0 && sh.bw_idx >= 0) {
            char w[24];
            snprintf(w, sizeof(w), "%s MHz", gnd::bw_step_label(sh.bw_idx));
            text(w, cx + 4 * m, Yd(40), 11 * fs, 0, quiet, A);
            cx += 4 * m + text_width(w, 11 * fs);
        }
        if (sh.freq_mhz > 0 && sh.frame_us > 0) {
            char w[24];
            snprintf(w, sizeof(w), "%.2f ms", sh.frame_us / 1000.0f);
            text("RF FRAME", cx + 8 * m, Yd(16), 11 * fs, 0, quiet, A);
            text(w, cx + 8 * m, Yd(40), 11 * fs, 0, ink, A);
        }
        // A second row under them, a label and its value each: the link's use
        // and losses from the left edge, the two units' temperatures to the
        // charts' right edge (kx1).
        {
            const float rf2 = 10 * fs;
            auto fig = [&](float x, const char* label, const char* val, const float* col = nullptr) {
                text(label, X(x), Yd(62), rf2, 0, quiet, A);
                text(val, X(x + text_width(label, rf2) / m + 3), Yd(62), rf2, 0, col ? col : ink, A);
            };
            // A temperature, coloured as it nears what the unit can take (90 C,
            // the HUD's placeholder limit); -- when there is none. Ending at
            // right; where it starts is returned.
            auto temp = [&](float right, const char* label, float c) {
                char v[16];
                if (c < 0) snprintf(v, sizeof(v), "--"); else snprintf(v, sizeof(v), "%.0f C", c);
                const float x = right - (text_width(label, rf2) + text_width(v, rf2)) / m - 3;
                fig(x, label, v, c < 0 ? nullptr : c >= 90 ? red : c >= 80 ? amber : ink);
                return x;
            };
            snprintf(b, sizeof(b), "%.0f%%", sh.link_use);
            fig(kx0, "LINK USE", b);
            snprintf(b, sizeof(b), "%u", (unsigned)sh.lost_total);
            fig(104, "LOST", b);
            // Blocks the air radio sent again in the window (Open8030 at both
            // ends), and the frames it stalled in, if any.
            {
                const float rx = 104 + (text_width("LOST", rf2) + text_width(b, rf2)) / m + 3 + 16;
                if (!sh.resend_known) snprintf(b, sizeof(b), "--");
                else if (sh.stall_frames) snprintf(b, sizeof(b), "%u, %u stalled", (unsigned)sh.resent_blocks, (unsigned)sh.stall_frames);
                else snprintf(b, sizeof(b), "%u", (unsigned)sh.resent_blocks);
                fig(rx, "RESENT", b, sh.resend_known && sh.stall_frames ? red : nullptr);
            }
            const float vrx = temp(kx1, "VRX TEMP", sh.vrx_temp_c);
            temp(vrx - 16, "VTX TEMP", sh.vtx_temp_c);
        }

        // the latency chart's axes
        const float mx = stats_ymax_;
        auto Yl = [&](float ms) { return Yd(kbase - std::min(ms, mx) / mx * kchH); };
        // A line and a label every 5 ms, the tens a little stronger.
        const int ms_top = (int)(mx + 0.01f);
        for (int ms = 5; ms <= ms_top; ms += 5)
            if (ms % 10) dashed_h(X(kx0), X(kx1), Yl((float)ms), 0.8f * m, 3 * m, 5 * m);
        flush(kTriangles, data, 0.12f * A);
        for (int ms = 10; ms <= ms_top; ms += 10)
            dashed_h(X(kx0), X(kx1), Yl((float)ms), 1.0f * m, 3 * m, 5 * m);
        flush(kTriangles, data, 0.25f * A);
        for (int ms = 0; ms <= ms_top; ms += 5) {
            snprintf(b, sizeof(b), "%d", ms);
            text(b, X(kx0 - 5), Yl((float)ms) + 3.2f * m, 8.5f * fs, 2, quiet, A);
        }
        text("ms", X(kx0 - 5), Yd(kchY - 6), 11 * fs, 2, quiet, A);    // the axis's unit, over it
        text("I", X(kx0 - 5), Yd(kbase + 13), 11 * fs, 2, quiet, A);
        // Frame spacing, one line of words over the chart: each picture
        // shown by how long after the one before it went up, against the
        // source's spacing S (gallery_stats.hpp) - on target (S +- 0.3 ms),
        // early, late (up to 1.5 S), a frame late (about 2 S) and later.
        {
            float x = X(kx0);
            auto put = [&](const char* t, const float* col) { text(t, x, Yd(kchY - 6), 9 * fs, 0, col, A); x += text_width(t, 9 * fs) + 7 * m; };
            put("frame spacing", quiet);
            if (sh.pacing && sh.sp_n && sh.sp_src_ms > 0) {
                const float n = (float)sh.sp_n;
                auto pct = [&](uint32_t c) { return 100.0f * (float)c / n; };
                snprintf(b, sizeof(b), "on target %.1f%%", sh.on_target_pct);
                put(b, ink);
                snprintf(b, sizeof(b), "early %.1f%%   late %.1f%%   a frame late %.1f%%   later %.1f%%   at %.0f fps",
                         pct(sh.sp[0] + sh.sp[1]), pct(sh.sp[3] + sh.sp[4]), pct(sh.sp[5]), pct(sh.sp[6] + sh.sp[7]),
                         1000.0f / sh.sp_src_ms);
                put(b, quiet);
            } else {
                put("n/a (needs vsync)", quiet);
            }
        }
        // What the stems over the chart are, and the ticks along its top.
        {
            const float kw = text_width("keyframe", 11 * fs) / m;
            text("keyframe", X(kx1), Yd(kchY + 14), 11 * fs, 2, quiet, A);
            fill(X(kx1 - kw - 8.5f), Yd(kchY + 14 - 7), 1.0f * m, 7 * m, amber, 0.7f * A);
            fill(X(kx1 - kw - 11), Yd(kchY + 14 - 10.5f), 6 * m, 4 * m, amber, A);
            const float sx = kx1 - kw - 20, sw = text_width("skipped", 11 * fs) / m;
            text("skipped", X(sx), Yd(kchY + 14), 11 * fs, 2, quiet, A);
            fill(X(sx - sw - 6), Yd(kchY + 14 - 8), 1.6f * m, 8 * m, red, A);
            if (sh.resend_known) {      // the ticks up from the chart's foot
                const float rx = sx - sw - 20;
                text("resent", X(rx), Yd(kchY + 14), 11 * fs, 2, quiet, A);
                fill(X(rx - text_width("resent", 11 * fs) / m - 6), Yd(kchY + 14 - 8), 1.6f * m, 8 * m, magenta, A);
            }
        }

        // the link lane: what it means, said in words - the scale in Mbps (a line at the
        // top, one halfway) and a key with the numbers as they are now
        const float lmx = stats_lmax_;
        auto Yk = [&](float mbps) { return Yd(klb - std::min(mbps, lmx) / lmx * klh); };
        {
            // A step every 5 Mbps (every 10 or 20 once the scale is too big for the lane to
            // hold that many labels), the round ones a little stronger.
            // (The lane is 46 high: a line every 10 Mbps, a figure every 20.)
            const int step = lmx <= 40.5f ? 10 : lmx <= 80.5f ? 20 : 40;
            for (int mb = step; mb <= (int)(lmx + 0.5f); mb += step)
                if (mb % 20) dashed_h(X(kx0), X(kx1), Yk((float)mb), 0.8f * m, 3 * m, 5 * m);
            flush(kTriangles, quiet, 0.2f * A);
            for (int mb = step; mb <= (int)(lmx + 0.5f); mb += step)
                if (mb % 20 == 0) dashed_h(X(kx0), X(kx1), Yk((float)mb), 1.0f * m, 3 * m, 5 * m);
            flush(kTriangles, quiet, 0.4f * A);
            text("Mbps", X(kx0 - 5), Yd(klb - klh - 7), 11 * fs, 2, quiet, A);   // the axis's unit, over it
            for (int mb = 0; mb <= (int)(lmx + 0.5f); mb += 2 * step) {
                snprintf(b, sizeof(b), "%d", mb);
                text(b, X(kx0 - 5), Yk((float)mb) + 3.2f * m, 9 * fs, 2, quiet, A);
            }
        }
        {
            float kx = kx0;
            // Names only: the figures are where the lines end.
            auto key = [&](const char* label, const float* col, int shape) {
                // shape 0: a filled swatch (an area), 1: a line, 2: a tick
                if (shape == 0)      fill(X(kx), Yd(klb - klh - 15), 10 * m, 8 * m, col, 0.55f * A);
                else if (shape == 1) fill(X(kx), Yd(klb - klh - 11.5f), 10 * m, 1.6f * m, col, A);
                else                 fill(X(kx + 4), Yd(klb - klh - 16), 2.4f * m, 9 * m, col, A);
                text(label, X(kx + 14), Yd(klb - klh - 7), 11 * fs, 0, ink, A);
                kx += 14 + text_width(label, 11 * fs) / m + 4 + 14;
            };
            key("video rate", data, 0);
            key("link capacity", white, 1);
            key("lost pictures", red, 2);
            key("distance", violet, 1);
        }
        {
            // Each line carries its figure where it ends, with its unit as the
            // bandwidth's does, pushed down if it meets the one above. "Mb", not
            // "Mbps": "44.9 Mb" ends before the right column, "31.4 Mbps" did not.
            // The distance's too, on its own scale (the right axis, below).
            const float dmx = std::max(1.0f, stats_dmax_);
            struct Fig { float y; char t[24]; const float* col; } fg[3];
            int nf = 0;
            fg[nf].y = Yk(std::max(sh.link_now, 0.0f)) + 4 * m; fg[nf].col = white;
            snprintf(fg[nf++].t, sizeof(fg[0].t), "%.1f Mb", std::max(sh.link_now, 0.0f));
            fg[nf].y = Yk(std::max(sh.video_now, 0.0f)) + 4 * m; fg[nf].col = data;
            snprintf(fg[nf++].t, sizeof(fg[0].t), "%.1f Mb", std::max(sh.video_now, 0.0f));
            if (sh.dist_now >= 0) {
                fg[nf].y = Yd(klb - std::min((float)sh.dist_now, dmx) / dmx * klh) + 4 * m; fg[nf].col = violet;
                snprintf(fg[nf++].t, sizeof(fg[0].t), "%d m", sh.dist_now);
            }
            std::sort(fg, fg + nf, [](const Fig& a, const Fig& b) { return a.y < b.y; });
            // Pushed down where they meet; the last one no lower than the lane's foot, the others up from it.
            for (int i = 1; i < nf; i++) fg[i].y = std::max(fg[i].y, fg[i - 1].y + 12 * m);
            float foot = Yd(klb) + 4 * m;
            for (int i = nf - 1; i >= 0; i--) { fg[i].y = std::min(fg[i].y, foot); foot = fg[i].y - 12 * m; }
            for (int i = 0; i < nf; i++) text(fg[i].t, X(kx1 + 4), fg[i].y, 11 * fs, 0, fg[i].col, A);
            // The right axis: the distance's scale, at the top and halfway, inside the lane's right edge.
            char db[16];
            snprintf(db, sizeof(db), "%d m", (int)std::lround(dmx));
            text(db, X(kx1 - 2), Yd(klb - klh) + 9 * m, 9 * fs, 2, violet, 0.85f * A);
            snprintf(db, sizeof(db), "%d", (int)std::lround(dmx / 2));
            text(db, X(kx1 - 2), Yd(klb - klh * 0.5f) + 3.2f * m, 9 * fs, 2, violet, 0.85f * A);
        }
        text(kWinTime[wi], X(kx0), Yd(370), 11 * fs, 0, quiet, A);
        text("now", X(kx1), Yd(370), 11 * fs, 2, quiet, A);

        // right column, under the live picture: the latency's distribution
        // (its p50 and p99 are under the slices' table, per slice)
        // The screen, under the live picture: its mode as it is named
        // (1080p@120), then the refresh it runs at now.
        if (sh.screen_w > 0) {
            const float sf = 10 * fs, y = Yd(140.5f);
            if (sh.screen_mode_hz > 0) snprintf(b, sizeof(b), "%dp@%ld", sh.screen_h, std::lround(sh.screen_mode_hz));
            else snprintf(b, sizeof(b), "%dp", sh.screen_h);
            float x = X(khx);
            text("SCREEN MODE", x, y, sf, 0, quiet, A);
            x += text_width("SCREEN MODE", sf) + 3 * m;
            text(b, x, y, sf, 0, ink, A);
            x += text_width(b, sf) + 10 * m;
            if (sh.screen_hz > 0) {
                snprintf(b, sizeof(b), "%.1f Hz", sh.screen_hz);
                text("CURRENT", x, y, sf, 0, quiet, A);
                text(b, x + text_width("CURRENT", sf) + 3 * m, y, sf, 0, ink, A);
            }
        }
        text("latency distribution", X(khx), Yd(khy - 4), 11 * fs, 0, quiet, A);
        {
            uint32_t hm = 1;
            for (int i = 0; i < StatsView::kBins; i++) hm = std::max(hm, sh.hist[i]);
            const float bw = khw / (float)StatsView::kBins;
            for (int pass = 0; pass < 2; pass++) {
                for (int i = 0; i < StatsView::kBins; i++) {
                    const bool tail = (float)((i + 1) * 2) > sh.p99;
                    if (!sh.hist[i] || tail != (pass == 1)) continue;
                    const float bh = (float)sh.hist[i] / (float)hm * khh;
                    rect_v(X(khx + (float)i * bw), Yd(khy + khh - bh), (bw - 1.0f) * m, bh * m);
                }
                flush(kTriangles, pass ? amber : data, 0.65f * A);
            }
            rect_v(X(khx), Yd(khy + khh), khw * m, 0.8f * m);
            // a tick and a label every 5 ms
            for (int ms = 0; ms <= 60; ms += 5)
                rect_v(X(khx + (float)ms / 60.0f * khw) - 0.5f * m, Yd(khy + khh), 1.0f * m, (ms % 20 ? 3.0f : 5.0f) * m);
            flush(kTriangles, quiet, 0.6f * A);
            for (int ms = 0; ms <= 60; ms += 5) {
                snprintf(b, sizeof(b), "%d", ms);
                text(b, X(khx + (float)ms / 60.0f * khw), Yd(khy + khh + 13), 9.5f * fs, ms == 60 ? 2 : ms == 0 ? 0 : 1, quiet, A);
            }
        }
        // The slices' timelines, under the distribution: each slice on its own
        // row, on one timeline from the capture of the picture's first row - a
        // slice starts where its own first row was captured - through its
        // stages to its rows lit, each stage as long as its median; each piece
        // carries its ms where it fits. Before a slice's start, in blue-grey,
        // the exposure that ends at its first row's capture: the timeline's 0
        // is where the first slice's exposure starts (the light in it is half
        // of that older on average). Enc is
        // split: the sensor reading the
        // slice's rows first, in its colour halfway to white, then the rest
        // (ISP, scaling, the encoder) - when the air unit says its readout.
        // Dec is split: its wait first, in its
        // colour halfway to white - the slice idle, arrived but not yet in the
        // decoder (queued, or the rest of the picture to come when whole
        // pictures are decoded) - then the decoder's work on it. Disp is one
        // piece, decoded to its rows lit: the frame to start, then the scan-out
        // sending the rows above it (none for the top slice, ~2 ms for one
        // starting mid-screen at 240 Hz) - waiting either way, nothing done to
        // the slice itself. It always shows, at least a sliver. Under the bars
        // a table: the exposure (Exp), Enc's two parts as rows (Read, Enc), the
        // rest of the stages, then the latency's p50 and p99, per slice
        // (the first and the last). Without per-slice
        // timing, one bar of the slowest slice's stages. Over the bars, faint
        // lines at the screen's vblanks - the one that showed the first slice
        // (its frame's start, median) and every refresh before and after it -
        // and dotted ones where each refresh's scan-out reaches mid-screen (as
        // the last slice's rows were lit, else half a refresh on).
        {
            const float bx0 = 474, bx1 = 674;               // the bars
            const float vf = 8 * fs, tf = 7.5f * fs;        // the figures' sizes: on the bars, in the table
            // the table's columns, one a slice (two at most): their right edges
            const float cx[2] = { 572, 652 };
            auto pale_of = [&](int i, float* c) {
                for (int q = 0; q < 3; q++) c[q] = 0.5f + 0.5f * kStageCol[i][q];
            };
            auto fits = [&](const char* t, float w) { return text_width(t, vf) / m + 1.0f <= w; };
            static const float kExpCol[3] = { 0.60f, 0.68f, 0.82f };   // exposure: blue-grey
            float tz = 0;          // where the timeline starts, ms from row 0's capture (<= 0): its 0
            // one piece of a bar, its ms on it if they fit
            auto piece = [&](float x, float w, float y, float bh, const float* col, float ms) {
                fill(X(x), Yd(y), w * m, bh * m, col, A);
                snprintf(b, sizeof(b), "%.1f", ms);
                if (ms >= 0.05f && fits(b, w))
                    text(b, X(x + 0.5f * w), Yd(y + 0.5f * bh + 3.0f), vf, 1, panel, A);
            };
            // one bar: start (ms on the timeline), stages, waits, the exposure
            // before it; k px per ms
            auto bar = [&](float y, float bh, float t0, const float* st, const float* wt, float ex, float k) {
                float x = bx0 + (t0 - tz) * k;
                if (ex * k > 0.2f) {
                    piece(x - ex * k, ex * k, y, bh, kExpCol, ex);
                    fill(X(x) - 0.3f * m, Yd(y), 0.6f * m, bh * m, panel, A);
                }
                for (int i = 0; i < StatsFrame::kStages; i++) {
                    const bool disp = i == StatsFrame::kStages - 1;
                    if (st[i] < 0.05f && !disp) continue;
                    // Disp in one piece, at least a sliver
                    const float w = disp ? 0.0f : std::min(wt[i], st[i]);
                    float pale[3];
                    pale_of(i, pale);
                    const float ww = w * k;
                    const float aw = std::max((st[i] - w) * k, disp ? 1.6f : 0.0f);
                    if (ww > 0.2f) piece(x, ww, y, bh, pale, w);
                    if (aw > 0.2f) piece(x + ww, aw, y, bh, kStageCol[i], st[i] - w);
                    x += ww + aw;
                    // a dark line between stages, so a short one still reads as its own
                    if (!disp) fill(X(x) - 0.3f * m, Yd(y), 0.6f * m, bh * m, panel, A);
                }
            };
            // the screen's vblanks over the bars: every refresh from v0 (ms on the
            // timeline), from y down h, faint; dotted where the scan-out is mid
            // screen (mid ms after each); what they are at the title's right
            auto vblanks = [&](float v0, float mid, float end, float k, float y, float h) {
                const float P = sh.refresh_ms;
                if (P < 0.5f) return;
                if (mid <= 0 || mid >= P) mid = 0.5f * P;
                const float a0 = v0 - std::floor((v0 - tz) / P) * P;     // the first at or after the start
                for (float t = a0; t <= end + 0.01f; t += P)
                    fill(X(bx0 + (t - tz) * k) - 0.2f * m, Yd(y), 0.4f * m, h * m, ink, 0.3f * A);
                for (float t = a0 + mid - (a0 + mid - tz > P ? P : 0); t <= end + 0.01f; t += P)
                    for (float d = 0; d < h; d += 2.5f)
                        fill(X(bx0 + (t - tz) * k) - 0.2f * m, Yd(y + d), 0.4f * m, std::min(1.2f, h - d) * m, ink,
                             0.3f * A);
                text("| vblank  : mid-screen", X(bx1), Yd(240), 8 * fs, 2, quiet, A);
            };
            // ticks every 5 ms under the bars, a figure every 10
            auto axis = [&](float y, float end, float k) {
                fill(X(bx0), Yd(y), (bx1 - bx0) * m, 0.5f * m, quiet, 0.6f * A);
                // from the timeline's start (the first exposure's)
                for (int t = 0; (float)t <= end - tz; t += 5) {
                    fill(X(bx0 + t * k) - 0.3f * m, Yd(y), 0.6f * m, (t % 10 ? 2.0f : 3.0f) * m, quiet, 0.8f * A);
                    if (t % 10) continue;
                    snprintf(b, sizeof(b), "%d", t);
                    text(b, X(bx0 + t * k), Yd(y + 8), tf, t ? 1 : 0, quiet, A);
                }
                text("ms", X(bx1), Yd(y + 8), tf, 2, quiet, A);
            };
            // the table: a column per slice given (two at most), each stage's
            // time, then the latency's p50 and p99 (p50, p99: one per column)
            auto table = [&](const SliceStages* q, int nq, const char* h1, const char* h2,
                             const float* p50, const float* p99) {
                const char* hs[2] = { h1, h2 };
                for (int c = 0; c < nq; c++) text(hs[c], X(cx[c]), Yd(306), tf, 2, ink, A);
                // The exposure before it (blue-grey, as on the bars), then Enc in
                // two rows: the sensor reading the slice's rows (pale, as on the
                // bars) and the rest of it. -- for what the air unit does not say.
                static const char* const kRow[6] = { "Exp", "Read", "Enc", "RF", "Dec", "Disp" };
                for (int r = 0; r < 6; r++) {
                    const int i = r >= 2 ? r - 2 : 0;        // the stage the row is of
                    const float y = 314 + r * 7.0f;
                    float col[3] = { kStageCol[i][0], kStageCol[i][1], kStageCol[i][2] };
                    if (r == 0) for (int j = 0; j < 3; j++) col[j] = kExpCol[j];
                    if (r == 1) pale_of(0, col);
                    fill(X(464), Yd(y - 5), 5 * m, 5 * m, col, A);
                    text(kRow[r], X(472), Yd(y), tf, 0, ink, A);
                    for (int c = 0; c < nq; c++) {
                        const float rd = std::min(q[c].enc_read, q[c].enc);
                        const float v[6] = { q[c].exp, rd, q[c].enc - rd, q[c].rf, q[c].dec, q[c].disp };
                        if (r <= 1 && v[r] <= 0.0f) snprintf(b, sizeof(b), "--");
                        else snprintf(b, sizeof(b), "%.1f", v[r]);
                        text(b, X(cx[c]), Yd(y), tf, 2, ink, A);
                    }
                }
                // Under them, each column's latency from its first row's capture
                // to those rows lit (the Exp row is before it, not in it): the
                // window's median and p99.
                fill(X(464), Yd(353), (bx1 - 464) * m, 0.5f * m, quiet, 0.6f * A);
                static const char* const kTot[2] = { "p50", "p99" };
                for (int r = 0; r < 2; r++) {
                    const float y = 360 + r * 7.0f;
                    text(kTot[r], X(472), Yd(y), tf, 0, ink, A);
                    for (int c = 0; c < nq; c++) {
                        snprintf(b, sizeof(b), "%.1f", r ? p99[c] : p50[c]);
                        text(b, X(cx[c]), Yd(y), tf, 2, ink, A);
                    }
                }
            };
            const int ns = sh.nslices >= 2 ? std::min(sh.nslices, kLatSlices) : 0;
            if (ns) {
                float end = 0;
                for (int r = 0; r < ns; r++) {
                    const SliceStages& q = sh.sl_p50[r];
                    end = std::max(end, q.off + q.enc + q.rf + q.dec + q.disp);
                }
                text("slices timelines", X(464), Yd(240), 11 * fs, 0, quiet, A);
                // the exposures before the slices' starts: the timeline from the earliest
                for (int r = 0; r < ns; r++) tz = std::min(tz, sh.sl_p50[r].off - sh.sl_p50[r].exp);
                if (end > 0.05f) {
                    const float k = (bx1 - bx0) / (end - tz);
                    const float step = 36.0f / (float)ns, bh = step - 4.0f;
                    for (int r = 0; r < ns; r++) {
                        const SliceStages& q = sh.sl_p50[r];
                        const float st[StatsFrame::kStages] = { q.enc, q.rf, q.dec, q.disp };
                        // Enc's pale part is the sensor reading the rows, not a wait
                        const float wt[StatsFrame::kStages] = { q.enc_read, 0, q.dec_wait, q.disp_wait };
                        const float y = 244 + r * step;
                        snprintf(b, sizeof(b), "%d", r + 1);
                        text(b, X(464), Yd(y + 0.5f * bh + 3.0f), vf, 0, quiet, A);
                        bar(y, bh, q.off, st, wt, q.exp, k);
                    }
                    const SliceStages& q0 = sh.sl_p50[0], &qn = sh.sl_p50[ns - 1];
                    vblanks(q0.off + q0.enc + q0.rf + q0.dec + q0.disp_wait, qn.disp - qn.disp_wait, end, k, 242,
                            step * ns + 1);
                    axis(282, end, k);
                    const SliceStages cols[2] = { sh.sl_p50[0], sh.sl_p50[ns - 1] };
                    char h2[16];
                    snprintf(h2, sizeof(h2), "slice %d", ns);
                    const float p50s[2] = { sh.slice_p50[0], sh.slice_p50[ns - 1] };
                    const float p99s[2] = { sh.slice_p99[0], sh.slice_p99[ns - 1] };
                    table(cols, 2, "slice 1", h2, p50s, p99s);
                }
            } else {
                float tot = 0, st[StatsFrame::kStages], wt[StatsFrame::kStages];
                for (int i = 0; i < StatsFrame::kStages; i++) {
                    st[i] = sh.stage_p50[i];
                    wt[i] = sh.wait_p50[i];
                    tot += st[i];
                }
                // A picture of one slice: its exposure before it and the sensor
                // reading its rows (Enc's pale part), as the air unit says them.
                const bool one_slice = sh.nslices == 1;
                const float ex = one_slice ? sh.sl_p50[0].exp : 0.0f;
                if (one_slice) { wt[0] = std::min(sh.sl_p50[0].enc_read, st[0]); tz = -ex; }
                text("slice timeline", X(464), Yd(240), 11 * fs, 0, quiet, A);
                if (tot > 0.05f) {
                    const float k = (bx1 - bx0) / (tot - tz);
                    bar(250, 16, 0, st, wt, ex, k);
                    vblanks(st[0] + st[1] + st[2] + wt[3], 0, tot, k, 248, 20);
                    axis(282, tot, k);
                    SliceStages one{};
                    one.enc = st[0]; one.rf = st[1]; one.dec = st[2]; one.disp = st[3];
                    one.dec_wait = wt[2]; one.disp_wait = wt[3];
                    one.exp = ex; one.enc_read = one_slice ? wt[0] : 0.0f;
                    table(&one, 1, "slowest slice", "", &sh.p50, &sh.p99);
                }
            }
        }
        // E2E Timestamps OSD block (run 67): only while the
        // gate is OSD. It takes the slice table's place in
        // the right column (the timelines above stay; OFF/LOG
        // restores the table) - the screen has no free row,
        // and the table's stage figures are the ones this
        // block supersedes. Glass is age at lit + exposure/2
        // with panel response excluded and named, every time;
        // the clock quality is the enc/queue/radio split's
        // (the glass total needs no offset); n is survivors
        // over pictures, always shown.
        if (e2e::osd_on()) {
            const float ex0 = 464, ey0 = 296;
            fill(X(ex0 - 4), Yd(ey0), (674 - ex0 + 8) * m, 82 * m, panel, A);
            const float ef = 8.5f * fs;
            auto fmt = [](char* dst, size_t cap, float v, uint32_t n) {
                if (n) snprintf(dst, cap, "%.1f", v);
                else snprintf(dst, cap, "--");
            };
            char v[3][16];
            float ey = ey0 + 10;
            auto line = [&](const char* t, const float* col) {
                text(t, X(ex0), Yd(ey), ef, 0, col, A);
                ey += 9.5f;
            };
            line("E2E glass +exp/2, panel excl (ms)", quiet);
            for (int b = 0; b < 3; b++) fmt(v[b], sizeof(v[b]), sh.e2e_glass_p50[b], sh.e2e_glass_n[b]);
            snprintf(b, sizeof(b), "p50 top %s mid %s bot %s", v[0], v[1], v[2]);
            line(b, ink);
            for (int b = 0; b < 3; b++) fmt(v[b], sizeof(v[b]), sh.e2e_glass_p95[b], sh.e2e_glass_n[b]);
            snprintf(b, sizeof(b), "p95 top %s mid %s bot %s", v[0], v[1], v[2]);
            line(b, ink);
            char s[E2eFrame::kStages][16];
            for (int k = 0; k < E2eFrame::kStages; k++)
                fmt(s[k], sizeof(s[k]), sh.e2e_stage_p50[k], sh.e2e_stage_n[k]);
            snprintf(b, sizeof(b), "stage p50 slowest enc %s queue %s", s[0], s[1]);
            line(b, ink);
            snprintf(b, sizeof(b), "radio %s parse %s dec %s wait %s", s[2], s[3], s[4], s[5]);
            line(b, ink);
            snprintf(b, sizeof(b), "disp %s (parse inside wait)", s[6]);
            line(b, ink);
            {
                int kinds = 0, only = -1;
                for (int q = 0; q < 4; q++)
                    if (sh.e2e_clock_n[q]) { kinds++; only = q; }
                if (!kinds) {
                    snprintf(b, sizeof(b), "clock -- (no samples yet)");
                } else if (kinds == 1) {
                    const char* unc = only == e2e::kClockCoarse ? " +/-1"
                                    : only == e2e::kClockCounted ? ""
                                    : " +/-0.02";
                    snprintf(b, sizeof(b), "clock %s%s split only", e2e::clock_name(only), unc);
                } else {
                    static const char* const kShort[4] = { "coarse", "unverif", "verified", "exact" };
                    int w = snprintf(b, sizeof(b), "clock");
                    for (int q = 0; q < 4 && w > 0 && (size_t)w < sizeof(b); q++)
                        if (sh.e2e_clock_n[q])
                            w += snprintf(b + w, sizeof(b) - (size_t)w, " %s %u",
                                          kShort[q], (unsigned)sh.e2e_clock_n[q]);
                    if (w > 0 && (size_t)w < sizeof(b))
                        snprintf(b + w, sizeof(b) - (size_t)w, " split only");
                }
            }
            line(b, quiet);
            if (sh.e2e_glass_n[0] == sh.e2e_n && sh.e2e_glass_n[1] == sh.e2e_n &&
                sh.e2e_glass_n[2] == sh.e2e_n)
                snprintf(b, sizeof(b), "n=%u/%u pics", (unsigned)sh.e2e_n, (unsigned)sh.e2e_pics);
            else
                snprintf(b, sizeof(b), "n=%u/%u pics bands %u/%u/%u",
                         (unsigned)sh.e2e_n, (unsigned)sh.e2e_pics,
                         (unsigned)sh.e2e_glass_n[0], (unsigned)sh.e2e_glass_n[1],
                         (unsigned)sh.e2e_glass_n[2]);
            line(b, quiet);
        }
        gflush();
    };

    // ---- the layer that moves with time: every frame, one batch ----
    auto stats_layer_dynamic = [&](float ox, float oy, float m, float A) {
        const StatsView& v = stats_view_;
        const int C = StatsView::kCols, Cd = C - 1;
        auto X = [&](float a) { return ox + a * m; };
        auto Yd = [&](float a) { return oy + a * m; };
        const float fs = m * 0.8f;
        char b[96];
        // The columns sit on a time grid: the chart scrolls by the part of a column that
        // has passed since the view was built, and the newest column - still filling -
        // is left out.
        const float colw = (kx1 - kx0) / (float)C;
        auto cxu = [&](int i) { return kx1 - ((float)C - 1.5f - (float)i + stats_fr) * colw; };
        auto colx = [&](int i) { return X(cxu(i)); };
        // A cell is cut at the chart's ends rather than drawn past them.
        auto rect_c = [&](float xl, float xr, float y, float h) {
            xl = std::max(xl, X(kx0)); xr = std::min(xr, X(kx1));
            if (xr > xl) rect_v(xl, y, xr - xl, h);
        };
        const float mx = stats_ymax_;
        auto Yl = [&](float ms) { return Yd(kbase - std::min(ms, mx) / mx * kchH); };
        const float lmx = stats_lmax_;
        auto Yk = [&](float mbps) { return Yd(klb - std::min(mbps, lmx) / lmx * klh); };
        // The link's settings under the chart, a row each - MCS, channel,
        // bandwidth, the air unit's power: a segment per run of one value,
        // the value written in it (the newest one beside the chart if it is
        // too short to hold it). A row's colour follows its value, not the
        // run, so a segment keeps its colour as the chart scrolls.
        // A column without a picture (in the 2 s window a column is 8 ms,
        // shorter than a frame) holds the last one before it, up to 250 ms:
        // the rows, the rates and the distance are not cut by it, a longer
        // gap (a lost link) still cuts them.
        int held[StatsView::kCols];
        {
            const int hold = v.col_us ? (int)(250000 / v.col_us) : 0;
            int last = -1;
            for (int i = 0; i < StatsView::kCols; i++) {
                if (v.have[i]) last = i;
                held[i] = last >= 0 && i - last <= hold ? last : -1;
            }
        }
        struct SegLabel { float xa, xb, y; char t[16]; bool last, light; } seglab[160];   // 4 rows x up to 40 runs
        int nseg = 0;
        auto row = [&](int r, bool bridge, auto value, auto paint, auto name) {
            const float y = krow + r * krp;
            int i = 0;
            while (i < Cd) {
                const int val = value(i);
                if (!val) { i++; continue; }
                int j = i;
                // (MCS bridges the columns it is not known in, as it always has.)
                while (j + 1 < Cd && (value(j + 1) == val || (bridge && !value(j + 1)))) j++;
                const float xa = i == 0 ? kx0 : std::max(kx0, cxu(i) - 0.5f * colw);   // the ends are the chart's
                const float xb = j == Cd - 1 ? kx1 : std::min(kx1, cxu(j) + 0.5f * colw);
                if (xb > xa) {
                    // a bright body, a lighter sheen along its top
                    float col[3], sheen[3];
                    paint(val, col);
                    for (int c = 0; c < 3; c++) sheen[c] = 0.45f + 0.55f * col[c];
                    rect_v(X(xa), Yd(y), (xb - xa - 0.8f) * m, krh * m);
                    flush(kTriangles, col, A);
                    rect_v(X(xa), Yd(y), (xb - xa - 0.8f) * m, 1.4f * m);
                    flush(kTriangles, sheen, 0.75f * A);
                    if (nseg < 160) {
                        SegLabel& l = seglab[nseg++];
                        l.xa = xa; l.xb = xb; l.y = y + 8.5f; l.last = j == Cd - 1;
                        l.light = 0.299f * col[0] + 0.587f * col[1] + 0.114f * col[2] > 0.55f;   // dark text on it
                        name(val, l.t, sizeof(l.t));
                    }
                }
                i = j + 1;
            }
        };
        // Each row in one of the latency chart's colours, a shade of it per
        // value: t from -1 (deeper) to 1 (lighter). Kept lively: the colour
        // pushed a quarter further from grey, never darkened much (dark
        // shades of these go muddy).
        auto shade = [](const float* base, float t, float* out, float deep = 0.18f) {
            t = std::max(-1.0f, std::min(1.0f, t));
            const float g = (base[0] + base[1] + base[2]) / 3;
            for (int c = 0; c < 3; c++) {
                float x = std::max(0.0f, std::min(1.0f, g + (base[c] - g) * 1.25f));
                out[c] = t >= 0 ? x + (1 - x) * 0.32f * t : x * (1 + deep * t);
            }
        };
        auto ramp = [](float x, float lo, float hi) { return 2 * std::max(0.0f, std::min(1.0f, (x - lo) / (hi - lo))) - 1; };
        // Every row: the higher the value, the deeper the shade.
        // MCS: the RF stage's green, deeper as the rate climbs
        row(0, true, [&](int i) { return held[i] >= 0 ? v.mcs[held[i]] + 1 : 0; },
            [&](int val, float* c) { shade(kStageCol[1], -ramp((float)(val - 1), 0, 13), c, 0.42f); },
            [&](int val, char* t, size_t n) { snprintf(t, n, "MCS %d", ar_mcs_label(val - 1)); });
        // channel: the first stage's red, deeper as the frequency climbs (5650-5900 MHz)
        row(1, false, [&](int i) { return held[i] >= 0 ? (int)v.freq[held[i]] : 0; },
            [&](int val, float* c) { shade(kStageCol[0], -ramp((float)val, 5650, 5900), c, 0.42f); },
            [&](int val, char* t, size_t n) { snprintf(t, n, "%d", val); });
        // bandwidth: the decode stage's gold, deeper as it widens (5 to 40 MHz)
        row(2, false, [&](int i) { return held[i] >= 0 ? (int)(v.bw_mhz[held[i]] + 0.5f) : 0; },
            [&](int val, float* c) { shade(kStageCol[2], -ramp(std::log2((float)val), std::log2(5.0f), std::log2(40.0f)), c, 0.42f); },
            [&](int val, char* t, size_t n) { snprintf(t, n, "%d MHz", val); });
        // power: the display stage's orange, deeper as it climbs (the air
        // unit's stock 13-26 dBm)
        row(3, false, [&](int i) { return held[i] >= 0 ? (int)(v.air_dbm[held[i]] + 0.5f) : 0; },
            [&](int val, float* c) { shade(kStageCol[3], -ramp((float)val, 13, 26), c, 0.42f); },
            [&](int val, char* t, size_t n) { snprintf(t, n, "%d mW", ar_air_mw_from_dbm(val)); });
        // the stages stacked, the total over them
        {
            float acc[StatsView::kCols];
            for (int i = 0; i < C; i++) acc[i] = 0;
            // Each stage in two shades: its waiting share first, lighter (the
            // stage's colour halfway to white), then the rest in its own colour.
            for (int k2 = 0; k2 < StatsFrame::kStages; k2++) {
                for (int part = 0; part < 2; part++) {
                    for (int i = 0; i < Cd; i++) {
                        const float st = v.have[i] ? v.stage[k2][i] : 0.0f;
                        const float wt = v.have[i] ? std::min(st, v.wait[k2][i]) : 0.0f;
                        const float lo = acc[i], hi = lo + (part == 0 ? wt : st - wt);
                        // Held out to the chart's edges: its ends do not move with the columns.
                        if (i == 0)      { vtx(X(kx0), Yl(lo)); vtx(X(kx0), Yl(hi)); }
                        vtx(colx(i), Yl(lo)); vtx(colx(i), Yl(hi));
                        if (i == Cd - 1) { vtx(X(kx1), Yl(lo)); vtx(X(kx1), Yl(hi)); }
                        acc[i] = hi;
                    }
                    if (part == 0) {
                        const float pale[3] = { 0.5f + 0.5f * kStageCol[k2][0], 0.5f + 0.5f * kStageCol[k2][1],
                                                0.5f + 0.5f * kStageCol[k2][2] };
                        flush(kStrip, pale, 0.8f * A);
                    } else {
                        flush(kStrip, kStageCol[k2], 0.8f * A);
                    }
                }
            }
        }
        for (int i = 0; i < Cd; i++) {
            const float y = v.have[i] ? Yl(v.total[i]) : Yd(kbase);
            if (i == 0)      { vtx(X(kx0), y - 0.6f * m); vtx(X(kx0), y + 0.6f * m); }
            vtx(colx(i), y - 0.6f * m); vtx(colx(i), y + 0.6f * m);
            if (i == Cd - 1) { vtx(X(kx1), y - 0.6f * m); vtx(X(kx1), y + 0.6f * m); }
        }
        flush(kStrip, white, 0.9f * A);
        // Each keyframe as a stem from its column's mean up to its own latency (a
        // column's mean all but hides a keyframe among its pictures), a dot on top.
        {
            auto in_chart = [&](float x) { return x - 2.0f * m >= X(kx0) && x + 2.0f * m <= X(kx1); };
            for (int i = 0; i < Cd; i++)
                if (v.have[i] && v.kmax[i] > v.total[i] && in_chart(colx(i))) {
                    const float yt = Yl(v.kmax[i]), yb = Yl(v.total[i]);
                    rect_v(colx(i) - 0.5f * m, yt, 1.0f * m, yb - yt);
                }
            flush(kTriangles, amber, 0.7f * A);
            for (int i = 0; i < Cd; i++)
                if (v.have[i] && v.kmax[i] > 0.0f && in_chart(colx(i))) {
                    const float x = colx(i), y = Yl(v.kmax[i]);
                    rect_v(x - 2.2f * m, y - 1.3f * m, 4.4f * m, 2.6f * m);   // two bars across: a round-ish dot
                    rect_v(x - 1.3f * m, y - 2.2f * m, 2.6f * m, 4.4f * m);
                }
            flush(kTriangles, amber, A);
        }
        dashed_h(X(kx0), X(kx1), Yl(stats_p50_), 1.2f * m, 7 * m, 4 * m);
        flush(kTriangles, data, A);
        dashed_h(X(kx0), X(kx1), Yl(stats_p99_), 1.2f * m, 7 * m, 4 * m);
        flush(kTriangles, amber, A);
        // the worst moment, if it stands out from the rest
        const bool worst = v.worst_col >= 0 && v.tmax[v.worst_col] > std::max(2.2f * v.p50, v.p50 + 15.0f);
        float worst_x = 0;
        if (worst) {
            worst_x = colx(v.worst_col);
            dashed_v(worst_x, Yd(kchY - 4), Yd(kbase), 1.2f * m, 4 * m, 3 * m);
            flush(kTriangles, red, A);
        }
        // keyframes
        // (Columns wider than the gap between keyframes all hold one: a solid bar says nothing.)
        {
            int keys = 0, have_cols = 0;
            for (int i = 0; i < C; i++) { keys += v.key[i] ? 1 : 0; have_cols += v.have[i] ? 1 : 0; }
            if (keys * 10 < have_cols * 7)
                for (int i = 0; i < C; i++) if (v.key[i]) rect_c(colx(i) - 1.0f * m, colx(i) + 1.0f * m, Yd(kbase + 6), 7 * m);
        }
        flush(kTriangles, quiet, A);
        // pictures never shown: a tick along the chart's top in their column
        for (int i = 0; i < C; i++) if (v.skip[i]) rect_c(colx(i) - 0.8f * m, colx(i) + 0.8f * m, Yd(kchY), 6 * m);
        flush(kTriangles, red, A);
        // blocks the air radio sent again: a tick up from the chart's foot in their
        // column (taller for more than one), right under the latency they cost; a
        // frame it stalled in, a red one taller still
        for (int i = 0; i < C; i++) if (v.resent[i]) {
            const float h = v.resent[i] > 1 ? 10.0f : 6.0f;
            rect_c(colx(i) - 0.8f * m, colx(i) + 0.8f * m, Yd(kbase - h), h * m);
        }
        flush(kTriangles, magenta, A);
        for (int i = 0; i < C; i++) if (v.stall[i]) rect_c(colx(i) - 0.8f * m, colx(i) + 0.8f * m, Yd(kbase - 14), 14 * m);
        flush(kTriangles, red, A);
        // the link: the video's rate against what the link carries, and the packets it lost
        for (int i = 0; i < Cd; i++) {
            const float y = held[i] >= 0 ? Yk(v.video[held[i]]) : Yd(klb);
            if (i == 0)      { vtx(X(kx0), y); vtx(X(kx0), Yd(klb)); }
            vtx(colx(i), y); vtx(colx(i), Yd(klb));
            if (i == Cd - 1) { vtx(X(kx1), y); vtx(X(kx1), Yd(klb)); }
        }
        flush(kStrip, data, 0.5f * A);
        for (int i = 0; i < Cd; i++) {
            const float y = held[i] >= 0 ? Yk(v.link[held[i]]) : Yd(klb);
            if (i == 0)      { vtx(X(kx0), y - 0.5f * m); vtx(X(kx0), y + 0.5f * m); }
            vtx(colx(i), y - 0.5f * m); vtx(colx(i), y + 0.5f * m);
            if (i == Cd - 1) { vtx(X(kx1), y - 0.5f * m); vtx(X(kx1), y + 0.5f * m); }
        }
        flush(kStrip, white, 0.7f * A);
        // the distance (the right axis, 0 to stats_dmax_), a line cut where it is not known
        {
            const float dmx = std::max(1.0f, stats_dmax_);
            auto Ym = [&](float metres) { return Yd(klb - std::min(metres, dmx) / dmx * klh); };
            auto known = [&](int k) { return held[k] >= 0 && v.dist_have[held[k]]; };
            int i = 0;
            while (i < Cd) {
                if (!known(i)) { i++; continue; }
                int j = i;
                while (j + 1 < Cd && known(j + 1)) j++;
                for (int k = i; k <= j; k++) {
                    const float y = Ym(v.dist[held[k]]);
                    if (k == 0)      { vtx(X(kx0), y - 0.6f * m); vtx(X(kx0), y + 0.6f * m); }
                    vtx(colx(k), y - 0.6f * m); vtx(colx(k), y + 0.6f * m);
                    if (k == Cd - 1) { vtx(X(kx1), y - 0.6f * m); vtx(X(kx1), y + 0.6f * m); }
                }
                flush(kStrip, violet, 0.95f * A);
                i = j + 1;
            }
        }
        for (int i = 0; i < C; i++) if (v.lost[i]) rect_c(colx(i) - 1.5f * m, colx(i) + 1.5f * m, Yd(klb - 8), 8 * m);
        flush(kTriangles, red, A);
        // the p50 / p99 marks on the histogram
        {
            const float px50 = std::min(khw, stats_p50_ / 60.0f * khw), px99 = std::min(khw, stats_p99_ / 60.0f * khw);
            dashed_v(X(khx + px50), Yd(khy), Yd(khy + khh), 1.2f * m, 4 * m, 3 * m);
            flush(kTriangles, data, A);
            dashed_v(X(khx + px99), Yd(khy), Yd(khy + khh), 1.2f * m, 4 * m, 3 * m);
            flush(kTriangles, amber, A);
        }
        gflush();
        // what is written over the data
        // Each segment's value: whole if it fits ("MCS 11", "20 MHz"), the
        // number alone if that fits, else the number on a dark tag over the
        // segments after it - so even a short run says what it went to -
        // unless the row's label before it is still there (then it is
        // skipped; a closer window, Up, spreads the runs out). The newest
        // one beside the chart when it does not fit.
        {
            static const float dark[3] = { 0.06f, 0.07f, 0.10f };   // the screen's own dark
            float row_end[4] = { 0, 0, 0, 0 };                      // where each row's last label ends (box units)
            for (int i = 0; i < nseg; i++) {
                const SegLabel& l = seglab[i];
                const int r = std::max(0, std::min(3, (int)((l.y - 8.5f - krow) / krp + 0.5f)));
                const char* num = l.t;
                while (*num && !(*num >= '0' && *num <= '9')) num++;
                char sh[16];
                int k = 0;
                while (num[k] && num[k] != ' ' && k < 15) { sh[k] = num[k]; k++; }
                sh[k] = 0;
                const float wf = text_width(l.t, 9 * fs) / m, ws = text_width(sh, 9 * fs) / m;
                const float x0 = std::max(l.xa + 4, row_end[r] + 3);   // clear of a tag reaching into it
                if (l.xb - x0 >= wf + 4) {
                    text(l.t, X(x0), Yd(l.y), 9 * fs, 0, l.light ? dark : white, A);
                    row_end[r] = x0 + wf;
                } else if (l.xb - x0 >= ws + 3) {
                    text(sh, X(x0), Yd(l.y), 9 * fs, 0, l.light ? dark : white, A);
                    row_end[r] = x0 + ws;
                } else if (l.last) {
                    text(l.t, X(kx1 + 4), Yd(l.y), 9 * fs, 0, ink, A);
                } else if (l.xa >= row_end[r] + 2 && l.xa + ws + 6 <= kx1) {
                    rect_v(X(l.xa), Yd(l.y - 8.5f), (ws + 6) * m, krh * m);
                    flush(kTriangles, dark, 0.85f * A);
                    rect_v(X(l.xa), Yd(l.y - 8.5f), 0.8f * m, krh * m);   // its edge: where the run starts
                    flush(kTriangles, white, A);
                    text(sh, X(l.xa + 3), Yd(l.y), 9 * fs, 0, white, A);
                    row_end[r] = l.xa + ws + 6;
                }
            }
        }
        text("p50", X(kx1 + 4), Yl(stats_p50_) + 4 * m, 11 * fs, 0, data, A);
        text("p99", X(kx1 + 4), Yl(stats_p99_) + 4 * m, 11 * fs, 0, amber, A);
        if (worst) {   // where it was
            const bool left = worst_x > X(kx1 - 70);
            text("worst", left ? worst_x - 4 * m : worst_x + 4 * m, Yd(kchY + 11), 11 * fs, left ? 2 : 0, red, A);
        }
    };

    // The screen: the cached layer if it is up to date and the screen is where it was drawn
    // (settled), else drawn afresh (while it grows out of its tile); the charts over it.
    auto draw_stats_screen = [&](float ox, float oy, float m, float A) {
        if (A <= 0.003f) return;
        // The slow layer is always drawn for the full-screen layout and used at any size: on
        // the strip the screen is the same one, scaled into its tile.
        const float fox = (float)px, foy = (float)py, fm = (float)pw / 680.0f;
        bool cached = false;
        {
            StatsLayerKey key;
            key.win = stats_shown_.window_s;
            key.shown_us = stats_shown_us_;
            key.ymax_q = (int)std::lround(stats_ymax_ * 4.0f);
            key.lmax_q = (int)std::lround(stats_lmax_ * 4.0f);
            key.W = W; key.H = H;
            key.ox_q = (int)std::lround(fox * 4.0f); key.oy_q = (int)std::lround(foy * 4.0f);
            key.m_q = (int)std::lround(fm * 1000.0f);
            key.theme_q = (int)((ink[0] + 2 * ink[1] + 3 * ink[2] + 5 * quiet[0] + 7 * ground[0] + 11 * data[1]) * 1000.0f);
            if (!stats_layer_valid_ || !(key == stats_layer_key_)) {
                gflush();
                if (canvas_->begin_layer(stats_layer_tex_, W, H)) {
                    stats_layer_static(fox, foy, fm, 1.0f);
                    stats_layer_key_ = key;
                    stats_layer_valid_ = true;
                } else {
                    stats_layer_valid_ = false;
                    static bool warned = false;
                    if (!warned) { warned = true; fprintf(stderr, "stats layer: framebuffer incomplete\n"); }
                }
                canvas_->end_layer(W, H);
            }
            cached = stats_layer_valid_;
        }
        if (cached) {
            // The whole-screen texture, scaled and placed so its screen box lands on (ox, oy, m).
            const float sc = m / fm;
            pm_quad(stats_layer_tex_, Gallery::Rect{ ox + (W * 0.5f - fox) * sc, oy + (H * 0.5f - foy) * sc, W * sc, H * sc }, A);
        } else stats_layer_static(ox, oy, m, A);
        stats_layer_dynamic(ox, oy, m, A);
        // The live picture in its slot. On the open stats screen that is the video
        // plane, scaled into it by the display controller, through a hole: as late
        // as the live view, and nothing to redraw for it. The stats tile on the
        // strip, too small to judge latency by, draws a copy of the picture on screen.
        {
            const Gallery::Rect pip{ ox + (464.0f + 104.0f) * m, oy + (10.0f + 58.5f) * m, 208.0f * m, 117.0f * m };
            if (live_pic && pip_on_plane) {
                display::Tile t;
                t.active = true;
                t.x = (int)std::lround(pip.x - pip.w * 0.5f);
                t.y = (int)std::lround(pip.y - pip.h * 0.5f);
                t.w = (int)std::lround(pip.w);
                t.h = (int)std::lround(pip.h);
                int x0, y0, x1, y1;
                if (dev->tile_on_screen(t, W, H, x0, y0, x1, y1)) {
                    canvas_->clip(x0, H - y1, x1 - x0, y1 - y0);
                    canvas_->clear();   // the hole the picture shows through
                    canvas_->unclip();
                }
                frame_tile_ = t;
                if (A < 0.999f) fill(pip.x - pip.w * 0.5f, pip.y - pip.h * 0.5f, pip.w, pip.h, panel, 1.0f - A);
            } else if (live_pic && import_live_picture()) {
                ext_quad(pip, live_ext_tex_);
                if (A < 0.999f) fill(pip.x - pip.w * 0.5f, pip.y - pip.h * 0.5f, pip.w, pip.h, panel, 1.0f - A);
            } else {
                fill(pip.x - pip.w * 0.5f, pip.y - pip.h * 0.5f, pip.w, pip.h, tile_bg, A);
            }
            ring(pip, 3 * m, accent, A);
            if (live_pic) pill(live_fresh ? "LIVE" : "LAST FRAME", pip.x - pip.w * 0.5f + 4 * m, pip.y - pip.h * 0.5f + 4 * m,
                               8 * m, live_fresh ? accent : quiet, 0.95f, ground, A);
            // The video mode, by the decoded picture's height, in the other corner.
            const uint32_t vh = osd_vars.video_height;
            if (live_pic && vh) {
                char mode[16];
                snprintf(mode, sizeof(mode), "%up", vh == 1088 ? 1080u : vh);
                const float fp = 8 * m, w = text_width(mode, fp) + fp;
                pill(mode, pip.x + pip.w * 0.5f - 4 * m - w, pip.y - pip.h * 0.5f + 4 * m, fp, quiet, 0.95f, ground, A);
            }
        }
    };

    // Whichever the selection is doing: the tile, or the screen growing out of it.
    auto draw_stats = [&]() {
        if (stats_i < 0) return;
        const Gallery::Rect r = Gallery::tile_rect(s, stats_i, W, H, full);
        if (r.x + r.w * 0.5f < 0 || r.x - r.w * 0.5f > W) return;
        {
            const StatsView& v = stats_view_;
            stats_fr = v.col_us ? std::max(0.0f, std::min(3.0f, (float)((double)((int64_t)stats_clock - (int64_t)v.grid_us) / (double)v.col_us))) : 0.0f;
            // The scales follow what the data needs, eased, so a new worst moment does
            // not make the whole chart jump.
            const float ytgt = std::max(40.0f, std::min(100.0f, std::ceil(stats_shown_.p99 * 1.3f / 10.0f) * 10.0f));
            float ltgt = 40.0f;
            for (int i = 0; i < StatsView::kCols - 1; i++)
                if (v.have[i]) ltgt = std::max(ltgt, std::max(std::max(v.video[i], v.link[i]), v.bw_mhz[i]));
            ltgt = std::ceil(ltgt / 20.0f) * 20.0f;
            const float ease = 1.0f - std::exp(-sdt / 0.25f);
            stats_p50_ = stats_p50_ <= 0 ? stats_shown_.p50 : stats_p50_ + (stats_shown_.p50 - stats_p50_) * ease;
            stats_p99_ = stats_p99_ <= 0 ? stats_shown_.p99 : stats_p99_ + (stats_shown_.p99 - stats_p99_) * ease;
            stats_ymax_ = stats_ymax_ <= 0 ? ytgt : stats_ymax_ + (ytgt - stats_ymax_) * ease;
            stats_lmax_ = stats_lmax_ <= 0 ? ltgt : stats_lmax_ + (ltgt - stats_lmax_) * ease;
            // The distance's: the farthest in the window, up to the next 1-2-5 step (10 m at least).
            float dtgt = 10.0f;
            for (float step : { 10.0f, 20.0f, 50.0f, 100.0f, 200.0f, 500.0f, 1000.0f, 2000.0f, 5000.0f, 10000.0f, 20000.0f })
                if (step >= v.dist_max) { dtgt = step; break; }
            stats_dmax_ = stats_dmax_ <= 0 ? dtgt : stats_dmax_ + (dtgt - stats_dmax_) * ease;
        }
        const bool zoomed = stats_sel && pt > 0.003f;
        const float dist = std::min(1.0f, std::fabs((float)stats_i - s.scroll));
        const float a = zoomed ? 1.0f : strip_a * (1.0f - 0.45f * dist);
        draw_stats_screen(r.x - r.w * 0.5f, r.y - r.h * 0.5f, r.w / 680.0f, a);
        gflush();
        if (stats_sel && !zoomed) ring(r, 4 * u, accent, a);
    };

    // A deleted recording's thumbnail leaves the GPU with it.
    if (s.gap > 0.003f) {
        for (auto it = gallery_thumbs_.begin(); it != gallery_thumbs_.end();) {
            bool present = false;
            for (const auto& item : items) if (item.name == it->first) { present = true; break; }
            if (present) { ++it; continue; }
            if (it->second.tex) canvas_->free_image(it->second.tex);
            it = gallery_thumbs_.erase(it);
        }
    }

    // ---- backdrop: fades in as the picture shrinks ----
    fill(0, 0, (float)W, (float)H, ground, std::min(1.0f, k * 1.4f));

    // ---- the recordings ----
    int thumb_loads = 1;     // thumbnails decoded this frame, at most
    auto draw_clip = [&](int i) {
        const Gallery::Rect r = Gallery::tile_rect(s, i, W, H, full);
        const float dist = std::min(1.0f, std::fabs((float)i - s.scroll));
        const bool zooming = (i == s.sel && pt > 0);
        const float a = zooming ? 1.0f : strip_a * (1.0f - 0.45f * dist);
        if (r.x + r.w * 0.5f < 0 || r.x - r.w * 0.5f > W || a <= 0.003f) return;
        const float x = r.x - r.w * 0.5f, y = r.y - r.h * 0.5f;
        const float black[3] = { 0, 0, 0 };
        fill(x, y, r.w, r.h, zooming ? black : tile_bg, zooming ? 1.0f : a);

        const bool near_screen = std::fabs((float)i - s.scroll) < 2.2f;
        int tw = 0, thh = 0;
        bool loaded = false;
        const render::ImageId tex = near_screen ? gallery_thumb(items[i].name, tw, thh, thumb_loads > 0, loaded) : 0;
        if (loaded) thumb_loads--;
        const bool playing_here = zooming && s.mode == Gallery::Mode::Playing && clip_have_frame_ &&
                                  clip_player_ && clip_player_->width() > 0;
        if (playing_here) {
            ext_quad(fit(r, (float)clip_player_->width() / (float)clip_player_->height()), clip_ext_tex_);
        } else if (tex) {
            tex_quad(tex, fit(r, (float)tw / (float)thh), a);
        } else {
            text("NO PREVIEW YET", r.x, r.y + 5 * u, 22 * u * (r.w / (0.6f * W)) * 1.4f, 1, quiet, a);
        }
        if (!zooming && r.w > 0) {
            // length, bottom right
            const std::string d = Gallery::duration_label(items[i].duration);
            const float fs = 22 * u;
            const float pw_ = text_width(d, fs) + fs;
            fill(x + r.w - pw_ - 8 * u, y + r.h - fs * 1.7f - 8 * u, pw_, fs * 1.7f, ground, 0.8f * a);
            text(d, x + r.w - pw_ * 0.5f - 8 * u, y + r.h - 8 * u - fs * 0.55f, fs, 1, ink, a);
        }
        if (i == s.sel && !zooming) ring(r, 4 * u, accent, a);
    };
    // ---- the live tile ----
    // Its hole is cleared, so it has to be drawn before anything that must cover
    // it: a recording filling the screen is drawn over the live tile, and drawn
    // after it. Otherwise the tile (a neighbour of the recording on the strip)
    // cuts a window through the recording.
    // The live tile stays where the strip has it. The stats screen draws the picture again
    // in its own slot (from the same decoded frames), so the video plane never has to move.
    const bool stats_zoomed = stats_sel && pt > 0.003f;
    const Gallery::Rect lr = Gallery::tile_rect(s, live_i, W, H, full);
    auto draw_live = [&]() {
        const bool live_selected = (s.sel == live_i);
        const float lx = lr.x - lr.w * 0.5f, ly = lr.y - lr.h * 0.5f;
        display::Tile t;
        t.active = true;
        t.x = (int)std::lround(lx);
        t.y = (int)std::lround(ly);
        t.w = (int)std::lround(lr.w);
        t.h = (int)std::lround(lr.h);
        int x0, y0, x1, y1;
        const bool visible = dev->tile_on_screen(t, W, H, x0, y0, x1, y1);
        if (live_pic && !pip_on_plane) {
            frame_tile_ = t;
            if (visible) {
                canvas_->clip(x0, H - y1, x1 - x0, y1 - y0);
                canvas_->clear();   // the hole the picture shows through
                canvas_->unclip();
            }
        } else if (visible) {
            // no picture here: it is in the stats screen's slot (pip_on_plane), or there is none
            fill(lx, ly, lr.w, lr.h, tile_bg, 1.0f);   // nothing on the video plane: a base for the copy
        }
        if (gallery_snap_valid_) {
            // What was on the screen when Back was pressed - the HUD over the
            // picture, or the idle screen - shrinks and slides with the tile:
            // the whole screen, mapped by the same move that takes the picture's
            // full-screen rectangle to the tile, and cut to the tile.
            if (visible && full.w > 0 && full.h > 0) {
                const float sx = lr.w / full.w, sy = lr.h / full.h;
                const Gallery::Rect dest{ lr.x + (W * 0.5f - full.x) * sx, lr.y + (H * 0.5f - full.y) * sy,
                                          W * sx, H * sy };
                canvas_->clip(x0, H - y1, x1 - x0, y1 - y0);
                snap_quad(dest, 1.0f);
                canvas_->unclip();
            }
        } else if (!live_pic) {
            text("NO VIDEO", lr.x, lr.y + 8 * u, 30 * u * (lr.w / (0.6f * W)) * 1.4f, 1, quiet, k);
        }
        if (live_selected && pt <= 0) ring(lr, 4 * u, accent, k);
        // the badge: only on a tile, not on the picture filling the screen
        const std::string tag = !live_pic ? "" : (live_fresh ? "LIVE" : "LAST FRAME");
        if (!tag.empty() && strip_a > 0.003f)
            pill(tag, lx + 8 * u, ly + 8 * u, 22 * u, live_fresh ? accent : quiet, 0.95f, ground, strip_a);
    };

    // A recording or the stats screen filling the screen covers the live tile (and its
    // hole), so the tile goes first.
    const bool stats_visible = stats_i >= 0 && (stats_zoomed || std::fabs((float)stats_i - s.scroll) < 1.6f);
    if (stats_visible) stats_refresh(s.stats_window, stats_clock);
    const bool recording_zoomed = pt > 0.003f && !stats_sel;
    const bool live_first = recording_zoomed || stats_zoomed;
    if (live_first) draw_live();
    for (int i = 0; i < live_i; i++)
        if (i != s.sel) draw_clip(i);
    if (s.sel < live_i) draw_clip(s.sel);
    draw_stats();
    if (!live_first) draw_live();

    // ---- words around the strip ----
    // They come in once the picture has mostly shrunk away from where they go,
    // so they never sit over it.
    const float words_a = stats_zoomed ? 0.0f : std::max(0.0f, std::min(1.0f, (k - 0.5f) * 2.0f)) * (1.0f - pt);
    if (words_a > 0.003f) {
        const float m = 48 * u;
        text("GALLERY", m, 70 * u, 34 * u, 0, ink, words_a);
        if (s.loading) text("READING THE CARD", W * 0.5f, 70 * u, 24 * u, 1, quiet, words_a);


        // what is selected
        const Gallery::Item& it = items[s.sel];
        std::string l1, l2;
        if (it.live) {
            l1 = "LIVE";
            l2 = live_fresh ? "Receiving video" : (live_pic ? "Video stopped" : "No video yet");
        } else if (it.stats) {
            l1 = "STATS";
            l2 = "Per-slice latency to its row lit, pacing and link, live";
        } else {
            l1 = Gallery::stamp_label(it.name);
            if (l1.empty()) l1 = it.name;
            char sz[48];
            snprintf(sz, sizeof(sz), "  -  %.0f MB", it.size / 1048576.0);
            l2 = Gallery::duration_label(it.duration) + sz;
        }
        text(l1, W * 0.5f, 0.82f * H, 40 * u, 1, ink, words_a);
        text(l2, W * 0.5f, 0.82f * H + 40 * u, 28 * u, 1, quiet, words_a);
        // The strip always holds the live and stats tiles: none of the rest.
        const bool none = std::none_of(items.begin(), items.end(),
                                       [](const Gallery::Item& x) { return !x.live && !x.stats; });
        if (none && !s.loading)
            text("NO RECORDINGS YET", W * 0.5f, 0.82f * H + 76 * u, 24 * u, 1, quiet, words_a);

        const float cy = 0.42f * H;
        if (s.sel > 0)        text("<", 0.025f * W, cy + 14 * u, 52 * u, 0, ink, words_a);
        if (s.sel < n - 1)    text(">", 0.975f * W, cy + 14 * u, 52 * u, 2, ink, words_a);
    }

    // ---- "delete this recording?" ----
    if (s.dialog > 0.003f && s.sel >= 0 && s.sel < live_i) {
        const float a = s.dialog;
        const float black[3] = { 0, 0, 0 };
        const float danger[3] = { 0.93f, 0.33f, 0.28f };
        const float panel_bg[3] = { ground[0] * 0.45f, ground[1] * 0.45f, ground[2] * 0.45f };
        fill(0, 0, (float)W, (float)H, black, 0.6f * a);                 // the strip steps back
        // two buttons and nothing else; the lit one is the answer, and it starts on Cancel
        const float bw = 0.15f * W, bh = 66 * u, gx = 0.02f * W, pad = 0.03f * W;
        const float pw = 2 * bw + gx + 2 * pad, ph = bh + 2 * pad * 0.8f;
        const float px = (W - pw) * 0.5f, py = (H - ph) * 0.5f, by = py + (ph - bh) * 0.5f;
        fill(px, py, pw, ph, panel_bg, 0.98f * a);
        ring(Gallery::Rect{ W * 0.5f, H * 0.5f, pw, ph }, 2 * u, quiet, a);
        const float kx = W * 0.5f - gx * 0.5f - bw, dx = W * 0.5f + gx * 0.5f;
        const bool del = s.delete_chosen;
        fill(kx, by, bw, bh, del ? panel_bg : accent, a);
        ring(Gallery::Rect{ kx + bw * 0.5f, by + bh * 0.5f, bw, bh }, 2 * u, del ? quiet : accent, a);
        text("CANCEL", kx + bw * 0.5f, by + bh * 0.5f + 11 * u, 30 * u, 1, del ? ink : ground, a);
        fill(dx, by, bw, bh, del ? danger : panel_bg, a);
        ring(Gallery::Rect{ dx + bw * 0.5f, by + bh * 0.5f, bw, bh }, 2 * u, del ? danger : quiet, a);
        text("DELETE", dx + bw * 0.5f, by + bh * 0.5f + 11 * u, 30 * u, 1, del ? ground : ink, a);
    }

    // ---- playback ----
    bool ui_fading = false;
    if (pt > 0.003f && s.sel >= 0 && s.sel < live_i) {
        const Gallery::Item& it = items[s.sel];
        // Out of the way while the recording plays: a few seconds after the
        // last button, then faded; any button brings it back. Paused or
        // ended it stays, it is what the pilot is looking at.
        float ui = 1.0f;
        if (s.mode == Gallery::Mode::Playing && !s.paused && !s.ended) {
            const uint64_t since = now > playback_ui_key_us_ ? now - playback_ui_key_us_ : 0;
            if (since >= kPlaybackUiHoldUs + kPlaybackUiFadeUs) ui = 0.0f;
            else if (since > kPlaybackUiHoldUs) {
                ui = 1.0f - (float)(since - kPlaybackUiHoldUs) / (float)kPlaybackUiFadeUs;
                ui_fading = true;
            } else if (since + 100000 >= kPlaybackUiHoldUs) ui_fading = true;   // the fade starts soon
        }
        const float a = std::max(0.0f, (pt - 0.5f) * 2.0f) * ui;
        const float m = 48 * u;
        std::string title = Gallery::stamp_label(it.name);
        if (title.empty()) title = it.name;
        pill(title, m, 36 * u, 26 * u, ground, 0.7f, ink, a);

        const float dur_ms = (float)std::max(1.0, it.duration * 1000.0);
        const float pos_ms = clip_player_ ? (float)clip_player_->position_ms() : 0.0f;
        const float frac = std::max(0.0f, std::min(1.0f, pos_ms / dur_ms));
        const float bx = m + 90 * u, bw = W - 2 * m - 180 * u, by = H - 90 * u;
        fill(m - 12 * u, by - 40 * u, W - 2 * m + 24 * u, 80 * u, ground, 0.7f * a);
        fill(bx, by - 3 * u, bw, 6 * u, quiet, 0.5f * a);
        fill(bx, by - 3 * u, bw * frac, 6 * u, accent, a);
        text(Gallery::duration_label(pos_ms / 1000.0), bx - 14 * u, by + 9 * u, 26 * u, 2, ink, a);
        text(Gallery::duration_label(it.duration), bx + bw + 14 * u, by + 9 * u, 26 * u, 0, quiet, a);
        const char* state = s.ended ? "ENDED - ENTER TO REPLAY" : (s.paused ? "PAUSED" : "");
        if (state[0]) text(state, W * 0.5f, H * 0.5f, 40 * u, 1, ink, a);
        text("LEFT / RIGHT  SEEK 5 S        ENTER  PAUSE        BACK  GALLERY",
             W * 0.5f, by - 56 * u, 24 * u, 1, quiet, a);
    }

    canvas_->set_fade(1.0f);

    // Another frame at once while anything moves; a thumbnail or the card read
    // still coming is picked up on the next ordinary refresh.
    // The stats chart moves with time: redraw at the display's rate while it is on screen.
    const bool busy = animating || stats_visible || ui_fading;
    static const bool no_phase_lock = getenv("KESTREL_NO_PHASELOCK") != nullptr;   // for A/B tests
    phase_lock_.store(busy && !no_phase_lock, std::memory_order_relaxed);
    if (busy) signal_render(prof::kWakeAnim);
    if (prof::enabled()) stats_prof(now);

    // Profiling (KESTREL_PROF): how evenly an animation was drawn, and how many
    // of its frames the display never got.
    if (prof::enabled()) {
        static uint64_t last_us = 0, n = 0, late = 0, max_dt = 0, sum_dt = 0, cons0 = 0, sup0 = 0;
        if (busy) {
            if (n == 0) { cons0 = dev->hud_frames().consumed; sup0 = dev->hud_frames().superseded; }
            else {
                const uint64_t dt = now - last_us;
                sum_dt += dt;
                if (dt > max_dt) max_dt = dt;
                if (dt > 20000) late++;
            }
            n++;
            last_us = now;
        } else if (n > 0) {
            printf("GALLERY anim %llu frames, interval avg %.1f max %.1f ms, %llu over 20 ms; display took %llu, dropped %llu\n",
                   (unsigned long long)n, n > 1 ? sum_dt / 1000.0 / (n - 1) : 0.0, max_dt / 1000.0,
                   (unsigned long long)late, (unsigned long long)(dev->hud_frames().consumed - cons0),
                   (unsigned long long)(dev->hud_frames().superseded - sup0));
            fflush(stdout);
            n = late = max_dt = sum_dt = 0;
        }
    }
    return true;
}
