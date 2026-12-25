#include <algorithm>
#include <atomic>
// Native AR9311: independent DMA-BUF video and ARGB UI planes, blended by VO.
#include "display/ar9311_screen.hpp"
#include "display/ascent_kms_mode.hpp"
#include "display/clock_lock.hpp"
#include "display/commit_timing.hpp"
#include "display/pacing_stats.hpp"
#include "display/banding_detector.hpp"
#include "display/panel_period.hpp"
#include "display/late_fraction.hpp"
#include "display/late_population.hpp"
#include "display/late_target.hpp"
#include "display/strip_phase.hpp"
#include "display/air_lsq.hpp"
#include "display/capture_fit.hpp"
#include "display/tear_fallback.hpp"
#include "base/bus.hpp"
#include "base/ltrace.hpp"
#include "base/scheduling_helper.hpp"
#include <array>
#include <cerrno>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstdlib>
#include <string>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <functional>
#include <drm.h>
#include <drm_fourcc.h>
#include <drm_mode.h>
#include <fcntl.h>
#include <deque>
#include <map>
#include <mutex>
#include <poll.h>
#include <stdexcept>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <vector>

namespace display {
namespace {
void ctl(int fd, unsigned long op, void *arg, const char *name) {
    int rc;
    do {
        rc = ioctl(fd, op, arg);
    } while (rc < 0 && errno == EINTR);
    if (rc < 0)
        throw std::runtime_error(std::string(name) + ": " + strerror(errno));
}
uint64_t clock_us() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}
struct Properties {
    uint32_t id = 0;
    std::map<std::string, uint32_t> keys;
    std::map<std::string, uint64_t> values;
    Properties() = default;
    Properties(int fd, uint32_t object, uint32_t type) : id(object) {
        drm_mode_obj_get_properties p{};
        p.obj_id = object;
        p.obj_type = type;
        ctl(fd, DRM_IOCTL_MODE_OBJ_GETPROPERTIES, &p, "property count");
        std::vector<uint32_t> ids(p.count_props);
        std::vector<uint64_t> vals(p.count_props);
        p.props_ptr = uintptr_t(ids.data());
        p.prop_values_ptr = uintptr_t(vals.data());
        ctl(fd, DRM_IOCTL_MODE_OBJ_GETPROPERTIES, &p, "properties");
        if (p.count_props > ids.size())
            throw std::runtime_error("property list changed");
        for (unsigned i = 0; i < p.count_props; ++i) {
            drm_mode_get_property prop{};
            prop.prop_id = ids[i];
            ctl(fd, DRM_IOCTL_MODE_GETPROPERTY, &prop, "property name");
            keys[prop.name] = ids[i];
            values[prop.name] = vals[i];
        }
    }
};
struct Atomic {
    std::vector<uint32_t> objects, counts, properties;
    std::vector<uint64_t> values;
    // Run 53: a fresh Atomic per commit allocated four vectors on the
    // screen thread (FIFO 30) at flip rate. Reserve the commit's
    // shape once; contents and ioctl are unchanged.
    Atomic() {
        objects.reserve(4); counts.reserve(4);
        properties.reserve(32); values.reserve(32);
    }
    void add(const Properties &object, std::initializer_list<std::pair<const char *, uint64_t>> list) {
        objects.push_back(object.id);
        counts.push_back(list.size());
        for (const auto &item : list) {
            properties.push_back(object.keys.at(item.first));
            values.push_back(item.second);
        }
    }
    void plane(const Properties &object, uint32_t crtc, uint32_t fb, int sw, int sh, int dw, int dh) {
        add(object, {{"FB_ID", fb},
                     {"CRTC_ID", fb ? crtc : 0},
                     {"SRC_X", 0},
                     {"SRC_Y", 0},
                     {"SRC_W", uint64_t(sw) << 16},
                     {"SRC_H", uint64_t(sh) << 16},
                     {"CRTC_X", 0},
                     {"CRTC_Y", 0},
                     {"CRTC_W", uint64_t(dw)},
                     {"CRTC_H", uint64_t(dh)}});
        if (object.keys.count("pixel blend mode")) {
            ++counts.back();
            properties.push_back(object.keys.at("pixel blend mode"));
            values.push_back(1); // DRM_MODE_BLEND_COVERAGE (straight alpha)
        }
    }
    bool commit(int fd, uint32_t flags, uint64_t cookie = 0) {
        drm_mode_atomic a{};
        a.flags = flags;
        a.count_objs = objects.size();
        a.objs_ptr = uintptr_t(objects.data());
        a.count_props_ptr = uintptr_t(counts.data());
        a.props_ptr = uintptr_t(properties.data());
        a.prop_values_ptr = uintptr_t(values.data());
        a.user_data = cookie;
        if (flags & DRM_MODE_ATOMIC_TEST_ONLY)
            return ioctl(fd, DRM_IOCTL_MODE_ATOMIC, &a) == 0;
        ctl(fd, DRM_IOCTL_MODE_ATOMIC, &a, "atomic plane commit");
        return true;
    }
};
class Ar9311Screen final : public PlaneScreen {
    struct Buffer {
        uint32_t handle = 0, fb = 0, pitch = 0;
        uint64_t size = 0;
        uint8_t *pixels = nullptr;
    };
    // A decoder buffer's framebuffer, made the first time the buffer is shown
    // and kept while the decoder holds that buffer (its frame_ref): the
    // capture pool is a fixed set of DMA-BUFs, and importing every picture
    // again was four ioctls a frame on this thread (PRIME + ADDFB2, then RMFB
    // + GEM_CLOSE). Owners are matched by their control block, which a
    // weak_ptr keeps from being reused while the entry exists.
    struct CachedFb {
        std::weak_ptr<void> owner;
        uint32_t handle = 0, fb = 0, width = 0, height = 0;
        std::array<uint32_t, 3> pitches{}, offsets{};
    };
    // A picture on its way to the screen or on it: its lease, and its fb.
    struct Shown {
        std::shared_ptr<DecodedUnit> frame;
        uint32_t fb = 0;
    };
    std::vector<CachedFb> fbs_;   // the KMS thread's (run)
    void release(CachedFb &c) {
        if (c.fb)
            ioctl(fd_, DRM_IOCTL_MODE_RMFB, &c.fb);
        if (c.handle) {
            drm_gem_close close{};
            close.handle = c.handle;
            ioctl(fd_, DRM_IOCTL_GEM_CLOSE, &close);
        }
        c.fb = c.handle = 0;
    }
    static bool same_owner(const std::weak_ptr<void> &a, const std::shared_ptr<void> &b) {
        return !a.owner_before(b) && !b.owner_before(a);
    }
    // Buffers their decoder has let go. None is on the screen: a shown
    // picture's lease (Shown::frame) keeps its owner alive.
    void drop_expired_fbs() {
        for (auto it = fbs_.begin(); it != fbs_.end();) {
            if (it->owner.expired()) {
                release(*it);
                it = fbs_.erase(it);
            } else {
                ++it;
            }
        }
    }
    void drop_all_fbs() {
        for (auto &c : fbs_)
            release(c);
        fbs_.clear();
    }
    uint32_t framebuffer(const DecodedUnit &f) {
        drop_expired_fbs();
        const std::array<uint32_t, 3> pitches{f.pitches[0], f.pitches[1], f.pitches[2]},
            offsets{f.offsets[0], f.offsets[1], f.offsets[2]};
        for (auto it = fbs_.begin(); it != fbs_.end(); ++it) {
            if (!same_owner(it->owner, f.frame_ref))
                continue;
            if (it->width == f.width && it->height == f.height && it->pitches == pitches && it->offsets == offsets)
                return it->fb;
            // The same buffer laid out anew: it is not on the screen, since
            // the decoder could not have handed it out again while leased.
            release(*it);
            fbs_.erase(it);
            break;
        }
        CachedFb c;
        c.owner = f.frame_ref;
        c.width = f.width;
        c.height = f.height;
        c.pitches = pitches;
        c.offsets = offsets;
        try {
            drm_prime_handle prime{};
            prime.fd = f.prime_fd;
            ctl(fd_, DRM_IOCTL_PRIME_FD_TO_HANDLE, &prime, "import decoded DMA-BUF");
            c.handle = prime.handle;
            drm_mode_fb_cmd2 cmd{};
            cmd.width = f.width;
            cmd.height = f.height;
            cmd.pixel_format = DRM_FORMAT_YUV420;
            for (int i = 0; i < 3; ++i) {
                cmd.handles[i] = c.handle;
                cmd.pitches[i] = pitches[i];
                cmd.offsets[i] = offsets[i];
            }
            ctl(fd_, DRM_IOCTL_MODE_ADDFB2, &cmd, "decoded framebuffer");
            c.fb = cmd.fb_id;
        } catch (...) {
            release(c);
            throw;
        }
        fbs_.push_back(std::move(c));
        return fbs_.back().fb;
    }
    enum class Slot { Free, Writing, Ready, Pending, Active };
    int width_, height_;
    int fd_ = -1;
    // Match the last decoded source during flush/idle, so changing decoders
    // does not reconfigure the scaler or interrupt the HDMI signal.
    Buffer black_, black_720_;
    // A blank at any other source size (864p), so a flush keeps the
    // scaler's geometry instead of forcing a modeset. No new memory (CMA is
    // nearly all taken): a framebuffer over the 1080p blank, its Y plane in
    // that buffer's black luma, both chroma planes in its neutral chroma.
    uint32_t other_fb_ = 0;
    int other_w_ = 0, other_h_ = 0;
    void drop_other_fb() {
        if (other_fb_) ioctl(fd_, DRM_IOCTL_MODE_RMFB, &other_fb_);
        other_fb_ = 0; other_w_ = other_h_ = 0;
    }
    uint32_t blank_fb(int w, int h) {
        if (w == 1920 && h == 1080) return black_.fb;
        if (w == 1280 && h == 720 && black_720_.fb) return black_720_.fb;
        if (w != other_w_ || h != other_h_) {
            // Never on screen here: what is showing has this new size.
            drop_other_fb();
            drm_mode_fb_cmd2 fb{};
            fb.width = w; fb.height = h;
            fb.pixel_format = DRM_FORMAT_YUV420;
            fb.handles[0] = fb.handles[1] = fb.handles[2] = black_.handle;
            fb.pitches[0] = w;
            fb.pitches[1] = fb.pitches[2] = w / 2;
            fb.offsets[1] = 1920 * 1080;
            // The firmware takes plane offsets in multiples of 64 only.
            fb.offsets[2] = 1920 * 1080 + ((w / 2) * (h / 2) + 63) / 64 * 64;
            ctl(fd_, DRM_IOCTL_MODE_ADDFB2, &fb, "blank framebuffer");
            other_fb_ = fb.fb_id; other_w_ = w; other_h_ = h;
        }
        return other_fb_;
    }
    // I420 the VO scaler takes: even sizes, up to 2x smaller or larger - on
    // firmware that scales any size (any_scale_, probed at open). Older
    // firmware shows the screen's own size and 1080p only: anything else is
    // dropped and said, not committed (a refused commit ends the session).
    bool any_scale_ = false;
    // 960x540 (540p60) probed on its own: scaling 1536x864 does not prove
    // the firmware takes a 2x upscale, and a firmware that takes one but
    // not the other should keep the one it takes.
    bool scale_540_ = false;
    bool scannable(int w, int h) const {
        if (w == 960 && h == 540) return scale_540_;
        if (!any_scale_)
            return (w == 1920 && h == 1080) || (w == width_ && h == height_);
        return w > 0 && h > 0 && !(w & 1) && !(h & 1) && w <= 1920 && h <= 1080 &&
               w * 2 >= width_ && w <= width_ * 2 && h * 2 >= height_ && h <= height_ * 2;
    }
    // Two UI scanout buffers: one on screen (Active), one being uploaded
    // (Free -> Writing -> Ready -> Pending). Each is 8192x1080x4 = 8.44 MiB
    // of CMA (the VO driver forces pitch ALIGN(w,512)*4); a third buffer
    // would only be slack for a bursty UI thread, and the writer already
    // drops (or re-uploads into the Ready slot) when none is free.
    static constexpr int kUiBuffers = 2;
    std::array<Buffer, kUiBuffers> ui_{};
    std::array<Slot, kUiBuffers> slots_{};
    std::array<base::DamageRows, kUiBuffers> ui_damage_;
    bool first_overlay_ = true;
    std::vector<AscentMode> supported_modes_;
    Properties connector_, crtc_, primary_, overlay_;
    uint32_t mode_ = 0;
    bool active_ = false;
    std::atomic<bool> *stop_;
    // Priority-inheriting, this and the three below: the screen (FIFO 30) and
    // the strips thread (20) share them with the menu thread, an ordinary one
    // that takes them several times a turn. Preempted inside one, it kept a
    // picture waiting until the other ordinary threads (a recording, the HUD)
    // had had their share.
    mutable bus::StdPiMutex mutex_;
    VideoStats video_stats_;
    uint64_t stats_start_ = 0, stats_frames_ = 0;
    std::vector<float> latency_samples_;
    std::condition_variable wake_;
    std::shared_ptr<DecodedUnit> latest_;
    bool done_ = false, video_active_ = false;
    std::atomic<uint64_t> presented_{0};
    std::atomic<bool> failed_{false};
    std::atomic<bool> hold_video_{false};
    uint64_t video_updates_ = 0;
    std::atomic<uint64_t> ui_updates_{0};

    // Screen follows camera (display/clock_lock.hpp): the pixel clock trimmed
    // through fpvOS's artosyn_dsi.clock_trim_ppb so pictures are ready a fixed
    // time before the commit deadline, never at it. Ready times are taken as
    // pictures come (queue_frame), the refresh from the flips' vblanks; once
    // a second the trim is moved. The camera's rate (the trim that holds the
    // slack) is kept for the next start, where the DSI comes up with it before
    // the LT9611 locks.
    static constexpr const char *kTrimParam = "/sys/module/artosyn_dsi/parameters/clock_trim_ppb";
    // One line per air unit ("<MAC hex> <ppb>") and "default <ppb>", the rate
    // a start begins with; a file of one number is that default.
    static constexpr const char *kTrimSaved = "/var/lib/kestrel/screen-clock-ppb";
    std::map<std::string, long long> saved_rates_;
    std::string source_, pending_source_;  // pending_source_ under mutex_
    // In order: while pictures come within kNearUs of the deadline (either
    // side), jitter puts two in one refresh and none in the next - newest
    // first loses one and repeats one. Held here instead and shown oldest
    // first, one a refresh (at most one waiting, so a late picture can cost
    // at most one refresh and the backlog cannot persist),
    // until the phase has been clear of the deadline for kClearS seconds.
    static constexpr double kNearUs = 2500;
    static constexpr unsigned kClearS = 10;
    // Beam racing: show a picture from its first strip, the rest decoded
    // into the buffer being scanned (see early_safe, below). The gate's
    // margin: the last strip must be decoded this long before the scan-out
    // reaches its first row, or the picture waits for the whole one.
    // 3 ms is ~200 rows at the VR04's 14.57 us/row (1144-line raster).
    static constexpr uint64_t kBeamMarginUs = 3000;
    std::atomic<bool> beam_race_{false};
    // TEAR mode (beam_race setting 2): flip strip 0 without the gate.
    std::atomic<bool> beam_tear_{false};
    // TEAR front-buffer (Alex design decision, run 24): mode 2 decodes
    // into the buffer being scanned out - no vblank flip latch, bands
    // land mid-scanout, tearing visible by construction. OFF/gated
    // stay back-buffer exactly as before. front_owner_ is the showing
    // picture's frame_ref (under mutex_, refreshed each run-loop pass);
    // the strips joiner queries it per picture (hal/vdec.hpp). HUD
    // latency in front mode stamps strip-0 decode end (row 0 written
    // into the scanned buffer), not flip completion - documented on
    // the mode-change log line and beam state reads tear-front.
    std::weak_ptr<void> front_owner_;  // under mutex_
    std::atomic<uint64_t> front_shown_{0};
    // Per-strip hold snapshot (run105/106): last real flip
    // vblank + trim-derived period, published by the screen
    // thread on flip, read by the strips thread in tear_hold().
    // Same anchor margin judging uses; stale >1 s fail-opens
    // both. expected_margin_us_ is the assigned-refresh
    // expectation (hal/tear_hold.hpp): effective beam target +
    // commit lead, published at the tick's target composition
    // and initialised to base+lead. tear_hold_on_ is the
    // toggle's consumer state (menu thread writes).
    std::atomic<double> vblank_anchor_us_{0};
    bool reseed_flip_ = false;  // run thread: force a flip to re-anchor
    std::atomic<double> period_snapshot_us_{0};
    std::atomic<double> expected_margin_us_{
        display::kBaseBeamTargetUs + double(display::kCommitLeadDefaultUs)};
    std::atomic<bool> tear_hold_on_{true};
    double front_tick_vblank_ = 0;  // run thread: predicted tick owed (no flips in front mode)
    // Degraded mode: when torn or refused pictures exceed the rolling 1 s
    // budget (see clock_lock_tick), racing is suspended for 30 s and the
    // link runs whole-picture timing instead of alternating raced/late per
    // picture. The mode (gated/TEAR) is unchanged; it restores itself.
    // The phase re-converges to the whole-picture target while degraded
    // and back to the beam target after, so a restore is followed by a
    // 10 s grace before the budget can trip again - otherwise the
    // re-convergence transient re-trips immediately and the mode
    // limit-cycles (30 s degraded, 1 s racing, repeat). Same grace at
    // startup, so a normal connect does not degrade on its own transient.
    std::atomic<bool> beam_degraded_{false};
    // The degraded trip state machine (display/tear_fallback.hpp
    // point 4): run thread only, beam_degraded_ mirrors its
    // degraded() for the decoder thread. A mode change arrives
    // from the menu thread as the flag below; the tick consumes
    // it on the next judged second, so the grace anchors when
    // pictures are actually flowing, not at the toggle.
    display::DegradedFallback degrade_;
    std::atomic<bool> degrade_mode_changed_{false};
    // Tear Fallback (DISPLAY > ADVANCED, run 32, default ON =
    // today's degraded trip exactly): OFF never suspends racing
    // into whole-picture timing, however many severe tears a
    // second runs; severe/torn counting and logging continue,
    // so the log still shows what would have tripped. Menu
    // thread writes, the tick reads it within a second.
    std::atomic<bool> tear_fallback_{true};
    // OSD Overlay (DISPLAY > ADVANCED, run 69, default ON =
    // today): the effective plane state (display/osd_overlay.hpp
    // - the menu/gallery force ON, ascent_main resolves it).
    // OFF commits the overlay plane fb=0. Menu thread writes,
    // the commit path reads it every commit.
    std::atomic<bool> osd_overlay_{true};
    // Per second, run thread only. degrade_torn_ counts SEVERE tears
    // only (margin <= -8 ms, display/tear_fallback.hpp): a shallow
    // negative margin at 1080p span 10-11.6 ms is structural on
    // ~every picture (torn 58-60/s, none visible) and tripping
    // degraded on it cost 31% duty. degrade_torn_all_ counts every
    // negative margin for the log; it never trips anything.
    unsigned degrade_torn_ = 0;
    unsigned degrade_torn_all_ = 0;
    unsigned degrade_refused_ = 0;
    unsigned torn_all_win_ = 0, severe_win_ = 0;  // since the last log line
    // span_dist_ is measurement only; no inferred setpoint
    // moves the beam target.
    // Phase Target (DISPLAY > ADVANCED, persisted, default 0):
    // TEAR front mode only, beam target dial -6..+8 ms in 1 ms
    // steps (display/tear_fallback.hpp point 3).
    std::atomic<int> phase_target_ms_{0};
    mutable bus::StdPiMutex phase_status_mu_; std::string phase_status_;
    display::BandingDetector banding_; std::string banding_state_="off";
    // Pipeline config change pending (run 39): menu thread stores
    // the toggle code (1 video mode, 2 Codec Clock, 3 Strips,
    // 4 Early Strip, 5 Bitrate Share, 11 Strip Overlap,
    // 13 Byte Cap; other codes retired), the tick consumes it
    // before feeding that
    // second's pairs - those samples straddle the toggle, so the
    // fit resets and the second is not fed; the fit re-forms
    // from post-toggle pictures only.
    std::atomic<int> config_pending_{0};  // run 79: bitmask, toggles never overwrite each other
    // Per-strip stage timing (run 30, logging only): sums over
    // whole pictures of enc (capture->encoder out), rf (out->
    // here), dec (here->decoded) per strip index, from
    // SliceTimes. Decoder thread writes under mutex_ in
    // queue_frame; run thread logs/resets in the tick.
    // Min beside the mean (run 38): the fastest strip sets the
    // tear/span floor, the mean cannot bound it.
    struct StripTiming { double enc=0, rf=0, dec=0;
                         double enc_min=1e18, rf_min=1e18, dec_min=1e18;
                         unsigned n=0; };
    StripTiming strip_timing_[4];
    display::SpanDistribution span_dist_;
    bus::StdPiMutex span_dist_mu_;
    // Run99 rejected-by-reason: span samples censored split by
    // sentinel / eta-not-after-decode / eta-beyond-refresh.
    std::atomic<unsigned> span_cens_sentinel_{0}, span_cens_order_{0},
        span_cens_range_{0};
    double beam_target_applied_ = -1;  // run thread: last effective target logged
    double live_target_applied_ = -1;  // run99 choke point: last live target noted to lock
    // Pacing/span/duty measurement (display/pacing_stats.hpp), printed
    // on the screen-lock line. LOGGING ONLY - no control loop reads
    // these. pacing_/duty_ are run-thread only; span_ is written by
    // the decoder thread in queue_frame and read on the run thread,
    // so its fields ride atomics (single writer, approximate EWMA).
    display::PacingStats pacing_;
    display::PresentedStats presented_stats_;  // flip intervals, run thread
    // Per-picture timing samples since the last log line (run
    // thread): adopt margin (beam reach - whole dec_end, + = the
    // last strip beat the beam), strip0-ready -> commit, commit ->
    // flip vblank. Summary on the screen-lock line.
    std::vector<double> pic_margin_us_, pic_r0_commit_us_, pic_commit_flip_us_;
    // Per-strip phase (run 86, log-only, display/strip_phase.hpp):
    // phase_i = beam reach of strip i's first row less its decode
    // done stamp, same vblank as pic margin (+ ahead of beam,
    // - beam already passed). Run thread only, sampled at the
    // whole-picture adopt beside pic_margin_us_, printed and
    // cleared on the same 5 s window. No control reads it.
    display::StripPhaseStats strip_phase_;
    // Air-LSQ decomposition (display/air_lsq.hpp): 4 s fit on
    // air capture stamps only. Its period ACTUATES indirectly
    // via the capture-fit base candidate (run97); clock skew
    // beside it is shadow/log only. Run thread only.
    display::AirLsq4s air_lsq_;
    display::CaptureFit capture_fit_;  // run97 fit10s update5s actuating TRACK base
    display::ClockSkewLong clock_skew_;
    int skew_event_tag_ = -1;
    display::PeriodConstancy air_period_constancy_;
    // Late strips (run112 semantics, run113 denominator):
    // direct pooled strip-phase quantile candidates 1/2/5/10%,
    // strip-slot denominator incl missing/superseded slots
    // counted late. Picture fraction is diagnostic only
    // (pic_*). Feeding is owned by the survivorship ledger
    // (display/late_population.hpp): entry anchored at screen
    // offer while TEAR-live, exactly-once per picture/strip.
    // Run thread only; the decoder thread queues events under
    // mutex_ (below) and never touches the ledger/fraction.
    display::LatePopulation late_pop_;
    display::LateFraction& late_ = late_pop_.fraction();
    // Offer/overwrite/drop events from queue_frame (decoder
    // thread, under mutex_), drained on the run thread before
    // frame pick and before tick window reads.
    struct LatePopEvent {
        // CloseSegment rides the same deque (run113 F7):
        // sequence-stamped under mutex_ at the flag setter,
        // so ordering vs offers is exact - an offer queued
        // after a TEAR toggle lands in the new segment, one
        // queued before resolves/excludes in the old.
        enum class Type { Offer, Overwritten, CloseSegment }
            type = Type::Offer;
        display::LatePopulation::Offer offer;
        display::LateSegReason close_reason =
            display::LateSegReason::Config;
        double t_s = 0;  // overwrite/drop/close time
    };
    std::deque<LatePopEvent> late_events_;  // under mutex_
    std::atomic<unsigned> late_events_dropped_{0};
    // Segment-close snapshots collected during drain under
    // mutex_, printed after unlock (run thread only).
    std::vector<display::LatePopulation::SegmentSnapshot>
        late_close_prints_;
    int64_t late_prev_mismatch_ = 0;  // loud transition log
    int64_t late_prev_anchor_mismatch_ = 0;
    // Early picture currently shown (front or commit path):
    // supersede resolution + segment-straddle margin guard.
    uint64_t shown_early_pts_ = 0;
    bool shown_early_valid_ = false;
    uint64_t shown_early_seg_ = 0;
    // Run 90 gated late-% integral (display/late_target.hpp):
    // session-only, default OFF today-exact. Menu thread writes
    // mode atomic; run thread owns controller/offset.
    display::LatePending late_pending_;
    std::atomic<int>& late_mode_pct_ = late_pending_.commanded;
    std::atomic<int>& late_mode_pending_ = late_pending_.pending;
    std::atomic<double> late_offset_us_{0};
    display::LateTarget late_target_;
    bus::StdPiMutex late_mu_;  // menu arm vs run-thread tick (run96)
    uint64_t late_last_judged_us_ = 0;
    unsigned skew_steps_seen_ = 0;    // jump segmentation trigger
    unsigned aged_pics_win_ = 0;
    unsigned slices_missing_win_ = 0;  // run90 population guard      // strip-phase pics at vblank age >2 s
    // Strip-0 queue delay (queue_frame clock less strip-0 decode
    // end) since the last log line, decoder thread writes under
    // mutex_, run thread reads/resets it in the log block under
    // mutex_ too. Front mode's ready event is the decode end
    // itself (queue_frame), so this logs what the old queued
    // event's bias/jitter was - the measurement that proves
    // whether the event change mattered.
    double r0_queue_sum_us_ = 0, r0_queue_max_us_ = 0;
    unsigned r0_queue_n_ = 0;
    bool pacing_racing_ = false;  // ready event pacing_ is fed with
    display::DegradedDuty duty_;
    std::atomic<double> span_ewma_us_{-1};
    std::atomic<uint64_t> span_last_us_{0};
    // Racing is live: the mode is on and degraded mode has not suspended
    // it. The decoder thread reads this in queue_frame.
    bool racing_live() const { return beam_race_.load() && !beam_degraded_.load(); }
    // Run98/101: base beam target is the named constant 4 ms
    // (display/tear_fallback.hpp kBaseBeamTargetUs); the dead
    // Slack Floor walk/tick/p01 gate is deleted completely.
    // Only Late offset / manual Phase compose on the constant.
    // Degraded Hold seconds: 5 (was 30 - at ~85% degraded duty the
    // 30 s penalty box was the stutter; phase-reliability design
    // section 4). Link Fallback R2 asks the same 5. Applies to the next
    // trip, never retroactively; restore grace stays 10 s, and the
    // trip needs 2 consecutive bad seconds (degrade_, tear_fallback.hpp).
    std::atomic<int> degraded_hold_s_{5};
    // Whole-picture slack target from the HUD (DISPLAY > ADVANCED > Slack
    // Target), us. Remembered while beam racing (the lock then runs at
    // beam_slack_us) and applied when racing stops and after a lock reset.
    // Written from the menu thread, read on the screen thread: atomic,
    // like beam_race_.
    std::atomic<double> slack_target_us_{7000};
    // The panel lock is the one VTS owner; no camera-grid
    // sender exists (deleted run 96, wire codes reserved).
    // pts<->ready pairs for the anchor (under mutex_, as ready_us_):
    // the median-slack picture's capture pts, air clock.
    std::vector<std::pair<uint64_t, uint64_t>> ready_pairs_;
    int vtotal_ = 0;  // driven raster lines (ctor); row time = period/vtotal
    double early_boundary_us_ = 0;  // the beam time the gate cleared, for the picture now showing early
    bool early_boundary_valid_ = false;
    double early_vblank_us_ = 0;  // assigned vblank early_boundary_us_ was derived from (run112 alias assigner); 0 = stale/none
    display::RefreshAssigner refresh_assigner_;  // run112 cadence-continuity assigned refresh
    bool early_ambiguous_ = false;  // assigned refresh ambiguous: censor, count missing loud
    bool early_boundary_flag_ = false;  // cliff/alias boundary for strip-phase pic
    unsigned alias_unwrapped_win_ = 0, alias_ambiguous_win_ = 0;
    void reset_assigner_state() {
        refresh_assigner_.reset();
        early_ambiguous_ = false;
        early_boundary_flag_ = false;
        early_boundary_valid_ = false;
    }
    // ---- Late population ledger wiring (run113) ----
    // Decoder thread, mutex_ held: queue only, never feed the
    // ledger/fraction or read run-thread globals. Snapshot
    // fields are copied by value; slice done stamps are
    // atomic loads, rows/expected/pic_seq are set before the
    // unit is offered.
    void queue_late_offer_locked(const DecodedUnit& frame) {
        LatePopEvent ev;
        ev.type = LatePopEvent::Type::Offer;
        auto& o = ev.offer;
        o.t_s = double(clock_us()) / 1e6;
        o.pts = frame.pts;
        o.early = frame.early;
        o.tear_live = beam_tear_.load() && racing_live();
        o.height = frame.height;
        o.dec_end_us = frame.dec_end_ts;
        if (frame.slices) {
            o.expected = frame.slices->expected;
            // pic_seq 0 is also the joiner's no-stamp value;
            // treat it unknown rather than a repeating seq
            // that would break the segment every picture.
            o.seq = frame.slices->pic_seq > 0
                        ? frame.slices->pic_seq : -1;
            for (int i = 0; i < 4; ++i) {
                o.rows[i] = frame.slices->s[i].row;
                o.done_us[i] = frame.slices->s[i].done_us.load();
            }
        }
        queue_late_event_locked(std::move(ev));
    }
    void queue_late_overwritten_locked(uint64_t pts) {
        LatePopEvent ev;
        ev.type = LatePopEvent::Type::Overwritten;
        ev.offer.pts = pts;
        ev.t_s = double(clock_us()) / 1e6;
        queue_late_event_locked(std::move(ev));
    }
    void queue_late_event_locked(LatePopEvent ev) {
        // Bounded: a stalled run loop must not grow this
        // without limit. Drops are counted loud in the late
        // pop line, never silent. Overflow never drops a
        // CloseSegment: the oldest non-close event goes
        // instead, an incoming non-close event drops itself
        // when only closes are queued, and a close queued
        // behind only closes exceeds the bound rather than
        // vanish (a lost close merges two epochs' Late
        // populations silently - the failure this prevents).
        if (late_events_.size() >= 8192) {
            const auto it = std::find_if(
                late_events_.begin(), late_events_.end(),
                [](const LatePopEvent& e) {
                    return e.type !=
                           LatePopEvent::Type::CloseSegment;
                });
            if (it != late_events_.end()) {
                late_events_.erase(it);
                ++late_events_dropped_;
            } else if (ev.type !=
                       LatePopEvent::Type::CloseSegment) {
                ++late_events_dropped_;
                return;
            }
        }
        late_events_.push_back(std::move(ev));
    }
    void queue_late_close_locked(display::LateSegReason reason) {
        LatePopEvent ev;
        ev.type = LatePopEvent::Type::CloseSegment;
        ev.close_reason = reason;
        ev.t_s = double(clock_us()) / 1e6;
        queue_late_event_locked(std::move(ev));
    }
    // Off-run-thread close request (menu/link/flush): enqueue
    // under mutex_ so it sequences exactly against offers.
    void queue_late_close(display::LateSegReason reason) {
        std::lock_guard<std::mutex> lock(mutex_);
        queue_late_close_locked(reason);
    }
    void flush_late_close_prints() {
        for (const auto& snap : late_close_prints_)
            print_late_segment_close(snap);
        late_close_prints_.clear();
    }
    static std::string late_missing_by_class_str(
            const uint64_t by_class[display::kLateMissingClasses]) {
        char buf[256];
        std::snprintf(buf, sizeof(buf),
            "never_offered=%llu superseded_absent=%llu "
            "overwritten=%llu ambiguous=%llu unjudged=%llu "
            "slices_missing=%llu boundary_invalid=%llu",
            (unsigned long long)by_class[0],
            (unsigned long long)by_class[1],
            (unsigned long long)by_class[2],
            (unsigned long long)by_class[3],
            (unsigned long long)by_class[4],
            (unsigned long long)by_class[5],
            (unsigned long long)by_class[6]);
        return buf;
    }
    void print_late_segment_close(
            const display::LatePopulation::SegmentSnapshot& s) {
        printf("late pop segment close: seg %llu reason %s age %.1fs "
               "exp-slots %llu counted %llu present %llu "
               "missing-by-class %s excluded offers %llu slots %llu "
               "excluded-gap %llu excluded-reorder %llu "
               "excluded-epoch %llu pending-open %llu "
               "recon-mismatch %lld anchor-mismatch-pics %lld "
               "anchor-mismatch-slots %lld\n",
               (unsigned long long)s.seg_id,
               display::late_seg_reason_name(s.reason),
               s.t_close_s - s.t_start_s,
               (unsigned long long)s.expected_slots,
               (unsigned long long)s.counted_slots,
               (unsigned long long)s.present_slots,
               late_missing_by_class_str(s.missing_by_class).c_str(),
               (unsigned long long)s.excluded_offers,
               (unsigned long long)s.excluded_slots,
               (unsigned long long)s.excluded_gap_slots,
               (unsigned long long)s.excluded_reorder,
               (unsigned long long)s.excluded_epoch_slots,
               (unsigned long long)s.pending_open,
               (long long)s.mismatch,
               (long long)s.anchor_mismatch_pics,
               (long long)s.anchor_mismatch_slots);
        if (s.anchor_mismatch_pics != 0 ||
            s.anchor_mismatch_slots != 0)
            printf("late pop LATE POP ANCHOR MISMATCH segment %llu "
                   "close anchor-mismatch-pics %lld "
                   "anchor-mismatch-slots %lld - seq span vs "
                   "accounted pictures do not balance\n",
                   (unsigned long long)s.seg_id,
                   (long long)s.anchor_mismatch_pics,
                   (long long)s.anchor_mismatch_slots);
        if (s.mismatch != 0)
            printf("late pop LATE POP MISMATCH segment %llu close "
                   "recon-mismatch %lld - denominator books do not "
                   "balance, Late population untrusted\n",
                   (unsigned long long)s.seg_id,
                   (long long)s.mismatch);
    }
    // Run-thread tick closes (config / jump / source):
    // enqueue CloseSegment in deque order against undrained
    // offers, then drain immediately - offers queued before
    // the close land in the closing segment, offers after
    // it in the new one, and the close still lands this
    // tick before any window read (tick semantics preserved;
    // a direct close_segment here jumped the deque and
    // re-homed undrained pre-close offers into the new
    // segment). Pending entries exclude in the closing
    // segment; nothing is seeded missing into the next.
    void queue_late_close_and_drain(display::LateSegReason reason) {
        queue_late_close(reason);
        drain_late_events();
    }
    // Resolve an open entry from its offer snapshot
    // (supersede/overwrite/whole-only adopt): present strips
    // judged against the assigned refresh, only absent slots
    // missing. Ambiguous censors all; no assigned refresh is
    // boundary_invalid. Returns false when not open (already
    // resolved/excluded - caller decides if that is a diag).
    bool resolve_late_from_snapshot(
            uint64_t pts,
            display::LatePopulation::ResolveKind kind, double t_s) {
        display::LatePopulation::Entry e;
        if (!late_pop_.entry_snapshot(pts, e)) return false;
        display::LatePopulation::Resolution r;
        r.t_s = t_s;
        r.pts = pts;
        r.expected = e.expected;
        r.boundary = e.boundary;
        if (e.assignment_known && e.ambiguous) {
            r.kind = display::LatePopulation::ResolveKind::Ambiguous;
            return late_pop_.resolve(r);
        }
        if (!e.assignment_known || !(e.assigned_vblank_us > 0)) {
            r.kind =
                display::LatePopulation::ResolveKind::BoundaryInvalid;
            return late_pop_.resolve(r);
        }
        r.kind = kind;
        double worst = 0;
        bool judged = false;
        for (int i = 0; i < e.expected && i < 4; ++i) {
            double ph = 0;
            if (e.done_us[i] &&
                display::strip_phase_us(e.assigned_vblank_us,
                                        e.rows[i], e.height,
                                        uint32_t(height_),
                                        row_time_us(),
                                        e.done_us[i], ph)) {
                r.have[i] = true;
                r.phase_us[i] = ph;
                if (!judged || ph < worst) worst = ph;
                judged = true;
            }
        }
        r.judged = judged;
        r.worst_us = worst;
        return late_pop_.resolve(r);
    }
    // Drain queued decoder-thread events. mutex_ held by
    // the caller (frame pick) or by drain_late_events()
    // (tick): processing under the lock orders an offer
    // before the pick that shows it. No printf under the
    // lock: close snapshots collect into late_close_prints_
    // and print after unlock. Batch-capped per loop
    // iteration (FIFO order preserved; tick drains all
    // before window reads). Overflow drops the oldest
    // non-close event in queue_late_event_locked (never a
    // CloseSegment) with a counter the grader fails on, and
    // anchor/pending-age name the leak.
    void drain_late_events_locked(size_t batch_cap) {
        size_t done = 0;
        while (!late_events_.empty() && done < batch_cap) {
            ++done;
            LatePopEvent ev = std::move(late_events_.front());
            late_events_.pop_front();
            if (ev.type == LatePopEvent::Type::CloseSegment) {
                late_close_prints_.push_back(
                    late_pop_.close_segment(ev.close_reason,
                                            ev.t_s));
                reset_assigner_state();
                continue;
            }
            if (ev.type == LatePopEvent::Type::Overwritten) {
                resolve_late_from_snapshot(
                    ev.offer.pts,
                    display::LatePopulation::ResolveKind::Overwritten,
                    ev.t_s);
                continue;
            }
            // Pts reuse while open with a new seq: resolve
            // the old entry per-slot before the new offer
            // enters (ledger auto-resolve is the backstop).
            {
                display::LatePopulation::Entry old;
                if (late_pop_.entry_snapshot(ev.offer.pts, old) &&
                    ev.offer.seq > 0 && old.seq > 0 &&
                    ev.offer.seq != old.seq)
                    resolve_late_from_snapshot(
                        ev.offer.pts,
                        display::LatePopulation::ResolveKind::Superseded,
                        ev.offer.t_s);
            }
            const auto res = late_pop_.offer(ev.offer);
            display::LatePopulation::SegmentSnapshot closed;
            if (late_pop_.take_closed_snapshot(closed)) {
                // Seq break inside offer: cadence epoch broke
                // with it, reset before assigning the entry
                // that opened the new segment. Print queued
                // for after unlock, exactly once.
                reset_assigner_state();
                late_close_prints_.push_back(closed);
            }
            (void)res;
            // Assigned refresh at entry, for every entered
            // picture (shown, superseded, overwritten and
            // whole-only alike): cadence continuity sees the
            // whole stream, and resolution never guesses a
            // refresh the assigner did not give. Normally one
            // unassigned entry (this offer's); an epoch-
            // restart replay enters its buffered pictures
            // inside this offer, and all of them assign here
            // in offer order before the next event drains.
            for (const auto& e : late_pop_.unassigned_open()) {
                const uint64_t strip0_done = e.done_us[0]
                    ? e.done_us[0] : e.dec_end_us;
                const double v =
                    strip0_done ? vblank_for(strip0_done) : 0;
                if (v && strip0_done) {
                    const auto assigned = refresh_assigner_.assign(
                        v, strip0_done,
                        panel_period_now(strip0_done),
                        expected_margin_us_.load());
                    if (assigned.alias_unwrapped)
                        ++alias_unwrapped_win_;
                    if (assigned.ambiguous) ++alias_ambiguous_win_;
                    late_pop_.set_assignment(
                        e.pts, assigned.vblank_us,
                        assigned.ambiguous,
                        assigned.boundary ||
                            assigned.alias_unwrapped);
                } else {
                    late_pop_.set_assignment(e.pts, 0, false, false);
                }
            }
        }
    }
    void drain_late_events() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            drain_late_events_locked(SIZE_MAX);  // tick: drain all
        }
        flush_late_close_prints();
    }
    // Early picture shown (front or commit path): the
    // previous shown early whose whole never adopted resolves
    // superseded per-slot; this picture's boundary globals
    // come from its ledger assignment in TEAR.
    void note_early_shown(const DecodedUnit& frame) {
        if (shown_early_valid_ && shown_early_pts_ != frame.pts)
            resolve_late_from_snapshot(
                shown_early_pts_,
                display::LatePopulation::ResolveKind::Superseded,
                double(frame.dec_end_ts) / 1e6);
        shown_early_pts_ = frame.pts;
        shown_early_valid_ = true;
        shown_early_seg_ = late_pop_.seg_id();
        late_pop_.mark_shown(frame.pts);
        if (!beam_tear_.load()) return;  // gated: early_safe owns globals
        display::LatePopulation::Entry e;
        if (late_pop_.entry_snapshot(frame.pts, e) &&
            e.assignment_known) {
            early_ambiguous_ = e.ambiguous;
            early_boundary_flag_ = e.boundary;
            early_vblank_us_ = e.assigned_vblank_us;
            early_boundary_valid_ =
                e.assigned_vblank_us > 0 && !e.ambiguous;
            if (early_boundary_valid_) {
                early_boundary_us_ = e.assigned_vblank_us;
                if (e.expected >= 2 && e.expected <= 4 && e.height) {
                    const double reach = display::beam_reach_us_d(
                        e.assigned_vblank_us, e.rows[e.expected - 1],
                        e.height, uint32_t(height_), row_time_us());
                    if (reach) early_boundary_us_ = reach;
                }
            }
        } else {
            // Excluded/straddle early: no assignment to judge
            // by, margin unjudged rather than fossil-read.
            early_ambiguous_ = false;
            early_boundary_flag_ = false;
            early_boundary_valid_ = false;
            early_vblank_us_ = 0;
        }
    }
    uint64_t ui_defer_since_us_ = 0;  // when the current UI-only deferral window started (run thread only)
    std::atomic<uint64_t> early_shown_{0}, early_adopted_{0}, early_late_{0}, early_refused_{0};
    int64_t last_refused_pts_ = -1;  // run thread only: the refused picture, counted once
    std::deque<std::shared_ptr<DecodedUnit>> held_;  // under mutex_
    std::atomic<bool> in_order_{false};
    unsigned in_order_clear_s_ = 0, in_order_s_ = 0;
    std::atomic<unsigned> held_dropped_{0};
    void set_in_order(bool on) {
        if (on == in_order_) return;
        bus::AfterUnlock say;
        std::lock_guard<std::mutex> lock(mutex_);
        in_order_ = on;
        for (const auto& h : held_)
            if (h) queue_late_overwritten_locked(h->pts);
        held_.clear();
        say("screen lock: %s\n", on ? "pictures near the deadline - shown in order, one a refresh"
                                       : "pictures clear of the deadline - newest first again");
    }
    std::vector<uint64_t> ready_us_;  // under mutex_
    display::ClockLock clock_lock_;
    // Fast Settle (HUD: DISPLAY > ADVANCED > Fast Settle): the settle
    // cell the running lock has (0 Standard, 1 Fast, 2 SCHED). Atomic:
    // set_settle_mode (menu thread) writes it, clock_lock_start
    // (screen thread) re-applies it to a fresh lock.
    std::atomic<int> settle_mode_{0};
    // SCHED event-line counters last logged (tick thread).
    unsigned settle_events_logged_ = 0, reacquire_logged_ = 0, jump_logged_ = 0, late_seg_logged_ = 0;
    unsigned seg_logged_ = 0, pulse_done_logged_ = 0, pulse_cancel_logged_ = 0;  // run98
    int late_prev_state_ = -1;
    bool late_prev_unreachable_ = false;  // run104 L18 transition log
    unsigned prior_released_logged_ = 0, acq_trap_logged_ = 0, target_delta_logged_ = 0;
    // Commit lead: fixed internal 2.0 ms (run87 prune, run99
    // handler/virtual/setting deleted). TEAR slack is measured
    // to vblank-lead, so this is phase geometry, not a dial.
    std::atomic<bool> clock_lock_on_{false};
    // Timing source (run 87, display/panel_period.hpp): refresh
    // measured from real flips only; predicted TEAR ticks are
    // counted, never consumed. Period used = trim-derived.
    display::RefreshMeasure refresh_;
    display::VblankDualLog vblank_dual_;  // old nominal vs new period grid
    uint64_t lock_next_us_ = 0, lock_log_us_ = 0, lock_saved_us_ = 0;
    long long trim_written_ppb_ = LLONG_MIN;
    std::vector<double> lock_slacks_;  // since the last log line
    unsigned lock_late_ = 0;           // pictures that missed their deadline since then
    // Where refreshes go without a new picture, since the last log line:
    // flips that landed a vblank late (the commit went after its deadline),
    // pictures replaced by a newer one before they were shown.
    unsigned lock_missed_vblanks_ = 0;
    // Replaced split: whole-discarded (a whole picture overwritten
    // untaken - the drop metric; ~0 racing since adopt moved before
    // the deadline wait), early superseded by its own whole (normal
    // completion), early superseded by the next picture (a dropped
    // picture). lock_replaced_ is the whole-discarded count and is
    // what sample qualification keys on.
    std::atomic<unsigned> lock_replaced_{0};
    std::atomic<unsigned> lock_replaced_early_whole_{0};
    std::atomic<unsigned> lock_replaced_early_next_{0};
    unsigned lock_replaced_prev_ = 0; bool lock_prev_degraded_ = false, lock_prev_racing_ = false;  // sample qualification, tick thread
    bool latest_taken_ = true;  // under mutex_: latest_ was picked up by the loop

    static bool write_text(const char *path, const std::string &text) {
        FILE *f = std::fopen(path, "w");
        if (!f) return false;
        const bool ok = std::fputs(text.c_str(), f) >= 0;
        return std::fclose(f) == 0 && ok;
    }
    void write_trim(double ppm) {
        const long long ppb = std::llround(ppm * 1000);
        if (ppb == trim_written_ppb_) return;
        if (write_text(kTrimParam, std::to_string(ppb) + "\n")) trim_written_ppb_ = ppb;
    }
    // The lock moves the trim once a second; the clock gets there in a
    // straight line over that second, a little at every refresh (a 4 ppm
    // jump at once made the LT9611's PCR re-lock now and then: a black
    // screen).
    double ramp_from_ = 0, ramp_to_ = 0;
    uint64_t ramp_start_us_ = 0;
    void ramp_trim(double ppm, uint64_t now) {
        ramp_from_ = ramp_now(now);
        ramp_to_ = ppm;
        ramp_start_us_ = now;
    }
    double ramp_now(uint64_t now) const {
        if (!ramp_start_us_) return ramp_to_;
        const double f = std::clamp(double(now - ramp_start_us_) / 1e6, 0.0, 1.0);
        return ramp_from_ + (ramp_to_ - ramp_from_) * f;
    }
    // The one period grid (run 87): trim-derived actual panel
    // period, goggle-clock us. Positive trim = slower panel =
    // longer period (kernel patch 0039; display/panel_period.hpp
    // for the sign proof and the camlock report's backwards
    // sign). Every period consumer uses this or is listed
    // deliberately nominal in the run-87 report.
    double panel_period_now(uint64_t now) const {
        return display::panel_period_us(double(frame_us_), ramp_now(now));
    }
    double row_time_us() const {
        return vtotal_ ? panel_period_now(clock_us()) / double(vtotal_) : 0;
    }
    // Before the first modeset: the saved rate, so the bridge locks to it.
    void clock_lock_start() {
        if (access(kTrimParam, W_OK) != 0) {
            printf("screen lock: no artosyn_dsi.clock_trim_ppb on this firmware\n");
            return;
        }
        double ppm = 0;
        if (FILE *f = std::fopen(kTrimSaved, "r")) {
            char line[96], key[32], extra;
            long long ppb = 0;
            while (std::fgets(line, sizeof line, f)) {
                if (std::sscanf(line, "%31s %lld %c", key, &ppb, &extra) == 2) saved_rates_[key] = ppb;
                else if (std::sscanf(line, "%lld %c", &ppb, &extra) == 1) saved_rates_["default"] = ppb;  // the old form
            }
            std::fclose(f);
        }
        for (auto it = saved_rates_.begin(); it != saved_rates_.end();)
            it = std::llabs(it->second) < 290000 ? std::next(it) : saved_rates_.erase(it);  // run 79: clamp-censored saved rate is poison, drop it
        const bool have_saved = saved_rates_.count("default") != 0;
        // Run 80: deterministic sane baseline, not 0 ppm.
        // Logged camera rate -160..-260 ppm; starting trim
        // at 0 guaranteed a long acquisition slew and the
        // encoder-tear transient on every goggle restart.
        ppm = have_saved ? saved_rates_["default"] / 1000.0
                         : display::ClockLock::kBaselineRatePpm;
        // A fresh lock: the beam-race mode the startup path already applied
        // (or the menu, before a restart) survives it, or the lock would
        // silently fall back to the whole-picture target while the screen
        // still races (set_beam_race early-returns when already on, so
        // nothing would re-apply it).
        const bool racing = clock_lock_.beam_race();
        clock_lock_ = display::ClockLock(ppm);
        clock_lock_.set_beam_race(racing);
        // Likewise the Fast Settle cell: a fresh lock reverts to
        // Standard, so re-apply the remembered one. SCHED seeds
        // base/trim from the saved default rate estimated (prior
        // sigma 30) instead of blending the first noisy fit away
        // from a good prior.
        clock_lock_.set_settle_mode(settle_mode_.load());
        if (settle_mode_.load() == 2 && have_saved)
            clock_lock_.seed_saved_rate(ppm);
        else if (settle_mode_.load() == 2)
            clock_lock_.seed_baseline_rate();
        // Likewise the HUD slack target: a fresh lock reverts to the 7 ms
        // default, so re-apply the remembered one (whole-picture only --
        // while racing the lock runs at beam_slack_us).
        if (!racing) clock_lock_.set_target_us(slack_target_us_.load());
        // Fresh lock beam target: constant 4 ms base, recomposed
        // with Late/Phase at the next tick.
        clock_lock_.set_beam_target_us(display::kBaseBeamTargetUs);
        live_target_applied_ = -1;  // fresh lock: no phantom target step
        seg_logged_ = clock_lock_.segment_id();
        pulse_done_logged_ = clock_lock_.pulse_done_count();
        pulse_cancel_logged_ = clock_lock_.pulse_cancel_count();
        jump_logged_ = clock_lock_.jump_count();
        late_seg_logged_ = clock_lock_.late_segment_count();
        clock_lock_on_ = true;
        ramp_from_ = ramp_to_ = ppm;
        ramp_start_us_ = 0;
        write_trim(ppm);
        printf("screen lock: pixel clock trim %+.1f ppm at start (%s)\n", ppm,
               have_saved ? "saved, validated" : "baseline -210/60, none saved");
    }
    // Late pending consumer: menu-thread synchronous on arm,
    // run-thread every judged second.
    // Run 92 WIRING FIX: the Late pending/link-loss consumer
    // must run every judged second, never behind a deleted
    // feature's engaged check (that left Late NEVER armed
    // run90/91 despite menu ARMED).
    // Run96: consumer runs synchronously on arm (menu thread,
    // unlinked included) and every tick; disarm offset step is
    // noted to the lock model, never unmodelled.
    // judged=true only from the judged-second tick: the
    // commanded!=running >2 judged-seconds fault counts those,
    // not menu-thread synchronous consumes or bad seconds.
    void apply_late_pending(uint64_t now, bool judged = false) {
        bus::AfterUnlock say;
        std::lock_guard<std::mutex> lock(late_mu_);
        // Run113: link-loss gap segments the Late population
        // whether or not Late/Phase is armed (shadow
        // denominator too); offset revert below stays gated
        // on an armed dial as before.
        if (late_last_judged_us_ && now > late_last_judged_us_ &&
            now - late_last_judged_us_ > 10000000)
            queue_late_close(display::LateSegReason::LinkLoss);
        if (late_last_judged_us_ && now > late_last_judged_us_ &&
            now - late_last_judged_us_ > 10000000 &&
            (late_target_.mode_pct() != 0 || phase_target_ms_.load() != 0)) {
            const double delta = late_target_.link_loss();
            late_offset_us_.store(0);
            // Run101: Late % and Phase are persisted operating
            // points (Alex). Link loss reverts running offset
            // loud and re-arms from commanded on return; it
            // does not zero the persisted dials.
            const int commanded = late_pending_.commanded.load();
            late_pending_.note_link_loss();
            if (commanded != 0) late_pending_.force_command(commanded);
            say("display: late target link-loss gap - offset step %+.0f us reverted, re-arming commanded %d%%, manual Phase %+d ms persisted retained (target step noted at composition)\n",
                   delta, commanded, phase_target_ms_.load());
        }
        double delta = 0;
        if (const int lp = late_pending_.consume(late_target_, &delta); lp >= 0) {
            late_offset_us_.store(late_target_.offset_us());
            queue_late_close(display::LateSegReason::LateSegment);
            say("display: late target %s RUNNING (controller mode %d%%, persisted, offset step %+.0f us noted at composition, window discard pending tick)\n",
                   lp ? (std::to_string(lp) + "% ARMED").c_str() : "OFF",
                   late_target_.mode_pct(), delta);
        }
        const bool judged_fault = judged &&
            late_pending_.note_judged_second(late_target_);
        if (judged_fault || late_pending_.wiring_fault(late_target_))
            say("display: late target COMMANDED %d%% != RUNNING %d%% controller %d%% mismatch %u judged s - WIRING FAULT delivery-blocking\n",
                   late_mode_pct_.load(), late_pending_.running.load(),
                   late_target_.mode_pct(), late_pending_.mismatch_s());
    }
    void bad_second() { apply_late_pending(clock_us()); }
    // Once a second the lock. Two tick purposes, split (run 87):
    // a REAL flip vblank measures refresh (EMA, residual); a
    // PREDICTED TEAR vblank only ticks estimator cadence and is
    // counted - it must never update the refresh EMA, or the EMA
    // converges to the nominal grid the prediction was made on
    // (the camlock timing-source bug).
    void clock_lock_tick(double vblank_us, bool real_flip) {
        const uint64_t now0 = clock_us();
        if (real_flip)
            refresh_.note_real_flip(uint64_t(vblank_us), double(frame_us_),
                                    panel_period_now(now0), video_active_,
                                    &lock_missed_vblanks_);
        else
            refresh_.note_predicted_tick();
        const uint64_t now = clock_us();
        if (clock_lock_on_) {
            // Run98 frame-rate pulse servo (this tick is per
            // flip / per TEAR adopt): servo owns trim directly,
            // no 1 s ramp lag; non-pulse ramp unchanged. Every
            // written trim is noted for applied integral.
            double applied_ppm;
            if (clock_lock_.pulse_active()) {
                applied_ppm = clock_lock_.pulse_servo(double(now) / 1e6);
                ramp_from_ = ramp_to_ = applied_ppm;
                ramp_start_us_ = 0;
            } else {
                applied_ppm = ramp_now(now);
            }
            write_trim(applied_ppm);
            clock_lock_.note_applied_trim(double(now) / 1e6, applied_ppm);
            if (clock_lock_.pulse_done_count() != pulse_done_logged_) {
                pulse_done_logged_ = clock_lock_.pulse_done_count();
                const auto& ps = clock_lock_.last_pulse();
                printf("screen lock: t=%.1f PULSE done reason %s excess %.0f us correction %.0f us peak-dev %.0f ppm duration %.2f s err-at-fire %+.0f us evidence %+.0f us residual-err %+.0f us base %+.1f->%+.1f ppm history n %u segments %u trim-written %.1f ppm commanded %.1f ppm\n",
                       double(now) / 1e6,
                       display::ClockLock::pulse_reason_name(ps.reason),
                       ps.excess_us, ps.correction0_us, ps.peak_dev_ppm,
                       ps.duration_s, ps.err_at_fire_us,
                       ps.innov_at_fire_us, ps.residual_err_us,
                       ps.base_start_ppm, ps.base_end_ppm,
                       ps.history_n, ps.history_segments,
                       double(trim_written_ppb_) / 1000.0,
                       clock_lock_.trim_ppm());
            }
            if (clock_lock_.pulse_cancel_count() != pulse_cancel_logged_) {
                pulse_cancel_logged_ = clock_lock_.pulse_cancel_count();
                const auto& ps = clock_lock_.last_cancel();
                printf("screen lock: t=%.1f PULSE cancel reason %s cancel %s excess %.0f us correction %.0f us peak-dev %.0f ppm duration %.2f s err-at-fire %+.0f us evidence %+.0f us residual-err %+.0f us base %+.1f->%+.1f ppm history n %u segments %u\n",
                       double(now) / 1e6,
                       display::ClockLock::pulse_reason_name(ps.reason),
                       display::ClockLock::pulse_cancel_name(ps.cancel),
                       ps.excess_us, ps.correction0_us, ps.peak_dev_ppm,
                       ps.duration_s, ps.err_at_fire_us,
                       ps.innov_at_fire_us, ps.residual_err_us,
                       ps.base_start_ppm, ps.base_end_ppm,
                       ps.history_n, ps.history_segments);
            }
        }
        if (!clock_lock_on_ || now < lock_next_us_) return;
        lock_next_us_ = now + 1000000;
        apply_late_pending(now, true);
        // Run113: queued offer/overwrite events and pending
        // segment closes land before this tick reads any
        // Late window (innov1s, fit, 5 s log).
        drain_late_events();
        // Run99: the /tmp beam-race hook is deleted. It silently
        // overrode the saved Beam Racing setting with no menu or
        // log indication (Alex: real HUD toggles, never /tmp).
        // Another air unit (told at link-up, before its pictures): the lock
        // aims at its own camera rate, slewing there (a step would be a PCR
        // re-lock, seen as a black screen: six of six on the SteadyDigital).
        std::string source;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            source = pending_source_;
        }
        if (!source.empty() && source != source_) {
            const bool had_source = !source_.empty();
            source_ = source;
            if (had_source)
                queue_late_close_and_drain(
                    display::LateSegReason::SourceChange);
            pacing_.discontinuity();  // another air unit: new measurement session
            duty_.reset();
            span_ewma_us_.store(-1);
            span_last_us_.store(0);
            { std::lock_guard<std::mutex> lock(span_dist_mu_); span_dist_.reset(); }
            const auto it = saved_rates_.find(source_);
            if (it != saved_rates_.end()) {
                const double ppm = it->second / 1000.0;
                clock_lock_.expect_rate(ppm);
                printf("screen lock: air unit %s, camera %+.1f ppm (saved), trim %+.1f ppm going there\n",
                       source_.c_str(), ppm, clock_lock_.trim_ppm());
            } else {
                clock_lock_.reset();
                live_target_applied_ = -1;  // reset lock: no phantom target step
                if (settle_mode_.load() == 2) clock_lock_.seed_baseline_rate();
                printf("screen lock: air unit %s, camera rate not known yet (baseline prior -210/60)\n", source_.c_str());
            }
        }
        std::vector<uint64_t> ready;
        std::vector<std::pair<uint64_t, uint64_t>> pairs;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ready.swap(ready_us_);
            pairs.swap(ready_pairs_);
        }
        // 1:1 only, with enough pictures to go by.
        // No judgement this second: the degrade budget is per second of
        // racing, so drop this second's torn/refused counts instead of
        // letting them accumulate into a later second's window and trip
        // on a sum that never exceeded the rate in any one second.
        if (ready.size() < 30) { printf("screen lock: UNJUDGED ready %zu (<30) - window segmented, counts not dumped into next judged window\n", ready.size()); pic_margin_us_.clear(); lock_slacks_.clear(); torn_all_win_ = severe_win_ = 0; degrade_torn_ = degrade_torn_all_ = degrade_refused_ = 0; set_in_order(false); bad_second(); return; }
        const double interval = double(ready.back() - ready.front()) / double(ready.size() - 1);
        if (std::fabs(interval / panel_period_now(now) - 1) > 0.03) { printf("screen lock: UNJUDGED interval %.0f us off period %.0f - window segmented\n", interval, panel_period_now(now)); pic_margin_us_.clear(); lock_slacks_.clear(); torn_all_win_ = severe_win_ = 0; degrade_torn_ = degrade_torn_all_ = degrade_refused_ = 0; set_in_order(false); bad_second(); return; }
        late_last_judged_us_ = now;  // judged second anchor (link-loss disarm)
        // A judged second: pictures are flowing 1:1. A mode change
        // since the last one lands here (grace from now, pictures
        // flowing, not from the toggle), and a judged gap means
        // link-up - the settle inhibit anchors here (run 32,
        // display/tear_fallback.hpp point 4), because the old
        // mode-set grace had expired long before a cold link
        // settled and trips clustered in the transient.
        if (degrade_mode_changed_.exchange(false)) degrade_.mode_changed(now);
        if (degrade_.note_judged(now) && beam_race_)
            printf("display: degraded settle inhibit 10 s from link-up (tear fallback %s) - severe tears counted, no degraded trip while the phase settles\n",
                   tear_fallback_.load() ? "on" : "off");
        const double P = panel_period_now(now), V = vblank_us;
        // Estimator sample qualification, judged once for both
        // estimators (the panel-lock branch below reuses it):
        // no transition seconds, no replaced-heavy seconds, tag
        // the ready event so populations never mix in a fit.
        const unsigned replaced_now_q = lock_replaced_.load();
        const unsigned replaced_delta_q = replaced_now_q >= lock_replaced_prev_
            ? replaced_now_q - lock_replaced_prev_ : replaced_now_q;
        const bool transition_q = beam_degraded_.load() != lock_prev_degraded_ ||
                                  racing_live() != lock_prev_racing_;
        const bool qualified_q = !transition_q &&
            replaced_delta_q * 2 < ready.size() + replaced_delta_q;
        const int event_tag_q = !racing_live() ? 0 : beam_tear_.load() ? 2 : 1;
        // Advance the qualification baselines every judged second.
        lock_replaced_prev_ = replaced_now_q;
        lock_prev_degraded_ = beam_degraded_.load();
        lock_prev_racing_ = racing_live();
        // Air-LSQ decomposition feed (period = capture-base input): air
        // stamps always (camera truth whatever the ready event);
        // skew pairs only qualified, floor population resets on
        // ready-event change. A pipeline config toggle steps
        // span/phase geometry: clear every population straddling
        // it (span distribution, CURRENT median
        // history, late-fraction buckets) and re-acquire SCHED,
        // or old geometry state holds the new one at the wrong
        // phase indefinitely (run 82 MILD switch).
        bool config_reset_this_second = false;
        if (const int cfgmask = config_pending_.exchange(0)) {
            config_reset_this_second = true;
            const int cfg = __builtin_ctz(unsigned(cfgmask)) + 1;
            clock_lock_.note_config_change();
            capture_fit_.segment();  // config: populations clear
            seg_logged_ = clock_lock_.segment_id();
            { std::lock_guard<std::mutex> lock(span_dist_mu_);
              span_dist_.reset(); }
            span_ewma_us_.store(-1);
            static const char* const kCfgNames[] = {
                "?", "video mode", "codec clock", "strips", "early strip",
                "bitrate share", "rdo skip", "strip shape", "loop filter",
                "strip geom", "search prune", "strip overlap", "chroma qp", "byte cap"};
            printf("screen lock: config reset (%s%s) - populations re-form from post-toggle pictures\n",
                   kCfgNames[cfg >= 1 && cfg <= 13 ? cfg : 0],
                   (cfgmask & (cfgmask - 1)) ? "+more" : "");
            clock_skew_.reset();  // pipeline delay floor steps; air stamps do not
            queue_late_close_and_drain(
                display::LateSegReason::Config);
            for (const auto& pr : pairs) air_lsq_.feed(pr.first);
        } else {
            for (const auto& pr : pairs) air_lsq_.feed(pr.first);
            if (event_tag_q != skew_event_tag_) {
                clock_skew_.reset();
                skew_event_tag_ = event_tag_q;
            }
            if (qualified_q)
                for (const auto& pr : pairs)
                    clock_skew_.feed(pr.first, pr.second);
            // Clock-skew step detector is shadow/log only: the
            // one offset candidate owns Late-window segmentation
            // (jump_count below); a second detector segmenting
            // Late independently delayed refill twice per jump.
            if (clock_skew_.steps() != skew_steps_seen_) {
                skew_steps_seen_ = clock_skew_.steps();
                printf("screen lock: skew step #%u shadow only - Late window owned by offset candidate\n",
                       skew_steps_seen_);
            }
        }
        // Measurement only: ready-interval pacing for this judged
        // second, and the degraded duty tally. A ready-event change
        // (racing/degraded toggle) is a discontinuity, so strip-0 and
        // whole-picture intervals never mix in one window.
        if (racing_live() != pacing_racing_) {
            pacing_.discontinuity();
            pacing_racing_ = racing_live();
        }
        for (const uint64_t r : ready) pacing_.add_ready(r, P);
        duty_.judged_second(beam_degraded_.load());
        std::vector<double> slacks;
        slacks.reserve(ready.size());
        // The lead the commit deadline uses, read once for the whole
        // second: a toggle mid-second must not split the samples (and
        // their median) across two deadlines.
        const uint64_t lead_us = display::kCommitLeadDefaultUs;
        for (const uint64_t r : ready) {
            // The first deadline (a vblank less the lead) not before r.
            const double slack = display::commit_slack_us(r, V, P, lead_us);
            slacks.push_back(slack);
            lock_slacks_.push_back(slack);
        }
        const double median = display::circular_median_slack_us(
            slacks, P, clock_lock_.target_us());  // target+-P/2, wrap-split safe
        // Run112: lock-offset/residual pricing deleted; Late prices
        // the direct pooled strip quantile (late_fraction.hpp).
        // Slack percentiles (p01/p05/p95 in the log line) are
        // margin/distribution logging only (Alex: percentiles
        // for margin, not SCHED) - never fed to the lock.
        // Late: ready past the deadline the slack's median aims at.
        unsigned near = 0;
        for (const double x : slacks) {
            if (std::fabs(x - median) > P / 2) { ++lock_late_; }
            if (x < kNearUs || x > P - kNearUs) ++near;
        }
        // Beam racing shows newest immediately; holding pictures in order
        // would show the oldest instead. The lock's own 1:1 gate above
        // already keeps it off at overspeed.
        if (near && !beam_race_) {
            in_order_clear_s_ = 0;
            set_in_order(true);
        } else if (in_order_ && ++in_order_clear_s_ >= kClearS) {
            set_in_order(false);
        }
        if (in_order_) ++in_order_s_;
        // Beam target: constant 4 ms base, plus the persisted
        // Phase dial in TEAR front mode only. No inferred
        // setpoint moves this target. Tear Fallback
        // suspends racing (whole-picture target runs meanwhile);
        // the beam target itself is constant+Late/Phase.
        {
            double p95;
            { std::lock_guard<std::mutex> lock(span_dist_mu_); p95 = span_dist_.p95_us(); }
            const bool front = beam_tear_.load();
            const int phase_ms = phase_target_ms_.load();
            // Run 90: late integral offset owns target only in
            // TEAR with manual Phase 0 (mutual exclusion also
            // enforced in menu handler + controller freeze).
            const double late_off = (front && phase_ms == 0 &&
                late_target_.mode_pct() != 0)
                ? late_target_.offset_us() : 0;
            double eff = late_off != 0
                ? display::late_effective_target_us(
                      display::kBaseBeamTargetUs, late_off)
                : display::effective_beam_target_us(
                      display::kBaseBeamTargetUs, front, phase_ms);
            if (eff != clock_lock_.beam_target_us())
                clock_lock_.set_beam_target_us(eff);
            // Tear-hold expectation (run106): slack is measured
            // to vblank-lead, so an on-target picture has
            // V* - strip0_done = eff + lead. Published here, at
            // the one composition of eff (base + Phase dial
            // clamped / Late offset clamped), never hardcoded
            // in the decision.
            expected_margin_us_.store(
                eff + double(display::kCommitLeadDefaultUs));
            // Run99 target-step choke point: note eff-prev_eff
            // for the LIVE target (beam eff while racing, slack
            // target otherwise) here, where it actually moves,
            // and nowhere else. Source notes (Phase dial, Late
            // delta/disarm, slack dial) fired when the dial
            // moved even if gated/clamped/not live, and missed
            // mode-exit/degrade moves entirely; both directions
            // are fixed by noting only this composition.
            {
                const double live = racing_live() ? eff
                                                  : slack_target_us_.load();
                if (live_target_applied_ >= 0 &&
                    live != live_target_applied_)
                    clock_lock_.note_target_step(
                        live - live_target_applied_);
                live_target_applied_ = live;
            }
            if (eff != beam_target_applied_) {
                if (phase_ms != 0)
                    printf("display: beam target %.1f ms (span-target deleted, phase target %+d ms%s bench-session, phase-auto deleted, span p95[ewma,censored] %.1f ms, constant level %.1f ms)\n",
                           eff / 1000.0, phase_ms,
                           front ? "" : " ignored-gated",
                           p95 >= 0 ? p95 / 1000.0 : -1.0,
                           display::kBaseBeamTargetUs / 1000.0);
                beam_target_applied_ = eff;
            }
        }
        // Run99: the /tmp screen-lock hooks are deleted, same
        // silent-override class as above.
        double ppm;
        {
            // Sample qualification (phase-reliability design 2.3):
            // no transition seconds (degraded/racing changed), no
            // replaced-heavy seconds (median describes pictures
            // never shown), tag the ready event so strip-0 and
            // whole-picture samples never mix in one fit.
            lock_replaced_prev_ = replaced_now_q;
            lock_prev_degraded_ = beam_degraded_.load();
            lock_prev_racing_ = racing_live();
            const unsigned diverged_before = clock_lock_.diverged();
            // Off-target watchdog suppression (run 34): Phase
            // Target != 0 deliberately parks slack off target;
            // that is the requested state, not estimator
            // divergence. Clamp watchdog stays armed either way.
            const bool suppress_off_target =
                phase_target_ms_.load() != 0;
            // Run112: level recovery fires at all Phase offsets;
            // suppress_off_target is watchdog-only. Dial steps are
            // guarded by note_target_step + 10 s level inhibit.
            ppm = clock_lock_.update(double(now) / 1e6, median, P,
                                     qualified_q, event_tag_q,
                                     suppress_off_target);
            if (clock_lock_.segment_id() != seg_logged_) {
                // Pure offset step: capture history retained,
                // new intercept segment (run98).
                while (seg_logged_ < clock_lock_.segment_id()) {
                    capture_fit_.note_step(
                        clock_lock_.last_segment_step_t() * 1e6,
                        clock_lock_.last_segment_fire_t() * 1e6);
                    ++seg_logged_;
                }
            }
            if (clock_lock_.diverged() != diverged_before) {
                capture_fit_.segment();  // watchdog: populations clear
                printf("screen lock: ESTIMATOR DIVERGED - %s watchdog reset to trim %+.1f ppm "
                       "(median slack %.0f us, target %.0f us, err %+.0f us, drift %+.0f ppm, "
                       "%u s past %.0f s deadline, phase-target %+d ms, camlock %s); "
                       "rate re-forms from qualified seconds\n",
                       clock_lock_.last_watchdog() ==
                               display::ClockLock::Watchdog::Clamp
                           ? "clamp"
                           : "off-target",
                       clock_lock_.trim_ppm(), median,
                       clock_lock_.target_us(),
                       clock_lock_.last_watchdog_err_us(),
                       clock_lock_.last_watchdog_drift_ppm(),
                       clock_lock_.last_watchdog_count_s(),
                       clock_lock_.last_watchdog_deadline_s(),
                       phase_target_ms_.load(), "deleted");
            }
            {   // Run103 innov1s: every judged second, sub-threshold
                // included, so jump threshold vs noise is measurable
                // (decision rule in run103 report). Strip medians are
                // the 10 s late-fit window, cap +16.7 ms.
                const auto is = clock_lock_.last_innov_sample();
                const auto lw = late_.window(double(now) / 1e6, 10);
                printf("innov1s: t=%.1f valid %d innov %+.0f us explained %+.0f us dt %.2f ready %zu qualified %d err %+.0f us strip-medians %+.0f/%+.0f/%+.0f/%+.0f jump %u late-seg %u state %s\n",
                       double(now) / 1e6, is.valid ? 1 : 0, is.innov_us, is.explained_us,
                       is.dt_s, ready.size(), is.qualified ? 1 : 0,
                       is.err_us, lw.strip_median_by_us[0],
                       lw.strip_median_by_us[1], lw.strip_median_by_us[2],
                       lw.strip_median_by_us[3], clock_lock_.jump_count(),
                       clock_lock_.late_segment_count(),
                       clock_lock_.settle_track() ? "TRACK" : "ACQUIRE");
            }
            // Run103 adversarial fix: Late segment check is NOT
            // gated on jump_count - a latched crossing bumps
            // jump_count at latch, the confirm fire bumps only
            // late_segment_count, so gating on jump_count delayed
            // the reset to the next unrelated jump.
            const bool late_seg =
                clock_lock_.late_segment_count() != late_seg_logged_;
            late_seg_logged_ = clock_lock_.late_segment_count();
            if (late_seg) {
                queue_late_close_and_drain(
                    display::LateSegReason::Jump);
                if (clock_lock_.jump_count() == jump_logged_)
                    printf("screen lock: t=%.1f late window segmented (fired confirm of latched candidate, no new jump count)\n",
                           double(now) / 1e6);
            }
            if (clock_lock_.jump_count() != jump_logged_) {
                jump_logged_ = clock_lock_.jump_count();
                const auto cand = clock_lock_.candidate_info();
                printf("screen lock: t=%.1f JUMP #%u reason %s evidence %s%s%s disposition %s innov %+.0f us pending %+.0f us correction %+.0f us err %+.0f us base %+.1f ppm history n %u segments %u slope-frozen %u s state %s - one candidate, offset pulse sole owner, no ACQUIRE, late window %s\n",
                       double(now) / 1e6, jump_logged_,
                       display::ClockLock::pulse_reason_name(
                           clock_lock_.pulse_reason()),
                       cand.evidence & display::ClockLock::kEvMedian ? "median " : "",
                       cand.evidence & display::ClockLock::kEvLevel ? "level " : "",
                       cand.evidence & display::ClockLock::kEvLatched ? "latched" : "",
                       display::ClockLock::step_disposition_name(cand.disposition),
                       clock_lock_.last_jump_innov_us(),
                       clock_lock_.pending_jump_us(),
                       clock_lock_.jump_correction_us(),
                       clock_lock_.last_err_us(),
                       clock_lock_.base_ppm(),
                       clock_lock_.history_n(),
                       clock_lock_.history_segments(),
                       clock_lock_.slope_freeze_s(),
                       clock_lock_.settle_track() ? "TRACK" : "ACQUIRE",
                       late_seg ? "segmented/frozen (fired)"
                                : "kept (latched/consumed, no reset)");
            }
            if (clock_lock_.pulse_active()) {
                ramp_from_ = ramp_to_ = clock_lock_.trim_ppm();
                ramp_start_us_ = 0;
                write_trim(clock_lock_.trim_ppm());
            } else {
                ramp_trim(ppm, now);
            }
            // SCHED settle events (run 74): one line per settle,
            // re-acquire and prior release, so acquisition time
            // is a log fact, not an inference from 5 s lines.
            if (clock_lock_.settle_events() != settle_events_logged_) {
                settle_events_logged_ = clock_lock_.settle_events();
                printf("screen lock: settle TRACK after %d qualified s (overshoot %.0f us, base %+.1f ppm, prior %+.1f/%.0f%s)\n",
                       clock_lock_.last_acq_s(), clock_lock_.overshoot_us(),
                       clock_lock_.base_ppm(), clock_lock_.prior_ppm(),
                       clock_lock_.prior_sigma_ppm(),
                       clock_lock_.prior_released() ? " released" : "");
            }
            if (clock_lock_.reacquire_count() != reacquire_logged_) {
                reacquire_logged_ = clock_lock_.reacquire_count();
                printf("screen lock: t=%.1f settle re-ACQUIRE #%u reason=%s (median slack %.0f us, target %.0f us)\n",
                       double(now) / 1e6, reacquire_logged_, display::ClockLock::acq_reason_name(clock_lock_.acq_reason()), median, clock_lock_.target_us());
            }
            if (clock_lock_.target_delta_count() != target_delta_logged_) {
                target_delta_logged_ = clock_lock_.target_delta_count();
                printf("screen lock: target delta #%u %+.0f us applied to lock model (summed, no reacquire)\n",
                       target_delta_logged_, clock_lock_.last_target_delta_us());
            }
            if (clock_lock_.acq_trap_count() != acq_trap_logged_) {
                acq_trap_logged_ = clock_lock_.acq_trap_count();
                printf("screen lock: settle ACQUIRE trap #%u (median slack %.0f us, target %.0f us, base %+.1f ppm, trim %+.1f ppm) - %s\n",
                       acq_trap_logged_, median, clock_lock_.target_us(),
                       clock_lock_.base_ppm(), clock_lock_.trim_ppm(),
                       "giving up acquisition to TRACK (35s bound)");
            }
            if (clock_lock_.prior_released_count() != prior_released_logged_) {
                prior_released_logged_ = clock_lock_.prior_released_count();
                printf("screen lock: settle prior released (prior %+.1f ppm disagreed with tight fit, base %+.1f ppm)\n",
                       clock_lock_.prior_ppm(), clock_lock_.base_ppm());
            }
        }
        if (now >= lock_log_us_) {
            lock_log_us_ = now + 5000000;
            std::sort(lock_slacks_.begin(), lock_slacks_.end());
            // The target the loop is actually holding.
            const double shown_target_us = clock_lock_.target_us();
            const auto at = [&](double q) { return lock_slacks_[size_t(q * double(lock_slacks_.size() - 1))]; };
            const char* cam_state = "deleted";
            // The HUD latency number, for the log: the overlay that draws it
            // is the UI, and the UI dies with the slot orphan while beam
            // racing, so without this there is no latency readout at all in
            // exactly the mode whose latency most needs measuring. -1: the
            // air clock is not known yet, no samples this window.
            float latency_ms = -1;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                latency_ms = video_stats_.latency_ms;
            }
            // Beam racing state for the log: the mode alone does not say
            // whether racing is currently suspended by degraded mode (30 s
            // whole-picture stretches), so a 5 s line with shown 0 cannot
            // tell degraded apart from no early units. The remaining time
            // is what the next lines count down.
            char beam_state[64];
            if (!beam_race_) std::snprintf(beam_state, sizeof(beam_state), "off");
            else if (beam_degraded_.load()) {
                const long long remain_s =
                    (long long)((degrade_.until_us() > now ? degrade_.until_us() - now : 0) / 1000000);
                std::snprintf(beam_state, sizeof(beam_state), "%s degraded %llds left",
                              beam_tear_ ? "tear" : "on", remain_s);
            } else std::snprintf(beam_state, sizeof(beam_state), "%s", beam_tear_ ? "tear-front" : "on");
            const auto pacing = pacing_.finalize();
            const auto presented_win = presented_stats_.finalize();
            double margin_p50 = -1, margin_min = -1,
                   r0_commit_mean = -1, commit_flip_mean = -1;
            if (!pic_margin_us_.empty()) {
                std::vector<double> m = pic_margin_us_;
                std::sort(m.begin(), m.end());
                margin_p50 = m[m.size() / 2];
                margin_min = m.front();
            }
            const auto mean_of = [](const std::vector<double>& v) {
                if (v.empty()) return -1.0;
                double t = 0;
                for (const double x : v) t += x;
                return t / double(v.size());
            };
            r0_commit_mean = mean_of(pic_r0_commit_us_);
            commit_flip_mean = mean_of(pic_commit_flip_us_);
            const double span_us = span_last_us_.load() &&
                    now >= span_last_us_.load() && now - span_last_us_.load() <= 10000000
                ? span_ewma_us_.load() : -1;
            // Strip-0 queue delay this window (queue_frame, under
            // mutex_): mean/max us, -1 with no early pictures.
            double r0_queue_mean = -1, r0_queue_max = -1;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (r0_queue_n_) {
                    r0_queue_mean = r0_queue_sum_us_ / r0_queue_n_;
                    r0_queue_max = r0_queue_max_us_;
                }
                r0_queue_sum_us_ = r0_queue_max_us_ = 0;
                r0_queue_n_ = 0;
            }
            const char* deleted_state = "deleted";  // run 88 log field
            { // run83 banding detector + loud AUTO status
                double sp95; { std::lock_guard<std::mutex> lk(span_dist_mu_); sp95=span_dist_.p95_us(); }
                unsigned tot=presented_win.one+presented_win.two+presented_win.many+presented_win.burst;
                unsigned rep=presented_win.two+presented_win.many;
                int bev=banding_.tick(beam_tear_.load()&&racing_live(),sp95,tot,rep,unsigned(pic_margin_us_.size()));
                char bb[96]; std::snprintf(bb,sizeof(bb),"%s span-p95 %.1f repeat %.0f%%",banding_.on?"on":banding_.cand?"candidate":"off",banding_.span_p95_ms,banding_.repeat_pct);
                banding_state_=bb;
                if(bev==1) printf("screen lock: BANDING detected %s severe %u (span near refresh, bands of different frame ages)\n",bb,severe_win_);
                if(bev==-1) printf("screen lock: banding cleared %s\n",bb);
                std::string st;
                if(banding_.on) st += (st.empty()?"":" ")+std::string("BANDING ")+bb;
                std::lock_guard<std::mutex> lk(phase_status_mu_); phase_status_=st;
            }
            printf("screen lock: t=%.1f slack min %.0f p01 %.0f p05 %.0f p50 %.0f p95 %.0f us (target %.0f), trim %+.1f ppm, camera %+.1f ppm%s, refresh %.2f us, off-median %u, late flips %u, replaced whole %u early-next %u early-whole %u, in order %us (held dropped %u), beam %s shown %llu adopted %llu late %llu refused %llu, latency %.0f ms (strip0 gauge, excl scanout; centre +8.3 bottom +16.7), genlock off, n3 off, camlock %s, pacing n %u int p50 %.0f p95 %.0f sd %.0f us late %u burst %u gaps %u, span %.1f ms, degraded duty %.1f%% (%llu/%llu s, %u trips), presented 1x %u 2x %u 3x+ %u burst %u, pic margin p50 %.0f min %.0f us n %u, r0->commit %.0f commit->flip %.0f us, torn-all %u severe %u, span p95[ewma,censored] %.1f ms span-target %s phase-target %+d ms%s, drift %+.0f ppm clamp fit/base/cap %u/%u/%u, r0 queue mean %.0f max %.0f us, estimator current, vblank age %.0f ms row %.2f us, tear-fallback %s inhibit %.0f s osd-overlay %s, settle %s acq %u last-acq %d overshoot %.0f reacq %u prior %+.0f/%.0f%s, phase-auto %s banding %s slack-n %u presented-gaps %u presented-sd %.0f presented-mean %.0f presented-max %.0f pacing-mean %.0f pacing-max %.0f span-n %u span-censored %u span-cens-by %u/%u/%u cand %d/%u/%+.0f level-streak %u inhibit-left %.1f err-ema %+.0f\n",
                   double(now) / 1e6,
                   lock_slacks_.front(), at(0.01), at(0.05), at(0.5), at(0.95), shown_target_us, ppm,
                   clock_lock_.base_ppm(), clock_lock_.estimated() ? "" : " (not yet)", P, lock_late_,
                   lock_missed_vblanks_, lock_replaced_.exchange(0),
                   lock_replaced_early_next_.exchange(0),
                   lock_replaced_early_whole_.exchange(0),
                   in_order_s_, held_dropped_.exchange(0),
                   beam_state, (unsigned long long)early_shown_.exchange(0),
                   (unsigned long long)early_adopted_.exchange(0),
                   (unsigned long long)early_late_.exchange(0),
                   (unsigned long long)early_refused_.exchange(0), double(latency_ms), cam_state,
                   pacing.n, pacing.p50_us, pacing.p95_us, pacing.sd_us,
                   pacing.late, pacing.burst, pacing.gaps,
                   span_us >= 0 ? span_us / 1000.0 : -1.0,
                   duty_.duty_pct(),
                   (unsigned long long)duty_.degraded_s(),
                   (unsigned long long)duty_.judged_s(), duty_.trips(),
                   presented_win.one, presented_win.two, presented_win.many,
                   presented_win.burst, margin_p50, margin_min,
                   unsigned(pic_margin_us_.size()), r0_commit_mean,
                   commit_flip_mean, torn_all_win_, severe_win_,
                   [&] { std::lock_guard<std::mutex> lock(span_dist_mu_);
                         const double p95 = span_dist_.p95_us();
                         return p95 >= 0 ? p95 / 1000.0 : -1.0; }(),
                   "deleted",
                   phase_target_ms_.load(),
                   phase_target_ms_.load() == 0 ? ""
                       : beam_tear_.load() ? "" : " ignored-gated",
                   clock_lock_.drift_ppm(), clock_lock_.fit_clamp_hits(),
                   clock_lock_.base_clamp_hits(), clock_lock_.drift_cap_hits(),
                   r0_queue_mean, r0_queue_max,
                   last_vblank_us_ && now >= last_vblank_us_
                       ? double(now - last_vblank_us_) / 1000.0 : -1.0,
                   row_time_us(),
                   tear_fallback_.load() ? "on" : "off",
                   degrade_.inhibit_remaining_s(now),
                   // Run 69: the effective overlay state this
                   // second ran under (menu forces on).
                   osd_overlay_.load() ? "on" : "off",
                   // SCHED state/acquisition timer/overshoot/prior.
                   settle_mode_.load() == 2
                       ? (clock_lock_.settle_track() ? "SCHED-TRACK" : "SCHED-ACQUIRE")
                       : settle_mode_.load() == 1 ? "FAST" : "STANDARD",
                   clock_lock_.acq_qualified_s(),
                   clock_lock_.last_acq_s(),
                   clock_lock_.overshoot_us(),
                   clock_lock_.reacquire_count(),
                   clock_lock_.prior_valid() ? clock_lock_.prior_ppm() : -999.0,
                   clock_lock_.prior_sigma_ppm(),
                   clock_lock_.prior_released() ? " released" : "",
                   deleted_state, banding_state_.c_str(),
                   unsigned(lock_slacks_.size()),
                   presented_win.gaps, presented_win.sd_us,
                   presented_win.mean_us, presented_win.max_us,
                   pacing.mean_us, pacing.max_us,
                   [&] { std::lock_guard<std::mutex> lock(span_dist_mu_);
                         return unsigned(span_dist_.size()); }(),
                   [&] { std::lock_guard<std::mutex> lock(span_dist_mu_);
                         return span_dist_.censored(); }(),
                   span_cens_sentinel_.load(), span_cens_order_.load(),
                   span_cens_range_.load(),
                   int(clock_lock_.candidate_info().state),
                   clock_lock_.candidate_info().evidence,
                   clock_lock_.candidate_info().offset_us,
                   clock_lock_.level_streak(),
                   clock_lock_.level_inhibit_left_s(double(now) / 1e6),
                   clock_lock_.err_ema_us());
            printf("pacing1s t=%.1f n %u int p50 %.0f p95 %.0f mean %.0f max %.0f sd %.0f late %u burst %u gaps %u presented 1x %u 2x %u 3x+ %u burst %u gaps %u mean %.0f sd %.0f max %.0f torn %u severe %u\n",
                   double(now)/1e6,pacing.n,pacing.p50_us,pacing.p95_us,pacing.mean_us,pacing.max_us,pacing.sd_us,pacing.late,pacing.burst,pacing.gaps,
                   presented_win.one,presented_win.two,presented_win.many,presented_win.burst,presented_win.gaps,presented_win.mean_us,presented_win.sd_us,presented_win.max_us,torn_all_win_,severe_win_);
            {
                // Per-strip stage means this window (run 30):
                // enc/rf/dec ms per strip, the profile the glass
                // gap hunt reads against the air strip encode log.
                char strip_line[256], strip_min[256];
                int at = std::snprintf(strip_line, sizeof(strip_line),
                                       "strip timing enc/rf/dec ms mean:");
                int atm = std::snprintf(strip_min, sizeof(strip_min),
                                        "strip timing enc/rf/dec ms min:");
                bool any = false;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    for (int i = 0; i < 4; ++i) {
                        auto& t = strip_timing_[i];
                        if (!t.n) continue;
                        any = true;
                        at += std::snprintf(strip_line + at,
                            sizeof(strip_line) - size_t(at),
                            " s%d %.2f/%.2f/%.2f (n %u)", i,
                            t.enc / t.n / 1000.0, t.rf / t.n / 1000.0,
                            t.dec / t.n / 1000.0, t.n);
                        atm += std::snprintf(strip_min + atm,
                            sizeof(strip_min) - size_t(atm),
                            " s%d %.2f/%.2f/%.2f", i,
                            t.enc_min / 1000.0, t.rf_min / 1000.0,
                            t.dec_min / 1000.0);
                        t = StripTiming{};
                    }
                }
                if (any) printf("%s\n%s\n", strip_line, strip_min);
            }
            {  // Run 86 per-strip phase (log-only): p05/p50/p95 us
               // per strip, + ahead of beam / - beam passed, same
               // 5 s window as screen lock above. na = no samples
               // (non-TEAR, degraded, startup, missing strips).
                char line[512];
                int at = std::snprintf(line, sizeof(line),
                    "strip phase us p05/p50/p95 (+ahead):");
                for (int i = 0; i < 4; ++i) {
                    const auto sm = strip_phase_.summary(i);
                    if (sm.valid)
                        at += std::snprintf(line + at, sizeof(line) - size_t(at),
                            " s%d %+.0f/%+.0f/%+.0f n %u miss %u", i,
                            sm.p05, sm.p50, sm.p95, sm.n,
                            strip_phase_.missing[i]);
                    else
                        at += std::snprintf(line + at, sizeof(line) - size_t(at),
                            " s%d na n 0 miss %u", i,
                            strip_phase_.missing[i]);
                }
                double wp = 0;
                const int worst = strip_phase_.worst_strip(&wp);
                if (worst >= 0)
                    at += std::snprintf(line + at, sizeof(line) - size_t(at),
                        ", worst s%d p05 %+.0f min %+.0f, pics %u invalid %u bnd %u alias-unwrap %u alias-ambig %u beam %s",
                        worst, wp, strip_phase_.summary(worst).min,
                        strip_phase_.pictures, strip_phase_.invalid,
                        strip_phase_.boundary_pics, alias_unwrapped_win_,
                        alias_ambiguous_win_, beam_state);
                else
                    at += std::snprintf(line + at, sizeof(line) - size_t(at),
                        ", worst na, pics %u invalid %u bnd %u alias-unwrap %u alias-ambig %u beam %s",
                        strip_phase_.pictures, strip_phase_.invalid,
                        strip_phase_.boundary_pics, alias_unwrapped_win_,
                        alias_ambiguous_win_, beam_state);
                printf("%s\n", line);
                strip_phase_.clear();
                alias_unwrapped_win_ = alias_ambiguous_win_ = 0;
            }
            {  // Air-LSQ period (capture-base input) + skew shadow:
               // camera period/jitter from air stamps alone vs
               // 60 s air-to-goggle clock skew (shadow), separate
               // lines of evidence; period feeds capture base.
                const auto a = air_lsq_.result();
                const auto sk = clock_skew_.result();
                if (a.valid) air_period_constancy_.add(a.period_ppm);
                const auto pc = air_period_constancy_.stats();
                printf("air lsq4s: valid %d n %u span %.1f s period %.2f us (%+.1f ppm vs 60Hz, air-clock) resid rms %.0f p95 %.0f max %.0f us gaps %u resets %u constancy n %u range %+.1f..%+.1f sd %.1f ppm steps %u last %+.0f us, clock skew60s: valid %d n %u span %.1f s skew %+.1f ppm floor %.0f us resid-p95 %.0f us resets %u steps %u last %+.0f us outliers %u base60-period %+.1f ppm actual-base %+.1f ppm\n",
                       a.valid ? 1 : 0, a.n, a.span_s, a.period_us,
                       a.period_ppm, a.resid_rms_us, a.resid_p95_us,
                       a.resid_max_us, a.gaps, a.resets, pc.n, pc.min, pc.max, pc.sd, a.steps, a.last_step_us,
                       sk.valid ? 1 : 0, sk.n, sk.span_s, sk.skew_ppm,
                       sk.floor_us, sk.resid_p95_us, sk.resets, sk.steps,
                       sk.last_step_us, sk.outliers,
                       (a.valid && sk.valid)
                           ? display::long_period_ppm(a.period_ppm,
                                                      sk.skew_ppm)
                           : 0.0,
                       clock_lock_.base_ppm());
                {   // Run97 capture-residual drift: fit10s,
                    // update5s (this log cadence), TRACK base
                    // candidate actuates gated in ClockLock.
                    const auto cf = capture_fit_.result(a.valid ? a.period_us : 0.0);
                    const double moved = cf.base_valid
                        ? clock_lock_.apply_capture_base(cf.base_candidate_ppm) : 0.0;
                    // Run99 D logging: median SCHED fit M beside
                    // capture candidate C, D=M-C, median move,
                    // capture veto reason. Measurement only.
                    const auto mf = clock_lock_.median_fit_log();
                    printf("capture fit: valid %d n %u used %u outliers %u span %.1f s slope %+.1f ppm resid rms %.0f p95 %.0f q99 %.0f us base-candidate %+.1f ppm base-valid %d applied-move %+.2f ppm base %+.1f capture-updates %u resets %u segments %u steps %u step-retained %u step-excluded %u fit10s update5s median-fit %+.1f ppm track-n %u rms %.0f sigma %.1f gate %s median-move %+.2f ppm D %+.1f ppm capture-veto %s veto-count %u base-updates %u\n",
                           cf.valid ? 1 : 0, cf.n, cf.used, cf.outliers,
                           cf.span_s, cf.slope_ppm, cf.resid_rms_us,
                           cf.resid_p95_us, cf.resid_q99_us,
                           cf.base_candidate_ppm, cf.base_valid ? 1 : 0,
                           moved, clock_lock_.base_ppm(),
                           clock_lock_.capture_base_updates(),
                           capture_fit_.resets(), cf.segments,
                           capture_fit_.steps(),
                           capture_fit_.last_step_retained(),
                           capture_fit_.last_step_excluded(),
                           mf.fit_ppm, mf.n, mf.rms_us, mf.sigma_ppm,
                           mf.gate, mf.move_ppm,
                           mf.valid && cf.base_valid
                               ? mf.fit_ppm - cf.base_candidate_ppm : -999.0,
                           cf.base_valid ? clock_lock_.capture_veto_reason()
                                         : "capture-invalid",
                           clock_lock_.capture_veto_count(),
                           clock_lock_.base_updates());
                }
                // Timing source dual-log (run 87): old nominal
                // grid vs new trim-period grid, refresh source
                // accounting, trim-derived vs flip-measured
                // period with ages, flip residual. Skew is goggle gaining
                // on air (skew60); trim/base is camera-vs-panel
                // and must never substitute for it.
                // Run 92: TEAR mismatch na - sparse UI flip grid
                // is not a gate (run90 -139..-248 ppm, resid small).
                const bool tear_mismatch_na = beam_tear_.load() && racing_live();
                char mismatch_buf[32];
                if (tear_mismatch_na || !refresh_.ema_us)
                    std::snprintf(mismatch_buf, sizeof(mismatch_buf), "na");
                else
                    std::snprintf(mismatch_buf, sizeof(mismatch_buf), "%+.0f",
                        display::period_mismatch_ppm(P, refresh_.ema_us, double(frame_us_)));
                printf("timing source: period-used %.2f us trim %+.1f ppm trim-derived %.2f flip-measured %.2f us mismatch %s ppm flip-age %.1f s vblank-age %.0f ms ticks real %u predicted %u accepted %u last-k %.0f dual n %u delta mean %+.0f max %.0f us max-age %.1f s flip-resid %+.0f us age %.1f s max %.0f aged-pics %u slices-missing %u jump %u innov %+.0f corr %+.0f slope-freeze %u, camlock deleted P-ground %.2f skew60 %+.1f ppm\n",
                       P, ramp_now(now), P,
                       refresh_.ema_us, mismatch_buf,
                       refresh_.flip_age_s(now),
                       last_vblank_us_ && now >= last_vblank_us_
                           ? double(now - last_vblank_us_) / 1000.0 : -1.0,
                       refresh_.real_ticks, refresh_.predicted_ticks,
                       refresh_.accepted, refresh_.last_k,
                       vblank_dual_.n, vblank_dual_.mean_delta_us(),
                       vblank_dual_.max_abs_delta_us,
                       vblank_dual_.max_age_s,
                       refresh_.last_residual_us,
                       refresh_.last_residual_age_s,
                       refresh_.max_abs_residual_us, aged_pics_win_,
                       slices_missing_win_, clock_lock_.jump_count(),
                       clock_lock_.last_jump_innov_us(),
                       clock_lock_.jump_correction_us(),
                       clock_lock_.slope_freeze_s(),
                       P, sk.valid ? sk.skew_ppm : 0.0);
                refresh_.reset_window();
                vblank_dual_.reset();
                aged_pics_win_ = 0;
                slices_missing_win_ = 0;
                // Late-fraction shadow (run 87, log-only):
                // worst-strip phase <0 or never-adopted, all
                // source pictures denominator, candidates
                // 1/2/5/10% would-be offset ms (+ earlier/more
                // slack) raw/applied, depth beside fraction,
                // repeat/pacing beside (blind-spot guard).
                const double now_s = double(now) / 1e6;
                const auto lw60 = late_.tick_candidates(now_s);
                const auto lw30 = late_.window(now_s, 30);
                const auto lw15 = late_.window(now_s, 15);
                const unsigned pres_tot = presented_win.one +
                    presented_win.two + presented_win.many +
                    presented_win.burst;
                const double repeat_pct = pres_tot
                    ? 100.0 * (presented_win.two + presented_win.many) /
                          pres_tot
                    : 0;
                // Run 90 actuation tick (5 s readout, 60 s
                // window only; 30 beside, 15 diagnostic).
                display::LateTarget::Output lout;
                {
                    display::LateTarget::Input lin;
                    lin.now_s = now_s;
                    lin.tear_racing = beam_tear_.load() && racing_live();
                    lin.degraded = beam_degraded_.load();
                    lin.inner_settled = clock_lock_.inner_settled();
                    lin.inner_hold_reason =
                        clock_lock_.pulse_active() ? "jump-pulse-active" :
                        clock_lock_.slope_freeze_s() > 0 ? "slope-frozen" :
                        clock_lock_.acq_giveup() ? "acquire-giveup" :
                        !clock_lock_.settle_track() ? "acquire" :
                        "inner-not-settled";
                    lin.manual_phase_ms = phase_target_ms_.load();
                    lin.strip_window_valid = lw60.valid;
                    lin.strip_watchdog_valid = lw60.watchdog_valid;
                    lin.strip_fill = lw60.strip_fill;
                    lin.strip_late_frac = lw60.strip_late_frac;
                    lin.strip_total = lw60.strip_total;
                    lin.severe_win = severe_win_;
                    lin.repeat_pct = repeat_pct;
                    lin.pacing_sd_us = pacing.sd_us;
                    {   // Run112 fit10s direct pooled strip quantile, update5s.
                        // All-strip denominator incl missing/
                        // superseded slots; NO forced valid/fill.
                        const auto lw10 = late_.window(now_s, 10);
                        const int ci = display::late_target_candidate_index(
                            late_target_.mode_pct());
                        // Run99: OFF pack computes the 1% fit in
                        // shadow (log-only, lin stays invalid so
                        // nothing actuates) so OFF and armed packs
                        // share one estimator; pre-arm gate reads
                        // settled missing-frac + shadow raw.
                        const int shadow_ci = ci >= 0 ? ci : 0;
                        const bool have_fit = lw10.strip_n_by[0] +
                            lw10.strip_n_by[1] + lw10.strip_n_by[2] +
                            lw10.strip_n_by[3] > 0;
                        if (ci >= 0 && have_fit) {
                            lin.strip_fit_valid = true;
                            lin.strip_fit_raw_offset_us =
                                lw10.strip_raw_offset_us[ci];
                            lin.strip_fit_quantile_us =
                                lw10.strip_quantile_us[ci];
                            lin.strip_fit_n = lw10.strip_n;
                            lin.strip_fit_missing_frac = lw10.strip_missing_frac;
                            lin.strip_fit_unreachable =
                                lw10.strip_unreachable[ci];
                            lin.strip_fit_tail_n = lw10.strip_tail_n[ci];
                            lin.strip_fit_fill = lw10.strip_fill;
                        }
                        // Run100: the old lock error field (just
                        // -worst-median, misleading) replaced by
                        // lock-offset (avg median slack -
                        // commanded target), its second count,
                        // and priced-level = worst-median -
                        // lock-offset. NaN when undefined, never
                        // a faked zero.
                        printf("late fit: mode %d%% strip-quantile %+.0f us raw %+.0f us tail-n %.1f n %u strips %u late %u strip-frac %.2f%% missing %u missing-frac %.3f fill %.2f clamped %d unreachable %d update5s fit10s direct-strip-quantile fit-valid %d shadow %d n-by %u/%u/%u/%u worst-strip %d strip-medians %+.0f/%+.0f/%+.0f/%+.0f\n",
                               late_target_.mode_pct(),
                               have_fit ? lw10.strip_quantile_us[shadow_ci] : std::nan(""),
                               have_fit ? lw10.strip_raw_offset_us[shadow_ci] : std::nan(""),
                               have_fit ? lw10.strip_tail_n[shadow_ci] : std::nan(""),
                               lw10.strip_n, lw10.strip_total, lw10.strip_late,
                               lw10.strip_late_frac * 100.0,
                               lw10.strip_missing, lw10.strip_missing_frac,
                               lw10.strip_fill,
                               have_fit && lw10.strip_raw_clamped[shadow_ci] ? 1 : 0,
                               have_fit && lw10.strip_unreachable[shadow_ci] ? 1 : 0,
                               lin.strip_fit_valid ? 1 : 0, ci < 0 ? 1 : 0,
                               lw10.strip_n_by[0], lw10.strip_n_by[1],
                               lw10.strip_n_by[2], lw10.strip_n_by[3],
                               lw10.worst_strip,
                               lw10.strip_median_by_us[0],
                               lw10.strip_median_by_us[1],
                               lw10.strip_median_by_us[2],
                               lw10.strip_median_by_us[3]);
                    }
                    { std::lock_guard<std::mutex> lk(late_mu_);
                      lout = late_target_.tick(lin); }
                    // Freeze discards window (run92): entering
                    // holding from actuating segments samples so
                    // resume never actuates on transient data.
                    // Holding freezes/ages window, never segments:
                    // disturbance refill cost deleted (open audit).
                    const int late_prev_state = late_prev_state_;
                    late_prev_state_ = int(lout.state);
                    // Run104 L18: entering fit-unreachable-missing
                    // is a transition worth one loud line (like
                    // CLAMP hit), not only a hold_reason suffix
                    // on the periodic line. Logging only.
                    const bool late_unreachable =
                        std::strcmp(lout.hold_reason,
                                    "fit-unreachable-missing") == 0;
                    if (late_unreachable && !late_prev_unreachable_)
                        printf("display: late target fit-unreachable-missing ENTER mode %d%% offset %+.0f us missing-frac %.3f fit-fill %.2f - target unreachable at any offset, holding (run104 L18)\n",
                               late_target_.mode_pct(), lout.offset_us,
                               lin.strip_fit_missing_frac, lin.strip_fit_fill);
                    late_prev_unreachable_ = late_unreachable;
                    // Target step noted at composition next judged second (run99 choke point).
                    late_offset_us_.store(late_target_.offset_us());
                    if (lout.disarm) {
                        bus::AfterUnlock say;
                        std::lock_guard<std::mutex> lk(late_mu_);
                        if (late_pending_.pending.load() < 0)
                            late_pending_.note_watchdog_disarm();
                        say("display: late target WATCHDOG DISARM %s - offset reverted manual point, arm grounded pending log review (run 90)\n",
                               lout.hold_reason);
                    } else if (lout.clamp_hit &&
                               late_prev_state != int(display::LateTarget::State::Clamped)) {
                        printf("display: late target CLAMP hit offset %+.0f us hits %u (run 90)\n",
                               lout.offset_us, late_target_.clamp_hits());
                    }
                    if (late_target_.mode_pct() != 0 ||
                        phase_target_ms_.load() != 0) {
                        // Run99 loud in-flight indication: a
                        // nonzero manual Phase bench dial is
                        // always visible, never dormant-silent.
                        std::lock_guard<std::mutex> lk(phase_status_mu_);
                        char lb[192];
                        if (late_target_.mode_pct() != 0) {
                            // Run113: measured strip fraction
                            // beside the dial, or why there is
                            // none - commanded is not running
                            // evidence on its own.
                            char pop[48];
                            if (lw60.valid)
                                std::snprintf(pop, sizeof(pop),
                                    " strip %.2f%%",
                                    lw60.strip_late_frac * 100.0);
                            else if (lin.strip_fit_unreachable)
                                std::snprintf(pop, sizeof(pop),
                                              " unreachable");
                            else
                                std::snprintf(pop, sizeof(pop),
                                              " pop-invalid");
                            std::snprintf(lb, sizeof(lb),
                                "LATE %d%% off %+.1fms %s%s",
                                late_target_.mode_pct(),
                                late_target_.offset_us() / 1000.0,
                                display::LateTarget::state_name(lout.state),
                                pop);
                        }
                        else
                            std::snprintf(lb, sizeof(lb),
                                "PHASE %+dms BENCH persisted",
                                phase_target_ms_.load());
                        phase_status_ = std::string(lb) +
                            (phase_status_.empty() ? "" : " " + phase_status_);
                    }
                }
                // Run113: empty means no present strips in a
                // valid window, whatever the pic diagnostic
                // adopted count says (pic_adopted > 0 with
                // strip_n == 0 is exactly the starved shape
                // the old condition hid).
                if (!lw60.valid && lw60.strip_n == 0)
                    printf("late fraction POPULATION EMPTY: mode %d%% state %s offset %+.0f us total %u strip-total %u strip-n %u superseded %u fill %.2f frac na cand na resets %u seg %llu pending-open %zu excluded %llu - strip feed starved, toggle cannot actuate\n",
                           late_target_.mode_pct(),
                           display::LateTarget::state_name(lout.state),
                           lout.offset_us, lw60.pic_total,
                           lw60.strip_total, lw60.strip_n,
                           lw60.pic_superseded,
                           lw60.strip_fill, late_.resets(),
                           (unsigned long long)late_pop_.seg_id(),
                           late_pop_.pending_open(),
                           (unsigned long long)late_pop_.excluded_offers());
                // Candidate raws/applied and strip-frac read
                // na when their window is invalid (run113):
                // +0.00 / -1.00 sentinels read as measurements.
                auto cand_str = [](bool valid, double raw_ms,
                                   double applied_ms) {
                    char b[32];
                    if (!valid) std::snprintf(b, sizeof(b), "na/na");
                    else std::snprintf(b, sizeof(b), "%+.2f/%+.2f",
                                       raw_ms, applied_ms);
                    return std::string(b);
                };
                auto frac_str = [](bool valid, double frac) {
                    char b[32];
                    if (!valid) std::snprintf(b, sizeof(b), "na");
                    else std::snprintf(b, sizeof(b), "%.2f%%",
                                       frac * 100.0);
                    return std::string(b);
                };
                auto raw_str = [](bool valid, double raw_ms) {
                    char b[32];
                    if (!valid) std::snprintf(b, sizeof(b), "na");
                    else std::snprintf(b, sizeof(b), "%+.2f", raw_ms);
                    return std::string(b);
                };
                printf("late strips %s: mode %d%% state %s%s%s%s offset %+.0f us delta %+.0f err %+.2fpp deadband %.2fpp clamp-hits %u desired %+.0f in-flight %+.0f want-delta %+.0f depth-beside mean %.0f p90 %.0f us, 60s valid %d pic-total %u pic-adopted %u pic-superseded %u pic-missing %u missing-pending %zu bnd %u pic-recon %u/%u late %u strip-frac %s fill %.2f depth mean %.0f p90 %.0f us offset-state median-worst %+.0f us cand raw/applied ms 1%% %s 2%% %s 5%% %s 10%% %s clamp-hits %u/%u/%u/%u deadband2 %.0f us, 30s valid %d strip-frac %s cand2 %s ms, 15s valid %d strip-frac %s cand2 %s ms, resets %u repeat %.1f%% pacing-sd %.0f r0-commit %.0f us missing-frac60 %.3f pop-valid %d clamp-lo/hi %u/%u strip-clamp-lo/hi %u/%u\n",
                       late_target_.mode_pct() ? "target" : "shadow",
                       late_target_.mode_pct(),
                       display::LateTarget::state_name(lout.state),
                       lout.hold_reason[0] ? "(" : "",
                       lout.hold_reason[0] ? lout.hold_reason : "",
                       lout.hold_reason[0] ? ")" : "",
                       lout.offset_us, lout.delta_us,
                       // Run104 L18: err-pp is undefined when the
                       // 60 s window is invalid (frac prints -1);
                       // NaN, never a valid-looking number.
                       lw60.valid ? lout.error_pp : std::nan(""),
                       lout.deadband_pp, late_target_.clamp_hits(),
                       lout.desired_us, lout.in_flight_us,
                       lout.want_delta_us,
                       lw60.pic_depth_mean_us, lw60.pic_depth_p90_us,
                       lw60.valid ? 1 : 0, lw60.pic_total, lw60.pic_adopted,
                       lw60.pic_superseded, lw60.pic_missing, late_pop_.pending_open(),
                       lw60.pic_boundary,
                       lw60.pic_adopted + lw60.pic_superseded + lw60.pic_missing, lw60.pic_total,
                       lw60.strip_late,
                       frac_str(lw60.valid, lw60.strip_late_frac).c_str(),
                       lw60.strip_fill,
                       lw60.pic_depth_mean_us, lw60.pic_depth_p90_us,
                       lw60.pic_median_worst_us,
                       cand_str(lw60.valid && lw60.strip_raw_valid[0],
                                lw60.strip_raw_offset_us[0] / 1000.0,
                                late_.applied_us(0) / 1000.0).c_str(),
                       cand_str(lw60.valid && lw60.strip_raw_valid[1],
                                lw60.strip_raw_offset_us[1] / 1000.0,
                                late_.applied_us(1) / 1000.0).c_str(),
                       cand_str(lw60.valid && lw60.strip_raw_valid[2],
                                lw60.strip_raw_offset_us[2] / 1000.0,
                                late_.applied_us(2) / 1000.0).c_str(),
                       cand_str(lw60.valid && lw60.strip_raw_valid[3],
                                lw60.strip_raw_offset_us[3] / 1000.0,
                                late_.applied_us(3) / 1000.0).c_str(),
                       late_.clamp_hits(0), late_.clamp_hits(1),
                       late_.clamp_hits(2), late_.clamp_hits(3),
                       late_.deadband_us(1),
                       lw30.valid ? 1 : 0,
                       frac_str(lw30.valid, lw30.strip_late_frac).c_str(),
                       raw_str(lw30.valid && lw30.strip_raw_valid[1],
                               lw30.strip_raw_offset_us[1] / 1000.0).c_str(),
                       lw15.valid ? 1 : 0,
                       frac_str(lw15.valid, lw15.strip_late_frac).c_str(),
                       raw_str(lw15.valid && lw15.strip_raw_valid[1],
                               lw15.strip_raw_offset_us[1] / 1000.0).c_str(),
                       late_.resets(), repeat_pct, pacing.sd_us,
                       r0_commit_mean,
                       lw60.strip_total
                           ? double(lw60.strip_missing) / lw60.strip_total
                           : 0.0,
                       lw60.valid ? 1 : 0,
                       late_.clamp_lo(), late_.clamp_hi(),
                       late_.strip_clamp_lo(), late_.strip_clamp_hi());
                // Run113 population ledger line: the
                // denominator's books, every 5 s beside the
                // fraction they feed. mismatch != 0 is loud
                // on transition and on return to 0.
                {
                    uint64_t seg_missing_by[display::kLateMissingClasses];
                    for (int ci = 0; ci < display::kLateMissingClasses; ++ci)
                        seg_missing_by[ci] = late_pop_.missing_by_class(
                            display::LateMissingClass(ci));
                    const int64_t mismatch = late_pop_.mismatch();
                    printf("late pop: t=%.1f seg %llu seg-age %.1fs "
                           "exp-strips %d cmd/run/pend %d/%d/%d "
                           "mismatch-s %u strip60 n/total/missing/late "
                           "%u/%u/%u/%u present-frac %.3f exp-slots %llu "
                           "counted %llu present %llu missing-by-class %s "
                           "excluded offers %llu slots %llu "
                           "excluded-gap %llu excluded-reorder %llu "
                           "pending-open %zu pending-slots %llu "
                           "pending-oldest-age %.1f "
                           "recon-mismatch %lld anchor-mismatch-pics %lld "
                           "anchor-mismatch-slots %lld dup-res %llu "
                           "unknown-res %llu dup-offer %llu seq-breaks %llu "
                           "gap-pics %llu exp-fallback %llu "
                           "events-dropped %u\n",
                           now_s,
                           (unsigned long long)late_pop_.seg_id(),
                           now_s - late_pop_.seg_start_s(),
                           late_pop_.expected_strips(),
                           late_pending_.commanded.load(),
                           late_pending_.running.load(),
                           late_pending_.pending.load(),
                           late_pending_.mismatch_s(),
                           lw60.strip_n, lw60.strip_total,
                           lw60.strip_missing, lw60.strip_late,
                           lw60.strip_total
                               ? double(lw60.strip_n) / lw60.strip_total
                               : 0.0,
                           (unsigned long long)late_pop_.expected_slots(),
                           (unsigned long long)late_pop_.counted_slots(),
                           (unsigned long long)late_pop_.present_slots(),
                           late_missing_by_class_str(seg_missing_by).c_str(),
                           (unsigned long long)late_pop_.excluded_offers(),
                           (unsigned long long)late_pop_.excluded_slots(),
                           (unsigned long long)late_pop_.excluded_gap_slots(),
                           (unsigned long long)late_pop_.excluded_reorder(),
                           late_pop_.pending_open(),
                           (unsigned long long)late_pop_.pending_open_slots(),
                           late_pop_.pending_oldest_offer_s() >= 0
                               ? now_s - late_pop_.pending_oldest_offer_s()
                               : -1.0,
                           (long long)mismatch,
                           (long long)late_pop_.anchor_mismatch_pics(),
                           (long long)late_pop_.anchor_mismatch_slots(),
                           (unsigned long long)late_pop_.duplicate_resolutions(),
                           (unsigned long long)late_pop_.unknown_resolutions(),
                           (unsigned long long)late_pop_.duplicate_offers(),
                           (unsigned long long)late_pop_.seq_breaks(),
                           (unsigned long long)late_pop_.gap_pictures(),
                           (unsigned long long)late_pop_.expected_fallbacks(),
                           late_events_dropped_.load());
                    if (mismatch != 0 && late_prev_mismatch_ == 0)
                        printf("late pop LATE POP MISMATCH seg %llu "
                               "recon-mismatch %lld - denominator "
                               "books do not balance, Late "
                               "population untrusted\n",
                               (unsigned long long)late_pop_.seg_id(),
                               (long long)mismatch);
                    if (mismatch == 0 && late_prev_mismatch_ != 0)
                        printf("late pop LATE POP MISMATCH cleared "
                               "seg %llu recon-mismatch 0\n",
                               (unsigned long long)late_pop_.seg_id());
                    late_prev_mismatch_ = mismatch;
                    const int64_t anchor_mismatch =
                        late_pop_.anchor_mismatch_pics();
                    if (anchor_mismatch != 0 &&
                        late_prev_anchor_mismatch_ == 0)
                        printf("late pop LATE POP ANCHOR MISMATCH "
                               "seg %llu anchor-mismatch-pics %lld "
                               "anchor-mismatch-slots %lld - seq "
                               "span vs accounted pictures do not "
                               "balance\n",
                               (unsigned long long)late_pop_.seg_id(),
                               (long long)anchor_mismatch,
                               (long long)late_pop_.anchor_mismatch_slots());
                    if (anchor_mismatch == 0 &&
                        late_prev_anchor_mismatch_ != 0)
                        printf("late pop LATE POP ANCHOR MISMATCH "
                               "cleared seg %llu "
                               "anchor-mismatch-pics 0\n",
                               (unsigned long long)late_pop_.seg_id());
                    late_prev_anchor_mismatch_ = anchor_mismatch;
                }
            }
            torn_all_win_ = severe_win_ = 0;
            pic_margin_us_.clear();
            pic_r0_commit_us_.clear();
            pic_commit_flip_us_.clear();
            lock_missed_vblanks_ = 0;
            in_order_s_ = 0;
            lock_slacks_.clear();
            lock_late_ = 0;
        }
        // Degraded mode (this body runs once a second, so each call is one
        // 1 s window). The budget counts SEVERE tears only (margin
        // <= -8 ms, display/tear_fallback.hpp): at 1080p span 10-11.6 ms
        // the margin is shallow-negative on ~every picture (torn-all
        // 58-60/s, none visible, presented mostly 1x), and the old
        // torn > 2 trip suspended racing on that geometry - 15 trips,
        // 31% degraded duty, latency alternating 36/52 ms. Structural
        // tears never trip at any rate; severe > 2 or refused > 1 in a
        // second is link/phase instability, which is what degraded
        // mode exists for. Tripping suspends racing
        // (the ClockLock's racing flag off, so the lock runs at the
        // whole-picture slack target; beam_slack_us is untouched, so an
        // adaptive-slack level survives the degrade). While degraded the
        // screen takes whole pictures only (queue_frame, below), so the
        // torn/refused counters read 0 and the mode cannot re-trip until
        // it restores. Restoring re-enables the ClockLock racing flag; the
        // 10 s grace covers the phase re-convergence. Run 32
        // (tear_fallback.hpp point 4): Tear Fallback OFF never trips
        // (and restores a hold in progress at this tick), and the
        // 10 s settle inhibit from link-up holds trips off while
        // the phase settles; bad seconds do not accumulate under
        // either, so nothing stale trips when they lift. The
        // severe/torn counters above keep counting either way.
        {
            const bool fallback_on = tear_fallback_.load();
            const int hold_s = degraded_hold_s_.load();
            const auto action = degrade_.tick(
                now, beam_race_.load(),
                display::degraded_bad_second(degrade_torn_, degrade_refused_),
                fallback_on, hold_s);
            if (action == display::DegradedFallback::Action::Restore) {
                beam_degraded_.store(false);
                clock_lock_.set_beam_race(true);
                printf("display: beam racing restored%s\n",
                       fallback_on ? "" : " (tear fallback off)");
            } else if (action == display::DegradedFallback::Action::Trip) {
                beam_degraded_.store(true);
                duty_.trip();
                clock_lock_.set_beam_race(false);
                printf("display: beam racing degraded for %d s (severe torn %u torn-all %u refused %u in 1 s, 2 bad seconds, tear fallback on) - whole-picture timing\n",
                       hold_s, degrade_torn_, degrade_torn_all_, degrade_refused_);
            }
        }
        degrade_torn_ = degrade_torn_all_ = degrade_refused_ = 0;
        if (clock_lock_.rate_trusted_for_save() && clock_lock_.updates() >= 120 &&
            std::fabs(clock_lock_.target_us() - median) <= 1500 &&
            (settle_mode_.load() != 2 || clock_lock_.settle_track()) &&
            now >= lock_saved_us_) {
            lock_saved_us_ = now + 60000000;
            const long long ppb = std::llround(clock_lock_.base_ppm() * 1000);
            saved_rates_["default"] = ppb;
            if (!source_.empty()) saved_rates_[source_] = ppb;
            std::string text;
            for (const auto &[key, value] : saved_rates_) text += key + " " + std::to_string(value) + "\n";
            write_text(kTrimSaved, text);
        }
    }
    std::atomic<uint64_t> rejected_frames_{0};

    void destroy(Buffer &b) {
        if (b.pixels)
            munmap(b.pixels, b.size);
        if (b.fb)
            ioctl(fd_, DRM_IOCTL_MODE_RMFB, &b.fb);
        if (b.handle) {
            drm_mode_destroy_dumb d{};
            d.handle = b.handle;
            ioctl(fd_, DRM_IOCTL_MODE_DESTROY_DUMB, &d);
        }
        b = {};
    }
    void disable() {
        if (!active_)
            return;
        Atomic a;
        a.plane(primary_, crtc_.id, 0, width_, height_, width_, height_);
        a.plane(overlay_, crtc_.id, 0, width_, height_, width_, height_);
        a.add(crtc_, {{"ACTIVE", 0}, {"MODE_ID", 0}});
        a.add(connector_, {{"CRTC_ID", 0}});
        a.commit(fd_, DRM_MODE_ATOMIC_ALLOW_MODESET);
        active_ = false;
    }
    void close_display() {
        if (fd_ < 0)
            return;
        try {
            disable();
        } catch (const std::exception &e) {
            fprintf(stderr, "display stop: %s\n", e.what());
        }
        drop_all_fbs();
        for (auto &b : ui_)
            destroy(b);
        destroy(black_);
        drop_other_fb();
        destroy(black_720_);
        if (mode_) {
            drm_mode_destroy_blob b{};
            b.blob_id = mode_;
            ioctl(fd_, DRM_IOCTL_MODE_DESTROYPROPBLOB, &b);
        }
        close(fd_);
        fd_ = -1;
    }
    void create(Buffer &b, bool rgb, int width, int height) {
        drm_mode_create_dumb d{};
        d.width = width;
        d.height = rgb ? height : height*3/2;
        d.bpp = rgb ? 32 : 8;
        ctl(fd_, DRM_IOCTL_MODE_CREATE_DUMB, &d, "plane buffer allocation");
        b.handle = d.handle;
        b.pitch = d.pitch;
        b.size = d.size;
        if (d.pitch != unsigned(rgb ? ((width+511)&~511)*4 : width) || d.size < uint64_t(d.pitch) * d.height)
            throw std::runtime_error("unsupported plane pitch/size");
        drm_mode_fb_cmd2 fb{};
        fb.width = width;
        fb.height = height;
        fb.pixel_format = rgb ? DRM_FORMAT_ARGB8888 : DRM_FORMAT_YUV420;
        fb.handles[0] = d.handle;
        fb.pitches[0] = d.pitch;
        if (!rgb) {
            fb.handles[1] = fb.handles[2] = d.handle;
            fb.pitches[1] = fb.pitches[2] = width/2;
            fb.offsets[1] = width * height;
            fb.offsets[2] = width * height * 5 / 4;
        }
        ctl(fd_, DRM_IOCTL_MODE_ADDFB2, &fb, "plane framebuffer");
        b.fb = fb.fb_id;
        drm_mode_map_dumb m{};
        m.handle = b.handle;
        ctl(fd_, DRM_IOCTL_MODE_MAP_DUMB, &m, "plane mapping");
        void *pixels = mmap(nullptr, b.size, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, m.offset);
        if (pixels == MAP_FAILED)
            throw std::runtime_error("cannot map plane buffer");
        b.pixels = static_cast<uint8_t *>(pixels);
        memset(b.pixels, rgb ? 0 : 128, b.size);
        if (!rgb)
            memset(b.pixels, 16, width * height);
    }
    // The vblank of the last flip (CLOCK_MONOTONIC, the kernel's stamp) and
    // the refresh period: when the next one comes.
    uint64_t last_vblank_us_ = 0, frame_us_ = 16667;
    // How long a start waits for the HDMI bridge to report the screen.
    static constexpr int kConnectWaitMs = 3000, kConnectPollMs = 50;
    // One commit a frame, fixed commit lead before the vblank, with the
    // newest picture and UI (display/commit_timing.hpp, where the lead's
    // values and the 0.8 ms cliff are defined).
    // Beam racing: the vblank a commit made now would land on, by the
    // cliff, not the lead: a commit that wakes late and goes out between
    // the cliff and the lead still lands on the coming vblank, at either
    // lead, and early_safe's boundary and the torn count judge it by
    // that vblank. Only the deadline below moves with the setting.
    // Predicted vblank on the ACTUAL trim-derived period grid
    // (run 87), double us; 0 without a fresh real flip anchor.
    double vblank_for(uint64_t now) const {
        const double v = display::commit_vblank_for_period_us(
            last_vblank_us_, panel_period_now(now), now);
        if (v) return v;
        // TEAR anchor chain (run105): real flip anchor fossilised
        // (>1 s, front mode makes no flips); fall back to the
        // predicted grid point published at each front adopt.
        // Drift bounded by period-estimate error integrated step
        // by step; a real flip re-anchors. Stall still returns 0
        // via the chain anchor's own age cap in the helper.
        const double anchor = vblank_anchor_us_.load();
        const double period = period_snapshot_us_.load();
        if (!anchor || !(period > 0)) return 0;
        const double next =
            display::next_vblank_period_us(anchor, period, now);
        if (!next) return 0;
        return next - double(now) < double(display::kCommitCliffUs)
                   ? next + period : next;
    }
    // Old nominal-grid prediction, dual-log comparison only.
    double vblank_for_old_grid(uint64_t now) const {
        return double(display::commit_vblank_for_us(last_vblank_us_,
                                                    frame_us_, now));
    }
    // Beam racing: may this early picture go up at the vblank the commit
    // would land on? Only if its missing part is decoded before the
    // scan-out reaches it, with the margin to spare (renderer.cpp's
    // early_safe, same idea, on the VRX Pro). The rows are written top to
    // bottom and the beam follows them, so the last strip is the binding
    // one: the beam reaches its first row at V + its panel row * row_time_us_
    // (display::beam_reach_us: the source row scaled by panel/source height,
    // so an upscaled 540p picture is not read as reached early).
    // Evaluated at commit time, not when the picture arrives: at strip-0
    // time the last strip has not even been fed yet, so there is no ETA
    // to judge by.
    bool early_safe(const DecodedUnit *du, uint64_t now) {
        if (!row_time_us() || !du->slices || du->slices->expected < 2 || du->slices->expected > 4) return false;
        const uint64_t eta = du->bottom_eta_us ? du->bottom_eta_us->load() : 0;
        if (!eta || eta == ~uint64_t(0)) return false;  // the rest not even fed yet: wait for the whole picture
        const uint32_t last_row = du->slices->s[du->slices->expected - 1].row;
        const double v = vblank_for(now);
        if (!v) return false;
        const double reach = display::beam_reach_us_d(v, last_row, du->height, uint32_t(height_), row_time_us());
        if (!reach) return false;
        // Only a passed gate sets the boundary the adopt branch judges the
        // whole picture by: a refusal for this or another picture would
        // otherwise overwrite the showing picture's boundary and miscount
        // early_late_.
        if (double(eta) + double(kBeamMarginUs) < reach) {
            early_boundary_us_ = reach;
            early_vblank_us_ = v;
            early_boundary_valid_ = true;
            return true;
        }
        return false;
    }
    // When the next commit goes: the coming vblank less the commit lead.
    // 0 (now) without a vblank to go by.
    double ui_deadline(uint64_t now) const {
        return display::commit_deadline_period_us(
            last_vblank_us_, panel_period_now(now), now,
            display::kCommitLeadDefaultUs);
    }
    void wait_flip(uint64_t cookie, uint32_t fb) {
        // One 3 s budget for the whole wait, however it is spent: a poll
        // can wake on an event that is not this flip's (or a read can
        // return before this flip's event has arrived), and failing the
        // session on the first such read would restart the whole
        // receiver for a transient - the screen thread exits, the
        // supervisor restarts the process, and the feed drops to about
        // a frame per restart cycle. So keep polling until the matching
        // event arrives or the budget runs out.
        const uint64_t deadline_us = clock_us() + 3000000;
        pollfd p{fd_, POLLIN, 0};
        for (;;) {
            const uint64_t now = clock_us();
            if (now >= deadline_us)
                throw std::runtime_error("HDMI flip timed out");
            const int timeout_ms = int(std::min<uint64_t>((deadline_us - now + 999) / 1000, 3000));
            int r;
            do {
                r = poll(&p, 1, timeout_ms);
            } while (r < 0 && errno == EINTR);
            if (r <= 0 || !(p.revents & POLLIN))
                throw std::runtime_error("HDMI flip timed out");
            alignas(drm_event_vblank) char events[1024];
            const ssize_t n = read(fd_, events, sizeof(events));
            if (n < 0 && (errno == EINTR || errno == EAGAIN))
                continue;  // nothing (yet): poll again inside the budget
            if (n <= 0)
                throw std::runtime_error("HDMI flip timed out");
            for (size_t at = 0; at + sizeof(drm_event) <= size_t(n);) {
                auto *e = reinterpret_cast<drm_event *>(events + at);
                if (e->length < sizeof(*e) || e->length > size_t(n) - at)
                    break;
                if (e->type == DRM_EVENT_FLIP_COMPLETE && e->length >= sizeof(drm_event_vblank) &&
                    reinterpret_cast<drm_event_vblank *>(e)->user_data == cookie) {
                    auto* vblank = reinterpret_cast<drm_event_vblank *>(e);
                    const uint64_t at_us = uint64_t(vblank->tv_sec) * 1000000 + vblank->tv_usec;
                    if (ltrace::on()) ltrace::rec(ltrace::kFlipDone, clock_us(), fb, at_us);
                    last_vblank_us_ = at_us;
                    vblank_anchor_us_.store(at_us);
                    period_snapshot_us_.store(panel_period_now(at_us));
                    return;
                }
                at += e->length;
            }
            // Events, but not this flip's: its event is still on its way
            // (or sat past this read) - poll again inside the budget.
        }
    }

  public:
    Ar9311Screen(const std::string &device, bool force, std::atomic<bool> *stop, int width, int height, int hz) : width_(width), height_(height), ui_damage_{{{width,height},{width,height}}}, stop_(stop) {
        try {
            if (!AscentMode{height,hz}.valid() || AscentMode{height,hz}.width()!=width)
                throw std::invalid_argument("Unsupported Ascent screen mode");
            frame_us_ = hz > 0 ? uint64_t(1000000 / hz) : 16667;
            // The beam's row time: frame period over the driven
            // raster's line count. The P1 panel advertises CEA
            // 1080p60 (Vtotal 1125) but is driven 2091x1144
            // (fpvOS patch 0029: VO Vtotal 1144, DSI VSA 1 + VBP 31
            // + 1080 + VFP 32), so row time is 16667/1144 =
            // 14.57 us, not 14.81 (run 35, round9 panel audit;
            // reach at row 810 moves -0.20 ms, the early gate's
            // safe direction). The vblank-timestamp-to-row-0
            // offset (0 if the VO IRQ is at active start, ~+0.47 ms
            // if at vsync start) is NOT applied: unmeasured, and
            // margins carry it as a systematic until a photodiode/
            // tear-line bench settles it. 720p60: Vtotal 750.
            // Another mode: 0, and the gate refuses every early
            // picture.
            const int vtotal = height == 1080 ? 1144 : height == 720 ? 750 : 0;
            vtotal_ = vtotal;  // row time = actual period / vtotal (run 87)
            fd_ = open(device.c_str(), O_RDWR | O_CLOEXEC);
            if (fd_ < 0)
                throw std::runtime_error("cannot open " + device);
            drm_set_client_cap cap{};
            cap.capability = DRM_CLIENT_CAP_ATOMIC;
            cap.value = 1;
            ctl(fd_, DRM_IOCTL_SET_CLIENT_CAP, &cap, "atomic KMS");
            ctl(fd_, DRM_IOCTL_SET_MASTER, nullptr, "DRM master");
            uint32_t crtcs[16]{}, connectors[16]{};
            drm_mode_card_res r{};
            r.crtc_id_ptr = uintptr_t(crtcs);
            r.count_crtcs = 16;
            r.connector_id_ptr = uintptr_t(connectors);
            r.count_connectors = 16;
            ctl(fd_, DRM_IOCTL_MODE_GETRESOURCES, &r, "HDMI resources");
            if (r.count_crtcs != 1 || r.count_connectors != 1)
                throw std::runtime_error("expected one CRTC and connector");
            crtc_ = Properties(fd_, crtcs[0], DRM_MODE_OBJECT_CRTC);
            connector_ = Properties(fd_, connectors[0], DRM_MODE_OBJECT_CONNECTOR);
            // At boot the receiver can start before the HDMI bridge has seen
            // the screen (the SteadyDigital's root mounts from flash, so it
            // starts ~1 s into the boot): ask again for up to 3 s before giving
            // up, rather than exiting and losing the supervisor's 2 s backoff.
            drm_mode_get_connector c{};
            std::vector<drm_mode_modeinfo> modes;
            for (int waited_ms = 0;; waited_ms += kConnectPollMs) {
                c = {};
                c.connector_id = connectors[0];
                ctl(fd_, DRM_IOCTL_MODE_GETCONNECTOR, &c, "connector status");
                modes.resize(c.count_modes);
                c.modes_ptr = uintptr_t(modes.data());
                c.count_props = c.count_encoders = 0;
                ctl(fd_, DRM_IOCTL_MODE_GETCONNECTOR, &c, "HDMI modes");
                const bool settled = c.count_modes <= modes.size();
                if (settled && (c.connection == 1 || force)) {
                    if (waited_ms)
                        std::fprintf(stderr, "display: HDMI screen reported after %d ms\n", waited_ms);
                    break;
                }
                if (waited_ms >= kConnectWaitMs || (stop_ && stop_->load()))
                    throw std::runtime_error(settled ? "HDMI disconnected; use --force-display"
                                                     : "HDMI modes changed");
                usleep(kConnectPollMs * 1000);
            }
            drm_mode_get_plane_res planes{};
            ctl(fd_, DRM_IOCTL_MODE_GETPLANERESOURCES, &planes, "plane count");
            std::vector<uint32_t> ids(planes.count_planes);
            planes.plane_id_ptr = uintptr_t(ids.data());
            ctl(fd_, DRM_IOCTL_MODE_GETPLANERESOURCES, &planes, "planes");
            if (planes.count_planes > ids.size())
                throw std::runtime_error("plane list changed");
            for (auto id : ids) {
                drm_mode_get_plane plane{};
                plane.plane_id = id;
                ctl(fd_, DRM_IOCTL_MODE_GETPLANE, &plane, "plane capabilities");
                std::vector<uint32_t> formats(plane.count_format_types);
                plane.format_type_ptr = uintptr_t(formats.data());
                ctl(fd_, DRM_IOCTL_MODE_GETPLANE, &plane, "plane formats");
                if (!(plane.possible_crtcs & 1))
                    continue;
                Properties props(fd_, id, DRM_MODE_OBJECT_PLANE);
                const auto type = props.values.at("type");
                for (auto format : formats) {
                    if (type == 1 /* DRM primary type */ && format == DRM_FORMAT_YUV420)
                        primary_ = props;
                    if (type == 0 /* DRM overlay type */ && format == DRM_FORMAT_ARGB8888)
                        overlay_ = props;
                }
            }
            if (!primary_.id || !overlay_.id)
                throw std::runtime_error("fpvOS needs YUV primary and ARGB hardware overlay planes");
            auto m=ascent_kms_mode({height,hz});
            drm_mode_create_blob blob{};
            blob.data = uintptr_t(&m);
            blob.length = sizeof(m);
            ctl(fd_, DRM_IOCTL_MODE_CREATEPROPBLOB, &blob, "Ascent screen mode");
            mode_ = blob.blob_id;
            create(black_, false, 1920, 1080);
            if (height_ == 720)
                create(black_720_, false, 1280, 720);
            for (auto &b : ui_)
                create(b, true, width_, height_);
            // Reserve before producers can publish: this buffer is scanned
            // during bootstrap, so overlay_damage must not write into it.
            slots_[0]=Slot::Active;
            for(int y=0;y<height_;++y) {
                auto* row=reinterpret_cast<uint32_t*>(ui_[0].pixels+y*ui_[0].pitch);
                std::fill(row,row+width_,0xff000000u);
            }
            // EDID alone does not prove that installed firmware can drive a
            // mode. TEST_ONLY also checks the fixed 1080p-to-720p video path.
            // --force-display permits this probe without a valid EDID.
            for(const auto mode:ascent_modes) {
                auto candidate=ascent_kms_mode(mode);
                const bool advertised=std::any_of(modes.begin(),modes.begin()+c.count_modes,[&](const auto& edid) {
                    return same_ascent_timing(edid,candidate);
                });
                if(!force && !advertised) continue;
                drm_mode_create_blob probe{};
                probe.data=uintptr_t(&candidate); probe.length=sizeof(candidate);
                ctl(fd_,DRM_IOCTL_MODE_CREATEPROPBLOB,&probe,"HDMI capability probe");
                Atomic test;
                test.plane(primary_,crtc_.id,black_.fb,1920,1080,mode.width(),mode.height);
                test.plane(overlay_,crtc_.id,0,mode.width(),mode.height,mode.width(),mode.height);
                test.add(connector_,{{"CRTC_ID",crtc_.id}});
                test.add(crtc_,{{"MODE_ID",probe.blob_id},{"ACTIVE",1}});
                if(test.commit(fd_,DRM_MODE_ATOMIC_ALLOW_MODESET|DRM_MODE_ATOMIC_TEST_ONLY)) {
                    supported_modes_.push_back(mode);
                    printf("display: supported HDMI mode %s%s\n",mode.name().c_str(),advertised?"":" (forced)");
                } else {
                    fprintf(stderr,"display: firmware rejected %s: %s\n",mode.name().c_str(),strerror(errno));
                }
                drm_mode_destroy_blob destroy_probe{};destroy_probe.blob_id=probe.blob_id;
                ioctl(fd_,DRM_IOCTL_MODE_DESTROYPROPBLOB,&destroy_probe);
            }
            if(!supports_mode({height,hz}))
                throw std::runtime_error("Requested HDMI mode is not supported by the display and firmware");
            {
                // Does this firmware scale a size that is neither the screen's
                // nor 1080p (fpvOS patch 0034)? Asked, never assumed.
                Atomic test;
                test.plane(primary_, crtc_.id, blank_fb(1536, 864), 1536, 864, width_, height_);
                test.plane(overlay_, crtc_.id, 0, width_, height_, width_, height_);
                test.add(connector_, {{"CRTC_ID", crtc_.id}});
                test.add(crtc_, {{"MODE_ID", mode_}, {"ACTIVE", 1}});
                any_scale_ = test.commit(fd_, DRM_MODE_ATOMIC_ALLOW_MODESET | DRM_MODE_ATOMIC_TEST_ONLY);
                printf("display: video sizes other than the screen's and 1080p: %s\n",
                       any_scale_ ? "scaled by the firmware" : "not on this firmware");
            }
            {
                // And 960x540 on its own (540p60, a 2x upscale on a 1080p
                // panel): asked, never assumed from the 1536x864 answer.
                Atomic test;
                test.plane(primary_, crtc_.id, blank_fb(960, 540), 960, 540, width_, height_);
                test.plane(overlay_, crtc_.id, 0, width_, height_, width_, height_);
                test.add(connector_, {{"CRTC_ID", crtc_.id}});
                test.add(crtc_, {{"MODE_ID", mode_}, {"ACTIVE", 1}});
                scale_540_ = test.commit(fd_, DRM_MODE_ATOMIC_ALLOW_MODESET | DRM_MODE_ATOMIC_TEST_ONLY);
                drop_other_fb();
                printf("display: 960x540 video: %s\n",
                       scale_540_ ? "scaled by the firmware" : "not on this firmware");
            }
            printf("display: hardware planes video=%u UI=%u, DMA-BUF scanout\n", primary_.id, overlay_.id);
        } catch (...) {
            close_display();
            throw;
        }
    }
    ~Ar9311Screen() override { close_display(); }
    void queue_frame(std::shared_ptr<DecodedUnit> frame) override {
        if (!frame)
            return;
        if (!scannable(int(frame->width), int(frame->height)) ||
            !frame->has_prime_fd || frame->prime_fd < 0 || frame->drm_pixel_format != DRM_FORMAT_YUV420 || !frame->frame_ref) {
            // A picture this pipeline cannot scan out (another size or
            // format) says nothing about HDMI: dropped, and said, rather than
            // a display failure that rolled the screen mode back or ended the
            // session in a restart loop.
            const auto n = ++rejected_frames_;
            if (n == 1 || n % 600 == 0)
                fprintf(stderr, "display: %llu decoded frames dropped as unsupported (last %ux%u, format %08x)\n",
                        (unsigned long long)n, frame->width, frame->height, frame->drm_pixel_format);
            std::lock_guard<std::mutex> lock(mutex_);
            video_stats_.rejected_us = clock_us();
            video_stats_.rejected_width = int(frame->width);
            video_stats_.rejected_height = int(frame->height);
            return;
        }
        // The joiner offers early pictures; the screen takes them only
        // while beam racing. Whole pictures flow as before either way.
        // Run113: the refused early still queues a ledger offer
        // event so the exclusion is counted, not vanished.
        if (frame->early && !racing_live()) {
            std::lock_guard<std::mutex> lock(mutex_);
            queue_late_offer_locked(*frame);
            return;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            const bool early = frame->early;
            if (latest_ && !latest_taken_ && !in_order_) {
                if (!latest_->early) ++lock_replaced_;
                else if (!early && frame->pts == latest_->pts) ++lock_replaced_early_whole_;
                else ++lock_replaced_early_next_;
                // Run113: overwritten before pick resolves
                // per-slot in the ledger - except an early
                // overwritten by its own whole, which is the
                // same entry completing, not a drop.
                if (early || frame->pts != latest_->pts)
                    queue_late_overwritten_locked(latest_->pts);
            }
            // An early picture is never held: its whole picture follows in
            // milliseconds, and holding it would show the oldest instead of
            // the newest - the opposite of racing.
            if (in_order_ && !early) {
                held_.push_back(frame);
                while (held_.size() > 1) {
                    queue_late_overwritten_locked(held_.front()->pts);
                    held_.pop_front(); ++held_dropped_;
                }
            }
            // Run113 ledger entry anchor: every offer queues
            // here (decoder thread, mutex_ held); the run
            // thread drains before frame pick / tick reads.
            queue_late_offer_locked(*frame);
            const uint64_t frame_cap_air_us = frame->cap_air_us;   // before the move: frame is null after it
            // Span measurement only: an early picture's bottom ETA less
            // its strip-0 decode stamp is the strips' span EWMA the
            // beam gate races. Logged on the screen-lock line.
            if (early && frame->bottom_eta_us) {
                const uint64_t eta = frame->bottom_eta_us->load();
                if (eta != ~uint64_t(0) && eta > frame->dec_end_ts &&
                    eta - frame->dec_end_ts < 16667) {  // nominal bound, deliberately (sanity, not grid)
                    const double sample = double(eta - frame->dec_end_ts);
                    const double cur = span_ewma_us_.load();
                    span_ewma_us_.store(cur >= 0 ? cur + 0.25 * (sample - cur) : sample);
                    span_last_us_.store(clock_us());
                    { std::lock_guard<std::mutex> lock(span_dist_mu_);
                      span_dist_.add(sample); }
                } else {
                    // Run99: rejected span samples count as
                    // censored in the log denominator, by reason.
                    if (eta == ~uint64_t(0)) ++span_cens_sentinel_;
                    else if (eta <= frame->dec_end_ts) ++span_cens_order_;
                    else ++span_cens_range_;
                    std::lock_guard<std::mutex> lock(span_dist_mu_);
                    span_dist_.note_censored();
                }
            }
            // Per-strip stage timing from the whole picture's
            // slice stamps (early units have incomplete slices).
            if (!early && frame->slices) {
                const auto& st = *frame->slices;
                const int n = std::min(st.n.load(), 4);
                for (int i = 0; i < n; ++i) {
                    const auto& sl = st.s[i];
                    const uint64_t done = sl.done_us.load();
                    if (!sl.cap_us || !sl.out_us || !sl.here_us || !done) continue;
                    if (sl.out_us < sl.cap_us || sl.here_us < sl.out_us ||
                        done < sl.here_us) continue;
                    auto& t = strip_timing_[i];
                    const double enc = double(sl.out_us - sl.cap_us);
                    const double rf = double(sl.here_us - sl.out_us);
                    const double dec = double(done - sl.here_us);
                    t.enc += enc; t.rf += rf; t.dec += dec;
                    t.enc_min = std::min(t.enc_min, enc);
                    t.rf_min = std::min(t.rf_min, rf);
                    t.dec_min = std::min(t.dec_min, dec);
                    ++t.n;
                }
            }
            const uint64_t frame_dec_end = frame->dec_end_ts;  // before the move
            latest_ = std::move(frame);
            latest_taken_ = false;
            // The lock follows the event the deadline is set from: the first
            // strip while beam racing, the whole picture otherwise. In
            // TEAR front mode the ready event is strip-0 decode end
            // itself (row 0 written into the scanned buffer - the
            // event the margin and HUD latency already judge), not
            // this queueing clock: queueing delay after decode end
            // is scheduling jitter the estimator should not fit.
            // The delay is still measured and logged (r0 queue), so
            // its size is proven, not assumed. Gated/whole-picture
            // ready events are unchanged (queued clock).
            if (clock_lock_on_ && ready_us_.size() < 1024 && early == racing_live()) {
                const uint64_t queued = clock_us();
                uint64_t ready = queued;
                if (early && frame_dec_end && frame_dec_end <= queued) {
                    const double delay = double(queued - frame_dec_end);
                    r0_queue_sum_us_ += delay;
                    r0_queue_max_us_ = std::max(r0_queue_max_us_, delay);
                    ++r0_queue_n_;
                    if (beam_tear_.load()) ready = frame_dec_end;
                }
                ready_us_.push_back(ready);
                ready_pairs_.push_back({frame_cap_air_us, ready});  // air-clock capture stamp, not picture number
            }
        }
        wake_.notify_all();
    }
    void set_source(const std::string &id) override {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_source_ = id;
    }
    void set_beam_race(bool on) override {
        set_beam_race_mode(on ? 1 : 0);
    }
    void set_beam_race_mode(int mode) override {
        // 0 off, 1 gated, 2 tear. Anything else is a hand-edited settings
        // value or a bad test-hook file: ignore it, keep the current mode.
        if (mode < 0 || mode > 2) return;
        const bool on = mode != 0;
        const bool tear = mode == 2;
        bool leaving_tear = false;
        {
            // beam_tear_ store + CloseSegment enqueue atomic
            // under mutex_ (the same lock queue_frame holds
            // while stamping an offer's tear_live and
            // enqueueing it): an offer queued before the
            // toggle carries the old tear_live and lands in
            // the closing segment, one queued after carries
            // the new tear_live and lands in the new segment.
            // Storing beam_tear_ before acquiring the lock
            // let a racing offer take the new mode into the
            // old segment. Degraded reset rides the same
            // lock for the same reason (racing_live()).
            std::lock_guard<std::mutex> lock(mutex_);
            if (on == beam_race_.load() &&
                tear == beam_tear_.load())
                return;
            leaving_tear = beam_tear_.load() && !tear;
            beam_degraded_.store(false);
            degrade_mode_changed_.store(true);  // tick: grace + count reset
            beam_race_.store(on);
            beam_tear_.store(tear);
            // Run113: TEAR-live toggle segments the Late
            // population (run thread closes + logs; degraded
            // suspension does not - entered entries resolve
            // at adopt across a trip).
            queue_late_close_locked(
                display::LateSegReason::TearToggle);
        }
        if (leaving_tear && phase_target_ms_.load() != 0) {
            const int was = phase_target_ms_.exchange(0);
            printf("display: manual Phase %+d ms auto-zeroed leaving TEAR (bench dial containment)\n", was);
        }
        clock_lock_.set_beam_race(on);
        if (!on) clock_lock_.set_target_us(slack_target_us_.load());
        if (on) set_in_order(false);
        printf("display: beam racing %s%s (first strip up, tearing allowed)\n", on ? "on" : "off",
               tear ? ", tear mode" : "");
        if (tear)
            printf("display: TEAR is front-buffer: strips decode into the scanned buffer, no vblank flip latch; HUD latency stamps strip-0 decode end (row 0 written), centre ~+8 ms scanout on top\n");
    }
    void set_slack_target_us(double us) override {
        // The whole-picture target only: while beam racing the lock runs at
        // beam_slack_us (4000). Remember it and apply it when racing stops,
        // so toggling the target mid-race cannot move the beam target.
        // Only 4000/7000 are valid (the change handler enforces it); ignore
        // anything else, so a hand-edited settings value cannot run the
        // lock at an unadvertised target.
        if (us != 4000 && us != 7000) return;
        slack_target_us_.store(us);  // step noted at composition (run99)
        if (!beam_race_) clock_lock_.set_target_us(us);
        printf("display: slack target %.0f us\n", us);
    }
    // Fast Settle: the running lock picks the new cell up at its
    // next one-second update (ClockLock::set_settle_mode writes
    // atomics); the cell is remembered so a fresh lock
    // (clock_lock_start, link-up) keeps it. No restart, no
    // link-up. Out-of-range clamps to Standard.
    void set_settle_mode(int mode) override {
        mode = (mode == 1 || mode == 2) ? mode : 0;
        if (mode == settle_mode_.exchange(mode)) return;
        clock_lock_.set_settle_mode(mode);
        if (mode == 2)
            printf("display: fast settle SCHED (scheduled acquisition gain 0.08-0.22/s, slew up to 40 ppm/s, drift cap 400 ppm; Standard tracking once settled, live within 1 s)\n");
        else
            printf("display: fast settle %s (clock lock gain %.2f/s, slew %.0f/%.0f ppm/s, drift cap %.0f ppm)\n",
                   mode ? "FAST" : "STANDARD", mode ? 0.06 : 0.02,
                   mode ? 40.0 : 4.0, mode ? 2.0 : 1.0, mode ? 500.0 : 200.0);
    }
    // Phase Target: the tick shifts the beam target by the dial
    // in TEAR front mode and applies it within a second either
    // way (0 returns the target to the constant 4 ms base at
    // the next tick). Gated/OFF modes ignore it.
    // Out-of-range values clamp, so a hand-edited settings value
    // cannot run the target past the dial.
    void set_phase_target_ms(int ms) override {
        ms = display::clamp_phase_target_ms(ms);
        const int prev_ms = phase_target_ms_.exchange(ms);
        if (ms == prev_ms) return;
        // Step noted at composition when eff actually moves (run99).
        printf("display: phase target %+d ms (%s)\n", ms,
               ms == 0 ? "today's TEAR front phase, live within 1 s"
               : ms == display::kPhaseTargetLegacyOnMs
                   ? "TEAR front beam target +3 ms, strip 0 earlier - the old Front Phase ON, live within 1 s"
                   : "TEAR front beam target shifted by the dial on 4 ms base (clamped 0.5..14 ms, +8 lands 12 ms), strip 0 earlier if positive, later if negative, live within 1 s");
    }
    void set_late_target_pct(int pct) override {
        if (!late_pending_.command(pct)) {
            // Same-pct re-pick during a watchdog disarm ramp was
            // swallowed while the ramp disarmed underneath.
            std::lock_guard<std::mutex> lock(late_mu_);
            if (!late_target_.disarming()) return;
            late_pending_.force_command(pct);
        }
        apply_late_pending(clock_us());  // unlinked arm lands now
        printf("display: late target commanded %d%% RUNNING %d%% (persisted, default OFF)\n",
               late_mode_pct_.load(), late_pending_.running.load());
    }
    int late_target_pct() const override { return late_pending_.running.load(); }
    double late_target_offset_us() const override {
        return late_offset_us_.load();
    }
    // Estimator: CURRENT only (LSQ deleted run 87); the menu
    // row is pruned, stored values rewritten by ascent_main.
    // Pipeline config change (run 39): menu thread stores the
    // code, the tick resets the fits before feeding that
    // second's straddling samples (see lsq_config_pending_).
    void note_pipeline_config_change(int code) override {
        if (code >= 1 && code <= 13) config_pending_.fetch_or(1 << (code - 1));
    }
    void note_link_fallback_step(int rung) override {
        queue_late_close(display::LateSegReason::LateSegment);
        printf("screen lock: link fallback tier R%d step informed - Late window segmented once, offset held, no correction/reset\n", rung);
    }
    // Tear Fallback: the tick reads the atomic within a second.
    // OFF never trips degraded and restores a hold in progress
    // at the next tick; severe/torn counting continues either
    // way (tear_fallback.hpp point 4).
    void set_tear_fallback(bool on) override {
        if (on == tear_fallback_.exchange(on)) return;
        printf("display: tear fallback %s (%s)\n", on ? "on" : "off",
               on ? "2 bad seconds suspend racing into whole-picture timing for the hold, live within 1 s"
                  : "racing never suspends, however deep the severe tears; counting/logging continue, live within 1 s");
    }
    // Tear Hold toggle (run106): consumer state only - the
    // setting/menu live in ascent_main. Commanded and running
    // on one line so a silent never-engages is readable; the
    // strips joiner reads the same atomic through
    // tear_hold_enabled() and the decision's refused_toggle.
    void set_tear_hold(bool on) override {
        tear_hold_on_.store(on);
        printf("display: tear hold commanded %s RUNNING %s\n",
               on ? "on" : "off",
               tear_hold_on_.load() ? "on" : "off");
    }
    bool tear_hold_enabled() const override {
        return tear_hold_on_.load();
    }
    // OSD Overlay: silent here - ascent_main prints the setting
    // change; the menu forcing the plane back on is not a
    // setting change and must not spam the log. The screen-lock
    // line carries the effective state every second.
    void set_osd_overlay(bool on) override { osd_overlay_.store(on); }
    void set_degraded_hold_s(int s) override {
        const int hold = s == 5 ? 5 : 30;
        if (hold == degraded_hold_s_.exchange(hold)) return;
        printf("display: degraded hold %d s%s\n", hold,
               hold == 30 ? " (today's behaviour)" : " (Link Fallback R2)");
    }
    std::string phase_status() const override {
        std::lock_guard<std::mutex> l(phase_status_mu_); return phase_status_;
    }
    void request_flush() override {
        std::unique_lock<std::mutex> lock(mutex_);
        queue_late_close_locked(display::LateSegReason::Flush);
        latest_.reset();
        held_.clear();
        wake_.notify_all();
        wake_.wait(lock, [this] { return done_ || !video_active_; });
    }
    void overlay(const uint32_t *argb, unsigned width, unsigned height) override {
        overlay_damage(argb, width, height, {{0, 0, int(width), int(height)}});
    }
    void overlay_damage(const uint32_t *argb, unsigned width, unsigned height,
                        const std::vector<base::Damage>& damage) override {
        if (!argb || width != unsigned(width_) || height != unsigned(height_))
            throw std::invalid_argument("UI plane geometry");
        // This state belongs exclusively to the UI producer. Even a dropped
        // update must remain dirty in every buffer until its next upload.
        for (auto& dirty : ui_damage_) {
            if (first_overlay_) dirty.all();
            for (const auto& area : damage) dirty.add(area);
        }
        first_overlay_ = false;
        int slot = -1;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (done_)
                return;
            for (int i = 0; i < kUiBuffers; ++i)
                if (slots_[i] == Slot::Free) {
                    slot = i;
                    break;
                }
            if (slot < 0)
                for (int i = 0; i < kUiBuffers; ++i)
                    if (slots_[i] == Slot::Ready) {
                        slot = i;
                        break;
                    }
            if (slot < 0)
                return;
            slots_[slot] = Slot::Writing;
        }
        // Upload on UI thread; display/video never waits for this copy or LVGL.
        auto &b = ui_[slot];
        auto& dirty = ui_damage_[slot];
        for (unsigned row = 0; row < height; ++row) {
            const auto [left, right] = dirty.rows()[row];
            if (left < right)
                memcpy(b.pixels + row * b.pitch + left * 4, argb + row * width + left, (right - left) * 4);
        }
        dirty.clear();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            for (auto &state : slots_)
                if (state == Slot::Ready)
                    state = Slot::Free;
            slots_[slot] = Slot::Ready;
        }
        wake_.notify_all();
    }
    bool supports_mode(AscentMode mode) const override {
        return std::find(supported_modes_.begin(),supported_modes_.end(),mode)!=supported_modes_.end();
    }
    VideoStats video_stats() const override {
        std::lock_guard<std::mutex> lock(mutex_); return video_stats_;
    }
    bool front_tear() const override { return beam_tear_.load() && racing_live(); }
    std::weak_ptr<void> front_owner() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return front_tear() ? front_owner_ : std::weak_ptr<void>{};
    }
    // Per-strip hold (run105/106): screen owns anchor/period/
    // geometry/expected margin, joiner owns packet/slot/eta/
    // expected offset; decision is the pure function, which
    // picks the assigned refresh V* on the anchor grid itself.
    hal::TearHoldDecision tear_hold(const hal::TearHoldQuery& q) const override {
        if (!front_tear()) return {};
        if (!tear_hold_on_.load()) {
            hal::TearHoldDecision d;
            d.refused_toggle = true;
            return d;
        }
        const double anchor = vblank_anchor_us_.load();
        const double period = period_snapshot_us_.load();
        if (!anchor || !(period > 0) || !vtotal_ ||
            !display::next_vblank_period_us(anchor, period, q.now_us)) {
            // Eligible shape but the flip anchor fossilised in
            // TEAR (no flips, UI commits only): counted loud in
            // the joiner log, never a silent never-engages.
            // Freshness is judged here as before; the decision
            // gets the anchor itself, not next-vblank-after-now.
            hal::TearHoldDecision d;
            d.refused_stale_anchor = true;
            return d;
        }
        hal::TearHoldQuery qq = q;
        qq.expected_margin_us = expected_margin_us_.load();
        return hal::tear_hold_decide(qq, anchor, period,
                                     period / double(vtotal_),
                                     uint32_t(height_), true,
                                     tear_hold_on_.load());
    }
    uint64_t presented() const override { return presented_.load(); }
    uint64_t overlay_presented() const override { return ui_updates_.load(); }
    void hold_video(bool on) override { hold_video_=on;wake_.notify_all(); }
    bool failed() const override { return failed_.load(); }
    void run() override {
        Shown showing, pending;
        int active_ui = 0, next_ui = -1;
        int source_width = width_, source_height = height_;
        uint64_t cookie = 0;
        // Commits go the commit lead (2 ms, or 1.2 at the short setting)
        // before the vblank; on two cores shared with the
        // decoder and the HUD's software rendering a normal thread woke past
        // that now and then (a picture a refresh late, the next replacing it).
        // Below the radio's receive thread (40).
        SchedulingHelper::set_thread_params_max_realtime("AR9311_SCREEN", 30);
        // Run 53: per-picture sample vectors clear every judged second
        // but grew from empty in the first window (and any burst past
        // 60) on this thread. One second at 60 fps, with headroom.
        pic_margin_us_.reserve(128);
        pic_r0_commit_us_.reserve(128);
        pic_commit_flip_us_.reserve(128);
        strip_phase_.reserve(384);
        latency_samples_.reserve(256);
        lock_slacks_.reserve(128);
        try {
            clock_lock_start();
            Atomic initial;
            // Prime the hardware at native size, then establish the 1080p
            // decoder geometry before publishing UI or live frames. The VO
            // needs this native-size reset sequence even for 720p output.
            // An opaque UI buffer hides the bootstrap video surface.
            initial.plane(primary_, crtc_.id, height_ == 720 ? black_720_.fb : black_.fb,
                          source_width, source_height, width_, height_);
            initial.plane(overlay_, crtc_.id, ui_[0].fb, width_, height_, width_, height_);
            initial.add(connector_, {{"CRTC_ID", crtc_.id}});
            initial.add(crtc_, {{"MODE_ID", mode_}, {"ACTIVE", 1}});
            initial.commit(fd_, DRM_MODE_ATOMIC_ALLOW_MODESET);
            active_ = true;
            if(height_==720) {
                Atomic prepare;
                prepare.plane(primary_,crtc_.id,black_.fb,1920,1080,width_,height_);
                prepare.plane(overlay_,crtc_.id,ui_[0].fb,width_,height_,width_,height_);
                prepare.commit(fd_,DRM_MODE_ATOMIC_ALLOW_MODESET);
                source_width=1920; source_height=1080;
            }
            while (!*stop_ && !failed_) {
                // Close snapshots collected under mutex_ in
                // drain print here, after unlock.
                flush_late_close_prints();
                drop_expired_fbs();
                // Front mode makes no flips, so the per-second lock /
                // degraded / camlock tick rides strip-0 adopts instead
                // (deferred here: tick locks mutex_, adopt holds it).
                if (front_tick_vblank_) {
                    const double v = front_tick_vblank_;
                    front_tick_vblank_ = 0;
                    clock_lock_tick(v, false);  // predicted: cadence only
                }
                if (reseed_flip_) {
                    reseed_flip_ = false;
                    if (showing.frame) {
                        Atomic a;
                        a.plane(primary_, crtc_.id, showing.fb,
                                source_width, source_height,
                                width_, height_);
                        a.plane(overlay_, crtc_.id,
                                !osd_overlay_.load() || active_ui < 0
                                    ? 0 : ui_[active_ui].fb,
                                width_, height_, width_, height_);
                        a.commit(fd_, DRM_MODE_PAGE_FLIP_EVENT, ++cookie);
                        wait_flip(cookie, showing.fb);
                        clock_lock_tick(double(last_vblank_us_), true);
                    }
                }
                std::shared_ptr<DecodedUnit> frame;
                {
                    std::unique_lock<std::mutex> lock(mutex_);
                    // Run113: ledger events drain before frame
                    // pick, so an offer is entered (and its
                    // refresh assigned) before the pick that
                    // shows/adopts it.
                    drain_late_events_locked(1024);  // batch cap, FIFO
                    // In order: the oldest held picture, else nothing new.
                    frame = !in_order_ ? latest_ : held_.empty() ? showing.frame : held_.front();
                    // Front-buffer owner for the strips joiner: the
                    // buffer being scanned now (TEAR only; front_tear
                    // gates the query).
                    front_owner_ = showing.frame ? std::weak_ptr<void>(showing.frame->frame_ref)
                                                 : std::weak_ptr<void>{};
                    if (!hold_video_ && frame && frame->dec_end_ts && clock_us() - frame->dec_end_ts > 2000000) {
                        // Aged out unshown: resolve per-slot
                        // overwritten, never vanish (run113).
                        if (frame != showing.frame)
                            resolve_late_from_snapshot(
                                frame->pts,
                                display::LatePopulation::ResolveKind::Overwritten,
                                double(clock_us()) / 1e6);
                        frame.reset();
                    }
                    // Adopt BEFORE the deadline wait: the whole of a
                    // picture shown early is already on screen (the
                    // decoder finished it in the scanned buffer), so
                    // it never needs a commit slot. Below the wait it
                    // starved - the next picture's early unit
                    // overwrote it in latest_ first (shown 297,
                    // adopted 5, replaced 299 in Alex's Dec 10 log),
                    // torn counting ran ~50x under, and the lease
                    // stayed on the early unit. Here it adopts the
                    // second it is picked. No UI slot is claimed yet
                    // at this point, so nothing to hand back.
                    if (frame && !frame->early && showing.frame && showing.frame->early &&
                        frame->pts == showing.frame->pts) {
                        ++early_adopted_;
                        // Run113: a segment close since this
                        // early was shown excluded its entry in
                        // the closing segment; margin/torn are
                        // unjudged across the straddle and the
                        // ledger resolve below is a counted
                        // duplicate diagnostic, not a feed into
                        // the new segment (seed-missing deleted).
                        const bool reset_counted =
                            shown_early_valid_ &&
                            shown_early_pts_ == frame->pts &&
                            shown_early_seg_ != late_pop_.seg_id();
                        const bool late_entry_open =
                            late_pop_.is_open(frame->pts);
                        const bool late_tear_live =
                            beam_tear_.load() && racing_live();
                        bool late_resolved = false;
                        auto late_resolve = [&](display::LatePopulation::Resolution r) {
                            // Entered entries resolve regardless
                            // of current mode (degraded trip
                            // between early and whole counts
                            // once); a non-open entry resolves
                            // only as a TEAR-live diagnostic.
                            if (!late_entry_open && !late_tear_live)
                                return;
                            r.t_s = double(frame->dec_end_ts) / 1e6;
                            r.pts = frame->pts;
                            late_pop_.resolve(r);
                            late_resolved = true;
                        };
                        // No fresh boundary (vblank stale >1 s in
                        // front mode, run 35): margin/tearing are
                        // unjudged, never read off a fossil boundary.
                        double margin_us = early_boundary_us_ -
                                           double(frame->dec_end_ts);
                        // Anchor-roll unwrap (audit S1, front mode
                        // only): phase0 > refresh means the anchor
                        // vblank rolled +1 refresh at the cliff;
                        // margin/severe judge the unwrapped value
                        // or severe vanishes at the worst phase.
                        const double period_now =
                            panel_period_now(frame->dec_end_ts);
                        // TEAR: early_vblank_us_ is the assigned refresh
                        // (run112), margin already alias-unwrapped.
                        // Gated: cliff-roll unwrap as before.
                        if (!beam_tear_.load() && early_vblank_us_ &&
                            frame->slices && frame->slices->s[0].done_us.load() &&
                            early_vblank_us_ -
                                    double(frame->slices->s[0].done_us.load()) >
                                period_now)
                            margin_us -= period_now;
                        if (early_boundary_valid_ && !early_ambiguous_ && !reset_counted)
                            pic_margin_us_.push_back(margin_us);
                        // Run 86 per-strip phase, same picture and
                        // vblank as the margin above. Whole picture
                        // in hand, so every strip's done stamp is
                        // final; missing ones count as missing.
                        if (early_boundary_valid_ && !frame->slices &&
                            (late_entry_open || late_tear_live)) {
                            // Population guard: never superseded-
                            // only denominator. Margin = last-
                            // strip phase, judged late input;
                            // slots missing slices_missing.
                            ++slices_missing_win_;
                            display::LatePopulation::Resolution r;
                            r.kind = display::LatePopulation::ResolveKind::SlicesMissing;
                            r.judged = !reset_counted;
                            r.worst_us = margin_us;
                            late_resolve(r);
                        }
                        if (early_ambiguous_ &&
                            (late_entry_open || late_tear_live)) {
                            // Ambiguous assigned refresh: all
                            // slots missing ambiguous, never
                            // counted early (run112 alias censor).
                            display::LatePopulation::Resolution r;
                            r.kind = display::LatePopulation::ResolveKind::Ambiguous;
                            late_resolve(r);
                        }
                        if (early_boundary_valid_ && early_vblank_us_ &&
                            frame->slices) {
                            uint32_t rows[4] = {};
                            uint64_t done[4] = {};
                            const int exp = frame->slices->expected;
                            const int n = exp < 4 ? exp : 4;
                            for (int i = 0; i < n; ++i) {
                                rows[i] = frame->slices->s[i].row;
                                done[i] = frame->slices->s[i].done_us.load();
                            }
                            const auto pic = strip_phase_.add_picture(
                                early_vblank_us_, rows, done, exp,
                                frame->height, uint32_t(height_),
                                row_time_us(), period_now,
                                beam_tear_.load() && racing_live(),
                                early_boundary_flag_);
                            // Late feed via the ledger (run113):
                            // present strips judged, absent
                            // slots missing unjudged, exactly
                            // once. Vblank age >2 s flags
                            // degraded measurement.
                            if (!late_resolved && !early_ambiguous_) {
                                display::LatePopulation::Resolution r;
                                r.kind = pic.judged
                                    ? display::LatePopulation::ResolveKind::Adopted
                                    : display::LatePopulation::ResolveKind::Unjudged;
                                r.expected = pic.expected;
                                r.judged = pic.judged;
                                r.worst_us = pic.worst_us;
                                r.boundary = pic.boundary;
                                for (int si = 0; si < pic.expected && si < 4; ++si) {
                                    r.have[si] = pic.have[si];
                                    r.phase_us[si] = pic.phase_us[si];
                                }
                                late_resolve(r);
                            }
                            // Run97 capture-residual feed: strip
                            // capture (air cap + row readout) vs
                            // decode done (goggle clock).
                            if (frame->slices->cap_air_us && frame->height) {
                                for (int si = 0; si < n; ++si) {
                                    if (!done[si]) continue;
                                    const double cap = double(frame->slices->cap_air_us) +
                                        (frame->slices->readout_us
                                             ? double(frame->slices->readout_us) * rows[si] / frame->height
                                             : 0.0);
                                    capture_fit_.feed(cap, done[si], si);
                                }
                            }
                            if (pic.judged && last_vblank_us_ &&
                                frame->dec_end_ts > last_vblank_us_ &&
                                frame->dec_end_ts - last_vblank_us_ >
                                    2000000)
                                ++aged_pics_win_;
                        }
                        if (!late_resolved && !early_ambiguous_ &&
                            (late_entry_open || late_tear_live)) {
                            // Boundary-invalid whole adopt: all
                            // slots missing boundary_invalid,
                            // never vanish.
                            display::LatePopulation::Resolution r;
                            r.kind = display::LatePopulation::ResolveKind::BoundaryInvalid;
                            late_resolve(r);
                        }
                        if (!reset_counted && early_boundary_valid_ && !early_ambiguous_ && margin_us < 0) {
                            ++early_late_;
                            ++degrade_torn_all_;
                            ++torn_all_win_;
                            // Only a severe tear feeds the degraded
                            // budget; the
                            // structural shallow-negative margin at
                            // this span is bookkeeping (tear_fallback.hpp).
                            if (display::classify_tear(margin_us) ==
                                display::TearClass::Severe) {
                                ++degrade_torn_;
                                ++severe_win_;
                            }
                        }
                        if (frame == latest_) latest_taken_ = true;
                        if (in_order_ && !held_.empty() && frame == held_.front())
                            held_.pop_front();
                        showing.frame = frame;
                        continue;
                    }
                    // TEAR front-buffer: strip 0 already landed in the
                    // scanned buffer - there is no flip to wait for.
                    // Adopt in place, stamp latency at strip-0 decode
                    // end (row 0 written; centre +~8 ms scanout), feed
                    // presented pacing with that stamp, and set the
                    // beam-reach boundary the whole adopt judges torn
                    // by (severe-only degraded trip, as before).
                    if (frame && frame->early && beam_tear_.load() && racing_live() &&
                        showing.frame && frame->pts != showing.frame->pts &&
                        same_owner(std::weak_ptr<void>(showing.frame->frame_ref), frame->frame_ref)) {
                        ++early_shown_;
                        ++front_shown_;
                        // Run113: previous shown early whose
                        // whole never adopted resolves
                        // superseded per-slot (present judged,
                        // only absent missing); this picture's
                        // boundary comes from its ledger
                        // assignment at entry.
                        note_early_shown(*frame);
                        const double v = vblank_for(frame->dec_end_ts);
                        if (v)
                            vblank_dual_.add(
                                v, vblank_for_old_grid(frame->dec_end_ts),
                                last_vblank_us_ &&
                                        frame->dec_end_ts > last_vblank_us_
                                    ? double(frame->dec_end_ts -
                                             last_vblank_us_) / 1e6
                                    : 0);
                        presented_stats_.add_flip(
                            frame->dec_end_ts,
                            panel_period_now(frame->dec_end_ts));
                        pic_r0_commit_us_.push_back(0);  // no commit in front mode
                        if (frame == latest_) latest_taken_ = true;
                        showing.frame = frame;
                        ++video_updates_;
                        const uint64_t stamp = frame->dec_end_ts;
                        if (!stats_start_) stats_start_ = stamp;
                        ++stats_frames_;
                        if (frame->recv_ts && stamp >= frame->recv_ts &&
                            frame->tx_processing_delay_us != kAirUnknown)
                            latency_samples_.push_back(float(stamp - frame->recv_ts +
                                uint64_t(frame->tx_encode_delay_us) +
                                frame->tx_processing_delay_us) / 1000);
                        video_stats_.stamp_us = stamp;
                        video_stats_.pts_us = frame->pts;
                        video_stats_.width = frame->width;
                        video_stats_.height = frame->height;
                        if (stamp >= stats_start_ && stamp - stats_start_ >= 1000000) {
                            video_stats_.fps = int(std::lround(stats_frames_ * 1000000.0 /
                                                               (stamp - stats_start_)));
                            video_stats_.latency_ms = -1;
                            if (!latency_samples_.empty()) {
                                auto middle = latency_samples_.begin() + latency_samples_.size() / 2;
                                std::nth_element(latency_samples_.begin(), middle, latency_samples_.end());
                                video_stats_.latency_ms = *middle;
                            }
                            latency_samples_.clear(); stats_frames_ = 0; stats_start_ = stamp;
                        }
                        ++presented_;
                        if (v) {
                            front_tick_vblank_ = v;
                            // Per-strip hold anchor chain (run105):
                            // TEAR makes no flips, so the real-flip
                            // anchor fossilises and the hold would
                            // never engage. Publish each adopt's
                            // predicted vblank as the anchor: the
                            // chain integrates the trim-derived
                            // period step by step (~60 Hz), drift
                            // bounded by period-estimate error
                            // (20 ppm warn bar = 20 us/s), and a
                            // real flip overwrites it. Stall >1 s
                            // still fail-opens via the age cap.
                            // Store the grid point at/before
                            // dec_end, not the future vblank:
                            // helpers refuse now < anchor.
                            vblank_anchor_us_.store(
                                v - panel_period_now(frame->dec_end_ts));
                            period_snapshot_us_.store(
                                panel_period_now(frame->dec_end_ts));
                        } else if (vblank_anchor_us_.load() <= 0 ||
                                   double(frame->dec_end_ts) -
                                           vblank_anchor_us_.load() >
                                       1000000) {
                            // Stall aged out both anchors: force
                            // one flip next loop pass to reseed
                            // from a real vblank, or the chain
                            // (and hold/margin/tick) stays dead
                            // until an incidental UI commit. Only
                            // on actual staleness: v==0 also when
                            // dec_end precedes a fresh anchor
                            // (picture decoded just before a flip),
                            // and reseeding there self-perpetuates
                            // at 60 Hz (run105 review).
                            reseed_flip_ = true;
                        }
                        continue;
                    }
                    next_ui = active_ui;
                    // Anything new goes up just before the vblank, with
                    // whatever else came meanwhile (the commit lead,
                    // display/commit_timing.hpp).
                    if (frame != showing.frame ||
                        std::find(slots_.begin(), slots_.end(), Slot::Ready) != slots_.end()) {
                        const uint64_t now = clock_us();
                        const double deadline = ui_deadline(now);
                        if (deadline > double(now)) {
                            wake_.wait_for(lock, std::chrono::microseconds(std::min<uint64_t>(uint64_t(deadline - double(now)), 2000)));
                            continue;
                        }
                    }
                    if (frame && frame == latest_) latest_taken_ = true;  // committed now
                    if (in_order_ && !held_.empty() && frame == held_.front()) held_.pop_front();
                    for (int i = 0; i < kUiBuffers; ++i)
                        if (slots_[i] == Slot::Ready) {
                            next_ui = i;
                            slots_[i] = Slot::Pending;
                        }
                    if (frame == showing.frame && next_ui == active_ui) {
                        wake_.wait_for(lock, std::chrono::milliseconds(2));
                        continue;
                    }
                    // Include the import/commit interval in flush ownership.
                    video_active_ = bool(frame) || bool(showing.frame);
                }
                // Beam racing: the early picture goes up only if its missing
                // part is decoded before the scan-out reaches it (early_safe).
                // Otherwise wait for the whole picture, as before - no blank,
                // no spin (the wait below is explicit: without it the loop
                // would re-evaluate the gate in a tight loop until the whole
                // picture arrives).
                // TEAR mode skips the gate: flip strip 0 unconditionally.
                // The gate decides per picture (raced vs a frame late), and
                // that alternation is the stutter - a refused picture costs
                // a repeated refresh plus a dropped frame, while a torn one
                // costs only the tear. See round4/beam-robustness-audit.md.
                if (frame && frame->early && racing_live() && !beam_tear_ && !early_safe(frame.get(), clock_us())) {
                    if (frame->pts != uint64_t(last_refused_pts_)) {
                        last_refused_pts_ = int64_t(frame->pts);
                        ++early_refused_;
                        ++degrade_refused_;
                    }
                    frame.reset();
                    std::unique_lock<std::mutex> lock(mutex_);
                    // The UI update claimed above rides the next commit
                    // instead: its buffer goes back to Ready, not Pending.
                    // Pending has no other exit (only the current
                    // iteration's next_ui is restored, at the adopt branch
                    // or the commit below), so leaving it claimed orphans
                    // the slot - and once two slots are orphaned,
                    // overlay_damage can never find a Free/Ready slot
                    // again and the menu freezes while video keeps going.
                    // At most one slot is claimed per iteration (an upload
                    // demotes every other Ready slot to Free), so this is
                    // the one in next_ui, when one was claimed.
                    if (next_ui != active_ui && next_ui >= 0)
                        slots_[next_ui] = Slot::Ready;
                    wake_.wait_for(lock, std::chrono::milliseconds(2));
                    continue;
                }
                if (frame && frame->early && frame != showing.frame) {
                    ++early_shown_;
                    // Run113: shown early (front or commit
                    // path) supersedes the previous shown
                    // early per-slot and takes its boundary
                    // from the ledger assignment at entry -
                    // beam reach of the last strip's first
                    // row (V + 11.80 ms at 1080p), as gated
                    // mode and the VRX Pro renderer judge it.
                    // Gated: early_safe already set the
                    // boundary; note_early_shown leaves it.
                    note_early_shown(*frame);
                    if (!beam_tear_.load()) {
                        early_ambiguous_ = false;
                        early_boundary_flag_ = false;
                    }
                }
                // (Adopt lives above the deadline wait now - see there.)
                const bool video_changed = frame != showing.frame;
                // Beam racing: a UI-only commit takes the vblank the next
                // picture's early unit wants, pushing its video a refresh
                // late. While video is flowing, hold the UI update for the
                // next video commit instead - the menu is at most one frame
                // later for it. Bounded: if no video frame comes within
                // 25 ms, commit the UI anyway, so a dead link never stalls
                // the menu. The claimed slot goes back to Ready, as in the
                // adopt branch above. (Track B patch 03, rebased onto the
                // slot fix and the first batch; the sim puts UI steals at
                // ~0.02/s even while menu-scrolling, so this is the
                // smallest of the four fixes - it removes the steal
                // entirely rather than merely shrinking it.)
                if (!video_changed && next_ui != active_ui && racing_live() && video_active_) {
                    const uint64_t now = clock_us();
                    if (!ui_defer_since_us_) ui_defer_since_us_ = now;
                    if (now - ui_defer_since_us_ < 25000) {
                        std::unique_lock<std::mutex> lock(mutex_);
                        if (next_ui >= 0) slots_[next_ui] = Slot::Ready;
                        next_ui = active_ui;
                        wake_.wait_for(lock, std::chrono::milliseconds(2));
                        continue;
                    }
                }
                ui_defer_since_us_ = 0;
                if (video_changed && frame)
                    pending = {frame, framebuffer(*frame)};
                const int next_width = frame ? frame->width : source_width;
                const int next_height = frame ? frame->height : source_height;
                const bool need_blank = video_changed ? !pending.frame : !showing.frame;
                const uint32_t blank = need_blank ? blank_fb(next_width, next_height) : 0;
                uint32_t video_fb =
                    video_changed ? (pending.frame ? pending.fb : blank) : (showing.frame ? showing.fb : blank);
                Atomic a;
                a.plane(primary_, crtc_.id, video_fb, next_width, next_height, width_, height_);
                // OSD Overlay OFF (run 69): fb=0 disables the
                // plane outright - the price cell. Commits,
                // HUD rendering and the video plane run as
                // today, so the cell isolates scanout+blend.
                a.plane(overlay_, crtc_.id,
                        !osd_overlay_.load() || next_ui < 0 ? 0 : ui_[next_ui].fb,
                        width_, height_, width_, height_);
                if (frame && ltrace::on()) ltrace::rec(ltrace::kRender, clock_us(), uint32_t(frame->pts), video_fb);
                // A source-size change may modeset: older firmware needs one
                // at 720p; fpvOS patch 0034 instead applies it at frame start,
                // HDMI staying up. Flushes use matching I420 black buffers, and
                // release the old decoder lease only after the blank flip completes.
                const bool geometry_changed = next_width != source_width || next_height != source_height;
                // Blocking: the commit's register writes run here, in this
                // real-time thread, not on a kernel worker that a busy box
                // ran past the vblank now and then (the next refresh then
                // repeated the old picture). This waits for the flip, as
                // wait_flip did anyway.
                const uint32_t flags = DRM_MODE_PAGE_FLIP_EVENT |
                    (geometry_changed ? DRM_MODE_ATOMIC_ALLOW_MODESET : 0);
                const uint64_t commit_us = clock_us();
                a.commit(fd_, flags, ++cookie);
                wait_flip(cookie, video_fb);
                if (video_changed && frame) {
                    presented_stats_.add_flip(last_vblank_us_,
                                        panel_period_now(last_vblank_us_));
                    if (frame->early) {
                        pic_r0_commit_us_.push_back(
                            double(int64_t(commit_us) - int64_t(frame->dec_end_ts)));
                        pic_commit_flip_us_.push_back(
                            double(int64_t(last_vblank_us_) - int64_t(commit_us)));
                    }
                }
                // Run113 whole-only adopt: a whole picture
                // committed without its early ever showing
                // resolves from its entry snapshot (assigned
                // via strip-0 done stamp at drain) instead
                // of vanishing from the denominator. Entered
                // entries only; excluded offers counted at
                // offer. Before the tick reads any window.
                if (video_changed && frame && !frame->early &&
                    late_pop_.is_open(frame->pts))
                    resolve_late_from_snapshot(
                        frame->pts,
                        display::LatePopulation::ResolveKind::Adopted,
                        double(frame->dec_end_ts) / 1e6);
                clock_lock_tick(double(last_vblank_us_), true);  // real flip
                source_width = next_width;
                source_height = next_height;
                if (video_changed) {
                    showing = std::move(pending);
                    pending = {};
                    ++video_updates_;
                }
                if (next_ui != active_ui)
                    ++ui_updates_;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (active_ui >= 0 && active_ui != next_ui)
                        slots_[active_ui] = Slot::Free;
                    active_ui = next_ui;
                    if (active_ui >= 0)
                        slots_[active_ui] = Slot::Active;
                    video_active_ = bool(showing.frame);
                    if (video_changed && frame) {
                        const uint64_t stamp = clock_us();
                        if (!stats_start_) stats_start_ = stamp;
                        ++stats_frames_;
                        if (frame->recv_ts && stamp >= frame->recv_ts && frame->tx_processing_delay_us != kAirUnknown)
                            latency_samples_.push_back(float(stamp - frame->recv_ts + uint64_t(frame->tx_encode_delay_us) + frame->tx_processing_delay_us) / 1000);
                        video_stats_.stamp_us = stamp;video_stats_.pts_us=frame->pts;
                        video_stats_.rejected_us = 0;
                        video_stats_.width = frame->width; video_stats_.height = frame->height;
                        if (stamp - stats_start_ >= 1000000) {
                            video_stats_.fps = int(std::lround(stats_frames_ * 1000000.0 / (stamp - stats_start_)));
                            video_stats_.latency_ms = -1;
                            if (!latency_samples_.empty()) {
                                auto middle = latency_samples_.begin() + latency_samples_.size() / 2;
                                std::nth_element(latency_samples_.begin(), middle, latency_samples_.end());
                                video_stats_.latency_ms = *middle;
                            }
                            latency_samples_.clear(); stats_frames_ = 0; stats_start_ = stamp;
                        }
                    } else if (video_changed) {
                        const auto rejected = video_stats_;
                        video_stats_ = {}; stats_start_ = stats_frames_ = 0; latency_samples_.clear();
                        video_stats_.rejected_us = rejected.rejected_us;
                        video_stats_.rejected_width = rejected.rejected_width;
                        video_stats_.rejected_height = rejected.rejected_height;
                    }
                }
                ++presented_;
                wake_.notify_all();
            }
        } catch (const std::exception &e) {
            failed_ = true;
            fprintf(stderr, "display: %s\n", e.what());
        }
        // Keep active and uncertain pending frame leases until scanout is stopped.
        try {
            disable();
        } catch (const std::exception &e) {
            failed_ = true;
            fprintf(stderr, "display stop: %s\n", e.what());
        }
        pending = {};
        showing = {};
        // Scanout is stopped (or the device is gone): no fb is on the screen.
        drop_all_fbs();
        // UI buffers/mappings stay alive until the UI caller has stopped too.
        {
            std::lock_guard<std::mutex> lock(mutex_);
            done_ = true;
            video_active_ = false;
            latest_.reset();
            held_.clear();
        }
        wake_.notify_all();
        printf("display: video updates=%llu UI updates=%llu hardware composition\n",
               (unsigned long long)video_updates_, (unsigned long long)ui_updates_.load());
    }
};
} // namespace
std::shared_ptr<PlaneScreen> make_ar9311_screen(const std::string &path, bool force, std::atomic<bool> *stop, int width, int height, int hz) {
    try {
        return std::make_shared<Ar9311Screen>(path, force, stop, width, height, hz);
    } catch (const std::exception& e) {
        throw ScreenError(e.what());
    }
}
} // namespace display
