#include <algorithm>
#include <atomic>
// Native AR9311: independent DMA-BUF video and ARGB UI planes, blended by VO.
#include "display/ar9311_screen.hpp"
#include "display/ascent_kms_mode.hpp"
#include "display/cam_lock.hpp"
#include "display/clock_lock.hpp"
#include "display/commit_lead.hpp"
#include "display/pacing_stats.hpp"
#include "display/phase_auto.hpp"
#include "display/banding_detector.hpp"
#include "display/shadow_pi.hpp"
#include "display/strip_phase.hpp"
#include "display/air_lsq.hpp"
#include "display/slack_floor.hpp"
#include "display/span_target.hpp"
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
    mutable std::mutex mutex_;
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
    // the LT9611 locks. /tmp/kestrel-screenlock-off holds the trim where it is.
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
    uint64_t front_tick_vblank_ = 0;  // run thread: tick owed (no flips in front mode)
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
    // The degraded trip state machine (display/span_target.hpp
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
    // only (margin <= -8 ms, display/span_target.hpp): a shallow
    // negative margin at 1080p span 10-11.6 ms is structural on
    // ~every picture (torn 58-60/s, none visible) and tripping
    // degraded on it cost 31% duty. degrade_torn_all_ counts every
    // negative margin for the log; it never trips anything.
    unsigned degrade_torn_ = 0;
    unsigned degrade_torn_all_ = 0;
    unsigned degrade_refused_ = 0;
    unsigned torn_all_win_ = 0, severe_win_ = 0;  // since the last log line
    // Span Target (DISPLAY > ADVANCED, default OFF = today's target
    // exactly): beam target raised to clamp(span_p95 - 4 ms, 4, 8)
    // when that is above the walk's level (display/span_target.hpp).
    // span_dist_ is written by the decoder thread (queue_frame, under
    // mutex_ then span_dist_mu_) and read on the run thread (tick,
    // span_dist_mu_ only) - lock order is always mutex_ first.
    std::atomic<bool> span_target_{false};
    // Phase Target (DISPLAY > ADVANCED, default 0 = today): TEAR
    // front mode only, beam target dial -6..+8 ms in 1 ms steps
    // (display/span_target.hpp point 3; +3 was Front Phase ON).
    // Span Target is ignored in TEAR front mode; gated keeps it
    // and ignores this.
    std::atomic<int> phase_target_ms_{0};
    // Phase AUTO (DISPLAY > ADVANCED, run 77, default MANUAL):
    // margin-regulator outer loop - the beam-slack setpoint is
    // computed from span p95 + margin tail, slew-limited, frozen
    // during SCHED ACQUIRE (display/phase_auto.hpp). Menu thread
    // writes the atomic; the controller itself is run-thread only.
    // While AUTO runs in TEAR front mode it replaces the manual
    // dial (stored untouched); gated/OFF/degraded/camlock freeze it.
    std::atomic<bool> phase_auto_{false};
    mutable std::mutex phase_status_mu_; std::string phase_status_; display::BandingDetector banding_; std::string banding_state_="off";
    display::ShadowPi shadow_pi_;  // run 84: log-only measurement/PI shadow, no control reads it
    display::PhaseAuto phase_auto_ctl_;
    double phase_auto_applied_us_ = -1;  // run thread: last AUTO target applied
    // Estimator (DISPLAY > ADVANCED, run 30): 0 CURRENT (today's
    // stack, default), 1 LSQ-4S (display/lsq_estimator.hpp).
    // Menu thread writes, run thread reads in the tick.
    std::atomic<int> estimator_mode_{0};
    bool lsq_settled_logged_ = false;  // run thread: settle line once per fit
    // LSQ starvation watchdog (run 33, widened run 35): LSQ
    // selected but fit not valid-and-fresh (valid_at: newest
    // sample <=2 s old) for >5 judged seconds means the feed is
    // broken or stuck, not acquiring - n=0, n stuck below valid,
    // and a stale-but-valid fossil fit all count. Fall back to
    // CURRENT actuation (shadow feed continues) instead of
    // freezing trim while margin walks off (run 32 flight:
    // +1.8 to -7.3 ms, severe 0->114). Restores LSQ
    // automatically once the fit is valid and fresh again.
    // Run thread.
    unsigned lsq_starved_s_ = 0;
    bool lsq_fallback_ = false;
    unsigned lsq_pairs_mismatch_ = 0;
    // Pipeline config change pending (run 39): menu thread stores
    // the toggle code (1 video mode, 2 Codec Clock, 3 Strips,
    // 4 Early Strip, 5 Bitrate Share, 6 RDO Skip, 7 Strip Shape,
    // 8 Loop Filter), the tick consumes it before feeding that
    // second's pairs - those samples straddle the toggle, so the
    // fit resets and the second is not fed; the fit re-forms
    // from post-toggle pictures only.
    std::atomic<int> lsq_config_pending_{0};  // run 79: bitmask, toggles never overwrite each other
    // Fitted-minus-median slack, us, wrapped (run 39): the LSQ
    // phase is a mean-delay line, the median is not, and their
    // offset decides whether fitted phase is the right phase.
    // Logged on the screen-lock line; -99999 until a fresh fit.
    double fitted_median_delta_us_ = -99999;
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
    std::mutex span_dist_mu_;
    double span_target_applied_ = -1;  // run thread: last effective target logged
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
    // Air-LSQ decomposition (run 86, shadow/log-only,
    // display/air_lsq.hpp): 4 s fit on air capture stamps only
    // (camera period/jitter, no goggle timestamps), 60 s
    // lower-envelope air-to-goggle clock skew, separate. Run
    // thread only; nothing actuates on either.
    display::AirLsq4s air_lsq_;
    display::ClockSkewLong clock_skew_;
    int skew_event_tag_ = -1;
    display::PeriodConstancy air_period_constancy_;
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
    // Adaptive beam slack (run thread only, counted in clock_lock_tick;
    // the step logic itself is display/slack_floor.hpp): the 4 ms beam
    // target is the knee of the repeat curve. A late flip in a second
    // loosens the target to 6 ms; 60 net clean seconds tighten it back
    // to 4 ms. Slack Floor (below) may permit earned steps under 4 ms;
    // at its 4.0 ms default this is exactly the old two-level walk.
    // Only the beam target moves - the whole-picture target (HUD slack
    // toggle) is never touched.
    // The /tmp/kestrel-screenlock-target-us hook runs after this and
    // wins while it exists (an explicit manual override; the level
    // here is unaffected, as the loose flag was).
    display::SlackFloor slack_floor_;
    unsigned beam_slack_late_ = 0; // late flips this second
    // Slack Floor (HUD: DISPLAY > ADVANCED > Slack Floor): the lowest
    // level the walk may step to, us - 4000 (today's behaviour, the
    // default), 3000, 2500 or 2000. Atomic: set_slack_floor_us (menu
    // thread) writes it and raises the live beam target at once if the
    // floor moved above it; clock_lock_tick (run thread) reads it for
    // the walk and syncs the level. Lowering it drops nothing - it
    // only permits future step-downs.
    std::atomic<double> slack_floor_us_{display::kSlackFloorDefaultUs};
    // Race Mode's raise (0 none, 4000 at R1/R2): the effective floor
    // is the higher of the user's and the ladder's. The user value
    // is a permission ceiling - race never lowers below it, and at
    // R0/OFF the raise is 0 so the user's floor stands exactly.
    std::atomic<double> race_slack_raise_us_{0};
    double eff_slack_floor_us() const {
        return std::max(slack_floor_us_.load(), race_slack_raise_us_.load());
    }
    // Degraded Hold seconds: 5 (was 30 - at ~85% degraded duty the
    // 30 s penalty box was the stutter; phase-reliability design
    // section 4). Race Mode R2 asks the same 5. Applies to the next
    // trip, never retroactively; restore grace stays 10 s, and the
    // trip needs 2 consecutive bad seconds (degrade_, span_target.hpp).
    std::atomic<int> degraded_hold_s_{5};
    // A live-target raise the menu thread already applied (floor
    // raise), for the walk's level to sync to at its next
    // tick (display/slack_floor.hpp raise_to). Remembered, not
    // re-derived from the current setting: raise-then-lower inside
    // one tick interval must still move the level, or the raised
    // target would never re-descend. 0: none pending.
    std::atomic<double> slack_raise_pending_us_{0};
    void note_slack_raise(double us) {
        double cur = slack_raise_pending_us_.load();
        while (cur < us &&
               !slack_raise_pending_us_.compare_exchange_weak(cur, us)) {
        }
    }
    // Recent racing slack samples for the walk's p01 gate (run thread
    // only): the last ~10 s, kept apart from lock_slacks_ so the 5 s
    // log line's stats are undistorted and the gate always judges a
    // full window, not whatever is left since the last log line.
    // Racing samples only - cleared while degraded or racing off
    // (whole-picture ready times are a different distribution), after
    // a gap or a source change, and when the Commit Lead toggles (the
    // samples before it were measured to the other deadline).
    std::deque<double> slack_p01_samples_;
    uint64_t slack_p01_last_us_ = 0;
    std::atomic<bool> slack_p01_clear_{false};  // set by set_commit_lead_us
    // Whole-picture slack target from the HUD (DISPLAY > ADVANCED > Slack
    // Target), us. Remembered while beam racing (the lock then runs at
    // beam_slack_us) and applied when racing stops and after a lock reset.
    // Written from the menu thread, read on the screen thread: atomic,
    // like beam_race_.
    std::atomic<double> slack_target_us_{7000};
    // Genlock and TDD Phase/N3 were retired in run 25 (menu pruned,
    // forced off, stored values ignored) and their screen branches
    // deleted in run 40: set_genlock/set_tdd_phase had no caller, so
    // genlock_/tdd_phase_ could never be true. The setting keys and
    // the radio commands stay (settings.hpp, radio/) so old settings
    // files load and the link still commands TDD Phase off on
    // connect; Camera Lock is the one VTS owner besides the panel.
    // Camera Lock (display/cam_lock.hpp): the air unit's camera held on
    // a capture-time grid this screen sends; the panel trim freezes
    // while it holds. set_cam_lock runs on the menu thread (atomics
    // only); the sender is called on the screen thread, at most once
    // a second.
    std::atomic<bool> cam_lock_{false};
    std::function<void(bool, uint32_t, uint32_t)> cam_lock_send_;  // screen thread only, after startup
    std::atomic<bool> cam_lock_fallback_{false};  // guard tripped: panel lock resumed
    std::atomic<bool> cam_lock_resume_{false};    // the panel lock restarts from the frozen trim
    display::CamLockSender cam_sender_;            // run thread only
    bool cam_reanchor_ = false;                    // run thread: fresh anchor next tick
    int cam_bad_s_ = 0;                            // run thread: no-judgement seconds while engaged
    double cam_target_us_ = 0;                     // run thread: target the grid was sent for
    uint64_t cam_lead_us_ = 0;                     // run thread: lead the grid was sent for
    bool cam_event_racing_ = false;                // run thread: ready event the grid was sent for
    // pts<->ready pairs for the anchor (under mutex_, as ready_us_):
    // the median-slack picture's capture pts, air clock.
    std::vector<std::pair<uint64_t, uint64_t>> ready_pairs_;
    double row_time_us_ = 0;  // the beam's row time, from the mode (ctor)
    uint64_t early_boundary_us_ = 0;  // the beam time the gate cleared, for the picture now showing early
    bool early_boundary_valid_ = false;
    uint64_t early_vblank_us_ = 0;  // vblank early_boundary_us_ was derived from (run 86 strip phase)  // boundary from a fresh vblank (run 35: a >1 s stale vblank must not judge margin/tearing)
    uint64_t ui_defer_since_us_ = 0;  // when the current UI-only deferral window started (run thread only)
    std::atomic<uint64_t> early_shown_{0}, early_adopted_{0}, early_late_{0}, early_refused_{0};
    int64_t last_refused_pts_ = -1;  // run thread only: the refused picture, counted once
    std::deque<std::shared_ptr<DecodedUnit>> held_;  // under mutex_
    std::atomic<bool> in_order_{false};
    unsigned in_order_clear_s_ = 0, in_order_s_ = 0;
    std::atomic<unsigned> held_dropped_{0};
    void set_in_order(bool on) {
        if (on == in_order_) return;
        std::lock_guard<std::mutex> lock(mutex_);
        in_order_ = on;
        held_.clear();
        printf("screen lock: %s\n", on ? "pictures near the deadline - shown in order, one a refresh"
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
    unsigned settle_events_logged_ = 0, reacquire_logged_ = 0,
             prior_released_logged_ = 0, acq_trap_logged_ = 0;
    // Commit Lead (HUD: DISPLAY > ADVANCED > Commit Lead): how long
    // before the vblank the commit goes, us (display/commit_lead.hpp) -
    // 2000 (today's lead, the default) or 1200. Atomic: set_commit_lead_us
    // (menu thread) writes it, the commit loop's deadline and the lock's
    // slack samples (screen thread) read it, so a toggle applies live:
    // the next deadline and the next slack second use the new lead, and
    // the lock re-centres the phase on it. No fresh-lock re-apply is
    // needed (unlike Fast Settle): the lead lives here, not in the lock.
    std::atomic<uint64_t> commit_lead_us_{display::kCommitLeadDefaultUs};
    std::atomic<bool> clock_lock_on_{false};
    double refresh_us_ = 0;
    uint64_t lock_next_us_ = 0, lock_log_us_ = 0, lock_saved_us_ = 0, prev_vblank_us_ = 0;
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
        clock_lock_.set_estimator(display::ClockLock::Estimator::Current); // run83 one owner
        // Likewise the HUD slack target: a fresh lock reverts to the 7 ms
        // default, so re-apply the remembered one (whole-picture only --
        // while racing the lock runs at beam_slack_us).
        if (!racing) clock_lock_.set_target_us(slack_target_us_.load());
        // Likewise the Slack Floor walk: a fresh lock's beam target is
        // the 4 ms base, so a level below it would desync and never
        // re-descend. Restart the walk at the base (display/
        // slack_floor.hpp); a loosened level is left as it always was.
        slack_floor_.fresh_start();
        clock_lock_on_ = true;
        ramp_from_ = ramp_to_ = ppm;
        ramp_start_us_ = 0;
        write_trim(ppm);
        printf("screen lock: pixel clock trim %+.1f ppm at start (%s)\n", ppm,
               have_saved ? "saved, validated" : "baseline -210/60, none saved");
    }
    // A second with no judgement (too few pictures, or not 1:1 - the
    // 720p90 mode, a link drop): camera lock cannot hold a grid it
    // cannot judge. Three in a row withdraws the grid and resumes the
    // panel lock; it re-engages (fresh anchor) when 1:1 pictures
    // return, the setting still on. Run thread only.
    void cam_lock_bad_second() {
        if (!cam_sender_.engaged()) { cam_bad_s_ = 0; return; }
        if (++cam_bad_s_ < 3) return;
        cam_bad_s_ = 0;
        cam_sender_.disengage();
        if (cam_lock_send_) {
            const auto off = display::CamLockSender::disable_grid();
            cam_lock_send_(off.enable, off.period_q8, off.anchor_low);
        }
        cam_lock_resume_.store(true);
        printf("screen lock: camera lock disengaged (no 1:1 pictures) - panel lock resumes\n");
    }
    // After each flip: the refresh from the vblanks; once a second the lock.
    void clock_lock_tick(uint64_t vblank_us) {
        if (prev_vblank_us_ && vblank_us > prev_vblank_us_) {
            const double d = double(vblank_us - prev_vblank_us_);
            const double k = std::round(d / double(frame_us_));
            if (k >= 2 && k <= 3 && video_active_) ++lock_missed_vblanks_;
            if (k >= 1 && k <= 3) {
                const double sample = d / k;
                refresh_us_ = refresh_us_ ? refresh_us_ + 0.02 * (sample - refresh_us_) : sample;
            }
        }
        prev_vblank_us_ = vblank_us;
        const uint64_t now = clock_us();
        if (clock_lock_on_) write_trim(ramp_now(now));
        if (!clock_lock_on_ || now < lock_next_us_ || !refresh_us_) return;
        lock_next_us_ = now + 1000000;
        // Test hook: beam racing without the saved setting (the file's
        // contents, 0/1/2, win while it exists; remove it to go back to the
        // setting). Read here, before the returns below, so it works with
        // too few ready samples to judge by yet, and before the
        // screenlock-off check, so racing can be tried with the trim held
        // where it is.
        if (FILE *f = std::fopen("/tmp/kestrel-beamrace", "r")) {
            int v = 0;
            if (std::fscanf(f, "%d", &v) == 1) set_beam_race_mode(v);
            std::fclose(f);
        }
        // Another air unit (told at link-up, before its pictures): the lock
        // aims at its own camera rate, slewing there (a step would be a PCR
        // re-lock, seen as a black screen: six of six on the SteadyDigital).
        std::string source;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            source = pending_source_;
        }
        if (!source.empty() && source != source_) {
            source_ = source;
            pacing_.discontinuity();  // another air unit: new measurement session
            duty_.reset();
            span_ewma_us_.store(-1);
            span_last_us_.store(0);
            { std::lock_guard<std::mutex> lock(span_dist_mu_); span_dist_.reset(); }
            cam_reanchor_ = true;  // another air unit: its pts are another clock
            slack_p01_samples_.clear();  // another air unit's spread
            const auto it = saved_rates_.find(source_);
            if (it != saved_rates_.end()) {
                const double ppm = it->second / 1000.0;
                clock_lock_.expect_rate(ppm);
                printf("screen lock: air unit %s, camera %+.1f ppm (saved), trim %+.1f ppm going there\n",
                       source_.c_str(), ppm, clock_lock_.trim_ppm());
            } else {
                clock_lock_.reset();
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
        if (ready.size() < 30) { degrade_torn_ = degrade_torn_all_ = degrade_refused_ = 0; set_in_order(false); cam_lock_bad_second(); return; }
        const double interval = double(ready.back() - ready.front()) / double(ready.size() - 1);
        if (std::fabs(interval / refresh_us_ - 1) > 0.03) { degrade_torn_ = degrade_torn_all_ = degrade_refused_ = 0; set_in_order(false); cam_lock_bad_second(); return; }
        cam_bad_s_ = 0;
        // A judged second: pictures are flowing 1:1. A mode change
        // since the last one lands here (grace from now, pictures
        // flowing, not from the toggle), and a judged gap means
        // link-up - the settle inhibit anchors here (run 32,
        // display/span_target.hpp point 4), because the old
        // mode-set grace had expired long before a cold link
        // settled and trips clustered in the transient.
        if (degrade_mode_changed_.exchange(false)) degrade_.mode_changed(now);
        if (degrade_.note_judged(now) && beam_race_)
            printf("display: degraded settle inhibit 10 s from link-up (tear fallback %s) - severe tears counted, no degraded trip while the phase settles\n",
                   tear_fallback_.load() ? "on" : "off");
        const double P = refresh_us_, V = double(vblank_us);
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
        // Advance the qualification baselines every judged second,
        // whichever loop owns the phase: the LSQ shadow fit must
        // keep feeding while Camera Lock holds (its settle log is
        // the comparison), not starve on a stale replaced delta.
        lock_replaced_prev_ = replaced_now_q;
        lock_prev_degraded_ = beam_degraded_.load();
        lock_prev_racing_ = racing_live();
        // LSQ-4S fit (shadow in CURRENT mode): this second's
        // per-picture camera timestamps. Pairs and ready are
        // pushed together in queue_frame.
        // A pipeline config toggle since the last tick (run 39)
        // steps the delay the fit assumes constant: reset both
        // fits and do not feed this second - its samples
        // straddle the toggle, so neither side is a clean
        // population. The fit re-forms from the next second;
        // valid ~1.5 s after that, inside the 5 s starvation
        // fallback. Unknown steps (Race rung, bitrate) are the
        // estimator's residual step detector's job.
        if (const int cfgmask = lsq_config_pending_.exchange(0)) {
            const int cfg = __builtin_ctz(unsigned(cfgmask)) + 1;
            clock_lock_.lsq_config_reset();
            // Run 82: a pipeline toggle steps span/phase geometry,
            // not just the LSQ fit. Clear every population that
            // straddles it - span distribution (AUTO pricing),
            // slack p01 window, CURRENT median history - and
            // re-acquire SCHED, or the old geometry's state holds
            // the new one at the wrong phase indefinitely (MILD
            // switch flown: span 15.5 ms, slack 11 ms vs 6.26
            // target, presented 2x 73, no recovery on switch-back).
            clock_lock_.note_config_change();
            { std::lock_guard<std::mutex> lock(span_dist_mu_);
              span_dist_.reset(); }
            span_ewma_us_.store(-1);
            slack_p01_samples_.clear();
            if (phase_auto_ctl_.enabled())
                phase_auto_ctl_.note_disturbance(double(now) / 1e6);
            static const char* const kCfgNames[] = {
                "?", "video mode", "codec clock", "strips", "early strip",
                "bitrate share", "rdo skip", "strip shape", "loop filter",
                "strip geom", "search prune", "strip overlap", "chroma qp"};
            printf("screen lock: LSQ config reset (%s%s) - fit re-forms from post-toggle pictures, config resets %u\n",
                   kCfgNames[cfg >= 1 && cfg <= 12 ? cfg : 0],
                   (cfgmask & (cfgmask - 1)) ? "+more" : "",
                   clock_lock_.lsq_fit().config_resets);
            shadow_pi_.note_config_reset();  // straddle second: shadow population clears too
            clock_skew_.reset();  // pipeline delay floor steps on a toggle; air stamps do not
            if (pairs.size() == ready.size()) {
                clock_lock_.feed_pictures(pairs, false, event_tag_q);
                for (const auto& pr : pairs) air_lsq_.feed(pr.first);
            }
            else
                ++lsq_pairs_mismatch_;
        } else if (pairs.size() == ready.size()) {
            clock_lock_.feed_pictures(pairs, qualified_q, event_tag_q);
            shadow_pi_.feed_pairs(pairs, qualified_q, event_tag_q);
            // Run 86 decomposition feed: air stamps always (they
            // are camera truth whatever the ready event is); skew
            // pairs only qualified, and its floor population
            // resets when the ready event changes.
            for (const auto& pr : pairs) air_lsq_.feed(pr.first);
            if (event_tag_q != skew_event_tag_) {
                clock_skew_.reset();
                skew_event_tag_ = event_tag_q;
            }
            if (qualified_q)
                for (const auto& pr : pairs)
                    clock_skew_.feed(pr.first, pr.second);
        } else
            ++lsq_pairs_mismatch_;
        // LSQ starvation watchdog (see member comment): judged
        // seconds with no valid-and-fresh fit, whatever n says.
        if (estimator_mode_.load() == 1) {
            if (!clock_lock_.lsq_valid_at(now)) {
                if (++lsq_starved_s_ > 5 && !lsq_fallback_) {
                    lsq_fallback_ = true;
                    clock_lock_.set_estimator(display::ClockLock::Estimator::Current);
                    printf("screen lock: LSQ STARVED - fit not valid/fresh for %u judged s (n %u, newest age %.1f s, epoch resets %u, zero-cap %u, unqualified %u, event resets %u, pairs mismatch %u, rejected zero/dcap/dready/resid %u/%u/%u/%u) - CURRENT estimator actuating until the fit forms\n",
                           lsq_starved_s_, clock_lock_.lsq_fit().n,
                           clock_lock_.lsq_fit().last_ready_us &&
                                   now >= clock_lock_.lsq_fit().last_ready_us
                               ? double(now - clock_lock_.lsq_fit().last_ready_us) / 1e6
                               : -1.0,
                           clock_lock_.lsq_fit().epoch_resets,
                           clock_lock_.lsq_zero_cap(),
                           clock_lock_.lsq_unqualified(), clock_lock_.lsq_event_resets(),
                           lsq_pairs_mismatch_, clock_lock_.lsq_fit().rej_zero,
                           clock_lock_.lsq_fit().rej_dcap, clock_lock_.lsq_fit().rej_dready,
                           clock_lock_.lsq_fit().rej_residual);
                }
            } else {
                lsq_starved_s_ = 0;
                if (lsq_fallback_) {
                    lsq_fallback_ = false;
                    clock_lock_.set_estimator(display::ClockLock::Estimator::Lsq4);
                    printf("screen lock: LSQ fit valid again (n %u) - LSQ-4S actuating\n",
                           clock_lock_.lsq_fit().n);
                }
            }
        } else {
            lsq_starved_s_ = 0;
            lsq_fallback_ = false;
        }
        if (clock_lock_.lsq_fit().settled && !lsq_settled_logged_) {
            lsq_settled_logged_ = true;
            printf("screen lock: lsq-4s settled in %.1f s (n %u, span %.1f s, rms %.0f us, rate %+.1f ppm, sigma %.0f ppm, rejected %u)\n",
                   clock_lock_.lsq_fit().settle_s, clock_lock_.lsq_fit().n,
                   clock_lock_.lsq_fit().span_s, clock_lock_.lsq_fit().rms_us,
                   clock_lock_.lsq_fit().rate_ppm,
                   clock_lock_.lsq_fit().sigma_ppm,
                   clock_lock_.lsq_fit().rejected);
        } else if (!clock_lock_.lsq_fit().settled) {
            lsq_settled_logged_ = false;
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
        const uint64_t lead_us = commit_lead_us_.load();
        for (const uint64_t r : ready) {
            // The first deadline (a vblank less the lead) not before r.
            const double slack = display::commit_slack_us(r, V, P, lead_us);
            slacks.push_back(slack);
            lock_slacks_.push_back(slack);
        }
        std::vector<double> sorted = slacks;
        std::nth_element(sorted.begin(), sorted.begin() + sorted.size() / 2, sorted.end());
        const double median = sorted[sorted.size() / 2];
        // Run 84 shadow: this second's slack tail (sorted copy,
        // log/PI-shadow only - the median above is unchanged).
        std::vector<double> slack_sorted = slacks;
        std::sort(slack_sorted.begin(), slack_sorted.end());
        const auto slack_at = [&](double q) {
            return slack_sorted[size_t(q * double(slack_sorted.size() - 1))];
        };
        const double slack_p05_1s = slack_at(0.05);
        const double slack_p10_1s = slack_at(0.10);
        // LSQ-4S phase: fitted slack of the newest picture, and
        // fitted-minus-median delta (run 39, wrapped): computed
        // every judged second whichever loop owns the phase, so
        // the log field is never stale; the panel branch passes
        // fitted_slack to the lock, whose drift and off-target
        // watchdog judge it in Lsq4 mode.
        double fitted_slack = -1;
        if (clock_lock_.lsq_valid_at(now) &&
            clock_lock_.lsq_fit().last_cap_us > 0) {
            const double pred = clock_lock_.lsq_predicted_ready_us(
                clock_lock_.lsq_fit().last_cap_us);
            if (pred > 0) {
                fitted_slack = display::commit_slack_us(
                    uint64_t(pred), V, P, lead_us);
                double delta = fitted_slack - median;
                while (delta > P / 2) delta -= P;
                while (delta < -P / 2) delta += P;
                fitted_median_delta_us_ = delta;
                // Run 72: clamp the fitted phase's authority
                // over the median to +-600 us. Flight fitmed
                // swung -547..+425 us window to window (rms
                // 1.6 ms, step re-forms); the median is the
                // robust phase CURRENT proved, the fit may
                // denoise it, not replace it wholesale. The
                // raw delta still logs above, so the clamp's
                // bite is measured, not hidden.
                if (delta > 600 || delta < -600) {
                    fitted_slack = median +
                        std::clamp(delta, -600.0, 600.0);
                    while (fitted_slack < 0) fitted_slack += P;
                    while (fitted_slack >= P) fitted_slack -= P;
                }
            }
        }
        // Late: ready past the deadline the slack's median aims at.
        unsigned near = 0;
        for (const double x : slacks) {
            if (std::fabs(x - median) > P / 2) { ++lock_late_; ++beam_slack_late_; }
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
        // Adaptive beam slack (this body runs once a second; the walk
        // is display/slack_floor.hpp). Up fast on any late flip - straight
        // to 6 ms from any level - down slow after net clean seconds:
        // 60 for 6 -> 4 ms as always, and below 4 ms only as far as the
        // Slack Floor setting permits, gated by the recent p01, the
        // median holding the level, and zero torn/refused pressure. At
        // the default 4.0 ms floor this is the old two-level walk
        // exactly. degrade_torn_/degrade_refused_ here are this second's
        // counts (they reset at the end of the tick, after the degraded
        // check that also reads them); reading them consumes nothing.
        if (beam_race_ && !beam_degraded_.load()) {
            // The p01 gate's window: this second's racing samples join
            // the last ~10 s. A gap (link down, no judgement seconds)
            // or a Commit Lead toggle starts it over, so the gate
            // never judges a stale or mixed-deadline distribution.
            if (slack_p01_clear_.exchange(false) || now - slack_p01_last_us_ > 2500000)
                slack_p01_samples_.clear();
            slack_p01_last_us_ = now;
            for (const double x : slacks) slack_p01_samples_.push_back(x);
            while (slack_p01_samples_.size() > 600) slack_p01_samples_.pop_front();
            // At least ~4 s of samples before the p01 means anything;
            // the clean count (15+ s) normally refills it long before a
            // step is judged.
            const double p01_us = slack_p01_samples_.size() >= 240
                ? display::slack_percentile_us(
                      std::vector<double>(slack_p01_samples_.begin(), slack_p01_samples_.end()),
                      0.01)
                : -1;
            if (const double pending = slack_raise_pending_us_.exchange(0))
                slack_floor_.raise_to(pending);
            display::SlackFloor::Tick tick;
            tick.late_flips = beam_slack_late_;
            tick.torn = degrade_torn_;  // severe tears only (span_target.hpp)
            tick.refused = degrade_refused_;
            tick.median_us = median;
            tick.p01_us = p01_us;
            tick.floor_us = eff_slack_floor_us();
            // Camera Lock acquiring: floor step-downs pause until it
            // settles (a step shifts the grid anchor); settled, steps
            // proceed and shift the anchor by the step.
            tick.pause_steps = cam_sender_.engaged() && !cam_sender_.settled();
            const auto event = slack_floor_.tick(tick);
            using Action = display::SlackFloor::Action;
            if (event.action == Action::Loosened) {
                clock_lock_.set_beam_target_us(event.to_us);
                if (event.from_us == display::kBeamSlackBaseUs)
                    printf("display: beam slack loosened to 6 ms (late flip)\n");
                else
                    printf("display: beam slack loosened to 6 ms (late flip, was %.1f ms)\n",
                           event.from_us / 1000.0);
            } else if (event.action == Action::SteppedDown) {
                clock_lock_.set_beam_target_us(event.to_us);
                if (event.from_us == display::kBeamSlackLooseUs)
                    printf("display: beam slack tightened to 4 ms (60 net clean seconds)\n");
                else
                    printf("display: beam slack stepped down to %.1f ms (was %.1f ms, %d net clean seconds, p01 %.0f us, predicted p01 %.0f us, floor %.1f ms)\n",
                           event.to_us / 1000.0, event.from_us / 1000.0, event.clean_s,
                           event.p01_us, event.predicted_p01_us, tick.floor_us / 1000.0);
            } else if (event.action == Action::Blocked) {
                // Once per reason per level attempt (the state machine
                // suppresses repeats): a walk that stays at 4 ms must
                // say whether the gate or the clean count held it.
                if (event.block == display::SlackFloor::Block::Median)
                    printf("display: beam slack step to %.1f ms blocked by median gate (median %.0f us, level %.0f us, %d net clean seconds)\n",
                           event.to_us / 1000.0, event.median_us, event.from_us, event.clean_s);
                else
                    printf("display: beam slack step to %.1f ms blocked by p01 gate (p01 %.0f us, predicted p01 %.0f us, need >= %.0f us, %d net clean seconds)\n",
                           event.to_us / 1000.0, event.p01_us, event.predicted_p01_us,
                           display::kSlackP01ClearUs, event.clean_s);
            }
            // Never leave the live target below the floor: the
            // setter raises it the moment the setting flips,
            // this covers a flip that raced this tick's own write. The
            // test hook below still wins while it exists.
            if (clock_lock_.beam_target_us() < tick.floor_us)
                clock_lock_.set_beam_target_us(slack_floor_.level_us());
        } else {
            // Degraded or racing off: the level survives (a degrade
            // leaves beam_slack_us untouched, and the whole-picture
            // target runs meanwhile), so keep it - clearing it here
            // would desync it from the live target and stick the beam
            // target after a restore or an off/on cycle. The clean
            // count restarts: it must be clean racing seconds. A raised
            // floor still lifts the level, so what resumes is never
            // below it. The p01 window clears: whole-
            // picture ready times are a different distribution.
            if (const double pending = slack_raise_pending_us_.exchange(0))
                slack_floor_.raise_to(pending);
            slack_floor_.suspended(eff_slack_floor_us());
            slack_p01_samples_.clear();
            if (clock_lock_.beam_target_us() < eff_slack_floor_us())
                clock_lock_.set_beam_target_us(slack_floor_.level_us());
        }
        // Span Target / Phase Target: the live beam target from
        // the walk's level (display/span_target.hpp). Span Target
        // raises it to the span-derived value in gated mode only
        // - ignored in TEAR front mode, where it worsened tearing
        // flown. Phase Target shifts it by the dial (-6..+8 ms,
        // clamped 0.5..14 ms) in TEAR front mode only. Both at
        // their defaults (off / 0) = the level exactly. Runs
        // after the walk so a loosening/step this second is the
        // level it shifts from; returning the dial to 0 returns
        // the target to the level at the next tick. A negative
        // dial sits below the walk's floor on purpose - the
        // min-level guard above resets to the level each tick
        // and this block re-applies the dial, so the live target
        // the lock and Camera Lock read is the dial's. Camera
        // Lock reads beam_target_us() below, so its anchor shifts
        // through the existing target-moved path (sign:
        // cam_lock.hpp).
        {
            double p95;
            { std::lock_guard<std::mutex> lock(span_dist_mu_); p95 = span_dist_.p95_us(); }
            const bool front = beam_tear_.load();
            const int phase_ms = phase_target_ms_.load();
            const bool auto_on = phase_auto_.load() && front;
            // Phase AUTO enable/disable lands here, on the run
            // thread, with the current span geometry. Enabling
            // starts from the span-derived Phase-0-equivalent
            // target, not wherever the manual dial was parked.
            if (auto_on && !phase_auto_ctl_.enabled()) {
                phase_auto_ctl_.enable(double(now) / 1e6, p95);
                phase_auto_applied_us_ = -1;
                printf("display: phase auto on - target %.1f ms from span p95 %.1f ms, margin regulator (span p95 + margin tail setpoint, slew-limited, frozen in ACQUIRE; manual dial %+d ms stored, ignored)\n",
                       phase_auto_ctl_.target_us() / 1000.0,
                       p95 >= 0 ? p95 / 1000.0 : -1.0, phase_ms);
            } else if (!auto_on && phase_auto_ctl_.enabled()) {
                phase_auto_ctl_.disable();
                phase_auto_applied_us_ = -1;
                printf("display: phase auto off - manual phase target %+d ms resumes\n",
                       phase_ms);
            }
            // 1 s emergency guard: this second's severe count alone
            // can raise the setpoint before the 5 s window judges.
            if (auto_on && phase_auto_ctl_.enabled()) {
                // Run 82: either estimator. Requiring CURRENT made
                // AUTO silently ineligible the moment Alex switched
                // to LSQ (log: ineligible every window, target
                // frozen 6.26 ms while tearing grew).
                const bool eligible = racing_live() &&
                                      !cam_sender_.engaged();
                const auto ev = phase_auto_ctl_.tick_second(
                    double(now) / 1e6, eligible, degrade_torn_);
                if (ev.action == display::PhaseAuto::Action::Adjust)
                    printf("screen lock: phase auto adjust %.2f -> %.2f ms (%s, severe %u in 1 s, desired %.2f ms)\n",
                           ev.from_us / 1000.0, ev.to_us / 1000.0,
                           display::phase_auto_reason_name(ev.reason),
                           degrade_torn_, ev.desired_us / 1000.0);
            }
            const double eff = auto_on && phase_auto_ctl_.enabled()
                ? phase_auto_ctl_.target_us()
                : display::effective_beam_target_us(
                      slack_floor_.level_us(), span_target_.load(), p95,
                      front, phase_ms);
            if (eff != clock_lock_.beam_target_us())
                clock_lock_.set_beam_target_us(eff);
            // AUTO steps are deliberate slew-limited setpoint steps:
            // ask SCHED to re-acquire rather than crawl at tracking
            // gain (the outer loop then freezes until TRACK).
            if (auto_on && eff != phase_auto_applied_us_) {
                if (phase_auto_applied_us_ >= 0)
                    clock_lock_.request_reacquire();
                phase_auto_applied_us_ = eff;
            }
            if (eff != span_target_applied_) {
                if (span_target_.load() || phase_ms != 0 || auto_on)
                    printf("display: beam target %.1f ms (span target %s, phase target %+d ms%s, phase auto %s, span p95 %.1f ms, walk level %.1f ms)\n",
                           eff / 1000.0,
                           span_target_.load() ? (front ? "ignored-front" : "on") : "off",
                           phase_ms,
                           auto_on ? " ignored-auto" : phase_ms == 0 ? " (today)" : front ? "" : " ignored-gated",
                           auto_on ? "on" : "off",
                           p95 >= 0 ? p95 / 1000.0 : -1.0,
                           slack_floor_.level_us() / 1000.0);
                span_target_applied_ = eff;
            }
        }
        beam_slack_late_ = 0;
        // The lock is held off by the test hook: no judgement this second
        // either (see above - the degrade counters reset with the return).
        if (access("/tmp/kestrel-screenlock-off", F_OK) == 0) { degrade_torn_ = degrade_torn_all_ = degrade_refused_ = 0; return; }
        // Test hook: another target slack.
        if (FILE *f = std::fopen("/tmp/kestrel-screenlock-target-us", "r")) {
            double us = 0;
            if (std::fscanf(f, "%lf", &us) == 1 && us >= 500 && us <= 14000) clock_lock_.set_target_us(us);
            std::fclose(f);
        }
        // Camera Lock: the camera held on a grid this screen sends
        // (display/cam_lock.hpp). While it holds, the panel trim is
        // frozen at its current (saved-rate) value - the ClockLock
        // does not run.
        // Interactions, audited: Fast Settle is the panel lock's
        // preset and simply does not run while frozen (it is the
        // fallback's settle); Slack Floor step-downs pause during
        // acquisition and shift the anchor once settled; loosening to
        // 6 ms shifts it too; degraded whole-picture timing and beam
        // racing toggles change the ready event, so they re-anchor
        // from a fresh median pair; Commit Lead shifts the anchor by
        // the slack's own shift; 540p60 is the same 60 Hz grid (its
        // readout change is in the ready distribution the anchor is
        // measured from); DVR records pts as they come and is
        // untouched. 720p90 never reaches here (the 1:1 gate above).
        const bool cam_want = cam_lock_.load() && !cam_lock_fallback_.load() &&
                              (bool)cam_lock_send_;
        if (!cam_want && cam_sender_.engaged()) {
            cam_sender_.disengage();
            const auto off = display::CamLockSender::disable_grid();
            cam_lock_send_(off.enable, off.period_q8, off.anchor_low);
            cam_lock_resume_.store(true);
            printf("screen lock: camera lock off - grid withdrawn, panel lock resumes\n");
        }
        if (cam_want) {
            // The target the grid holds: the beam target, or the
            // whole-picture target while degraded (whole pictures are
            // the ready event then, at their own slack).
            const double cam_target = beam_degraded_.load()
                                          ? slack_target_us_.load()
                                          : clock_lock_.beam_target_us();
            const bool cam_event = racing_live();
            auto send_grid = [&]() {
                const auto g = cam_sender_.grid();
                cam_lock_send_(g.enable, g.period_q8, g.anchor_low);
            };
            if (!cam_sender_.engaged() || cam_reanchor_ || cam_event != cam_event_racing_) {
                // Engage / re-anchor from the median pair: the picture
                // whose slack was the median, its pts paired in
                // queue_frame. Pairs and ready are pushed together;
                // a size mismatch (the 1024 cap) falls back to the
                // median ready's pair by index.
                int64_t pts_median = 0;
                if (pairs.size() == ready.size() && !pairs.empty()) {
                    std::vector<std::pair<double, uint64_t>> by_slack;
                    by_slack.reserve(pairs.size());
                    for (size_t i = 0; i < pairs.size(); ++i)
                        by_slack.push_back({slacks[i], pairs[i].first});
                    std::nth_element(by_slack.begin(),
                                     by_slack.begin() + by_slack.size() / 2,
                                     by_slack.end());
                    pts_median = int64_t(by_slack[by_slack.size() / 2].second);
                }
                // LSQ-4S: anchor from the fitted line (newest
                // capture stamp, its predicted slack) instead of
                // one second's median pair - phase from the fit.
                double anchor_slack = median;
                if (estimator_mode_.load() == 1 && clock_lock_.lsq_valid_at(now) &&
                    clock_lock_.lsq_fit().last_cap_us > 0) {
                    pts_median = clock_lock_.lsq_fit().last_cap_us;
                    const double pred = clock_lock_.lsq_predicted_ready_us(pts_median);
                    if (pred > 0)
                        anchor_slack = display::commit_slack_us(
                            uint64_t(pred), V, P, lead_us);
                }
                if (pts_median > 0) {
                    const bool reanchor = cam_sender_.engaged();
                    cam_sender_.engage(now, pts_median, anchor_slack, cam_target, P,
                                       !reanchor);
                    cam_target_us_ = cam_target;
                    cam_lead_us_ = lead_us;
                    cam_event_racing_ = cam_event;
                    cam_reanchor_ = false;
                    send_grid();
                    // Anchor offset logged per engage: repeated
                    // engages are how a constant calibration
                    // offset would prove itself (run 75 audit).
                    printf("screen lock: camera lock %s (target %.0f us, period %.2f us, median slack %.0f us, anchor offset %+.0f us)\n",
                           reanchor ? "re-anchored" : "engaged", cam_target, P, median,
                           anchor_slack - cam_target);
                }
            } else if (cam_target != cam_target_us_ || lead_us != cam_lead_us_) {
                // Target moved (floor step, loosening, degraded target,
                // Phase Target, Commit Lead): shift the anchor by
                // cam_lock_anchor_shift_us - a target raise captures
                // EARLIER (negative anchor delta), a lead drop
                // captures later by the lead delta. The target term's
                // sign was inverted here until run 25 (cam_lock.hpp).
                const double delta = display::cam_lock_anchor_shift_us(
                    cam_target, cam_target_us_,
                    double(cam_lead_us_), double(lead_us));
                cam_sender_.shift(now, delta, cam_target, P);
                cam_target_us_ = cam_target;
                cam_lead_us_ = lead_us;
                send_grid();
                printf("screen lock: camera lock anchor shifted %+.0f us (target %.0f us)\n",
                       delta, cam_target);
            } else {
                const bool was_settled = cam_sender_.settled();
                const auto action = cam_sender_.tick(now, median);
                if (!was_settled && cam_sender_.settled())
                    printf("screen lock: camera lock settled in %.1f s (median slack %.0f us, target %.0f us)\n",
                           cam_sender_.settle_s(), median, cam_target_us_);
                if (action == display::CamLockSender::Action::Send) {
                    send_grid();  // the same grid, never recomputed
                } else if (action == display::CamLockSender::Action::Reanchor) {
                    // Settled then lost once: the anchor may date
                    // from a transient median. Re-anchor from the
                    // next second's steady median pair; a second
                    // loss falls back (run 75 audit).
                    cam_reanchor_ = true;
                    printf("screen lock: camera lock settled then lost (median slack %.0f us, target %.0f us) - re-anchoring once from a fresh median\n",
                           median, cam_target_us_);
                } else if (action == display::CamLockSender::Action::Fallback) {
                    cam_lock_fallback_.store(true);
                    cam_lock_resume_.store(true);
                    const auto off = display::CamLockSender::disable_grid();
                    cam_lock_send_(off.enable, off.period_q8, off.anchor_low);
                    printf("screen lock: camera lock not holding (median slack %.0f us, target %.0f us, "
                           "%s) - grid withdrawn, panel lock resumes; "
                           "toggle Camera Lock off and on to try again\n",
                           median, cam_target_us_,
                           cam_sender_.lost_settle()
                               ? "settled then lost: median >1.5 ms off target for 5 s"
                               : "not in band in 15 s");
                }
            }
        }
        const bool cam = cam_sender_.engaged();
        double ppm;
        if (cam) {
            // Panel trim frozen at the saved rate; the camera holds
            // the phase. Nothing is saved as the camera's rate.
            ppm = clock_lock_.trim_ppm();
        } else {
            if (cam_lock_resume_.exchange(false)) {
                // SCHED: resume on the estimated base as prior;
                // other cells reset exactly as today.
                if (settle_mode_.load() == 2 && clock_lock_.estimated())
                    clock_lock_.resume_preserve_base();
                else clock_lock_.reset();
            }
            // Sample qualification (phase-reliability design 2.3):
            // no transition seconds (degraded/racing changed), no
            // replaced-heavy seconds (median describes pictures
            // never shown), tag the ready event so strip-0 and
            // whole-picture samples never mix in one fit.
            lock_replaced_prev_ = replaced_now_q;
            lock_prev_degraded_ = beam_degraded_.load();
            lock_prev_racing_ = racing_live();
            const unsigned diverged_before = clock_lock_.diverged();
            // fitted_slack computed above with the median (run 39).
            // Off-target watchdog suppression (run 34): Phase
            // Target != 0 deliberately parks slack off the walk
            // target, and Camera Lock acquiring means this loop
            // is not the one moving phase - neither is estimator
            // divergence. Clamp watchdog stays armed either way.
            const bool suppress_off_target =
                phase_target_ms_.load() != 0 || phase_auto_.load() ||
                (cam_want && !cam_sender_.settled());
            ppm = clock_lock_.update(double(now) / 1e6, median, P,
                                     qualified_q, event_tag_q, fitted_slack,
                                     suppress_off_target);
            if (clock_lock_.diverged() != diverged_before)
                printf("screen lock: ESTIMATOR DIVERGED - %s watchdog reset to trim %+.1f ppm "
                       "(median slack %.0f us, fitmed %+.0f us, target %.0f us, err %+.0f us, drift %+.0f ppm, "
                       "%u s past %.0f s deadline, phase-target %+d ms, camlock %s); "
                       "rate re-forms from qualified seconds\n",
                       clock_lock_.last_watchdog() ==
                               display::ClockLock::Watchdog::Clamp
                           ? "clamp"
                           : "off-target",
                       clock_lock_.trim_ppm(), median, fitted_median_delta_us_,
                       clock_lock_.target_us(),
                       clock_lock_.last_watchdog_err_us(),
                       clock_lock_.last_watchdog_drift_ppm(),
                       clock_lock_.last_watchdog_count_s(),
                       clock_lock_.last_watchdog_deadline_s(),
                       phase_target_ms_.load(),
                       cam_sender_.engaged()
                           ? (cam_sender_.settled() ? "settled" : "acquiring")
                           : "off");
            ramp_trim(ppm, now);
            {  // Run 84 PI shadow tick (log-only): same caps as the
               // live mode, base feedforward, median + slack-p10
               // error channels. Reads copies; writes nothing back.
                display::ShadowPi::Tick st;
                st.t_s = double(now) / 1e6;
                st.qualified = qualified_q;
                st.escaping = median < P * 0.15 || median > P * 0.85;
                st.err_med_us = clock_lock_.target_us() - median;
                st.err_tail_us = clock_lock_.target_us() - slack_p10_1s;
                st.ff_from_base = clock_lock_.estimated();
                st.ff_ppm = st.ff_from_base
                    ? clock_lock_.base_ppm()
                    : ppm - clock_lock_.drift_ppm();
                st.actual_trim_ppm = ppm;
                st.actual_base_ppm = clock_lock_.base_ppm();
                st.actual_drift_ppm = clock_lock_.drift_ppm();
                if (settle_mode_.load() == 2 && !clock_lock_.settle_track()) {
                    st.drift_cap = 400; st.room_slew = 40;
                    st.slew_coarse = 40; st.slew_fine = 2;
                } else if (settle_mode_.load() == 1) {
                    st.drift_cap = 500; st.room_slew = 40;
                    st.slew_coarse = 40; st.slew_fine = 2;
                }  // else Standard caps (struct defaults 200/4/4/1)
                shadow_pi_.tick_second(st);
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
                printf("screen lock: settle re-ACQUIRE #%u (median slack %.0f us, target %.0f us)\n",
                       reacquire_logged_, median, clock_lock_.target_us());
            }
            if (clock_lock_.acq_trap_count() != acq_trap_logged_) {
                acq_trap_logged_ = clock_lock_.acq_trap_count();
                printf("screen lock: settle ACQUIRE trap #%u (median slack %.0f us, target %.0f us, base %+.1f ppm, trim %+.1f ppm) - %s\n",
                       acq_trap_logged_, median, clock_lock_.target_us(),
                       clock_lock_.base_ppm(), clock_lock_.trim_ppm(),
                       acq_trap_logged_ == 1
                           ? "prior released, base reseeded from LSQ shadow, ACQUIRE restarts"
                           : "giving up acquisition to Standard tracking");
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
            const double shown_target_us = cam ? cam_target_us_
                                               : clock_lock_.target_us();
            const auto at = [&](double q) { return lock_slacks_[size_t(q * double(lock_slacks_.size() - 1))]; };
            char cam_state[64];
            if (!cam_lock_.load()) std::snprintf(cam_state, sizeof(cam_state), "off");
            else if (cam_lock_fallback_.load()) std::snprintf(cam_state, sizeof(cam_state), "FALLBACK");
            else if (!cam_lock_send_) std::snprintf(cam_state, sizeof(cam_state), "on, no sender");
            else if (cam_sender_.engaged())
                std::snprintf(cam_state, sizeof(cam_state), "%s target %.0f us",
                              cam_sender_.settled() ? "settled" : "acquiring", cam_target_us_);
            else std::snprintf(cam_state, sizeof(cam_state), "on, waiting for pictures");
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
            double margin_p50 = -1, margin_min = -1, margin_p10 = 1e18, margin_p05 = 1e18,
                   r0_commit_mean = -1, commit_flip_mean = -1;
            if (!pic_margin_us_.empty()) {
                std::vector<double> m = pic_margin_us_;
                std::sort(m.begin(), m.end());
                margin_p50 = m[m.size() / 2];
                margin_min = m.front();
                // Margin tail for the Phase AUTO regulator: p10,
                // deep enough to price tearing headroom, shallow
                // enough to not be one resend outlier (min is).
                margin_p10 = m[size_t(0.10 * double(m.size() - 1))];
                margin_p05 = m[size_t(0.05 * double(m.size() - 1))];  // run 84 shadow tail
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
            // Phase AUTO 5 s regulator window (run 77): span p95 +
            // margin p10 price the desired setpoint; severe/repeat
            // only guard the lowering direction. Steps apply at
            // the next tick's beam-target block; the event line is
            // the audit trail. Settled means SCHED TRACK on
            // CURRENT - the outer loop freezes in ACQUIRE.
            char phase_auto_state[128];
            if (!phase_auto_.load()) {
                std::snprintf(phase_auto_state, sizeof(phase_auto_state),
                              "manual");
            } else if (!phase_auto_ctl_.enabled()) {
                std::snprintf(phase_auto_state, sizeof(phase_auto_state),
                              "on-ineligible");
            } else {
                double span_p95;
                { std::lock_guard<std::mutex> lock(span_dist_mu_);
                  span_p95 = span_dist_.p95_us(); }
                display::PhaseAuto::Observation o;
                o.eligible = beam_tear_.load() && racing_live() &&
                             !cam_sender_.engaged();
                // Settled = inner loop holding, whichever it is:
                // SCHED TRACK on CURRENT, or a settled LSQ fit.
                o.settled = settle_mode_.load() == 2 && clock_lock_.settle_track(); // run83 SCHED TRACK only
                o.span_p95_us = span_p95;
                o.margin_tail_us = margin_p10;
                o.slack_error_us = at(0.5) - shown_target_us;
                o.severe = severe_win_;
                o.pictures = unsigned(pic_margin_us_.size());
                o.presented_total = presented_win.one + presented_win.two +
                                    presented_win.many + presented_win.burst;
                o.presented_repeat = presented_win.two + presented_win.many;
                const auto ev = phase_auto_ctl_.tick(double(now) / 1e6, o);
                if (ev.action == display::PhaseAuto::Action::Adjust)
                    printf("screen lock: phase auto adjust %.2f -> %.2f ms (%s, desired %.2f ms, span-ema %.1f ms, margin-tail-ema %.0f us, severe %u, repeat %u/%u)\n",
                           ev.from_us / 1000.0, ev.to_us / 1000.0,
                           display::phase_auto_reason_name(ev.reason),
                           ev.desired_us / 1000.0,
                           ev.span_ema_us >= 0 ? ev.span_ema_us / 1000.0 : -1.0,
                           ev.margin_tail_ema_us > 1e17 ? -1.0
                                                         : ev.margin_tail_ema_us,
                           severe_win_, o.presented_repeat,
                           o.presented_total);
                std::snprintf(phase_auto_state, sizeof(phase_auto_state),
                              "on target %.2f desired %.2f span-ema %.1f tail-ema %.0f %s",
                              phase_auto_ctl_.target_us() / 1000.0,
                              phase_auto_ctl_.desired_us() / 1000.0,
                              phase_auto_ctl_.span_ema_us() >= 0
                                  ? phase_auto_ctl_.span_ema_us() / 1000.0 : -1.0,
                              phase_auto_ctl_.margin_tail_ema_us() > 1e17
                                  ? -1.0 : phase_auto_ctl_.margin_tail_ema_us(),
                              display::phase_auto_reason_name(
                                  phase_auto_ctl_.last_reason()));
            }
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
                if(phase_auto_.load()) {
                    st = std::string("AUTO ")+phase_auto_state;
                    if(!beam_tear_.load()) st="AUTO BLOCKED not-tear";
                    else if(!racing_live()) st="AUTO BLOCKED not-racing";
                    else if(settle_mode_.load()!=2) st="AUTO BLOCKED needs SCHED";
                    else if(!clock_lock_.settle_track()) st="AUTO BLOCKED sched-acquire";
                }
                if(banding_.on) st += (st.empty()?"":" ")+std::string("BANDING ")+bb;
                std::lock_guard<std::mutex> lk(phase_status_mu_); phase_status_=st;
            }
            printf("screen lock: slack min %.0f p01 %.0f p05 %.0f p50 %.0f p95 %.0f us (target %.0f), trim %+.1f ppm, camera %+.1f ppm%s, refresh %.2f us, off-median %u, late flips %u, replaced whole %u early-next %u early-whole %u, in order %us (held dropped %u), beam %s shown %llu adopted %llu late %llu refused %llu, latency %.0f ms (excl scanout), genlock off, n3 off, camlock %s, pacing n %u int p50 %.0f p95 %.0f sd %.0f us late %u burst %u gaps %u, span %.1f ms, degraded duty %.1f%% (%llu/%llu s, %u trips), presented 1x %u 2x %u 3x+ %u burst %u, pic margin p50 %.0f min %.0f us n %u, r0->commit %.0f commit->flip %.0f us, torn-all %u severe %u, span p95 %.1f ms span-target %s phase-target %+d ms%s, drift %+.0f ppm clamp fit/base/cap %u/%u/%u, r0 queue mean %.0f max %.0f us, estimator %s lsq n %u span %.1f s rms %.0f us rate %+.1f ppm sigma %.0f ppm %s settle %.1f s rejected %u rej zero/dcap/dready/resid %u/%u/%u/%u feed zero-cap %u unqual %u evreset %u epoch %u mismatch %u fitmed %+.0f us stepstat %+.0f us mad %.0f gate %.0f us cfgreset %u stepreset %u wdreset %u rategated %u evcarry %u prior %+.0f priors %u settle-duty %.0f%% (%u/%u) evvalid %d evsettle %d, vblank age %.0f ms row %.2f us, tear-fallback %s inhibit %.0f s osd-overlay %s, settle %s acq %u last-acq %d overshoot %.0f reacq %u prior %+.0f/%.0f%s lsq-shadow base %+.0f drift %+.0f dbase %+.0f ddrift %+.0f fitmed-ema %.0f, phase-auto %s banding %s\n",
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
                   span_target_.load() ? (beam_tear_.load() ? "ignored-front" : "on") : "off",
                   phase_target_ms_.load(),
                   phase_target_ms_.load() == 0 ? ""
                       : beam_tear_.load() ? "" : " ignored-gated",
                   clock_lock_.drift_ppm(), clock_lock_.fit_clamp_hits(),
                   clock_lock_.base_clamp_hits(), clock_lock_.drift_cap_hits(),
                   r0_queue_mean, r0_queue_max,
                   "current+lsq-shadow",
                   clock_lock_.lsq_fit().n, clock_lock_.lsq_fit().span_s,
                   clock_lock_.lsq_fit().rms_us, clock_lock_.lsq_fit().rate_ppm,
                   clock_lock_.lsq_fit().sigma_ppm,
                   clock_lock_.lsq_fit().settled ? "settled"
                       : !clock_lock_.lsq_fit().valid ? "forming"
                       : clock_lock_.lsq_rate_gate_open()
                             ? "acquiring-rate-open"
                             : "acquiring-rate-gated",
                   clock_lock_.lsq_fit().settle_s,
                   clock_lock_.lsq_fit().rejected,
                   clock_lock_.lsq_fit().rej_zero, clock_lock_.lsq_fit().rej_dcap,
                   clock_lock_.lsq_fit().rej_dready, clock_lock_.lsq_fit().rej_residual,
                   clock_lock_.lsq_zero_cap(), clock_lock_.lsq_unqualified(),
                   clock_lock_.lsq_event_resets(),
                   clock_lock_.lsq_fit().epoch_resets, lsq_pairs_mismatch_,
                   fitted_median_delta_us_,
                   clock_lock_.lsq_fit().step_stat_us,
                   clock_lock_.lsq_fit().mad_us,
                   clock_lock_.lsq_fit().gate_us,
                   clock_lock_.lsq_fit().config_resets,
                   clock_lock_.lsq_fit().step_resets,
                   clock_lock_.lsq_watchdog_resets(),
                   clock_lock_.lsq_rate_gated_s(),
                   // Event-tag carry + settle metrics (run 43):
                   // prior -999 when no carried rate is live,
                   // settle-duty -1% until first settle,
                   // evvalid/evsettle -1 until an event reset
                   // completes its re-form.
                   clock_lock_.lsq_event_carries(),
                   clock_lock_.lsq_prior_valid()
                       ? clock_lock_.lsq_prior_ppm() : -999.0,
                   clock_lock_.lsq_prior_s(),
                   clock_lock_.lsq_settled_duty_pct(),
                   clock_lock_.lsq_duty_settled_s(),
                   clock_lock_.lsq_duty_judged_s(),
                   clock_lock_.lsq_last_ev_valid_s(),
                   clock_lock_.lsq_last_ev_settle_s(),
                   last_vblank_us_ && now >= last_vblank_us_
                       ? double(now - last_vblank_us_) / 1000.0 : -1.0,
                   row_time_us_,
                   tear_fallback_.load() ? "on" : "off",
                   degrade_.inhibit_remaining_s(now),
                   // Run 69: the effective overlay state this
                   // second ran under (menu forces on).
                   osd_overlay_.load() ? "on" : "off",
                   // Run 73 settle fields, appended at the end
                   // so existing parsers/greps keep working:
                   // SCHED state/acquisition timer/overshoot/
                   // prior, and the LSQ shadow would-be
                   // actuation with deltas vs actual (log-only
                   // in CURRENT; judge rate agreement, the
                   // shadow is open-loop).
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
                   clock_lock_.lsq_shadow_base_ppm(),
                   clock_lock_.lsq_shadow_drift_ppm(),
                   clock_lock_.lsq_shadow_base_ppm() - clock_lock_.base_ppm(),
                   clock_lock_.lsq_shadow_drift_ppm() - clock_lock_.drift_ppm(),
                   clock_lock_.fitmed_ema_us(), phase_auto_state, banding_state_.c_str());
            {  // Run 84 shadow line (log-only, own line so existing
               // parsers are untouched): capture-tail rate/phase,
               // slack/margin/span tails + candidate setpoints,
               // PI would-be trim/drift vs actual. tdd/resendflag
               // are honestly unavailable at the display (TDD
               // retired/off; no per-picture resend flag reaches
               // here) - late2/late4 are the labelled proxy.
                const auto& tl = shadow_pi_.tail();
                const auto& pm = shadow_pi_.pi_med();
                const auto& pt = shadow_pi_.pi_tail();
                const auto& lt = shadow_pi_.last();
                double span_p50, span_p90, span_p95s, span_p99;
                { std::lock_guard<std::mutex> lk(span_dist_mu_);
                  span_p50 = span_dist_.percentile_us(0.50);
                  span_p90 = span_dist_.percentile_us(0.90);
                  span_p95s = span_dist_.p95_us();
                  span_p99 = span_dist_.percentile_us(0.99); }
                const double cand_span = display::span_derived_target_us(span_p95s);
                const double cand_margin = margin_p05 < 1e17
                    ? std::clamp(shown_target_us - margin_p05, 500.0, 14000.0) : -1;
                const double cand_slacktail = std::clamp(
                    2 * shown_target_us - at(0.05), 500.0, 14000.0);
                double tail_slack = -1, tail_delta = -99999;
                const bool tail_fresh = shadow_pi_.last_ready_us() &&
                    now >= shadow_pi_.last_ready_us() &&
                    now - shadow_pi_.last_ready_us() <= 2000000;
                const double tail_pred = tail_fresh
                    ? shadow_pi_.predicted_ready_tail_us(
                          shadow_pi_.last_cap_us()) : -1;
                if (tail_pred > 0) {
                    tail_slack = display::commit_slack_us(
                        uint64_t(tail_pred), V, P, lead_us);
                    tail_delta = tail_slack - at(0.5);
                    while (tail_delta > P / 2) tail_delta -= P;
                    while (tail_delta < -P / 2) tail_delta += P;
                }
                printf("screen lock shadow: cap-tail valid %d n %u span %.1f s rate-p10 %+.1f rate-p05 %+.1f rate-med %+.1f ppm dcap-med %.0f dcap-mad %.0f us resid-p05 %+.0f p50 %+.0f p90 %+.0f p99 %+.0f us late2 %.1f%% late4 %.1f%% tail-slack %.0f tail-delta %+.0f us tail-age %.1f s, slack5s p05 %.0f p10 %.0f p50 %.0f err-p05 %+.0f err-p10 %+.0f err-med %+.0f us slack1s-p05 %.0f, margin p05 %.0f p10 %.0f p50 %.0f min %.0f us n %u, span p50 %.1f p90 %.1f p95 %.1f p99 %.1f ms cand span %.0f margin %.0f slacktail %.0f us, pi-med err %+.0f p %+.1f i %+.1f drift %+.1f want %+.1f trim %+.1f dtrim %+.1f ddrift %+.1f sat %u slew %u aw %u iclamp %u, pi-tail err %+.0f p %+.1f i %+.1f drift %+.1f want %+.1f trim %+.1f dtrim %+.1f sat %u slew %u aw %u, ff %+.1f (%s) caps drift %.0f room-slew %.0f slew %.0f/%.0f actual trim %+.1f base %+.1f drift %+.1f, judged %u held %u gapreset %u evreset %u cfgreset %u epoch %u rej zero %u interval %u unqual %u, tdd off-retired resendflag na\n",
                       tl.valid ? 1 : 0, tl.n, tl.span_s,
                       tl.rate_p10_ppm, tl.rate_p05_ppm, tl.rate_med_ppm,
                       tl.dcap_med_us, tl.dcap_mad_us,
                       tl.resid_p05_us, tl.resid_p50_us, tl.resid_p90_us,
                       tl.resid_p99_us, tl.late2_pct, tl.late4_pct,
                       tail_slack, tail_delta,
                       shadow_pi_.last_ready_us() && now >= shadow_pi_.last_ready_us()
                           ? double(now - shadow_pi_.last_ready_us()) / 1e6 : -1.0,
                       at(0.05), at(0.10), at(0.5),
                       shown_target_us - at(0.05),
                       shown_target_us - at(0.10),
                       shown_target_us - at(0.5), slack_p05_1s,
                       margin_p05 > 1e17 ? -99999.0 : margin_p05,
                       margin_p10 > 1e17 ? -99999.0 : margin_p10,
                       margin_p50, margin_min,
                       unsigned(pic_margin_us_.size()),
                       span_p50 >= 0 ? span_p50 / 1000.0 : -1.0,
                       span_p90 >= 0 ? span_p90 / 1000.0 : -1.0,
                       span_p95s >= 0 ? span_p95s / 1000.0 : -1.0,
                       span_p99 >= 0 ? span_p99 / 1000.0 : -1.0,
                       cand_span, cand_margin, cand_slacktail,
                       pm.err_us, pm.p_ppm, pm.i_ppm, pm.drift_ppm,
                       pm.want_ppm, pm.trim_ppm,
                       pm.trim_ppm - lt.actual_trim_ppm,
                       pm.drift_ppm - lt.actual_drift_ppm,
                       pm.sat_s, pm.slew_s, pm.aw_s, pm.i_clamp_s,
                       pt.err_us, pt.p_ppm, pt.i_ppm, pt.drift_ppm,
                       pt.want_ppm, pt.trim_ppm,
                       pt.trim_ppm - lt.actual_trim_ppm,
                       pt.sat_s, pt.slew_s, pt.aw_s,
                       lt.ff_ppm, lt.ff_from_base ? "base" : "trim-drift",
                       lt.drift_cap, lt.room_slew, lt.slew_coarse,
                       lt.slew_fine, lt.actual_trim_ppm,
                       lt.actual_base_ppm, lt.actual_drift_ppm,
                       shadow_pi_.judged_s(), shadow_pi_.held_s(),
                       shadow_pi_.gap_resets(), shadow_pi_.event_resets(),
                       shadow_pi_.config_resets(),
                       shadow_pi_.epoch_resets(), shadow_pi_.rej_zero(),
                       shadow_pi_.rej_interval(), shadow_pi_.unqualified());
            }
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
                        ", worst s%d p05 %+.0f min %+.0f, pics %u invalid %u bnd %u beam %s",
                        worst, wp, strip_phase_.summary(worst).min,
                        strip_phase_.pictures, strip_phase_.invalid,
                        strip_phase_.boundary_pics, beam_state);
                else
                    at += std::snprintf(line + at, sizeof(line) - size_t(at),
                        ", worst na, pics %u invalid %u bnd %u beam %s",
                        strip_phase_.pictures, strip_phase_.invalid,
                        strip_phase_.boundary_pics, beam_state);
                printf("%s\n", line);
                strip_phase_.clear();
            }
            {  // Run 86 air-LSQ decomposition (shadow/log-only):
               // camera period/jitter from air stamps alone vs
               // 60 s air-to-goggle clock skew, separate lines of
               // evidence, neither actuates.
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
        // <= -8 ms, display/span_target.hpp): at 1080p span 10-11.6 ms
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
        // (span_target.hpp point 4): Tear Fallback OFF never trips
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
        if (!cam && clock_lock_.rate_trusted_for_save() && clock_lock_.updates() >= 120 &&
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
    // One commit a frame, commit_lead_us_ before the vblank, with the
    // newest picture and UI (display/commit_lead.hpp, where the lead's
    // values and the 0.8 ms cliff are defined).
    // Beam racing: the vblank a commit made now would land on, by the
    // cliff, not the lead: a commit that wakes late and goes out between
    // the cliff and the lead still lands on the coming vblank, at either
    // lead, and early_safe's boundary and the torn count judge it by
    // that vblank. Only the deadline below moves with the setting.
    uint64_t vblank_for(uint64_t now) const {
        return display::commit_vblank_for_us(last_vblank_us_, frame_us_, now);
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
        if (!row_time_us_ || !du->slices || du->slices->expected < 2 || du->slices->expected > 4) return false;
        const uint64_t eta = du->bottom_eta_us ? du->bottom_eta_us->load() : 0;
        if (!eta || eta == ~uint64_t(0)) return false;  // the rest not even fed yet: wait for the whole picture
        const uint32_t last_row = du->slices->s[du->slices->expected - 1].row;
        const uint64_t v = vblank_for(now);
        if (!v) return false;
        const uint64_t reach = display::beam_reach_us(v, last_row, du->height, uint32_t(height_), row_time_us_);
        if (!reach) return false;
        // Only a passed gate sets the boundary the adopt branch judges the
        // whole picture by: a refusal for this or another picture would
        // otherwise overwrite the showing picture's boundary and miscount
        // early_late_.
        if (int64_t(eta) + int64_t(kBeamMarginUs) < int64_t(reach)) {
            early_boundary_us_ = reach;
            early_vblank_us_ = v;
            early_boundary_valid_ = true;
            return true;
        }
        return false;
    }
    // When the next commit goes: the coming vblank less the commit lead.
    // 0 (now) without a vblank to go by.
    uint64_t ui_deadline(uint64_t now) const {
        return display::commit_deadline_us(last_vblank_us_, frame_us_, now,
                                           commit_lead_us_.load());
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
            row_time_us_ = vtotal ? double(frame_us_) / double(vtotal) : 0;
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
        if (frame->early && !racing_live()) return;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            const bool early = frame->early;
            if (latest_ && !latest_taken_ && !in_order_) {
                if (!latest_->early) ++lock_replaced_;
                else if (!early && frame->pts == latest_->pts) ++lock_replaced_early_whole_;
                else ++lock_replaced_early_next_;
            }
            // An early picture is never held: its whole picture follows in
            // milliseconds, and holding it would show the oldest instead of
            // the newest - the opposite of racing.
            if (in_order_ && !early) {
                held_.push_back(frame);
                while (held_.size() > 1) { held_.pop_front(); ++held_dropped_; }
            }
            const uint64_t frame_cap_air_us = frame->cap_air_us;   // before the move: frame is null after it
            // Span measurement only: an early picture's bottom ETA less
            // its strip-0 decode stamp is the strips' span EWMA the
            // beam gate races. Logged on the screen-lock line.
            if (early && frame->bottom_eta_us) {
                const uint64_t eta = frame->bottom_eta_us->load();
                if (eta != ~uint64_t(0) && eta > frame->dec_end_ts &&
                    eta - frame->dec_end_ts < 16667) {
                    const double sample = double(eta - frame->dec_end_ts);
                    const double cur = span_ewma_us_.load();
                    span_ewma_us_.store(cur >= 0 ? cur + 0.25 * (sample - cur) : sample);
                    span_last_us_.store(clock_us());
                    { std::lock_guard<std::mutex> lock(span_dist_mu_);
                      span_dist_.add(sample); }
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
        if (on == beam_race_ && tear == beam_tear_) return;
        beam_degraded_.store(false);
        degrade_mode_changed_.store(true);  // tick: grace + count reset
        beam_race_ = on;
        beam_tear_ = tear;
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
        clock_lock_.note_target_step(us - slack_target_us_.load());
        slack_target_us_.store(us);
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
    // Commit Lead: the next commit deadline and the next slack second
    // read the new lead from the atomic; waking the commit loop makes
    // even a wait already in progress re-aim at the new deadline (at
    // the short lead it waits the extra 0.8 ms and picks up whatever
    // came meanwhile; back at 2.0 ms it commits at once if the new
    // deadline has passed, still clear of the 0.8 ms cliff). The lock
    // then re-centres the phase over the following seconds - that
    // re-centring, not the commit itself, is the 0.8 ms.
    void set_commit_lead_us(int us) override {
        // Only 2000/1200 are valid (the change handler enforces it);
        // ignore anything else, so a hand-edited settings value cannot
        // run the commit at an unadvertised lead.
        if (!display::valid_commit_lead_us(uint64_t(us))) return;
        if (uint64_t(us) == commit_lead_us_.exchange(uint64_t(us))) return;
        // Slack samples before the toggle were measured to the other
        // deadline; the Slack Floor p01 window starts over.
        slack_p01_clear_.store(true);
        wake_.notify_all();
        printf("display: commit lead %.1f ms (margin above the 0.8 ms cliff %.1f ms)\n",
               us / 1000.0, (us - int(display::kCommitCliffUs)) / 1000.0);
    }
    // Slack Floor: the lowest level the adaptive walk may step to
    // (display/slack_floor.hpp). Raising the floor above the live beam
    // target raises the target at once - never leave it below the
    // user's floor - and the walk's level syncs at its next tick.
    // Lowering it drops nothing: it only permits future earned
    // step-downs. The beam target is written directly, not through
    // set_target_us: while degraded the ClockLock's racing flag is
    // off and that would write the whole-picture target instead.
    void set_slack_floor_us(int us) override {
        // Only 4000/3000/2500/2000 are valid (the change handler
        // enforces it); ignore anything else, so a hand-edited settings
        // value cannot run the walk at an unadvertised floor.
        if (!display::valid_slack_floor_us(double(us))) return;
        if (double(us) == slack_floor_us_.exchange(double(us))) return;
        const double beam = clock_lock_.beam_target_us();
        if (beam < double(us)) {
            clock_lock_.set_beam_target_us(double(us));
            note_slack_raise(double(us));
            printf("display: slack floor %.1f ms - beam slack raised to %.1f ms at once (was %.1f ms)\n",
                   us / 1000.0, us / 1000.0, beam / 1000.0);
        } else {
            printf("display: slack floor %.1f ms%s\n", us / 1000.0,
                   us == 4000 ? " (today's behaviour)" : " (steps below 4 ms must be earned)");
        }
    }
    // Span Target: on/off only; the tick derives the value from the
    // span distribution and applies it within a second either way
    // (off returns the target to the walk's level).
    void set_span_target(bool on) override {
        if (on == span_target_.exchange(on)) return;
        printf("display: span target %s (%s)\n", on ? "on" : "off",
               on ? "gated beam target from span p95, clamp 4-8 ms, ignored in TEAR front mode, live within 1 s"
                  : "today's beam target, live within 1 s");
    }
    // Phase Target: the tick shifts the beam target by the dial
    // in TEAR front mode and applies it within a second either
    // way (0 returns the target to the walk level at the next
    // tick). Gated/OFF modes ignore it.
    // Out-of-range values clamp, so a hand-edited settings value
    // cannot run the target past the dial.
    void set_phase_target_ms(int ms) override {
        ms = display::clamp_phase_target_ms(ms);
        const int prev_ms = phase_target_ms_.exchange(ms);
        if (ms == prev_ms) return;
        clock_lock_.note_target_step(double(ms - prev_ms) * 1000);
        printf("display: phase target %+d ms (%s)\n", ms,
               ms == 0 ? "today's TEAR front phase, live within 1 s"
               : ms == display::kPhaseTargetLegacyOnMs
                   ? "TEAR front beam target +3 ms, strip 0 earlier - the old Front Phase ON, live within 1 s"
                   : "TEAR front beam target shifted by the dial (clamped 0.5..14 ms), strip 0 earlier if positive, later if negative, live within 1 s");
    }
    // Phase AUTO: the tick enables/disables the controller with
    // current span geometry and applies its absolute target in
    // TEAR front mode; MANUAL returns the dial at the next tick.
    void set_phase_auto(bool on) override {
        if (on == phase_auto_.exchange(on)) return;
        printf("display: phase auto %s (%s)\n", on ? "on" : "off",
               on ? "margin-regulator TEAR phase from span p95 + margin tail, slew-limited, frozen in ACQUIRE, live within 1 s; use Fast Settle SCHED + CURRENT"
                  : "manual Phase Target dial resumes, live within 1 s");
    }
    // Estimator: live within a second (the tick reads the mode;
    // the LSQ shadow fit has been running either way, so
    // switching to LSQ-4S actuates on a formed fit, not a cold
    // one - settle state is on the screen-lock line).
    void set_estimator_mode(int) override {
        estimator_mode_.store(0);
        clock_lock_.set_estimator(display::ClockLock::Estimator::Current);
        printf("display: estimator CURRENT (LSQ shadow-only, run 83 one phase owner)\n");
    }
    // Pipeline config change (run 39): menu thread stores the
    // code, the tick resets the fits before feeding that
    // second's straddling samples (see lsq_config_pending_).
    void note_pipeline_config_change(int code) override {
        if (code >= 1 && code <= 12) lsq_config_pending_.fetch_or(1 << (code - 1));
    }
    // Tear Fallback: the tick reads the atomic within a second.
    // OFF never trips degraded and restores a hold in progress
    // at the next tick; severe/torn counting continues either
    // way (span_target.hpp point 4).
    void set_tear_fallback(bool on) override {
        if (on == tear_fallback_.exchange(on)) return;
        printf("display: tear fallback %s (%s)\n", on ? "on" : "off",
               on ? "2 bad seconds suspend racing into whole-picture timing for the hold, live within 1 s"
                  : "racing never suspends, however deep the severe tears; counting/logging continue, live within 1 s");
    }
    // OSD Overlay: silent here - ascent_main prints the setting
    // change; the menu forcing the plane back on is not a
    // setting change and must not spam the log. The screen-lock
    // line carries the effective state every second.
    void set_osd_overlay(bool on) override { osd_overlay_.store(on); }
    void set_race_slack_raise_us(int us) override {
        const double raise = us == 4000 ? 4000.0 : 0.0;
        if (raise == race_slack_raise_us_.exchange(raise)) return;
        const double eff = eff_slack_floor_us();
        const double beam = clock_lock_.beam_target_us();
        if (beam < eff) {
            clock_lock_.set_beam_target_us(eff);
            note_slack_raise(eff);
        }
        printf("display: race slack raise %.1f ms (effective floor %.1f ms)\n",
               raise / 1000.0, eff / 1000.0);
    }
    void set_degraded_hold_s(int s) override {
        const int hold = s == 5 ? 5 : 30;
        if (hold == degraded_hold_s_.exchange(hold)) return;
        printf("display: degraded hold %d s%s\n", hold,
               hold == 30 ? " (today's behaviour)" : " (Race Mode R2)");
    }
    // Camera Lock: the grid itself is sent from the screen thread's
    // per-second tick (it needs the median pair); toggling off is
    // picked up there within a second and withdraws the grid, and the
    // air side also lets go after 30 s of silence or on link loss.
    void set_cam_lock(bool) override {
        cam_lock_.store(false); cam_lock_fallback_.store(false);
        printf("display: camera lock pruned/off (run 83 one phase owner)\n");
    }
    std::string phase_status() const override {
        std::lock_guard<std::mutex> l(phase_status_mu_); return phase_status_;
    }
    void set_cam_lock_sender(std::function<void(bool, uint32_t, uint32_t)> send) override {
        cam_lock_send_ = std::move(send);
    }
    bool cam_lock_fallback() const override { return cam_lock_fallback_.load(); }
    void request_flush() override {
        std::unique_lock<std::mutex> lock(mutex_);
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
                drop_expired_fbs();
                // Front mode makes no flips, so the per-second lock /
                // degraded / camlock tick rides strip-0 adopts instead
                // (deferred here: tick locks mutex_, adopt holds it).
                if (front_tick_vblank_) {
                    const uint64_t v = front_tick_vblank_;
                    front_tick_vblank_ = 0;
                    clock_lock_tick(v);
                }
                std::shared_ptr<DecodedUnit> frame;
                {
                    std::unique_lock<std::mutex> lock(mutex_);
                    // In order: the oldest held picture, else nothing new.
                    frame = !in_order_ ? latest_ : held_.empty() ? showing.frame : held_.front();
                    // Front-buffer owner for the strips joiner: the
                    // buffer being scanned now (TEAR only; front_tear
                    // gates the query).
                    front_owner_ = showing.frame ? std::weak_ptr<void>(showing.frame->frame_ref)
                                                 : std::weak_ptr<void>{};
                    if (!hold_video_ && frame && frame->dec_end_ts && clock_us() - frame->dec_end_ts > 2000000)
                        frame.reset();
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
                        // No fresh boundary (vblank stale >1 s in
                        // front mode, run 35): margin/tearing are
                        // unjudged, never read off a fossil boundary.
                        double margin_us = double(int64_t(early_boundary_us_) -
                                                        int64_t(frame->dec_end_ts));
                        // Anchor-roll unwrap (audit S1, front mode
                        // only): phase0 > refresh means the anchor
                        // vblank rolled +1 refresh at the cliff;
                        // margin/severe judge the unwrapped value
                        // or severe vanishes at the worst phase.
                        if (beam_tear_.load() && early_vblank_us_ &&
                            frame->slices && frame->slices->s[0].done_us.load() &&
                            double(int64_t(early_vblank_us_) -
                                   int64_t(frame->slices->s[0].done_us.load())) >
                                double(frame_us_))
                            margin_us -= double(frame_us_);
                        if (early_boundary_valid_)
                            pic_margin_us_.push_back(margin_us);
                        // Run 86 per-strip phase, same picture and
                        // vblank as the margin above. Whole picture
                        // in hand, so every strip's done stamp is
                        // final; missing ones count as missing.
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
                            strip_phase_.add_picture(
                                early_vblank_us_, rows, done, exp,
                                frame->height, uint32_t(height_),
                                row_time_us_, double(frame_us_),
                                beam_tear_.load() && racing_live());
                        }
                        if (early_boundary_valid_ && margin_us < 0) {
                            ++early_late_;
                            ++degrade_torn_all_;
                            ++torn_all_win_;
                            // Only a severe tear feeds the degraded
                            // budget and Slack Floor pressure; the
                            // structural shallow-negative margin at
                            // this span is bookkeeping (span_target.hpp).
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
                        const uint64_t v = vblank_for(frame->dec_end_ts);
                        early_boundary_valid_ = v != 0;
                        early_vblank_us_ = v;
                        if (v) {
                            early_boundary_us_ = v;
                            if (frame->slices && frame->slices->expected >= 2 &&
                                frame->slices->expected <= 4) {
                                const uint32_t last_row =
                                    frame->slices->s[frame->slices->expected - 1].row;
                                const uint64_t reach = display::beam_reach_us(
                                    v, last_row, frame->height, uint32_t(height_),
                                    row_time_us_);
                                if (reach) early_boundary_us_ = reach;
                            }
                        }
                        presented_stats_.add_flip(frame->dec_end_ts,
                                    refresh_us_ ? refresh_us_ : double(frame_us_));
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
                        if (v) front_tick_vblank_ = v;
                        continue;
                    }
                    next_ui = active_ui;
                    // Anything new goes up just before the vblank, with
                    // whatever else came meanwhile (the commit lead,
                    // display/commit_lead.hpp).
                    if (frame != showing.frame ||
                        std::find(slots_.begin(), slots_.end(), Slot::Ready) != slots_.end()) {
                        const uint64_t now = clock_us(), deadline = ui_deadline(now);
                        if (deadline > now) {
                            wake_.wait_for(lock, std::chrono::microseconds(std::min<uint64_t>(deadline - now, 2000)));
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
                    // TEAR mode: the gate never ran, so set the torn
                    // boundary the gate would have: beam reach of the
                    // last strip's first row (V + 11.80 ms at 1080p,
                    // as gated mode and the VRX Pro renderer judge it.
                    // The flip's own vblank (the old boundary) called
                    // nearly every raced picture torn at span 8-11 ms
                    // while none tore visibly - and adopt starvation
                    // hid that by counting only ~1/50 of them. The two
                    // fixes ship together or degraded trips constantly.
                    if (beam_tear_) {
                        const uint64_t v = vblank_for(clock_us());
                        early_boundary_valid_ = v != 0;
                        early_vblank_us_ = v;
                        if (v) {
                            early_boundary_us_ = v;
                            if (frame->slices && frame->slices->expected >= 2 &&
                                frame->slices->expected <= 4) {
                                const uint32_t last_row =
                                    frame->slices->s[frame->slices->expected - 1].row;
                                const uint64_t reach = display::beam_reach_us(
                                    v, last_row, frame->height, uint32_t(height_),
                                    row_time_us_);
                                if (reach) early_boundary_us_ = reach;
                            }
                        }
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
                                        refresh_us_ ? refresh_us_ : double(frame_us_));
                    if (frame->early) {
                        pic_r0_commit_us_.push_back(
                            double(int64_t(commit_us) - int64_t(frame->dec_end_ts)));
                        pic_commit_flip_us_.push_back(
                            double(int64_t(last_vblank_us_) - int64_t(commit_us)));
                    }
                }
                clock_lock_tick(last_vblank_us_);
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
