#ifndef DRM_DEVICE_H  // Check if DRM_DEVICE_H is not defined
#define DRM_DEVICE_H  // Define DRM_DEVICE_H

#include <atomic>
#include <string>
#include <vector>
#include <deque>
#include <condition_variable>
#include <map>
#include <memory>
#include <mutex>

#include "display/display.hpp"
#include "display/screen_tap.hpp"
#include "hal/vdec.hpp"
#include "base/settings.hpp"
#include "base/slice_times.hpp"

extern "C" {
    #include "display/kms/drm.h"
}

struct FlipStats {
    uint64_t recv_ts;
    uint64_t dec_start_ts;
    uint64_t dec_end_ts;
    uint64_t submission_start_ts;
    uint32_t tx_age_us;
    uint32_t fb_id;
    SliceTimesPtr slices;      // the picture's slices, each timed on its own
    // Shown in halves: rows from split_row down are bottom's (0: not split).
    uint32_t split_row = 0;
    SliceTimesPtr bottom_slices;
};

// A picture with per-slice timing that a flip landing at vblank_us showed
// some rows of (SliceTimes::shown says which slices).
struct SliceFlip {
    uint64_t vblank_us;
    SliceTimesPtr slices;
    unsigned skipped = 0;      // (the renderer's) pictures before it never shown
};

struct CompletedStats {
    uint64_t total_latency_us;
    uint64_t display_latency_us;
    uint64_t submission_latency_us;
    uint64_t completion_ts;
    bool available;
};

// The display on KMS (display/display.hpp): the screen, its planes, the
// flips, the screen tap.
class DrmDevice final : public display::Display {
private:
    Settings& settings_;   // the camera's rate and lines it follows
    struct modeset_output *output_list_original = nullptr;

    int video_zpos = 0;
    pthread_mutex_t video_mutex;
    pthread_cond_t video_cond;

    int osd_zpos = 0;
    pthread_mutex_t osd_mutex;
    uint32_t pending_osd_fb_id = 0;   // rendered, waiting for a commit to carry it
    uint32_t current_osd_fb_id = 0;   // in the last commit made
    // The OSD fb the last in-flight video flip carried, and the one the display
    // is showing. A buffer in either (or pending) must not be drawn into again.
    uint32_t inflight_osd_fb_id = 0;
    uint32_t onscreen_osd_fb_id = 0;
    // Which OSD frame each of those holds: a new one per set_osd_fb, since the
    // fbs themselves are reused. For the screen recorder.
    uint64_t osd_gen_ = 0, pending_osd_gen_ = 0, current_osd_gen_ = 0;
    // The OSD fbs' DMA-BUFs and pitches, for the screen recorder (osd.cpp
    // registers each one as it makes it). Under osd_mutex.
    std::map<uint32_t, std::pair<int, uint32_t>> osd_fb_dmabuf_;
    // The picture the next page_flip shows (renderer thread only), and the
    // last one a flip showed - where a recording started with no video
    // flowing begins. The latter, and the plane's rectangle, under shown_m_.
    std::shared_ptr<DecodedUnit> flip_picture_;
    std::mutex shown_m_;
    std::shared_ptr<DecodedUnit> last_shown_;
    std::atomic<uint64_t> last_video_flip_us{0};   // last video flip submitted
    uint64_t last_pageflip_ts = 0;

    pthread_t event_thread;
    std::atomic<bool> event_thread_exit{false};
    std::atomic<bool> flip_pending{false};  // Atomic to prevent races with event thread
    std::atomic<uint64_t> flip_submit_us{0};   // watchdog: when the pending flip was submitted
    // Each flip's number goes to the kernel with it and comes back with its
    // event: only the event of the flip waited for (pending_flip_seq_, 0 for
    // none) completes it. A flip given up as lost whose event comes after all
    // must not complete the next one.
    std::atomic<uint64_t> flip_seq_{0};
    std::atomic<uint64_t> pending_flip_seq_{0};
    // A flip with no event this long after it was submitted is taken as lost.
    static constexpr uint64_t kFlipLostUs = 250000;
    // Pending, and not yet taken as lost.
    bool flip_in_flight(uint64_t now_us) const {
        if (!flip_pending) return false;
        const uint64_t t = flip_submit_us.load();
        return now_us < t || now_us - t < kFlipLostUs;
    }
    void expire_lost_flip(uint64_t now_us);

    pthread_mutex_t stats_mutex;
    pthread_mutex_t flip_mutex;
    pthread_cond_t flip_cond;
    FlipStats pending_stats;
    CompletedStats latest_stats = {0};
    std::deque<SliceFlip> slice_flips_;   // under stats_mutex
    std::atomic<bool> split_on_{false};   // the second video plane is showing something
    void note_slice_flip(uint64_t vblank_us);   // stats_mutex held
    uint64_t last_flip_submit_ts = 0;
    bool enable_vrr = true;

    // Display hotplug: the event thread probes the connector every ~2s and, when a
    // display (re)appears, redoes the full modeset. Dedicated atomic request so the
    // hotplug commit never races the OSD thread's reuse of osd_request.
    bool display_connected = false;
    uint64_t last_hotplug_check_us = 0;
    drmModeAtomicReq *hotplug_request = nullptr;
    void check_display_hotplug();

    // Auto following the camera (follow_camera): on the event thread too, so
    // the mode change is never in the middle of a hotplug modeset.
    uint32_t follow_done_fps_ = 0;     // the camera rate the mode was last chosen for
    uint32_t follow_done_lines_ = 0;   // and its lines
    std::atomic<bool> refollow_{false};
    void check_follow_camera();
    bool set_crtc_mode(const drmModeModeInfo& m);

    // Render-cadence tracking (guarded by stats_mutex, written in the flip handler)
    static const int CADENCE_RING = 256;
    uint32_t cadence_gaps_us[CADENCE_RING] = {0};
    int      cadence_idx = 0;
    int      cadence_count = 0;
    uint64_t cadence_last_flip_us = 0;
    double   cadence_gap_ewma_us = 0.0;   // expected frame period (EWMA of normal gaps)
    uint32_t cadence_stutters = 0;        // cumulative gaps > max(2.5x expected, 20ms)
public:
    using FlipSample = display::FlipSample;
private:
    // Every flip's completion time and the gap since the one before, the last
    // ~4 minutes of them (stats screen). Under stats_mutex.
    static const int FLIP_LOG = 32768;
    std::vector<FlipSample> flip_log_ = std::vector<FlipSample>(FLIP_LOG);
    int flip_log_head_ = 0, flip_log_n_ = 0;
    void push_flip_log(uint64_t t_us, uint32_t gap_us) {
        flip_log_[(flip_log_head_ + flip_log_n_) % FLIP_LOG] = { t_us, gap_us };
        if (flip_log_n_ < FLIP_LOG) flip_log_n_++; else flip_log_head_ = (flip_log_head_ + 1) % FLIP_LOG;
    }

public:
    explicit DrmDevice(Settings& settings) : settings_(settings) {}
    void init(uint16_t mode_width, uint16_t mode_height, uint32_t mode_vrefresh, int video_zpos, int osd_zpos, bool enable_vrr = true);
    void set_frame_size(uint32_t width, uint32_t height);
    void set_picture_scale(int pct) override;   // whole picture, both planes, 60..100 (100 = full screen)
    int picture_scale() const override { return picture_scale_pct; }
    // The scaled picture rectangle inside a base_w x base_h area, centred and
    // even-aligned. ONE implementation for both consumers: the video plane's
    // destination in page_flip, and the OSD's scissor - so the overlay's clip
    // edge lands on exactly the pixels the hardware-scaled video ends on.
    void picture_rect(int base_w, int base_h, int &x, int &y, int &w, int &h) const override;

    // The gallery's tile (display::Tile): the HUD's layer stages one per
    // frame, and it takes effect with that frame's OSD buffer (set_osd_fb).
    using Tile = display::Tile;
    void stage_tile(const Tile& t);
    // The part of a tile that is on a sw x sh screen, even-aligned as the plane
    // needs it; false if none of it is. The OSD leaves exactly this as the hole
    // the picture shows through, so it has to be the plane's own arithmetic.
    bool tile_on_screen(const Tile& t, int sw, int sh, int &x0, int &y0, int &x1, int &y1) const override;
    static Tile even_tile(const Tile& t);
    // How many OSD frames a video flip picked up, and how many were replaced
    // before one did (profiling: a replaced frame is a step of an animation the
    // screen never shows).
    std::atomic<uint64_t> osd_consumed_{0}, osd_superseded_{0};
    // KESTREL_PROF: how long OSD frames waited between being rendered (set_osd_fb) and being
    // committed - by a video flip that carried them, or by a commit of their own.
    std::atomic<uint32_t> osd_age_hist_[6] = {};     // <5 <10 <20 <35 <60 more (ms)
    display::HudFrames hud_frames() const override { return {osd_consumed_.load(), osd_superseded_.load()}; }
    void take_hud_age_hist(uint32_t out[6]) override {
        for (int i = 0; i < 6; i++) out[i] = osd_age_hist_[i].exchange(0);
    }
    uint64_t pending_osd_set_us_ = 0;
    // Called on the event thread each time a flip has landed, once its bookkeeping is done.
    // The OSD uses it to start an animation frame right after a flip (see OSD::run).
    void (*flip_hook)(void*) = nullptr;
    void* flip_hook_ctx = nullptr;
    void set_flip_hook(void (*hook)(void*), void* ctx) override { flip_hook_ctx = ctx; flip_hook = hook; }
    void cleanup() override;
    void cond_signal() override;
    // video
    void perform_modeset_video(int fb_id);
    // split_row > 0 with bottom_fb: the picture in halves - fb_id's rows above
    // split_row (picture rows) on the video plane, bottom_fb's from there down
    // on the second one (has_split_plane). Otherwise fb_id whole.
    bool page_flip(int fb_id, uint64_t recv_ts = 0, uint64_t dec_start_ts = 0, uint64_t dec_end_ts = 0, uint64_t sub_start_ts = 0, uint32_t tx_age_us = 0, SliceTimesPtr slices = nullptr,
                   uint32_t split_row = 0, int bottom_fb = 0, SliceTimesPtr bottom_slices = nullptr);
    bool has_split_plane() const { return output_list && output_list->video2_plane.id != 0; }
    // A picture can go up in halves: the second plane is there (full-screen
    // or in a gallery tile, each half scaled the same way).
    bool split_possible() { return has_split_plane(); }
    // The screen row a picture row of a pic_h-row picture is shown on now,
    // with the gallery tile or Picture Size the video plane has.
    int screen_row_of(uint32_t row, uint32_t pic_h);
    CompletedStats get_latest_stats();
    // The flips that landed since the last call, of pictures with per-slice
    // timing (page_flip's slices), oldest first.
    void take_slice_flips(std::vector<SliceFlip>& out);
    RenderCadence get_render_cadence() override;

    // What the screen showed, for the screen recorder (screen_tap.hpp).
    ScreenTap tap_;
    ScreenTap& tap() override { return tap_; }
    // The decoded picture the next page_flip carries - the renderer says so
    // just before it.
    void set_flip_picture(std::shared_ptr<DecodedUnit> du) { flip_picture_ = std::move(du); }
    // FrontBuffer mode: the picture set_flip_picture named was copied into
    // the scan-out buffer just now, and shows from the next refresh on.
    void direct_shown();
    // Start the tap (screen recording), seeded with what is on screen now.
    void start_screen_tap() override;
    // Let go of every decoded picture held here and in the tap. The decoder,
    // before it replaces its buffers (see ScreenTap::drop_pictures).
    void drop_screen_pictures() override;
    // hal::Scanout: the device, and whether the screen is being recorded.
    int scanout_fd() const override { return drm_fd; }
    bool screen_recording() const override { return tap_.recording(); }
    // The picture the display is showing (null before the first), for drawing a second copy of it.
    std::shared_ptr<DecodedUnit> shown_picture() override;
    // The flips since `since_us`, oldest first.
    void copy_flip_log(uint64_t since_us, std::vector<FlipSample>& out) override;
    // Appends the flips newer than after_us to out, oldest first, looking only at those
    // (the log is in time order, so it walks back from the newest).
    void append_flip_log_after(uint64_t after_us, std::vector<FlipSample>& out) override;
    // Whether a flip is a picture reaching the screen: true with vsync (Atomic
    // mode). Without it the flips are probes, and their timing says nothing
    // about smoothness. Set once, by the platform as it makes the renderer.
    bool flips_are_frames_ = false;
    bool flips_are_frames() const override { return flips_are_frames_; }
    // Block until the next vblank: its sequence number and time (CLOCK_MONOTONIC us).
    bool wait_vblank(uint32_t* seq, uint64_t* ts_us) override;
    // The refresh rate of the current mode, in Hz (rounded).
    int refresh_hz() const override;
    bool has_output() const override { return output_list != nullptr; }
    display::Mode mode() const override {
        const drmModeModeInfo m = current_mode();
        return display::Mode{m.hdisplay, m.vdisplay, (int)m.vrefresh};
    }
    std::vector<display::Mode> modes() const override;
    // Refresh Sync: the display lock's own state (display_lock.hpp).
    display::RefreshSync refresh_sync() const override;
    void set_sync_mode(int mode) override;
    void set_sync_slice(int slice) override;
    void set_sync_margin_us(int us) override;
    // An OSD fb's DMA-BUF (owned here) and pitch in bytes.
    void register_osd_fb(uint32_t fb_id, int dmabuf_fd, uint32_t stride);
    int  osd_fb_dmabuf(uint32_t fb_id, uint32_t* stride) override;

    // osd
    bool wait_for_flip_completion(int timeout_ms = 10);
    void set_osd_fb(uint32_t fb_id);
    // Whether an OSD fb may still be read by the display: pending, in flight
    // or on screen. The OSD releases its buffers by this, not by count.
    bool osd_fb_in_use(uint32_t fb_id);

    // Hardware picture controls on the HDMI connector (brightness, contrast,
    // saturation, hue - all 0..100, default 50). These act on the whole display
    // pipeline, so they lift the video and the OSD together.
    bool set_display_property(const char* name, uint64_t value) override;

    // FrontBuffer mode never waits for a vblank - the frame is memcpy'd straight
    // into the scanout buffer and is live as soon as the copy lands. Record the
    // real dec->visible latency here instead of timing a page flip the frame
    // never went through.
    void record_direct_frame(uint64_t recv_ts, uint64_t dec_start_ts,
                             uint64_t dec_end_ts, uint64_t sub_start_ts,
                             uint32_t tx_age_us);
    static void* drm_event_thread_func(void* arg);
    void handle_events();

    bool is_flip_pending() { return flip_pending; }
    // VRR on: allowed by the settings and the sink is vrr_capable (FreeSync).
    // Each frame then goes out when committed, not at a fixed vblank.
    bool vrr_active() const { return enable_vrr && output_list && output_list->vrr_capable; }
    // Kernel timestamp (CLOCK_MONOTONIC us) of the last vblank on our CRTC.
    bool last_vblank(uint64_t *ts_us, uint32_t *seq = nullptr);
    // The current mode, copied under mode_copy_m_: set_crtc_mode assigns it
    // on the DRM event thread while the display lock and the renderer read it.
    // A lock of its own rather than crtc_mode_m, which is held across a
    // blocking modeset: a reader on a vblank-paced thread waits for a 68-byte
    // copy, never for the modeset.
    drmModeModeInfo current_mode() const {
        std::lock_guard<std::mutex> lk(mode_copy_m_);
        return output_list ? output_list->mode : drmModeModeInfo{};
    }
    // How long after a vblank the scan-out reaches a screen row, in
    // microseconds. The vblank's time is taken as the start of the active
    // area, which is when it is earliest.
    static double row_time_of(const drmModeModeInfo& m, int row) {
        return m.clock ? (double)m.htotal * row * 1000.0 / m.clock : 0;
    }
    double row_time_us(int row) const { return row_time_of(current_mode(), row); }
    int screen_rows() const { return current_mode().vdisplay; }
    // One refresh, in microseconds: the frame being scanned out, which the
    // display lock may make longer than the mode's (set_frame_period).
    double frame_period_us() const override {
        const double now = frame_period_now_us_.load(std::memory_order_relaxed);
        return now > 0 ? now : mode_period_us();
    }
    float measured_refresh_hz() const override;
    double mode_refresh_hz() const override {
        const double p = mode_period_us();
        return p > 0 ? 1e6 / p : 0;
    }
    // The event thread's: a flip landed on vblank vbl at t_us (kernel time).
    void note_refresh(uint32_t vbl, uint64_t t_us);
    uint32_t refresh_vbl0_ = 0;            // where the measure started (event thread)
    uint64_t refresh_t0_us_ = 0;
    std::atomic<float> refresh_hz_{0};     // the last measure, and when
    std::atomic<uint64_t> refresh_at_us_{0};
    // One refresh of a mode, in microseconds.
    static double period_of(const drmModeModeInfo& m) {
        return m.clock ? (double)m.htotal * m.vtotal * 1000.0 / m.clock : 0;
    }
    // ... and of the current one.
    double mode_period_us() const { return period_of(current_mode()); }
    std::atomic<double> frame_period_now_us_{0};

public:
    int drm_fd = -1;
    struct modeset_output *output_list = nullptr;
    // The ID (display/screen_id.h) of the screen this was set up for, "" if it
    // had none. A different one plugged in later restarts kestrel-gnd.
    std::string display_id;
    // Screen Mode Auto: the first mode is the screen's alone (mode_follow.h);
    // the camera's frame rate in the stream (g_camera_fps) then sets the
    // refresh at that size (check_follow_camera). No phase lock: the two
    // clocks still drift apart by their tolerances.
    bool follow_camera = false;
    // The display lock sets each frame's length (Refresh Sync): how long the
    // one being scanned out is, us, 0 for the mode's own (frame_period_us).
    void set_frame_period(double us) { frame_period_now_us_.store(us, std::memory_order_relaxed); }
    // Refresh Sync changed (FOLLOW wants the fastest mode): Auto chooses again.
    void refollow() override { refollow_.store(true); }
    // Held while the CRTC's mode changes (Auto following the camera, a hotplug
    // modeset), and by the display lock (display_lock.hpp) around its register
    // writes: never one over the other's.
    std::mutex crtc_mode_m;
    // Guards output_list->mode for current_mode(). Taken inside crtc_mode_m by
    // set_crtc_mode, and never held across anything else: a leaf.
    mutable std::mutex mode_copy_m_;
    // Video variables
	uint32_t video_frm_width = 0;    // 0 until the first picture (set_osd_fb: no video yet)
	uint32_t video_frm_height = 0;
	int video_fb_x, video_fb_y, video_fb_width, video_fb_height;
	int video_pfd;
    uint64_t video_ts;
    int picture_scale_pct = 100;  // whole-picture scale; applied to both planes at commit

private:
    // What the video plane is showing and where, as of the last page_flip.
    // When frames stop, the last one stays on the plane in that rectangle,
    // and only a new frame would move it - so a Picture Size change while
    // the link is down is applied from the OSD side (see set_osd_fb).
    int last_video_fb_id_ = 0;
    int vrect_x_ = 0, vrect_y_ = 0, vrect_w_ = 0, vrect_h_ = 0;
    int vsrc_x_ = 0, vsrc_y_ = 0, vsrc_w_ = 0, vsrc_h_ = 0;   // and the part of the picture in it
    void sync_frozen_video_rect();
    // Where the video plane goes, and which part of the picture goes there.
    // Destination in CRTC pixels; source in picture pixels.
    void video_geometry(const Tile& tile, int &dx, int &dy, int &dw, int &dh,
                        int &sx, int &sy, int &sw, int &sh) const;
    // Under osd_mutex: staged by the OSD, the one that goes with the pending
    // OSD buffer, and the one that goes with the buffer on screen.
    Tile staged_tile_, pending_tile_, current_tile_;
};

#endif // DRM_DEVICE_H  // End of the header guard