#include "platform/status_led.hpp"
#include "platform/backlight.hpp"
#include <atomic>
// Shared native AR9311 composition root: existing radio, software HUD, platform media.
#include "base/ltrace.hpp"
#include "base/air_log.hpp"
#include "base/sd_log.hpp"
#include "hud/settings.hpp"
#include "base/thermal_soak.hpp"
#include "base/video_pool.hpp"
#include "display/mode_trial.hpp"
#include "display/config_landing.hpp"
#include "display/osd_overlay.hpp"
#include "dvr/format_card.hpp"
#include "display/settings.hpp"
#include "display/tear_fallback.hpp"
#include "base/prune88.hpp"
#include "base/codec_clock_split.hpp"
#include "hal/decode_defer.hpp"
#include "platform/software.hpp"
#include "platform/native_panel.hpp"
#include "bsp/bsp.hpp"
#include "kestrel_gnd_config.h"
#include "radio/ar8030_link.hpp"
#include "radio/link_fallback_setting.hpp"
#include "radio/overlap_echo.hpp"
#include "radio/native_pairing.hpp"
#include "radio/ar8030_policy.hpp"
#include "system/air/power.hpp"
#include "hud/lvgl/display.hpp"
#include "hud/lvgl/input.hpp"
#include "hud/lvgl/preferences.hpp"
#include "hud/lvgl/receiver_controls.hpp"
#include "ascent_menu.hpp"
#include "dvr/dvr_library.hpp"
#include "dvr/dvr_sink.hpp"
#include "dvr/dvr_strip_sink.hpp"
#include "dvr/stream_recorder.hpp"
#include "dvr/thumbnails.hpp"
#include "app/recorded_hud.hpp"
#include "dvr/settings.hpp"
#include "msp/msp_osd.hpp"
#include "motion/imu_reader.hpp"
#include "hal/source_decoder.hpp"
#include "hal/artosyn/wave5_strips.hpp"
#include "hal/v4l2/vdec_v4l2.hpp"
#include "dvr/stream_player.hpp"
#include "dvr/export_job.hpp"
#include "hal/v4l2/find_encoder.hpp"
#include "hud/lvgl/view.hpp"
#include "render/software/frame_cadence.hpp"
#include <condition_variable>
#include <csignal>
#include <malloc.h>
#include <exception>
#include <filesystem>
#include <fstream>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <stdexcept>
#include <pthread.h>
#include <sched.h>
#include <thread>
#include <utility>

namespace {
// Run101 landing trackers (display/config_landing.hpp):
// menu/thermal paths note the new commanded value so the
// landing that follows does not reset a second time.
display::LandingTracker g_early_land{650}, g_codec_land{0}, g_overlap_land{0}, g_bytecap_land{0};
volatile sig_atomic_t interrupted = 0, menu_requested = 0;
// Copies each UI frame's damage to the overlay plane on the other core while
// LVGL draws the next frame into its other buffer. The only overlay producer.
class OverlayCopier {
public:
    OverlayCopier(display::PlaneScreen& screen, unsigned width, unsigned height)
        : screen_(screen), width_(width), height_(height), thread_([this] { run(); }) {}
    ~OverlayCopier() {
        { std::lock_guard<std::mutex> lock(mutex_); stop_ = true; }
        wake_.notify_all();
        thread_.join();
    }
    // Waits for the previous copy: it reads the buffer LVGL draws into next.
    void submit(const uint32_t* pixels, std::vector<base::Damage> damage) {
        std::unique_lock<std::mutex> lock(mutex_);
        wake_.wait(lock, [this] { return !pending_; });
        if (error_) std::rethrow_exception(std::exchange(error_, nullptr));
        pixels_ = pixels; damage_ = std::move(damage); pending_ = true;
        wake_.notify_all();
    }
    uint64_t copy_us() const { return copy_us_.load(); }
private:
    void run() {
        std::unique_lock<std::mutex> lock(mutex_);
        for (;;) {
            wake_.wait(lock, [this] { return stop_ || pending_; });
            if (!pending_) return;
            const uint32_t* pixels = pixels_;
            const auto damage = std::move(damage_);
            lock.unlock();
            const auto started = kestrel_ui::monotonic_us();
            std::exception_ptr error;
            try { screen_.overlay_damage(pixels, width_, height_, damage); }
            catch (...) { error = std::current_exception(); }
            copy_us_ += kestrel_ui::monotonic_us() - started;
            lock.lock();
            if (error) error_ = error;
            pending_ = false;
            wake_.notify_all();
        }
    }
    display::PlaneScreen& screen_;
    const unsigned width_, height_;
    std::mutex mutex_;
    std::condition_variable wake_;
    bool pending_ = false, stop_ = false;
    const uint32_t* pixels_ = nullptr;
    std::vector<base::Damage> damage_;
    std::exception_ptr error_;
    std::atomic<uint64_t> copy_us_{0};
    std::thread thread_;
};
void signal_handler(int signal) {
    if (signal == SIGUSR1)
        menu_requested = 1;
    else
        interrupted = 1;
}
struct Options {
    platform::SoftwareSetup platform;
    std::string trace_dir, settings_file, recordings;
    std::string assets = "/usr/share/kestrel/ui", input, control, preferences, command, screenshot;
    bool radio = true, menu = false, vector = false, profile = false;
    unsigned seconds = 0;
    bool explicit_mode = false;
    Ar8030Config link;
};
Options options(int argc, char **argv) {
    Options o;
    // Our radio's own power for each level: the board's list (gnd::uplink_load).
    o.link.uplink = gnd::uplink_load();
    o.link.native_sdio = true;
    o.link.pairing_file = "/var/lib/kestrel/peer";
    o.link.radio_fw = 1;
    o.link.decode_enabled = true;
    o.link.stream_decode = false;
    o.link.replay_stock_rf = 0;
    o.link.tx_power_dbm = gnd::uplink_dbm(o.link.uplink, 25);
    o.link.tx_power_mw = o.link.tx_power_want_mw = 25;
    o.link.mode_w = 1920;
    o.link.mode_h = 1080;
    o.link.mode_fps = 60;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto value = [&]() -> std::string {
            if (++i == argc)
                throw std::invalid_argument("missing value for " + arg);
            return argv[i];
        };
        if (arg == "--assets")
            o.assets = value();
        else if (arg == "--screen-mode") {
            o.explicit_mode = true;
            const auto mode=display::parse_ascent_mode(value());
            o.platform.display_width=mode.width();
            o.platform.display_height=mode.height;
            o.platform.display_hz=mode.hz;
        }
        else if (arg == "--drm")
            o.platform.display_device = value();
        else if (arg == "--decoder")
            o.platform.decoder_device = value();
        else if (arg == "--input")
            o.input = value();
        else if (arg == "--control")
            o.control = value();
        else if (arg == "--screenshot")
            o.screenshot = value();
        else if (arg == "--preferences")
            o.preferences = value();
        else if (arg == "--send-key")
            o.command = value();
        else if (arg == "--force-display")
            o.platform.force_display = true;
        else if (arg == "--no-radio")
            o.radio = false;
        else if (arg == "--show-menu")
            o.menu = true;
        else if (arg == "--trace-dir")
            o.trace_dir = value();
        else if (arg == "--pairing")
            o.link.pairing_file = value();
        else if (arg == "--settings")
            o.settings_file = value();
        else if (arg == "--recordings")
            o.recordings = value();
        else if (arg == "--profile")
            o.profile = true;
        else if (arg == "--vector")
            o.vector = true;
        else if (arg == "--replay")
            o.link.replay_path = value();
        else if (arg == "--seconds") {
            auto s = value();
            size_t end = 0;
            auto n = std::stoul(s, &end);
            if (end != s.size() || n > 86400)
                throw std::invalid_argument("seconds must be 0..86400");
            o.seconds = n;
        } else if (arg == "--peer") {
            auto s = value();
            unsigned a, b, c, d;
            int used = 0;
            if (sscanf(s.c_str(), "%2x:%2x:%2x:%2x%n", &a, &b, &c, &d, &used) != 4 || used != int(s.size()))
                throw std::invalid_argument("peer must be a four-byte radio MAC: AA:BB:CC:DD");
            o.link.peer = std::array<uint8_t, 4>{uint8_t(a), uint8_t(b), uint8_t(c), uint8_t(d)};
        } else if (arg == "--help") {
            printf("%s receiver (native fpvOS, V4L2/DRM)\n"
                 "  --peer AA:BB:CC:DD   Air unit radio MAC, for this session\n"
                 "  --screen-mode MODE  1280x720@50/60/100/120 or 1920x1080@50/60\n"
                 "  --assets DIR        Generated LVGL assets\n"
                 "  --force-display     Bypass connector detection; retain driver mode checks\n"
                 "  --input /dev/input/eventN  Optional evdev buttons\n"
                 "  --control PATH      Optional local UI control socket\n"
                 "  --send-key KEY      Send menu/up/down/left/right/enter/back/quit to that socket\n"
                 "  --preferences FILE  Save visual preferences (optional)\n"
                 "  --show-menu --vector --no-radio --seconds N\n"
                 "  --pairing FILE      Persistent native pairing file\n"
                 "  --settings FILE     Save receiver and per-air-unit settings\n"
                 "  --recordings DIR    Existing folder for received-stream MP4 recordings\n"
                 "  --profile           Log UI and display timing every five seconds\n"
                 "  --trace-dir DIR     Watch DIR/ltrace.req; write frame timing to DIR/ltrace.bin\n"
                 "  --drm DEVICE --decoder DEVICE --replay FILE", bsp::board().name);
            exit(0);
        } else
            throw std::invalid_argument("unknown option: " + arg);
    }
    return o;
}

display::SessionResult run_session(Options o, Settings& settings, display::ModeTrial& mode) {
    try {
        const uint64_t session_start_us = kestrel_ui::monotonic_us();
        platform::StatusLed status_led;
        o.platform.display_height = mode.current.height;
        o.platform.display_hz = mode.current.hz;
        o.platform.display_width = mode.current.width();
        zones::load(settings);
        // Run 88 tombstone migration (base/prune88.hpp): deleted
        // geometry/encoder/540/AUTO/Span-Target persisted values
        // loudly rewritten to standard BEFORE link config is read
        // or anything sent; standard tuple then sent explicitly at
        // link-up (88a) so an air unit holding MILD/STRONG/Fast is
        // driven standard. Codec Clock kept: 500 honoured loud,
        // 600/300/400 -> DEFAULT loud. Phase dial persisted run101.
        // Run104 L22: boot loud lines print before SD log init, so
        // they never reached the card (only the ByteCap rewrite was
        // reprinted). Buffer every one and reprint after SD init:
        // into the log when writing, into sd_log's held pending when
        // commanded on but the card is not there yet.
        std::string boot_loud;
        auto loud=[&](const char* fmt, auto... args){
            char buf[1024];
            snprintf(buf,sizeof buf,fmt,args...);
            printf("%s",buf);
            boot_loud+=buf;};
        int session_phase_ms = 0;  // run101: persisted, restored
        int session_late_pct = 0;  // run101: persisted, restored at startup
        {
            prune88::Stored s;
            s.early_strip_frac=settings.get(radio::setting::ar8030_early_strip_frac);
            s.binning_filter=settings.get(radio::setting::ar8030_binning_filter);
            s.codec_clock=settings.get(radio::setting::ar8030_codec_clock);
            s.rdo_skip=settings.get(radio::setting::ar8030_rdo_skip);
            s.strip_shape=settings.get(radio::setting::ar8030_strip_shape);
            s.loop_filter=settings.get(radio::setting::ar8030_loop_filter);
            s.strip_geom=settings.get(radio::setting::ar8030_strip_geom);
            s.search_prune=settings.get(radio::setting::ar8030_search_prune);
            s.strip_overlap=settings.get(radio::setting::ar8030_strip_overlap);
            s.chroma_qp=settings.get(radio::setting::ar8030_chroma_qp);
            s.binned544=settings.get(radio::setting::ar8030_binned544);
            s.debug540=settings.get(radio::setting::ar8030_debug540);
            s.phase_auto=settings.get(display::setting::phase_auto);
            s.span_target=settings.get(display::setting::span_target);
            s.slack_floor_us=settings.get(display::setting::slack_floor_us);
            s.phase_target_ms=settings.get(display::setting::phase_target_ms);
            s.front_phase=settings.get(display::setting::front_phase);
            const auto r = prune88::resolve(s);
            auto rw=[&](const char* key,int old,int now,auto setting){
                if(old!=now){settings.set(setting,now);
                    loud("run88 prune: %s stored %d -> %d (deleted/fixed, tombstone)\n",key,old,now);}};
            rw("ar8030_early_strip_frac",s.early_strip_frac,r.value.early_strip_frac,radio::setting::ar8030_early_strip_frac);
            rw("ar8030_binning_filter",s.binning_filter,r.value.binning_filter,radio::setting::ar8030_binning_filter);
            rw("ar8030_codec_clock",s.codec_clock,r.value.codec_clock,radio::setting::ar8030_codec_clock);
            rw("ar8030_rdo_skip",s.rdo_skip,r.value.rdo_skip,radio::setting::ar8030_rdo_skip);
            rw("ar8030_strip_shape",s.strip_shape,r.value.strip_shape,radio::setting::ar8030_strip_shape);
            rw("ar8030_loop_filter",s.loop_filter,r.value.loop_filter,radio::setting::ar8030_loop_filter);
            rw("ar8030_strip_geom",s.strip_geom,r.value.strip_geom,radio::setting::ar8030_strip_geom);
            rw("ar8030_search_prune",s.search_prune,r.value.search_prune,radio::setting::ar8030_search_prune);
            rw("ar8030_strip_overlap",s.strip_overlap,r.value.strip_overlap,radio::setting::ar8030_strip_overlap);
            rw("ar8030_chroma_qp",s.chroma_qp,r.value.chroma_qp,radio::setting::ar8030_chroma_qp);
            rw("ar8030_binned544",s.binned544,r.value.binned544,radio::setting::ar8030_binned544);
            rw("ar8030_debug540",s.debug540,r.value.debug540,radio::setting::ar8030_debug540);
            rw("phase_auto",s.phase_auto,r.value.phase_auto,display::setting::phase_auto);
            rw("span_target",s.span_target,r.value.span_target,display::setting::span_target);
            rw("slack_floor_us",s.slack_floor_us,r.value.slack_floor_us,display::setting::slack_floor_us);
            rw("phase_target_ms",s.phase_target_ms,r.value.phase_target_ms,display::setting::phase_target_ms);
            rw("front_phase",s.front_phase,r.value.front_phase,display::setting::front_phase);
            if(r.rewrites) settings.flush();
            if(r.codec_migrated)
                loud("run89 codec clock migration: legacy stored %d -> state %d %s LOUD (legacy 500=both500, invalid=bothDEFAULT, never silent 600->500)\n",s.codec_clock,r.value.codec_clock,codec_clock_split::name(r.value.codec_clock-10));
            if(r.codec_loud)
                loud("run89 codec clock: state %s LOUD commanded air %d MHz goggle %d MHz; bench ceiling, span win unmeasured, air500 Early floor rises, goggle500 thermal/core\n",codec_clock_split::name(r.value.codec_clock-10),codec_clock_split::air_mhz(r.value.codec_clock-10),codec_clock_split::goggle_mhz(r.value.codec_clock-10));
            loud("run88 prune: %d persisted non-default(s) rewritten; standard geometry 5/4/4/4 joins320/576/832 coded336/288/288/264 overlap-profile=%d(0=16,1=8,2=0,persisted) loop-on row-bits early-dial=%d; strips=%d (geometry claim needs 4)\n",
                   r.rewrites, r.value.strip_overlap, r.value.early_strip_frac, settings.get(radio::setting::ar8030_strips));
        }
        { // Pruned-key scrub: unknown keys are preserved verbatim,
          // so deleted keys must be removed explicitly or a
          // rollback build resurrects them. Remove, flush, log.
          // The slack-floor tombstone stays explicit 6000: an
          // absent key's rollback default is 4000.
          static const char* kScrub[]={"genlock","tdd_phase","cam_lock",
              "commit_lead_us","span_target","phase_auto","front_phase",
              "estimator_mode","ar8030_binning_filter","ar8030_rdo_skip",
              "ar8030_strip_shape","ar8030_loop_filter","ar8030_strip_geom",
              "ar8030_search_prune","ar8030_chroma_qp",
              "ar8030_binned544","ar8030_debug540"};
          for (const char* k : kScrub) settings.remove_key(k);
          settings.set(display::setting::slack_floor_us, 6000);
          const bool flushed=settings.flush();
          bool gone=true; for(const char* k:kScrub) gone=gone&&!settings.has_key(k);
          loud("run96 scrub: pruned keys removed flush=%d all-keys absent=%d slack_floor_us=6000 explicit (pre-run95 rollback validator ignores 6000, walk resurrects - stated, old binary cannot be fixed)%s\n",flushed,gone,(flushed&&gone)?"":" SCRUB FAILED rollback may resurrect");
        }
        { const int bc0=settings.get(radio::setting::ar8030_byte_cap);
          if(bc0<0||bc0>2){ settings.set(radio::setting::ar8030_byte_cap,0); settings.flush();
              loud("byte cap: stored %d out of domain {0,1,2} rewritten OFF LOUD (never HARD)\n",bc0); } }
        { // Run108 rename: migrate the persisted Link Fallback key
          // before link config/menu state read it. Values are
          // unchanged; the legacy key is removed and flushed.
          const auto lf=radio::migrate_link_fallback_setting(settings);
          if(lf.changed||lf.invalid_legacy||lf.invalid_new)
              loud("link fallback setting migration run108: legacy=%d new=%d value=%d (%s) changed=%d flush=%d invalid-legacy=%d invalid-new=%d%s\n",
                   lf.legacy_present,lf.new_present,lf.value,
                   lf.value==0?"OFF":lf.value==1?"AUTO":"LOCK R0",
                   lf.changed,lf.flushed,lf.invalid_legacy,lf.invalid_new,
                   lf.flushed?"":" MIGRATION NOT FLUSHED");
          o.link.link_fallback_mode=lf.value; }
        o.link.max_kbps=settings.get(radio::setting::ar8030_max_kbps);
        ar8030_load_policy(o.link, settings, bsp::board().radio.default_max_bw_mhz);
        // Asked of an air unit that has them (the P1's); and its exposure cap.
        o.link.strips=settings.get(radio::setting::ar8030_strips);
        o.link.early_strip_frac=settings.get(radio::setting::ar8030_early_strip_frac);
        o.link.ring_cap_ms=settings.get(radio::setting::ar8030_ring_cap_ms);
        o.link.bitrate_share=settings.get(radio::setting::ar8030_bitrate_share);
        o.link.binning_filter=settings.get(radio::setting::ar8030_binning_filter);
        o.link.codec_clock=settings.get(radio::setting::ar8030_codec_clock);
        o.link.rdo_skip=settings.get(radio::setting::ar8030_rdo_skip);
        o.link.strip_shape=settings.get(radio::setting::ar8030_strip_shape);
        o.link.loop_filter=settings.get(radio::setting::ar8030_loop_filter);
        o.link.strip_geom=settings.get(radio::setting::ar8030_strip_geom);
        o.link.search_prune=settings.get(radio::setting::ar8030_search_prune);
        o.link.strip_overlap=settings.get(radio::setting::ar8030_strip_overlap);
        o.link.chroma_qp=settings.get(radio::setting::ar8030_chroma_qp);
        o.link.queue_reorder=settings.get(radio::setting::ar8030_queue_reorder);
        o.link.predict_mcs=settings.get(radio::setting::ar8030_predict_mcs);
        o.link.byte_cap=settings.get(radio::setting::ar8030_byte_cap);
        o.link.decode_defer=settings.get(radio::setting::ar8030_decode_defer);
        o.link.e2e_ts=settings.get(radio::setting::ar8030_e2e_ts);
        o.link.hts_poke=2240;  // TEMPORARY HTS Poke: session-only, never from settings
        o.link.binned544=settings.get(radio::setting::ar8030_binned544);
        o.link.debug540=settings.get(radio::setting::ar8030_debug540);  // TEMPORARY debug540
        o.link.link_fallback_mode=settings.get(radio::setting::ar8030_link_fallback_mode);
        if(settings.get(dvr::setting::dvr_dir)=="/media/dvr"){
            // Run101: card auto-mounts /mnt/sd on ar9311 boards;
            // /media/dvr never exists there, SD log silently RAM.
            settings.set(dvr::setting::dvr_dir,std::string("/mnt/sd/fpvos/recordings"));
            settings.flush();
            loud("%s","sd-log: dvr_dir /media/dvr migrated to /mnt/sd/fpvos/recordings loud (run101)\n");}
        sd_log::init(settings.get(dvr::setting::dvr_dir));
        sd_log::set_enabled(settings.get(hud::setting::hud_debug));
        if(settings.get(hud::setting::hud_debug)&&!boot_loud.empty())
            printf("boot loud lines reprinted for SD log (first printed before SD init):\n%s",boot_loud.c_str());
        if(settings.get(radio::setting::ar8030_byte_cap)==1) printf("byte cap: stored 1 was SHADOW, now SOFT actuating run102 LOUD - set OFF if not wanted; flash new ground+new air together, never pair old ground SHADOW with new air or new SOFT/HARD with old air\n");
        { const bool dbg=settings.get(hud::setting::hud_debug);
          const std::string sd_path=sd_log::current_path();
          // Commanded is not writing (run104 L22): claim from the
          // actual open log, fault loud when there is none.
          if(dbg&&sd_path.empty())
              printf("debug info startup ON: SD log FAULT commanded ON but NOT WRITING (retrying on sync tick, check card mount/space; one store hud_debug; air log streams to the SD sidecar when the air says logstream=1)\n");
          else
              printf("debug info startup %s: SD log %s%s (one store hud_debug; air log streams to <log>.air.log when the air says logstream=1, OFF closes both)\n",
                     dbg?"ON":"OFF",dbg?"writing ":"disabled",sd_path.c_str()); }
        o.link.max_exp_us=settings.get(radio::setting::ar8030_max_exp_us);
        o.link.antiflicker_hz=settings.get(radio::setting::ar8030_antiflicker_hz);
        o.link.tx_power_mw=o.link.tx_power_want_mw=settings.get(radio::setting::tx_power_mw);
        radio::Model radio_model(settings);
        bus::Waker updates;
        radio_model.radio().watch(&updates);
        bus::Waker fc_updates;
        radio_model.fc().watch(&fc_updates);
        motion::ImuReader imu_reader(radio_model.imu());
        MspOsd flight_controller;
        // Resources outlive every thread, including when creating one fails.
        std::atomic<bool> stop = false;
        const auto assets_root = std::filesystem::path(o.assets);
        const int screen_w=o.platform.display_width,screen_h=o.platform.display_height;
        const auto profile=std::filesystem::path(o.assets)/(std::to_string(screen_w)+"x"+std::to_string(screen_h));
        if(std::filesystem::is_directory(profile)) o.assets=profile.string();
        else if(screen_h!=1080)throw display::ScreenError("Install generated 720p UI assets before selecting this mode");
        const VideoCodec codec = VideoCodec::H265;
        dvr::Thumbnails thumbnails(o.recordings.empty()?settings.get(dvr::setting::dvr_dir):o.recordings);
        struct PreviewSink : hal::FrameSink {
            dvr::Thumbnails& thumbnails; std::shared_ptr<hal::FrameSink> screen;
            std::atomic<uint64_t> playback_floor{0};
            std::atomic<uint64_t> decoded_pts{0};
            PreviewSink(dvr::Thumbnails& t,std::shared_ptr<hal::FrameSink> s):thumbnails(t),screen(std::move(s)) {}
            void queue_frame(std::shared_ptr<DecodedUnit> frame) override {
                decoded_pts=uint64_t(frame->pts)+1;
                if(uint64_t(frame->pts)<playback_floor.load())return;
                thumbnails.capture(frame);
                screen->queue_frame(std::move(frame));
            }
            void request_flush() override {screen->request_flush();decoded_pts=0;}
            bool front_tear() const override {return screen->front_tear();}
            std::weak_ptr<void> front_owner() const override {return screen->front_owner();}
            hal::TearHoldDecision tear_hold(const hal::TearHoldQuery& q) const override {return screen->tear_hold(q);}
            bool tear_hold_enabled() const override {return screen->tear_hold_enabled();}
        };
        auto receiver = platform::make_software_receiver(o.platform, codec, &stop);
        // Beam racing (saved setting: 0 off, 1 gated, 2 tear).
        // Run99: /tmp override hooks deleted.
        receiver.screen->set_beam_race_mode(settings.get(display::setting::beam_race));
        // Slack target (saved setting).
        receiver.screen->set_slack_target_us(double(settings.get(display::setting::slack_target_us)));
        // Deleted phase features stay deleted (keys scrubbed above).
        // Fast Settle (saved setting): the clock lock's trim-step retune.
        // Applies live - the running lock picks it up at its next
        // one-second update - and a fresh lock keeps it (the screen
        // re-applies it in clock_lock_start).
        { const int v=settings.get(display::setting::clock_lock_fast_settle);
          if(v!=2){settings.set(display::setting::clock_lock_fast_settle,2);settings.flush();
            printf("display: settle stored %d rewritten SCHED pinned run93 (STANDARD 5s fit drifts, Late inner-settled honest)\n",v);}
          receiver.screen->set_settle_mode(2); }
        // Commit Lead: fixed internal 2.0 ms (run 87 prune).
        // TEAR front video makes no commit and waits no 2 ms,
        // but slack is measured to vblank-lead and the lock
        // holds target, so lead is phase geometry (lead 2 +
        // target 4 = ready 6 ms before vblank, run101); zeroing it at
        // the same target would be Phase -2, not free latency.
        // Gated/whole/degraded/UI commits use it as the real
        // deadline (cliff 0.8 ms). Persisted 1.2 loudly
        // rewritten; lead leaves TEAR slack only when the
        // late-fraction target lands with proven equivalence.
        // The lead key is scrubbed above; lead is the fixed
        // internal constant. The slack-floor key is a rollback
        // tombstone only (scrub above writes explicit 6000 for
        // pre-run95 rollback semantics); no consumer, base is
        // constant 4 ms (run101). The 6000 tombstone value is
        // NOT the base and resurrects nothing in this binary.
        // Phase Target: persisted bench override (run101),
        // restored above; Late wins if both persisted.
        session_phase_ms=settings.get(display::setting::phase_target_ms);
        receiver.screen->set_phase_target_ms(session_phase_ms);
        printf("display: phase target restored %+d ms persisted (run101)\n",session_phase_ms);
        {int stored=settings.get(display::setting::late_target_pct);
         if(stored!=0 && stored!=1 && stored!=2 && stored!=5){
           printf("display: late target stored %d%% invalid - rewritten OFF loud\n",stored);
           stored=0; settings.set(display::setting::late_target_pct,0); settings.flush();}
         session_late_pct=stored;
         receiver.screen->set_late_target_pct(stored);
         printf("display: late target restored %d%% persisted (run101, HUD row shows armed)\n",stored);
         if(stored!=0 && session_phase_ms!=0){
           printf("display: late armed + phase %+d both persisted - late wins, phase forced 0 loud\n",session_phase_ms);
           session_phase_ms=0; receiver.screen->set_phase_target_ms(0);
           settings.set(display::setting::phase_target_ms,0); settings.flush();}}
        // Estimator: CURRENT only (LSQ deleted run 87); its
        // mode key is scrubbed above.
        // Tear Fallback (saved setting, default ON = today):
        // OFF never suspends racing into whole-picture timing.
        receiver.screen->set_tear_fallback(settings.get(display::setting::tear_fallback) != 0);
        // Strip Hold (saved setting, default ON = run105): OFF
        // is run104 behaviour, strips land as they decode.
        receiver.screen->set_tear_hold(settings.get(display::setting::tear_hold) != 0);
        // OSD Overlay (saved setting, default ON = today): OFF
        // is the plane price cell; the loop below forces the
        // plane on in UI scenes, so a stored OFF still shows
        // the menu (display/osd_overlay.hpp).
        receiver.screen->set_osd_overlay(settings.get(display::setting::osd_overlay) != 0);
        if(settings.get(display::setting::osd_overlay) == 0)
            printf("display: osd overlay OFF (stored) - plane disabled while flying, menu/gallery force it on; DISPLAY > ADVANCED > OSD Overlay to restore\n");
        auto preview_sink=std::make_shared<PreviewSink>(thumbnails,receiver.screen);
        auto source_decoder=std::make_shared<hal::SourceDecoder>([&] {
            return platform::make_software_decoder(o.platform,codec,preview_sink,&stop);
        },&stop,o.radio);
        receiver.decoder=source_decoder;
        if(o.recordings.empty()) o.recordings=settings.get(dvr::setting::dvr_dir);
        dvr::StreamRecorder recorder(o.recordings,codec,1920,1080,60);
        // DVR > Stream Mode: whole picture or strip tracks. A
        // stored deleted-mode key migrates loud to strip tracks.
        if(settings.get(dvr::setting::dvr_buffer)) { printf("dvr: BUFFER deleted run102, stored BUFFER migrated loud to STRIP TRACKS\n"); settings.set(dvr::setting::dvr_buffer,false); settings.set(dvr::setting::dvr_strip_tracks,true); settings.flush(); }
        auto stream_mode=[&]{return dvr::setting::resolve_stream_mode(
            settings.get(dvr::setting::dvr_strip_tracks));};
        recorder.set_strip_mode(stream_mode()==dvr::setting::StreamMode::Strip);
        // Every "is a recording running / saving" question goes
        // through these, so export, playback, format and the
        // menu can never run over a recording.
        auto any_recording=[&]{return recorder.is_recording();};
        auto any_finishing=[&]{return recorder.state().finishing;};
        dvr::StreamPlayer player(o.recordings,{
            [&](bool playing){thumbnails.cancel();preview_sink->playback_floor=0;receiver.screen->hold_video(playing);source_decoder->playback(playing);},
            [&]{return source_decoder->playback_ready();},
            [&]{return source_decoder->playback_failed() || source_decoder->failed();},
            [&](const std::vector<uint8_t>& data,uint64_t pts,uint8_t nal,bool key) {
                source_decoder->feed_playback(const_cast<uint8_t*>(data.data()),int(data.size()),pts,kestrel_ui::monotonic_us(),nal,key);
            },[&](bool paused){source_decoder->pause_input(paused);},
            [&](const std::string& name){thumbnails.arm(name,kestrel_ui::monotonic_us());},
            [&](uint64_t pts){preview_sink->playback_floor=pts;source_decoder->restart_playback();},
            [&]{return preview_sink->decoded_pts.load();}});
        // The whole-picture recording's sink. In strip-tracks mode it takes
        // nothing and asks for no whole pictures (its strip_tracks check),
        // so the air unit stays on strips while REC runs.
        DvrSink recording_sink(codec,recorder,{},
            [&]{return stream_mode()==dvr::setting::StreamMode::Strip;});
        // One strip's recording per strip, on that strip's VideoOut: each
        // strip to its own track of the one .mp4, in strip order. Only in
        // strip-tracks mode.
        dvr::StripDvrSink strip_sinks[4]{
            {codec,recorder,0,[&]{return stream_mode()==dvr::setting::StreamMode::Strip;}},
            {codec,recorder,1,[&]{return stream_mode()==dvr::setting::StreamMode::Strip;}},
            {codec,recorder,2,[&]{return stream_mode()==dvr::setting::StreamMode::Strip;}},
            {codec,recorder,3,[&]{return stream_mode()==dvr::setting::StreamMode::Strip;}},
        };
        Ar8030Link link(radio_model, o.link, settings, codec, receiver.decoder, &stop);
        link.add_video_sink(&recording_sink);
        for(int k=0;k<4;++k) link.set_strip_sink(k,&strip_sinks[k]);
        // Strips (kestrel-air's, the P1's): each decoded by a Wave5 decoder of
        // its own straight into its rows of the whole picture (fpvOS kernel
        // patch 0037), the live decoder letting go of the hardware meanwhile.
        // Not offered (VIDEO > Strips not listed) without the patch.
        if (hal::Wave5Strips::available(o.platform.decoder_device)) {
            const std::string device=o.platform.decoder_device;
            link.set_strips(
                // Unused: the strips' decoders are the joiner's own.
                [](std::function<void(std::shared_ptr<DecodedUnit>)>, std::atomic<bool>*) { return std::unique_ptr<Vdec>(); },
                [preview_sink,source_decoder,device,codec] {
                    return std::unique_ptr<hal::StripJoiner>(new hal::Wave5Strips(codec, device, preview_sink,
                        {[source_decoder](bool on) { source_decoder->hold_live(on); },
                         [source_decoder] { return source_decoder->live_released(); },
                         [source_decoder] { return source_decoder->playback_wanted(); }}));
                });
            printf("strips: offered (decoded in place)\n");
        }
        std::atomic<bool> source_exited{false}, worker_failed{false};
        struct Join {
            std::atomic<bool> &stop;
            std::thread display, decoder, radio;
            ~Join() { finish(); }
            void finish() {
                stop = true;
                if (radio.joinable())
                    radio.join();
                if (decoder.joinable())
                    decoder.join();
                if (display.joinable())
                    display.join();
            }
        } workers{stop, {}, {}, {}};
        // Step 0 of the RT ladder (round3/kernel/README.md §2.1): the radio
        // and screen threads set their own priorities at their entry points
        // (AR8030_RX 40 in radio/ar8030_link.cpp, AR9311_SCREEN 30 in
        // display/ar9311_screen.cpp) - setting them from here as well would
        // race the threads' own calls, and the loser would be silent. The
        // decoder has no self-setter, so it is raised here; the strips
        // thread raises itself in its constructor (20). Below the kernel
        // IRQ threads (50) and the watchdog.
        auto set_fifo = [](std::thread& t, int prio, const char* tag) {
            sched_param sp{};
            sp.sched_priority = prio;
            if (const int r = pthread_setschedparam(t.native_handle(), SCHED_FIFO, &sp))
                fprintf(stderr, "sched: %s: SCHED_FIFO %d refused (%s), keeping SCHED_OTHER\n",
                        tag, prio, strerror(r));
        };
        // Run 53: the ladder in one boot line, so a log reader never has
        // to reconstruct it from four files (kernel IRQ threads 50).
        printf("sched: ladder radio FIFO 40, screen 30, decoder 20, strips 20, kernel irq 50\n");
        workers.display = std::thread([&] { receiver.screen->run(); });
        workers.decoder = std::thread([&] { receiver.decoder->run_frame(); });
        set_fifo(workers.decoder, 20, "decoder");
        if (o.radio) {
            workers.radio = std::thread([&] {
                try {
                    link.run();
                } catch (const std::exception &e) {
                    fprintf(stderr, "radio: %s\n", e.what());
                    worker_failed = true;
                }
                source_exited = true;
            });
        }
        // Run 45: receiver/decoder/recorder/player construction and
        // the worker spawns, timed - the chunk of boot before the
        // radio thread can even start associating.
        printf("boot: session workers started +%llums since session start (radio %s)\n",
               (unsigned long long)((kestrel_ui::monotonic_us() - session_start_us) / 1000),
               o.radio ? "on" : "off");
        const auto export_executable=std::filesystem::read_symlink("/proc/self/exe").parent_path()/"kestrel-export";
        auto exporter=std::make_unique<dvr::ExportJob>(o.recordings,export_executable.string(),dvr::ExportJob::Media{
            [&](bool on){source_decoder->suspend(on);},[&]{return source_decoder->suspended();}});
        const auto export_encoder=hal::find_hevc_encoder();
        const bool export_available=exporter->available() && access("/dev/ar9311-ge2d",R_OK|W_OK)==0 && !export_encoder.empty();
        // Combine needs the encoder, not GE2D (it joins on CPU rows).
        const bool combine_available=exporter->available() && !export_encoder.empty();
        uint64_t export_revision=0;
        // The actions menu's Combine row is only for strip-tracks files: the
        // recording the menu is open on, read when it changes (a box walk, so
        // not every frame).
        std::string gallery_action_checked;
        bool gallery_action_strip_tracks=false;
        lv_init();
        struct LvLifetime { ~LvLifetime() { lv_deinit(); } } lv_lifetime;
        lv_tick_set_cb([] { return uint32_t(kestrel_ui::monotonic_us() / 1000); });
        kestrel_ui::Display display(screen_w, screen_h, "", 0, 2);
        OverlayCopier copier(*receiver.screen, unsigned(screen_w), unsigned(screen_h));
        kestrel_ui::Model model;
        model.build = kestrel_gnd_build_time;
        model.version = std::string(kestrel_gnd_version) + " (" + kestrel_gnd_git_hash + ")";
        model.decoder = "V4L2 / Wave5";
        model.screen_mode = mode.current.label();
        model.backend.media.video_monitored = o.radio;
        model.backend.service.adapter = std::string("fpvOS native ") + bsp::board().name;
        model.backend.service.hardware_delegated = false;
        model.backend.vrx.freshness_us = 6000000; // native full radio poll is every three seconds
        try { model.set_preferences(kestrel_ui::load_preferences(o.preferences)); }
        catch(const std::exception& error) {
            fprintf(stderr,"preferences: %s; starting with defaults\n",error.what());
        }
        { auto prefs = model.preferences(); prefs.debug = settings.get(hud::setting::hud_debug); model.set_preferences(prefs); }  // one store
        kestrel_ui::Controller controller(model);
        ascent::RegionMenu region_menu;
        ascent::ChannelMenu channel_menu(radio_model.radio());
        dvr::StreamPlayer::State playback;
        uint64_t playback_checked=0;
        std::vector<kestrel_ui::ReceiverControls::VideoMode> video_modes;
        for(int i=0;i<sky::kFpvModeCount;i++) video_modes.push_back({sky::kFpvModes[i].name,sky::kFpvModes[i].need,sky::kFpvModes[i].listed_only});
        kestrel_ui::ReceiverControls controls(radio_model.camera(),radio_model.encoder(),radio_model.air_radio(),radio_model.air_unit(),radio_model.radio(),
                                              std::move(video_modes));
        std::vector<kestrel_ui::ReceiverChoice> screen_choices;
        for(const auto candidate:display::ascent_modes) if(receiver.screen->supports_mode(candidate) &&
            std::filesystem::is_directory(assets_root/(candidate.height==720?"1280x720":"1920x1080")))
            screen_choices.push_back({candidate.id(),candidate.label()});
        // DISPLAY > Brightness: the built-in panel's backlight where the board
        // has one (bsp::Board::backlight). The level saved from the menu is put
        // back; never saved, fpvOS's own start level stays.
        platform::Backlight backlight(bsp::board().backlight);
        std::vector<kestrel_ui::ReceiverChoice> brightness_choices;
        if(backlight.available()) {
            for(const auto& level:platform::backlight_levels(backlight.max()))
                brightness_choices.push_back({level.percent,std::to_string(level.percent)+"%"});
            const int saved=settings.get(display::setting::backlight_percent);
            if(saved>0 && !backlight.set_percent(saved))
                fprintf(stderr,"backlight: cannot restore %d%%\n",saved);
        }
        // DVR > Format Card: what the firmware would erase, checked again when
        // the DVR tab opens; a first OK arms it, a second within 5 s starts it.
        dvr::format_card::Result format_info=dvr::format_card::check();
        std::string temperature_path, supply_path;
        uint64_t temperature_next=0,temperature_search=0,pool_trim_next=0;
        uint64_t format_armed_until=0,format_armed_at=0;
        int format_armed_tab=-1,format_armed_row=-1;
        bool formatting=false;
        controller.apply_receiver=[&](const std::string& id,int value) {
            // Nothing opens a file on the card while it is being formatted
            // under a receiver that keeps running.
            if(formatting && (id=="record" || id.compare(0,5,"play:")==0 || id.compare(0,7,"delete:")==0 ||
                              id.compare(0,7,"export:")==0 || id.compare(0,8,"combine:")==0))
                throw std::runtime_error("Wait for the format to finish");
            if(id=="export_cancel") {exporter->cancel();return std::string("Canceling export...");}
            if(exporter->state().busy)throw std::runtime_error("Wait for export or cancel it first");
            if(id.compare(0,7,"export:")==0) {
                const auto play=player.state();
                if(any_recording() || any_finishing() || play.busy || play.deleting || mode.pending)
                    throw std::runtime_error("Stop recording/playback and finish screen changes before exporting");
                if(access("/dev/ar9311-ge2d",R_OK|W_OK) || export_encoder.empty())
                    throw std::runtime_error("Hardware export needs updated fpvOS firmware");
                exporter->start(id.substr(7),{assets_root.string(),o.preferences.empty()?"-":o.preferences,
                    o.platform.decoder_device,export_encoder,o.vector?"vector":"canopy"});
                model.backend.export_busy=true;model.backend.export_percent=0;
                model.backend.export_file=id.substr(7);model.backend.export_message="Preparing export";
                return std::string("Export started");
            }
            if(id.compare(0,8,"combine:")==0) {
                const auto play=player.state();
                if(any_recording() || any_finishing() || play.busy || play.deleting || mode.pending)
                    throw std::runtime_error("Stop recording/playback and finish screen changes before combining");
                // Combining suspends the live decoder for minutes (the job
                // takes the hardware): never while the link is up.
                if(link.link_up())
                    throw std::runtime_error("Land first: combine after the link is down, with the air unit off");
                if(export_encoder.empty())
                    throw std::runtime_error("Hardware combine needs updated fpvOS firmware");
                printf("combine: dispatch file=%s decoder=%s encoder=%s\n",id.substr(8).c_str(),o.platform.decoder_device.c_str(),export_encoder.c_str());
                exporter->start_combine(id.substr(8),{o.platform.decoder_device,export_encoder});
                model.backend.export_busy=true;model.backend.export_percent=0;
                model.backend.export_file=id.substr(8);model.backend.export_message="Preparing combine";
                return std::string("Combine started");
            }
            if(id=="screen_mode") {
                if(mode.pending) {
                    mode.keep();
                    settings.set(display::setting::ascent_screen_height,mode.current.height);
                    settings.set(display::setting::ascent_screen_hz,mode.current.hz);
                    settings.flush();
                    return std::string("Screen mode saved");
                }
                if(any_recording() || any_finishing() || player.state().busy || player.state().deleting)
                    throw std::runtime_error("Wait for recording, playback or deletion to finish before changing screen mode");
                if(std::none_of(screen_choices.begin(),screen_choices.end(),[&](const auto& choice){return choice.value==value;}))
                    throw std::runtime_error("Screen mode or compiled assets unavailable");
                mode.select(display::AscentMode::from_id(value)); model.quit=mode.restart;
                return std::string("Testing screen mode");
            }
            if(id=="debug") {
                const bool on=value!=0;
                settings.set(hud::setting::hud_debug,on);
                const bool flushed=settings.flush();
                sd_log::set_enabled(on);
                // Run99: model.debug follows live, not boot-latched.
                { auto prefs = model.preferences(); prefs.debug = on; model.set_preferences(prefs); }
                const std::string sd_path=sd_log::current_path();
                if(on&&sd_path.empty()) {
                    printf("debug info ON: SD log FAULT commanded ON but NOT WRITING (retrying on sync tick, check card mount/space) flush=%d (air log sidecar waits for the card too)\n",flushed);
                    return std::string("Debug Info ON - SD log NOT WRITING (retrying, check card)");
                }
                printf("debug info %s: SD log %s%s flush=%d (air log streamed to <log>.air.log when the air says logstream=1; OFF closes both)\n",on?"ON":"OFF",on?"writing ":"closed",sd_path.c_str(),flushed);
                return std::string(on?"Debug Info ON - SD log writing":"Debug Info OFF - SD log closed");
            }
            if(id=="beam_race") {
                if(value < 0 || value > 2) throw std::runtime_error("Beam racing mode out of range");
                settings.set(display::setting::beam_race, value);
                settings.flush();
                receiver.screen->set_beam_race_mode(value);
                return std::string(value == 0 ? "Beam racing off" : value == 1 ? "Beam racing on" : "Beam racing tear");
            }
            if(id=="slack_target") {
                const int us = value;
                if(us != 4000 && us != 7000) throw std::runtime_error("Slack target is 4000 or 7000 us");
                settings.set(display::setting::slack_target_us, us);
                settings.flush();
                receiver.screen->set_slack_target_us(double(us));
                return std::string(us == 4000 ? "Slack target 4 ms" : "Slack target 7 ms");
            }
            if(id=="fast_settle") {
                // Run96 pinned SCHED: STANDARD/FAST live flip
                // froze Late and drifted; refuse loudly.
                settings.set(display::setting::clock_lock_fast_settle, 2);
                settings.flush();
                receiver.screen->set_settle_mode(2);
                return std::string(value == 2
                    ? "Fast settle SCHED pinned - scheduled acquisition, 45 s long-fit TRACK update 5 s"
                    : "Fast settle SCHED pinned - STANDARD/FAST deleted as live choices (run96), stored SCHED");
            }
            if(id=="late_target") {
                if(value != 0 && value != 1 && value != 2 && value != 5)
                    throw std::runtime_error("Late strips: OFF, 1%, 2% or 5% (persisted)");
                session_late_pct = value;
                if(value != 0 && session_phase_ms != 0) {
                    session_phase_ms = 0;
                    receiver.screen->set_phase_target_ms(0);
                    settings.set(display::setting::phase_target_ms,0);
                    settings.flush();
                    printf("display: late target armed %d%% - manual Phase forced 0 loud, mutually exclusive (run 90)\n", value);
                }
                receiver.screen->set_late_target_pct(value);
                settings.set(display::setting::late_target_pct,value);
                const bool late_flushed=settings.flush();
                // Run99: toast claims RUNNING only after verifying
                // the controller actually consumed the command.
                const int running = receiver.screen->late_target_pct();
                session_late_pct = running;
                if (running != value)
                    return std::string("Late strips COMMANDED ") +
                        std::to_string(value) + "% != RUNNING " +
                        std::to_string(running) +
                        "% - WIRING FAULT, check log";
                if (!late_flushed)
                    return std::string("Late strips RUNNING but settings flush FAILED - will not persist, check log");
                return std::string(value == 0 ? "Late strips OFF RUNNING - offset step noted at composition"
                    : "Late strips " + std::to_string(value) + "% ARMED RUNNING persisted, default OFF - manual Phase 0, holds outside settled/pulse, watchdog disarms loud");
            }
            if(id=="phase_target") {
                if(value < display::kPhaseTargetMinMs || value > display::kPhaseTargetMaxMs)
                    throw std::runtime_error("Phase target is -6 to +8 ms in 1 ms steps");
                if(value != 0 && session_late_pct != 0) {
                    session_late_pct = 0;
                    receiver.screen->set_late_target_pct(0);
                    settings.set(display::setting::late_target_pct,0);
                    settings.flush();
                    printf("display: manual Phase touched - late target DISARMED loud, offset step noted (run96)\n");
                }
                session_phase_ms = value;
                settings.set(display::setting::phase_target_ms,value);
                const bool phase_flushed=settings.flush();
                receiver.screen->set_phase_target_ms(value);
                if (!phase_flushed)
                    return std::string("Phase target applied but settings flush FAILED - will not persist, check log");
                return std::string("Phase target (persisted) ") +
                    (value > 0 ? "+" : "") + std::to_string(value) +
                    " ms - persisted across power cycles; extremes are escape-zone/non-settling";
            }
            if(id=="tear_fallback") {
                const bool on = value != 0;
                settings.set(display::setting::tear_fallback, on ? 1 : 0);
                settings.flush();
                receiver.screen->set_tear_fallback(on);
                return std::string(on ? "Tear fallback on - live within 1 s: 2 bad seconds suspend racing into whole-picture timing for the hold (no trip in the first 10 s after link-up)"
                                      : "Tear fallback off - live within 1 s: racing never suspends, however deep the severe tears; severe counting/logging continue");
            }
            if(id=="tear_hold") {
                const bool on = value != 0;
                settings.set(display::setting::tear_hold, on ? 1 : 0);
                const bool hold_flushed=settings.flush();
                receiver.screen->set_tear_hold(on);
                if (!hold_flushed)
                    return std::string("Strip hold applied live but settings flush FAILED - will not persist, check log");
                return std::string(on ? "Strip hold on - live: too-early strips wait for vblank, picture shows clean next refresh; bottom-tail rows delay one refresh"
                                      : "Strip hold off - live: held strips released, strips land as they decode (pre-hold behaviour)");
            }
            if(id=="osd_overlay") {
                const bool on = value != 0;
                settings.set(display::setting::osd_overlay, on ? 1 : 0);
                settings.flush();
                // The menu is up, so the plane stays on until it
                // closes (the loop resolves the effective state);
                // say so, or OFF looks like it did nothing.
                receiver.screen->set_osd_overlay(true);
                printf("display: osd overlay %s (setting; %s)\n", on ? "on" : "off",
                       on ? "today's plane, live" : "plane disabled once the menu closes, menu/gallery force it on");
                return std::string(on ? "OSD overlay on - today's HUD plane"
                                      : "OSD overlay off - no HUD once the menu closes; reopening the menu brings the plane back");
            }
            if(id=="dvr_mode") {
                if(value < 0 || value > 1) throw std::runtime_error("Stream mode is WHOLE PICTURE or STRIP TRACKS (BUFFER deleted run102)");
                // The mode is a between-recordings setting: flipping it while
                // one runs would switch the air unit off the recording's
                // picture source at once (DvrSink::needs_stream), while the
                // recorder stays latched to the old mode - the recording
                // would stall. Refuse it instead of breaking the run.
                if(any_recording() || any_finishing())
                    throw std::runtime_error("Stop the recording first - the mode takes effect at the next recording");
                if(value != 0 && settings.get(radio::setting::ar8030_strips) < 2)
                    throw std::runtime_error("Set VIDEO > Strips to 2 or more first");
                settings.set(dvr::setting::dvr_strip_tracks, value == 1);
                settings.set(dvr::setting::dvr_buffer, false);
                settings.flush();
                recorder.set_strip_mode(value == 1);
                return std::string(value == 1 ? "Strip-tracks recording on - takes effect at the next recording; strips and beam racing stay on while it runs"
                                      : "Whole-picture recording on - takes effect at the next recording; beam racing is off while it runs");
            }
            if(id=="brightness") {
                if(!backlight.available()) throw std::runtime_error("No panel backlight on this receiver");
                if(!backlight.set_percent(value)) throw std::runtime_error("Cannot set the backlight");
                const int percent=platform::backlight_percent(backlight.raw(),backlight.max());
                settings.set(display::setting::backlight_percent,percent);
                settings.flush();   // like every other menu row (run 45: it alone rode the 200 ms debounce)
                return "Brightness " + std::to_string(percent) + "%";
            }
            if(id=="format_card") {
                if(formatting) throw std::runtime_error("Formatting; the receiver restarts when it is done");
                if(any_recording() || any_finishing() || player.state().busy || player.state().deleting)
                    throw std::runtime_error("Stop recording and playback before formatting");
                const uint64_t t=kestrel_ui::monotonic_us();
                if(controller.armed(t)) throw std::runtime_error("Disarm before formatting");
                if(t>=format_armed_until) {
                    format_info=dvr::format_card::check();
                    if(!format_info.ok) throw std::runtime_error(format_info.text);
                    format_armed_at=t;
                    format_armed_until=t+uint64_t(dvr::format_card::kArmMs)*1000;
                    format_armed_tab=model.tab;format_armed_row=model.selected;
                    return "Erases everything on the "+format_info.text+". Press OK again within 5 seconds.";
                }
                // A double press is not a second answer: the warning stays up.
                if(t<format_armed_at+uint64_t(dvr::format_card::kGapMs)*1000)
                    return "Erases everything on the "+format_info.text+". Press OK again within 5 seconds.";
                format_armed_until=0;
                const auto started=dvr::format_card::start();
                if(!started.ok) throw std::runtime_error(started.text);
                formatting=true;
                // The helper says when the receiver restarts for it; where it
                // does not, this receiver reads the outcome (below).
                return started.text+".";
            }
            if(id=="record") {
                if(player.state().deleting)throw std::runtime_error("Wait for recording deletion to finish");
                // A trial that runs out restarts the session, which would end
                // a recording started during it.
                if(!any_recording() && mode.pending)
                    throw std::runtime_error("Keep or revert the new screen mode first");
                if(!any_recording() && (player.state().busy || !model.backend.media.video_fresh(kestrel_ui::monotonic_us()) || !recorder.state().storage_ready))
                    throw std::runtime_error("Recording needs live video and writable storage");
                // Stop whichever recorder is running; start the one the
                // mode names. The mode as the settings hold it now (a
                // hand-edited file included) is latched at this start.
                if(recorder.is_recording()) recorder.toggle();
                else {
                    recorder.set_strip_mode(stream_mode()==dvr::setting::StreamMode::Strip);
                    recorder.toggle();
                }
                return std::string("Recording change requested");
            }
            if(id.compare(0,5,"play:")==0) {
                if(any_recording() || any_finishing())throw std::runtime_error("Stop recording and wait for it to finish saving first");
                if(mode.pending)throw std::runtime_error("Keep or revert the new screen mode first");
                player.play(id.substr(5));playback=player.state();playback_checked=0;return std::string("Opening recording");
            }
            if(id.compare(0,7,"delete:")==0) {
                if(any_recording() || any_finishing())throw std::runtime_error("Stop recording and wait for saving before deleting");
                player.erase(id.substr(7));playback_checked=0;
                return std::string("Deleting recording...");
            }
            if(id=="playback_stop") {player.stop();return std::string("Playback stopped");}
            if(id=="playback_pause") {player.pause();return std::string("Playback pause changed");}
            if(id=="playback_seek") {
                player.seek_relative(value,model.backend.playback_position_us);
                playback_checked=0;return std::string("Playback seek requested");
            }
            if (region_menu.owns(id)) return region_menu.apply(id,value);
            if (id=="channel") return channel_menu.apply(value,model.backend);
            // Pipeline config toggles step the ready-cap delay the
            // LSQ fit assumes constant (run 39): once the change
            // is accepted, tell the screen so its next tick resets
            // the fits instead of reading the step as a camera
            // rate. Codes: display/plane_screen.hpp.
            const std::string applied =
                controls.apply(id,value,kestrel_ui::monotonic_us());
            if (id=="Video Mode") receiver.screen->note_pipeline_config_change(1);
            else if (id=="Codec Clock") {
                codec_clock_split::thermal_reverted().store(false);
                if (!g_codec_land.was_held) {
                    g_codec_land.last_landed=codec_clock_split::air_mhz(
                        codec_clock_split::migrate(settings.get(radio::setting::ar8030_codec_clock)).state);
                    g_codec_land.known=true;
                    receiver.screen->note_pipeline_config_change(2);
                }  // held: landing compares vs old value, resets once there
            }
            else if (id=="Strips") receiver.screen->note_pipeline_config_change(3);
            else if (id=="Early Strip") {
                if (!g_early_land.was_held) {
                    g_early_land.last_landed=settings.get(radio::setting::ar8030_early_strip_frac);
                    g_early_land.known=true;
                    receiver.screen->note_pipeline_config_change(4);
                }  // held: landing resets once vs old landed value
            }
            else if (id=="Bitrate Share") receiver.screen->note_pipeline_config_change(5);
            else if (id=="Strip Overlap") receiver.screen->note_pipeline_config_change(11);
            else if (id=="Diagnostics") {
                // Diagnostics is decoupled from Byte Cap: neither
                // SHADOW nor OFF arms/clears actuating SOFT/HARD,
                // so no code-13 pipeline reset and no bytecap
                // segment note here - Byte Cap unchanged. Its
                // own row (below) owns the reset and the note.
                printf("diagnostics change: t=%.1f commanded %s; byte cap unchanged (commanded %d, its own row owns it)\n",
                       kestrel_ui::monotonic_us()/1e6,
                       value==1?"SHADOW":value==0?"OFF":"CUSTOM",
                       settings.get(radio::setting::ar8030_byte_cap));
            }
            else if (id=="Byte Cap") {
                receiver.screen->note_pipeline_config_change(13);
                const int bc=settings.get(radio::setting::ar8030_byte_cap);
                printf("bytecap mode change: t=%.1f commanded %s (%d) - segment OFF/SOFT/HARD A/B here; air bytecap line is running truth\n",
                       kestrel_ui::monotonic_us()/1e6,
                       bc==2?"HARD":bc==1?"SOFT":"OFF", bc);
            }
            return applied;
        };
        if (!o.preferences.empty())
            controller.save_preferences = [&](const auto &p) {
                kestrel_ui::store_preferences(o.preferences, p);
            };
        kestrel_ui::Input input(o.input, o.control, false);
        auto panel = platform::make_native_panel();
        model.input_sources = input.sources() + panel->sources();
        model.control_path = o.control;
        model.hud_style = o.vector ? "vector" : "canopy";
        // Passive HUD telemetry can rebuild large canopy images. Keep that
        // work off the menu thread; completed shared-memory images are leased
        // until the UI has finished drawing them.
        const auto hud_executable=std::filesystem::read_symlink("/proc/self/exe").parent_path() /
            (o.vector ? "kestrel-hud-vector" : "kestrel-hud");
        kestrel_ui::HudClient hud(screen_w,screen_h,o.assets,hud_executable.string(),
            o.vector ? kestrel_ui::HudStyle::Vector : kestrel_ui::HudStyle::Canopy);
        kestrel_ui::View view(controller, screen_w, screen_h, o.assets, &hud);
        model.backend.bf_available=view.betaflight_available();
        uint32_t bf_version=~uint32_t(0);
        uint32_t fc_last_frames=0;
        flight_controller.set_cell_size(1,1);
        if (o.menu)
            controller.open_menu();
        const auto start = kestrel_ui::monotonic_us();
        mode.started(start);
        if(mode.pending) {
            controller.open_menu();
            if(model.focus_row("screen_mode",start)) model.stage=kestrel_ui::MenuStage::Browse;
        }
        uint64_t drawn = 0, frame_deadline=start;
        bool was_browsing=false; int recording_listed=0;
        int previous_bind = gnd::BIND_IDLE;
        unsigned named_unit = 0;     // the air unit last named over the picture
        bool unnamed_unit = false;   // ...or one the radio did not name
        std::string recording_error,telemetry_error,thumbnail_session,unsupported_video,held_notice;
        bool hud_dark = false;
        // How a format (which restarted us) went, said once the screen is up.
        // Not held for a disarmed flight controller as held_notice is: after
        // a format there is often none linked, and it would never be said.
        std::string start_notice=dvr::format_card::take_result();
        uint64_t format_poll=0;
        bool was_dvr_tab=false;
        std::vector<uint8_t> playback_hud_bytes;
        std::shared_ptr<const kestrel_ui::HudData> playback_hud;
        uint64_t profile_start = start, profile_loops = 0, profile_drawn = 0, profile_presented = 0, profile_ui_flips = 0;
        uint64_t render_us = 0, overlay_us = 0, longest_loop_us = 0;
        uint64_t longest_render_us = 0, longest_overlay_us = 0;
        uint64_t rate_start = start, rate_loops = 0, rate_slowest_us = 0, profile_copy_us = 0;
        unsigned screen_source = 0;  // the air unit the screen was last told of
        while (!interrupted && !model.quit && !source_exited && !receiver.screen->failed() &&
               !receiver.decoder->failed()) {
            const auto now = kestrel_ui::monotonic_us();
            // A screen mode on trial is kept when the craft arms, as on the VRX
            // Pro; one tried while armed is not reverted in the air (that
            // restarts the session, radio and HDMI included) but once it has
            // landed.
            const bool arming=controller.take_arming();
            if(arming && mode.pending) {
                mode.keep();
                settings.set(display::setting::ascent_screen_height,mode.current.height);
                settings.set(display::setting::ascent_screen_hz,mode.current.hz);
                settings.flush();
                printf("menu: screen mode %s kept (armed)\n",mode.current.label().c_str());
            }
            // An export holds the live decoder: arming brings the video back.
            if(arming && exporter->state().busy) {
                exporter->cancel();
                printf("export: canceled (armed)\n");
            }
            if(mode.pending && mode.deadline && now>=mode.deadline && controller.armed(now)) mode.deadline=now+1000000;
            if(mode.tick(now)) break;
            air::FcChunk chunk;
            while(radio_model.fc().take(chunk)) {
                if(chunk.screen_reset) {
                    flight_controller.reset_screen();
                    model.backend.serial={}; model.backend.flight={};
                    fc_last_frames=flight_controller.msp_counts().frames;
                }
                if(chunk.n) flight_controller.parse_bytes(chunk.b,chunk.n);
            }
            const auto fc_counts=flight_controller.msp_counts();
            model.backend.serial.frames=fc_counts.frames;
            model.backend.serial.bytes=fc_counts.bytes;
            if(fc_counts.frames!=fc_last_frames) model.backend.serial.stamp_us=now;
            fc_last_frames=fc_counts.frames;
            model.backend.flight=flight_controller.get_telem();
            model.backend.flight_version=flight_controller.content_version();
            if(bf_version!=model.backend.flight_version) {
                bf_version=model.backend.flight_version; model.backend.bf_grid.fill(0);
                flight_controller.draw_region(0,0,20,53,0,0,[&](float x,float y,const std::vector<uint16_t>& span) {
                    const int row=int(-y),col=int(x);
                    if(row<0 || row>=20)return;
                    for(size_t i=0;i<span.size() && col+int(i)<53;++i) if(col+int(i)>=0)
                        model.backend.bf_grid[row*53+col+i]=span[i];
                });
            }
            if (o.seconds && now - start >= uint64_t(o.seconds) * 1000000)
                break;
            if (menu_requested) {
                menu_requested = 0;
                controller.key(kestrel_ui::Key::Menu);
            }
            // The radio names each paired air unit as it links (before its
            // pictures): the screen keeps each one's camera rate.
            if (const unsigned peer = unsigned(settings.get(radio::setting::ar8030_last_peer)); peer != screen_source) {
                screen_source = peer;
                char id[16];
                std::snprintf(id, sizeof id, "%08X", peer);
                if (peer) receiver.screen->set_source(id);
            }
            const auto video = receiver.screen->video_stats();
            // The live decoder's last picture, or the screen's last one put up:
            // strips are decoded by the joiner's own decoders while the live
            // one lets go, so only the screen sees those.
            model.backend.media.video_stamp_us = std::max(receiver.decoder->last_frame_us(), video.stamp_us);
            // Decoded pictures the display drops (another size) are no video
            // on the screen: the idle status shows, not RECEIVING VIDEO.
            if(video.rejected_us && now>=video.rejected_us && now-video.rejected_us<2000000)
                model.backend.media.video_stamp_us=0;
            model.backend.video = {video.stamp_us, video.width, video.height, video.fps, video.latency_ms};
            const auto state = radio_model.radio().state();
            auto &telemetry = model.backend.vrx;
            // The receiver's SoC temperature (fpvOS ar9311_temp, hwmon), once
            // a second; looked for again every 10 s while it is not there.
            // Its supply too, where the board's device tree names the ADC
            // channel: ar9311_temp's in0_input (Ascent VRX), or vin_hwmon's
            // (P1 ground units), millivolts; RX SUPPLY on the HUD.
            // Video buffers a stall or a relink filled go back to the kernel
            // once free again; steady video cycles through the first few.
            if(now>=pool_trim_next) {pool_trim_next=now+5000000;video_pool::trim(8);}
            if(now>=temperature_next) {
                temperature_next=now+1000000;
                if(temperature_path.empty() && now>=temperature_search) {
                    temperature_search=now+10000000;
                    std::error_code ec;
                    for(const auto& entry:std::filesystem::directory_iterator("/sys/class/hwmon",ec)) {
                        std::ifstream name(entry.path()/"name");std::string text;
                        if(!std::getline(name,text)) continue;
                        if(text=="ar9311_temp") {
                            temperature_path=(entry.path()/"temp1_input").string();
                            if(supply_path.empty() && std::filesystem::exists(entry.path()/"in0_input",ec))
                                supply_path=(entry.path()/"in0_input").string();
                        }
                        // the P1 ground units: the ADC's own driver, behind its divider (iio-hwmon)
                        if(text=="vin_hwmon") supply_path=(entry.path()/"in0_input").string();
                    }
                }
                long millidegrees=0;
                std::ifstream input(temperature_path);
                if(!temperature_path.empty() && (input>>millidegrees) && millidegrees>-40000 && millidegrees<150000) {
                    telemetry.cpu_temperature_x100=int(millidegrees/10);telemetry.local_stamp_us=now;
                } else {
                    telemetry.cpu_temperature_x100=kestrel_ui::Telemetry::unavailable;
                    if(!temperature_path.empty()) temperature_path.clear();
                    supply_path.clear();
                }
                // Codec Clock raised: log this unit's temperature every
                // 10 s with the soak peak and raised seconds, revert
                // the local decoder to 300 MHz at 100 C, latched until
                // the setting changes (the air unit does the same for
                // its encoder; base/thermal_soak.hpp, run 45).
                {
                    static ThermalSoak soak;
                    // Run99: goggle-600 is session-only, so the
                    // thermal watch reads the commanded session
                    // MHz, not only the persisted downgrade.
                    const int cc_cmd=std::max(
                        codec_clock_split::goggle_mhz(codec_clock_split::migrate(settings.get(radio::setting::ar8030_codec_clock)).state),
                        decode_defer::codec_clock_mhz().load());
                    const int cc_actual=decode_defer::codec_clock_actual_mhz().load();
                    const int cc_retained=decode_defer::codec_clock_retained().load();
                    const int cc=std::max({cc_cmd,cc_actual>300?cc_actual:0,cc_retained});  // DEFAULT retained raised still thermal-watched
                    const bool temp_ok=telemetry.cpu_temperature_x100>0;
                    if(soak.reverted() && cc_actual>300) soak.reset_latch();  // re-pick generation: hot re-raise re-reverts
                    switch(soak.tick(cc,temp_ok,temp_ok?telemetry.cpu_temperature_x100:0)) {
                    case ThermalSoak::Action::Revert:
                        { bool ok=false; int rb=-1;
                          if(FILE *f=fopen("/sys/module/wave5/parameters/codec_clock_mhz","w")) { fprintf(f,"300\n"); ok=fclose(f)==0; }
                          if(ok) if(FILE *rf=fopen("/sys/module/wave5/parameters/codec_clock_mhz","r")) { if(fscanf(rf,"%d",&rb)!=1) rb=-1; fclose(rf); }
                          decode_defer::codec_clock_actual_mhz().store(ok?rb:-1,std::memory_order_relaxed);
                          if(!ok||rb!=300) soak.retry_revert();  // refused: retry next tick, never latch silent
                          if(ok&&rb==300) {
                              // Run99: thermal revert persists
                              // (downgraded state) + menu REVERTED,
                              // so next boot does not re-raise.
                              // Session state, not persisted:
                              // goggle-600 persists downgraded,
                              // so settings alone would lose the
                              // air half of state 5 here.
                              const int persisted_state=codec_clock_split::migrate(settings.get(radio::setting::ar8030_codec_clock)).state;
                              const int goggle_session=decode_defer::codec_clock_mhz().load();
                              const bool air_raised=codec_clock_split::air_mhz(persisted_state)==500;
                              const int cur=goggle_session==600 ? (air_raised?5:4)
                                  : goggle_session==500 ? (air_raised?3:1)
                                  : persisted_state;
                              const int down=codec_clock_split::thermal_downgraded_state(cur);
                              settings.set(radio::setting::ar8030_codec_clock, codec_clock_split::persisted(down));
                              const bool flushed=settings.flush();
                              codec_clock_split::thermal_reverted().store(true);
                              printf("codec clock thermal revert persisted: state %s -> %s flush=%d (re-pick to re-apply)\n",
                                     codec_clock_split::name(cur), codec_clock_split::name(down), flushed);
                          }
                          if (!g_codec_land.was_held) {
                              g_codec_land.last_landed=codec_clock_split::air_mhz(
                                  codec_clock_split::migrate(settings.get(radio::setting::ar8030_codec_clock)).state);
                              g_codec_land.known=true;
                              receiver.screen->note_pipeline_config_change(2);
                          }
                          printf("codec clock goggle %d MHz at %d.%02d C: thermal revert write %s readback %d MHz (re-pick setting to re-apply, peak %d.%02d C after %d s raised)\n",cc,telemetry.cpu_temperature_x100/100,telemetry.cpu_temperature_x100%100,ok?"ok":"REFUSED actual-unknown",rb,soak.peak_x100()/100,soak.peak_x100()%100,soak.raised_s()); }
                        break;
                    case ThermalSoak::Action::Log:
                        printf("codec clock goggle actual %d MHz%s, goggle SoC %d.%02d C (peak %d.%02d C, %d s raised)\n",decode_defer::codec_clock_actual_mhz().load(),soak.reverted()?" (reverted from the setting)":"",telemetry.cpu_temperature_x100/100,telemetry.cpu_temperature_x100%100,soak.peak_x100()/100,soak.peak_x100()%100,soak.raised_s());
                        break;
                    case ThermalSoak::Action::LogUnavailable:
                        printf("codec clock goggle %d MHz: goggle SoC temperature unavailable for %d s - the 100 C revert is blind for goggle end (%d s raised; re-warns on the 10 s cadence while blind)\n",cc,soak.blind_s(),soak.raised_s());
                        break;
                    case ThermalSoak::Action::None:
                        break;
                    }
                }
                long millivolts=0;
                std::ifstream supply(supply_path);
                telemetry.voltage_mv = !supply_path.empty() && (supply>>millivolts) && millivolts>0 && millivolts<60000
                    ? int(millivolts) : 0;
            }
            telemetry.stamp_us = state.link.last_update_ms * 1000;
            telemetry.connected = state.link.active && state.link.state == gnd::kLinkUp;
            { static bool was_connected=false;
              if(telemetry.connected && !was_connected)
                { const int settle=settings.get(display::setting::clock_lock_fast_settle);
                  const int beam=settings.get(display::setting::beam_race);
                  const int codec=codec_clock_split::migrate(settings.get(radio::setting::ar8030_codec_clock)).state;
                  printf("link-up settings: beam=%d phase=%+d(persisted) late-target=%d%%(persisted,commanded;running-offset-in-late-line) auto=deleted estimator=current settle=%d camlock=pruned tear-fallback=%d tear-hold=%d span-target=deleted osd=%d commit-lead=2000-fixed slack-constant=4000 no-walk slack-target=%d strips=%d early=%d(persisted-dial,commanded) codec-clock=%s(air-cmd-%dMHz,goggle-cmd-%dMHz,goggle-actual-%dMHz,air-held-if-no-codecclock-capability) bytecap=%s(%d,commanded) geometry=standard(5/4/4/4,joins320/576/832,coded336/288/288/264,overlap-profile=%d(0=16,1=8,2=0,commanded),loop-on,row-bits) (commanded/saved, not running; settings record + air record are running truth)\n",
                  beam, session_phase_ms, session_late_pct, settle,
                  settings.get(display::setting::tear_fallback),
                  settings.get(display::setting::tear_hold),
                  settings.get(display::setting::osd_overlay),
                  settings.get(display::setting::slack_target_us),
                  settings.get(radio::setting::ar8030_strips),
                  settings.get(radio::setting::ar8030_early_strip_frac),
                  codec_clock_split::name(codec),codec_clock_split::air_mhz(codec),codec_clock_split::goggle_mhz(codec),decode_defer::codec_clock_actual_mhz().load(),
                  settings.get(radio::setting::ar8030_byte_cap)==2?"HARD":settings.get(radio::setting::ar8030_byte_cap)==1?"SOFT":"OFF",
                  settings.get(radio::setting::ar8030_byte_cap),
                  settings.get(radio::setting::ar8030_strip_overlap));
                  printf("phase ownership: CURRENT/SCHED trim owns slope/inner phase to constant 4ms target; Late Target (armed TEAR Phase0) sole slow offset mover; severe/degraded only suspends racing, never moves the 4ms base; one offset candidate pulse, step-aware history retained, no ACQUIRE on jump; manual Phase bench override disarms Late; AUTO/Span/slack-walk tightening deleted; Camera Lock pruned; air-LSQ period feeds capture base, skew shadow\n"); }
              was_connected=telemetry.connected; }
            // The video arrives on RX; link.mcs is this receiver's uplink TX MCS.
            telemetry.mcs = telemetry.connected ? state.link.rx_mcs_val : -1;
            telemetry.frequency_mhz = state.link.tx_freq;
            flight_controller.set_motion_wanted(model.dynamic>0 && telemetry.link_valid(now));
            if(model.dynamic && telemetry.link_valid(now) && model.backend.media.video_fresh(now) && !model.menu_open) {
                constexpr float scale[]={0,.5f,1,3};bool moving=false;
                flight_controller.get_hud_offset(model.backend.hud_dx,model.backend.hud_dy,model.backend.hud_bank,scale[model.dynamic],moving);
            } else {
                flight_controller.reset_hud_motion();model.backend.hud_dx=model.backend.hud_dy=model.backend.hud_bank=0;
            }
            if(telemetry.link_valid(now)) {
                // rx_mcs_val is the radio's index: the MCS it names is two under it.
                char details[128];std::snprintf(details,sizeof(details),"%.0f us / %s / %s MHz / MCS %d",state.link.frame_us,
                    state.link.frame_mode_asked==2?"SHORT":"STANDARD",gnd::bw_step_label(state.link.bw_step),ar_mcs_label(state.link.rx_mcs_val));
                model.backend.radio_debug=details;
                { std::string ps=receiver.screen->phase_status(); if(!ps.empty()) model.backend.radio_debug += " | "+ps; }
            } else model.backend.radio_debug="";
            // Native ranging is metres; the legacy raw field is not reused.
            telemetry.distance_raw = kestrel_ui::Telemetry::unavailable;
            model.backend.service.connected = o.radio;
            model.backend.service.provider_connected = telemetry.fresh(now);
            controls.update(model.backend, now);
            {   // Run101: capability landing config-resets only
                // when the commanded value actually changed
                // since last landing (Alex: settings assumed
                // constant until an update changes them; link
                // drop/return alone resets nothing).
                auto held=[&](const char* id){
                    auto it=model.backend.controls.find(id);
                    return it==model.backend.controls.end() ||
                           it->second.reason.find("HELD")!=std::string::npos; };
                const bool eh=held("Early Strip"), ch=held("Codec Clock");
                static uint32_t seen_restart_n=0;
                const uint32_t restart_n=radio_model.air_unit().state().restart_n;
                if(restart_n!=seen_restart_n){ seen_restart_n=restart_n;
                    g_early_land.invalidate(); g_codec_land.invalidate();
                    printf("display: air restarted - landing trackers invalidated\n"); }
                const int early_val=settings.get(radio::setting::ar8030_early_strip_frac);
                const int codec_val=codec_clock_split::air_mhz(
                    codec_clock_split::migrate(settings.get(radio::setting::ar8030_codec_clock)).state);
                static bool early_was_held=true, codec_was_held=true;
                if(g_early_land.observe(eh,early_val)){ receiver.screen->note_pipeline_config_change(4);
                    printf("display: early strip landed changed %d - config reset\n",early_val); }
                else if(early_was_held && !eh)
                    printf("display: early strip landed same %d assumed constant - no config reset\n",early_val);
                if(g_codec_land.observe(ch,codec_val)){ receiver.screen->note_pipeline_config_change(2);
                    printf("display: codec clock landed changed air %dMHz - config reset\n",codec_val); }
                else if(codec_was_held && !ch && codec_val!=0)
                    printf("display: codec clock landed same air %dMHz assumed constant - no config reset\n",codec_val);
                early_was_held=eh; codec_was_held=ch;
                { const bool oh=held("Strip Overlap"), bh=held("Byte Cap");
                  const int ov=settings.get(radio::setting::ar8030_strip_overlap);
                  const int bv=settings.get(radio::setting::ar8030_byte_cap);
                  if(g_overlap_land.observe(oh,ov)){ receiver.screen->note_pipeline_config_change(11);
                      printf("display: strip overlap landed changed profile %d - config reset\n",ov); }
                  { // Run104 L16: overlap running echo from strip
                    // headers vs commanded profile; >2 s mismatch
                    // is a loud wiring fault. Applicable only
                    // linked+capable (not HELD) with strips>1
                    // (air stamps 0 for one strip by construction)
                    // and a fresh (<2 s) header observation.
                    static radio::OverlapEcho overlap_echo;
                    const int64_t obs_us=radio::overlap_observed_us().load();
                    const bool fresh=obs_us>0 && (int64_t)now-obs_us<2000000;
                    // Observed strip mode, not the setting
                    // (adversarial N2): whole-picture / air
                    // clamped to 1 strip stamps ov=0 by
                    // construction and must not fault.
                    const bool applicable=!oh &&
                        radio::overlap_observed_strips().load()>1;
                    const auto ev=overlap_echo.check(applicable,ov,
                        fresh?radio::overlap_observed_rows().load():-1,
                        (int64_t)now);
                    if(ev==radio::OverlapEcho::Event::Fault)
                        printf("display: strip overlap COMMANDED profile %d (%d rows) != RUNNING %d rows (strip header) mismatch >2 s - WIRING FAULT delivery-blocking\n",
                               ov,radio::overlap_rows_for_profile(ov),
                               radio::overlap_observed_rows().load());
                    else if(ev==radio::OverlapEcho::Event::Recovered)
                        printf("display: strip overlap echo recovered - running %d rows matches commanded profile %d or held/no-evidence\n",
                               radio::overlap_observed_rows().load(),ov); }
                  if(g_bytecap_land.observe(bh,bv)){ receiver.screen->note_pipeline_config_change(13);
                      printf("bytecap mode change: t=%.1f commanded %s (%d) landed - segment OFF/SOFT/HARD A/B here\n",
                             now/1e6, bv==2?"HARD":bv==1?"SOFT":"OFF", bv); } }
                static int seen_link_fallback_rung=-2; static uint64_t last_fallback_inform=0;
                static int pending_fallback_rung=-1, informed_rung=-2;
                const int rr=radio_model.encoder().state().link_fallback_rung;
                if(rr!=seen_link_fallback_rung){
                    // Run103: defer-not-drop inside 5 s coalesce -
                    // latest rung informs once window opens; a flip
                    // back to the informed rung (or OFF) cancels.
                    if(seen_link_fallback_rung!=-2 && rr>=0 && rr!=informed_rung)
                        pending_fallback_rung=rr;
                    else pending_fallback_rung=-1;
                    seen_link_fallback_rung=rr; }
                if(pending_fallback_rung>=0 && now-last_fallback_inform>=5000000){
                    receiver.screen->note_link_fallback_step(pending_fallback_rung);
                    informed_rung=pending_fallback_rung;
                    last_fallback_inform=now; pending_fallback_rung=-1; }
            }
            auto& screen_control=model.backend.controls["screen_mode"];
            screen_control={}; screen_control.known=true; screen_control.enabled=true;
            screen_control.value=mode.current.id();
            if(mode.pending) {
                screen_control.action=true;
                screen_control.text="KEEP " + model.screen_mode;
                screen_control.reason="Press OK to keep. Reverting in " + std::to_string((mode.deadline-now+999999)/1000000) + " seconds.";
            } else {
                screen_control.text=model.screen_mode;
                screen_control.choices=screen_choices;
                if(screen_control.choices.size()<2) screen_control.reason="Additional modes require compatible firmware, monitor and compiled assets.";
            }
            auto& beam_control=model.backend.controls["beam_race"];
            beam_control={}; beam_control.known=true; beam_control.enabled=true;
            beam_control.value=settings.get(display::setting::beam_race);
            beam_control.text=beam_control.value == 2 ? "TEAR" : beam_control.value ? "ON" : "OFF";
            beam_control.choices={{0,"OFF"},{1,"ON"},{2,"TEAR"}};
            auto& slack_control=model.backend.controls["slack_target"];
            slack_control={}; slack_control.known=true;
            // Whole-picture only (run 36): while racing the beam
            // target runs instead; disable with the reason rather
            // than letting the row look live.
            slack_control.enabled=settings.get(display::setting::beam_race)==0;
            if(!slack_control.enabled)
                slack_control.reason="Slack Target applies with Beam Racing off; racing uses the beam target.";
            slack_control.value=settings.get(display::setting::slack_target_us);
            slack_control.text=slack_control.value == 4000 ? "4 ms" : "7 ms";
            slack_control.choices={{7000,"7 ms"},{4000,"4 ms"}};
            auto& fast_settle_control=model.backend.controls["fast_settle"];
            fast_settle_control={}; fast_settle_control.known=true; fast_settle_control.enabled=true;
            fast_settle_control.value=2;  // pinned SCHED, stored value rewritten at startup
            fast_settle_control.text="SCHED";
            fast_settle_control.choices={{2,"SCHED"}};
            fast_settle_control.reason="Pinned SCHED (run96): STANDARD/FAST live choices deleted.";
            auto& debug_control=model.backend.controls["debug"];
            debug_control={}; debug_control.known=true; debug_control.enabled=true;
            debug_control.value=settings.get(hud::setting::hud_debug)?1:0;
            // Persistent HUD fault (run111 C22): commanded ON but
            // SD log / air sidecar not writing stays visible in
            // the row value until writing resumes.
            { const bool sd_fault=debug_control.value&&!sd_log::writing();
              const bool air_fault=debug_control.value&&!sd_fault&&air_log::faulted();
              debug_control.text=!debug_control.value?"OFF":
                  sd_fault?"ON FAULT SD":air_fault?"ON FAULT AIR LOG":"ON";
              debug_control.reason=sd_fault?
                  "FAULT: SD log commanded ON but NOT WRITING (retrying; check card mount/space). Air stream not commanded until writing resumes.":
                  air_fault?
                  "FAULT: air log sidecar commanded but NOT WRITING (capped/faulted; stream disabled until writing resumes).":
                  "SD log + air log streamed to <log>.air.log sidecar when the air supports it (logstream=1) and the sidecar can write; OFF closes both."; }
            debug_control.choices={{0,"OFF"},{1,"ON"}};
            auto& phase_target_control=model.backend.controls["phase_target"];
            phase_target_control={}; phase_target_control.known=true;
            // TEAR front-buffer only (run 36): gated/OFF ignore
            // the dial, so the row disables with the reason
            // instead of looking live (the log already read
            // ignored-gated).
            phase_target_control.enabled=settings.get(display::setting::beam_race)==2;
            phase_target_control.reason=phase_target_control.enabled ?
                "Persisted across power cycles; extremes escape-zone/non-settling." :
                "Phase Target (bench) applies in TEAR front-buffer mode only.";
            phase_target_control.value=session_phase_ms;
            phase_target_control.text=(phase_target_control.value > 0 ? "+" : "") +
                std::to_string(phase_target_control.value) + " ms";
            phase_target_control.choices.clear();
            for(int ms=display::kPhaseTargetMinMs; ms<=display::kPhaseTargetMaxMs; ++ms)
                phase_target_control.choices.push_back(
                    {ms, (ms > 0 ? "+" : "") + std::to_string(ms) + " ms"});
            auto& late_control=model.backend.controls["late_target"];
            late_control={}; late_control.known=true;
            late_control.enabled=settings.get(display::setting::beam_race)==2;
            late_control.reason=late_control.enabled ?
                "Persisted, default OFF; manual Phase 0 mutually exclusive; holds on pulse/missing-heavy." :
                "Late strips applies in TEAR front-buffer mode only.";
            // Running truth: screen may watchdog/link-loss disarm.
            session_late_pct=settings.get(display::setting::late_target_pct);
            late_control.value=session_late_pct;
            { char lb[64];
              std::snprintf(lb,sizeof(lb),"Late strips %d%% ARMED off %+.1fms",
                  session_late_pct,
                  receiver.screen->late_target_offset_us()/1000.0);
              late_control.text=session_late_pct==0 ? "Late strips OFF" :
                  receiver.screen->late_target_pct()==0 ? "DISARMED (watchdog, re-pick)" : lb; }
            late_control.choices={{0,"Late strips OFF"},{1,"Late strips 1%"},{2,"Late strips 2%"},{5,"Late strips 5%"}};
            auto& tear_fallback_control=model.backend.controls["tear_fallback"];
            tear_fallback_control={}; tear_fallback_control.known=true;
            tear_fallback_control.enabled=settings.get(display::setting::beam_race)!=0;
            if(!tear_fallback_control.enabled)
                tear_fallback_control.reason="Tear Fallback applies while beam racing.";
            tear_fallback_control.value=settings.get(display::setting::tear_fallback) != 0 ? 1 : 0;
            tear_fallback_control.text=tear_fallback_control.value ? "ON" : "OFF";
            tear_fallback_control.choices={{0,"OFF"},{1,"ON"}};
            auto& tear_hold_control=model.backend.controls["tear_hold"];
            tear_hold_control={}; tear_hold_control.known=true;
            tear_hold_control.enabled=settings.get(display::setting::beam_race)==2;
            if(!tear_hold_control.enabled)
                tear_hold_control.reason="Strip Hold applies in TEAR front-buffer mode only.";
            tear_hold_control.value=settings.get(display::setting::tear_hold) != 0 ? 1 : 0;
            tear_hold_control.text=tear_hold_control.value ? "ON" : "OFF";
            tear_hold_control.choices={{0,"OFF"},{1,"ON"}};
            auto& osd_overlay_control=model.backend.controls["osd_overlay"];
            osd_overlay_control={}; osd_overlay_control.known=true;
            osd_overlay_control.enabled=true;
            osd_overlay_control.value=settings.get(display::setting::osd_overlay) != 0 ? 1 : 0;
            osd_overlay_control.text=osd_overlay_control.value ? "ON" : "OFF";
            osd_overlay_control.choices={{0,"OFF"},{1,"ON"}};
            auto& dvr_mode_control=model.backend.controls["dvr_mode"];
            dvr_mode_control={}; dvr_mode_control.known=true; dvr_mode_control.enabled=true;
            dvr_mode_control.value=int(stream_mode());
            dvr_mode_control.text=dvr_mode_control.value==1 ? "STRIP TRACKS" : "WHOLE PICTURE";
            dvr_mode_control.choices={{0,"WHOLE PICTURE"},{1,"STRIP TRACKS"}};
            // The beam interaction, said plainly in the menu: a
            // whole-picture recording asks the air unit off strips, so
            // beam racing is off and latency is up for as long as it
            // runs; strip tracks keep both and join afterwards.
            dvr_mode_control.reason=dvr_mode_control.value==1
                ? "Records each strip as its own track: strips and beam racing stay on while recording. Combine or export afterwards to join them."
                : "Records whole pictures: the air unit leaves strips while recording, so beam racing is off and latency is up until it stops. Strip tracks keep beam racing.";
            if(backlight.available()) {
                // As last read or written; nothing here polls sysfs every frame.
                const auto level=platform::backlight_nearest(backlight.raw(),backlight.max());
                auto& brightness_control=model.backend.controls["brightness"];
                brightness_control={}; brightness_control.known=true; brightness_control.enabled=true;
                brightness_control.value=level.percent;
                brightness_control.text=std::to_string(level.percent)+"%";
                brightness_control.choices=brightness_choices;
            }

            const auto exporting=exporter->state();
            model.backend.export_busy=exporting.busy;model.backend.export_percent=exporting.percent;
            model.backend.export_file=exporting.file;model.backend.export_message=exporting.message;
            auto& export_control=model.backend.controls["recording_export"];
            export_control={};export_control.known=true;export_control.action=true;
            export_control.enabled=!exporting.busy && export_available;
            auto& combine_control=model.backend.controls["recording_combine"];
            combine_control={};combine_control.known=true;combine_control.action=true;
            combine_control.enabled=!exporting.busy && combine_available;
            if(model.gallery_action_name!=gallery_action_checked) {
                gallery_action_checked=model.gallery_action_name;
                gallery_action_strip_tracks=gallery_action_checked.empty() ? false :
                    dvr_lib::is_strip_tracks(o.recordings+"/"+gallery_action_checked);
            }
            model.backend.gallery_action_strip_tracks=gallery_action_strip_tracks;
            if(exporting.revision!=export_revision){export_revision=exporting.revision;model.feedback=exporting.message;}
            region_menu.update(model.backend);
            channel_menu.update(model.backend,now,model.channel_open);
            if(!playback_checked || now-playback_checked>=250000) {
                const bool was_busy=playback.busy;
                const auto deletion_revision=playback.deletion_revision;
                playback=player.state();playback_checked=now;
                model.backend.recordings.clear();
                for(const auto& clip:playback.recordings)model.backend.recordings.push_back({clip.name,clip.size});
                model.gallery_selected=std::clamp(model.gallery_selected,0,std::max(0,int(playback.recordings.size())-1));
                if(playback.deletion_revision!=deletion_revision && model.scene==kestrel_ui::SceneMode::GalleryBrowse)
                    model.feedback=playback.deletion_message;
                if(was_busy && !playback.busy && model.scene==kestrel_ui::SceneMode::GalleryPlayback) {
                    controller.set_scene(kestrel_ui::SceneMode::GalleryBrowse);
                    model.feedback=playback.error.empty()?"Playback finished":playback.error;
                }
            }
            model.backend.media.playback_known=true;model.backend.media.playing=playback.playing;
            model.backend.media.playback_id=playback.file;
            model.backend.playback_busy=playback.busy;model.backend.playback_paused=playback.paused;
            model.backend.playback_seeking=playback.seeking;
            model.backend.playback_position_us=playback.seeking?playback.seek_target_us:playback.position_us;
            model.backend.playback_duration_us=playback.duration_us;
            model.backend.playback_error=playback.error;
            auto& gallery=model.backend.controls["gallery"];gallery={};gallery.known=true;gallery.enabled=true;gallery.action=true;
            gallery.text=std::to_string(playback.recordings.size())+" RECORDINGS";
            { static int degraded_hold_sent = -1;
              const int hold = 5;  // degraded hold 5 s at every rung (was 30 off R2)
              if (hold != degraded_hold_sent) { degraded_hold_sent = hold; receiver.screen->set_degraded_hold_s(hold); } }
            // The one recording state the menu reads: the stream
            // recorder's.
            auto recording=recorder.state();
            // The recordings' folder is listed when someone looks at it (the
            // menu or the gallery opens) or a recording starts or is saved,
            // not twice a second from boot.
            { static uint64_t rec_empty_since=0; static bool rec_empty_warned=false; static std::string rec_empty_error;
              if(any_recording() && recording.frames==0) {
                  if(!rec_empty_since) rec_empty_since=now;
                  if(!rec_empty_warned && now-rec_empty_since>10000000) {
                      rec_empty_warned=true;
                      printf("dvr: EMPTY RECORDING watchdog - recording 10s frames=0 file=%s mode=%d STOP-only error\n",recording.file.c_str(),int(stream_mode()));
                      rec_empty_error="Recording empty 10s - no frames written, stop and check storage/link";
                  }
              } else { rec_empty_since=0; if(!any_recording()){rec_empty_warned=false;rec_empty_error.clear();} }
              if(!rec_empty_error.empty() && recording.error.empty()) recording.error=rec_empty_error; }
            const bool browsing=model.menu_open || model.scene==kestrel_ui::SceneMode::GalleryBrowse;
            // OSD Overlay effective state (run 69): the setting,
            // forced on in any UI scene so the menu/gallery are
            // always reachable (display/osd_overlay.hpp).
            receiver.screen->set_osd_overlay(display::osd_overlay_effective(
                settings.get(display::setting::osd_overlay) != 0,
                model.menu_open || model.scene != kestrel_ui::SceneMode::Live));
            const int listed_state=(recording.recording?1:0)|(recording.finishing?2:0);
            if((browsing && !was_browsing) || listed_state!=recording_listed) player.refresh();
            was_browsing=browsing; recording_listed=listed_state;
            const auto thumbnail_id=recording.recording && recording.frames?recording.file:std::string();
            if(thumbnail_id!=thumbnail_session) {
                thumbnails.cancel();thumbnail_session=thumbnail_id;
                if(!thumbnail_id.empty())thumbnails.arm(std::filesystem::path(recording.file).filename().string(),now);
            }
            if(model.scene==kestrel_ui::SceneMode::GalleryBrowse) {
                const int first=std::max(0,model.gallery_selected)/6*6;
                for(int i=0;i<int(model.backend.recordings.size());++i) {
                    auto& clip=model.backend.recordings[i];
                    clip.thumbnail=i>=first && i<first+6?thumbnails.get(clip.name,320*screen_h/1080,180*screen_h/1080):nullptr;
                }
            }
            model.backend.media.recording_known=true; model.backend.media.recording=recording.recording;
            model.backend.media.recording_id=recording.file;
            auto& rec=model.backend.controls["record"]; rec={};rec.known=true;rec.action=true;
            rec.enabled=any_recording() || (!playback.busy && recording.storage_ready && model.backend.media.video_fresh(now));
            rec.text=any_recording()?"STOP":recording.finishing?"SAVING":"START";
            rec.reason=!recording.error.empty()?recording.error
                : stream_mode()==dvr::setting::StreamMode::Whole && settings.get(display::setting::beam_race)!=0
                    && settings.get(radio::setting::ar8030_strips)>=2
                ? "Records the received video without re-encoding. Whole-picture mode: beam racing is off while it runs - strip tracks keep it."
                : "Records the received video without re-encoding.";
            auto& folder=model.backend.controls["folder"];folder={};folder.known=true;folder.text=o.recordings;
            {
                const bool dvr_tab=model.menu_open && model.side==0 && model.tab==4;
                if(dvr_tab && !was_dvr_tab && !formatting) format_info=dvr::format_card::check();
                was_dvr_tab=dvr_tab;
                // Armed only while its row stays selected: leaving it, the tab
                // or the menu takes the first press back.
                if(format_armed_until && (!dvr_tab || model.tab!=format_armed_tab || model.selected!=format_armed_row))
                    format_armed_until=0;
                // The format ended while we kept running (the helper leaves a
                // receiver up when nothing of its own is on the card), or failed
                // before it stopped us: said, the row usable again, the gallery
                // listing the new card.
                if(formatting && now>=format_poll) {
                    format_poll=now+500000;
                    const std::string result=dvr::format_card::take_result();
                    if(!result.empty()) {
                        formatting=false;format_info=dvr::format_card::check();start_notice=result;
                        player.refresh();playback_checked=0;
                    }
                }
                const bool armed=now<format_armed_until;
                auto& fmt=model.backend.controls["format_card"];fmt={};fmt.known=true;fmt.action=true;
                fmt.enabled=format_info.ok && !formatting;
                fmt.text=formatting?"FORMATTING":armed?"ENTER: ERASE ALL":"ENTER: FORMAT";
                fmt.reason=format_info.ok?"Erases the "+format_info.text+" and makes it one exFAT partition for recordings. "
                    "Settings and pairing are kept.":format_info.text+".";
            }
            auto& space=model.backend.controls["space"];space={};space.known=true;
            space.text=std::to_string(recording.free_bytes/(1024*1024))+" MiB";
            space.reason=recording.storage_ready?"":"Storage unavailable or less than 64 MiB free.";
            input.poll(controller, now);
            // A notice opens the menu with it - but not over the picture in
            // flight: armed, the last one waits, and shows once disarmed.
            auto notice = [&](const char* text) {
                printf("panel: %s\n", text);
                if (controller.armed(now)) { held_notice = text; return; }
                // Over the gallery it is said there: opening the menu would
                // leave a recording playing behind it with no way to stop it.
                const bool gallery = model.scene == kestrel_ui::SceneMode::GalleryBrowse ||
                                     model.scene == kestrel_ui::SceneMode::GalleryPlayback;
                if (!model.menu_open && !gallery) controller.open_menu();
                model.feedback = text;
                ++model.menu_version;
            };
            if (!held_notice.empty() && controller.arm_state(now) == 0) {
                const std::string text = std::move(held_notice);
                held_notice.clear();
                notice(text.c_str());
            }
            if (!start_notice.empty() && !controller.armed(now)) {
                const std::string text = std::move(start_notice);
                start_notice.clear();
                notice(text.c_str());
            }
            const std::string unsupported=video.rejected_us ?
                std::to_string(video.rejected_width)+"x"+std::to_string(video.rejected_height) : std::string();
            if(unsupported!=unsupported_video) {
                unsupported_video=unsupported;
                if(!unsupported.empty()) notice(("Video "+unsupported+" cannot be shown on this screen").c_str());
            }
            if(recording.telemetry_error!=telemetry_error) {
                telemetry_error=recording.telemetry_error;
                if(!telemetry_error.empty()){notice(telemetry_error.c_str());panel->beep(platform::PanelTone::Failure);}
            }
            if(recording.error!=recording_error) {
                recording_error=recording.error;
                if(!recording_error.empty()) {notice(recording_error.c_str());panel->beep(platform::PanelTone::Failure);}
            }
            for (const auto& event : panel->take()) {
                if (event.repeat && !model.key_repeat) continue;
                printf("panel: key=%s%s\n", bsp::ascent_panel::name(event.key), event.repeat ? " repeat" : "");
                if (event.key == platform::PanelKey::Rec) {
                    if(event.repeat)continue;
                    if(model.scene==kestrel_ui::SceneMode::GalleryBrowse) {
                        controller.key(kestrel_ui::Key::Record);panel->beep();continue;
                    }
                    // Recording cannot start during playback.
                    if(model.scene==kestrel_ui::SceneMode::GalleryPlayback) continue;
                    try {model.feedback=controller.apply_receiver("record",0);panel->beep();}
                    catch(const std::exception& e) {notice(e.what());panel->beep(platform::PanelTone::Failure);}
                } else if (event.key == platform::PanelKey::Upgrade) {
                    notice("Button-triggered upgrade is not available yet");
                    panel->beep(platform::PanelTone::Failure);
                } else if (event.key == platform::PanelKey::Link) {
                    // The over-video bind overlay (model.bind_state) shows the
                    // progress; the bind button must not open the menu.
                    if (o.radio && o.link.replay_path.empty()) {
                        radio_model.radio().bind();
                        printf("panel: bind button -> binding\n");
                        panel->beep();
                    } else {
                        notice("Binding requires a running radio");
                        panel->beep(platform::PanelTone::Failure);
                    }
                } else {
                    kestrel_ui::Key key;
                    if (kestrel_ui::parse_key(bsp::ascent_panel::name(event.key), key)) {
                        controller.key(key, event.repeat);
                        if (!event.repeat) panel->beep();
                    }
                }
            }
            // The bind overlay draws from these; it replaces the menu notices
            // so binding never pops the menu over the video.
            status_led.set(platform::receiver_status(
                !recording.error.empty() || !unsupported_video.empty(),
                state.bind_state == gnd::BIND_RUNNING,
                model.backend.media.video_fresh(now), recording.recording));
            model.bind_state = state.bind_state;
            model.bind_secs_left = state.bind_secs_left;
            model.bind_peer = state.bind_peer;
            // Which unit linked, with more than one paired: once for each other
            // unit, not at every dropout.
            // One the radio does not name is said to be that, at each such link:
            // it flies on nobody's settings.
            if (state.linked_unnamed != unnamed_unit) {
                unnamed_unit = state.linked_unnamed;
                if (unnamed_unit) {
                    named_unit = 0;
                    model.linked_peer = 0;
                    model.linked_unnamed = true;
                    model.paired_count = state.paired_count;
                    model.linked_until_us = kestrel_ui::monotonic_us() + 6000000;
                    panel->beep(platform::PanelTone::Notice);
                }
            }
            if (state.linked_peer && state.linked_peer != named_unit) {
                named_unit = state.linked_peer;
                if (state.paired_count > 1) {
                    model.linked_peer = state.linked_peer;
                    model.linked_unnamed = false;
                    model.paired_count = state.paired_count;
                    model.linked_other = state.linked_other;
                    model.linked_until_us = kestrel_ui::monotonic_us() + 6000000;
                    if (state.linked_other) panel->beep(platform::PanelTone::Notice);
                }
            }
            if (state.bind_state != previous_bind) {
                previous_bind = state.bind_state;
                ++model.menu_version;
                switch (state.bind_state) {
                case gnd::BIND_RUNNING:
                    printf("panel: binding (press LINK again to cancel)\n");
                    panel->beep(platform::PanelTone::Notice); break;
                case gnd::BIND_OK:
                    printf("panel: binding succeeded\n");
                    panel->beep(platform::PanelTone::Success); break;
                case gnd::BIND_FAILED:
                    printf("panel: binding failed\n");
                    panel->beep(platform::PanelTone::Failure); break;
                case gnd::BIND_IDLE: printf("panel: binding ended\n"); break;
                default: break;
                }
            }
            const auto ui_now = kestrel_ui::monotonic_us();
            controller.tick(ui_now);
            if(recorder.is_recording()) {
                try {recorder.set_telemetry(app::record_hud(controller,model,ui_now));}
                catch(const std::exception& e) {
                    recorder.set_telemetry(std::make_shared<media::TelemetrySample>());
                    fprintf(stderr,"telemetry snapshot: %s\n",e.what());
                }
            }
            model.backend.playback_hud.reset();model.backend.playback_osd_fresh=false;
            model.backend.playback_dx=model.backend.playback_dy=model.backend.playback_bank=0;
            model.backend.playback_warning=0;model.backend.playback_clock.clear();
            model.backend.playback_telemetry_error=playback.telemetry_error;
            if(playback.playing && !playback.seeking && video.stamp_us>=playback.started_us && video.pts_us>=playback.present_from_us) {
                model.backend.playback_position_us=video.pts_us;
                if(auto sample=player.telemetry_at(video.pts_us)) {
                    try {
                        if(sample->hud!=playback_hud_bytes) {
                            playback_hud=std::make_shared<kestrel_ui::HudData>(kestrel_ui::hud_ipc::decode_data(sample->hud));
                            playback_hud_bytes=sample->hud;
                        }
                        model.backend.playback_hud=playback_hud;
                        model.backend.playback_grid=sample->grid;
                        model.backend.playback_osd_fresh=app::reading(*sample,"osd.fresh")!=0;
                        model.backend.playback_dx=std::clamp(app::reading(*sample,"motion.dx"),-1.0,1.0);
                        model.backend.playback_dy=std::clamp(app::reading(*sample,"motion.dy"),-1.0,1.0);
                        model.backend.playback_bank=std::clamp(app::reading(*sample,"motion.bank_rad"),-1.0,1.0);
                        model.backend.playback_warning=int(std::clamp(app::reading(*sample,"link.warning"),0.0,2.0));
                        const auto clock=sample->text.find("clock");if(clock!=sample->text.end())model.backend.playback_clock=clock->second;
                    }catch(const std::exception& e){model.backend.playback_telemetry_error=e.what();}
                }
            }
            const auto render_start = kestrel_ui::monotonic_us();
            view.update(ui_now);
            model.hud_pid=hud.pid();model.hud_restarts=hud.restarts();
            // (Said over the picture for as long as it is so: View::draw_notice().)
            if (hud.dark() != hud_dark) {
                hud_dark = hud.dark();
                if (hud_dark) panel->beep(platform::PanelTone::Failure);
            }
            const auto presented = display.presentations;
            lv_timer_handler();
            // LVGL pauses its refresh timer until something is invalidated.
            // Refreshing anyway is not free with two buffers: it would copy
            // the whole last frame into the other one, which the next frame
            // does for less (leaving out what it redraws). Nor when the timer
            // has just drawn this frame itself (a layout in that refresh
            // leaves it unpaused): a second one would copy into the buffer
            // the overlay copier may still be reading.
            if (display.presentations == presented &&
                !lv_timer_get_paused(lv_display_get_refr_timer(display.lv_display())))
                lv_refr_now(display.lv_display());
            const auto overlay_start = kestrel_ui::monotonic_us();
            if (display.presentations != drawn) {
                drawn = display.presentations;
                copier.submit(display.pixels().data(), display.take_damage());
            }
            const auto rendered = kestrel_ui::monotonic_us();
            // Keep an absolute phase: sleep/wakeup overhead must not lower
            // a 60 Hz target on every frame. Skip stale deadlines on overruns.
            const uint64_t frame_us = 1000000 / std::max(1, model.fps);
            frame_deadline=kestrel_ui::next_frame_deadline(frame_deadline,rendered,frame_us);
            usleep(frame_deadline-rendered);
            const auto ended = kestrel_ui::monotonic_us();
            // The FPS counter: loops (one a refresh while they keep up) and the
            // slowest one's work, its sleep left out, over the last second.
            ++rate_loops; rate_slowest_us = std::max(rate_slowest_us, rendered - now);
            if (ended - rate_start >= 1000000) {
                if (model.fps_counter) {
                    char rate[48];
                    std::snprintf(rate, sizeof(rate), "%.0f FPS  MAX %.1f MS", rate_loops * 1e6 / double(ended - rate_start),
                                  rate_slowest_us / 1000.0);
                    model.backend.frame_rate = rate;
                } else model.backend.frame_rate.clear();
                rate_start = ended; rate_loops = rate_slowest_us = 0;
            }
            if (o.profile) {
                ++profile_loops;
                render_us += overlay_start - render_start;
                overlay_us += rendered - overlay_start;
                longest_loop_us = std::max(longest_loop_us, ended - now);
                longest_render_us = std::max(longest_render_us, overlay_start - render_start);
                longest_overlay_us = std::max(longest_overlay_us, rendered - overlay_start);
                if (ended - profile_start >= 5000000) {
                    const double seconds = double(ended - profile_start) / 1000000;
                    const auto presented = receiver.screen->presented();
                    const auto ui_flips=receiver.screen->overlay_presented();
                    // overlay: the UI thread's handover (a wait for the previous
                    // copy); copy: the copier's own time, on the other core.
                    const auto copied_us = copier.copy_us();
                    printf("profile: target=%d loops=%.2f/s UI=%.2f fps UI_scanout=%.2f/s HDMI_updates=%.2f/s "
                           "render=%.1fms overlay=%.1fms copy=%.1fms max_loop=%.1fms max_render=%.1fms max_overlay=%.1fms\n",
                           model.fps, profile_loops / seconds, (drawn - profile_drawn) / seconds,
                           (ui_flips-profile_ui_flips)/seconds, (presented - profile_presented) / seconds,
                           render_us / (1000.0 * profile_loops), overlay_us / (1000.0 * profile_loops),
                           (copied_us - profile_copy_us) / (1000.0 * profile_loops),
                           longest_loop_us / 1000.0, longest_render_us / 1000.0, longest_overlay_us / 1000.0);
                    profile_copy_us = copied_us;
                    profile_start = ended; profile_drawn = drawn; profile_presented = presented;profile_ui_flips=ui_flips;
                    profile_loops = render_us = overlay_us = longest_loop_us = 0;
                    longest_render_us = longest_overlay_us = 0;
                }
            }
        }
        if (!o.screenshot.empty())
            display.dump(o.screenshot);
        const bool source_failed = source_exited.load();
        player.stop();
        exporter.reset();
        // Recorder finalize before the exit flush (run111 C23):
        // stop it and wait out finishing (bounded) so its tail
        // prints land before air_log/sd_log flush, not after.
        recorder.stop();
        for(int i=0;i<500&&recorder.state().finishing;i++) usleep(10000);
        if(recorder.state().finishing)
            printf("exit: recorder still finishing after 5 s - flushing logs anyway loud\n");
        workers.finish();
        printf("ar9311: display presentations=%llu UI presentations=%llu\n",
               (unsigned long long)receiver.screen->presented(), (unsigned long long)display.presentations);
        // Run110 (SD-vs-DVR audit): the ascent exit path never flushed
        // the SD log, losing up to a sync tick of pending text; legacy
        // main flushes. Bounded drain + write + fsync, as flush bounds it.
        // The air sidecar drains beside it (reason=exit end marker).
        air_log::flush();
        sd_log::flush();
        if (receiver.screen->failed()) return display::SessionResult::DisplayFailed;
        return source_failed || worker_failed || receiver.decoder->failed() ? display::SessionResult::Failed
                                                                           : display::SessionResult::Stopped;
    } catch(const display::ScreenError& e) {
        fprintf(stderr,"screen session: %s\n",e.what()); air_log::flush(); sd_log::flush(); return display::SessionResult::DisplayFailed;
    } catch(const std::exception& e) {
        fprintf(stderr,"receiver session: %s\n",e.what()); air_log::flush(); sd_log::flush(); return display::SessionResult::Failed;
    }
}
} // namespace

int main(int argc, char **argv) {
#ifdef M_MMAP_THRESHOLD
    // A large block goes back to the system when it is freed. glibc raises this
    // threshold to the largest block freed so far, so after one full-screen
    // image (8.3 MB at 1080p) the next ones came from the heap, and stayed.
    // The receiver has 137 MB and no swap: with REC on at 1080p gehee's
    // SteadyDigital had 5 MB left, and read this program's own code again from
    // flash ~15 times a second (12-18) - in whichever thread ran into it.
    const bool blocks_returned = mallopt(M_MMAP_THRESHOLD, 256 * 1024) == 1;
#else
    const bool blocks_returned = false;
#endif
    try {
        const uint64_t boot_start_us = kestrel_ui::monotonic_us();
        setvbuf(stdout, nullptr, _IOLBF, 0);
        auto o = options(argc, argv);
        if (!o.command.empty()) {
            if (o.control.empty()) throw std::invalid_argument("--send-key requires --control");
            puts(kestrel_ui::send_control(o.control, o.command).c_str()); return 0;
        }
        setvbuf(stdout,nullptr,_IOLBF,0);
        if (!blocks_returned) printf("memory: malloc's mmap threshold could not be set - large blocks may stay held once freed\n");
        if (!o.trace_dir.empty()) ltrace::start(o.trace_dir);
        signal(SIGINT, signal_handler); signal(SIGTERM, signal_handler); signal(SIGUSR1, signal_handler);
        Settings settings;
        if (o.settings_file.empty() && !o.preferences.empty()) o.settings_file=o.preferences+".receiver";
        if (!o.settings_file.empty()) {
            const auto report = settings.load(o.settings_file);
            // Boot timing + persistence in one line (run 45): the SD
            // log has no timestamps, so elapsed is said, not inferred.
            // Run 55: an existing-but-unreadable file is not "not
            // there yet" - it keeps its settings, writes refused.
            const std::string settings_state = report.opened ? "loaded"
                : !report.error.empty() ? "UNREADABLE (" + report.error + ", defaults, not overwritten)"
                : "not there yet (defaults)";
            printf("boot: settings %s %s, %d keys, %d malformed, %d duplicates, +%llums since start\n",
                   o.settings_file.c_str(), settings_state.c_str(),
                   report.keys, report.malformed, report.duplicates,
                   (unsigned long long)((kestrel_ui::monotonic_us() - boot_start_us) / 1000));
        }
        display::AscentMode selected = o.explicit_mode ?
            display::AscentMode{o.platform.display_height,o.platform.display_hz} :
            display::AscentMode{settings.get(display::setting::ascent_screen_height),settings.get(display::setting::ascent_screen_hz)};
        if(!selected.valid()) selected={};
        display::ModeTrial mode(selected);
        for(;;) {
            mode.restart=false;
            const auto result=run_session(o,settings,mode);
            // Second flush after session locals destructed
            // (run111 C23): destructor prints land in the SD
            // log; the air sidecar already closed reason=exit
            // inside the session, so this is a no-op for it.
            air_log::flush(); sd_log::flush();
            const int status=result==display::SessionResult::Stopped?0:1;
            if(interrupted)return status;
            if(mode.recover(result))
                fprintf(stderr,"screen: recovering display at %s\n",mode.current.label().c_str());
            if(!mode.restart)return status;
        }
    } catch (const std::exception &e) {
        fprintf(stderr, "ascent: %s\n", e.what()); return 1;
    }
}
