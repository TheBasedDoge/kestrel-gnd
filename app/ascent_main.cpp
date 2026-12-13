#include "platform/status_led.hpp"
#include "platform/backlight.hpp"
#include <atomic>
// Shared native AR9311 composition root: existing radio, software HUD, platform media.
#include "base/ltrace.hpp"
#include "base/thermal_soak.hpp"
#include "base/video_pool.hpp"
#include "display/mode_trial.hpp"
#include "display/osd_overlay.hpp"
#include "dvr/format_card.hpp"
#include "display/settings.hpp"
#include "display/span_target.hpp"
#include "platform/software.hpp"
#include "platform/native_panel.hpp"
#include "bsp/bsp.hpp"
#include "kestrel_gnd_config.h"
#include "radio/ar8030_link.hpp"
#include "radio/native_pairing.hpp"
#include "radio/ar8030_policy.hpp"
#include "system/air/power.hpp"
#include "hud/lvgl/display.hpp"
#include "hud/lvgl/input.hpp"
#include "hud/lvgl/preferences.hpp"
#include "hud/lvgl/receiver_controls.hpp"
#include "ascent_menu.hpp"
#include "dvr/dvr_library.hpp"
#include "dvr/buffer_recorder.hpp"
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
        o.link.race_mode=settings.get(radio::setting::ar8030_race_mode);
        o.link.tdd_phase=0;  // TDD Phase retired (run 25): stored value ignored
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
            // BUFFER DVR's tap (run 85): complete pictures only, offered
            // before the screen takes the frame. The recorder's offer
            // never waits (bounded queue, counted drops), so this costs
            // the decoder thread one atomic read while BUFFER is idle.
            // Set once the recorder exists, cleared before it dies.
            std::function<void(std::shared_ptr<DecodedUnit>)> buffer_tap;
            PreviewSink(dvr::Thumbnails& t,std::shared_ptr<hal::FrameSink> s):thumbnails(t),screen(std::move(s)) {}
            void queue_frame(std::shared_ptr<DecodedUnit> frame) override {
                decoded_pts=uint64_t(frame->pts)+1;
                if(uint64_t(frame->pts)<playback_floor.load())return;
                thumbnails.capture(frame);
                if(buffer_tap && !frame->early)buffer_tap(frame);
                screen->queue_frame(std::move(frame));
            }
            void request_flush() override {screen->request_flush();decoded_pts=0;}
            bool front_tear() const override {return screen->front_tear();}
            std::weak_ptr<void> front_owner() const override {return screen->front_owner();}
        };
        auto receiver = platform::make_software_receiver(o.platform, codec, &stop);
        // Beam racing (saved setting: 0 off, 1 gated, 2 tear;
        // /tmp/kestrel-beamrace overrides it while present,
        // display/ar9311_screen.cpp).
        receiver.screen->set_beam_race_mode(settings.get(display::setting::beam_race));
        // Slack target (saved setting; /tmp/kestrel-screenlock-target-us
        // overrides it while present, display/ar9311_screen.cpp).
        receiver.screen->set_slack_target_us(double(settings.get(display::setting::slack_target_us)));
        // Genlock and TDD Phase/N3 retired (run 25, menu pruned;
        // screen branches deleted run 40): genlock never actuated
        // (VBLANK write path), TDD Phase measured null, Camera Lock
        // supersedes both. Stored values are ignored, not migrated.
        // The setting keys and radio commands stay for mixed-version
        // rollback - the link still commands TDD Phase off (o.link
        // .tdd_phase = 0 above) when an air unit says it takes it.
        // Camera Lock (saved setting, default off): the camera held on
        // this screen's grid. Its sender is wired once the link exists,
        // below; the screen sends the grid from its per-second tick.
        if(settings.get(display::setting::cam_lock)!=0){settings.set(display::setting::cam_lock,0);settings.flush();printf("display: camera lock pruned - stored ON ignored/rewritten OFF (run 83)\n");}
        receiver.screen->set_cam_lock(false);
        // Fast Settle (saved setting): the clock lock's trim-step retune.
        // Applies live - the running lock picks it up at its next
        // one-second update - and a fresh lock keeps it (the screen
        // re-applies it in clock_lock_start).
        { const int v=settings.get(display::setting::clock_lock_fast_settle);
          receiver.screen->set_settle_mode(v==1||v==2 ? v : 0); }
        // Commit Lead: fixed internal 2.0 ms (run 87 prune).
        // TEAR front video makes no commit and waits no 2 ms,
        // but slack is measured to vblank-lead and the lock
        // holds target, so lead is phase geometry (lead 2 +
        // target 6 = ready 8 ms before vblank); zeroing it at
        // the same target would be Phase -2, not free latency.
        // Gated/whole/degraded/UI commits use it as the real
        // deadline (cliff 0.8 ms). Persisted 1.2 loudly
        // rewritten; lead leaves TEAR slack only when the
        // late-fraction target lands with proven equivalence.
        {const int stored=settings.get(display::setting::commit_lead_us);if(stored!=2000){settings.set(display::setting::commit_lead_us,2000);settings.flush();printf("display: commit lead stored %d - pruned, rewritten fixed 2000 us (run 87)\n",stored);}}
        receiver.screen->set_commit_lead_us(2000);
        // Slack Floor (saved setting): the lowest adaptive beam slack
        // target. Applies live - raising it above the current target
        // raises the target at once; lowering it only permits future
        // earned step-downs.
        receiver.screen->set_slack_floor_us(settings.get(display::setting::slack_floor_us));
        // Span Target (saved setting, default off): beam target from
        // the measured span p95. Applies live within a second.
        receiver.screen->set_span_target(settings.get(display::setting::span_target) != 0);
        // Phase Target (saved setting, default 0 = today): TEAR
        // front beam target dial -6..+8 ms, replacing Front
        // Phase. Migration: no phase_target_ms stored yet, a
        // legacy front_phase=1 becomes +3 (its exact behaviour)
        // and the resolved value is written back, so the dial
        // the menu shows is the phase that runs; an explicit
        // stored dial always wins. Applies live within a second.
        {
            const bool stored = !settings.text(display::setting::phase_target_ms).empty();
            const int phase_ms = display::resolve_phase_target_ms(
                stored, settings.get(display::setting::phase_target_ms),
                settings.get(display::setting::front_phase) != 0);
            if (!stored) {
                settings.set(display::setting::phase_target_ms, phase_ms);
                settings.flush();
                if (phase_ms != 0)
                    printf("display: phase target %+d ms (migrated from stored Front Phase ON)\n", phase_ms);
            }
            receiver.screen->set_phase_target_ms(phase_ms);
        }
        // Phase AUTO (saved setting, default MANUAL = today):
        // margin-regulator absolute TEAR target from span p95 +
        // margin tail (display/phase_auto.hpp). The manual dial above
        // stays stored and resumes when AUTO is switched off.
        receiver.screen->set_phase_auto(
            settings.get(display::setting::phase_auto) != 0);
        // Estimator: CURRENT only (LSQ deleted run 87).
        if(settings.get(display::setting::estimator_mode)!=0){settings.set(display::setting::estimator_mode,0);settings.flush();printf("display: estimator LSQ stored - deleted, rewritten CURRENT (run 87)\n");}
        receiver.screen->set_estimator_mode(0);
        // Tear Fallback (saved setting, default ON = today):
        // OFF never suspends racing into whole-picture timing.
        receiver.screen->set_tear_fallback(settings.get(display::setting::tear_fallback) != 0);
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
        // DVR > Stream Mode, three ways (run 85): whole picture, strip
        // tracks, or BUFFER (the showing picture re-encoded here). The
        // stored choice resolves exactly as before when BUFFER is off.
        auto stream_mode=[&]{return dvr::setting::resolve_stream_mode(
            settings.get(dvr::setting::dvr_strip_tracks),
            settings.get(dvr::setting::dvr_buffer));};
        recorder.set_strip_mode(stream_mode()==dvr::setting::StreamMode::Strip);
        // BUFFER's own recorder: allocates nothing until REC starts.
        dvr::BufferRecorder buffer_recorder(o.recordings, [] { return hal::find_hevc_encoder(); });
        buffer_recorder.set_hud(settings.get(dvr::setting::dvr_buffer_hud));
        preview_sink->buffer_tap=[&buffer_recorder](std::shared_ptr<DecodedUnit> frame){
            buffer_recorder.offer(std::move(frame));};
        // One REC, two recorders: every "is a recording running / saving"
        // question goes through these, so export, playback, format and
        // the menu can never run over a BUFFER recording (GE2D and the
        // encoder have one opener each).
        auto any_recording=[&]{return recorder.is_recording()||buffer_recorder.is_recording();};
        auto any_finishing=[&]{return recorder.state().finishing||buffer_recorder.state().finishing;};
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
        // so the air unit stays on strips while REC runs. BUFFER is the
        // same rule by its own check: a BUFFER recording never asks the
        // air unit for whole pictures, so strips and TEAR stay on.
        DvrSink recording_sink(codec,recorder,{},
            [&]{return stream_mode()==dvr::setting::StreamMode::Strip;},
            [&]{return buffer_recorder.is_recording();});
        // One strip's recording per strip, on that strip's VideoOut: each
        // strip to its own track of the one .mp4, in strip order. Only in
        // strip-tracks mode: BUFFER takes the showing picture instead.
        dvr::StripDvrSink strip_sinks[4]{
            {codec,recorder,0,[&]{return stream_mode()==dvr::setting::StreamMode::Strip;}},
            {codec,recorder,1,[&]{return stream_mode()==dvr::setting::StreamMode::Strip;}},
            {codec,recorder,2,[&]{return stream_mode()==dvr::setting::StreamMode::Strip;}},
            {codec,recorder,3,[&]{return stream_mode()==dvr::setting::StreamMode::Strip;}},
        };
        Ar8030Link link(radio_model, o.link, settings, codec, receiver.decoder, &stop);
        // Camera Lock's grid goes from the screen thread to the air
        // unit; request_setting only queues it for the radio thread:
        // engage, target shifts, the 2.5 s re-send, and disable.
        receiver.screen->set_cam_lock_sender([&link](bool en, uint32_t pq, uint32_t al) {
            link.request_cam_lock(en, pq, al);
        });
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
            if(id=="cam_lock") {
                settings.set(display::setting::cam_lock,0); settings.flush();
                receiver.screen->set_cam_lock(false);
                return std::string("Camera Lock pruned/off - CURRENT+SCHED is the one phase owner");
            }
            if(id=="fast_settle") {
                if(value != 0 && value != 1 && value != 2)
                    throw std::runtime_error("Fast Settle is STANDARD, FAST or SCHED");
                settings.set(display::setting::clock_lock_fast_settle, value);
                settings.flush();
                receiver.screen->set_settle_mode(value);
                return std::string(value == 2 ? "Fast settle SCHED - live within 1 s: scheduled acquisition, Standard tracking once settled; watch settle/acq/overshoot on the screen lock log and the first minute for black flashes"
                                   : value == 1 ? "Fast settle FAST - live: the lock retunes at its next 1 s update, settling in ~35-47 s; watch the first minute for black flashes"
                                      : "Fast settle STANDARD - live: the lock is back to today's gain and slew at its next 1 s update");
            }
            if(id=="commit_lead") {
                settings.set(display::setting::commit_lead_us, 2000);
                settings.flush();
                receiver.screen->set_commit_lead_us(2000);
                return std::string("Commit lead fixed 2.0 ms internal (run 87 prune; TEAR phase geometry, gated/UI deadline)");
            }
            if(id=="slack_floor") {
                const int us = value;
                if(us != 4000 && us != 3000 && us != 2500 && us != 2000) throw std::runtime_error("Slack floor is 4000, 3000, 2500 or 2000 us");
                settings.set(display::setting::slack_floor_us, us);
                settings.flush();
                receiver.screen->set_slack_floor_us(us);
                return std::string(us == 4000 ? "Slack floor 4.0 ms - live: today's behaviour, the beam target never steps below 4 ms"
                                   : us == 3000 ? "Slack floor 3.0 ms - live: the beam target may earn a step to 3.0 ms on a clean, tight link; a late flip still loosens to 6 ms"
                                   : us == 2500 ? "Slack floor 2.5 ms - live: the beam target may earn steps to 2.5 ms on a clean, tight link; a late flip still loosens to 6 ms"
                                                : "Slack floor 2.0 ms - live: the beam target may earn steps to 2.0 ms on a clean, tight link; a late flip still loosens to 6 ms");
            }
            if(id=="span_target") {
                const bool on = value != 0;
                settings.set(display::setting::span_target, on ? 1 : 0);
                settings.flush();
                receiver.screen->set_span_target(on);
                return std::string(on ? "Span target on - live within 1 s: gated beam target from span p95 (clamp 4-8 ms), ignored in TEAR front mode"
                                      : "Span target off - live within 1 s: today's beam target");
            }
            if(id=="phase_target") {
                if(value < display::kPhaseTargetMinMs || value > display::kPhaseTargetMaxMs)
                    throw std::runtime_error("Phase target is -6 to +8 ms in 1 ms steps");
                settings.set(display::setting::phase_target_ms, value);
                // Mirror the legacy key for rollback builds: 1
                // only at +3, the old Front Phase ON exactly.
                settings.set(display::setting::front_phase,
                             value == display::kPhaseTargetLegacyOnMs ? 1 : 0);
                settings.flush();
                receiver.screen->set_phase_target_ms(value);
                return std::string(value == 0 ? "Phase target 0 ms - live within 1 s: today's TEAR front phase"
                                   : value == display::kPhaseTargetLegacyOnMs
                                       ? "Phase target +3 ms - live within 1 s: TEAR front beam target +3 ms, strip 0 earlier (the old Front Phase ON), watch pic margin p50/min, severe, degraded duty"
                                       : "Phase target " + std::string(value > 0 ? "+" : "") + std::to_string(value) +
                                         " ms - live within 1 s: TEAR front beam target shifted by the dial (clamped 0.5..14 ms), strip 0 " +
                                         (value > 0 ? "earlier, margin up, latency up" : "later, margin down, latency down") +
                                         "; watch pic margin p50/min, severe, degraded duty - aim margin p50 +3..+5 ms");
            }
            if(id=="phase_auto") {
                if(value != 0 && value != 1) throw std::runtime_error("Phase AUTO is MANUAL or AUTO");
                settings.set(display::setting::phase_auto, value);
                settings.flush();
                receiver.screen->set_phase_auto(value != 0);
                return std::string(value
                    ? "Phase AUTO on - live within 1 s: margin regulator computes the TEAR setpoint from span p95 + margin tail, slew-limited, frozen in ACQUIRE; use Fast Settle SCHED + CURRENT, Camera Lock off; watch phase-auto on the screen lock log"
                    : "Phase AUTO off - manual Phase Target dial resumes within 1 s");
            }
            if(id=="estimator") {
                settings.set(display::setting::estimator_mode,0); settings.flush();
                receiver.screen->set_estimator_mode(0);
                return std::string("Estimator CURRENT - LSQ shadow-only, log comparison only");
            }
            if(id=="tear_fallback") {
                const bool on = value != 0;
                settings.set(display::setting::tear_fallback, on ? 1 : 0);
                settings.flush();
                receiver.screen->set_tear_fallback(on);
                return std::string(on ? "Tear fallback on - live within 1 s: 2 bad seconds suspend racing into whole-picture timing for the hold (no trip in the first 10 s after link-up)"
                                      : "Tear fallback off - live within 1 s: racing never suspends, however deep the severe tears; severe counting/logging continue");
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
                if(value < 0 || value > 2) throw std::runtime_error("Stream mode is WHOLE PICTURE, STRIP TRACKS or BUFFER");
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
                settings.set(dvr::setting::dvr_buffer, value == 2);
                settings.flush();
                recorder.set_strip_mode(value == 1);
                return std::string(value == 2 ? "Buffer recording on - takes effect at the next recording; the showing picture is re-encoded on the goggle, strips and beam racing stay on, re-encode may cost latency"
                                   : value == 1 ? "Strip-tracks recording on - takes effect at the next recording; strips and beam racing stay on while it runs"
                                      : "Whole-picture recording on - takes effect at the next recording; beam racing is off while it runs");
            }
            if(id=="dvr_buffer_hud") {
                if(any_recording() || any_finishing())
                    throw std::runtime_error("Stop the recording first - Buffer HUD takes effect at the next recording");
                const bool on = value != 0;
                settings.set(dvr::setting::dvr_buffer_hud, on);
                settings.flush();
                buffer_recorder.set_hud(on);
                return std::string(on ? "Buffer HUD on - not wired yet: a BUFFER recording will refuse to start until the UI buffer is exposed; turn it off to record video only"
                                      : "Buffer HUD off - BUFFER records video only");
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
                if(buffer_recorder.is_recording()) buffer_recorder.toggle();
                else if(recorder.is_recording()) recorder.toggle();
                else if(stream_mode()==dvr::setting::StreamMode::Buffer) {
                    buffer_recorder.set_hud(settings.get(dvr::setting::dvr_buffer_hud));
                    buffer_recorder.toggle();
                } else {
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
            else if (id=="Codec Clock") receiver.screen->note_pipeline_config_change(2);
            else if (id=="Strips") receiver.screen->note_pipeline_config_change(3);
            else if (id=="Early Strip") receiver.screen->note_pipeline_config_change(4);
            else if (id=="Bitrate Share") receiver.screen->note_pipeline_config_change(5);
            else if (id=="RDO Skip") receiver.screen->note_pipeline_config_change(6);
            else if (id=="Strip Shape") receiver.screen->note_pipeline_config_change(7);
            else if (id=="Loop Filter") receiver.screen->note_pipeline_config_change(8);
            else if (id=="Strip Geom") receiver.screen->note_pipeline_config_change(9);
            else if (id=="Search Prune") receiver.screen->note_pipeline_config_change(10);
            else if (id=="Strip Overlap") receiver.screen->note_pipeline_config_change(11);
            else if (id=="Chroma QP") receiver.screen->note_pipeline_config_change(12);
            // Grouped profiles expand to underlying rows inside
            // ReceiverControls::apply, bypassing the per-row ids
            // above (run 82: Strip Profile MILD mid-flight got NO
            // config reset - cfgreset stayed 3 while span p95 went
            // 12.1->15.5 ms, r0->commit 0.4->4.4 ms, presented 2x
            // 8->73, and switching back never recovered because
            // every estimator population still straddled the
            // toggle). Note every underlying code the profile can
            // move; the bitmask coalesces them into one reset.
            else if (id=="Strip Profile") {
                receiver.screen->note_pipeline_config_change(7);
                receiver.screen->note_pipeline_config_change(9);
                receiver.screen->note_pipeline_config_change(11);
            } else if (id=="Fast Encode") {
                receiver.screen->note_pipeline_config_change(6);
                receiver.screen->note_pipeline_config_change(8);
                receiver.screen->note_pipeline_config_change(10);
                receiver.screen->note_pipeline_config_change(12);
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
        kestrel_ui::HudClient hud(screen_w,screen_h,o.assets,hud_executable.string());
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
        std::string recording_error,telemetry_error,thumbnail_session,unsupported_video,held_notice;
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
                    const int cc=settings.get(radio::setting::ar8030_codec_clock);
                    const bool temp_ok=telemetry.cpu_temperature_x100>0;
                    switch(soak.tick(cc,temp_ok,temp_ok?telemetry.cpu_temperature_x100:0)) {
                    case ThermalSoak::Action::Revert:
                        if(FILE *f=fopen("/sys/module/wave5/parameters/codec_clock_mhz","w")) { fprintf(f,"300\n"); fclose(f); }
                        printf("codec clock %d MHz at %d.%02d C: local decoder reverted to 300 MHz (latched until the setting changes, peak %d.%02d C after %d s raised)\n",cc,telemetry.cpu_temperature_x100/100,telemetry.cpu_temperature_x100%100,soak.peak_x100()/100,soak.peak_x100()%100,soak.raised_s());
                        break;
                    case ThermalSoak::Action::Log:
                        printf("codec clock %d MHz%s, goggle SoC %d.%02d C (peak %d.%02d C, %d s raised)\n",soak.actual_mhz(),soak.reverted()?" (reverted from the setting)":"",telemetry.cpu_temperature_x100/100,telemetry.cpu_temperature_x100%100,soak.peak_x100()/100,soak.peak_x100()%100,soak.raised_s());
                        break;
                    case ThermalSoak::Action::LogUnavailable:
                        printf("codec clock %d MHz: goggle SoC temperature unavailable - the 100 C revert is blind\n",cc);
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
                { const int auto_on=settings.get(display::setting::phase_auto);
                  const int settle=settings.get(display::setting::clock_lock_fast_settle);
                  const int beam=settings.get(display::setting::beam_race);
                  const char* auto_state=!auto_on?"manual":beam!=2?"AUTO-BLOCKED-not-tear":settle!=2?"AUTO-BLOCKED-needs-SCHED":"auto-sched";
                  printf("link-up settings: beam=%d phase=%+d auto=%d auto-state=%s estimator=current settle=%d camlock=pruned tear-fallback=%d span-target=%d osd=%d commit-lead=%d slack-floor=%d slack-target=%d (commanded/saved; air record follows)\n",
                  beam, settings.get(display::setting::phase_target_ms),
                  auto_on, auto_state, settle,
                  settings.get(display::setting::tear_fallback), settings.get(display::setting::span_target),
                  settings.get(display::setting::osd_overlay),
                  settings.get(display::setting::commit_lead_us),
                  settings.get(display::setting::slack_floor_us),
                  settings.get(display::setting::slack_target_us)); }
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
            auto& cam_lock_control=model.backend.controls["cam_lock"];
            cam_lock_control={}; cam_lock_control.known=true;
            cam_lock_control.enabled=false;
            cam_lock_control.value=0;
            // Truthful ON: a tripped fallback guard shows FALLBACK, not ON.
            cam_lock_control.text="PRUNED";
            cam_lock_control.choices={{0,"PRUNED"}};
            cam_lock_control.reason="Pruned run 83: CURRENT+SCHED one phase owner.";
            auto& fast_settle_control=model.backend.controls["fast_settle"];
            fast_settle_control={}; fast_settle_control.known=true; fast_settle_control.enabled=true;
            { const int v=settings.get(display::setting::clock_lock_fast_settle);
              fast_settle_control.value=(v==1||v==2) ? v : 0; }
            fast_settle_control.text=fast_settle_control.value==2 ? "SCHED"
                : fast_settle_control.value==1 ? "FAST" : "STANDARD";
            fast_settle_control.choices={{0,"STANDARD"},{1,"FAST"},{2,"SCHED"}};
            auto& commit_lead_control=model.backend.controls["commit_lead"];
            commit_lead_control={}; commit_lead_control.known=true; commit_lead_control.enabled=false;
            commit_lead_control.reason="Fixed internal 2.0 ms (run 87); TEAR slack geometry + gated/UI deadline, not a flight control.";
            commit_lead_control.value=2000;
            commit_lead_control.text="2.0 ms fixed";
            commit_lead_control.choices={{2000,"2.0 ms fixed"}};
            auto& slack_floor_control=model.backend.controls["slack_floor"];
            slack_floor_control={}; slack_floor_control.known=true;
            // Racing at 540p only (run 36): at 1080 the row was a
            // one-choice 4.0 ms, and with Beam Racing off it does
            // nothing - disable with the reason in both cases.
            slack_floor_control.enabled=
                settings.get(display::setting::beam_race)!=0 && video.height==540;
            // Sub-4 floors are 540p-only (run 25): at 1080 the span
            // is 10-12 ms, so a sub-4 beam target is infeasible
            // geometry. Stored sub-4 values are held at 4.0 until a
            // 540 picture is running, then applied as stored.
            {
                const int stored=settings.get(display::setting::slack_floor_us);
                const int effective=(video.height==540 || stored>=4000) ? stored : 4000;
                static int applied_slack_floor=-1;
                if(effective!=applied_slack_floor) {
                    applied_slack_floor=effective;
                    receiver.screen->set_slack_floor_us(effective);
                }
                slack_floor_control.value=effective;
                slack_floor_control.text=effective == 3000 ? "3.0 ms" : effective == 2500 ? "2.5 ms" : effective == 2000 ? "2.0 ms" : "4.0 ms";
                if(video.height==540)
                    slack_floor_control.choices={{4000,"4.0 ms"},{3000,"3.0 ms"},{2500,"2.5 ms"},{2000,"2.0 ms"}};
                else
                    slack_floor_control.choices={{4000,"4.0 ms"}};
                if(settings.get(display::setting::beam_race)==0)
                    slack_floor_control.reason="Slack Floor applies to beam racing only.";
                else if(video.height!=540)
                    slack_floor_control.reason="Sub-4 ms floors need a 540p picture running (1080 span is 10-12 ms); 4.0 ms held.";
            }
            auto& span_target_control=model.backend.controls["span_target"];
            span_target_control={}; span_target_control.known=true;
            // Span Target is gated-mode only (run 25): disabled in
            // the menu while TEAR is selected, and ignored by the
            // beam target there regardless (log: ignored-front).
            span_target_control.enabled=settings.get(display::setting::beam_race)==1;
            if(!span_target_control.enabled)
                span_target_control.reason=settings.get(display::setting::beam_race)==2
                    ? "Span Target applies to gated beam racing only; TEAR ignores it."
                    : "Span Target applies to gated beam racing only; Beam Racing is off.";
            span_target_control.value=settings.get(display::setting::span_target);
            span_target_control.text=span_target_control.value ? "ON" : "OFF";
            span_target_control.choices={{0,"OFF"},{1,"ON"}};
            auto& phase_target_control=model.backend.controls["phase_target"];
            phase_target_control={}; phase_target_control.known=true;
            // TEAR front-buffer only (run 36): gated/OFF ignore
            // the dial, so the row disables with the reason
            // instead of looking live (the log already read
            // ignored-gated).
            phase_target_control.enabled=settings.get(display::setting::beam_race)==2;
            if(!phase_target_control.enabled)
                phase_target_control.reason="Phase Target applies in TEAR front-buffer mode only.";
            phase_target_control.value=display::clamp_phase_target_ms(
                settings.get(display::setting::phase_target_ms));
            phase_target_control.text=(phase_target_control.value > 0 ? "+" : "") +
                std::to_string(phase_target_control.value) + " ms";
            phase_target_control.choices.clear();
            for(int ms=display::kPhaseTargetMinMs; ms<=display::kPhaseTargetMaxMs; ++ms)
                phase_target_control.choices.push_back(
                    {ms, (ms > 0 ? "+" : "") + std::to_string(ms) + " ms"});
            auto& phase_auto_control=model.backend.controls["phase_auto"];
            phase_auto_control={}; phase_auto_control.known=true;
            phase_auto_control.enabled=true; // run83 MANUAL always reachable
            phase_auto_control.value=settings.get(display::setting::phase_auto) != 0 ? 1 : 0;
            { std::string ps=receiver.screen->phase_status();
              if(!phase_auto_control.value && settings.get(display::setting::beam_race)!=2) phase_auto_control.reason="Phase AUTO applies in TEAR front-buffer mode only.";
              else if(!ps.empty()) phase_auto_control.reason=ps;
              phase_auto_control.text=!phase_auto_control.value ? "MANUAL" : (ps.rfind("AUTO BLOCKED",0)==0 ? "AUTO BLOCKED" : "AUTO"); }
            phase_auto_control.choices={{0,"MANUAL"},{1,"AUTO"}};
            // While AUTO owns the target the dial row must not look
            // live: it is stored, ignored, and resumes on MANUAL.
            if(phase_auto_control.value && phase_target_control.enabled) {
                phase_target_control.enabled=false;
                phase_target_control.reason="Phase AUTO owns the TEAR target; switch Phase AUTO to MANUAL to use the dial.";
            }
            auto& estimator_control=model.backend.controls["estimator"];
            estimator_control={}; estimator_control.known=true; estimator_control.enabled=false; estimator_control.reason="LSQ deleted run 87; CURRENT is the one phase owner.";
            estimator_control.value=0;
            estimator_control.text="CURRENT";
            estimator_control.choices={{0,"CURRENT"}};
            auto& tear_fallback_control=model.backend.controls["tear_fallback"];
            tear_fallback_control={}; tear_fallback_control.known=true;
            tear_fallback_control.enabled=settings.get(display::setting::beam_race)!=0;
            if(!tear_fallback_control.enabled)
                tear_fallback_control.reason="Tear Fallback applies while beam racing.";
            tear_fallback_control.value=settings.get(display::setting::tear_fallback) != 0 ? 1 : 0;
            tear_fallback_control.text=tear_fallback_control.value ? "ON" : "OFF";
            tear_fallback_control.choices={{0,"OFF"},{1,"ON"}};
            auto& osd_overlay_control=model.backend.controls["osd_overlay"];
            osd_overlay_control={}; osd_overlay_control.known=true;
            osd_overlay_control.enabled=true;
            osd_overlay_control.value=settings.get(display::setting::osd_overlay) != 0 ? 1 : 0;
            osd_overlay_control.text=osd_overlay_control.value ? "ON" : "OFF";
            osd_overlay_control.choices={{0,"OFF"},{1,"ON"}};
            auto& dvr_mode_control=model.backend.controls["dvr_mode"];
            dvr_mode_control={}; dvr_mode_control.known=true; dvr_mode_control.enabled=true;
            dvr_mode_control.value=int(stream_mode());
            dvr_mode_control.text=dvr_mode_control.value==2 ? "BUFFER"
                : dvr_mode_control.value==1 ? "STRIP TRACKS" : "WHOLE PICTURE";
            dvr_mode_control.choices={{0,"WHOLE PICTURE"},{1,"STRIP TRACKS"},{2,"BUFFER"}};
            // Run 45: the beam interaction was nowhere in the menu - a
            // whole-picture recording asks the air unit off strips, so
            // beam racing is off and latency is up for as long as it
            // runs; strip tracks keep both and join afterwards. Run 85:
            // BUFFER keeps both and needs no join, at a re-encode's
            // price - said plainly, bench gates decide if it stays.
            dvr_mode_control.reason=dvr_mode_control.value==2
                ? "Records the showing picture, re-encoded on the goggle: strips and beam racing stay on and it plays back as-is. The re-encode may cost latency - bench it. Video only, no HUD."
                : dvr_mode_control.value==1
                ? "Records each strip as its own track: strips and beam racing stay on while recording. Combine or export afterwards to join them."
                : "Records whole pictures: the air unit leaves strips while recording, so beam racing is off and latency is up until it stops. Strip tracks keep beam racing.";
            auto& dvr_buffer_hud_control=model.backend.controls["dvr_buffer_hud"];
            dvr_buffer_hud_control={}; dvr_buffer_hud_control.known=true;
            dvr_buffer_hud_control.enabled=stream_mode()==dvr::setting::StreamMode::Buffer;
            if(!dvr_buffer_hud_control.enabled)
                dvr_buffer_hud_control.reason="Buffer HUD applies in BUFFER stream mode.";
            dvr_buffer_hud_control.value=settings.get(dvr::setting::dvr_buffer_hud) ? 1 : 0;
            dvr_buffer_hud_control.text=dvr_buffer_hud_control.value ? "ON" : "OFF";
            dvr_buffer_hud_control.choices={{0,"OFF"},{1,"ON"}};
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
            { static int race_raise_sent = -1, race_hold_sent = -1;
              const auto enc = radio_model.encoder().state();
              const int raise = enc.race_mode != 0 && enc.race_air && enc.race_rung >= 1 ? 4000 : 0;
              const int hold = 5;  // degraded hold 5 s at every rung (was 30 off R2)
              if (raise != race_raise_sent) { race_raise_sent = raise; receiver.screen->set_race_slack_raise_us(raise); }
              if (hold != race_hold_sent) { race_hold_sent = hold; receiver.screen->set_degraded_hold_s(hold); } }
            // The one recording state the menu reads: the stream
            // recorder's, with BUFFER's laid over it while a buffer
            // recording runs or saves (storage stays the stream
            // recorder's - same folder, same card).
            auto recording=recorder.state();
            { const auto buffer_state=buffer_recorder.state();
              if(buffer_recorder.is_recording() || buffer_state.finishing) {
                  recording.recording=buffer_state.recording;
                  recording.finishing=buffer_state.finishing;
                  recording.file=buffer_state.file;
                  recording.frames=buffer_state.frames;
                  recording.dropped=buffer_state.dropped;
                  if(!buffer_state.error.empty()) recording.error=buffer_state.error;
              } else if(!recording.recording && !buffer_state.error.empty())
                  recording.error=buffer_state.error; }
            // The recordings' folder is listed when someone looks at it (the
            // menu or the gallery opens) or a recording starts or is saved,
            // not twice a second from boot.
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
                : stream_mode()==dvr::setting::StreamMode::Buffer
                ? "Records the showing picture, re-encoded on the goggle. Strips and beam racing stay on; the re-encode may cost latency."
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
        // No more pictures to the BUFFER tap, and its recording (if
        // any) finalizes on its own thread; the destructor joins it.
        preview_sink->buffer_tap=nullptr;
        buffer_recorder.stop();
        workers.finish();
        printf("ar9311: display presentations=%llu UI presentations=%llu\n",
               (unsigned long long)receiver.screen->presented(), (unsigned long long)display.presentations);
        if (receiver.screen->failed()) return display::SessionResult::DisplayFailed;
        return source_failed || worker_failed || receiver.decoder->failed() ? display::SessionResult::Failed
                                                                           : display::SessionResult::Stopped;
    } catch(const display::ScreenError& e) {
        fprintf(stderr,"screen session: %s\n",e.what()); return display::SessionResult::DisplayFailed;
    } catch(const std::exception& e) {
        fprintf(stderr,"receiver session: %s\n",e.what()); return display::SessionResult::Failed;
    }
}
} // namespace

int main(int argc, char **argv) {
    try {
        const uint64_t boot_start_us = kestrel_ui::monotonic_us();
        setvbuf(stdout, nullptr, _IOLBF, 0);
        auto o = options(argc, argv);
        if (!o.command.empty()) {
            if (o.control.empty()) throw std::invalid_argument("--send-key requires --control");
            puts(kestrel_ui::send_control(o.control, o.command).c_str()); return 0;
        }
        setvbuf(stdout,nullptr,_IOLBF,0);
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
