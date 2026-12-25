#ifndef AR8030_SOURCE_H
#define AR8030_SOURCE_H

#include <atomic>
#include <functional>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>
#include <utility>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "hal/vdec.hpp"
#include "base/video_codec.hpp"
#include "system/air/power.hpp"
#include "radio/settings.hpp"
#include "base/bus.hpp"
#include "radio/link.hpp"
#include "radio/radio.hpp"
#include "radio/ar8030_config.hpp"
#include "radio/native_pairing.hpp"
#include "radio/model.hpp"
#include "radio/streams.hpp"
#include "radio/video_out.hpp"
#include "radio/strip_video.hpp"
#include "hal/strip_joiner.hpp"
#include "base/e2e_stats.hpp"
#include "base/slice_times.hpp"
#include "radio/frame_clock.hpp"
#include "radio/frame_proof.hpp"
#include "radio/ar8030_sky.hpp"
#include "radio/link_fallback.hpp"
#include "base/air_log.hpp"
#include "radio/predict_mcs.hpp"
#include "hal/decode_defer.hpp"
#include "radio/echo_shadow.hpp"

// Direct AR8030 video source.
//
// The Artosyn AR8030 baseband does not hand us an RTP/UDP stream the way the
// ArtLynk link does: video arrives as a byte stream on a "BB socket" served by
// /ar8030soc/daemon, which brokers access to the driver (/dev/ar_mdev0).
// We read that stream, split it into NAL units on Annex-B start codes and feed
// them straight to the decoder - no UDP hop, no RTP reassembly.
//
// The radio kestrel-gnd has (radio::Link): it reports what it learns to its
// model (radio::Model), writes the air unit's streams into the model's
// feeds, and carries out the commands the model hands it.
class Ar8030Link : public radio::Link, private radio::VideoOut::Source {
    public:
        // The names it uses (radio/radio.hpp, and the parts' in system/).
        using CamField  = radio::CamField;
        using RfField   = radio::RfField;
        using RfCap     = gnd::RfCap;
        using BindState = gnd::BindState;
        using AirInfo   = air::Info;
        Ar8030Link(radio::Model& model, const Ar8030Config& cfg,
                     Settings& settings, const VideoCodec& codec_, std::shared_ptr<Vdec> vdec_,
                     std::atomic<bool>* stop_signal,
                     std::string host_ = "127.0.0.1", int host_port_ = 50000,
                     int slot_ = 0, int video_port_ = 3);
        ~Ar8030Link() override;

        // Thread entry point (matches Pipeline::run_thread usage in main.cpp).
        static void* run_thread(void* arg) {
            static_cast<Ar8030Link*>(arg)->run();
            return nullptr;
        }

        // ---- radio::Link ----
        void run() override;
        // Video goes to sinks (radio/video_out), called on the radio thread
        // with the pictures themselves (a reference, no copy). Before it runs.
        void add_video_sink(bus::VideoSink* s) { video_.add_sink(s); }
        // A strip's recorder, one per strip (dvr/dvr_strip_sink.hpp):
        // attached to the strip's VideoOut when it is made. Before it runs,
        // or any time after - a sink set late still catches the strip's next
        // pictures, its parameter sets coming with the next IDR.
        void set_strip_sink(int k, bus::VideoSink* s) {
            if (k < 0 || k >= radio::StripVideo::kMax) return;
            strip_sinks_[k] = s;
            if (strips_) strips_->set_strip_sink(k, s);
        }
        // Strips (kestrel-air's KA_SLICE_STRIP, radio/strip_video): what makes
        // a strip's decoder and what joins the strips again. Without them the
        // air unit is never asked for strips. Before it runs.
        void set_strips(radio::StripVideo::MakeDecoder make, std::function<std::unique_ptr<hal::StripJoiner>()> join) {
            strip_decoder_ = std::move(make);
            strip_joiner_ = std::move(join);
        }
        bool strips_supported() const { return strip_decoder_ && strip_joiner_; }
        void apply(const radio::Command& c) override;
        radio::State held() const override;

    private:
        bool native_sdio_;
        std::string pairing_file_;
        // Every air unit this receiver was paired with (radio/native_pairing.hpp):
        // a native receiver's own list, the last linked first; the VRX Pro's,
        // stock's, read at each connect. The first is named, all are
        // candidates; turns only on a radio that refuses them. A --peer for
        // the session is the only one and is not saved.
        radio::Peers peers_;
        size_t peer_idx_ = 0;
        bool session_peer_ = false;
        std::optional<radio::Peer> only_;    // --ar8030-ap-index's, once settled (settle_only)
        bool only_settled_ = false;
        void settle_only(const radio::Peers& list);
        uint64_t peer_try_ms_ = 0;   // when the current one was set without a link since (0: linked)
        uint64_t ap_named_ms_ = 0;   // the AP last set without a link since (radio::kApRenameMs)
        size_t peer_step_ = 0;       // the search's step since the link went (radio::search_peer)
        const radio::Peer* peer() const { return peers_.empty() ? nullptr : &peers_[peer_idx_ % peers_.size()]; }
        void remember_peer(const uint8_t mac[4]);   // to the front, saved
        void load_stock_peers(unsigned first);   // the VRX Pro's: stock's list
        void drop_unit_settings();   // everything still queued for the unit before
        bool unit_on_link(std::string* key, uint8_t* mac = nullptr, bool* answered = nullptr);   // which paired unit is on the link now
        bool paired_unit(const uint8_t* mac);
        bool unit_unnamed_ = false;          // linked to one the radio does not name
        unsigned polled_peer_seen_ = 0;
        std::atomic<unsigned> polled_peer_{0};   // who the stats thread's last look at the link found
        void try_next_peer(uint64_t now, int link_state);
        radio::Model& model_;            // what it learns goes to its model, which takes its commands
        Settings& settings_;             // the settings file: each air unit's own, the last peer
        // The streams it carries from the air unit, into the model's feeds
        // (radio/streams.hpp): the FC serial bridge, a new session at every
        // link-up and for another aircraft; the IMU samples, read out of the
        // video's SEI.
        radio::FcFeed& fc_out_;
        radio::ImuFeed& imu_out_;
        // Its video out (radio/video_out.hpp): pictures, the decoder, the
        // sinks. What it learns of each picture's capture it says as the
        // source (below); vhdr_: what the air unit's header said ahead of
        // the next slice.
        radio::VideoOut video_;
        radio::VideoOut::SliceHeader vhdr_;
        // ...and the strips' (KA_SLICE_STRIP): made at the first strip.
        radio::StripVideo::MakeDecoder strip_decoder_;
        std::function<std::unique_ptr<hal::StripJoiner>()> strip_joiner_;
        std::unique_ptr<radio::StripVideo> strips_;
        bus::VideoSink* strip_sinks_[radio::StripVideo::kMax] = {};   // one recorder per strip, or null
        bool vstrip_ = false;                 // the header says its slice is a strip
        // A STREAM recording runs: the sinks get whole pictures only, so the
        // air unit is asked for those meanwhile (strips_wanted) - except a
        // strip-tracks recording, whose sink wants no whole pictures
        // (dvr/dvr_sink.hpp) and keeps the strips.
        std::atomic<bool> rec_stream_{false};
        // What REC is recording (base/dvr_mode.hpp, run 69), for
        // the settings record: off/stream/strip/screen. Updated
        // with rec_stream_ in check_rec_stream.
        std::atomic<int> dvr_mode_{0};
        void check_rec_stream();
        void drop_pictures() { video_.drop_picture(); if (strips_) strips_->drop_picture(); }
        void vhdr_strip_seen(bool strip);   // the header's strip bit (a change drops the other way's picture)
        void picture_start(uint64_t recv_us, radio::VideoOut::PictureTiming& t) override;
        void picture_done(const radio::VideoOut::PictureDone& d) override;
        bool ask_keyframe(const char* why) override;
        void request_keyframe() override { request_air_idr(); }
        std::atomic<bool> fc_linked_{false};
        void report_link_state(int ls);  // to the bus, a new FC session at a link-up (the event's, the poll's)
        const VideoCodec& codec;
        std::shared_ptr<Vdec> vdec;
        std::atomic<bool>* should_stop;

        std::string host;
        int host_port;
        int slot;
        int video_port;

        void* bb_host = nullptr;   // bb_host_t*
        void* bb_dev = nullptr;    // bb_dev_handle_t*
        int   sockfd = -1;       // video (port 3)
        int   ctrl_sockfd = -1;  // telemetry/control (port 2)
        int   msp_sockfd  = -1;  // flight-controller MSP passthrough (see msp_bb_port)
        int   connect_fails = 0;
        int   read_timeouts = 0;
        bool  link_reported = false;
    public:
        // What it was made with (Ar8030Config, radio/ar8030_config.hpp), then
        // its own: the commands and its threads change them.
        unsigned freq_khz;
        int bandwidth;
        bool do_pair;
        int ap_index;   // link with this bb_mac_addr_N only (0: any paired unit)
        std::atomic<bool> chan_auto; // channel adaptation (scan for the AP)
        bool chan_manual_cli;   // --ar8030-chan-manual: pinned to freq_khz from the start
        // The channel page's AUTO (0) or AUTO HOP (1), saved as ar8030_chan_hop.
        // Both only with SYSTEM > Time Zone set (region_auto_apply): AUTO moves
        // the link to the quietest channel the country allows when it
        // connects; AUTO HOP only has the air unit hop by itself on them,
        // wherever it steers (the ground moves nothing).
        std::atomic<int> chan_hop;
        // FIXED: the channel picked on the channel page (MHz, 0: AUTO / AUTO
        // HOP), saved as ar8030_chan_mhz. At every link-up the link moves back
        // there (region_auto_apply): after a start or a lost link the ground
        // searched, and the air unit may have come up anywhere.
        std::atomic<int> chan_fixed_mhz;
        // How many channels the air unit was given to hop on; 0: it does not hop.
        std::atomic<int> region_hop_n{0};
        // TX power as the radios push it (Open8030 event 14), dBm; 0 = not
        // known: the air unit's as it announced it, and our radio's own.
        std::atomic<int> air_live_dbm_{0}, gnd_live_dbm_{0};
        // Open8030 at both ends: the air radio's resend map (poll_resends, from
        // the stats thread every 100 ms), the frames with blocks sent again
        // published as they are learnt (the resends channel). resend_known_:
        // our radio gives it.
        std::atomic<bool> resend_known_{false};
        // AUTO's pick is due: at link-up, or AUTO / AUTO HOP just chosen.
        std::atomic<bool> region_pick{false};
        // Something AUTO's list depends on changed (time zone, licence, Max
        // Bandwidth; the link-up is noted here): the list goes to the air
        // unit again, from the radio thread.
        std::atomic<bool> region_due{false};
        void region_changed() { region_due.store(true); }
        // Whether AUTO may take a channel (centre MHz) where the pilot is, at
        // the width the link runs: at least 20 MHz (a link starts on 5 and
        // widens), 40 only while it is on 40, never past Max Bandwidth.
        bool region_usable(int mhz);
        std::atomic<int> link_bw_mhz{20};   // the link's width now (bandwidth events)
        int tx_power_dbm;
        std::atomic<int> tx_power_mw;   // stock's encoding: N = hold N mW, N+1 = auto capped at N
        // The power chosen in the menu (saved per air unit); tx_power_mw is it
        // fitted to what the air unit connected now is offered (ar_pwr_fit),
        // so a Lite's 100mW AUTO never replaces a 500mW AUTO chosen for a Lite+.
        std::atomic<int> tx_power_want_mw;
        // The air unit's project number (TLV 0x11: 4 Lite, 6 RC, 7 Lite+), 0 until
        // it reports; picks the power levels it is offered (ar_pwr_offered).
        std::atomic<int> air_prj{0};
        void save_unit_record();     // what it said of itself, under its own name only
        void say_not_kept();
        static std::string unit_key(unsigned mac);   // the settings key of a unit
        static std::string unit_key(const uint8_t* mac) { return unit_key((unsigned)mac[0] << 24 | (unsigned)mac[1] << 16 | (unsigned)mac[2] << 8 | mac[3]); }
        void clear_air_info();       // the radio thread's
        void forget_air_unit();      // ...with what the unit is: nothing of it holds for the next one
        void flush_link();           // what the link that went down still has queued, and half read
        bool link_flushed_ = false;  // done since the last link-up
        void drop_stream();          // the video stream's half-read packet, its place kept
        // Down since the run loop last looked: who is on the link now is not read
        // yet, and what still comes in may be the last one's.
        bool drop_unseen() const { return link_downs_.load() != link_downs_seen_; }
        // Who is on the link was read on this very link (its count of drops), and
        // nothing older is queued before what comes in now. Only then is anything
        // it says of itself taken, or kept: a queue read late, a link that
        // re-formed, one without events - none of them can credit one unit with
        // another's words. (A replayed capture has no unit to mistake.)
        bool unit_read() const {
            return !replay_path.empty() || (unit_known_ && !flush_owed_ && unit_downs_ == link_downs_.load() && link_state_.load() == 2);
        }
        bool     unit_known_ = false;    // identify_peer() has read it, at...
        unsigned unit_downs_ = 0;        // ...this many drops (link_downs_)
        uint64_t identify_again_ms_ = 0;
        unsigned unit_epoch_ = 0;        // counts the units forgotten: an ack belongs to one
        bool     flush_owed_ = false;    // not all of the old link's is out yet
        size_t   flush_read_[3] = {};    // of the control, video and MSP sockets
        bool     flush_done_[3] = {};
        void     flush_some();
        void     unit_first_read(unsigned downs);
        enum class From { Pilot, Unit };                      // whose word it is
        bool     key_still_on(const char* what, From from);   // before anything is stored under sky_cfg_key
        std::vector<uint8_t> flush_buf_;
        bool     same_unit_back();       // a link re-formed: the unit it was
        bool     hs_unit_still_on();     // the handshake's, asked of the radio now
        std::atomic<bool> air_info_clear_{false};   // the link went down: clear_air_info on the radio thread
        // A setting the radio loads with (its firmware, a stock radio's
        // bandwidth cap) changed: saved now, then the radio and kestrel-gnd
        // restarted with it, from a shell of their own.
        void restart_with(const Setting<int>& setting, int value, const char* why);
        // kestrel-air's capabilities, named for the INFO tab, by the feature bit
        // (or AirInfo::said bit) that says the air unit has it on.
        struct AirCap { uint16_t bit; const char *key; const char *name; };
        static const AirCap kAirCaps[16];
        // What the air unit has on, by name: its feature bits and what it said.
        static std::vector<std::string> cap_names(const AirInfo &a);
        int air_floor_us;       // fastest capture -> first slice (air_floor_ms), see air_delay_for
        std::atomic<bool> tx_power_auto{false};   // the radio thread's, read by the stats thread
        void apply_tx_power(int mw); // PA output; stock uses 24
        // Our radio's own power by the level: its board's (gnd::uplink_dbm).
        const gnd::UplinkLevels uplink_;
        bool skip_handshake;
        // Air-unit standby / low RF power: -1 leaves it alone, 0/1 is pushed
        // once after every handshake. Re-sending matters because our
        // SET_CONFIG is a byte-copy of a stock capture, so whatever standby
        // state that capture held is replayed at each link-up.
        int  standby_mode;
        // BB_SET_PRJ_DISPATCH cmd 138. Stock sends this at link bring-up and we
        // never did; see send_prj_rf_config(). -1 on either disables the call.
        int  prj_rf_bw;      // stock: 4
        int  prj_rf_pwr_mw;  // stock: 500
        // Air-side bandwidth, sky cmd 0x24. UNVERIFIED units - stock's GUI
        // stores MHz (5/10/20/40, 255=auto) but whether the sky command carries
        // MHz or a bb_bandwidth_e gear is not established. -1 disables.
        int  air_bw;
        std::atomic<int>  max_kbps;   // ar8030_max_kbps: the video bitrate cap sent at link-up, 0 = none
        std::atomic<int>  max_exp_us; // ar8030_max_exp_us: the exposure cap, sent when its info says maxexp=1
        std::atomic<int>  antiflicker_hz; // ar8030_antiflicker_hz: 50 or 60 Hz mains (0 off), sent when its info says antiflicker=1
        std::atomic<int>  strips;     // ar8030_strips: asked of an air unit whose info says strips=N/M (1: none)
        std::atomic<int>  early_strip_frac; // ar8030_early_strip_frac: per mille, sent when its info says earlyfrac=1
        std::atomic<int>  ring_cap_ms; // ar8030_ring_cap_ms: the ring's age cap, sent when its info says ringcap=1
        std::atomic<int>  bitrate_share; // ar8030_bitrate_share: flat share permille, sent when its info says bitrateshare=1
        std::atomic<int>  binning_filter; // ar8030_binning_filter: ISP gate on/off, sent when its info says binningfilter=1
        std::atomic<int>  codec_clock; // run89 enum
        std::atomic<int>  codec_clock_air; // derived commanded air MHz
        std::atomic<int>  codec_clock_goggle; // derived commanded goggle MHz
        std::atomic<int>  rdo_skip;       // ar8030_rdo_skip: Wave5 rdo_skip on/off, sent when its info says rdoskip=1
        std::atomic<int>  strip_shape;    // ar8030_strip_shape: per-strip bitrate profile, sent when its info says stripshape=1
        std::atomic<int>  loop_filter;    // ar8030_loop_filter: HEVC loop filter on/off, sent when its info says loopfilter=1
        std::atomic<int>  strip_geom;     // ar8030_strip_geom: strip CTU-row split, sent when its info says stripgeom=1
        std::atomic<int>  search_prune;   // ar8030_search_prune: encoder search prune, sent when its info says searchprune=1
        std::atomic<int>  strip_overlap;  // ar8030_strip_overlap: strip overlap rows profile, sent when its info says stripoverlap=1
        std::atomic<int>  chroma_qp;      // ar8030_chroma_qp: PPS chroma QP offset profile, sent when its info says chromaqp=1
        std::atomic<int>  queue_reorder;  // ar8030_queue_reorder: queue reorder shadow, sent when its info says qreorder=1
        std::atomic<int>  predict_mcs;    // ar8030_predict_mcs: predictive MCS shadow, sent when its info says predict=1
        std::atomic<int>  byte_cap;       // ar8030_byte_cap: actuating byte cap OFF/SOFT/HARD, sent when its info says bytecap=1
        std::atomic<int>  hts_poke;       // TEMPORARY HTS poke: session-only, sent only when the row moves
        std::atomic<int>  binned544;      // ar8030_binned544: bench variant on/off, sent when its info says binned544=1
        std::atomic<int>  debug540;       // TEMPORARY ar8030_debug540 packed, sent when its info says debug540=1
        // Its info's strips=N/M, and run= (new at each kestrel-air start).
        std::atomic<int> air_strips_now_{0}, air_strips_max_{0};   // written by the info, read by apply()
        // Its info said earlyfrac=1: a bool of its own, because no bit is free
        // in the 16-bit info space (0x01..0x8000 are all taken).
        std::atomic<bool> air_takes_early_frac_{false};   // written by the info, read by apply()
        // Its info said ringcap=1: likewise a bool of its own.
        std::atomic<bool> air_takes_ring_cap_{false};     // written by the info, read by apply()
        // Its info said bitrateshare=1: likewise a bool of its own.
        std::atomic<bool> air_takes_bitrate_share_{false}; // written by the info, read by apply()
        // Its info said binningfilter=1: likewise a bool of its own.
        std::atomic<bool> air_takes_binning_filter_{false}; // written by the info, read by apply()
        std::atomic<bool> air_takes_codec_clock_{false};
        // Its info said rdoskip=1 / stripshape=1: bools of their own.
        std::atomic<bool> air_takes_rdo_skip_{false};     // written by the info, read by apply()
        std::atomic<bool> air_takes_strip_shape_{false};  // written by the info, read by apply()    // written by the info, read by apply()
        // Its info said loopfilter=1 / htspoke=1: bools of their own.
        std::atomic<bool> air_takes_loop_filter_{false};  // written by the info, read by apply()
        std::atomic<bool> air_takes_strip_geom_{false};  // written by the info, read by apply()
        std::atomic<bool> air_takes_search_prune_{false};  // written by the info, read by apply()
        std::atomic<bool> air_takes_strip_overlap_{false}; // written by the info, read by apply()
        std::atomic<bool> air_takes_chroma_qp_{false};     // written by the info, read by apply()
        std::atomic<bool> air_takes_queue_reorder_{false}; // written by the info, read by apply()
        std::atomic<bool> air_takes_predict_{false};       // written by the info, read by apply()
        std::atomic<bool> air_takes_byte_cap_{false};      // written by the info, read by apply()
        // Its info said logstream=1 (or a chunk proved it): the
        // air log stream (sky cmd 0x42 with cursor resume,
        // KA_MSG_LOG 0x60 v1/v2 chunks to the SD sidecar,
        // base/air_log.hpp). Commanded by Debug Info through the
        // gate below, on the radio thread alone, only while the
        // sidecar can write.
        std::atomic<bool> air_takes_log_stream_{false};
        bool air_log_cap_known_ = false;  // an info/announce judged it
        air_log::Gate air_log_gate_;
        air_log::FrameScanner air_log_scanner_;
        uint64_t air_log_tick_ms_ = 0;
        // Send-failure episode: the gate retries a failed 0x42
        // every kSendRetryMs; the commanded line is said on the
        // first failure of an episode (per value) and on the
        // success that ends it, never once per retry.
        int air_log_send_failed_value_ = -1;
        void air_log_send(int value, uint64_t t, const char* context);
        void air_log_housekeeping();  // radio thread: gate tick + sends
        void note_air_log_chunk(const air_log::Chunk& chunk);
        // Applied-state echo (run114, radio/echo_shadow.hpp):
        // shadow only - log + grader, no menu row, no model/HUD
        // state, no actuator reads it. Its info said echo=1: a
        // bool of its own, like bytecap. Debug Info commands the
        // enable beside the log stream (echo_housekeeping on the
        // radio thread); 0x5f is never sent to incapable air.
        // All echo state is radio-thread-local: sends, INFO,
        // picture commit and housekeeping share that thread, so
        // no new lock or thread.
        std::atomic<bool> air_takes_echo_{false};
        bool air_echo_cap_known_ = false;  // an info/announce judged it
        echo_shadow::Machine echo_;
        bool echo_enabled_sent_ = false;   // 0x5f=1 landed, not yet disabled
        uint64_t echo_tick_ms_ = 0, echo_log_ms_ = 0;
        uint64_t echo_send_retry_ms_ = 0;
        int echo_send_failed_value_ = -1;
        bool echo_debug_was_on_ = false;
        // Candidate stashed by the extras walk (consume_bytes),
        // committed by the header's emit_nal once sane/first-
        // slice/!stale/forward-dedupe are judged there.
        bool echo_cand_have_ = false;
        echo_shadow::Sample echo_cand_{};
        uint16_t echo_cand_pic_ = 0;
        uint32_t echo_cand_cap32_ = 0;
        void echo_housekeeping();          // radio thread, beside air_log
        void echo_print_events(const echo_shadow::Events& ev);
        // Record a sent sky frame (seq/cmd/payload from the built
        // frame) if its cmd is in the recordable class.
        void echo_record_frame(const std::vector<uint8_t>& f, uint64_t now);
        std::atomic<bool> air_takes_hts_poke_{false};     // TEMPORARY, written by the info, read by apply()
        // Its info said binned544=1: likewise a bool of its own.
        std::atomic<bool> air_takes_binned544_{false};      // written by the info, read by apply()
        // TEMPORARY: its info said debug540=1.
        std::atomic<bool> air_takes_debug540_{false};       // written by the info, read by apply()
        // Its info said retxcap=1: likewise a bool of its own. The Link
        // Profile the air radio is asked for: the menu's while our radio
        // is Open8030, BALANCED (uncapped, stock) while it is not - the
        // profile row is an Open8030 setting here, and a cap left on the
        // downlink alone would silently outlive it.
        std::atomic<bool> air_takes_retx_cap_{false};     // written by the info, read by apply()
        // Link Fallback (radio/link_fallback.hpp): the saved selection, the
        // ladder's rung and score as last ticked (stats thread), and
        // whether the air unit says linkfallback=1 (or legacy race=1).
        // Actuation happens only with that capability: without it the ladder still scores/logs where
        // the counters exist, but nothing is sent and no cap moves -
        // never actuate blind. OFF: the ladder is not ticked at all.
        std::atomic<int> link_fallback_mode_{0};        // 0 OFF, 1 AUTO, 2 LOCK R0
        std::atomic<int> link_fallback_rung_{-1};       // 0..2, -1 OFF
        std::atomic<int> link_fallback_score_{-1};      // fast score 0..100, -1 none
        std::atomic<bool> air_takes_link_fallback_{false};
        // Fire-and-forget rung send parked for the radio thread (the
        // sky sequence counter is its alone): -2 none, 0..2 rung,
        // 255 off. Set on rung/mode/link changes and at 1 Hz refresh.
        std::atomic<int> link_fallback_send_{-2};
        // R2's width cap, once R2 has held ~500 ms (narrowing last);
        // widening waits for the up-step/OFF. Stats thread writes.
        std::atomic<bool> link_fallback_width_cap_{false};
        bool link_fallback_active() const { return link_fallback_mode_.load() != 0 && air_takes_link_fallback_.load(); }
        int link_fallback_eff_profile() const { return link_fallback_active() ? 0 : link_profile.load(); }
        int link_fallback_eff_max_mcs() const {
            const int m = max_mcs.load();
            return link_fallback_active() && link_fallback_rung_.load() == 2 ? (m < 0 ? 6 : std::min(m, 6)) : m;
        }
        int link_fallback_eff_max_bw() const {
            const int m = max_bw_mhz.load();
            return link_fallback_active() && link_fallback_width_cap_.load() ? std::min(m == 0 ? 40 : m, 20) : m;
        }
        void link_fallback_housekeeping();   // stats thread: score, ladder, logs
        void predict_housekeeping(); // stats thread: predictive MCS shadow (run 66)
        // Stats-thread predictor state (predict_housekeeping alone).
        // OFF returns on the one atomic read: today exactly, Link Fallback
        // untouched. SHADOW is log-only - no cap, no scale.
        struct PredictPending {
            bool used = false;
            int rule = 0;
            uint64_t fire_ms = 0;
            int fire_label = -99, fire_rung = -1;
            int64_t drop_at_ms = -1;   // first label drop after the fire
            uint32_t blocks = 0, known = 0, stalls = 0;
        };
        predict::History predict_hist_;
        PredictPending predict_pending_[8];
        uint64_t predict_tick_ms_ = 0, predict_log_ms_ = 0;
        uint32_t predict_prev_blocks_ = 0, predict_prev_known_ = 0, predict_prev_stalls_ = 0;
        bool predict_prev_valid_ = false, predict_was_on_ = false, predict_was_linked_ = false;
        int predict_last_label_ = -99, predict_last_bw_ = -1;
        int predict_fec_prev_ = -1;
        uint64_t predict_fec_seen_ms_ = 0;
        uint64_t predict_last_fire_ms_[predict::kRuleCount] = {};
        uint64_t predict_last_fire_any_ms_ = 0;
        double predict_last_margin_ = 99.0, predict_last_slope_ = 0.0;
        // Cumulative since link-up/toggle-on (printed on toggle-off
        // and link loss) and the 5 s window beside them.
        unsigned predict_ticks_ = 0, predict_valid_ = 0;
        unsigned predict_fires_[predict::kRuleCount] = {};
        unsigned predict_hits_[predict::kRuleCount] = {};
        unsigned predict_false_[predict::kRuleCount] = {};
        unsigned predict_drops_ = 0, predict_drops_hit_ = 0;
        uint64_t predict_lead_sum_ms_ = 0;
        unsigned predict_lead_n_ = 0;
        unsigned predict_w_ticks_ = 0, predict_w_valid_ = 0, predict_w_fires_ = 0;
        unsigned predict_w_drops_ = 0, predict_w_hit_ = 0, predict_w_false_ = 0;
        void predict_reset_totals();
        void predict_print_totals(const char* why);
        void link_fallback_send_pending();   // radio thread: the parked rung frame
        // Stats-thread ladder state (link_fallback_housekeeping alone).
        link_fallback::Ladder link_fallback_ladder_;
        uint32_t link_fallback_prev_blocks_ = 0, link_fallback_prev_known_ = 0, link_fallback_prev_stalls_ = 0;
        bool link_fallback_prev_valid_ = false;
        int link_fallback_ladder_mode_ = -1;             // mode the ladder was set to
        bool link_fallback_was_linked_ = false;
        uint64_t link_fallback_tick_ms_ = 0, link_fallback_log_ms_ = 0, link_fallback_refresh_ms_ = 0;
        bool link_fallback_rec_warned_ = false;
        std::atomic<int> link_fallback_fec_x10000_{0};   // held LDPC error ratio
        std::atomic<uint64_t> link_fallback_fec_ms_{0}; // producer stamp of last FEC update (run 109)
        std::atomic<int> link_fallback_snr_x10_{0};      // q_words mean SNR, dB x10
        std::atomic<int> link_fallback_mcs_label_{-99};  // q_words newest MCS label
        std::atomic<uint64_t> link_fallback_snr_ms_{0}; // producer stamp (now_ms) of last SNR/label update
        int air_link_profile() const {
            return radio_fw.load() == 1 ? link_profile.load() : 1;
        }
        uint64_t strips_asked_ms_ = 0;
        std::string air_run_;
        int strips_wanted() const {
            const int s = strips.load(), m = air_strips_max_.load();
            return !strips_supported() || s < 2 || m < 2 || rec_stream_ ? 1 : std::min(s, m);
        }
        bool stream_decode;   // KESTREL_STREAM_DECODE / stream_decode: 0 (default on)
        std::atomic<int>  max_bw_mhz; // ar8030_max_bw_mhz: the video link bandwidth cap sent at link-up, 5/10/20/40, 0 AUTO (stock: 20 or 40)
        std::atomic<int>  max_mcs;    // ar8030_max_mcs: Open8030 here, the highest MCS its receive policy may use (-1: none)
        std::atomic<int>  steady;     // ar8030_steady: Open8030 here, a block sent again steps its MCS down (0/1)
        std::atomic<int>  bw_auto;    // ar8030_bw_auto: Open8030 here, width follows SNR (request 0x0c5a0039)
        // Open8030 here: the caps are due (at link-up, from the menu) while the
        // count in caps_req_'s bits 1.. is past caps_sent_, the one send_caps
        // last had taken; bit 0: from the menu, the offs sent too, to lift
        // what was set. One word, so a change made while send_caps is at it (a
        // try of up to 2 s) is not cleared with the one it sent.
        std::atomic<unsigned> caps_req_{2};
        unsigned caps_sent_ = 0;             // the stats thread's
        void caps_now(bool live) {
            unsigned v = caps_req_.load();
            while (!caps_req_.compare_exchange_weak(v, (v + 2) | (live ? 1u : 0u))) {}
        }
        std::atomic<int>  radio_fw;   // ar8030_firmware: 0 stock, 1 Open8030 (bb_only.sh loads it with the radio)
        std::atomic<int>  link_profile;   // ar8030_link_profile: 0 low latency, 1 balanced, 2 quality (request 0x0c5a0038)
        // ar8030_frame_mode (RADIO > Radio Frame): the TDD frame mode asked of
        // the radio at start and after every link-up, 2 short or 0 standard
        // (set_frame_mode()); frame_mode_changed: the menu changed it, send now.
        std::atomic<int>  frame_mode;
        std::atomic<bool> frame_mode_changed{false};
        // Replay stock's startup SET sequence verbatim. See the .cpp.
        int  replay_stock_rf;
        // BB socket port carrying the flight controller's MSP stream, or 0 to
        // leave it alone. Opt-in: bb_socket_open() has no timeout (section 33),
        // so a port the air unit does not serve can wedge bring-up.
        int  msp_bb_port;
        // --debug-bb-dump: raw copy of the port-2 telemetry stream, for finding out
        // what the air unit actually sends. Capped so a forgotten flag cannot
        // fill the rootfs.
        std::string dump_path; // isolate: configure + RX only, never TX
        // --debug-replay: video from a file instead of the baseband (run_replay).
        // --debug-video-dump: the video socket's bytes to a file, as they
        // arrive - something to replay. Capped like dump_path.
        std::string replay_path, video_dump_path;
        bool decode_enabled; // --ar8030-decode; off = link/OSD only
        // --ar8030-mode WxH@FPS: retune the camera after the handshake.
        // 0 leaves whatever the stock handshake configured.
        int mode_w, mode_h, mode_fps, mode_chn;
        // Menu -> radio mode change. The OSD menu runs on its own thread and
        // must not call into the BB SDK, so it just parks an index here and the
        // RX thread applies it on its next pass. -1 = nothing pending.
        std::atomic<int> pending_mode_index{-1};
        void request_mode_index(int idx) { pending_mode_index.store(idx); }
        bool probe_modes;    // --debug-probe-modes: sweep and report acks
        bool probe_rf;       // --debug-probe-rf: which RF ioctls work here

        // Camera settings parked by the OSD menu thread (field id, value):
        // radio::CamField. Same reason as pending_mode_index: the menu must
        // not call the SDK.
        void request_setting(int field, int value);

        // RF controls. Which of these the baseband actually honours is decided
        // at run time in configure_link() from the ioctl return codes - on this
        // board BB_SET_BANDWIDTH answers -7, so the menu simply does not offer
        // it. Bits are published to the OSD via OSD::set_rf_caps().
        void request_rf(int field, int value);

        // ---- binding (pairing) -------------------------------------------
        // Binding is a baseband operation, so it has to run on the RX thread
        // like every other ioctl here. The menu thread and the front-panel
        // button thread only park a request, exactly as pending_mode_index
        // does, and read the result back through atomics so the OSD can draw
        // the state without taking a lock.
        //
        // It is a state machine stepped once per RX pass rather than a
        // blocking 30-second loop: the RX thread is also what keeps the OSD
        // repainting when no video is arriving, so blocking it would freeze
        // the very indicator that exists to show binding is happening.
        // BIND_LINKED: the window was closed because the radio started
        // hearing an air unit on its own, so there was nothing left to find.
        // Distinct from BIND_FAILED, which means the window ran out in
        // silence - opposite situations that must not share a caption.
        std::atomic<int> bind_state{gnd::BIND_IDLE};      // gnd::BindState
        // The unit on the link, once read (0: none, or not a paired one), of how
        // many paired, and whether another was linked last.
        std::atomic<unsigned> linked_peer_{0};
        std::atomic<int>  paired_count_{0};
        std::atomic<bool> linked_other_{false};
        std::atomic<bool> linked_unnamed_{false};    // on a paired unit, and not told which
        std::atomic<int> bind_secs_left{0};  // countdown while RUNNING
        std::atomic<unsigned> bind_peer{0};  // peer MAC, packed big-endian
        void request_bind() { bind_request.store(1); }
        bool bind_busy() { return bind_state.load() == gnd::BIND_RUNNING; }
        // How long the radio listens for an air unit, and how long a finished
        // result stays on screen before the indicator clears itself.
        //
        // Stock hardcodes 30s. That is too short here, and the reason is the
        // air unit rather than the radio: it only accepts pairing during a
        // window that opens 25-40s AFTER it boots, so a 30s ground window has
        // to be started at exactly the right moment in the air unit's boot to
        // overlap at all. Measured by hand, that is close to unhittable.
        //
        // 120s lets the natural sequence work instead: press bind, then power
        // cycle the air unit and let it come up inside the window. A second
        // press cancels, so a long window costs nothing.
        static const int kBindWindowS      = 120;
        static const int kBindResultHoldMs = 6000;
    private:
        std::atomic<int> bind_request{0};
        void bind_step();                       // one non-blocking pass
        bool bind_begin();
        void bind_finish(bool ok, const uint8_t peer[4], bool cancelled = false);
        // Persist a newly bound air unit into /factory/user_cfg.json so the
        // pairing survives a reboot. Returns false if it could not be written;
        // the bind itself still holds for this session.
        bool save_paired_mac(const uint8_t mac[4]);
        uint64_t bind_started_ms_   = 0;
        uint64_t bind_next_poll_ms_ = 0;
        uint64_t bind_done_ms_      = 0;
        // Whether the air unit was already talking when the window opened.
        // If it was, this is a deliberate bind of a SECOND air unit while the
        // first is connected, and traffic is not a reason to stop.
        bool     bind_had_data_     = false;
        int      bind_role_         = 1;        // BB_ROLE_DEV until GET_STATUS says otherwise
        // Stability filter for the pair result. Stock requires the same peer
        // address to come back unchanged 11 polls running before it accepts
        // it, restarting the count on any change - early in a window the radio
        // reports addresses that then vanish.
        static const int kBindStableReads = 10; // accept on the 11th agreeing read
        uint8_t  bind_seen_[8][4]   = {};
        int      bind_seen_n_[8]    = {};

        // Annex-B accumulator: bb_socket_read() returns arbitrary chunks, so a
        // NAL can straddle reads. We keep a rolling buffer and only emit
        // complete NALs (i.e. up to the *next* start code) - or up to the end
        // of the air unit's packet, when its header says where that is.
        std::vector<uint8_t> accum;
        uint64_t accum_base_ = 0;        // stream offset of accum[0]
        uint64_t open_nal_ = 0, open_scanned_ = 0;   // the NAL the last read left open, and how far it was looked through
        uint64_t pkt_end_pos_ = 0;       // stream offset just past the open packet's trailer, 0 = unknown
        // The slice checksum kestrel-air puts in each packet's extras (06 02
        // <XOR32>): checked once the payload is all here (check_slice_xor).
        bool     xor_pending_ = false;
        uint64_t xor_start_ = 0;         // stream offset of the payload
        uint32_t xor_len_ = 0, xor_want_ = 0;
        uint64_t xor_checked_ = 0, xor_bad_ = 0, xor_unchecked_ = 0;
        void     check_slice_xor();
        long long bytes_received = 0;
        uint64_t period_start = 0;
        uint64_t stats_frame_ms_ = 0;    // update_stats: the last frame's arrival (a gap starts a new period)
        uint64_t last_tick_ms = 0;
        uint64_t last_data_ms = 0;   // last read that returned video bytes
        // Last byte off the telemetry socket, and when we last re-sent the
        // handshake because of the gap between the two. An air unit that is
        // talking on port 2 but silent on port 3 is present and linked but has
        // lost its streaming state - which is a different fault from an air
        // unit that is simply off, and the only one re-handshaking can fix.
        uint64_t last_ctrl_ms = 0;
        uint64_t last_rehandshake_ms = 0;
        int      rehandshakes = 0;
        // The radio's own view of the link, polled in the run loop. The
        // handshake has to ride a link that is actually up: sent before the
        // radios have associated it goes into the air and nothing answers.
        int      last_link_state = -1;
        // Boot/link-up timing (run 45, log only): when run() started,
        // when the link last came up / went down, and whether the
        // first measured picture of this link-up is still to log.
        // Before, link-up speed could only be guessed from untimed
        // log lines - the SD log carries no timestamps.
        uint64_t run_start_ms_ = 0;
        std::atomic<uint64_t> link_up_ms_{0};
        uint64_t link_down_ms_ = 0;
        std::atomic<bool> first_pic_pending_{false};
        // The last handshake's first frame sent with the link up (-1: none),
        // and whether connect_bb()'s went over the link the run loop is about
        // to see come up - with the link-event count at its end.
        int      hs_linked_from_ = -1;
        unsigned hs_linked_events_ = 0;     // link_events_ as hs_linked_from_'s frame went
        bool     hs_moved_ = false;         // the last full handshake ended with AUTO's move
        bool     connect_hs_on_link_ = false;
        int      connect_hs_from_ = -1;     // hs_linked_from_ of connect_bb()'s handshake
        unsigned connect_hs_events_ = 0;
        // Handshakes the run loop sends: whether the air unit can have heard all
        // of one, and when it goes again if not (0: nothing owed).
        void run_handshake(bool link_up, int only_first = -1);
        int      hs_lost_ = 0;                 // frames of the last one the radio did not take
        int      hs_tries_ = 0;
        uint64_t hs_owed_ms_ = 0;
        static constexpr int kHsTries = 3;
        // Drops, counted by the event: one that is over before the run loop
        // looks is no change of link_state_, and a drop all the same.
        std::atomic<unsigned> link_downs_{0};
        std::atomic<uint64_t> link_down_at_ms_{0};
        unsigned link_downs_seen_ = 0;
        // Up, and taken up by the run loop: its unit is read. Up and not that,
        // it may be another unit than the menu's requests were made for.
        bool link_settled() const { return link_state_.load() == 2 && last_link_state == 2 && !drop_unseen(); }
        // For the timed reopens (radio::reopen_due).
        uint64_t opened_ms_ = 0;               // connect_bb() done
        uint64_t bind_seen_ms_ = 0;            // last a bind window open: its time does not count
        uint64_t retune_down_ms_ = 0;          // the link dropped right after a bandwidth change (0: no)
        uint64_t link_lost_ms_ = 0;            // a link went down and has not come back (0: none)
        bool     lost_reopened_ = false;       // reopened for that loss: not again until a link
        uint64_t last_scan_ms = 0;
        std::atomic<int> link_freq_mhz{0};   // real link frequency, from BB_GET_STATUS (the stats thread)
        bool     scan_logged = false;
        uint64_t last_stat_ms = 0;
        int dumped_reads = 0;
        unsigned long long total_bytes = 0;
        unsigned long long nal_count = 0;
        unsigned long long ctrl_bytes = 0;  // telemetry drained off port 2
        unsigned long long msp_bytes = 0;   // FC MSP drained off msp_bb_port
        std::atomic<int> last_link_kbps{0};      // written by the stats thread
        std::atomic<int> last_bw_idx{-1};        // written by the stats thread
        int last_bw_rx_idx = -1;  // rx_status's gear, kept only for the log
        bool air_cfg_logged = false;
        uint8_t  last_air_angle = 0;
        uint16_t last_air_w = 0, last_air_h = 0;
        uint8_t  last_air_fps = 0;
        uint8_t  last_air_dnr3d = 0;
        uint8_t  last_air_focus = 0;
        void*              dump_fp = nullptr;
        unsigned long long dump_written = 0;
        void*              video_dump_fp = nullptr;
        unsigned long long video_dump_written = 0;
        // Set when the link comes back: drop video until the stream is arriving
        // at the rate it was captured, then restart from the next keyframe.
        //
        // A reconnecting air unit dumps its startup buffer as fast as the link
        // will carry it - pictures captured 16.7ms apart arriving 0-4ms apart -
        // so the first seconds are history played at up to 16x. Waiting for a
        // keyframe alone does not help: that burst is new-stream data and opens
        // with one. Cadence is the signal that actually separates catching up
        // from being live, and both halves of it are already in every picture
        // header.
        bool     resync_          = false;
        int      resync_live_     = 0;   // consecutive pictures at real-time pace
        uint64_t resync_start_ms_ = 0;
        uint64_t resync_prev_us_  = 0;   // arrival of the previous picture
        uint32_t resync_prev_cap_ = 0;   // air-side capture stamp of the same
        // Three in a row, so one straggler in the burst cannot end it early.
        static constexpr int      kResyncLive  = 3;
        // ...and a ceiling, so a stream that never settles still shows a
        // picture rather than leaving the goggle on the lock screen for good.
        static constexpr uint64_t kResyncMaxMs = 5000;

        // The radio queries behind the HUD run on a thread of their own, so
        // the video never waits for a radio reply: on the video thread the
        // 3 s batch held a picture up by 2-3 ms every time. It polls the link
        // state (400 ms), the link figures and distance (3 s) and the channel
        // scan; the video thread acts on what it finds through the atomics.
        std::thread stats_thread;
        std::mutex stats_mu;
        std::condition_variable stats_cv;
        bool stats_stop = false;
        void start_stats();
        void stop_stats();
        void stats_run();
        std::atomic<int> link_state_{-1};          // newest: poll or event
        std::atomic<unsigned> link_events_{0};     // link-state events so far
        // An event's state against the stats poll's (on_link_event). Taken by
        // the library's reader, which the video's writes and reads wait on,
        // and by the stats thread, which is an ordinary one: it lends.
        bus::PiMutex link_state_mtx_;
        std::atomic<uint64_t> bw_change_ms_{0};    // the last bandwidth-change event (12)
        std::atomic<uint64_t> frame_mode_due_ms_{0}; // a link came up: frame mode 2 owed from then (0: none)
        // The video link's bandwidth gear (bb_bandwidth_e), -1 = no link. From
        // the bandwidth-change events: BB_GET_STATUS reports the uplink's 2.5 MHz.
        std::atomic<int> video_bw_idx_{-1};
        std::atomic<int> stat_mcs_{-1}, stat_dist_{-1};
        std::atomic<int> stat_snr_x10_{0};   // BB_GET_1V1_INFO self SNR, dB x 10 (stats thread)
        std::atomic<int> stat_gains_{0};     // BB_GET_1V1_INFO gain_a | gain_b << 8 (per-antenna AGC)
        // Run 46 antenna/diversity logging, packed for the 3 s line:
        // peer gain a/b, LFS lo/hi gain a/b, LNA bypass bits, rf_1tx;
        // and the LFS lo/hi chan_snr raw values.
        std::atomic<uint64_t> stat_ant_{0};
        std::atomic<uint32_t> stat_lfs_snr_{0};
        std::atomic<bool> stats_soon_{false};      // refresh the link figures early
        // The link figures as last published (publish_link_stats): what a
        // call that fails keeps, for a few passes of failing in a row.
        gnd::LinkStats link_st_last_;
        // The distance as last pushed (event 15), and the frames whose SNR
        // the HUD has had (poll_resends).
        std::atomic<uint64_t> dist_pushed_ms_{0};
        uint32_t snr_done_ = 0;
        bool snr_done_valid_ = false;
        int snr_sum_ = 0, snr_n_ = 0;  // the frames' SNR since the last pass (0.25 dB)
        int link_st_fails_[3] = {};                // BB_GET_1V1_INFO, BB_GET_STATUS, BB_GET_MCS
    public:
        // ar_libre's event callbacks (on its reader thread): raw payloads.
        void note_drop();
        void on_link_event(const uint8_t* p);
        void on_mcs_event(const uint8_t* p);
        void on_logged_event(int ev, const uint8_t* p);
    private:
        // When the data of the last video read came off USB, from the kernel
        // (ar_libre's arlink_socket_rx_ns), or 0 when not known.
        uint64_t read_rx_us = 0;

        // Capture -> arrival, per picture. The video header's capture stamp
        // is the air unit's CLOCK_MONOTONIC in microseconds (checked against
        // the encoder's PTS in /proc/umap/venc), so arrival - capture is the
        // true delay plus a constant clock offset. The offset comes out as
        // the smallest such difference seen lately, which is the offset plus
        // the fastest a picture ever makes it; that fastest time is a
        // property of the air pipeline and was measured with both clocks
        // synced through a host (air_floor_us, air_floor_ms). A window, not an
        // all-time minimum: the two crystals drift apart by ~7 ppm.
        static constexpr int kAirWinSlots = 8;          // x 500 ms
        int64_t  air_win_min[kAirWinSlots];
        uint64_t air_win_slot[kAirWinSlots] = {};
        uint64_t cap_us64 = 0;          // last header's stamp, unwrapped
        uint32_t cap_last32 = 0;
        uint64_t cap_last_local_us = 0; // when it came, on this clock
        uint32_t cap_wraps = 0;
        bool     cap_valid = false;
        unsigned hdr_fps = 0;           // from the header, for the calibration
        float    air_delay_ms = -1.0f;  // EWMA of it, for the stats line
        uint32_t air_delay_for(uint64_t recv_us);

        // Who the air unit says it is. kestrel-air announces itself in its
        // version message (cmd 0x04, bytes 1..4: "KA", protocol, feature bits);
        // the stock air app sends zeros there. Reset at every link-up, since the
        // next air unit may be the other kind. The feature bits are kestrel-air's
        // (sky.h there): 1 = per-slice air-side times in the header bytes 35..41,
        // 2 = intra refresh (keyframes only when asked for), 4 = the camera's IMU
        // (samples as SEI in the video), 32 = the flight controller's IMU instead
        // (MSP_RAW_IMU polled 20 a second, relayed as every MSP response is).
        static constexpr uint8_t kAirFeatLatInfo = 0x01;
        static constexpr uint8_t kAirFeatIntraRefresh = 0x02;
        static constexpr uint8_t kAirFeatCamImu = 0x04;
        // Atomic: the stats thread reads them too (the frame mode asked).
        std::atomic<bool> air_ver_seen_{false};
        std::atomic<bool> air_kestrel_{false};
        uint8_t  air_proto_ = 0;
        uint8_t  air_feat_ = 0;
        unsigned air_untagged_ = 0;      // sane headers in a row without the tag
        unsigned air_stock_hdrs_ = 0;    // headers since link-up, none tagged, nothing decided
        bool     air_hdr_tag_ = false;   // seen in a slice header, which is more reliable than the message
        void note_air_version(const uint8_t *pl, size_t n);
        void note_air_info(const uint8_t *pl, size_t n);
        void note_air_frame(const uint8_t *pl, size_t n);   // KA_MSG_FRAME
        // What the air unit says it is, the radio's own copy (its threads
        // only): published on Bus::air_info whenever it changes.
        bus::PiMutex air_info_mtx_;
        AirInfo air_info_;
        void publish_air_info();
        void note_air_prj(int prj, const char *from);   // what the air unit is: its power levels
        // The power levels this air unit is offered: its project's, and kestrel-air's
        // own (kAirFeatPwrLvl) once it has said it takes them.
        // The power levels it takes (ar_pwr_offered): 0 stock's, 1 kestrel-air's, 2 with 400 mW.
        int air_pwr_fine() const {
            if (!air_kestrel_ || !(air_feat_ & kAirFeatPwrLvl)) return 0;
            return (air_info_feat_ & kAirFeatPwr400) ? 2 : 1;
        }
        void refit_air_power();   // the chosen power fitted to them (the menu's choice is kept)
        void note_air_announce(bool ka, uint8_t proto, uint8_t feat);
        // Air-side times of each slice, us, over 5 s windows, from the header.
        std::vector<uint32_t> lat_enc_, lat_queue_, lat_write_;
        unsigned lat_depth_max_ = 0;
        uint64_t lat_log_ms_ = 0;
        void note_air_latency(const uint8_t *hdr);
        // The radio's AP clock (BB_GET_AP_TIME, ms), which the air unit also
        // stamps into bytes 26..29 of each header: our now_us() minus the AP
        // clock, in us, refreshed once a second. With it each picture's
        // capture is a moment on our clock, so the air delay is measured
        // instead of pinned to air_floor_us.
        static constexpr uint8_t kAirFeatApClock = 0x08;   // byte 2: the stamp's sub-ms part
        static constexpr uint8_t kAirFeatMaxBw = 0x10;     // takes the goggle's bandwidth cap (sky 0x41)
        static constexpr uint8_t kAirFeatFcImu = 0x20;     // the flight controller's IMU (the Lite+: none on the camera)
        static constexpr uint8_t kAirFeat864p120 = 0x40;   // 864p120: its camera's 1536x864 window at 120 fps
        static constexpr uint8_t kAirFeatPwrLvl = 0x80;    // TX power: 150, 200, 316 mW and their AUTO (151, 201, 317), AUTO at every level
        // Said in its info (KA_MSG_INFO), the header's byte being full: 864p144
        // (864p144=1), its OS02K10's 1536x864 window at 144 fps.
        static constexpr uint16_t kAirFeat864p144 = 0x100;
        // And pwr400=1: TX power takes 400 mW (25 dBm) and its AUTO (401).
        static constexpr uint16_t kAirFeatPwr400 = 0x800;
        // ... and maxexp=1: it takes VIDEO > Max Exposure (sky 0x43) while it runs.
        static constexpr uint16_t kAirFeatMaxExp = 0x1000;
        // ... and strips=N/M with M > 1, on a goggle that can join them
        // (strips_supported()): VIDEO > Strips is listed.
        static constexpr uint16_t kAirFeatStrips = 0x2000;
        // ... and 720p90=1: it has 720p at 90 fps (the P1 Air), which the
        // Video Mode row offers it (asked for at 90: sky::kFpvModes).
        static constexpr uint16_t kAirFeat720p90 = 0x4000;
        // ... and antiflicker=1: it takes VIDEO > Anti-Flicker (sky 0x45) while
        // it runs. The last bit of the sixteen free.
        static constexpr uint16_t kAirFeatAntiFlicker = 0x8000;
        static constexpr uint16_t kAirInfoFeats = kAirFeat864p144 | kAirFeatPwr400 | kAirFeatMaxExp |
                                                  kAirFeatStrips | kAirFeat720p90 | kAirFeatAntiFlicker;
        // No feature bits, only AirInfo::said, for the INFO tab: its frame
        // (KA_MSG_FRAME) came, and its info says the sensor's readout.
        static constexpr uint16_t kAirSaidFrameClock = 0x200;
        static constexpr uint16_t kAirSaidSensorTiming = 0x400;
        // Atomic: reset with the info by the link-down event too (ar_libre's thread).
        std::atomic<uint16_t> air_info_feat_{0};   // those bits, from its info (reset with the info)
        std::atomic<bool> air_info_seen_{false};   // its info has come since the link came up
        uint16_t air_cam_ = air::kCamAll;           // its info's cam= (UnitState::cam_settings)
        // Its info's modes= (UnitState::modes_said, video_modes): whether it
        // lists the modes it runs, and those of sky::kFpvModes it lists.
        std::atomic<bool> air_modes_said_{false};
        std::atomic<uint32_t> air_modes_{0};
        // The mode stored for this air unit, if it lacks it: the default asked
        // for, or where its info lists its modes, one of them
        // (sky::fallback_mode_index). Bits said in the info only once it has come.
        void check_air_modes();
        // Written by the stats thread (poll_ap_time), read by the video thread.
        std::atomic<int64_t> ap_off_us_{0};
        std::atomic<bool>    ap_off_valid_{false};
        // The radio clock read off the radio's frame (radio/frame_clock.hpp):
        // our chip's frame edges, labelled by kestrel-air's KA_MSG_FRAME. The
        // coarse offset above drifts some 20 us a second between its rare
        // re-syncs, and the latency figures with it (RF 7 -> 10 ms in minutes).
        FrameClock frame_clock_;                // the radio clock to ~10-20 us, from the frame
        int64_t fc_min_d_ = INT64_MAX;          // fastest slice on it lately, us (frame count check)
        unsigned fc_n_ = 0, fc_count_gen_ = 0;
        bool fc_fresh_ = false;                 // the first window after a count: acted on alone
        int64_t fc_last_k_ = 0;                 // the window before's verdict (frames off)
        bool fc_wait_ = false;                  // a shift asked for, not applied yet
        unsigned fc_shifts_seen_ = 0;
        uint64_t fc_win_ms_ = 0;
        uint64_t ap_poll_ms_ = 0;
        uint64_t pic_cap_us_ = 0;        // the picture being received: its capture, our clock (0 = unknown)
        bool     pic_air_unknown_ = false;   // ... and the radio clock to time it by not checked yet
        uint64_t air_known_ms_ = 0;          // the last picture with an air figure
        bool     fc_verified_ = false;       // the frame clock's count checked by the slices since it was made
        uint32_t pic_enc_us_ = 0;        // and capture -> its first slice out of the encoder
        uint8_t pic_clock_q_ = 0;       // e2e::ClockQ of that picture's split
        std::atomic<int> e2e_ts{0};     // VIDEO > E2E Timestamps: 0 OFF, 1 LOG, 2 OSD (ground only)
        std::atomic<int> decode_defer{0}; // VIDEO > Decode Defer: 0 OFF, 1 SHADOW (ground only)
        uint32_t hdr_height_ = 0, hdr_fps_ = 0;     // the picture size and rate the header says
        // The sensor's readout as the air unit says it (its info, "readout",
        // us; kestrel-air from 2026-10-12): used instead of the learned one,
        // and what splits a slice's Enc into the sensor's part and the rest.
        // 0: not said (or a new mode not said yet).
        std::atomic<uint32_t> air_readout_us_{0};
        std::atomic<uint32_t> air_exposure_us_{0};   // its exposure now ("exposure", us; 0: not said)
        // 5 s windows, us: per picture capture -> encoder out, -> first slice
        // here, -> last slice here (reassembled); per slice, handed to the
        // air unit's radio -> here.
        std::vector<uint32_t> ap_enc_, ap_first_, ap_all_, ap_link_;
        std::vector<uint32_t> ap_link_pos_[3];   // the same by the slice's place: first, middle, last
        std::vector<uint32_t> ap_enc_last_;      // capture -> the picture's last slice out of the encoder
        uint64_t ap_log_ms_ = 0;
        void poll_ap_time();
        void poll_resends();             // Open8030: the air radio's resend map, from the stats thread
        void rx_quality_diag(const FrameStampInfo &si, bool quality, uint64_t t);   // bench: our radio's frame errors every 5 s
        uint64_t resend_poll_ms_ = 0;
        // The frame asked of the radio on this link (-1: none yet) and when, and
        // the one it runs (Open8030's word, us; 0: not known): see FrameProof.
        void frame_asked(int mode);
        void check_frame(uint64_t t);    // the stats thread's
        std::atomic<int>      frame_asked_{-1};
        std::atomic<uint64_t> frame_asked_ms_{0};
        std::atomic<float>    radio_frame_us_{0};
        std::atomic<uint64_t> radio_frame_ms_{0};   // when it was read
        radio::FrameProof frame_proof_;             // the stats thread's
        uint32_t resend_done_frame_ = 0;     // our radio's frame of the newest taken
        bool     resend_done_valid_ = false;
        uint32_t frames_done_ = 0;           // the per-frame log: the newest frame written
        struct { uint32_t done = 0, valid = 0, err = 0, unknown = 0, p[4] = {}; bool have = false; uint64_t t0 = 0; } diag_;   // rx_quality_diag
        bool     frames_done_valid_ = false;
        // Its totals since our radio started: blocks sent again, frames known, frames stalled.
        std::atomic<uint32_t> rs_blocks_{0}, rs_known_{0}, rs_stalls_{0};
        void bw_poll();                  // /tmp/bw.req: the video link's bandwidth, an experiment
        void send_caps();                // Open8030: the menu's caps, from the stats thread
        void note_ap_delay(const uint8_t *hdr, size_t len, bool new_pic, uint64_t rx_us);
        // An intra refresh stream has no keyframes to join on: ask for one.
        uint64_t idr_asked_ms_ = 0;
        void request_air_idr();
        uint16_t last_hseq = 0;          // header frame counter, for loss
        bool     hseq_valid = false;
        unsigned long long frames_lost = 0;

        // Stale pictures. An air unit whose encoder is driven in a way its
        // own app does not expect (intra refresh switched on underneath it)
        // sends pictures from seconds ago - its encoder ring over again,
        // header and all - between the live ones. Mixed into the live stream
        // they put two pictures' slices in one access unit, and MPP answered
        // with a hardware timeout and reset on nearly every picture.
        // The header's capture stamp says which pictures those are: anything
        // not newer than the newest picture shown (stale_picture()).
        bool     stale_picture(uint32_t cap32);
        uint32_t live_cap_ = 0;          // capture stamp of the newest picture shown
        bool     live_cap_valid_ = false;
        uint32_t stale_prev_cap_ = 0;    // the last picture refused, and how many
        int      stale_run_ = 0;         // refused in a row that run forward
        bool     hdr_stale_ = false;     // the NALs after the last header are stale
        uint16_t hdr_seq_ = 0;           // the last header's counter, stale or not
        bool     hdr_seq_valid_ = false;
        unsigned long long stale_pics = 0;
        // Late strips (run 66, radio/late_strip.hpp): the newest
        // picture counter seen. A header one behind it with strip
        // index >= 1 is a late strip - decoded and counted, never
        // stale-dropped, never a new picture. Under FIFO late_strips
        // must read 0; that is the soak proof before air reorders.
        uint16_t max_hseq_ = 0;
        bool     max_hseq_valid_ = false;
        unsigned long long late_strips_ = 0;
        // A new clock - the air unit rebooted - also reads as not newer, but
        // runs forward from where it restarted, uninterrupted by live
        // pictures. That many in a row and it is the live stream.
        static constexpr int kStaleAdopt = 16;

        bool connect_bb();
        void reopen_radio();        // disconnect_bb(), and the stream's place with it
        void subscribe_events();    // stock does this before any socket
        void configure_link();      // candidates + freq + bandwidth
        // Start-streaming frames -> air unit. link_up: a new link (not a
        // re-send after silent video), which is when AUTO picks its channel.
        void send_air_handshake(bool link_up = false, int only_first = -1);
        // The handshake's pauses: the video read meanwhile when the run loop
        // sends it (hs_pump_), else a sleep.
        void hs_pause(int ms);
        // Strips asked at the handshake's start, and again when the air unit
        // announces itself during it (the first may go before it listens).
        void hs_ask_strips(int n, const char *when);
        int hs_strips_n_ = 0;
        bool hs_pump_ = false;           // the run loop's handshake: read video in its pauses
        bool hs_busy_ = false;           // a handshake is going out: a keyframe ask takes its own seq
        bool hs_idr_due_ = false;        // a keyframe ask held until the handshake ends (not kestrel-air)
        bool hs_ka_known_ = false;       // this handshake's unit is known to run kestrel-air
        uint8_t hs_idr_n_ = 0;
        std::vector<uint8_t> hs_buf_;
        // Open8030: every paired unit as a candidate, admitted whichever answers.
        void push_candidates(const char *why);
        int cand_rc_ = 1;                // the last BB_SET_CANDIDATES's answer (1: not sent)
        void apply_video_mode();    // --ar8030-mode -> SET_CHN_RES
        void probe_video_modes();   // ask the camera which modes it accepts
        void probe_rf_ioctls();     // which BB_SET_* the local radio accepts
        void drain_video_socket();  // discard video while not in the RX loop
        int  wait_sky_status(uint8_t want_cmd, int timeout_ms);
        // 1 accepted, 0 rejected, -1 no ack within timeout_ms.
        int  read_sky_ack(uint8_t want_cmd, int timeout_ms);
        void drain_control_socket();  // keep the port-2 RX ring from overflowing
        void on_ctrl_bytes(const uint8_t *buf, int n);  // the air's reports, MSP, an awaited ack
        // The FC's bytes out of the air's 0x02 messages (see the .cpp): the
        // control socket's bytes not yet taken apart, and the frames that
        // failed their check.
        void feed_fc(const uint8_t *buf, int n);
        std::vector<uint8_t> fc_rx_;
        std::mutex fc_rx_mu_;
        unsigned long long fc_bad_frames_ = 0;
        void drain_msp_socket();      // FC MSP passthrough -> OSD DisplayPort
        void apply_bandwidth();       // must run after the link is up (see .cpp)
        void send_prj_rf_config();    // BB_SET_PRJ_DISPATCH cmd 138 (see .cpp)
        void replay_stock_rf_setup(); // stock's startup SETs, byte-for-byte
        void set_frame_mode();        // SET 16 = 2 again at each link-up (see .cpp)
        sky::Proto sky_proto;       // owns the outgoing seq counter

        // Camera settings are re-sent to the air unit in the SET_CONFIG frames
        // of every handshake, so whatever we send there is what the VTX runs
        // after a power cycle. Replaying stock's captured frames therefore threw
        // away any change made from the menu. We now keep a live copy, persist
        // it per air unit (keyed by the AP MAC from /factory/user_cfg.json, so
        // two paired VTXs keep separate settings), and build the SET_CONFIG
        // frames from it.
        sky::SkyConfig sky_cfg;
        sky::SkyConfig sky_kept_;        // as it is stored under sky_cfg_key
        std::string    sky_cfg_key;      // "sky_E5DA0008" - empty until known
        void  show_sky_config();
        void  set_sky_key_from_mac(const uint8_t mac[4]);
        void  identify_peer();          // the air unit actually linked, from BB_GET_STATUS
        void  load_sky_config();
        bool  save_sky_config();
        // The TX power this air unit last ran with, kept beside its camera
        // settings. The channel is not kept: the air unit decides it.
        void  load_sky_link();
        void  save_sky_link();
        std::vector<uint8_t> build_config_frame(const uint8_t *tmpl, size_t len);
        void apply_pending_settings();
        void apply_pending_rf();
        // A camera setting sent and not acknowledged yet. Its ack is picked
        // out of whatever the control socket brings in (on_ctrl_bytes), read
        // by the main loop between pictures: the video goes on meanwhile. The
        // next setting goes once it is in, or after kSkyAckMs.
        struct SkyAckWait {
            int field = -1;              // -1: none awaited
            int value = 0;
            uint8_t cmd = 0;
            uint64_t until_ms = 0;
            int sends = 0;               // how many times it has gone out
            unsigned epoch = 0;          // whom it was asked of (unit_epoch_)
            std::vector<uint32_t> list;  // a work channel list's payload, for sending it again
        };
        static constexpr int kSkyAckMs = 1000;
        // A setting not acknowledged goes again, up to this many sends in
        // all: one lost on the link (a 500mW AUTO, seen) was otherwise gone.
        static constexpr int kSkySends = 3;
        int sky_resend_sends_ = 0;       // the queue's front is a resend, sent this many times (0: not)
        SkyAckWait sky_ack_;
        bool remode_after_angle_ = false;   // the RX thread's: Rotate taken, the mode to send again
        std::deque<std::pair<int,int>> settings_q_;   // parked settings not sent yet, in order
        void sky_ack_done(int status);
        unsigned rf_caps = 0;
        bool ranging_ok = false;
        int  ranging_tries = 0;
        std::vector<std::pair<int,int>> pending_rf;
        bus::StdPiMutex pending_mtx;   // the menu parks, the radio thread takes
        std::vector<std::pair<int,int>> pending_settings;
        void report_link_status();  // one-shot link state log
        int  current_rx_mcs();      // link MCS right now, -1 if unavailable
        int  current_link_state();  // 0 not linked, 1 connecting, 2 linked, -1 unknown
        void enable_ranging();      // BB_CFG_DISTC - time-of-flight distance
        int  current_distance();    // BB_GET_DISTC_RESULT, -1 = no fix yet
        // Fill the OSD's link panel. This used to come from ArtosynRpcClient,
        // but that is a second SDK client on the same daemon and cannot run
        // beside us (section 22.1) - so we publish the same fields in-process
        // from the ioctls we already own, otherwise the panel reads "IDLE"
        // while video is plainly decoding.
        void publish_link_stats();
        // Spectrum scan for the channel-scan screen. Same story as the link
        // panel: this used to come from ArtosynRpcClient, which cannot run
        // beside us, so we poll BB_GET_CHAN_INFO in-process instead.
        void publish_chan_scan();
        void scan_air_status(const uint8_t *buf, int n);  // inbound cmd 0x03
        bool air_standby = false;      // VTX in low-power/standby mode
        bool air_status_seen = false;  // have we decoded one status frame yet

        // Move the RF link to freq_khz, both ends. Mirrors stock's
        // fpv_bb_set_freq() plus the sky 0x21 it pairs with.
        // Returns 0 on success, negative on failure (frequency not in the radio's table, or an ioctl refused).
        int  set_rf_channel(uint32_t freq_khz, bool hop_en);
        // Undo a pin: every channel back on the ground's work list, then
        // channel adaptation on - the ground searches, as at start. region:
        // AUTO's list is due again (not after AUTO's own move).
        int  search_all_channels(bool region = true);
        // A link lost on a channel pinned from the menu: back to searching all
        // (a move still under way is dropped with it). --ar8030-chan-manual stays.
        void search_after_loss();
        int  work_list_all();       // the radio's work list (its scan list too, on Open8030) = every channel
        void chan_follow_poll();    // a manual move under way: ours followed? (read loop, every 100 ms)
        uint32_t chan_follow_khz_ = 0;        // its target, 0: none
        int      chan_follow_stage_ = 0;      // 0 the air unit leads, 1 ours moved itself
        uint64_t chan_follow_start_ms_ = 0, chan_follow_until_ms_ = 0, chan_follow_next_ms_ = 0;
        uint32_t link_freq_khz();   // ground's own TX freq, 0 if unknown

        // Index of freq_khz in the radio's channel table, or -1. Also yields
        // the full table, which BB_SET_WORK_CHAN_LIST needs.
        int  chan_index_for_freq(uint32_t freq_khz, uint32_t *freqs, int *n_out, int32_t *power = nullptr);
        // AUTO / AUTO HOP in a known country, on this thread when region_due:
        // at each link-up, and whenever what the list depends on changes. AUTO:
        // a link on a channel off the list is moved to the quietest on it; at a
        // pick, to that one if clearly quieter. AUTO HOP: only the list and the
        // air unit's own hopping, no move. Without a country, or with nothing
        // allowed, the air unit keeps its channel, as before.
        void region_auto_apply();
        // The radio's channels AUTO may use where the pilot is, in table order (at most 64).
        std::vector<uint32_t> region_list(const uint32_t *freqs, int n);
        // AUTO's choice for a link on cur (0: stay); pick = link-up or AUTO just chosen.
        uint32_t region_auto_target(uint32_t cur, const uint32_t *freqs, const int32_t *power, int n,
                                    const std::vector<uint32_t> &want, bool pick);
        std::vector<uint32_t> region_hs_list_;  // AUTO HOP's list as this link's handshake sent it
        int ka_hs_feat_ = -1;   // kestrel-air settings in this link's handshake, for these features (-1: none)
        std::deque<std::vector<uint32_t>> region_q_lists_;   // each queued CAM_WORK_LIST's payload
        bool region_hop_told_ = false;         // told to hop (kept over a lost link)
        uint64_t region_retry_ms_ = 0;         // a failed move: not again before
        uint64_t region_move_ms_ = 0;          // AUTO's last move
        // Each channel's scan level (dBm, by table index; 0: none yet) taken
        // while the link was up and NOT on it: the link's own channel reads
        // our own link (and, while searching, the air unit's beacons), so its
        // live figure says nothing about what else is there. None for 6 s
        // after a link-up or a channel move (chan_settle_ms_).
        std::atomic<int> free_level_[128] = {};
        std::atomic<uint64_t> chan_settle_ms_{0};
    public:
        // What the air unit announced; false/0 for the stock air app and until
        // its version message has arrived (every few seconds after link-up).
        bool    air_is_kestrel() const { return air_kestrel_; }
        // For the tests, with the link's thread ended: this frame is on the echo's record.
        bool    echo_has_send(uint8_t seq, uint8_t cmd) const { return echo_.has_send(seq, cmd); }
        uint8_t air_features() const { return air_feat_; }
        // Whether the link is up right now (BB_GET_STATUS): the combine
        // refuses while it is, since it suspends the live decoder for minutes.
        bool link_up() { return current_link_state() == 2; }
        // Set by the OSD when the scan screen opens, so we poll faster while
        // the user is looking at it (matching the old RPC client's cadence).
        std::atomic<bool> scan_active{false};
    private:
        // (was enter_pair_mode: a blocking 30s loop reachable only from the
        //  command line. Replaced by the bind_* state machine above, which the
        //  menu, the front-panel button and --ar8030-pair all drive.)
        void disconnect_bb();
        void run_replay();
        void consume(const uint8_t* data, size_t len);
        void consume_bytes(const uint8_t* data, size_t len);   // consume() without the flush
        void emit_nal(const uint8_t* nal, size_t len);
        void update_stats(size_t frame_size);
};

#endif
