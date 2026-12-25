// The AR8030 link: its construction, what it is as a radio::Link (the
// commands carried out between its steps, what it holds), and its loop.
#include "radio/ar8030_link_detail.hpp"
#include "radio/native_pairing.hpp"
#include "radio/link_recovery.hpp"
#include <algorithm>
#include "base/shell.hpp"
#include "base/codec_clock_split.hpp"
#include "hal/codec_clock_state.hpp"

using namespace radio;


Ar8030Link::Ar8030Link(radio::Model& model, const Ar8030Config& cfg,
                       Settings& settings, const VideoCodec& codec_, std::shared_ptr<Vdec> vdec_,
                       std::atomic<bool>* stop_signal,
                       std::string host_, int host_port_,
                       int slot_, int video_port_)
    : native_sdio_(cfg.native_sdio), pairing_file_(cfg.pairing_file), model_(model), settings_(settings), fc_out_(model.fc()), imu_out_(model.imu()),
      video_("ar8030", codec_, vdec_, cfg.decode_enabled, cfg.stream_decode, model, *this),
      codec(codec_), vdec(vdec_), should_stop(stop_signal),
      host(std::move(host_)), host_port(host_port_), slot(slot_), video_port(video_port_),
      freq_khz(cfg.freq_khz), bandwidth(cfg.bandwidth), do_pair(cfg.do_pair),
      ap_index(cfg.ap_index), chan_auto(cfg.chan_auto), chan_manual_cli(cfg.chan_manual_cli),
      chan_hop(cfg.chan_hop), chan_fixed_mhz(cfg.chan_fixed_mhz), tx_power_dbm(cfg.tx_power_dbm),
      tx_power_mw(cfg.tx_power_mw), tx_power_want_mw(cfg.tx_power_want_mw),
      air_floor_us(cfg.air_floor_us), uplink_(cfg.uplink), skip_handshake(cfg.skip_handshake),
      standby_mode(cfg.standby_mode), prj_rf_bw(cfg.prj_rf_bw), prj_rf_pwr_mw(cfg.prj_rf_pwr_mw),
      air_bw(cfg.air_bw), max_kbps(cfg.max_kbps), max_exp_us(cfg.max_exp_us), antiflicker_hz(cfg.antiflicker_hz), strips(cfg.strips),
      early_strip_frac(cfg.early_strip_frac), ring_cap_ms(cfg.ring_cap_ms), bitrate_share(cfg.bitrate_share), binning_filter(cfg.binning_filter), codec_clock(codec_clock_split::migrate(cfg.codec_clock).state), codec_clock_air(codec_clock_split::air_mhz(codec_clock_split::migrate(cfg.codec_clock).state)), codec_clock_goggle(codec_clock_split::goggle_mhz(codec_clock_split::migrate(cfg.codec_clock).state)), rdo_skip(cfg.rdo_skip), strip_shape(cfg.strip_shape), loop_filter(cfg.loop_filter), hts_poke(cfg.hts_poke), strip_geom(cfg.strip_geom), search_prune(cfg.search_prune), strip_overlap(cfg.strip_overlap), chroma_qp(cfg.chroma_qp), queue_reorder(cfg.queue_reorder), predict_mcs(cfg.predict_mcs), byte_cap(cfg.byte_cap), binned544(cfg.binned544), debug540(cfg.debug540), link_fallback_mode_(cfg.link_fallback_mode == 1 || cfg.link_fallback_mode == 2 ? cfg.link_fallback_mode : 0),
      stream_decode(cfg.stream_decode), max_bw_mhz(cfg.max_bw_mhz), max_mcs(cfg.max_mcs),
      steady(cfg.steady), bw_auto(cfg.bw_auto), radio_fw(cfg.radio_fw), link_profile(cfg.link_profile), frame_mode(cfg.frame_mode),
      replay_stock_rf(cfg.replay_stock_rf), msp_bb_port(cfg.msp_bb_port),
      dump_path(cfg.dump_path), replay_path(cfg.replay_path),
      video_dump_path(cfg.video_dump_path), decode_enabled(cfg.decode_enabled),
      mode_w(cfg.mode_w), mode_h(cfg.mode_h), mode_fps(cfg.mode_fps), mode_chn(cfg.mode_chn),
      probe_modes(cfg.probe_modes), probe_rf(cfg.probe_rf) {
    // E2E Timestamps (run 64, OSD run 67): ground-only gate,
    // applied here and on the menu command; nothing goes to
    // the air unit.
    e2e_ts = e2e::clamp_mode(cfg.e2e_ts);
    e2e::mode().store(e2e_ts.load(), std::memory_order_relaxed);
    // Decode Defer (run 68): ground-only shadow gate, applied
    // here and on the menu command; nothing goes to the air.
    decode_defer = decode_defer::clamp_mode(cfg.decode_defer);
    decode_defer::mode().store(decode_defer.load(), std::memory_order_relaxed);
    if (cfg.peer) {
        peers_ = {*cfg.peer};
        session_peer_ = true;
        if (ap_index != 0) printf("ar8030: --ar8030-ap-index %d IS NOT USED: a unit is named for this session, and only that one is linked with\n", ap_index);
    } else if (native_sdio_) {
        peers_ = radio::load_native_peers(pairing_file_);
        // Units paired before the file kept more than one: their settings
        // are still here (sky_<MAC>_*), after the ones the file names.
        const size_t had = peers_.size();
        for (const auto& p : radio::peers_in_settings(settings_.all_text()))
            if (std::find(peers_.begin(), peers_.end(), p) == peers_.end() && peers_.size() < radio::kMaxPeers)
                peers_.push_back(p);
        if (peers_.size() != had && !radio::save_native_peers(pairing_file_, peers_))
            printf("ar8030: WARNING could not save the migrated pairing list to %s - "
                   "it is rebuilt from settings next boot\n", pairing_file_.c_str());
        settle_only(peers_);
        if (ap_index != 0) { if (only_) peers_ = {*only_}; else peers_.clear(); }
        std::string names;
        for (const auto& p : peers_) {
            char m[16];
            snprintf(m, sizeof(m), "%s%02X:%02X:%02X:%02X", names.empty() ? "" : ", ", p[0], p[1], p[2], p[3]);
            names += m;
        }
        printf("ar8030: paired air units: %s\n", names.empty() ? "none" : names.c_str());
    }
    // Run 89 split enum: derive per-end commanded MHz. Invalid
    // enum (should be migrated in ascent) -> both DEFAULT loud.
    if (!codec_clock_split::valid_state(codec_clock.load())) {
        printf("ar8030: codec clock state %d saved - invalid, rewritten DEFAULT both (run 89)\n", codec_clock.load());
        codec_clock = 0;
    }
    codec_clock_air = codec_clock_split::air_mhz(codec_clock.load());
    codec_clock_goggle = codec_clock_split::goggle_mhz(codec_clock.load());
    codec_clock::mhz().store(codec_clock_goggle.load(), std::memory_order_relaxed);
    if (codec_clock.load() != 0)
        printf("ar8030: codec clock %s LOUD commanded air %d MHz goggle %d MHz (saved; air held until codecclock=1, DEFAULT actual MHz unknown)\n",
               codec_clock_split::name(codec_clock.load()), codec_clock_air.load(), codec_clock_goggle.load());
    { int rb = -1;
      if (FILE *rf = fopen("/sys/module/wave5/parameters/codec_clock_mhz", "r")) {
          if (fscanf(rf, "%d", &rb) != 1) rb = -1; fclose(rf); }
      codec_clock::actual_mhz().store(rb, std::memory_order_relaxed);
      printf("ar8030: codec clock goggle startup readback %d MHz (commanded %d)\n", rb, codec_clock_goggle.load());
    }
    if (codec_clock_goggle.load() > 0) {
        if (FILE *f = fopen("/sys/module/wave5/parameters/codec_clock_mhz", "w")) {
            fprintf(f, "%d\n", codec_clock_goggle.load());
            if (fclose(f) != 0)
                printf("ar8030: codec clock goggle %d MHz: local decoder write refused actual-unknown (saved)\n", codec_clock_goggle.load());
            else {
                codec_clock::actual_mhz().store(codec_clock_goggle.load(), std::memory_order_relaxed);
                printf("ar8030: codec clock goggle %d MHz applied to local decoder (saved)\n", codec_clock_goggle.load());
            }
        } else {
            printf("ar8030: codec clock goggle %d MHz: no local wave5 parameter actual-unknown (saved)\n", codec_clock_goggle.load());
        }
    }
    accum.reserve(AR_READ_CHUNK * 2);
    link_st_last_.bw_step = -1;          // not known, as each publish starts it
}

Ar8030Link::~Ar8030Link() { disconnect_bb(); }

// ---- radio::Link ----------------------------------------------------------------

// The commands, on the radio thread (Model::take_commands), in the order they
// were asked: the radio's values are written by its own threads only. The
// model saved them as they were asked (Model::save); a setting the radio
// loads with restarts it here.
void Ar8030Link::apply(const radio::Command& c) {
    using namespace radio;
    static_assert(std::variant_size_v<Command> == 39, "a new command: carry it out here (and save it in Model::save if it is a setting)");
    if (const auto* a = std::get_if<cmd::CameraSetting>(&c)) {
        request_setting(a->field, a->value);
    } else if (const auto* a = std::get_if<cmd::RfControl>(&c)) {
        // A channel picked on the channel page is FIXED from here on
        // (chan_fixed_mhz); AUTO HOP is off with it.
        if (a->fixed_mhz >= 0) {
            chan_fixed_mhz = a->fixed_mhz;
            if (a->fixed_mhz) chan_hop = 0;
        }
        request_rf(a->field, a->value);
    } else if (const auto* a = std::get_if<cmd::MaxBitrate>(&c)) {
        max_kbps = a->kbps;
        request_setting(CAM_MAX_KBPS, a->kbps);
    } else if (const auto* a = std::get_if<cmd::MaxExposure>(&c)) {
        max_exp_us = a->us;
        request_setting(CAM_MAX_EXP_US, a->us);
    } else if (const auto* a = std::get_if<cmd::AntiFlicker>(&c)) {
        antiflicker_hz = a->hz;
        request_setting(CAM_ANTIFLICKER, a->hz);
    } else if (const auto* a = std::get_if<cmd::Strips>(&c)) {
        // Asked now of an air unit that has them; its info re-asks while it
        // says otherwise.
        strips = a->n;
        if (air_strips_max_ > 1) request_setting(CAM_STRIPS, strips_wanted());
    } else if (const auto* a = std::get_if<cmd::EarlyStripFrac>(&c)) {
        // Asked now of an air unit that takes it live (the switch below
        // keeps it otherwise); the saved value is sent again when its
        // info first says it takes it, and when its kestrel-air starts
        // again.
        early_strip_frac = a->frac;
        request_setting(CAM_EARLY_STRIP_FRAC, a->frac);
    } else if (const auto* a = std::get_if<cmd::RingCap>(&c)) {
        // Asked now of an air unit that takes it live (the switch in
        // ar8030_link_air.cpp keeps it otherwise); the saved value is sent
        // again when its info first says it takes it, and when its
        // kestrel-air starts again.
        ring_cap_ms = a->ms;
        request_setting(CAM_RING_CAP, a->ms);
    } else if (const auto* a = std::get_if<cmd::BitrateShare>(&c)) {
        // Asked now of an air unit that takes it live (the switch in
        // ar8030_link_air.cpp keeps it otherwise); the saved value is
        // sent again when its info first says it takes it, and when
        // its kestrel-air starts again.
        bitrate_share = a->permille;
        request_setting(CAM_BITRATE_SHARE, a->permille);
    } else if (const auto* a = std::get_if<cmd::BinningFilter>(&c)) {
        // Asked now of an air unit that takes it live (the switch in
        // ar8030_link_air.cpp keeps it otherwise); the saved value is
        // sent again when its info first says it takes it, and when
        // its kestrel-air starts again.
        binning_filter = a->on;
        request_setting(CAM_BINNING_FILTER, a->on);
    } else if (const auto* a = std::get_if<cmd::CodecClockSplit>(&c)) {
        const int was_air = codec_clock_air.load();
        const int was_goggle = codec_clock_goggle.load();
        codec_clock = codec_clock_split::valid_state(a->state) ? a->state : 0;
        if (!codec_clock_split::valid_state(a->state))
            printf("ar8030: codec clock state %d requested - invalid, DEFAULT both applied (run 89)\n", a->state);
        codec_clock_air = codec_clock_split::air_mhz(codec_clock.load());
        codec_clock_goggle = codec_clock_split::goggle_mhz(codec_clock.load());
        codec_clock::mhz().store(codec_clock_goggle.load(), std::memory_order_relaxed);
        printf("ar8030: codec clock %s commanded air %d MHz goggle %d MHz%s\n",
               codec_clock_split::name(codec_clock.load()), codec_clock_air.load(), codec_clock_goggle.load(),
               codec_clock.load() ? " LOUD" : "");
        if (codec_clock_air.load() == 500)
            printf("ar8030: codec clock air 500 LOUD: Early Strip stale-row floor rises (fixed 65%% margin assumed; judge forced submits/seam)\n");
        if (codec_clock_goggle.load() == 600)
            printf("ar8030: codec clock goggle 600 BENCH LOUD: bench before flight, kill black/noise/thermal/late worsen; air 600 stays refused\n");
        else if (codec_clock_goggle.load() == 500)
            printf("ar8030: codec clock goggle 500 LOUD: enclosed thermal + core contention; no Early coupling\n");
        if (was_air == 500 && codec_clock_air.load() == 0)
            printf("ar8030: codec clock air DEFAULT: kernel restores bootloader sel/div on 0 - verify air record/register\n");
        if (was_goggle > 0 && codec_clock_goggle.load() == 0)
            printf("ar8030: codec clock goggle DEFAULT: kernel restores bootloader sel/div on 0 - verify register\n");
        {  // Run93 same-state re-pick reapplies + readback
            codec_clock::retained().store(
                codec_clock_goggle.load() == 0 && was_goggle > 0 ? was_goggle : 0,
                std::memory_order_relaxed);
            if (FILE *f = fopen("/sys/module/wave5/parameters/codec_clock_mhz", "w")) {
                fprintf(f, "%d\n", codec_clock_goggle.load());
                if (fclose(f) != 0)
                    printf("ar8030: codec clock goggle %d MHz: local decoder write refused actual-unknown\n", codec_clock_goggle.load());
                else {
                    int rb = -1;
                    if (FILE *rf = fopen("/sys/module/wave5/parameters/codec_clock_mhz", "r")) {
                        if (fscanf(rf, "%d", &rb) != 1) rb = -1;
                        fclose(rf);
                    }
                    codec_clock::actual_mhz().store(rb, std::memory_order_relaxed);
                    if (rb == 0 || rb == 300) codec_clock::retained().store(0, std::memory_order_relaxed);
                    printf("ar8030: codec clock goggle %d MHz applied readback %d MHz%s\n",
                           codec_clock_goggle.load(), rb,
                           rb == codec_clock_goggle.load() ? "" : " MISMATCH actual-unknown");
                }
            } else {
                printf("ar8030: codec clock goggle %d MHz: no local wave5 parameter actual-unknown\n", codec_clock_goggle.load());
            }
        }
        if (codec_clock_air.load() == 500 && !air_takes_codec_clock_.load())
            printf("ar8030: codec clock air 500 HELD not-running: air capability codecclock absent/unlinked\n");
        request_setting(CAM_CODEC_CLOCK, codec_clock_air.load());  // reapply same-state too
    } else if (const auto* a = std::get_if<cmd::RdoSkip>(&c)) {
        // Asked now of an air unit that takes it (the switch in
        // ar8030_link_air.cpp keeps it otherwise); the saved value
        // is sent again when its info first says it takes it, and
        // when its kestrel-air starts again. A change recreates
        // the air encoder channel (sequence-init bit).
        rdo_skip = a->on ? 1 : 0;
        request_setting(CAM_RDO_SKIP, rdo_skip.load());
    } else if (const auto* a = std::get_if<cmd::StripShape>(&c)) {
        // Likewise; live on the air unit, no recreate.
        strip_shape = a->profile < 0 ? 0 : a->profile > 2 ? 2 : a->profile;
        request_setting(CAM_STRIP_SHAPE, strip_shape.load());
    } else if (const auto* a = std::get_if<cmd::LoopFilter>(&c)) {
        // Asked now of an air unit that takes it (the switch in
        // ar8030_link_air.cpp keeps it otherwise); the saved value
        // is sent again when its info first says it takes it, and
        // when its kestrel-air starts again. A change recreates
        // the air encoder channel (sequence-init control). ON is
        // today exactly.
        loop_filter = a->on ? 1 : 0;
        request_setting(CAM_LOOP_FILTER, loop_filter.load());
    } else if (const auto* a = std::get_if<cmd::HtsPoke>(&c)) {
        // TEMPORARY HTS Poke: session-only. Sent only here, when
        // the row moves - never on info, link-up or air restart
        // (ar8030_link_air.cpp resets this to 2240 then instead).
        hts_poke = a->hts;
        request_setting(CAM_HTS_POKE, hts_poke.load());
    } else if (const auto* a = std::get_if<cmd::StripGeom>(&c)) {
        // Asked now of an air unit that takes it (the switch in
        // ar8030_link_air.cpp keeps it otherwise); the saved value
        // is sent again when its info first says it takes it, and
        // when its kestrel-air starts again. A change recreates
        // the air encoder channel (create-time geometry).
        strip_geom = a->profile < 0 ? 0 : a->profile > 2 ? 2 : a->profile;
        request_setting(CAM_STRIP_GEOM, strip_geom.load());
    } else if (const auto* a = std::get_if<cmd::SearchPrune>(&c)) {
        // Likewise; sequence-init controls, a change recreates.
        // CURRENT is vendor exactly (controls untouched air-side).
        search_prune = a->profile < 0 ? 0 : a->profile > 3 ? 3 : a->profile;
        request_setting(CAM_SEARCH_PRUNE, search_prune.load());
    } else if (const auto* a = std::get_if<cmd::StripOverlap>(&c)) {
        // Likewise; create-time geometry, a change recreates.
        // 16 is today exactly.
        strip_overlap = a->profile<0?0:a->profile>2?2:a->profile; // 0=16 1=8 2=0
        request_setting(CAM_STRIP_OVERLAP, strip_overlap.load());
    } else if (const auto* a = std::get_if<cmd::ChromaQp>(&c)) {
        // Likewise; sequence-init PPS offsets, a change
        // recreates. CURRENT is untouched air-side.
        chroma_qp = a->profile < 0 ? 0 : a->profile > 2 ? 2 : a->profile;
        request_setting(CAM_CHROMA_QP, chroma_qp.load());
    } else if (const auto* a = std::get_if<cmd::QueueReorder>(&c)) {
        // Shadow only (run 66): OFF today exactly, SHADOW log-only
        // air-side. No actuation profile exists to send.
        queue_reorder = a->profile == 1 ? 1 : 0;
        request_setting(CAM_QUEUE_REORDER, queue_reorder.load());
    } else if (const auto* a = std::get_if<cmd::PredictMcs>(&c)) {
        // Shadow only: the predictor runs here (predict_
        // housekeeping); the sky command only tells the air unit
        // for its log context. Nothing actuates either end.
        predict_mcs = a->profile == 1 ? 1 : 0;
        request_setting(CAM_PREDICT, predict_mcs.load());
    } else if (const auto* a = std::get_if<cmd::ByteCap>(&c)) {
        // Actuating (run102): 0 OFF, 1 SOFT, 2 HARD. Identity-or-0:
        // out-of-domain garbage normalizes to OFF, never HARD.
        byte_cap = (a->profile >= 0 && a->profile <= 2) ? a->profile : 0;
        request_setting(CAM_BYTE_CAP, byte_cap.load());
    } else if (const auto* a = std::get_if<cmd::DecodeDefer>(&c)) {
        // Ground only: the strips thread's shadow counters. No
        // sky command, no feed order change, nothing dropped.
        decode_defer = decode_defer::clamp_mode(a->mode);
        decode_defer::mode().store(decode_defer.load(), std::memory_order_relaxed);
        printf("ar8030: decode defer %s\n", decode_defer::mode_name(decode_defer.load()));
    } else if (const auto* a = std::get_if<cmd::E2eTs>(&c)) {
        // Ground only: the renderer's 5 s E2E line, and at
        // OSD the stats-screen block. No sky command, no air
        // caps, no control consumer.
        e2e_ts = e2e::clamp_mode(a->mode);
        e2e::mode().store(e2e_ts.load(), std::memory_order_relaxed);
        printf("ar8030: e2e timestamps %s\n", e2e::mode_name(e2e_ts.load()));
    } else if (const auto* a = std::get_if<cmd::Binned544>(&c)) {
        // Asked now of an air unit that takes it (the switch in
        // ar8030_link_air.cpp keeps it otherwise); the saved value is
        // sent again when its info first says it takes it, and when
        // its kestrel-air starts again. Applies at the air unit's
        // next 540p selection.
        binned544 = a->on;
        request_setting(CAM_BINNED544, a->on);
    } else if (const auto* a = std::get_if<cmd::Debug540>(&c)) {
        // TEMPORARY debug540: as Binned 544 above.
        debug540 = a->packed;
        request_setting(CAM_DEBUG540, a->packed);
    } else if (const auto* a = std::get_if<cmd::LinkFallback>(&c)) {
        // The stats thread picks the mode up (link_fallback_housekeeping sets
        // the ladder and actuates); OFF also parks the off frame here
        // so it goes even if the stats thread is mid-request, and the
        // caps are re-sent so manual profile/MCS/width/retx return.
        link_fallback_mode_ = a->mode;
        if (a->mode == 0) {
            link_fallback_rung_ = -1;
            link_fallback_score_ = -1;
            link_fallback_width_cap_ = false;
            if (air_takes_link_fallback_) link_fallback_send_ = 255;
            caps_now(true);
            request_setting(CAM_MAX_BW, max_bw_mhz.load() == 0 || max_bw_mhz.load() >= 40 ? 40 : 20);
        }
        printf("ar8030: link fallback mode %s\n", a->mode == 0 ? "OFF" : a->mode == 1 ? "AUTO" : "LOCK R0");
    } else if (const auto* a = std::get_if<cmd::MaxBandwidth>(&c)) {
        // Open8030 here takes it live (SET 22), 5 to 40 MHz. Stock: the
        // goggle's radio config caps the width (bb_only.sh picks it from the
        // setting), 20 or 40, so a change restarts the radio.
        if (radio_fw == 1) {
            max_bw_mhz = a->mhz;
            request_setting(CAM_MAX_BW, link_fallback_eff_max_bw() == 0 || link_fallback_eff_max_bw() >= 40 ? 40 : 20);
            caps_now(true);
            region_changed();   // AUTO's channels are judged within this cap
        } else {
            const int bw = a->mhz == 20 ? 20 : 40;
            const int was = max_bw_mhz;
            // A native receiver's radio is not restarted from here
            // (restart_with): its width stays what the radio runs.
            if (bw != was && native_sdio_) {
                printf("ar8030: max bandwidth %d MHz needs the radio restarted - kept %d MHz\n", bw, was);
                return;
            }
            max_bw_mhz = bw;
            request_setting(CAM_MAX_BW, bw);
            if (bw != was) restart_with(radio::setting::ar8030_max_bw_mhz, bw, "max bandwidth");
        }
    } else if (const auto* a = std::get_if<cmd::Firmware>(&c)) {
        // Which baseband firmware bb_only.sh uploads with the radio (0 stock,
        // 1 Open8030): loaded with it, so a change restarts it.
        // Not on a native receiver, whose radio is not restarted from here
        // (restart_with): radio_fw would describe firmware that is not
        // running - the caps sent, the channel list, the event
        // subscriptions at the next reopen and what the menu shows.
        const int was = radio_fw;
        if (a->firmware != was && native_sdio_) {
            printf("ar8030: radio firmware %s needs the radio restarted - kept %s\n",
                   a->firmware ? "Open8030" : "stock", was ? "Open8030" : "stock");
            return;
        }
        radio_fw = a->firmware;
        if (a->firmware != was) restart_with(radio::setting::ar8030_firmware, a->firmware, a->firmware ? "radio firmware Open8030" : "radio firmware stock");
    } else if (const auto* a = std::get_if<cmd::LinkProfile>(&c)) {
        // Which of the Open8030 config's link profiles our radio uses: sent
        // live (request 0x0c5a0038, send_caps), at once and at every link-up.
        // The air unit's radio too (sky cmd 0x4a, kept by the switch in
        // ar8030_link_air.cpp until its info says retxcap=1): its profiles
        // differ only in the resend cap, so LOW LATENCY bounds the video
        // downlink's stalls as well as our uplink's.
        link_profile = a->profile;
        caps_now(true);
        request_setting(CAM_LINK_PROFILE, air_link_profile());
    } else if (const auto* a = std::get_if<cmd::FrameMode>(&c)) {
        frame_mode = a->mode;
        frame_mode_changed.store(true);
    } else if (const auto* a = std::get_if<cmd::MaxMcs>(&c)) {
        max_mcs = a->mcs;
        caps_now(true);
    } else if (const auto* a = std::get_if<cmd::Steady>(&c)) {
        steady = a->on;
        caps_now(true);
    } else if (const auto* a = std::get_if<cmd::BwAuto>(&c)) {
        // Our radio's width policy: sent live (request 0x0c5a0039,
        // send_caps), at once and at every link-up while on. The air
        // unit's radio has no width policy; it follows our requests, and
        // its Max Bandwidth cap already went by sky cmd.
        bw_auto = a->on;
        caps_now(true);
    } else if (const auto* a = std::get_if<cmd::ChannelHop>(&c)) {
        // No longer FIXED; AUTO's pick is made now.
        chan_fixed_mhz = 0;
        chan_hop = a->hop;
        region_pick = true;
        region_changed();
    } else if (const auto* a = std::get_if<cmd::VideoMode>(&c)) {
        // The camera is reached over the baseband's port-2 control socket
        // (SET_CHN_RES), and it has its own list of modes.
        request_mode_index(a->index);
    } else if (std::holds_alternative<cmd::Bind>(c)) {
        request_bind();
    } else if (std::holds_alternative<cmd::RegionChanged>(c)) {
        region_changed();
    } else if (const auto* a = std::get_if<cmd::ScanScreen>(&c)) {
        scan_active = a->open;   // the stats thread polls the scan fast while it is open
    }
}

radio::State Ar8030Link::held() const {
    radio::State s;
    s.radio_fw = radio_fw;
    s.link_profile = link_profile;
    s.tx_power_mw = tx_power_mw;
    s.tx_power_want_mw = tx_power_want_mw;
    s.max_mcs = max_mcs;
    s.frame_mode = frame_mode;
    s.max_kbps = max_kbps;
    s.max_exp_us = max_exp_us;
    s.antiflicker_hz = antiflicker_hz;
    s.strips = strips;
    s.early_strip_frac = early_strip_frac;
    s.ring_cap_ms = ring_cap_ms;
    s.bitrate_share = bitrate_share;
    s.binning_filter = binning_filter;
    s.codec_clock = codec_clock;
    s.codec_clock_air = codec_clock_air;
    s.codec_clock_goggle = codec_clock_goggle;
    s.codec_clock_air_held = codec_clock_air.load() == 500 && !air_takes_codec_clock_.load();
    s.rdo_skip = rdo_skip;
    s.strip_shape = strip_shape;
    s.loop_filter = loop_filter;
    s.strip_geom = strip_geom;
    s.search_prune = search_prune;
    s.strip_overlap = strip_overlap;
    s.chroma_qp = chroma_qp;
    s.queue_reorder = queue_reorder;
    s.predict_mcs = predict_mcs;
    s.byte_cap = byte_cap;
    s.decode_defer = decode_defer.load();
    s.e2e_ts = e2e_ts.load();
    s.hts_poke = hts_poke;  // TEMPORARY, session-only
    s.binned544 = binned544;
    s.debug540 = debug540;  // TEMPORARY debug540
    s.link_fallback_mode = link_fallback_mode_.load();
    s.link_fallback_rung = link_fallback_rung_.load();
    s.link_fallback_score = link_fallback_score_.load();
    s.link_fallback_air = air_takes_link_fallback_.load();
    s.max_bw_mhz = max_bw_mhz;
    s.steady = steady;
    s.bw_auto = bw_auto;
    s.chan_auto = chan_auto;
    s.chan_hop = chan_hop;
    s.bind_state = bind_state.load();
    s.bind_secs_left = bind_secs_left.load();
    s.bind_peer = bind_peer.load();
    s.linked_peer = linked_peer_.load();
    s.paired_count = paired_count_.load();
    s.linked_other = linked_other_.load();
    s.linked_unnamed = linked_unnamed_.load();
    s.resend_known = resend_known_.load();
    return s;
}

// The goggle's radio config is loaded with the radio (bb_only.sh reads the
// saved settings), so a change to it restarts the radio, and kestrel-gnd with
// it (the driver cannot go while kestrel-gnd holds it) - from a shell of its
// own. The setting is saved here as the radio takes it (a stock radio's
// width is 20 or 40), and written out before the restart.
void Ar8030Link::restart_with(const Setting<int>& setting, int value, const char* why) {
    if (native_sdio_) { printf("ar8030: %s requires a native radio restart\n", why); return; }
    printf("ar8030: %s - restarting the radio with it\n", why);
    fflush(stdout);
    settings_.set(setting, value);
    settings_.flush();
    if (run_shell("setsid sh -c '/etc/init.d/S70kestrel stop; /etc/init.d/S60ar8030 restart; "
               "sleep 2; /etc/init.d/S70kestrel start' </dev/null >/dev/null 2>&1 &") != 0)
        printf("ar8030: could not restart the radio\n");
}
// Default OFF. Replaying stock's cmd138(4, 500) is accepted (rc=0) but on its
// own it COSTS throughput: measured 3.06 -> 2.09 Mbps at the USB layer, MCS 10
// -> 8, which is within noise of the BB_SET_BANDWIDTH(20M) result (2.10). Both
// widen the ground receiver while the air unit keeps transmitting narrow, so
// the extra noise bandwidth just lowers SNR. Enable only together with the
// air-side half below.

void Ar8030Link::request_rf(int field, int value) {
    std::lock_guard<std::mutex> lk(pending_mtx);
    pending_rf.push_back({field, value});
}

void Ar8030Link::request_setting(int field, int value) {
    std::lock_guard<std::mutex> lk(pending_mtx);
    pending_settings.push_back({field, value});
}





// The stream starts again: accum_base_ moves past what goes, so a packet's end or
// slice checksum still pending is not looked for in the next bytes (false
// "damaged" counts).
void Ar8030Link::drop_stream() {
    accum_base_ += accum.size();
    accum.clear();
    pkt_end_pos_ = 0;
    if (xor_pending_) { xor_pending_ = false; xor_unchecked_++; }
}

// The radio closed; the run loop opens it again.
void Ar8030Link::reopen_radio() {
    if (link_lost_ms_) lost_reopened_ = true;
    link_lost_ms_ = 0;
    disconnect_bb();
    drop_stream();
    read_timeouts = 0;
    sleep(1);
}

void Ar8030Link::run() {
    // stdout is block-buffered when redirected to a file; line-buffer it so
    // the connect/socket diagnostics below actually reach the log.
    setvbuf(stdout, nullptr, _IOLBF, 0);
    SchedulingHelper::set_thread_params_max_realtime("AR8030_RX", 40);
    bus::say_lock_protocol();   // what the locks this thread shares with ordinary ones got
    run_start_ms_ = now_ms();
    printf("ar8030: source starting (host=%s:%d slot=%d port=%d) decode=%s\n",
           host.c_str(), host_port, slot, video_port,
           decode_enabled ? "ON" : "off (--ar8030-decode to enable)");
    if (!replay_path.empty()) { run_replay(); return; }

    std::vector<uint8_t> buf(AR_READ_CHUNK);

    while (!*should_stop) {
        bb_watchdog_alive();   // the loop is still going round
        model_.take_commands(*this);   // the menu's, since the last pass
        bw_poll();
        if (sockfd < 0) {
            if (!connect_bb()) {
                disconnect_bb();
                if (*should_stop) break;
                if (++connect_fails == 1 || connect_fails % 10 == 0)
                    printf("ar8030: connect attempt %d failed, retrying\n", connect_fails);

                // Escalate. Retrying by itself never clears a daemon that has
                // stopped answering BB_INIT_REQ: measured, every attempt fails
                // the same way, because the fault is on its side - a previous
                // client died holding the owner slot and nothing hands it back.
                // Restarting the daemon is the only thing that does, which is
                // also why a bare re-exec of ourselves was never enough.
                //
                // Not on the first failure. At boot S60ar8030 backgrounds its
                // own bring-up, so an early attempt can fail simply because the
                // daemon is not up yet, and restarting it then would push the
                // thing we are waiting for further away.
                if (!native_sdio_ && connect_fails >= kFailsBeforeDaemonRestart &&
                    (connect_fails % kFailsBeforeDaemonRestart) == 0) {
                    // On ar_libre this restarts the baseband itself: arlink.ko
                    // is unloaded and the radio power-cycled (bb_only.sh).
                    printf(on_ar_libre() ? "ar8030: %d bring-ups failed - restarting the baseband\n"
                                         : "ar8030: %d bring-ups failed - restarting the daemon\n",
                           connect_fails);
                    settings_.flush();   // bb_only.sh reads it
                    if (run_shell("/etc/init.d/S60ar8030 restart >/dev/null 2>&1") != 0)
                        printf("ar8030: S60ar8030 restart returned non-zero\n");
                    // It backgrounds its own bring-up: loading the driver and
                    // opening the device takes seconds, and asking too early
                    // just burns another failed attempt.
                    for (int i = 0; i < 100 && !*should_stop; i++) { usleep(100000); model_.take_commands(*this); }
                }
                for (int i = 0; i < 10 && !*should_stop; i++) { usleep(100000); model_.take_commands(*this); }
                continue;
            }
            connect_fails = 0;
        }

        // Keep the OSD repainting even with no video: its render is driven by
        // frame updates, so an unlinked air unit would otherwise leave the
        // last (empty) frame on screen forever. Pipeline does the same at 1Hz.
        // (Up, and not taken up yet, or its state not read since the connect: left
        // for the next pass, when it is known whose they are.)
        if (flush_owed_) flush_some();
        const int st = link_state_.load();
        if (st < 0 ? now_ms() - connected_ms_ > 3000 : st != 2 || link_settled()) {
            drain_control_socket();
            drain_msp_socket();
        }
        // (The channel scan is the stats thread's: a radio round trip here
        // would stall the video.)

        // A link whose unit is not read yet (below): the menu's requests wait.
        const bool unread = link_state_.load() == 2 && !link_settled();
        // A menu mode change parked by the OSD thread.
        int want = unread ? -1 : pending_mode_index.exchange(-1);
        if (want >= 0 && want < sky::kFpvModeCount) {
            const sky::VideoMode& m = sky::kFpvModes[want];
            if ((air_modes_said_ && !(air_modes_.load() >> want & 1)) ||
                (m.listed_only && !air_modes_said_)) {
                // Not one its info lists (modes=): it would run another. The
                // menu is told again what it runs.
                printf("ar8030: menu mode %s - not one this air unit runs, nothing sent\n", m.name);
                model_.update_camera([&](air::CameraState& c) { c.mode_n++; });
            } else if (m.w == sky_cfg.ch0_w && m.h == sky_cfg.ch0_h && m.fps == sky_cfg.ch0_fps) {
                // The mode the air unit runs: no switch (it restarts the encoder).
                printf("ar8030: menu mode %s - already this air unit's, nothing sent\n", m.name);
            } else {
                mode_w = m.w; mode_h = m.h; mode_fps = m.fps; mode_chn = 0;
                printf("ar8030: menu requested mode %s\n", m.name);
                apply_video_mode();
            }
        }
        link_fallback_send_pending();   // fire-and-forget, before the ack queue
        air_log_housekeeping();         // Debug Info -> air log stream gate
        echo_housekeeping();            // Debug Info -> applied-state echo (shadow)
        apply_pending_settings();
        // Rotate taken: the mode the air unit runs, sent again, is what makes
        // the camera turn. Without it the video stopped until the silence
        // check re-sent the handshake, ~3 s later.
        if (remode_after_angle_) {
            remode_after_angle_ = false;
            mode_w = sky_cfg.ch0_w; mode_h = sky_cfg.ch0_h; mode_fps = sky_cfg.ch0_fps; mode_chn = 0;
            printf("ar8030: rotate taken - the camera's mode again, %dx%d@%d\n", mode_w, mode_h, mode_fps);
            apply_video_mode();
        }
        if (!unread) apply_pending_rf();
        chan_follow_poll();
        if (region_due.load() && now_ms() >= region_retry_ms_ && region_due.exchange(false)) region_auto_apply();
        // Binding, if the menu or the front-panel button asked for it. One
        // non-blocking step per pass; it owns the baseband only in short
        // bursts, so video and telemetry keep flowing while it runs.
        bind_step();

        // The radios associate on their own schedule, and after a restart of
        // either end that takes seconds. Everything sent before then - the
        // whole handshake, including the video configuration that makes the
        // air unit stream - goes out over a link with nobody on the far side.
        // That is why the acks time out on every start and why video appears
        // only when the air unit eventually decides to send some. Watch for
        // the link coming up and send it then, when there is something there
        // to hear it.
        {
            uint64_t tl = now_ms();
            {
                // The state comes from the stats thread's poll (400 ms on
                // Artosyn's library, 5 s on ar_libre) and, on ar_libre, from
                // the chip's link-state event the moment it changes. Reading it costs nothing, so every pass.
                // The drops first: one after it is read is the next pass's.
                const unsigned downs = link_downs_.load();
                // The link went down (on_link_event, which says so before it
                // counts it) - also where it is back before this loop looked: the
                // unit on it now may be another. From the count on, nothing that
                // comes in is taken for anyone's (drop_unseen) until here.
                if (air_info_clear_.exchange(false)) { flush_link(); forget_air_unit(); }
                int ls = link_state_.load();
                if (ls == 2 && last_link_state == 2 && downs != link_downs_seen_) {
                    // Down and up again before this loop looked (a handshake
                    // takes 2.5 s, a wait for video half a second). Right after
                    // a bandwidth change it is the same link re-formed, as
                    // below; else a new one, with whichever unit answered.
                    const uint64_t bw = bw_change_ms_.load(), at = link_down_at_ms_.load();
                    if (bw && at >= bw && at - bw <= 2000 && tl - at <= radio::kRetuneGraceMs && same_unit_back()) {
                        printf("ar8030: link re-formed by a bandwidth change, unseen - same link, video goes on\n");
                    } else {
                        printf("ar8030: the link went down and came back before this loop looked - taken as a new one\n");
                        link_down_ms_ = at;
                        last_link_state = 0;
                    }
                }
                link_downs_seen_ = downs;
                if (retune_grace_expired(tl, retune_down_ms_, ls)) {
                    printf("ar8030: bandwidth retune did not restore the link - resuming loss recovery\n");
                    if (!lost_reopened_) link_lost_ms_ = retune_down_ms_;
                    retune_down_ms_ = 0;
                    search_after_loss();
                }
                try_next_peer(tl, ls);
                // (The HUD is told by the stats thread and the event handler.)
                // Asked at the first change of state after a connect: did its
                // handshake go out over this very link (see connect_bb)? Not
                // necessarily the first pass - start_stats() puts the state
                // back to -1 and the stats thread's first poll brings the 2.
                // A link event since the handshake means the link it rode is
                // not this one.
                bool hs_on_link = false;
                if (connect_hs_on_link_ && ls >= 0 && ls != last_link_state) {
                    hs_on_link = link_events_.load() == connect_hs_events_;
                    connect_hs_on_link_ = false;
                }
                // Which unit answered is read only at a handshake's start
                // (identify_peer), and the connect's started before the link:
                // its frames were built for the unit last linked, on that
                // one's key. Another unit (a drone switched with the goggles
                // off, or one admitted as a candidate) gets the whole
                // handshake, and the state of the one before goes with it.
                if (hs_on_link && ls == 2) {
                    const std::string key = sky_cfg_key;
                    // What came in since the connect is kept for the unit that was
                    // read in its handshake, if it is on still: for another,
                    // identify_peer() throws it away.
                    identify_peer();
                    if (sky_cfg_key != key) {
                        printf("ar8030: link up with another unit than the connect's handshake "
                               "was built for (%s -> %s) - sending it again\n",
                               key.empty() ? "none" : key.c_str(), sky_cfg_key.c_str());
                        hs_on_link = false;
                    }
                }
                if (ls >= 0 && ls != last_link_state) {
                    chan_settle_ms_ = tl + 6000;
                    printf("ar8030: link state %d -> %d (%s) +%llums since radio start%s%llu%s\n",
                           last_link_state, ls,
                           ls == 2 ? "linked" : ls == 1 ? "connecting" : "not linked",
                           (unsigned long long)(run_start_ms_ ? tl - run_start_ms_ : 0),
                           ls == 2 && link_down_ms_ ? ", down for " : "",
                           (unsigned long long)(ls == 2 && link_down_ms_ ? tl - link_down_ms_ : 0),
                           ls == 2 && link_down_ms_ ? "ms" : "");
                    if (ls == 2) { link_up_ms_ = tl; first_pic_pending_ = true; }
                    else if (last_link_state == 2) link_down_ms_ = tl;
                    // The step to 40 MHz (kestrel-air's, after link-up) makes the
                    // radios re-form the link: down and back within about a
                    // second, the same air unit on the same stream. Taken as a
                    // new link it cost ~4.6 s of picture (resync gate, handshake)
                    // where the radio's own gap is ~0.1 s - and only when this
                    // loop happened to look while it was down. So a drop within
                    // 2 s of a bandwidth change that is back within 3 s keeps
                    // everything; only the picture cut in half goes.
                    if (last_link_state == 2 && ls != 2) {
                        const uint64_t bw = bw_change_ms_.load();
                        retune_down_ms_ = (bw && tl - bw <= 2000) ? tl : 0;
                        if (retune_down_ms_)
                            printf("ar8030: link re-forming after a bandwidth change\n");
                    }
                    const bool retune = ls == 2 && retune_down_ms_ && tl - retune_down_ms_ <= radio::kRetuneGraceMs && same_unit_back();
                    if (ls == 2) retune_down_ms_ = 0;
                    // A channel pinned from the menu holds only while the link
                    // does. The air unit decides the channel - after a restart
                    // it is back on its own - and a ground left fixed on the
                    // pinned one never finds it: video stayed gone ~100 s, until
                    // the idle reconnect below happened to reset the mode. So a
                    // lost link puts the ground back to searching, as at start.
                    // --ar8030-chan-manual asked to stay fixed, and does.
                    if (last_link_state == 2 && ls != 2 && !retune_down_ms_ && !lost_reopened_) link_lost_ms_ = tl;
                    if (ls == 2) { link_lost_ms_ = 0; lost_reopened_ = false; }
                    peer_try_ms_ = ls == 2 ? 0 : (peer_try_ms_ ? peer_try_ms_ : tl);
                    if (ls == 2) peer_step_ = 0;
                    if (last_link_state == 2 && ls != 2 && !retune_down_ms_) search_after_loss();
                    if (retune) {
                        drop_pictures();
                        printf("ar8030: link back after the bandwidth change - same link, video goes on\n");
                    } else if (ls == 2 && hs_on_link) {
                        // The link came up while connect_bb()'s handshake was
                        // going out - at a start with the air unit already on,
                        // the usual case now that the radio loads in the
                        // background. The air unit heard it and is streaming;
                        // the resync connect_bb() armed at the socket is still
                        // on. A second handshake here cost ~3 s of picture at
                        // every start (ten frames 250 ms apart, the gate armed
                        // again behind them) and told the air unit nothing new.
                        // From the fourth frame on, frames 0-2 (the first power,
                        // the work channel list and its resend) went before the
                        // link: just those go again, ~0.5 s.
                        if (connect_hs_from_ > 2) {
                            printf("ar8030: link up - the connect's handshake went over it "
                                   "from frame %d, sending frames 0-%d again\n",
                                   connect_hs_from_, connect_hs_from_ - 1);
                            // Video read in its pauses, as the full one below:
                            // the air unit is already streaming, and up to nine
                            // frames of sleep let the radio's buffer overflow.
                            run_handshake(true, connect_hs_from_);
                        } else
                            printf("ar8030: link up - the connect's handshake already "
                                   "went over it, not sent again\n");
                        last_rehandshake_ms = tl;
                        rehandshakes = 0;
                    } else if (ls == 2) {
                        // Whatever is still queued belongs to the link that just
                        // ended. Feeding it to the decoder replays history as
                        // fast as it arrives - the picture races, which is worse
                        // than no picture at the moment you are trying to work
                        // out where the aircraft is. Drop it and wait for a
                        // keyframe from the new link.
                        drop_pictures();
                        // Not done at the drop: no event said there was one (the
                        // stock library), or it was taken for a bandwidth change's.
                        if (!link_flushed_) flush_link();
                        live_cap_valid_  = false;   // a new link may be a new clock
                        max_hseq_valid_  = false;   // ...and a new picture counter
                        hdr_stale_       = false;
                        resync_          = true;
                        resync_live_     = 0;
                        resync_prev_us_  = 0;
                        resync_prev_cap_ = 0;
                        resync_start_ms_ = now_ms();
                        forget_air_unit();          // the next air unit may be the other kind
                        frame_clock_.forget_air();
                        printf("ar8030: link up - dropping video until it arrives "
                               "at the rate it was captured\n");
                        printf("ar8030: link up - sending the air handshake now that "
                               "there is a link to carry it\n");
                        hs_tries_ = 0;
                        run_handshake(true);
                        last_rehandshake_ms = tl;
                        rehandshakes = 0;
                    }
                    if (ls == 2) link_flushed_ = false;
                    if (ls == 2 && !frame_mode_due_ms_.load()) frame_mode_due_ms_.store(tl + 1000);   // no event (stock library)
                    last_link_state = ls;
                }
                // A handshake that did not all get there, on the link it was for
                // (a drop in it is the next pass's: a new link sends its own,
                // one re-formed by a bandwidth change is on this again).
                if (hs_owed_ms_ && tl >= hs_owed_ms_ && ls == 2 && link_settled()) {
                    run_handshake(false);
                    last_rehandshake_ms = now_ms();
                }
                // A unit the radio did not name at the link-up, and does now: its
                // own handshake. (The stats thread's look: none more is made here.)
                if (unit_unnamed_ && ls == 2 && link_settled() && !hs_owed_ms_) {
                    const unsigned m = polled_peer_.load();
                    const uint8_t mac[4] = { (uint8_t)(m >> 24), (uint8_t)(m >> 16), (uint8_t)(m >> 8), (uint8_t)m };
                    if (m && m != polled_peer_seen_ && paired_unit(mac)) {
                        printf("ar8030: the radio names the unit now - its own handshake\n");
                        forget_air_unit();       // heard before it had a name
                        hs_tries_ = 0;
                        run_handshake(false);
                        last_rehandshake_ms = now_ms();
                    }
                    polled_peer_seen_ = m;       // (looked up once for each)
                }
                // Another paired unit than the one that was read, and no drop said
                // so (a library without events, whose poll is slower than a drone
                // switch can be): taken for one, whatever the poll says of the link.
                // And where nobody could be read at the link-up, again.
                if (ls == 2 && link_settled() && !hs_owed_ms_) {
                    const unsigned m = polled_peer_.load(), read = linked_peer_.load();
                    std::string on;
                    if (read && m && m != read && unit_key(m) != sky_cfg_key && unit_on_link(&on) && on != sky_cfg_key) {
                        printf("ar8030: ANOTHER UNIT IS ON THE LINK, and no drop was said - taken as a new link\n");
                        std::lock_guard<bus::PiMutex> g(link_state_mtx_);
                        note_drop();
                    } else if (!unit_read() && !flush_owed_ && tl >= identify_again_ms_) {
                        identify_again_ms_ = tl + 500;
                        const std::string key = sky_cfg_key;
                        identify_peer();
                        if (unit_read() && sky_cfg_key != key) { hs_tries_ = 0; run_handshake(false); last_rehandshake_ms = now_ms(); }
                    }
                }
                if (frame_mode_changed.exchange(false)) frame_mode_due_ms_.store(tl);   // the menu
                const uint64_t fm_due = frame_mode_due_ms_.load();
                // Once the air unit has said what it runs (kestrel-air's first
                // tagged header, or the stock app's 200 untagged): a stock air
                // unit keeps the standard frame every link starts on.
                // Cleared only if no link-up moved it since it was read: that
                // one's second is still to come.
                uint64_t fm_was = fm_due;
                if (fm_due && ls == 2 && tl >= fm_due && tl - bw_change_ms_.load() >= 1000 && air_ver_seen_ &&
                    frame_mode_due_ms_.compare_exchange_strong(fm_was, 0)) {
                    if (air_kestrel_) set_frame_mode();
                    else {
                        printf("ar8030: stock air app: the radio frame stays standard\n");
                        frame_asked(0);
                    }
                }
            }
        }

        uint64_t now = now_ms();
        if (model_.viewers() && now - last_tick_ms >= 1000) {
            last_tick_ms = now;
            // Only publish an idle (zero) bitrate once video has actually
            // stopped. update_stats() publishes the true figure once a second
            // while data flows, so zeroing unconditionally here made the OSD
            // alternate between the real bitrate and 0 every other second.
            if (now - last_data_ms >= 1500) {
                model_.video_bandwidth(0.0f, (uint32_t)frames_lost);   // idle tick
            }
        }

        // timeout in ms; short enough that *should_stop is honoured promptly.
        // On ar_libre: what is queued, else one wait on the video, control
        // and MSP sockets together, so a slice is read the moment it lands.
        // Read in turn, each with its own timeout, the control and MSP drains
        // above held it up to 1 ms whenever they found nothing (their last
        // read always does): the stats' Dec wait, 0.8 ms (2026-10-12).
        // The video silent while the air unit still talks (see where it is
        // called): the handshake again. Also checked on a pass that only
        // found the control or MSP socket's data - an air unit sending its
        // telemetry every ~0.5 s kept the video read from ever timing out,
        // and this from ever running (2026-10-14, video gone after a step
        // to 40 MHz until kestrel-gnd restarted).
        auto video_silent_check = [&]() {
                uint64_t t_now = now_ms();
                // Tight enough that an air unit coming back on its own power is
                // streaming again inside ten seconds: about three to notice, then
                // the handshake itself.
                // Talking: anything from it in the last 8 s - with the video gone
                // a kestrel-air sends little else than its status, every ~5 s
                // (3 s missed it: video stayed off after a step to 40 MHz).
                bool air_talking = last_ctrl_ms && (t_now - last_ctrl_ms) < 8000;
                // No video yet since this start: counted from the link-up's
                // handshake. A handshake sent just before the link re-formed
                // (the radio's own step to 40 MHz right after link-up, as after
                // RADIO > Max Bandwidth restarts the radio) can be lost, and
                // the air unit then talks but never streams.
                bool video_gone  = last_data_ms ? (t_now - last_data_ms) > 2500
                                                : last_rehandshake_ms && (t_now - last_rehandshake_ms) > 5000;
                // Four tries 6 s apart, then one every 15 s for as long as it
                // talks without video - never none. The count goes back to 0
                // only with video or a link-up, and a kestrel-air
                // restarts on a link that stays up: four spent on one whose
                // camera gave no frames left the next, healthy, without a
                // handshake - no video for minutes, until kestrel-gnd
                // restarted (2026-11-04). Its telemetry kept the idle reads
                // from counting, so the reopen below never came either.
                bool cooled      = (t_now - last_rehandshake_ms) > (rehandshakes < 4 ? 6000u : 15000u);
                if (air_talking && video_gone && cooled) {
                    last_rehandshake_ms = t_now;
                    rehandshakes++;
                    if (rehandshakes <= 4)
                        printf("ar8030: video silent %llums but telemetry still arriving - "
                               "re-sending the air handshake (%d/4)\n",
                               (unsigned long long)(t_now - last_data_ms), rehandshakes);
                    else
                        printf("ar8030: video silent %llums but telemetry still arriving - "
                               "re-sending the air handshake (%d, every 15 s now)\n",
                               (unsigned long long)(t_now - last_data_ms), rehandshakes);
                    run_handshake(false);
                }
        };
        // The clock's say on a radio that brings nothing, whatever the reads
        // do: they stop counting to 200 while telemetry comes, and a start
        // without a link, or a loss one reopen did not mend, had only that
        // count.
        if (bind_busy()) bind_seen_ms_ = now_ms();
        const radio::Reopen why = radio::reopen_due(now_ms(), { link_state_.load(), link_lost_ms_, link_down_ms_, link_up_ms_.load(),
                                                                opened_ms_, last_data_ms, bind_seen_ms_, !peers_.empty(), !session_peer_ });
        if (why != radio::Reopen::No) {
            printf("ar8030: %s - reopening the radio\n",
                   why == radio::Reopen::Lost ? "the link was lost and is not back" :
                   why == radio::Reopen::NoLink ? "no link, and none coming" : "linked, and no video");
            reopen_radio();
            continue;
        }
        int rd;
        bool gone = false;   // ar_libre: a read failed, or poll() says a socket is gone
        if (poll_fd(sockfd) >= 0) {
            rd = arlink_socket_read_now(sockfd, buf.data(), (uint32_t)buf.size());
            if (rd == 0) {
                struct pollfd p[3];
                int np = 0;
                bool other = false;
                for (int s : { sockfd, ctrl_sockfd, msp_sockfd }) {
                    const int f = poll_fd(s);
                    if (f >= 0) p[np++] = { f, POLLIN, 0 };
                }
                if (poll(p, (nfds_t)np, 500) > 0)
                    for (int i = 0; i < np; i++) {
                        gone |= (p[i].revents & (POLLERR | POLLHUP | POLLNVAL)) != 0;
                        if (i) other |= (p[i].revents & POLLIN) != 0;
                    }
                rd = arlink_socket_read_now(sockfd, buf.data(), (uint32_t)buf.size());
                if (rd == 0 && other && !gone) { video_silent_check(); continue; }   // the control or MSP socket's: drained above, next pass
                if (rd == 0) rd = -1;             // nothing: as a read timeout
                else if (rd < 0) gone = true;
            } else if (rd < 0) {
                gone = true;                      // an error: 0 is nothing queued
            }
        } else {
            rd = bb_socket_read(sockfd, buf.data(), (uint32_t)buf.size(), 500);
        }
        if (rd > 0) {
            read_rx_us = arlink_socket_rx_ns ? arlink_socket_rx_ns(sockfd) / 1000 : 0;
            read_timeouts = 0;
            last_data_ms = now_ms();
            rehandshakes = 0;
            total_bytes += (unsigned long long)rd;
            if (dumped_reads < 5) {
                dumped_reads++;
                char hex[3 * 32 + 1];
                int n = rd < 32 ? rd : 32;
                for (int i = 0; i < n; i++) sprintf(hex + i * 3, "%02X ", buf[i]);
                hex[n * 3] = 0;
                printf("ar8030: read[%d] %d bytes: %s\n", dumped_reads, rd, hex);
            }
            if (ltrace::on()) ltrace::rec(ltrace::kRead, now_us(), (uint32_t)rd, 0);
            // `echo N > /tmp/vdump.req`: the next N seconds of the radio's video
            // bytes, as read, into /tmp/vdump.bin - what --debug-video-dump does,
            // without restarting kestrel-gnd - and the parameter sets held now
            // into /tmp/vdump.ps.
            {
                static uint64_t req_check_ms = 0, dump_until_ms = 0;
                const uint64_t t = now_ms();
                if (t - req_check_ms >= 500) {
                    req_check_ms = t;
                    if (FILE *rq = fopen("/tmp/vdump.req", "r")) {
                        int secs = 0;
                        if (fscanf(rq, "%d", &secs) != 1) secs = 0;
                        fclose(rq);
                        unlink("/tmp/vdump.req");
                        if (secs > 0) {
                            if (video_dump_fp) { fclose((FILE *)video_dump_fp); video_dump_fp = nullptr; }
                            // With intra refresh the parameter sets only come with a
                            // keyframe: the ones we hold, to decode the dump with.
                            if (FILE *ps = fopen("/tmp/vdump.ps", "wb")) {
                                for (const auto &q : video_.param_sets()) fwrite(q.data(), 1, q.size(), ps);
                                fclose(ps);
                            }
                            video_dump_path = "/tmp/vdump.bin";
                            video_dump_written = 0;
                            dump_until_ms = t + (uint64_t)secs * 1000;
                        }
                    }
                }
                if (dump_until_ms && t >= dump_until_ms) {
                    if (video_dump_fp) { fclose((FILE *)video_dump_fp); video_dump_fp = nullptr; }
                    printf("ar8030: video dump done, %llu bytes in %s\n", video_dump_written,
                           video_dump_path.c_str());
                    video_dump_path.clear();
                    dump_until_ms = 0;
                }
            }
            if (!video_dump_path.empty() && video_dump_written < 64u * 1024 * 1024) {
                if (!video_dump_fp) {
                    // Appending after a reconnect, which closes it.
                    video_dump_fp = (void *)fopen(video_dump_path.c_str(),
                                                  video_dump_written ? "ab" : "wb");
                    if (video_dump_fp) printf("ar8030: dumping video to %s\n", video_dump_path.c_str());
                    else video_dump_path.clear();
                }
                if (video_dump_fp) {
                    fwrite(buf.data(), 1, (size_t)rd, (FILE *)video_dump_fp);
                    video_dump_written += (unsigned long long)rd;
                }
            }
            consume(buf.data(), (size_t)rd);
        } else {
            // bb_socket_read() returns -1 both for a plain read timeout (no
            // air unit transmitting) and for a dead socket, so a bare -1 is
            // not a reason to tear the link down. Only reconnect once reads
            // have been failing for long enough that the socket is suspect.
            // A dead socket answers at once, every time: the loop went round
            // as fast as it could, on SCHED_FIFO - 200 times and a reopen, or
            // for a whole bind window, which keeps the radio open. While
            // binding, 20 ms a pass instead (short: one failed read is not
            // yet a dead socket).
            if (gone && bind_busy()) usleep(20000);
            if (read_timeouts == 6 && !link_reported) { link_reported = true; report_link_status(); }
            if (++read_timeouts == 1 || read_timeouts % 40 == 0)
                printf("ar8030: no video yet (%d idle reads) - is the air unit powered?\n",
                       read_timeouts);

            // Video silent while telemetry still arrives. The air unit is
            // powered, linked and answering - it has just stopped streaming,
            // which is what happens when it re-links or restarts and comes
            // back without the video configuration we sent at bring-up. The
            // handshake's two SET_CONFIG frames are that configuration, so
            // sending them again is the whole fix.
            //
            // Waiting for the socket to look dead instead (read_timeouts >=
            // 200) does eventually recover this, but only after ~100s of a
            // blank screen, and by tearing down a link that was never broken.
            video_silent_check();
            // NOT while binding. A bind window has no video by definition -
            // no air unit is associated yet, that is the entire point - so
            // this recovery reads the silence as a dead socket and tears down
            // the link the bind is running on. disconnect_bb() closes the
            // device, which loses BB_SET_PAIR_MODE, so any bind outliving
            // this timer was being killed from inside. Seen on hardware as
            // repeated "shutdown:" and "bring-ups failed - restarting the
            // daemon" in the middle of an open window.
            // (A lost link that is not back, a start without one and a link
            // without video have times of their own: radio::reopen_due.)
            if (read_timeouts >= 200 && !bind_busy()) {
                printf("ar8030: link idle too long, reopening socket\n");
                reopen_radio();
            }
        }
    }

    printf("ar8030: source stopped (%llu frames)\n", (unsigned long long)video_.frames_seen());
    disconnect_bb();
}
