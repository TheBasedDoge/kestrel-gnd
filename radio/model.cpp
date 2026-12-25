#include "radio/model.hpp"
#include "base/codec_clock_split.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <variant>

#include "base/settings.hpp"

namespace radio {

namespace {
uint64_t now_us() {
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ULL + ts.tv_nsec / 1000ULL;
}
}  // namespace

Model::Model(Settings& settings) : settings_(settings) {}

// ---- the parts: the changes asked of them -------------------------------------

// The camera's fields are the radio's own numbers for them.
static_assert((int)air::CameraField::EV == CAM_EV && (int)air::CameraField::SAT == CAM_SAT &&
              (int)air::CameraField::CONTRAST == CAM_CONTRAST && (int)air::CameraField::SHARPNESS == CAM_SHARPNESS &&
              (int)air::CameraField::SCENE == CAM_SCENE && (int)air::CameraField::FOCUS == CAM_FOCUS &&
              (int)air::CameraField::AWB == CAM_AWB && (int)air::CameraField::ANGLE == CAM_ANGLE &&
              (int)air::CameraField::DNR3D == CAM_3DNR,
              "camera fields moved: the VIDEO tab would set the wrong ones");

namespace {
Ticket ticket(const CommandMsg& m, int value) { return Ticket{m.seq, value}; }
}  // namespace

Ticket CameraPart::set(air::CameraField f, int value) {
    return ticket(m_.post(cmd::CameraSetting{(int)f, value}), value);
}
Ticket CameraPart::set_mode(int index) { return ticket(m_.post(cmd::VideoMode{index}), index); }

Ticket EncoderPart::set_max_bitrate(int kbps) {
    const CommandMsg m = m_.post(cmd::MaxBitrate{kbps});
    return ticket(m, std::get<cmd::MaxBitrate>(m.c).kbps);
}
Ticket EncoderPart::set_max_exposure(int us) { return ticket(m_.post(cmd::MaxExposure{us}), us); }
Ticket EncoderPart::set_antiflicker(int hz) { return ticket(m_.post(cmd::AntiFlicker{hz}), hz); }
Ticket EncoderPart::set_strips(int n) { return ticket(m_.post(cmd::Strips{n}), n); }
Ticket EncoderPart::set_early_strip_frac(int frac) {
    const CommandMsg m = m_.post(cmd::EarlyStripFrac{frac});
    return ticket(m, std::get<cmd::EarlyStripFrac>(m.c).frac);
}
Ticket EncoderPart::set_ring_cap(int ms) {
    const CommandMsg m = m_.post(cmd::RingCap{ms});
    return ticket(m, std::get<cmd::RingCap>(m.c).ms);
}
Ticket EncoderPart::set_bitrate_share(int permille) {
    const CommandMsg m = m_.post(cmd::BitrateShare{permille});
    return ticket(m, std::get<cmd::BitrateShare>(m.c).permille);
}
Ticket EncoderPart::set_binning_filter(int on) {
    const CommandMsg m = m_.post(cmd::BinningFilter{on});
    return ticket(m, std::get<cmd::BinningFilter>(m.c).on);
}
Ticket EncoderPart::set_codec_clock_split(int state) {
    const CommandMsg m = m_.post(cmd::CodecClockSplit{state});
    return ticket(m, std::get<cmd::CodecClockSplit>(m.c).state);
}
Ticket EncoderPart::set_rdo_skip(int on) {
    const CommandMsg m = m_.post(cmd::RdoSkip{on});
    return ticket(m, std::get<cmd::RdoSkip>(m.c).on);
}
Ticket EncoderPart::set_strip_shape(int profile) {
    const CommandMsg m = m_.post(cmd::StripShape{profile});
    return ticket(m, std::get<cmd::StripShape>(m.c).profile);
}
Ticket EncoderPart::set_loop_filter(int on) {
    const CommandMsg m = m_.post(cmd::LoopFilter{on});
    return ticket(m, std::get<cmd::LoopFilter>(m.c).on);
}
Ticket EncoderPart::set_strip_geom(int profile) {
    const CommandMsg m = m_.post(cmd::StripGeom{profile});
    return ticket(m, std::get<cmd::StripGeom>(m.c).profile);
}
Ticket EncoderPart::set_search_prune(int profile) {
    const CommandMsg m = m_.post(cmd::SearchPrune{profile});
    return ticket(m, std::get<cmd::SearchPrune>(m.c).profile);
}
Ticket EncoderPart::set_strip_overlap(int profile) {
    const CommandMsg m = m_.post(cmd::StripOverlap{profile});
    return ticket(m, std::get<cmd::StripOverlap>(m.c).profile);
}
Ticket EncoderPart::set_chroma_qp(int profile) {
    const CommandMsg m = m_.post(cmd::ChromaQp{profile});
    return ticket(m, std::get<cmd::ChromaQp>(m.c).profile);
}
Ticket EncoderPart::set_queue_reorder(int profile) {
    const CommandMsg m = m_.post(cmd::QueueReorder{profile});
    return ticket(m, std::get<cmd::QueueReorder>(m.c).profile);
}
Ticket EncoderPart::set_predict_mcs(int profile) {
    const CommandMsg m = m_.post(cmd::PredictMcs{profile});
    return ticket(m, std::get<cmd::PredictMcs>(m.c).profile);
}
Ticket EncoderPart::set_byte_cap(int profile) {
    const CommandMsg m = m_.post(cmd::ByteCap{profile});
    return ticket(m, std::get<cmd::ByteCap>(m.c).profile);
}
Ticket EncoderPart::set_decode_defer(int mode) {
    const CommandMsg m = m_.post(cmd::DecodeDefer{mode});
    return ticket(m, std::get<cmd::DecodeDefer>(m.c).mode);
}
Ticket EncoderPart::set_e2e_ts(int mode) {
    const CommandMsg m = m_.post(cmd::E2eTs{mode});
    return ticket(m, std::get<cmd::E2eTs>(m.c).mode);
}
Ticket EncoderPart::set_hts_poke(int hts) {  // TEMPORARY, session-only
    const CommandMsg m = m_.post(cmd::HtsPoke{hts});
    return ticket(m, std::get<cmd::HtsPoke>(m.c).hts);
}
Ticket EncoderPart::set_binned544(int on) {
    const CommandMsg m = m_.post(cmd::Binned544{on});
    return ticket(m, std::get<cmd::Binned544>(m.c).on);
}
Ticket EncoderPart::set_debug540(int packed) {  // TEMPORARY debug540
    const CommandMsg m = m_.post(cmd::Debug540{packed});
    return ticket(m, std::get<cmd::Debug540>(m.c).packed);
}

Ticket EncoderPart::set_link_fallback_mode(int mode) {
    const CommandMsg m = m_.post(cmd::LinkFallback{mode});
    return ticket(m, std::get<cmd::LinkFallback>(m.c).mode);
}

Ticket AirRadioPart::set_tx_power(int mw) { return ticket(m_.post(cmd::RfControl{RF_TX_POWER, mw, -1}), mw); }

Ticket UnitPart::set_standby(bool on) { return ticket(m_.post(cmd::CameraSetting{CAM_STANDBY, on ? 1 : 0}), on); }

Ticket GroundRadioPart::set_firmware(int firmware) {
    const CommandMsg m = m_.post(cmd::Firmware{firmware});
    return ticket(m, std::get<cmd::Firmware>(m.c).firmware);
}
Ticket GroundRadioPart::set_link_profile(int profile) {
    const CommandMsg m = m_.post(cmd::LinkProfile{profile});
    return ticket(m, std::get<cmd::LinkProfile>(m.c).profile);
}
Ticket GroundRadioPart::set_frame(int mode) {
    const CommandMsg m = m_.post(cmd::FrameMode{mode});
    return ticket(m, std::get<cmd::FrameMode>(m.c).mode);
}
Ticket GroundRadioPart::set_max_mcs(int mcs) {
    const CommandMsg m = m_.post(cmd::MaxMcs{mcs});
    return ticket(m, std::get<cmd::MaxMcs>(m.c).mcs);
}
Ticket GroundRadioPart::set_max_bandwidth(int mhz) {
    const CommandMsg m = m_.post(cmd::MaxBandwidth{mhz});
    return ticket(m, std::get<cmd::MaxBandwidth>(m.c).mhz);
}
Ticket GroundRadioPart::set_steady(bool on) {
    const CommandMsg m = m_.post(cmd::Steady{on ? 1 : 0});
    return ticket(m, std::get<cmd::Steady>(m.c).on);
}
Ticket GroundRadioPart::set_bw_auto(bool on) {
    const CommandMsg m = m_.post(cmd::BwAuto{on ? 1 : 0});
    return ticket(m, std::get<cmd::BwAuto>(m.c).on);
}
// A channel picked is FIXED from here on: AUTO HOP is off with it (the
// ticket's value is the hop's).
Ticket GroundRadioPart::set_channel(int mhz) {
    const CommandMsg m = m_.post(cmd::RfControl{RF_CHAN, mhz * 1000, -1});
    return std::get<cmd::RfControl>(m.c).fixed_mhz > 0 ? ticket(m, 0) : Ticket();
}
Ticket GroundRadioPart::set_channel_auto(bool hop) {
    const CommandMsg m = m_.post(cmd::ChannelHop{hop ? 1 : 0});
    return ticket(m, std::get<cmd::ChannelHop>(m.c).hop);
}
void GroundRadioPart::search_channels() { m_.post(cmd::RfControl{RF_HOP, 1, -1}); }
void GroundRadioPart::scan_screen(bool open) { m_.post(cmd::ScanScreen{open}); }
void GroundRadioPart::bind() { m_.post(cmd::Bind{}); }
void GroundRadioPart::region_changed() { m_.post(cmd::RegionChanged{}); }

CommandMsg Model::post(Command c) {
    normalize(c);
    save(settings_, c);
    CommandMsg m;
    m.c = c;
    bool landed;
    {
        std::lock_guard<bus::PiMutex> lk(post_mu_);
        m.seq = ++seq_;
        landed = commands_.push(m);
    }
    if (!landed) printf("radio: a command found a full queue: %u dropped\n", m.seq);
    return m;
}

// The commands come normalized (radio::normalize): saved as they are.
void Model::save(Settings& s, const Command& c) {
    if (const auto* a = std::get_if<cmd::RfControl>(&c)) {
        // A channel picked on the channel page is FIXED from here on;
        // AUTO HOP is off with it.
        if (a->fixed_mhz < 0) return;
        s.set(setting::ar8030_chan_mhz, a->fixed_mhz);
        if (a->fixed_mhz) s.set(setting::ar8030_chan_hop, 0);
    } else if (const auto* a = std::get_if<cmd::MaxBitrate>(&c)) {
        s.set(setting::ar8030_max_kbps, a->kbps);          // sent at every link-up
    } else if (const auto* a = std::get_if<cmd::MaxExposure>(&c)) {
        s.set(setting::ar8030_max_exp_us, a->us);          // sent when its info says maxexp=1
    } else if (const auto* a = std::get_if<cmd::AntiFlicker>(&c)) {
        s.set(setting::ar8030_antiflicker_hz, a->hz);      // sent when its info says antiflicker=1
    } else if (const auto* a = std::get_if<cmd::Strips>(&c)) {
        s.set(setting::ar8030_strips, a->n);               // asked while its info says otherwise
    } else if (const auto* a = std::get_if<cmd::EarlyStripFrac>(&c)) {
        s.set(setting::ar8030_early_strip_frac, a->frac);  // sent when its info says earlyfrac=1
    } else if (const auto* a = std::get_if<cmd::RingCap>(&c)) {
        s.set(setting::ar8030_ring_cap_ms, a->ms);         // sent when its info says ringcap=1
    } else if (const auto* a = std::get_if<cmd::BitrateShare>(&c)) {
        s.set(setting::ar8030_bitrate_share, a->permille); // sent when its info says bitrateshare=1
    } else if (const auto* a = std::get_if<cmd::BinningFilter>(&c)) {
        s.set(setting::ar8030_binning_filter, a->on);     // sent when its info says binningfilter=1
    } else if (const auto* a = std::get_if<cmd::CodecClockSplit>(&c)) {
        s.set(setting::ar8030_codec_clock, codec_clock_split::persisted(a->state));         // one enum, old key
    } else if (const auto* a = std::get_if<cmd::RdoSkip>(&c)) {
        s.set(setting::ar8030_rdo_skip, a->on);           // sent when its info says rdoskip=1
    } else if (const auto* a = std::get_if<cmd::StripShape>(&c)) {
        s.set(setting::ar8030_strip_shape, a->profile);   // sent when its info says stripshape=1
    } else if (const auto* a = std::get_if<cmd::LoopFilter>(&c)) {
        s.set(setting::ar8030_loop_filter, a->on);        // sent when its info says loopfilter=1
    } else if (const auto* a = std::get_if<cmd::StripGeom>(&c)) {
        s.set(setting::ar8030_strip_geom, a->profile);    // sent when its info says stripgeom=1
    } else if (const auto* a = std::get_if<cmd::SearchPrune>(&c)) {
        s.set(setting::ar8030_search_prune, a->profile);  // sent when its info says searchprune=1
    } else if (const auto* a = std::get_if<cmd::StripOverlap>(&c)) {
        s.set(setting::ar8030_strip_overlap, a->profile); // normalized 0/1/2 identity; sent when stripoverlap=1
    } else if (const auto* a = std::get_if<cmd::ChromaQp>(&c)) {
        s.set(setting::ar8030_chroma_qp, a->profile);     // sent when its info says chromaqp=1
    } else if (const auto* a = std::get_if<cmd::QueueReorder>(&c)) {
        s.set(setting::ar8030_queue_reorder, a->profile); // sent when its info says qreorder=1
    } else if (const auto* a = std::get_if<cmd::PredictMcs>(&c)) {
        s.set(setting::ar8030_predict_mcs, a->profile);   // sent when its info says predict=1
    } else if (const auto* a = std::get_if<cmd::ByteCap>(&c)) {
        s.set(setting::ar8030_byte_cap, a->profile);      // sent when its info says bytecap=1
    } else if (const auto* a = std::get_if<cmd::DecodeDefer>(&c)) {
        s.set(setting::ar8030_decode_defer, a->mode == 1 ? 1 : 0);  // ground only; never sent to the air unit
    } else if (const auto* a = std::get_if<cmd::E2eTs>(&c)) {
        s.set(setting::ar8030_e2e_ts, a->mode < 0 ? 0 : a->mode > 2 ? 2 : a->mode);  // ground only; never sent to the air unit
    } else if (std::get_if<cmd::HtsPoke>(&c)) {
        // TEMPORARY HTS Poke: deliberately NOT saved (session-only
        // bench poke; 2240 at every start, never resent).
    } else if (const auto* a = std::get_if<cmd::Binned544>(&c)) {
        s.set(setting::ar8030_binned544, a->on);          // sent when its info says binned544=1
    } else if (const auto* a = std::get_if<cmd::Debug540>(&c)) {
        s.set(setting::ar8030_debug540, a->packed);       // TEMPORARY, sent when its info says debug540=1
    } else if (const auto* a = std::get_if<cmd::LinkFallback>(&c)) {
        s.set(setting::ar8030_link_fallback_mode, a->mode);         // actuated only where its info says linkfallback=1/race=1
    } else if (const auto* a = std::get_if<cmd::MaxBandwidth>(&c)) {
        s.set(setting::ar8030_max_bw_mhz, a->mhz);         // and to a kestrel-air that takes it
    } else if (const auto* a = std::get_if<cmd::Firmware>(&c)) {
        s.set(setting::ar8030_firmware, a->firmware);      // bb_only.sh loads it with the radio
    } else if (const auto* a = std::get_if<cmd::LinkProfile>(&c)) {
        s.set(setting::ar8030_link_profile, a->profile);   // sent to the radio at every link-up
    } else if (const auto* a = std::get_if<cmd::FrameMode>(&c)) {
        s.set(setting::ar8030_frame_mode, a->mode);
    } else if (const auto* a = std::get_if<cmd::MaxMcs>(&c)) {
        s.set(setting::ar8030_max_mcs, a->mcs);
    } else if (const auto* a = std::get_if<cmd::Steady>(&c)) {
        s.set(setting::ar8030_steady, a->on);
    } else if (const auto* a = std::get_if<cmd::BwAuto>(&c)) {
        s.set(setting::ar8030_bw_auto, a->on);   // sent to the radio at every link-up while on
    } else if (const auto* a = std::get_if<cmd::ChannelHop>(&c)) {
        s.set(setting::ar8030_chan_mhz, 0);                // no longer FIXED
        s.set(setting::ar8030_chan_hop, a->hop);
    }
}

// ---- the radio: what its threads learn -------------------------------------------

void Model::publish_radio() {
    // The radio answers the distance itself (see Ar8030Link::current_distance).
    radio_s_.dist_m = radio_s_.dist_raw < 0 ? -1 : radio_s_.dist_raw;
    radio_.publish(radio_s_);
}

void Model::link_stats(const gnd::LinkStats& v) {
    std::lock_guard<bus::PiMutex> lk(mu_);
    radio_s_.link = v;
    publish_radio();
}

// The state alone, every other figure at its last value: the full poll is
// slow, and this is what says the link went.
void Model::link_state(int state) {
    std::lock_guard<bus::PiMutex> lk(mu_);
    const int prev = radio_s_.link.state;
    if (state == prev) return;                 // the poll's: nothing new
    radio_s_.link.state = state;
    publish_radio();
}

void Model::video_bandwidth(float mbps, uint32_t frames_lost) {
    std::lock_guard<bus::PiMutex> lk(mu_);
    radio_s_.video_mbps = mbps;
    radio_s_.frames_lost = frames_lost;
    publish_radio();
    radio_.rate(mbps);
}

void Model::scan(const gnd::ScanSample& sc) {
    std::lock_guard<bus::PiMutex> lk(mu_);
    radio_.scan(sc);
}

void Model::resend(const air::Resend& r) {
    std::lock_guard<bus::PiMutex> lk(mu_);
    air_radio_.resend(r);
}

// Each setting to the part it belongs to: our radio's, the air unit's radio's
// (its power, its resends known), the encoder's (the bitrate cap). Each with
// the last change carried out.
void Model::held(const State& h) {
    std::lock_guard<bus::PiMutex> lk(mu_);
    if (h == held_) return;
    held_ = h;
    radio_s_.radio_fw = h.radio_fw;
    radio_s_.link_profile = h.link_profile;
    radio_s_.max_mcs = h.max_mcs;
    radio_s_.frame_mode = h.frame_mode;
    radio_s_.max_bw_mhz = h.max_bw_mhz;
    radio_s_.steady = h.steady;
    radio_s_.bw_auto = h.bw_auto;
    radio_s_.chan_auto = h.chan_auto;
    radio_s_.chan_hop = h.chan_hop;
    radio_s_.bind_state = h.bind_state;
    radio_s_.bind_secs_left = h.bind_secs_left;
    radio_s_.bind_peer = h.bind_peer;
    radio_s_.linked_peer = h.linked_peer;
    radio_s_.paired_count = h.paired_count;
    radio_s_.linked_other = h.linked_other;
    radio_s_.linked_unnamed = h.linked_unnamed;
    radio_s_.taken = h.commands_taken;
    publish_radio();
    air_radio_s_.tx_power_mw = h.tx_power_mw;
    air_radio_s_.tx_power_want_mw = h.tx_power_want_mw;
    air_radio_s_.resend_known = h.resend_known;
    air_radio_s_.taken = h.commands_taken;
    air_radio_.publish(air_radio_s_);
    encoder_s_.max_kbps = h.max_kbps;
    encoder_s_.max_exp_us = h.max_exp_us;
    encoder_s_.antiflicker_hz = h.antiflicker_hz;
    encoder_s_.strips = h.strips;
    encoder_s_.early_strip_frac = h.early_strip_frac;
    encoder_s_.ring_cap_ms = h.ring_cap_ms;
    encoder_s_.bitrate_share = h.bitrate_share;
    encoder_s_.binning_filter = h.binning_filter;
    encoder_s_.codec_clock = h.codec_clock;
    encoder_s_.rdo_skip = h.rdo_skip;
    encoder_s_.strip_shape = h.strip_shape;
    encoder_s_.loop_filter = h.loop_filter;
    encoder_s_.strip_geom = h.strip_geom;
    encoder_s_.search_prune = h.search_prune;
    encoder_s_.strip_overlap = h.strip_overlap;
    encoder_s_.chroma_qp = h.chroma_qp;
    encoder_s_.queue_reorder = h.queue_reorder;
    encoder_s_.predict_mcs = h.predict_mcs;
    encoder_s_.byte_cap = h.byte_cap;
    encoder_s_.decode_defer = h.decode_defer;
    encoder_s_.e2e_ts = h.e2e_ts;
    encoder_s_.hts_poke = h.hts_poke;  // TEMPORARY, session-only
    encoder_s_.binned544 = h.binned544;
    encoder_s_.debug540 = h.debug540;  // TEMPORARY debug540
    encoder_s_.link_fallback_mode = h.link_fallback_mode;
    encoder_s_.link_fallback_rung = h.link_fallback_rung;
    encoder_s_.link_fallback_score = h.link_fallback_score;
    encoder_s_.link_fallback_air = h.link_fallback_air;
    encoder_s_.taken = h.commands_taken;
    encoder_.publish(encoder_s_);
}

void Model::rx_mcs(int mcs) {
    std::lock_guard<bus::PiMutex> lk(mu_);
    radio_s_.link.rx_mcs_val = mcs;
    publish_radio();
}

void Model::distance(int raw) {
    std::lock_guard<bus::PiMutex> lk(mu_);
    radio_s_.dist_raw = raw;
    publish_radio();
}

void Model::low_power(bool on) {
    std::lock_guard<bus::PiMutex> lk(mu_);
    unit_s_.low_power = on;
    unit_.publish(unit_s_);
}


// ---- commands ------------------------------------------------------------------

void Model::take_commands(Link& l) {
    CommandMsg m;
    while (commands_.pop(m)) {
        l.apply(m.c);
        taken_.store(m.seq);
    }
    // What it holds now: what the commands set, its pairing window's
    // countdown, what its other threads changed since the last pass.
    State h = l.held();
    h.commands_taken = taken_.load();
    held(h);
}

}  // namespace radio
