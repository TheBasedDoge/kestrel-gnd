// The AR8030 link and the air unit: the handshake and its config frame, the
// air unit's status, version, info and announcements, its camera's settings
// and the settings sent to it.
#include "radio/ar8030_link_detail.hpp"
#include <poll.h>
#include "system/air/encoder.hpp"

using namespace radio;

void Ar8030Link::publish_air_info() {
    AirInfo a;
    {
        std::lock_guard<bus::PiMutex> g(air_info_mtx_);
        a = air_info_;
    }
    const std::vector<std::string> caps = cap_names(a);
    a.caps_n = 0;
    for (const std::string& c : caps) {
        if (a.caps_n == AirInfo::kMaxCaps) break;
        snprintf(a.caps[a.caps_n++], sizeof(a.caps[0]), "%s", c.c_str());
    }
    model_.air_info(a);
}

const Ar8030Link::AirCap Ar8030Link::kAirCaps[16] = {
    { kAirFeatLatInfo,      "air-timing",    "Air Timing" },
    { kAirFeatApClock,      "radio-clock",   "Radio Clock" },
    { kAirSaidFrameClock,   "frame-clock",   "Frame Clock" },
    { kAirSaidSensorTiming, "sensor-timing", "Sensor Timing" },
    { kAirFeatIntraRefresh, "intra-refresh", "Intra Refresh" },
    { kAirFeatCamImu,       "cam-imu",       "Camera IMU" },
    { kAirFeatFcImu,        "fc-imu",        "FC IMU" },
    { kAirFeatMaxBw,        "bandwidth-cap", "Bandwidth Cap" },
    { kAirFeat864p120,      "864p120",       "864p120" },
    { kAirFeat864p144,      "864p144",       "864p144" },
    { kAirFeat720p90,      "720p90",       "720p90" },
    { kAirFeatPwrLvl,       "power-levels",  "TX Power Levels" },
    { kAirFeatPwr400,       "power-400",     "TX Power 400mW" },
    { kAirFeatMaxExp,       "exposure-cap",  "Exposure Cap" },
    { kAirFeatAntiFlicker,  "anti-flicker",  "Anti-Flicker" },
    { kAirFeatStrips,       "strips",        "Strips" },
};

std::vector<std::string> Ar8030Link::cap_names(const AirInfo &a) {
    std::vector<std::string> out;
    const uint16_t have = (uint16_t)(a.feat | a.said);
    for (const auto &c : kAirCaps) if (have & c.bit) out.push_back(c.name);
    return out;
}

// Another unit may answer from here, of the other kind: until it has said what
// it is it is neither, and gets nothing meant for one of them only.
void Ar8030Link::forget_air_unit() {
    air_ver_seen_   = false;
    clear_air_info();
    air_hdr_tag_    = false;
    air_kestrel_    = false;
    air_feat_       = 0;
    air_stock_hdrs_ = 0;
    unit_epoch_++;
    model_.update_unit([](air::UnitState &a) { a.stock = false; });
    air_prj.store(0);           // its type, which the power is fitted to
    model_.update_air_radio([](air::RadioState& r) { r.prj = 0; });
}

void Ar8030Link::clear_air_info() {
    {
        std::lock_guard<bus::PiMutex> g(air_info_mtx_);
        air_info_ = AirInfo();
        air_info_feat_ = 0;
        air_info_seen_ = false;
    }
    air_strips_now_ = air_strips_max_ = 0;
    // air_run_ kept across link down: run= change on relink
    // distinguishes battery swap/restart from a brief drop.
    // Run93 relink resend: clear every capability bool + UnitState
    // flag so relink info false->true transitions resend saved
    // Early/Codec/Ring/etc (battery swap silently reverted air).
    air_takes_early_frac_ =
    air_takes_ring_cap_ = air_takes_bitrate_share_ =
    air_takes_binning_filter_ = air_takes_codec_clock_ =
    air_takes_rdo_skip_ = air_takes_strip_shape_ =
    air_takes_loop_filter_ = air_takes_strip_geom_ =
    air_takes_search_prune_ = air_takes_strip_overlap_ =
    air_takes_chroma_qp_ = air_takes_queue_reorder_ =
    air_takes_predict_ = air_takes_byte_cap_ = air_takes_hts_poke_ =
    air_takes_binned544_ = air_takes_debug540_ =
    air_takes_retx_cap_ = air_takes_link_fallback_ = false;
    // Air log stream likewise: capability unknown until the next
    // info/announce judges it; the gate keeps a disable owed
    // across the drop (set_capability Unknown, not Incapable).
    air_takes_log_stream_ = false;
    air_log_cap_known_ = false;
    air_log_gate_.set_capability(air_log::Gate::Cap::Unknown);
    // Applied-state echo likewise: capability unknown until the
    // next info judges it and judged state starts over. No
    // disable is sent into a dead link; echo_enabled_sent_
    // keeps a disable owed across the drop (the log-stream
    // gate's precedent), paid at relink if Debug is then off.
    air_takes_echo_ = false;
    air_echo_cap_known_ = false;
    echo_cand_have_ = false;
    echo_.reset_link();
    model_.update_unit([](air::UnitState &a) {
        a.early_frac = a.ring_cap = a.bitrate_share = a.binning_filter =
        a.codec_clock = a.rdo_skip = a.strip_shape = a.loop_filter =
        a.strip_geom = a.search_prune = a.strip_overlap = a.chroma_qp =
        a.queue_reorder = a.predict_mcs = a.byte_cap = a.hts_poke =
        a.binned544 = a.debug540 = a.link_fallback = false;
    });
    link_fallback_width_cap_ = false; link_fallback_send_ = -2; link_fallback_rung_ = -1;  // no stranded Link Fallback cap
    printf("ar8030: link down - capability flags cleared, saved settings resend on relink info\n");
    if (air_cam_ != air::kCamAll) {
        air_cam_ = air::kCamAll;
        model_.update_unit([&](air::UnitState &a) { a.cam_settings = air::kCamAll; });
    }
    if (air_modes_said_ || air_modes_) {
        air_modes_said_ = false;
        air_modes_ = 0;
        model_.update_unit([&](air::UnitState &a) { a.modes_said = false; a.video_modes = 0; });
    }
    publish_air_info();
}

void Ar8030Link::check_air_modes() {
    // Not before it has said what it is (its info can come first).
    if (!air_ver_seen_) return;
    const uint16_t have = air_kestrel_ ? (uint16_t)(air_feat_ | air_info_feat_) : 0;
    const uint16_t known = air_info_seen_ ? 0xffff : 0x00ff;
    // The modes its info lists, where it lists them (modes=): it runs no other.
    const bool said = air_modes_said_;
    const uint32_t modes = air_modes_;
    for (int i = 0; i < sky::kFpvModeCount; i++) {
        const sky::VideoMode &m = sky::kFpvModes[i];
        if (m.w != sky_cfg.ch0_w || m.h != sky_cfg.ch0_h || m.fps != sky_cfg.ch0_fps) continue;
        // Listed-only modes (540p60) are judged only once info has
        // arrived: announce-before-info otherwise fell back to
        // 1080p100 and switched geometry mid-session.
        if (m.listed_only && !air_info_seen_) return;
        if (said ? (modes >> i & 1) : (!m.listed_only && !(m.need & known & ~have))) break;
        const int d = said ? sky::fallback_mode_index(modes, m.w, m.h) : sky::default_fpv_mode_index();
        if (d < 0) break;
        printf("ar8030: the air unit has no %s: asking for %s\n", m.name, sky::kFpvModes[d].name);
        model_.update_camera([&](air::CameraState& c) { c.video_mode = d; c.mode_n++; });
        request_mode_index(d);
        break;
    }
}

void Ar8030Link::load_sky_config() {
    // Seed from the stock capture so every field we do not persist keeps the
    // value stock boots with, then let stored settings override.
    const uint8_t *f = ar_hs_5;
    unsigned lf = f[4] | (f[5] << 8);
    sky::read_config_payload(f + 7, (lf >> 4) - 1, &sky_cfg);
    if (native_sdio_) { sky_cfg.ch0_w = 1920; sky_cfg.ch0_h = 1080; sky_cfg.ch0_fps = 60; }
    if (sky_cfg_key.empty() && !unit_unnamed_) return;

    if (sky_cfg_key.empty()) {
        printf("ar8030: [no unit's] camera cfg: the defaults, ch0=%ux%u@%u\n", sky_cfg.ch0_w, sky_cfg.ch0_h, sky_cfg.ch0_fps);
    } else {
    Settings &st = settings_;
    sky_cfg.ch0_w       = (uint16_t)st.get(radio::setting::air_camera(sky_cfg_key, "ch0_w", sky_cfg.ch0_w));
    sky_cfg.ch0_h       = (uint16_t)st.get(radio::setting::air_camera(sky_cfg_key, "ch0_h", sky_cfg.ch0_h));
    sky_cfg.ch0_fps     = (uint8_t) st.get(radio::setting::air_camera(sky_cfg_key, "ch0_fps", sky_cfg.ch0_fps));
    sky_cfg.ev_x10      = (int8_t)  st.get(radio::setting::air_camera(sky_cfg_key, "ev", sky_cfg.ev_x10));
    sky_cfg.scenes      = (uint8_t) st.get(radio::setting::air_camera(sky_cfg_key, "scene", sky_cfg.scenes));
    sky_cfg.saturation  = (uint8_t) st.get(radio::setting::air_camera(sky_cfg_key, "sat", sky_cfg.saturation));
    sky_cfg.sharpness   = (uint8_t) st.get(radio::setting::air_camera(sky_cfg_key, "sharp", sky_cfg.sharpness));
    sky_cfg.contrast    = (uint8_t) st.get(radio::setting::air_camera(sky_cfg_key, "contrast", sky_cfg.contrast));
    sky_cfg.awb_cct     = (uint16_t)st.get(radio::setting::air_camera(sky_cfg_key, "awb", sky_cfg.awb_cct));
    sky_cfg.anti_flicker= (uint8_t) st.get(radio::setting::air_camera(sky_cfg_key, "flicker", sky_cfg.anti_flicker));
    sky_cfg.angle       = (uint8_t) st.get(radio::setting::air_camera(sky_cfg_key, "flip", sky_cfg.angle));
    sky_cfg.dnr_3d      = (uint8_t) st.get(radio::setting::air_camera(sky_cfg_key, "dnr3d", sky_cfg.dnr_3d));
    sky_cfg.focus_en    = (uint8_t) st.get(radio::setting::air_camera(sky_cfg_key, "focus", sky_cfg.focus_en));
    printf("ar8030: [%s] restored camera cfg: ch0=%ux%u@%u ev=%d sat=%u sharp=%u "
           "contrast=%u scene=%u awb=%u flicker=%u angle=%u focus=%u\n",
           sky_cfg_key.c_str(), sky_cfg.ch0_w, sky_cfg.ch0_h, sky_cfg.ch0_fps,
           sky_cfg.ev_x10, sky_cfg.saturation, sky_cfg.sharpness, sky_cfg.contrast,
           sky_cfg.scenes, sky_cfg.awb_cct, sky_cfg.anti_flicker, sky_cfg.angle,
           sky_cfg.focus_en);
    }
    sky_kept_ = sky_cfg;
    show_sky_config();
}

// What sky_cfg holds, where it is shown and asked for: the menu's rows.
void Ar8030Link::show_sky_config() {
    // The video mode is this air unit's too: the one the handshake asks for,
    // so nothing asks for another after it (a mode picked for the last unit
    // switched this one's encoder twice at every link-up).
    if (mode_chn == 0 && sky_cfg.ch0_w && sky_cfg.ch0_h && sky_cfg.ch0_fps) {
        mode_w = sky_cfg.ch0_w; mode_h = sky_cfg.ch0_h; mode_fps = sky_cfg.ch0_fps;
        for (int i = 0; i < sky::kFpvModeCount; i++)
            if (sky::kFpvModes[i].w == mode_w && sky::kFpvModes[i].h == mode_h && sky::kFpvModes[i].fps == mode_fps)
                model_.update_camera([&](air::CameraState& c) { c.video_mode = i; c.mode_n++; });
    }

    model_.update_camera([&](air::CameraState& a) {
        a.ev_x10 = sky_cfg.ev_x10; a.sat = sky_cfg.saturation; a.contrast = sky_cfg.contrast;
        a.sharp = sky_cfg.sharpness; a.scene = sky_cfg.scenes; a.awb = sky_cfg.awb_cct;
        a.angle = sky_cfg.angle; a.dnr3d = sky_cfg.dnr_3d; a.focus = sky_cfg.focus_en;
        a.camera_n++;
    });

    // Point the menu row at the mode we are actually about to push. main()
    // publishes the list before the link exists, so without this the row shows
    // the built-in default no matter what the air unit is running.
    {
        for (int i = 0; i < sky::kFpvModeCount; i++) {
            if (sky::kFpvModes[i].w == sky_cfg.ch0_w &&
                sky::kFpvModes[i].h == sky_cfg.ch0_h &&
                sky::kFpvModes[i].fps == sky_cfg.ch0_fps) {
                model_.update_camera([&](air::CameraState& c) { c.video_mode = i; c.mode_n++; });
                break;
            }
        }
    }
}

// Anything stored under the unit's key: the radio itself is asked who is on, each
// time - not the state last polled, which is as old as the poll. Only the one the
// key is of will do; and for what the pilot picked, the radio's word that nobody is
// on: that is meant for the last one. What a unit said or took, with nobody on now,
// may have been another's that has gone again. Not stored is always said.
//
// Not the one it was, whatever the radio says instead (another's name, none, nobody on,
// no answer): what was learnt on this link may be another's as well, and what runs may
// be a pick another one took. Taken for a drop no event told of, as a handshake takes it
// (on_course): all of it is forgotten, and whoever is on is read again. (With a single
// unit paired it is that one, named or not: the radio admits no other, unit_on_link.)
//
// (A frame does not say whose it is. A unit that comes, speaks and is gone again
// with the first one back before the radio is asked cannot be told by any of this.)
bool Ar8030Link::key_still_on(const char* what, From from) {
    if (!replay_path.empty()) return true;
    if (!bb_dev) return from == From::Pilot;
    std::string on;
    bool answered = false;
    const bool linked = unit_on_link(&on, nullptr, &answered);
    if (linked ? on == sky_cfg_key : answered && from == From::Pilot) return true;
    printf("ar8030: %s NOT STORED for %s: %s\n", what, sky_cfg_key.c_str(),
           !answered ? "the radio does not answer who is on the link" :
           !linked ? "nobody is on the link now" :
           on.empty() ? "a unit without a name is on the link" : (on + " is on the link").c_str());
    std::lock_guard<bus::PiMutex> g(link_state_mtx_);
    note_drop();
    return false;
}

// False: refused. The struct goes back to what is stored (all of it is written at the
// next save, which may be this unit's again), and so do the menu's rows.
bool Ar8030Link::save_sky_config() {
    if (sky_cfg_key.empty()) { if (unit_unnamed_) say_not_kept(); return true; }
    if (!key_still_on("CAMERA SETTINGS", From::Unit)) {
        sky_cfg = sky_kept_;
        remode_after_angle_ = false;
        show_sky_config();
        return false;
    }
    sky_kept_ = sky_cfg;
    Settings &st = settings_;
    st.set(radio::setting::air_camera(sky_cfg_key, "ch0_w"),   (int)sky_cfg.ch0_w);
    st.set(radio::setting::air_camera(sky_cfg_key, "ch0_h"),   (int)sky_cfg.ch0_h);
    st.set(radio::setting::air_camera(sky_cfg_key, "ch0_fps"), (int)sky_cfg.ch0_fps);
    st.set(radio::setting::air_camera(sky_cfg_key, "ev"),      (int)sky_cfg.ev_x10);
    st.set(radio::setting::air_camera(sky_cfg_key, "scene"),   (int)sky_cfg.scenes);
    st.set(radio::setting::air_camera(sky_cfg_key, "sat"),     (int)sky_cfg.saturation);
    st.set(radio::setting::air_camera(sky_cfg_key, "sharp"),   (int)sky_cfg.sharpness);
    st.set(radio::setting::air_camera(sky_cfg_key, "contrast"),(int)sky_cfg.contrast);
    st.set(radio::setting::air_camera(sky_cfg_key, "awb"),     (int)sky_cfg.awb_cct);
    st.set(radio::setting::air_camera(sky_cfg_key, "flicker"), (int)sky_cfg.anti_flicker);
    st.set(radio::setting::air_camera(sky_cfg_key, "flip"),    (int)sky_cfg.angle);     // read back as "flip" (load_sky_config)
    st.set(radio::setting::air_camera(sky_cfg_key, "dnr3d"),   (int)sky_cfg.dnr_3d);
    st.set(radio::setting::air_camera(sky_cfg_key, "focus"),   (int)sky_cfg.focus_en);
    return true;
}

// The radio side of the same: the TX power this air unit last ran with. Until
// it has its own, the goggle-wide tx_power_mw main() loaded stands in. The
// channel is not kept - the air unit decides it, and the goggle searches.
void Ar8030Link::load_sky_link() {
    if (sky_cfg_key.empty()) {
        // No unit's: the goggles' own setting, fitted to what is known of it -
        // what it said, or what every paired unit is. Neither, and it is the
        // smallest unit's levels until it says what it is (refit_air_power).
        int prj = air_prj.load(), all = 0;
        for (const auto& q : peers_) {
            const int p = settings_.get(radio::setting::air_prj(unit_key(q.data())));
            if (p <= 0 || (all && p != all)) { all = 0; break; }
            all = p;
        }
        if (prj <= 0) prj = all;
        tx_power_want_mw = settings_.get(radio::setting::tx_power_mw);
        tx_power_mw  = ar_pwr_fit(prj, tx_power_want_mw, air_pwr_fine());
        tx_power_dbm = kArPwrLevels[ar_pwr_index(tx_power_mw)].dbm;
        printf("ar8030: [no unit's] radio cfg: power=%s\n", kArPwrLevels[ar_pwr_index(tx_power_mw)].label);
        return;
    }
    // The goggle-wide setting, not the level in use: that one is the last
    // air unit's, and a new unit would start on it (a Lite+ on another's
    // 500 mW) without anyone having chosen it.
    tx_power_want_mw = settings_.get(radio::setting::air_tx_power_mw(sky_cfg_key,
                                                                    settings_.get(radio::setting::tx_power_mw)));
    // Fitted to the levels this air unit has: what it said on this link, else what it said
    // last time. A link lost and reopened has heard nothing yet, and the smallest list
    // would hold a Lite+ to 100 mW (and its own uplink with it) until the unit is back.
    const int prj = air_prj.load() > 0 ? air_prj.load() : settings_.get(radio::setting::air_prj(sky_cfg_key));
    const int rec = settings_.get(radio::setting::air_features(sky_cfg_key));   // 0x100 | its feature bits
    const int fine = std::max(air_pwr_fine(), (rec & 0x100) && (rec & kAirFeatPwrLvl) ? 1 : 0);
    tx_power_mw  = ar_pwr_fit(prj, tx_power_want_mw, fine);
    tx_power_dbm = kArPwrLevels[ar_pwr_index(tx_power_mw)].dbm;
    printf("ar8030: [%s] restored radio cfg: power=%s (chosen %s)\n", sky_cfg_key.c_str(),
           kArPwrLevels[ar_pwr_index(tx_power_mw)].label, kArPwrLevels[ar_pwr_index(tx_power_want_mw)].label);
}

// The power chosen, not the one a smaller air unit is held to: a Lite's fit
// saved here would cap the next Lite+ (the units can share one key - one
// pairing - and did, 2026-10-12).
void Ar8030Link::save_sky_link() {
    if (sky_cfg_key.empty()) { if (unit_unnamed_) say_not_kept(); return; }
    const auto s = radio::setting::air_tx_power_mw(sky_cfg_key, 0);
    if (settings_.get(s) == tx_power_want_mw) return;
    if (!key_still_on("POWER", From::Pilot)) {
        const int kept = settings_.get(radio::setting::air_tx_power_mw(sky_cfg_key, settings_.get(radio::setting::tx_power_mw)));
        tx_power_want_mw = kept;
        model_.update_air_radio([&](air::RadioState& r) { r.tx_power_want_mw = kept; r.want_back_n++; });
        return;
    }
    settings_.set(s, tx_power_want_mw);
}

// Rebuild one captured SET_CONFIG frame around our live settings. The stock
// body is the template, so the bytes we have not identified keep stock values;
// only the known fields and the timestamp change.
// Note for anyone re-sending a config frame outside the handshake: give it a
// fresh sequence number. Replaying the captured seq makes the air treat the
// frame as a duplicate and drop it silently - it is not acked and has no
// effect. Proved while chasing 3D DNR (references/sky-commands.md).
std::vector<uint8_t> Ar8030Link::build_config_frame(const uint8_t *tmpl, size_t len) {
    unsigned lf = tmpl[4] | (tmpl[5] << 8);
    size_t bodylen = (lf >> 4) - 1;
    std::vector<uint8_t> body(tmpl + 7, tmpl + 7 + bodylen);
    sky::patch_config_payload(body.data(), body.size(), sky_cfg);
    // Body offset 45 (u16 LE) is the TX power, mW, which the air unit applies
    // after the power frame. Left as captured it was stock's 500mW Auto (501):
    // every handshake - each link-up, each 2.5 s of quiet video - undid the
    // chosen power, and asked an Ascent Lite (100 mW) for 26 dBm.
    const int mw = sky_pwr_mw(kArPwrLevels[ar_pwr_index(tx_power_mw)]);
    if (body.size() >= 47) { body[45] = (uint8_t)(mw & 0xFF); body[46] = (uint8_t)((mw >> 8) & 0xFF); }
    sky_proto.set_seq(tmpl[3]);                       // replaying stock's handshake
    return sky_proto.build(tmpl[6], body.data(), body.size());
}

// The air unit stays silent until the ground unit sends these frames on the
// port-2 (telemetry) socket - captured from a clean boot of the stock app.
// Opening the video socket alone yields at most a short burst of whatever was
// already buffered.
void Ar8030Link::send_air_handshake(bool link_up, int only_first) {
    // The acquiring screen distinguishes "link up, nothing asked for yet"
    // from "asked, nothing came back", which is the difference between
    // waiting and being ignored.
    model_.update_unit([](air::UnitState &a) { a.handshake_sent_us = now_us(); });
    // Before anything can return: a handshake that never went out went over
    // no link (connect_bb() reads it after).
    if (only_first <= 0) hs_linked_from_ = -1;
    // Strips asked for in this handshake only (below): a count left from an
    // earlier one went to whichever unit announced itself during this one,
    // without its own record (air_strips).
    hs_strips_n_ = 0;
    bb_dev_handle_t *dev = (bb_dev_handle_t *)bb_dev;
    if (!dev) return;

    if (ctrl_sockfd < 0) {
        bb_sock_opt_t opt;
        memset(&opt, 0, sizeof(opt));
        opt.tx_buf_size = 0x0800;
        opt.rx_buf_size = 0x0800;          // stock uses 2 KB here, 56 KB for video
        ctrl_sockfd = bb_socket_open(dev, (bb_slot_e)slot, 2,
                                     BB_SOCK_FLAG_RX | BB_SOCK_FLAG_TX, &opt);
        printf("ar8030: control socket (port 2) fd=%d\n", ctrl_sockfd);
        if (ctrl_sockfd < 0) return;
    }

    identify_peer();
    load_sky_config();
    // Until it returns, a keyframe ask (request_air_idr) takes a sequence
    // number of its own: one equal to the next frame's would make the air
    // unit drop that frame as a resend.
    // A keyframe ask held back meanwhile (a unit not known to run kestrel-air,
    // see request_air_idr) goes as the handshake ends, on its own count.
    struct HsBusy {
        Ar8030Link &l;
        ~HsBusy() {
            l.hs_busy_ = false;
            if (l.hs_idr_due_) { l.hs_idr_due_ = false; l.request_air_idr(); }
        }
    } hs_busy_guard{*this};
    hs_busy_ = true;
    hs_idr_due_ = false;
    // Asks that only kestrel-air can take between the handshake's frames (their
    // own sequence numbers make stock drop the frames after them) go to a unit
    // that is known to run it: what this one said it runs, on its key - and it
    // is this one, read from the link. The key alone is a guess until then
    // (the last one linked), and a radio that does not name its peer, or names
    // an unpaired one, leaves it a guess: nothing early then. Read once a link
    // is there, before a frame, and again after a drop.
    //
    // A unit known to run kestrel-air streams as soon as the link is up, so
    // its keyframe is asked for now, not after the ten frames (2.5 s): it
    // arrives while they go out, and the video read in their pauses
    // (hs_pause) is live by then. Its own settings go at the end of the
    // handshake as before: not again at its announcement, which comes while
    // the frames go out now.
    hs_lost_ = 0;
    hs_ka_known_ = false;
    const int hs_rec = sky_cfg_key.empty() ? 0 : settings_.get(radio::setting::air_features(sky_cfg_key));
    bool hs_early = false;               // its early asks are out
    // Before each frame: false when the rest of it is for nobody - the link went
    // down since the first (the next one sends its own), or the unit that is on
    // is not the one these frames were built for: the last one's camera and
    // power are not its to have. The run loop reads who it is and starts again.
    auto on_course = [&]() -> bool {
        if (drop_unseen()) {
            printf("ar8030: the link went down in the handshake - the rest of it not sent\n");
            hs_strips_n_ = 0;
            hs_idr_due_ = false;
            hs_lost_++;
            return false;
        }
        if (link_state_.load() != 2) return true;
        // Read before every frame, not once: a library without events says
        // nothing of a drone switched in between.
        std::string on;
        const unsigned downs = link_downs_.load();
        if (!unit_on_link(&on)) return true;        // not told just now: before the next frame
        if (on != sky_cfg_key) {
            printf("ar8030: the handshake is %s's, and %s is on the link - the rest of it not sent\n",
                   sky_cfg_key.empty() ? "nobody" : sky_cfg_key.c_str(), on.empty() ? "a unit without a name" : on.c_str());
            // Read on this very link before: the link went to another in between,
            // and nothing said so. What is queued is the other one's.
            if (unit_known_ && unit_downs_ == downs) {
                std::lock_guard<bus::PiMutex> g(link_state_mtx_);
                if (link_downs_.load() == downs) note_drop();
            }
            hs_idr_due_ = false;
            hs_lost_++;
            return false;
        }
        if (flush_owed_) flush_some();
        if (!unit_known_ || unit_downs_ != downs) unit_first_read(downs);
        // By its record, or by its own word on this link (note_air_announce).
        hs_ka_known_ = !on.empty() && ((hs_rec & 0x100) || air_kestrel_);
        if (hs_early || !(hs_rec & 0x100) || on.empty() || !link_up || only_first >= 0 || !hs_pump_) return true;
        hs_early = true;
        ka_hs_feat_ = (int)(uint8_t)hs_rec;
        // Strips, as it took them last time: asked before the keyframe,
        // so the pictures shown first are strips already. Its info says
        // so later and asks for nothing more then.
        const int smax = settings_.get(radio::setting::air_strips(sky_cfg_key));
        const int s = strips.load();
        if (strips_supported() && smax > 1 && s > 1 && !rec_stream_ && ctrl_sockfd >= 0) {
            hs_strips_n_ = std::min(s, smax);
            hs_ask_strips(hs_strips_n_, "as last time");
        }
        // Not idr_asked_ms_: the gate's own ask, once the pictures come
        // at capture pace, goes when it wants to.
        request_air_idr();
        return true;
    };
    // AUTO HOP rides the handshake: stock's frames 1 and 2 are an empty work
    // channel list (0x29), the second a resend (same sequence number: the air
    // app acks it and does nothing). With AUTO HOP both carry its list, and
    // one frame more at the end turns the air unit's own hopping on (0x21,
    // naming the channel it is on). Otherwise they go as stock's.
    // AUTO's pick rides it too, at a link-up: the move (0x29 with the one
    // channel, 0x21 hop off to it, as a pin sends them) goes after every other
    // frame, so the air unit has all its settings before the link moves. The
    // VRX's radio stays searching and follows it.
    std::vector<uint32_t> hop_list;
    uint32_t hop_from = 0, move_to = 0;
    // Not with a channel picked from the menu (FIXED, chan_fixed_mhz): AUTO's
    // pick is not the pilot's choice then. chan_auto is the radio searching,
    // which it does at every connect; the channel it reports before the link
    // is the search's (4945 MHz, 2.1 GHz on stock firmware), "not allowed",
    // and the air unit was sent elsewhere before region_auto_apply() put the
    // link back on the fixed one - two link moves at every connect.
    if (chan_auto && !chan_manual_cli && chan_fixed_mhz.load() <= 0 && (chan_hop.load() || link_up)) {
        uint32_t freqs[128];
        int32_t power[128];
        int n = 0;
        chan_index_for_freq(0, freqs, &n, power);
        const std::vector<uint32_t> want = region_list(freqs, n);
        const uint32_t cur = link_freq_khz();
        if (cur && !want.empty()) {
            if (chan_hop.load()) { hop_list = want; hop_from = cur; }
            else if (only_first < 0) move_to = region_auto_target(cur, freqs, power, n, want, true);
        }
    }
    // only_first > 0: the frames before it went out before the link was up
    // (connect_bb); send just those again, each under a new sequence number
    // carrying on from the current one - not the handshake's own, which
    // would restart the air unit's count - and none of what follows the
    // replayed frames, which went over the link already.
    const bool resend = only_first > 0;
    if (!resend) hs_moved_ = move_to != 0;
    const size_t n_frames = resend ? std::min((size_t)only_first, ar_handshake_n) : ar_handshake_n;
    uint8_t resend_seq = sky_proto.seq();
    for (size_t i = 0; i < n_frames; i++) {
        if (!on_course()) return;
        const uint8_t *data = ar_handshake[i].data;
        size_t         len  = ar_handshake[i].len;
        // Stock's resend of the frame before it (same sequence number): the
        // air unit takes it as nothing new.
        if (resend && i > 0 && data[3] == ar_handshake[i - 1].data[3]) continue;
        // Nor stock's work channel list (empty) after the handshake it belongs
        // to ended with AUTO's move (a one-channel list and the link's move):
        // sent again now, it came after the move and undid its list.
        if (resend && hs_moved_ && hop_list.empty() && data[6] == sky::CMD_SET_WORK_CHAN_LIST) continue;
        // The first frame that went out with the link up (link-state event or
        // poll): connect_bb() asks whether the run loop still has to send it.
        // With the link-event count then: any event after it (the link down
        // and back within the handshake) means the frames after it did not
        // all ride this link.
        if (!resend && hs_linked_from_ < 0 && link_state_.load() == 2) {
            hs_linked_from_ = (int)i;
            hs_linked_events_ = link_events_.load();
        }
        // The two SET_CONFIG frames carry the camera settings the VTX will run
        // with, so build them from our stored config instead of replaying the
        // capture - otherwise a menu change is undone at the next handshake.
        std::vector<uint8_t> rebuilt;
        const char *from = "";
        if (data[6] == sky::CMD_SET_CONFIG) {
            rebuilt = build_config_frame(data, len);
            data = rebuilt.data(); len = rebuilt.size();
            from = "   (video config, from stored settings)";
        } else if (data[6] == sky::CMD_SET_BB_PWR) {
            // Stock's two power frames carry its own 500mW Auto. This air
            // unit's power instead, so a link-up never sets it to anything
            // else first. Same u16 LE payload as request_setting(CAM_PWR).
            const int mw = sky_pwr_mw(kArPwrLevels[ar_pwr_index(tx_power_mw)]);
            const uint8_t v[2] = { (uint8_t)(mw & 0xFF), (uint8_t)((mw >> 8) & 0xFF) };
            sky_proto.set_seq(data[3]);
            rebuilt = sky_proto.build(data[6], v, sizeof(v));
            data = rebuilt.data(); len = rebuilt.size();
            from = "   (air power, from stored settings)";
        } else if (data[6] == sky::CMD_SET_WORK_CHAN_LIST && !hop_list.empty()) {
            sky_proto.set_seq(data[3]);
            rebuilt = sky_proto.set_work_chan_list(hop_list.data(), hop_list.size());
            data = rebuilt.data(); len = rebuilt.size();
            from = "   (AUTO HOP: the allowed channels)";
        }
        std::vector<uint8_t> again;
        if (resend && len >= 12) {
            // Same command and payload (between the 7-byte header and the
            // pad + CRC), the next sequence number.
            sky_proto.set_seq(resend_seq);
            again = sky_proto.build(data[6], data + 7, len - 12);
            resend_seq = sky_proto.seq();
            data = again.data(); len = again.size();
        }
        int w = bb_socket_write(ctrl_sockfd, data, (uint32_t)len, 500);
        if (w <= 0) hs_lost_++;
        printf("ar8030: handshake[%zu] seq=0x%02X len=%zu -> %d%s%s\n",
               i, data[3], len, w, from, resend ? "   (again: sent before the link was up)" : "");
        hs_pause(250);   // spread the PA burst: back-to-back TX appears to brown the board out
        if (*should_stop) { printf("ar8030: handshake aborted (stopping)\n"); return; }
    }
    if (resend) { sky_proto.set_seq(resend_seq); return; }
    if (!on_course()) return;

    // The replayed frames end at seq 0x09; anything we synthesise from here on
    // has to carry on from there or the air unit drops it as out of order.
    sky_proto.set_seq(ar_handshake[ar_handshake_n - 1].data[3] + 1);
    if (!hop_list.empty()) {
        const std::vector<uint8_t> f = sky_proto.set_bb_freq(true, (uint8_t)slot, hop_from);
        const int w = bb_socket_write(ctrl_sockfd, f.data(), (uint32_t)f.size(), 500);
        if (w <= 0) hs_lost_++;
        printf("ar8030: handshake[+] seq=0x%02X len=%zu -> %d   (AUTO HOP: the air unit's own hopping on)\n",
               f[3], f.size(), w);
        region_hs_list_ = hop_list;   // region_auto_apply does not send it again
        region_hop_told_ = true;
        region_hop_n = (int)hop_list.size();
        printf("ar8030: AUTO HOP: %zu channels and hopping on, in the handshake\n", hop_list.size());
    }
    // kestrel-air's own settings, after stock's frames, only to an air unit
    // this VRX has seen announce kestrel-air (its key's _air record: 0x100 |
    // its feature bits; a stock announcement clears it). A stock air app
    // would log and ignore them anyway. note_air_announce does not send them
    // again on this link if the features match.
    ka_hs_feat_ = -1;
    const int air_rec = sky_cfg_key.empty() ? 0 : settings_.get(radio::setting::air_features(sky_cfg_key));
    if (air_rec & 0x100) {
        const uint8_t feat = (uint8_t)air_rec;
        std::vector<std::vector<uint8_t>> ka;
        if (max_kbps > 0) ka.push_back(sky_proto.build_u32(sky::CMD_KA_MAX_BITRATE, (uint32_t)max_kbps));
        if (feat & kAirFeatMaxBw)
            ka.push_back(sky_proto.build_u8(sky::CMD_KA_MAX_BW, (uint8_t)(link_fallback_eff_max_bw() == 0 ? 40 : link_fallback_eff_max_bw())));
        for (const auto& f : ka) {
            const int w = bb_socket_write(ctrl_sockfd, f.data(), (uint32_t)f.size(), 500);
            if (w > 0) echo_record_frame(f, now_ms());
            else hs_lost_++;
            printf("ar8030: handshake[+] seq=0x%02X cmd 0x%02X len=%zu -> %d   (kestrel-air setting, %s)\n",
                   f[3], f[6], f.size(), w, sky_cfg_key.c_str());
        }
        ka_hs_feat_ = feat;
    }
    if (move_to) {
        const std::vector<uint8_t> l = sky_proto.set_work_chan_list(&move_to, 1);
        const std::vector<uint8_t> f = sky_proto.set_bb_freq(false, (uint8_t)slot, move_to);
        const int wl = bb_socket_write(ctrl_sockfd, l.data(), (uint32_t)l.size(), 500);
        const int wf = bb_socket_write(ctrl_sockfd, f.data(), (uint32_t)f.size(), 500);
        hs_lost_ += (wl <= 0) + (wf <= 0);
        printf("ar8030: handshake[+] seq=0x%02X/0x%02X -> %d/%d   (AUTO: the link to %u kHz)\n",
               l[3], f[3], wl, wf, move_to);
        region_move_ms_ = now_ms();
        chan_settle_ms_ = now_ms() + 6000;
        region_hop_told_ = false;   // 0x21 hop off
        region_hop_n = 0;
    }
    if (probe_rf) probe_rf_ioctls();
    if (probe_modes) probe_video_modes();
    // The resolution is the handshake's (this air unit's stored mode): no
    // mode switch after it - that is for a different mode picked in the menu.
}

// Read frames off the port-2 socket until one acknowledges want_cmd. The air
// unit interleaves unsolicited telemetry here, so we skip anything else.
int Ar8030Link::read_sky_ack(uint8_t want_cmd, int timeout_ms) {
    if (ctrl_sockfd < 0) return -1;
    const unsigned asked = unit_epoch_;
    uint8_t buf[512];
    for (int waited = 0; waited < timeout_ms; waited += 50) {
        if (*should_stop) return -1;
        int n = bb_socket_read(ctrl_sockfd, buf, sizeof(buf), 50);
        if (n <= 0) continue;   // -1 is a plain timeout, not an error
        if (drop_unseen() || unit_epoch_ != asked) return -1;   // no answer of the unit asked
        on_ctrl_bytes(buf, n);     // the air's reports, MSP, an awaited ack: not lost here
        if (!unit_read()) continue;
        // Frames can be batched in one read; walk every FE A5 boundary.
        for (int i = 0; i + 12 <= n; i++) {
            if (buf[i] != 0xFE || buf[i + 1] != 0xA5) continue;
            unsigned len = ((buf[i + 4] | (buf[i + 5] << 8)) >> 4) + 11;
            if (i + (int)len > n) continue;
            uint8_t cmd = 0, status = 0; bool is_ack = false;
            if (!sky::Proto::parse(buf + i, len, &cmd, &is_ack, &status)) continue;
            if (is_ack && cmd == want_cmd) {
                printf("ar8030: sky ack cmd=0x%02X status=%u (%s)\n",
                       cmd, status, status == 0 ? "accepted" : "REJECTED");
                return status == 0 ? 1 : 0;
            }
        }
    }
    printf("ar8030: no ack for cmd 0x%02X within %d ms\n", want_cmd, timeout_ms);
    return -1;
}

// What the control socket brought in, wherever it was read (the main loop's
// drain, or a wait for a mode change's ack): the air's reports, the flight
// controller's MSP riding it, and the ack a camera setting is waiting for.
void Ar8030Link::on_ctrl_bytes(const uint8_t *buf, int n) {
    if (drop_unseen()) return;          // the last link's, or not to be told from it: flush_link() is next
    ctrl_bytes += (unsigned long long)n;
    last_ctrl_ms = now_ms();            // the air unit is talking to us
    if (!unit_read()) return;           // nobody's: no report, no ack, no flight controller
    scan_air_status(buf, n);
    if (sky_ack_.field >= 0 && sky_ack_.epoch == unit_epoch_) {   // (asked of this unit, on this link)
        // Frames can be batched in one read; walk every FE A5 boundary.
        for (int i = 0; i + 12 <= n; i++) {
            if (buf[i] != 0xFE || buf[i + 1] != 0xA5) continue;
            unsigned len = ((buf[i + 4] | (buf[i + 5] << 8)) >> 4) + 11;
            if (i + (int)len > n) continue;
            uint8_t cmd = 0, status = 0; bool is_ack = false;
            if (!sky::Proto::parse(buf + i, len, &cmd, &is_ack, &status)) continue;
            if (is_ack && cmd == sky_ack_.cmd) {
                sky_ack_done(status);
                break;
            }
        }
    }
    // --debug-msp-bb-port 2 means "the FC stream is inside the telemetry we
    // already drain" - taken out of it rather than opening a second socket
    // on a port this client already owns.
    if (msp_bb_port == 2 && fc_out_.watched()) feed_fc(buf, n);
}

// The air unit sends the FC's serial bytes as message 0x02, up to 172 bytes
// a message, each in its own FE A5 frame (sky::Proto: a 6-byte header, a pad
// byte and a CRC-32C round it), among its other messages. Only the bytes
// inside the 0x02 messages are the FC's. They used to go to the MSP parser
// as the socket gave them, frames and all: every MSP frame that crossed from
// one message into the next had a frame's trailer, header and anything sent
// between spliced into it, failed its checksum and was dropped - most of
// Betaflight's screens while armed, and a STATS page, longer than one
// message, nearly always. Frames are reassembled across reads here.
void Ar8030Link::feed_fc(const uint8_t *buf, int n) {
    std::lock_guard<std::mutex> lock(fc_rx_mu_);
    fc_rx_.insert(fc_rx_.end(), buf, buf + n);
    size_t i = 0;
    const size_t have = fc_rx_.size();
    while (have - i >= 6) {
        const uint8_t *b = fc_rx_.data() + i;
        if (b[0] != 0xFE || b[1] != 0xA5 || (uint8_t)(b[3] + b[4] + b[5]) != b[2]) { i++; continue; }
        const size_t body = (size_t)((b[4] | (b[5] << 8)) >> 4);   // the message: its type and payload
        if (body < 1 || body > 0xFFA) { i++; continue; }
        const size_t len = 6 + body + 1 + 4;
        if (have - i < len) break;                                // the rest is still on its way
        const uint32_t want = (uint32_t)b[len - 4] | ((uint32_t)b[len - 3] << 8) |
                              ((uint32_t)b[len - 2] << 16) | ((uint32_t)b[len - 1] << 24);
        if (sky::Proto::crc32c(b, len - 4) != want) { fc_bad_frames_++; i++; continue; }
        if (b[6] == 0x02 && body > 1) {
            msp_bytes += (unsigned long long)(body - 1);
            fc_out_.bytes(b + 7, body - 1);
        }
        i += len;
    }
    fc_rx_.erase(fc_rx_.begin(), fc_rx_.begin() + (long)i);
    if (fc_rx_.size() > 16384) fc_rx_.clear();   // nothing that size is one frame
}

// The awaited camera setting acknowledged: accepted, it goes into the stored
// config, which every handshake sends the air unit again.
void Ar8030Link::sky_ack_done(int status) {
    printf("ar8030: sky ack cmd=0x%02X status=%d (%s)\n",
           sky_ack_.cmd, status, status == 0 ? "accepted" : "REJECTED");
    if (status == 0) echo_.note_ack(sky_ack_.cmd, now_ms());
    if (status == 0) {
        const int v = sky_ack_.value;
        switch (sky_ack_.field) {
            case CAM_3DNR:      sky_cfg.dnr_3d       = (uint8_t)v;  break;
            case CAM_EV:        sky_cfg.ev_x10       = (int8_t)v;   break;
            case CAM_SAT:       sky_cfg.saturation   = (uint8_t)v;  break;
            case CAM_CONTRAST:  sky_cfg.contrast     = (uint8_t)v;  break;
            case CAM_SHARPNESS: sky_cfg.sharpness    = (uint8_t)v;  break;
            case CAM_SCENE:     sky_cfg.scenes       = (uint8_t)v;  break;
            case CAM_AWB:       sky_cfg.awb_cct      = (uint16_t)v; break;
            // The camera turns only with its mode applied again (the run loop
            // sends it): the menu's own ask for the mode it runs is not sent.
            case CAM_ANGLE:     sky_cfg.angle        = (uint8_t)v;  remode_after_angle_ = true; break;
            case CAM_FOCUS:     sky_cfg.focus_en     = (uint8_t)v;  break;
            // CAM_STANDBY deliberately absent: its offset inside the
            // SET_CONFIG body is not known, so writing it there would
            // corrupt a field we do not understand.
            default: break;
        }
        if (!save_sky_config()) { sky_ack_ = SkyAckWait(); return; }   // taken by another unit
        // What the camera runs now, in the model too: a reader of its state
        // (the Ascent menu) shows it, and the next report of the whole config
        // (camera_n, the EV/WB readback) carries it - not the handshake's
        // values. No report count moves here: the VRX Pro menu already holds
        // the value it asked for.
        model_.update_camera([&](air::CameraState& c) {
            switch (sky_ack_.field) {
                case CAM_3DNR:      c.dnr3d    = v; break;
                case CAM_EV:        c.ev_x10   = v; break;
                case CAM_SAT:       c.sat      = v; break;
                case CAM_CONTRAST:  c.contrast = v; break;
                case CAM_SHARPNESS: c.sharp    = v; break;
                case CAM_SCENE:     c.scene    = v; break;
                case CAM_AWB:       c.awb      = v; break;
                case CAM_ANGLE:     c.angle    = v; break;
                case CAM_FOCUS:     c.focus    = v; break;
                default: break;
            }
        });
    }
    sky_ack_ = SkyAckWait();
}

void Ar8030Link::scan_air_status(const uint8_t *buf, int n) {
    // KA_MSG_LOG chunks first, through the reassembling scanner
    // (base/air_log.hpp): split across control reads they would
    // be lost to the byte scan below (no carry, no CRC), and
    // batched frames must each land exactly once.
    {
        std::vector<air_log::Chunk> chunks;
        air_log_scanner_.feed(buf, (size_t)n, &chunks);
        for (const auto& chunk : chunks) note_air_log_chunk(chunk);
    }
    for (int i = 0; i + 8 <= n; i++) {
        if (buf[i] != 0xFE || buf[i + 1] != 0xA5) continue;
        unsigned len = ((buf[i + 4] | (buf[i + 5] << 8)) >> 4) + 11;
        if (len < 12 || i + (int)len > n) continue;

        // First sighting only for each inbound sky cmd. The per-change dump
        // that lived here through the section 40 investigation identified
        // cmd 0x05 as the VTX telemetry frame (see the decoder below), so
        // the change spam is no longer needed and the log stays quiet.
        {
            static bool seen_cmd[256] = { false };
            uint8_t cmd_byte = buf[i + 6];
            if (!seen_cmd[cmd_byte]) {
                seen_cmd[cmd_byte] = true;
                // KA_MSG_LOG is a stream, not a sighting: its proof
                // is the running line + sidecar, never a hex dump.
                if (cmd_byte == air_log::kMsgLog) { /* no dump */ }
                else {
                const uint8_t *pl = buf + i + 6;
                size_t pl_len = len - 6 - 5;
                printf("ar8030: inbound cmd 0x%02x payload=%zu bytes:", cmd_byte, pl_len);
                for (size_t k = 0; k < pl_len && k < 96; k++) printf(" %02X", pl[k]);
                if (pl_len > 96) printf(" ...");
                printf("  (first sighting - sec 40)\n");
                }
            }
        }

        // cmd 0x05 - VTX periodic telemetry. Identified by:
        //   (a) the air unit's own binary has fpv_cmd_get_rf_temp() which
        //       reads a global at [ctx+0x3fc] and packs it as a °C byte;
        //       fpv_bb_update_rf_board_temp() computes that value from a
        //       thermistor ADC via an interpolated LUT (see section 40b);
        //   (b) empirically, byte 30 fluctuates by ~1-2°C every frame -
        //       characteristic ADC noise on a live sensor - and byte 33
        //       fell in lockstep with TX power dropping from 501 to 200 mW
        //       (bytes 9-10 in the same frame), which is exactly RF PA
        //       cooling behaviour.
        // So byte 30 is the SoC/CPU temperature and byte 33 is the RF
        // board temperature, both single-byte °C. Publish the max as the
        // VTX temperature - whichever is closer to a thermal limit is the
        // number that matters. Log periodically for post-mortems.
        if (buf[i + 6] == 0x04) note_air_version(buf + i + 6, len - 6 - 5);
        if (buf[i + 6] == 0x50) note_air_info(buf + i + 6, len - 6 - 5);
        if (buf[i + 6] == 0x51) note_air_frame(buf + i + 6, len - 6 - 5);

        if (buf[i + 6] == 0x05 && (len - 6 - 5) >= 34) {
            const uint8_t *pl = buf + i + 6;
            // VTX CPU temp = byte 1, VTX RF board temp = byte 33, both °C.
            // Ground-truth confirmed against the stock app's debug OSD, which
            // shows "S TEMP: 50" for the VTX SoC while byte 1 read 0x30=48;
            // the 2°C offset is normal sensor noise, and byte 1 has drifted
            // 42-52°C across many samples in exactly the range stock displays.
            //
            // Two earlier hypotheses got this wrong: (1) byte 30 alone gave
            // a bimodal 59/63 alias and jumped to 148 out of standby; (2)
            // bytes 29-30 as BE u16 / 10 read 83°C in standby but stock
            // clearly shows 50°C for the same state, so that field is not
            // temperature - see below for what it turned out to be instead.
            uint8_t vtx_cpu = pl[1];
            const bool native_report = model_.air_unit().state().info.kestrel;
            const auto period = sky::period_status(pl, native_report);
            model_.update_unit([&](air::UnitState &a) {
                a.vtx_cpu_c = float(period.temperature_c);
                a.vtx_temp_valid = period.temperature_valid;
            });

            static uint64_t vtx_log_ms = 0;
            uint64_t vtx_now = now_ms();
            if (vtx_now - vtx_log_ms >= 5000) {
                vtx_log_ms = vtx_now;
                printf("ar8030: VTX cpu=%uC (cmd 0x05 b1)\n", vtx_cpu);
            }

            // Bytes 29-30 track whether the VTX is actually radiating at
            // normal power, not standby/low-power - a real, live signal
            // rather than the (confirmed unreliable, see
            // ar8030-power-and-standby-verified.md) TLV_STANDBY_MODE the air
            // separately reports. Confirmed on the bench: TLV 0x12 stayed
            // latched at standby=ON through an entire arm/disarm cycle,
            // while this field cleanly stepped from ~840 (idle) to ~714
            // (armed) in lockstep with VTX temperature climbing 47C->64C -
            // a ~130-count gap with no overlap across ~45 samples each side.
            // The threshold in sky::period_status sits in the middle of that gap; it is a
            // two-sample calibration and may need retuning against more
            // hardware/distance/thermal conditions.
            uint16_t b2930 = ((uint16_t)pl[29] << 8) | pl[30];
            // fpvOS reports flags in byte 29, followed by TSSI; the stock
            // two-byte standby heuristic does not apply to that format.
            bool low_power = period.low_power;
            model_.low_power(low_power);

            static uint16_t last_b2930 = 0xFFFF;
            static bool     b2930_seen = false;
            if (!b2930_seen || b2930 != last_b2930) {
                b2930_seen  = true;
                last_b2930  = b2930;
                printf("ar8030: VTX bytes[29:30]=%u (0x%04X) cpu=%uC "
                       "-> %s\n",
                       b2930, b2930, vtx_cpu, low_power ? "STANDBY" : "active");
            }
        }

        if (buf[i + 6] != 0x03) { i += len - 1; continue; }


        // payload starts at the cmd byte; drop the 4-byte CRC and trailing BB.
        const uint8_t *pl = buf + i + 6;
        size_t pl_len = len - 6 - 5;
        // The air unit's own config rides in the same frame - "49-byte body +
        // TLV tail", the same shape as the outbound SET_CONFIG (section 32).
        // Logged once, not applied: the field offsets were recovered from the
        // *outbound* serialiser, and feeding a mis-parsed body back into
        // sky_cfg would push corruption to the VTX on the next handshake.
        // Compare it against the "restored camera cfg" line above before
        // trusting it.
        if (pl_len > 1) {
            sky::SkyConfig air;
            if (sky::read_config_payload(pl + 1, pl_len - 1, &air)) {
                // Kestrel's source serializer confirms these offsets. Publish
                // actual camera readback, never a transport ACK or saved request.
                if (air_kestrel_) {
                    const auto previous = model_.camera().state();
                    const int wb = static_cast<int16_t>(air.awb_cct);
                    if (!previous.camera_n || previous.ev_x10 != air.ev_x10 || previous.awb != wb) {
                        model_.update_camera([&](air::CameraState& c) {
                            c.ev_x10 = air.ev_x10; c.awb = wb; ++c.camera_n;
                        });
                        printf("ar8030: camera readback ev=%d wb=%d\n", air.ev_x10, wb);
                    }
                }
                // Re-report whenever the camera's own view changes, not just
                // once: this is the only read-back that says whether a setting
                // actually reached it. The ack channel cannot be relied on -
                // see KNOWN_ISSUES.
                if (!air_cfg_logged || air.angle != last_air_angle ||
                    air.ch0_w != last_air_w || air.ch0_h != last_air_h ||
                    air.ch0_fps != last_air_fps || air.dnr_3d != last_air_dnr3d ||
                    air.focus_en != last_air_focus) {
                    air_cfg_logged = true;
                    last_air_angle = air.angle;
                    imu_out_.camera_angle(air.angle ? 180 : 0);   // the picture turns the gyro's axes too
                    last_air_w = air.ch0_w; last_air_h = air.ch0_h;
                    last_air_fps = air.ch0_fps;
                    last_air_dnr3d = air.dnr_3d;
                    last_air_focus = air.focus_en;
                    // The level it runs, which nothing on this side stores: the
                    // menu showed the stock capture's byte instead (Auto, or Off
                    // before) while the air unit ran its own (High by default).
                    // Kept, as the menu's settings are: a handshake restores
                    // the stored config, and the stock capture's byte would win.
                    bool its_own = true;
                    if (sky_cfg.dnr_3d != air.dnr_3d) {
                        sky_cfg.dnr_3d = air.dnr_3d;
                        its_own = save_sky_config();
                    }
                    if (its_own) {
                    model_.update_camera([&](air::CameraState& c) { c.dnr3d = air.dnr_3d; c.dnr_n++; });
                    // Its rotation likewise: the menu shows what it runs.
                    model_.update_camera([&](air::CameraState& c) { c.angle = air.angle; c.angle_n++; });
                    // And its video mode: the row kept the link-time mode, so
                    // after any switch it showed the old one and the next
                    // edit stepped from there. A mode outside the list keeps
                    // the last one (the row stays usable).
                    for (int m = 0; m < sky::kFpvModeCount; m++)
                        if (sky::kFpvModes[m].w == air.ch0_w && sky::kFpvModes[m].h == air.ch0_h &&
                            sky::kFpvModes[m].fps == air.ch0_fps) {
                            model_.update_camera([&](air::CameraState& c) { c.video_mode = m; c.mode_n++; });
                            break;
                        }
                    }
                    printf("ar8030: air unit reports ch0=%ux%u@%u ev=%d sat=%u "
                           "sharp=%u contrast=%u scene=%u awb=%u flicker=%u "
                           "angle=%u dnr3d=%u focus=%u\n",
                           air.ch0_w, air.ch0_h, air.ch0_fps, air.ev_x10,
                           air.saturation, air.sharpness, air.contrast,
                           air.scenes, air.awb_cct, air.anti_flicker, air.angle,
                           air.dnr_3d, air.focus_en);
                }
            }
        }

        // What the air unit is decides which power levels it is offered, as on
        // stock. The power chosen is fitted to them - brought down to the
        // nearest one a Lite is offered, or back up to the chosen one for a
        // Lite+ after a Lite - and sent to it; the choice itself is kept.
        int rf_hw = sky::Proto::find_tlv(pl, pl_len, sky::Proto::TLV_SKY_RF_HWVER);
        if (rf_hw >= 0) {
            bool changed;
            {
                std::lock_guard<bus::PiMutex> g(air_info_mtx_);
                changed = air_info_.rf_hw != rf_hw;
                air_info_.rf_hw = rf_hw;
            }
            if (changed) publish_air_info();
        }
        note_air_prj(sky::Proto::find_tlv(pl, pl_len, sky::Proto::TLV_SKY_PRJ_NAME), "settings");

        int sb = sky::Proto::find_tlv(pl, pl_len, sky::Proto::TLV_STANDBY_MODE);
        if (sb >= 0) {
            bool now = (sb != 0);
            if (!air_status_seen || now != air_standby) {
                printf("ar8030: air unit standby/low-power = %s\n", now ? "ON" : "OFF");
                air_standby = now;
                air_status_seen = true;
                model_.update_unit([&](air::UnitState& u) { u.standby = now; u.standby_n++; });
            }
        }

        i += len - 1;
    }
}

// Wait for an ack of want_cmd, draining video meanwhile.
// Returns the ack status (0 = accepted, >0 = refused), or -1 on timeout.
int Ar8030Link::wait_sky_status(uint8_t want_cmd, int timeout_ms) {
    const unsigned asked = unit_epoch_;
    uint8_t buf[512];
    for (int waited = 0; waited < timeout_ms; waited += 20) {
        if (*should_stop) return -1;
        drain_video_socket();
        int n = bb_socket_read(ctrl_sockfd, buf, sizeof(buf), 20);
        if (n <= 0) continue;
        if (drop_unseen() || unit_epoch_ != asked) return -1;   // no answer of the unit asked
        on_ctrl_bytes(buf, n);     // the air's reports, MSP, an awaited ack: not lost here
        if (!unit_read()) continue;
        for (int i = 0; i + 12 <= n; i++) {
            if (buf[i] != 0xFE || buf[i + 1] != 0xA5) continue;
            unsigned len = ((buf[i + 4] | (buf[i + 5] << 8)) >> 4) + 11;
            if (i + (int)len > n) continue;
            uint8_t cmd = 0, status = 0; bool is_ack = false;
            if (!sky::Proto::parse(buf + i, len, &cmd, &is_ack, &status)) continue;
            if (is_ack && cmd == want_cmd) return (int)status;
        }
    }
    return -1;
}

// Drain whatever the menu parked and push it to the camera. Each of these is a
// 4-byte little-endian value; the ids come from the GUI dispatcher in
// ar_ldy_gnd.
// One at a time, as when each waited here for its ack - the video thread
// then stopped reading for up to a second per setting, the radio's ring
// overflowed and the picture broke up until the next keyframe. Now the ack is
// awaited between pictures (on_ctrl_bytes) and the next goes when it is in.
void Ar8030Link::apply_pending_settings() {
    {
        std::lock_guard<std::mutex> lk(pending_mtx);
        settings_q_.insert(settings_q_.end(), pending_settings.begin(), pending_settings.end());
        pending_settings.clear();
    }
    if (ctrl_sockfd < 0) {               // no link: dropped, as they always were
        settings_q_.clear();
        region_q_lists_.clear();
        sky_ack_ = SkyAckWait();
        sky_resend_sends_ = 0;
        return;
    }
    // Not linked (the air unit unplugged, a link forming): held, sends and
    // resends alike, until it is. They went into the dead link three times
    // each and were given up (flight 2026-11-01, after every battery change);
    // the handshake at link-up carries the stored settings anyway.
    // Nor to a link the run loop has not taken up yet: which unit is on it is
    // read there (identify_peer), and what is queued is the last one's - nor
    // while the old link's words are still coming out: an ack among them would
    // be taken for this one's.
    if (!link_settled() || !unit_read()) return;
    if (sky_ack_.field >= 0) {
        if (now_ms() < sky_ack_.until_ms) return;
        if (sky_ack_.sends < kSkySends) {
            // Again, at the front, a fresh sequence number (the air app takes
            // a repeated one for the same frame again and ignores it).
            printf("ar8030: no ack for cmd 0x%02X within %d ms - sending it again (%d/%d)\n",
                   sky_ack_.cmd, kSkyAckMs, sky_ack_.sends + 1, kSkySends);
            settings_q_.push_front({sky_ack_.field, sky_ack_.value});
            if (sky_ack_.field == CAM_WORK_LIST) region_q_lists_.push_front(sky_ack_.list);
            sky_resend_sends_ = sky_ack_.sends;
        } else {
            printf("ar8030: no ack for cmd 0x%02X after %d sends - given up\n", sky_ack_.cmd, kSkySends);
        }
        sky_ack_ = SkyAckWait();
    }
    while (!settings_q_.empty()) {
        const std::pair<int,int> item = settings_q_.front();
        settings_q_.pop_front();
        const int sent_before = sky_resend_sends_;
        sky_resend_sends_ = 0;
        std::vector<uint32_t> list;   // CAM_WORK_LIST's, kept for a resend
        uint8_t cmd; const char* name;
        switch (item.first) {
            case CAM_EV:        cmd = sky::CMD_SET_EV;           name = "EV";           break;
            case CAM_SAT:       cmd = sky::CMD_SET_SAT;          name = "saturation";   break;
            case CAM_CONTRAST:  cmd = sky::CMD_SET_CONTRAST;     name = "contrast";     break;
            case CAM_SHARPNESS: cmd = sky::CMD_SET_SHARPNESS;    name = "sharpness";    break;
            case CAM_SCENE:     cmd = sky::CMD_SET_SCENES;       name = "scene";        break;
            case CAM_AWB:       cmd = sky::CMD_SET_AWB;          name = "white balance";break;
            case CAM_ANGLE:     cmd = sky::CMD_SET_ANGLE;       name = "rotate";       break;
            case CAM_3DNR:      cmd = sky::CMD_SET_3DNR;       name = "3D DNR";       break;
            case CAM_STANDBY:   cmd = sky::CMD_SET_STANDBY;      name = "standby";      break;
            case CAM_BW:        cmd = sky::CMD_SET_BB_BANDWIDTH; name = "air bandwidth";break;
            case CAM_MAX_KBPS:  cmd = sky::CMD_KA_MAX_BITRATE; name = "video bitrate cap"; break;
            case CAM_MAX_BW:    cmd = sky::CMD_KA_MAX_BW;      name = "video link bandwidth cap MHz"; break;
            case CAM_MAX_EXP_US: cmd = sky::CMD_KA_MAX_EXP;    name = "exposure cap us"; break;
            case CAM_STRIPS:    cmd = sky::CMD_KA_STRIPS;      name = "strips a picture"; break;
            case CAM_ANTIFLICKER: cmd = sky::CMD_KA_ANTIFLICKER; name = "anti-flicker Hz"; break;
            case CAM_EARLY_STRIP_FRAC: cmd = sky::CMD_KA_EARLY_STRIP_FRAC; name = "early strip frac per mille"; break;
            case CAM_RING_CAP:  cmd = sky::CMD_KA_RING_CAP;   name = "ring cap ms"; break;
            case CAM_BITRATE_SHARE: cmd = sky::CMD_KA_BITRATE_SHARE; name = "bitrate share permille"; break;
            case CAM_BINNING_FILTER: cmd = sky::CMD_KA_BINNING_FILTER; name = "binning filter on/off"; break;
            case CAM_CODEC_CLOCK: cmd = sky::CMD_KA_CODEC_CLOCK; name = "codec clock MHz"; break;
            case CAM_RDO_SKIP: cmd = sky::CMD_KA_RDO_SKIP; name = "rdo skip on/off"; break;
            case CAM_STRIP_SHAPE: cmd = sky::CMD_KA_STRIP_SHAPE; name = "strip shape profile"; break;
            case CAM_LOOP_FILTER: cmd = sky::CMD_KA_LOOP_FILTER; name = "loop filter on/off"; break;
            case CAM_HTS_POKE: cmd = sky::CMD_KA_HTS_POKE; name = "hts poke"; break;  // TEMPORARY
            case CAM_STRIP_GEOM: cmd = sky::CMD_KA_STRIP_GEOM; name = "strip geom profile"; break;
            case CAM_SEARCH_PRUNE: cmd = sky::CMD_KA_SEARCH_PRUNE; name = "search prune profile"; break;
            case CAM_STRIP_OVERLAP: cmd = sky::CMD_KA_STRIP_OVERLAP; name = "strip overlap profile"; break;
            case CAM_CHROMA_QP: cmd = sky::CMD_KA_CHROMA_QP; name = "chroma qp profile"; break;
            case CAM_QUEUE_REORDER: cmd = sky::CMD_KA_QUEUE_REORDER; name = "queue reorder profile"; break;
            case CAM_PREDICT: cmd = sky::CMD_KA_PREDICT; name = "predictive mcs profile"; break;
            case CAM_BYTE_CAP: cmd = sky::CMD_KA_BYTE_CAP; name = "byte cap profile"; break;
            case CAM_BINNED544: cmd = sky::CMD_KA_BINNED544; name = "binned 544 on/off"; break;
            case CAM_DEBUG540: cmd = sky::CMD_KA_DEBUG540; name = "debug540 variant+pokes"; break;  // TEMPORARY
            case CAM_LINK_PROFILE: cmd = sky::CMD_KA_LINK_PROFILE; name = "link profile (air radio)"; break;
            case CAM_WORK_LIST: cmd = sky::CMD_SET_WORK_CHAN_LIST; name = "work channels"; break;
            case CAM_HOP_ON:    cmd = sky::CMD_SET_BB_FREQ;    name = "own hopping on, from kHz"; break;
            case CAM_HOP_OFF:   cmd = sky::CMD_SET_BB_FREQ;    name = "own hopping off, at kHz"; break;
            case CAM_PWR:       cmd = sky::CMD_SET_BB_PWR;      name = "air power mW"; break;
            case CAM_FOCUS:     cmd = sky::CMD_SET_CHN_FOCUS;   name = "focus mode";   break;
            default: continue;
        }
        // kestrel-air's own commands: kept for when a kestrel-air announces
        // itself (note_air_announce sends them then), never to the stock app.
        if ((item.first == CAM_MAX_KBPS || item.first == CAM_MAX_BW) && !air_kestrel_) {
            printf("ar8030: %s = %d kept for a kestrel-air (this air unit %s)\n", name, item.second,
                   air_ver_seen_ ? "is the stock app" : "has not said what it is yet");
            continue;
        }
        // Max Exposure only to an air unit whose info says it takes it
        // (maxexp=1): the info sends it then (u32 us, the default below).
        if (item.first == CAM_MAX_EXP_US && !(air_info_feat_ & kAirFeatMaxExp)) {
            printf("ar8030: %s = %d kept for an air unit that takes it\n", name, item.second);
            continue;
        }
        // Anti-Flicker likewise (antiflicker=1; one byte, with those below).
        if (item.first == CAM_ANTIFLICKER && !(air_info_feat_ & kAirFeatAntiFlicker)) {
            printf("ar8030: %s = %d kept for an air unit that takes it\n", name, item.second);
            continue;
        }
        // Strips likewise (strips=N/M): its info asks again while it differs.
        if (item.first == CAM_STRIPS && air_strips_max_ < 2) continue;
        // Early Strip likewise (earlyfrac=1): only to an air unit whose info
        // says it takes it. The value is per mille, sent as the default u32
        // payload below (the air reads it signed, LE).
        if (item.first == CAM_EARLY_STRIP_FRAC && !air_takes_early_frac_) {
            printf("ar8030: %s = %d kept for an air unit that takes it\n", name, item.second);
            continue;
        }
        // Ring Cap likewise (ringcap=1): only to an air unit whose info
        // says it takes it. The value is ms, sent as the default u32
        // payload below (the air reads it signed, LE); 0 is off, so a
        // saved OFF reaching it is today's behaviour stated, not a change.
        if (item.first == CAM_RING_CAP && !air_takes_ring_cap_) {
            printf("ar8030: %s = %d kept for an air unit that takes it\n", name, item.second);
            continue;
        }
        // Bitrate Share likewise (bitrateshare=1): only to an air
        // unit whose info says it takes it. Permille, sent as the
        // default u32 payload below; 0 is CURRENT, so a saved
        // CURRENT reaching it is today's behaviour stated.
        if (item.first == CAM_BITRATE_SHARE && !air_takes_bitrate_share_) {
            printf("ar8030: %s = %d kept for an air unit that takes it\n", name, item.second);
            continue;
        }
        // Binning Filter likewise (binningfilter=1): only to an air
        // unit whose info says it takes it. One byte, with those below
        // (the air reads its first byte as on/off); a saved OFF
        // reaching it is today's behaviour stated, not a change.
        if (item.first == CAM_BINNING_FILTER && !air_takes_binning_filter_) {
            printf("ar8030: %s = %d kept for an air unit that takes it\n", name, item.second);
            continue;
        }
        // Codec Clock likewise (codecclock=1): u32 payload below, the
        // air reads MHz LE from its first two bytes; a saved DEFAULT
        // reaching it is today's behaviour stated, not a change.
        if (item.first == CAM_CODEC_CLOCK && !air_takes_codec_clock_) {
            printf("ar8030: %s = %d kept for an air unit that takes it\n", name, item.second);
            continue;
        }
        // RDO Skip likewise (rdoskip=1): only to an air unit
        // whose info says it takes it. One byte, with those below
        // (the air reads its first byte as on/off); a saved OFF
        // reaching it is the vendor value stated, not a change.
        if (item.first == CAM_RDO_SKIP && !air_takes_rdo_skip_) {
            printf("ar8030: %s = %d kept for an air unit that takes it\n", name, item.second);
            continue;
        }
        // Strip Shape likewise (stripshape=1): one byte profile;
        // a saved CURRENT reaching it is today's split stated.
        if (item.first == CAM_STRIP_SHAPE && !air_takes_strip_shape_) {
            printf("ar8030: %s = %d kept for an air unit that takes it\n", name, item.second);
            continue;
        }
        // Loop Filter likewise (loopfilter=1): only to an air unit
        // whose info says it takes it. One byte, with those below
        // (the air reads its first byte as on/off); a saved ON
        // reaching it is today's behaviour stated, not a change.
        if (item.first == CAM_LOOP_FILTER && !air_takes_loop_filter_) {
            printf("ar8030: %s = %d kept for an air unit that takes it\n", name, item.second);
            continue;
        }
        // TEMPORARY HTS Poke likewise (htspoke=1, sc231ai only):
        // u32 payload below, the air reads HTS LE from its first
        // two bytes. Only ever queued when the row moves.
        if (item.first == CAM_HTS_POKE && !air_takes_hts_poke_) {
            printf("ar8030: %s = %d kept for an air unit that takes it\n", name, item.second);
            continue;
        }
        // Strip Geom likewise (stripgeom=1): one byte profile; a
        // saved CURRENT reaching it is today's split stated.
        if (item.first == CAM_STRIP_GEOM && !air_takes_strip_geom_) {
            printf("ar8030: %s = %d kept for an air unit that takes it\n", name, item.second);
            continue;
        }
        // Search Prune likewise (searchprune=1): one byte
        // profile; a saved CURRENT reaching it is vendor stated.
        if (item.first == CAM_SEARCH_PRUNE && !air_takes_search_prune_) {
            printf("ar8030: %s = %d kept for an air unit that takes it\n", name, item.second);
            continue;
        }
        // Strip Overlap likewise (stripoverlap=1): one byte
        // profile; a saved 16 reaching it is today stated.
        if (item.first == CAM_STRIP_OVERLAP && !air_takes_strip_overlap_) {
            printf("ar8030: %s = %d kept for an air unit that takes it\n", name, item.second);
            continue;
        }
        // Chroma QP likewise (chromaqp=1): one byte profile; a
        // saved CURRENT reaching it is untouched stated.
        if (item.first == CAM_CHROMA_QP && !air_takes_chroma_qp_) {
            printf("ar8030: %s = %d kept for an air unit that takes it\n", name, item.second);
            continue;
        }
        // Queue Reorder likewise (qreorder=1): one byte profile; a
        // saved OFF reaching it is today stated.
        if (item.first == CAM_QUEUE_REORDER && !air_takes_queue_reorder_) {
            printf("ar8030: %s = %d kept for an air unit that takes it\n", name, item.second);
            continue;
        }
        // Predictive MCS likewise (predict=1).
        if (item.first == CAM_PREDICT && !air_takes_predict_) {
            printf("ar8030: %s = %d kept for an air unit that takes it\n", name, item.second);
            continue;
        }
        // Byte Cap likewise (bytecap=1): one byte profile; a
        // saved OFF reaching it is today stated.
        if (item.first == CAM_BYTE_CAP && !air_takes_byte_cap_) {
            printf("ar8030: %s = %d kept for an air unit that takes it\n", name, item.second);
            continue;
        }
        // Binned 544 likewise (binned544=1): only to an air unit
        // whose info says it takes it. One byte, with those below;
        // a saved OFF reaching it is the scaler path stated.
        if (item.first == CAM_BINNED544 && !air_takes_binned544_) {
            printf("ar8030: %s = %d kept for an air unit that takes it\n", name, item.second);
            continue;
        }
        // TEMPORARY debug540 likewise (debug540=1): two bytes below.
        if (item.first == CAM_DEBUG540 && !air_takes_debug540_) {
            printf("ar8030: %s = %d kept for an air unit that takes it\n", name, item.second);
            continue;
        }
        // Link Profile likewise (retxcap=1): only to an air unit whose
        // info says its radio takes it. One byte, with those below; the
        // saved BALANCED reaching it is today's behaviour stated.
        if (item.first == CAM_LINK_PROFILE && !air_takes_retx_cap_) {
            printf("ar8030: %s = %d kept for an air unit that takes it\n", name, item.second);
            continue;
        }
        // ar_ldy_gnd 0x89060 builds this one as {cmd 0x23, len 1}: a single
        // byte, unlike most camera settings, which are a u32.
        // Payload width differs per command: ar_ldy_gnd 0x88fd8 writes cmd 0x22
        // as two little-endian bytes (len 2), 0x89060 writes standby as one,
        // and most camera settings are u32.
        std::vector<uint8_t> f;
        if (item.first == CAM_WORK_LIST) {
            if (region_q_lists_.empty()) continue;
            list = region_q_lists_.front();
            region_q_lists_.pop_front();
            f = sky_proto.set_work_chan_list(list.data(), list.size());
        } else if (item.first == CAM_HOP_ON || item.first == CAM_HOP_OFF) {
            f = sky_proto.set_bb_freq(item.first == CAM_HOP_ON, (uint8_t)slot, (uint32_t)item.second);
        } else if (item.first == CAM_PWR) {
            uint8_t v[2] = { (uint8_t)(item.second & 0xFF),
                             (uint8_t)((item.second >> 8) & 0xFF) };
            f = sky_proto.build(cmd, v, sizeof(v));
        } else if (item.first == CAM_DEBUG540) {
            // TEMPORARY: {u8 variant, u8 pokes} from the packed value.
            const int p = item.second;
            uint8_t v[2] = { (uint8_t)(p & 7),
                             (uint8_t)(((p >> 3) & 3) | (((p >> 5) & 3) << 2) |
                                       (((p >> 7) & 3) << 4)) };
            f = sky_proto.build(cmd, v, sizeof(v));
        } else if (item.first == CAM_FOCUS) {
            // {u8 chn, u8 enable} - ar_ldy_gnd's own debug line for this
            // command is "GUI_CMD_SET_CHN_FOCUS, chn=%d, en=%d". chn 0 is
            // the FPV stream, the only channel this menu ever controls.
            uint8_t v[2] = { 0, (uint8_t)item.second };
            f = sky_proto.build(cmd, v, sizeof(v));
        } else if (item.first == CAM_STANDBY || item.first == CAM_BW ||
                   item.first == CAM_ANTIFLICKER || item.first == CAM_LINK_PROFILE || item.first == CAM_BINNING_FILTER ||
                   item.first == CAM_RDO_SKIP || item.first == CAM_STRIP_SHAPE ||
                   item.first == CAM_LOOP_FILTER || item.first == CAM_STRIP_GEOM ||
                   item.first == CAM_SEARCH_PRUNE || item.first == CAM_STRIP_OVERLAP ||
                   item.first == CAM_CHROMA_QP || item.first == CAM_QUEUE_REORDER ||
                   item.first == CAM_PREDICT || item.first == CAM_BYTE_CAP ||
                   item.first == CAM_BINNED544) {
            f = sky_proto.build_u8(cmd, (uint8_t)item.second);
        } else {
            f = sky_proto.build_u32(cmd, (uint32_t)item.second);
        }
        int w = bb_socket_write(ctrl_sockfd, f.data(), (uint32_t)f.size(), 500);
        printf("ar8030: set %s = %d (cmd 0x%02X) -> %d\n", name, item.second, cmd, w);
        if (w > 0) {
            echo_record_frame(f, now_ms());
            if (cmd == sky::CMD_KA_BYTE_CAP)
                echo_.note_bc_commanded(item.second, now_ms(), true);
            sky_ack_.field = item.first;
            sky_ack_.value = item.second;
            sky_ack_.cmd = cmd;
            sky_ack_.until_ms = now_ms() + kSkyAckMs;
            sky_ack_.sends = sent_before + 1;
            sky_ack_.epoch = unit_epoch_;
            sky_ack_.list = std::move(list);
            return;                      // the next once this one's ack is in
        }
    }
}

// --ar8030-mode: ask the air unit to switch the FPV channel to a new
// resolution/frame rate. This is GUI_CMD_SET_CHN_RES in the stock app - the
// same 6-byte SET_CHN_RES command its menu sends when you pick a video mode.
void Ar8030Link::apply_video_mode() {
    if (!mode_w || !mode_h || !mode_fps) return;
    if (ctrl_sockfd < 0) return;

    // Not acknowledged: again, a fresh sequence number each time (the air app
    // takes a repeated one for the same frame and ignores it), up to kSkySends
    // in all, as a setting goes. One was lost on the link (bench 2026-11-01:
    // 1080p100 asked, the air unit never saw it, the camera stayed as it was).
    // The air unit acks on receipt, before its pipeline restarts. A rejected
    // one is not sent again.
    int taken = -1;
    for (int send = 1; send <= kSkySends && taken < 0; send++) {
        std::vector<uint8_t> f = sky_proto.set_chn_res((uint8_t)mode_chn,
                                                       (uint16_t)mode_w,
                                                       (uint16_t)mode_h,
                                                       (uint8_t)mode_fps);
        int w = bb_socket_write(ctrl_sockfd, f.data(), (uint32_t)f.size(), 500);
        printf("ar8030: SET_CHN_RES ch%d %dx%d@%d seq=0x%02X -> %d%s\n",
               mode_chn, mode_w, mode_h, mode_fps, f[3], w, send > 1 ? " (sent again)" : "");
        if (w <= 0) break;
        taken = read_sky_ack(sky::CMD_SET_CHN_RES, 1000);
    }
    if (taken < 0) printf("ar8030: SET_CHN_RES not acknowledged after %d sends - given up\n", kSkySends);
    if (taken > 0 && mode_chn == 0) {
        // Accepted: remember it so the next handshake asks for the same mode.
        sky_cfg.ch0_w   = (uint16_t)mode_w;
        sky_cfg.ch0_h   = (uint16_t)mode_h;
        sky_cfg.ch0_fps = (uint8_t)mode_fps;
        save_sky_config();
    }
}

// cmd 0x04, the air unit's version message. pl[0] is the cmd byte. It is only sent
// in some states of the air app, so a slice header with the tag (below) counts first.
void Ar8030Link::note_air_version(const uint8_t *pl, size_t n) {
    if (n < 8) return;
    const bool ka = pl[1] == 'K' && pl[2] == 'A';
    if (n >= 15) {
        // Bytes 9, 11, 13: the stock firmware's APP_VERSION; 5: the board-ID
        // version (kestrel-air sends them as stock does).
        {
            std::lock_guard<bus::PiMutex> g(air_info_mtx_);
            air_info_.version = true;
            air_info_.kestrel = ka;
            air_info_.stock[0] = pl[9] | (pl[10] << 8);
            air_info_.stock[1] = pl[11] | (pl[12] << 8);
            air_info_.stock[2] = pl[13] | (pl[14] << 8);
            air_info_.hw = pl[5];
            air_info_.chipid = ka ? 0 : (uint32_t)(pl[1] | (pl[2] << 8) | (pl[3] << 16) | ((uint32_t)pl[4] << 24));
        }
        publish_air_info();
    }
    if (!ka && air_hdr_tag_) return;
    note_air_announce(ka, ka ? pl[3] : 0, ka ? pl[4] : 0);
}

// 0x51, kestrel-air's frame (protocol/kestrel_air.h KA_MSG_FRAME): u8
// generation, u32 the frame (us x 256), u32 where its video part ends on the
// radio clock (us x 256), u8 radio frames a picture under the frame lock: the
// frame clock counts our radio's edges from it.
void Ar8030Link::note_air_frame(const uint8_t *pl, size_t n) {
    if (n < 10) return;
    uint32_t tq, pq;
    memcpy(&tq, pl + 2, 4);
    memcpy(&pq, pl + 6, 4);
    if (tq < 1000 * 256 || tq > 20000 * 256 || pq >= tq) return;
    frame_clock_.set_air_frame(tq / 256.0, pq / 256.0, pl[1], n >= 11 ? pl[10] : 0);
    bool changed;
    {
        std::lock_guard<bus::PiMutex> g(air_info_mtx_);   // once a second
        changed = !(air_info_.said & kAirSaidFrameClock);
        air_info_.said |= kAirSaidFrameClock;
    }
    if (changed) publish_air_info();
}

// 0x50, kestrel-air's info message: "key=value" lines (protocol/kestrel_air.h
// there, KA_MSG_INFO). pl[0] is the cmd byte. Logged when it changes.
void Ar8030Link::note_air_info(const uint8_t *pl, size_t n) {
    std::vector<std::pair<std::string, std::string>> kv;
    std::string text((const char *)pl + 1, n > 0 ? n - 1 : 0), line;
    for (size_t a = 0; a < text.size();) {
        size_t e = text.find('\n', a);
        if (e == std::string::npos) e = text.size();
        line = text.substr(a, e - a);
        a = e + 1;
        const size_t eq = line.find('=');
        if (eq == std::string::npos || eq == 0) continue;
        std::string v = line.substr(eq + 1);
        for (char &c : v) if ((unsigned char)c < 0x20 || (unsigned char)c > 0x7e) c = '?';
        kv.emplace_back(line.substr(0, eq), v);
    }
    // Its board type (stock's: 482 Lite, 472 Lite+), which says what it is too.
    for (const auto &e : kv)
        if (e.first == "board") {
            const long b = strtol(e.second.c_str(), nullptr, 10);
            note_air_prj(b == 472 ? AR_AIR_LITE_PLUS : b == 482 ? AR_AIR_LITE : 0, "info");
        } else if (e.first == "model" && e.second == "BETAFPV P1 Air") {
            note_air_prj(AR_AIR_P1, "info");   // its board type is 0: no stock number
        }
    // The modes it runs, where its info lists them (modes=, the P1 Air): the
    // Video Mode row offers only those, and a stored one it lacks is asked
    // again as one of them (check_air_modes, below).
    bool modes_changed = false;
    {
        bool said = false;
        std::string list;
        for (const auto &e : kv)
            if (e.first == "modes") { said = true; list = e.second; }
        const uint32_t modes = said ? sky::modes_of(list) : 0;
        if (said != air_modes_said_ || modes != air_modes_) {
            air_modes_said_ = said;
            air_modes_ = modes;
            modes_changed = true;
            model_.update_unit([&](air::UnitState &a) { a.modes_said = said; a.video_modes = modes; });
            printf("ar8030: the air unit's video modes: %s\n",
                   said ? list.c_str() : "those its features give");
        }
    }
    // The modes it says it has beyond its header's bits (864p144): the Video
    // Mode row offers them, and a stored one it lacks goes back to the default.
    {
        static_assert(kAirFeatStrips == air::kFeatStrips, "the canopy menu lists Strips by this bit");
        uint16_t xf = 0;
        for (const auto &e : kv) {
            if (e.first == "864p144" && e.second == "1") xf |= kAirFeat864p144;
            if (e.first == "720p90" && e.second == "1") xf |= kAirFeat720p90;
            if (e.first == "pwr400" && e.second == "1") xf |= kAirFeatPwr400;
            if (e.first == "maxexp" && e.second == "1") xf |= kAirFeatMaxExp;
            if (e.first == "antiflicker" && e.second == "1") xf |= kAirFeatAntiFlicker;
            int sn = 0, sm = 0;
            if (e.first == "strips" && sscanf(e.second.c_str(), "%d/%d", &sn, &sm) == 2 && sm > 1 &&
                strips_supported())
                xf |= kAirFeatStrips;
        }
        const bool first = !air_info_seen_;
        air_info_seen_ = true;
        if (first || xf != air_info_feat_) {
            const bool pwr = (xf ^ air_info_feat_) & kAirFeatPwr400;
            const bool new_maxexp = (xf & kAirFeatMaxExp) && (first || !(air_info_feat_ & kAirFeatMaxExp));
            const bool new_antiflicker = (xf & kAirFeatAntiFlicker) &&
                                         (first || !(air_info_feat_ & kAirFeatAntiFlicker));
            air_info_feat_ = xf;
            const uint16_t f = air_kestrel_ ? (uint16_t)(air_feat_ | xf) : 0;
            model_.update_unit([&](air::UnitState &a) { a.features = f; });
            check_air_modes();
            if (pwr) refit_air_power();   // 400 mW chosen: held to 316 until it says it takes it
            // Max Exposure: once a link, when its info first says it takes it
            // (it keeps the launcher's until then).
            if (new_maxexp) request_setting(CAM_MAX_EXP_US, max_exp_us.load());
            // Anti-Flicker likewise.
            if (new_antiflicker) request_setting(CAM_ANTIFLICKER, antiflicker_hz.load());
        } else if (modes_changed) {
            check_air_modes();
        }
    }
    // Early Strip (earlyfrac=1): no free bit is left in the 16-bit info
    // space (0x01..0x8000 are all taken), so it is a bool of its own, not a
    // feature bit. The saved value is sent when its info first says it
    // takes it; the menu row is gated on it (UnitState.early_frac).
    {
        bool ef = false;
        for (const auto &e : kv)
            if (e.first == "earlyfrac" && e.second == "1") ef = true;
        if (ef != air_takes_early_frac_) {
            air_takes_early_frac_ = ef;
            model_.update_unit([&](air::UnitState &a) { a.early_frac = ef; });
            if (ef) request_setting(CAM_EARLY_STRIP_FRAC, early_strip_frac.load());
        }
    }
    // Ring Cap (ringcap=1): likewise a bool of its own. The saved value
    // (OFF by default) is sent when its info first says it takes it, so a
    // relink restores it without the menu being touched; the menu row is
    // gated on it (UnitState.ring_cap).
    {
        bool rc = false;
        for (const auto &e : kv)
            if (e.first == "ringcap" && e.second == "1") rc = true;
        if (rc != air_takes_ring_cap_) {
            air_takes_ring_cap_ = rc;
            model_.update_unit([&](air::UnitState &a) { a.ring_cap = rc; });
            if (rc) request_setting(CAM_RING_CAP, ring_cap_ms.load());
        }
    }
    // Bitrate Share (bitrateshare=1): likewise a bool of its own.
    // The saved value (CURRENT by default) is sent when its info
    // first says it takes it; the menu row is gated on it
    // (UnitState.bitrate_share).
    {
        bool bs = false;
        for (const auto &e : kv)
            if (e.first == "bitrateshare" && e.second == "1") bs = true;
        if (bs != air_takes_bitrate_share_) {
            air_takes_bitrate_share_ = bs;
            model_.update_unit([&](air::UnitState &a) { a.bitrate_share = bs; });
            if (bs) request_setting(CAM_BITRATE_SHARE, bitrate_share.load());
        }
    }
    // Binning Filter (binningfilter=1): likewise a bool of its own.
    // The saved value (OFF by default) is sent when its info first
    // says it takes it, so a relink restores it without the menu being
    // touched; the menu row is gated on it (UnitState.binning_filter).
    {
        bool bf = false;
        for (const auto &e : kv)
            if (e.first == "binningfilter" && e.second == "1") bf = true;
        if (bf != air_takes_binning_filter_) {
            air_takes_binning_filter_ = bf;
            model_.update_unit([&](air::UnitState &a) { a.binning_filter = bf; });
            if (bf) request_setting(CAM_BINNING_FILTER, binning_filter.load());
        }
    }
    // Codec Clock (codecclock=1): likewise a bool of its own. The
    // saved value (DEFAULT by default) is sent when its info first
    // says it takes it; the menu row is gated on it
    // (UnitState.codec_clock).
    {
        bool cc = false;
        for (const auto &e : kv)
            if (e.first == "codecclock" && e.second == "1") cc = true;
        if (cc != air_takes_codec_clock_) {
            air_takes_codec_clock_ = cc;
            model_.update_unit([&](air::UnitState &a) { a.codec_clock = cc; });
            if (cc) request_setting(CAM_CODEC_CLOCK, codec_clock_air.load());
        }
    }
    // RDO Skip (rdoskip=1): likewise a bool of its own. The saved
    // value (OFF by default) is sent when its info first says it
    // takes it, so a relink restores it without the menu being
    // touched; the menu row is gated on it (UnitState.rdo_skip).
    {
        bool rs = false;
        for (const auto &e : kv)
            if (e.first == "rdoskip" && e.second == "1") rs = true;
        if (rs != air_takes_rdo_skip_) {
            air_takes_rdo_skip_ = rs;
            model_.update_unit([&](air::UnitState &a) { a.rdo_skip = rs; });
            if (rs) request_setting(CAM_RDO_SKIP, rdo_skip.load());
        }
    }
    // Strip Shape (stripshape=1): likewise a bool of its own. The
    // saved value (CURRENT by default) is sent when its info first
    // says it takes it; the menu row is gated on it
    // (UnitState.strip_shape).
    {
        bool ss = false;
        for (const auto &e : kv)
            if (e.first == "stripshape" && e.second == "1") ss = true;
        if (ss != air_takes_strip_shape_) {
            air_takes_strip_shape_ = ss;
            model_.update_unit([&](air::UnitState &a) { a.strip_shape = ss; });
            if (ss) request_setting(CAM_STRIP_SHAPE, strip_shape.load());
        }
    }
    // Loop Filter (loopfilter=1): likewise a bool of its own. The
    // saved value (ON by default) is sent when its info first says
    // it takes it, so a relink restores it without the menu being
    // touched; the menu row is gated on it (UnitState.loop_filter).
    {
        bool lf = false;
        for (const auto &e : kv)
            if (e.first == "loopfilter" && e.second == "1") lf = true;
        if (lf != air_takes_loop_filter_) {
            air_takes_loop_filter_ = lf;
            model_.update_unit([&](air::UnitState &a) { a.loop_filter = lf; });
            if (lf) request_setting(CAM_LOOP_FILTER, loop_filter.load());
        }
    }
    // TEMPORARY HTS Poke (htspoke=1, sc231ai only): likewise a
    // bool of its own, but NOTHING is sent from here - session-only
    // bench poke, 2240 at every start, sent only when the row
    // moves. The menu row is gated on it (UnitState.hts_poke).
    {
        bool hp = false;
        for (const auto &e : kv)
            if (e.first == "htspoke" && e.second == "1") hp = true;
        if (hp != air_takes_hts_poke_) {
            air_takes_hts_poke_ = hp;
            model_.update_unit([&](air::UnitState &a) { a.hts_poke = hp; });
        }
    }
    // Strip Geom (stripgeom=1): likewise a bool of its own. The
    // saved value (CURRENT by default) is sent when its info
    // first says it takes it, so a relink restores it without the
    // menu being touched; the menu row is gated on it
    // (UnitState.strip_geom).
    {
        bool sg = false;
        for (const auto &e : kv)
            if (e.first == "stripgeom" && e.second == "1") sg = true;
        if (sg != air_takes_strip_geom_) {
            air_takes_strip_geom_ = sg;
            model_.update_unit([&](air::UnitState &a) { a.strip_geom = sg; });
            if (sg) request_setting(CAM_STRIP_GEOM, strip_geom.load());
        }
    }
    // Search Prune (searchprune=1): likewise a bool of its own.
    // The saved value (CURRENT by default) is sent when its info
    // first says it takes it; the menu row is gated on it
    // (UnitState.search_prune).
    {
        bool sp = false;
        for (const auto &e : kv)
            if (e.first == "searchprune" && e.second == "1") sp = true;
        if (sp != air_takes_search_prune_) {
            air_takes_search_prune_ = sp;
            model_.update_unit([&](air::UnitState &a) { a.search_prune = sp; });
            if (sp) request_setting(CAM_SEARCH_PRUNE, search_prune.load());
        }
    }
    // Strip Overlap (stripoverlap=1): likewise a bool of its own.
    // The saved value (16 by default) is sent when its info
    // first says it takes it; the menu row is gated on it
    // (UnitState.strip_overlap).
    {
        bool so = false;
        for (const auto &e : kv)
            if (e.first == "stripoverlap" && e.second == "1") so = true;
        if (so != air_takes_strip_overlap_) {
            air_takes_strip_overlap_ = so;
            model_.update_unit([&](air::UnitState &a) { a.strip_overlap = so; });
            if (so) request_setting(CAM_STRIP_OVERLAP, strip_overlap.load());
        }
    }
    // Chroma QP (chromaqp=1): likewise a bool of its own. The
    // saved value (CURRENT by default) is sent when its info
    // first says it takes it; the menu row is gated on it
    // (UnitState.chroma_qp).
    {
        bool cq = false;
        for (const auto &e : kv)
            if (e.first == "chromaqp" && e.second == "1") cq = true;
        if (cq != air_takes_chroma_qp_) {
            air_takes_chroma_qp_ = cq;
            model_.update_unit([&](air::UnitState &a) { a.chroma_qp = cq; });
            if (cq) request_setting(CAM_CHROMA_QP, chroma_qp.load());
        }
    }
    // Queue Reorder (qreorder=1): likewise a bool of its own. The
    // saved value (OFF by default) is sent when its info first says
    // it takes it; the menu row is gated on it
    // (UnitState.queue_reorder).
    {
        bool qr = false;
        for (const auto &e : kv)
            if (e.first == "qreorder" && e.second == "1") qr = true;
        if (qr != air_takes_queue_reorder_) {
            air_takes_queue_reorder_ = qr;
            model_.update_unit([&](air::UnitState &a) { a.queue_reorder = qr; });
            if (qr) request_setting(CAM_QUEUE_REORDER, queue_reorder.load());
        }
    }
    // Predictive MCS (predict=1): likewise (UnitState.predict_mcs).
    {
        bool pr = false;
        for (const auto &e : kv)
            if (e.first == "predict" && e.second == "1") pr = true;
        if (pr != air_takes_predict_) {
            air_takes_predict_ = pr;
            model_.update_unit([&](air::UnitState &a) { a.predict_mcs = pr; });
            if (pr) request_setting(CAM_PREDICT, predict_mcs.load());
        }
    }
    // Byte Cap (bytecap=1): likewise (UnitState.byte_cap).
    {
        bool bc = false;
        for (const auto &e : kv)
            if (e.first == "bytecap" && e.second == "1") bc = true;
        if (bc != air_takes_byte_cap_) {
            air_takes_byte_cap_ = bc;
            model_.update_unit([&](air::UnitState &a) { a.byte_cap = bc; });
            if (bc) request_setting(CAM_BYTE_CAP, byte_cap.load());
        }
    }
    // Applied-state echo (echo=1): likewise a bool of its own,
    // like bytecap. No menu row: Debug Info commands the enable
    // through echo_housekeeping. Judged on the first info, not
    // only on change, so incapable air is known (loud once per
    // link-up while Debug is on) and never sent 0x5f.
    {
        bool ec = false;
        for (const auto &e : kv)
            if (e.first == "echo" && e.second == "1") ec = true;
        if (!air_echo_cap_known_ || ec != air_takes_echo_) {
            air_echo_cap_known_ = true;
            air_takes_echo_ = ec;
            echo_print_events(echo_.set_capability(true, ec, now_ms()));
            if (!ec) echo_enabled_sent_ = false;
        }
    }
    // Air log stream (logstream=1): likewise a bool of its own.
    // No menu row: Debug Info commands it through the gate
    // (air_log_housekeeping). An info without it is an old
    // kestrel-air - incapable, said loud once per run, and the
    // 0x42 command is never sent to it. Judged on the first
    // info, not only on change, or old air would stay Unknown.
    {
        bool ls = false;
        for (const auto &e : kv)
            if (e.first == "logstream" && e.second == "1") ls = true;
        if (!air_log_cap_known_ || ls != air_takes_log_stream_) {
            air_log_cap_known_ = true;
            air_takes_log_stream_ = ls;
            air_log_gate_.set_capability(
                ls ? air_log::Gate::Cap::Capable
                   : air_log::Gate::Cap::Incapable, true);
        }
    }
    // Binned 544 (binned544=1): likewise a bool of its own. The saved
    // value (OFF by default) is sent when its info first says it
    // takes it; the menu row is gated on it (UnitState.binned544).
    {
        bool b5 = false;
        for (const auto &e : kv)
            if (e.first == "binned544" && e.second == "1") b5 = true;
        if (b5 != air_takes_binned544_) {
            air_takes_binned544_ = b5;
            model_.update_unit([&](air::UnitState &a) { a.binned544 = b5; });
            if (b5) request_setting(CAM_BINNED544, binned544.load());
        }
    }
    // TEMPORARY debug540 (debug540=1): as Binned 544 above.
    {
        bool d5 = false;
        for (const auto &e : kv)
            if (e.first == "debug540" && e.second == "1") d5 = true;
        if (d5 != air_takes_debug540_) {
            air_takes_debug540_ = d5;
            model_.update_unit([&](air::UnitState &a) { a.debug540 = d5; });
            if (d5) request_setting(CAM_DEBUG540, debug540.load());
        }
    }
    // Link Fallback (linkfallback=1; pre-rename race=1 also accepted):
    // likewise a bool of its own. On first sight the current rung is
    // parked for the radio thread and the caps re-sent, so a
    // relink/air restart actuates without the menu.
    {
        bool rc = false;
        for (const auto &e : kv)
            if (link_fallback::capability_advertised(e.first, e.second)) rc = true;
        if (rc != air_takes_link_fallback_) {
            air_takes_link_fallback_ = rc;
            model_.update_unit([&](air::UnitState &a) { a.link_fallback = rc; });
            if (rc && link_fallback_mode_.load() != 0 && link_fallback_rung_.load() >= 0) {
                link_fallback_send_ = link_fallback_rung_.load();
                caps_now(true);
            }
            if (!rc) { link_fallback_width_cap_ = false; caps_now(true); }
        }
    }
    // Link Profile for the air radio (retxcap=1): likewise a bool of its
    // own. The saved selection is sent when its info first says it takes
    // it, so a relink restores it without the menu being touched. No menu
    // row of its own: RADIO > Link Profile is the one selection, applied
    // at both ends.
    {
        bool rc = false;
        for (const auto &e : kv)
            if (e.first == "retxcap" && e.second == "1") rc = true;
        if (rc != air_takes_retx_cap_) {
            air_takes_retx_cap_ = rc;
            if (rc) request_setting(CAM_LINK_PROFILE, air_link_profile());
        }
    }
    // The camera settings it applies, where it lists them (cam_ctrl=: the P1
    // fewer than all, the Lites all with Lock current; cam= from an older
    // kestrel-air): the VIDEO tab greys the rest.
    {
        uint16_t cam = air::kCamAll;
        for (const auto &e : kv)
            if (e.first == "cam_ctrl" || e.first == "cam") cam = air::cam_settings_of(e.second);
        if (cam != air_cam_) {
            air_cam_ = cam;
            model_.update_unit([&](air::UnitState &a) { a.cam_settings = cam; });
            printf("ar8030: the air unit's camera settings: %s\n",
                   cam == air::kCamAll ? "all" : "only those its info lists");
        }
    }
    // Strips (strips=N/M): asked for as many as the setting wants, and again
    // while the air unit says otherwise - after its kestrel-air started
    // again, or a link that dropped (it goes back to whole pictures then).
    // run=: new at each kestrel-air start, which then has lost what it was
    // sent once a link (Max Exposure, Anti-Flicker). Neither shown nor logged.
    for (auto it = kv.begin(); it != kv.end();) {
        if (it->first == "strips") {
            int now = 0, max = 0;
            if (sscanf(it->second.c_str(), "%d/%d", &now, &max) == 2) {
                air_strips_now_ = now; air_strips_max_ = max;
                save_unit_record();
            }
        } else if (it->first == "run") {
            if (!air_run_.empty() && it->second != air_run_) {
                printf("ar8030: the air unit's kestrel-air started again - its settings sent again\n");
                air_log_gate_.air_run_changed();  // log stream re-enabled, loud flags re-armed
                // Echo enable was the restarted air's RAM state too:
                // housekeeping sends it again (capability permitting).
                echo_enabled_sent_ = false;
                echo_.set_enabled(false, now_ms());
                model_.update_unit([](air::UnitState &a) { ++a.restart_n; });
                if (air_info_feat_ & kAirFeatMaxExp) request_setting(CAM_MAX_EXP_US, max_exp_us.load());
                if (air_takes_early_frac_) request_setting(CAM_EARLY_STRIP_FRAC, early_strip_frac.load());
                if (air_info_feat_ & kAirFeatAntiFlicker) request_setting(CAM_ANTIFLICKER, antiflicker_hz.load());
                if (air_takes_ring_cap_) request_setting(CAM_RING_CAP, ring_cap_ms.load());
                if (air_takes_bitrate_share_) request_setting(CAM_BITRATE_SHARE, bitrate_share.load());
                if (air_takes_binning_filter_) request_setting(CAM_BINNING_FILTER, binning_filter.load());
                if (air_takes_codec_clock_) request_setting(CAM_CODEC_CLOCK, codec_clock_air.load());
                if (air_takes_rdo_skip_) request_setting(CAM_RDO_SKIP, rdo_skip.load());
                if (air_takes_strip_shape_) request_setting(CAM_STRIP_SHAPE, strip_shape.load());
                if (air_takes_loop_filter_) request_setting(CAM_LOOP_FILTER, loop_filter.load());
                if (air_takes_strip_geom_) request_setting(CAM_STRIP_GEOM, strip_geom.load());
                if (air_takes_search_prune_) request_setting(CAM_SEARCH_PRUNE, search_prune.load());
                if (air_takes_strip_overlap_) request_setting(CAM_STRIP_OVERLAP, strip_overlap.load());
                if (air_takes_chroma_qp_) request_setting(CAM_CHROMA_QP, chroma_qp.load());
                if (air_takes_queue_reorder_) request_setting(CAM_QUEUE_REORDER, queue_reorder.load());
                if (air_takes_predict_) request_setting(CAM_PREDICT, predict_mcs.load());
                if (air_takes_byte_cap_) request_setting(CAM_BYTE_CAP, byte_cap.load());
                // TEMPORARY HTS Poke is NOT resent: the restarted
                // air runs 2240, so the row resets to match.
                if (hts_poke.load() != 2240)
                    printf("ar8030: air restarted, HTS poke back to 2240 (not resent)\n");
                hts_poke = 2240;
                if (air_takes_binned544_) request_setting(CAM_BINNED544, binned544.load());
                if (air_takes_debug540_) request_setting(CAM_DEBUG540, debug540.load());  // TEMPORARY
                if (air_takes_retx_cap_) request_setting(CAM_LINK_PROFILE, air_link_profile());
                if (max_kbps > 0) request_setting(CAM_MAX_KBPS, max_kbps);
                request_setting(CAM_MAX_BW, link_fallback_eff_max_bw() == 0 ? 40 : link_fallback_eff_max_bw());
                if (air_takes_link_fallback_ && link_fallback_mode_.load() != 0 && link_fallback_rung_.load() >= 0)
                    link_fallback_send_ = link_fallback_rung_.load();
            }
            air_run_ = it->second;
        } else { ++it; continue; }
        it = kv.erase(it);
    }
    if (air_strips_max_ > 1 && air_strips_now_ != strips_wanted() && now_ms() - strips_asked_ms_ >= 2000) {
        strips_asked_ms_ = now_ms();
        request_setting(CAM_STRIPS, strips_wanted());
    }
    // The sensor's readout and exposure: ours, they change as it runs, so not
    // part of what is logged or shown.
    for (auto it = kv.begin(); it != kv.end();) {
        const long r = strtol(it->second.c_str(), nullptr, 10);
        if (it->first == "readout") air_readout_us_ = r >= 1000 && r <= 40000 ? (uint32_t)r : 0;
        else if (it->first == "exposure") air_exposure_us_ = r > 0 && r <= 200000 ? (uint32_t)r : 0;
        else { ++it; continue; }
        it = kv.erase(it);
    }
    // As the INFO tab shows it: as many lines as fit, cut to their slots.
    AirInfo got;
    for (const auto &e : kv) {
        if (got.kv_n == AirInfo::kMaxKv) break;
        AirInfo::Kv &o = got.kv[got.kv_n++];
        snprintf(o.key, sizeof(o.key), "%s", e.first.c_str());
        snprintf(o.value, sizeof(o.value), "%s", e.second.c_str());
    }
    bool same;
    {
        std::lock_guard<bus::PiMutex> g(air_info_mtx_);
        // For the INFO tab's capabilities: 864p144 as the info says it now; a
        // readout said once in this link stays said (a new mode's comes late).
        air_info_.said = (uint16_t)((air_info_.said & ~kAirInfoFeats) | air_info_feat_ |
                                    (air_readout_us_ ? kAirSaidSensorTiming : 0));
        same = got.kv_n == air_info_.kv_n;
        for (int i = 0; same && i < got.kv_n; i++)
            same = strcmp(got.kv[i].key, air_info_.kv[i].key) == 0 && strcmp(got.kv[i].value, air_info_.kv[i].value) == 0;
        if (!same) {
            air_info_.kv_n = got.kv_n;
            memcpy(air_info_.kv, got.kv, sizeof(got.kv));
        }
    }
    publish_air_info();
    if (same) return;
    printf("ar8030: air unit info:");
    for (const auto &e : kv) printf(" %s=%s", e.first.c_str(), e.second.c_str());
    printf("\n");
}

// What the air unit is (its project number: 4 Lite, 7 Lite+), from its camera
// settings (TLV 0x11, stock's way) or kestrel-air's info (its board type):
// the power levels it is offered, and the chosen power fitted to them.
// kestrel-air sends its settings only after the link-up handshake reaches it,
// which a kestrel-air started after that never had - the goggle then took a
// Lite+ for a Lite and capped it at 100mW AUTO (2026-10-12): the info, every
// 2 s, says it anyway.
void Ar8030Link::note_air_prj(int prj, const char *from) {
    if (prj <= 0 || prj == air_prj.load()) return;
    air_prj.store(prj);
    save_unit_record();
    ar_pwr_offer o = ar_pwr_offered(prj, air_pwr_fine());
    printf("ar8030: air unit is an %s (prj %d, from its %s): power up to %s\n", ar_air_name(prj), prj, from,
           kArPwrLevels[ar_pwr_index(o.mw[o.n - 1])].label);
    refit_air_power();
}

// The chosen power fitted to the levels this air unit has: when it has said what it
// is, and again when it says it takes kestrel-air's own (a 316mW AUTO chosen on a
// Lite+ is 500mW AUTO until then). The menu's rows re-read it from levels_n.
void Ar8030Link::refit_air_power() {
    const int prj = air_prj.load();
    if (prj <= 0) return;
    const int fine = air_pwr_fine();
    int fit = ar_pwr_fit(prj, tx_power_want_mw, fine);
    if (fit != tx_power_mw) {
        printf("ar8030: power for it: %s (chosen %s, was %s)\n", kArPwrLevels[ar_pwr_index(fit)].label,
               kArPwrLevels[ar_pwr_index(tx_power_want_mw)].label, kArPwrLevels[ar_pwr_index(tx_power_mw)].label);
        request_rf(RF_TX_POWER_FIT, fit);
    }
    model_.update_air_radio([&](air::RadioState& r) { r.prj = prj; r.fine = fine; r.levels_n++; });
}

// What the unit on this link has said of itself, kept under its name for the next
// handshake: only once the radio has said which unit it is, on this link. Heard
// before that (the connect's handshake, the key still a guess) it is kept when
// identify_peer() has read it.
void Ar8030Link::save_unit_record() {
    if (!unit_read() || sky_cfg_key.empty() || unit_key(linked_peer_.load()) != sky_cfg_key) return;
    int still = -1;                      // asked once, where anything would change
    auto keep = [&](const auto& s, int v) {
        if (settings_.get(s) == v) return;
        if (still < 0) still = key_still_on("WHAT IT RUNS", From::Unit);
        if (still) settings_.set(s, v);
    };
    if (air_ver_seen_) keep(radio::setting::air_features(sky_cfg_key), air_kestrel_ ? 0x100 | air_feat_ : 0);
    if (air_strips_max_ > 0) keep(radio::setting::air_strips(sky_cfg_key), air_strips_max_.load());
    if (air_prj.load() > 0) keep(radio::setting::air_prj(sky_cfg_key), air_prj.load());
}

void Ar8030Link::say_not_kept() {
    printf("ar8030: NOT KEPT - the radio does not name the unit on the link, so there is no unit to keep it for\n");
}

void Ar8030Link::note_air_announce(bool ka, uint8_t proto, uint8_t feat) {
    if (!unit_read()) return;    // another's, for all that is known: it says so again
    {
        std::lock_guard<bus::PiMutex> g(air_info_mtx_);
        air_info_.kestrel = ka;
        air_info_.proto = ka ? proto : 0;
        air_info_.feat = ka ? feat : 0;
    }
    publish_air_info();
    if (air_ver_seen_ && ka == air_kestrel_ && proto == air_proto_ && feat == air_feat_) return;
    air_ver_seen_ = true;
    air_kestrel_ = ka;
    air_proto_ = proto;
    air_feat_ = feat;
    refit_air_power();   // its power levels: the ones kestrel-air has, once it says so
    region_due = true;   // a new link: AUTO's list again (its pick was the handshake's)
    // What this air unit runs, for the next handshake (send_air_handshake).
    save_unit_record();
    const bool in_handshake = ka && ka_hs_feat_ == (int)feat;
    ka_hs_feat_ = -1;
    model_.update_unit([&](air::UnitState &a) {
        a.max_bw = ka && (feat & kAirFeatMaxBw);
        a.features = ka ? (uint16_t)(feat | air_info_feat_) : 0;
        a.stock = !ka;
    });
    // The mode pushed at link-up, if this air unit does not have it (864p120
    // kept from before a downgrade, or a stock air app): back to the default.
    check_air_modes();
    lat_enc_.clear(); lat_queue_.clear(); lat_write_.clear();
    lat_depth_max_ = 0;
    if (ka) {
        if (hs_busy_ && !sky_cfg_key.empty()) hs_ka_known_ = true;   // said on this link, by the unit that is on it
        if (hs_busy_ && hs_strips_n_ > 1 && hs_unit_still_on()) {
            hs_ask_strips(hs_strips_n_, "again, now that it listens");
            hs_strips_n_ = 0;
        }
        printf("ar8030: the air unit is kestrel-air, protocol %u, features:%s%s%s%s%s%s%s\n", proto,
               (feat & kAirFeatLatInfo) ? " air-side-times" : "",
               (feat & kAirFeatIntraRefresh) ? " intra-refresh" : "",
               (feat & kAirFeatCamImu) ? " cam-imu" : "",
               (feat & kAirFeatFcImu) ? " fc-imu" : "",
               (feat & kAirFeatApClock) ? " us-radio-clock" : "",
               (feat & kAirFeatMaxBw) ? " max-bandwidth" : "",
               (feat & kAirFeat864p120) ? " 864p120" : "");
        if (feat & kAirFeatPwrLvl) printf("ar8030: the air unit takes 150, 200 and 316 mW and their AUTO\n");
        // Its own settings, which it keeps in RAM only: sent once it has said
        // it is kestrel-air, at every link-up (the announcement comes again),
        // whichever of the two units was powered first. The bandwidth cap
        // too when 40: an air unit that kept a 20 must hear it is lifted -
        // but only to one that widens the link at all (the feature).
        // Already in this link's handshake (a known kestrel-air): not again.
        if (in_handshake) {
            printf("ar8030: its own settings went in the handshake\n");
        } else {
            if (max_kbps > 0) request_setting(CAM_MAX_KBPS, max_kbps);
            if (feat & kAirFeatMaxBw) request_setting(CAM_MAX_BW, link_fallback_eff_max_bw() == 0 ? 40 : link_fallback_eff_max_bw());
            // Off too: an air unit that kept running since an on is still logging.
        }
    } else {
        // Stock air has no log stream and no run=: incapable,
        // said loud once per link while Debug is on, never sent 0x42.
        air_log_cap_known_ = true;
        air_takes_log_stream_ = false;
        air_log_gate_.set_capability(air_log::Gate::Cap::Incapable, false);
        // Stock air has no echo either: incapable, never sent 0x5f.
        air_echo_cap_known_ = true;
        air_takes_echo_ = false;
        echo_enabled_sent_ = false;
        echo_print_events(echo_.set_capability(true, false, now_ms()));
        printf("ar8030: the air unit is the stock air app (no kestrel-air announcement in its "
               "version message): latency timed from its packet stamps (whole ms), the "
               "standard radio frame, no Max Bandwidth / Max Bitrate (kestrel-air only)\n");
    }
}

// Open8030 here: the menu's caps on the link. On the stats thread: each try
// is up to a second of SET 22 and two half-second requests, retried every 2 s
// for as long as the radio does not take them - on the video thread (it was in
// bw_poll) a radio that stopped answering held the pictures that long.
void Ar8030Link::send_caps() {
    // The menu's caps (RADIO > Max Bandwidth, Max MCS) on the
    // link - the widest it may go (SET 22, what our radio asks the air's for;
    // live, no restart) and the highest MCS our receive policy may use
    // (request 0x0c5a0036). Our radio keeps both until changed; sent again at
    // every link-up all the same. Every 2 s until all are taken (SET 22 waits
    // for the link); -95 (a radio without the request) counts as taken.
    // Steady off / Auto Bandwidth off: nothing sent at link-up, the radio
    // runs on its own config (the P1 config ships bw_auto off, VRX Pro's on --
    // off here must not turn VRX Pro's off); chosen from the menu, sent once
    // to lift what was set before. The MCS cap and the width go at every
    // link-up, AUTO too.
    // Bandwidth AUTO is the widest, 40 MHz, as choosing it from the menu has
    // always sent. A radio with automatic width on picks below that cap from
    // the signal; one without (the P1 grounds, the Ascent VRX) starts every
    // link at 5 MHz and widens only when told, so with nothing sent at link-up
    // AUTO left it there - a few Mbit/s until the row was chosen again, and
    // again after the next start.
    bb_dev_handle_t *dev = (bb_dev_handle_t *)bb_dev;
    const uint64_t t = now_ms();
    const unsigned req = caps_req_.load();   // before the caps are read: one changed after it goes again
    if (dev && radio_fw == 1 && (req >> 1) != caps_sent_ && link_state_.load() == 2 && arlink_request) {
        static uint64_t tried = 0;
        if (t - tried >= 2000) {
            tried = t;
            const bool live = (req & 1) != 0;
            const int mhz = link_fallback_eff_max_bw();
            int rc_bw = 1, rc_mcs = 1, rc_st = 1, rc_lp = 1, rc_bwa = 1, rc_rtx = 1;   // 1: not sent
            {
                const uint8_t gear = mhz == 0 || mhz >= 40 ? 5 : mhz >= 20 ? 4 : mhz >= 10 ? 3 : 2;
                bb_set_bandwidth_t p;
                memset(&p, 0, sizeof(p));
                p.slot = BB_SLOT_AP;
                p.dir = BB_DIR_RX;
                p.bandwidth = gear;
                rc_bw = ar_ioctl(dev, BB_SET_BANDWIDTH, &p, NULL);
            }
            uint32_t got = 0;
            {
                // AUTO goes too (0xff, no cap): the radio keeps a cap until
                // told otherwise, so one chosen before (a goggle restart, or a
                // radio not restarted since) would hold under AUTO.
                const int eff_mcs = link_fallback_eff_max_mcs();
                const uint8_t cap = eff_mcs < 0 ? 0xff : (uint8_t)(int8_t)eff_mcs;
                rc_mcs = arlink_request(0x0c5a0036, &cap, 1, nullptr, 0, &got, 500);
            }
            // RADIO > Link Profile: the profile's index in the radio config
            // (0 low latency, 1 balanced, 2 quality), live, no restart. The
            // reply is the one in use and how many the config has.
            uint8_t lp_reply[2] = {0, 0};
            {
                const uint8_t lp = (uint8_t)link_fallback_eff_profile();
                rc_lp = arlink_request(0x0c5a0038, &lp, 1, lp_reply, sizeof lp_reply, &got, 500);
            }
            if (steady || live) {
                const uint8_t st = steady ? 1 : 0;
                rc_st = arlink_request(0x0c5a0037, &st, 1, nullptr, 0, &got, 500);
            }
            // RADIO > Auto Bandwidth: the width follows the SNR under the
            // cap above (request 0x0c5a0039; the reply is the state in
            // use). Our radio alone decides the width; the air unit's
            // follows its requests.
            uint8_t bwa_reply[1] = {0};
            if (bw_auto || live) {
                const uint8_t bwa = bw_auto ? 1 : 0;
                rc_bwa = arlink_request(0x0c5a0039, &bwa, 1, bwa_reply, sizeof bwa_reply, &got, 500);
            }
            // Link Fallback's resend cap (request 0x0c5a003a): the rung's
            // cap/off while Link Fallback actuates, cleared otherwise so the
            // manual Link Profile's cap stands exactly as today. Sent
            // at every caps pass (link-up included): a stale override
            // from a previous session must not outlive OFF.
            {
                uint8_t rtx[2];
                if (link_fallback_active() && link_fallback_rung_.load() >= 0) {
                    const auto& a = link_fallback::kRungs[link_fallback_rung_.load()];
                    rtx[0] = (uint8_t)a.retx_cap_frames;
                    rtx[1] = (uint8_t)a.retx_off_frames;
                } else { rtx[0] = 0xff; rtx[1] = 0; }
                uint8_t rtx_reply[3] = {0, 0, 0};
                rc_rtx = arlink_request(0x0c5a003a, rtx, 2, rtx_reply, sizeof rtx_reply, &got, 500);
                if (rc_rtx == 0 && link_fallback_active())
                    printf("ar8030: link fallback retx cap %u/off %u in use (override %u)\n",
                           rtx_reply[0], rtx_reply[1], rtx_reply[2]);
            }
            auto rc = [](int r) { return r == 1 ? std::string("not sent") : std::to_string(r); };
            static const char* const kProfile[] = { "low latency", "balanced", "quality" };
            if (rc_bw != 1 || rc_mcs != 1 || rc_st != 1 || rc_lp != 1 || rc_bwa != 1)
            // Run 46: a cap not sent (bw_auto/steady off at link-up)
            // has no reply - "in use" is unknown, not the zeroed
            // reply byte. The radio may still run its config's.
            printf("ar8030: caps: %s (SET 22 -> %s), MCS %s (-> %s), steady latency %s (-> %s), link profile %s (-> %s, %u of %u in use), auto bandwidth %s (-> %s, in use %s)\n",
                   mhz ? ("up to " + std::to_string(mhz) + " MHz").c_str() : "AUTO", rc(rc_bw).c_str(),
                   link_fallback_eff_max_mcs() < 0 ? "AUTO" : std::to_string(link_fallback_eff_max_mcs()).c_str(), rc(rc_mcs).c_str(),
                   steady ? "on" : "off", rc(rc_st).c_str(), kProfile[link_fallback_eff_profile() % 3], rc(rc_lp).c_str(),
                   (unsigned)lp_reply[0], (unsigned)lp_reply[1],
                   bw_auto ? "AUTO" : "off", rc(rc_bwa).c_str(),
                   rc_bwa == 1 ? "unknown (not sent; radio config stands)"
                               : std::to_string((unsigned)bwa_reply[0]).c_str());
            auto taken = [](int r) { return r == 0 || r == 1 || r == -95; };
            // Taken as of req: a change made meanwhile is still due (the count
            // moved on), and the menu's bit goes only if none came.
            // A config without profiles has one: index 1 is refused (-22),
            // and the radio runs on that one - taken, as an old radio's -95.
            if (taken(rc_bw) && taken(rc_mcs) && taken(rc_st) && taken(rc_bwa) && taken(rc_rtx) && (taken(rc_lp) || rc_lp == -22)) {
                caps_sent_ = req >> 1;
                unsigned r = req;
                caps_req_.compare_exchange_strong(r, req & ~1u);
            }
        }
    }
}

// The stock "enable I-frames" message, which the handshake also carries.
void Ar8030Link::request_air_idr() {
    if (ctrl_sockfd < 0 || drop_unseen()) return;
    // During a handshake, only to a unit known to run kestrel-air, which drops
    // just a frame whose sequence number equals the one before. The stock air
    // app drops what does not carry on its count, so a 0x40 between frames
    // 0x04 and 0x05 would cost it the video config and the second power: its
    // ask waits for the handshake's end (the asks come from the video read in
    // its pauses, hs_pause).
    if (hs_busy_ && (!hs_ka_known_ || !hs_unit_still_on())) {
        if (!hs_idr_due_) printf("ar8030: keyframe ask held until the handshake ends (not known kestrel-air)\n");
        hs_idr_due_ = true;
        return;
    }
    // During a handshake: a sequence number none of its frames has (they run
    // 0x01-0x0A), the handshake's own count left where it was.
    const uint8_t keep = sky_proto.seq();
    if (hs_busy_) sky_proto.set_seq((uint8_t)(0x40 + (hs_idr_n_++ & 0x1F)));
    std::vector<uint8_t> f = sky_proto.build_u8(sky::CMD_ENABLE_IDR, 1);
    if (hs_busy_) sky_proto.set_seq(keep);
    int w = bb_socket_write(ctrl_sockfd, f.data(), (uint32_t)f.size(), 200);
    printf("ar8030: asked the air unit for a keyframe (seq=0x%02X) -> %d\n", f[3], w);
}

// Link Fallback (radio/link_fallback.hpp): the score and ladder on the stats
// thread, the rung frame on the radio thread. OFF returns at once -
// no tick, no send, no cap touched: today's behaviour exactly.
void Ar8030Link::link_fallback_send_pending() {
    const int v = link_fallback_send_.exchange(-2);
    if (v == -2) return;
    if (ctrl_sockfd < 0 || link_state_.load() != 2 || !air_takes_link_fallback_) return;
    const std::vector<uint8_t> f = sky_proto.build_u8(sky::CMD_KA_LINK_FALLBACK, (uint8_t)v);
    const int w = bb_socket_write(ctrl_sockfd, f.data(), (uint32_t)f.size(), 200);
    if (w > 0)
        echo_.record_lf_send(f[3], v == 255 ? -1 : v,
                             echo_shadow::hash16(f[6], f.data() + 7, 1),
                             now_ms());
    static int last_sent = -2;
    if (v != last_sent) {
        printf("ar8030: link fallback rung %s sent (cmd 0x4c) -> %d\n",
               v == 255 ? "off" : std::to_string(v).c_str(), w);
        last_sent = v;
    }
}

// One gate-ordered 0x42 send. A failure is loud once per
// episode (per value): the gate retries after its backoff, and
// a dead socket must not print the commanded line every retry;
// the success that ends the episode prints as usual. Gate
// state moves exactly as before - only the printing is gated.
void Ar8030Link::air_log_send(int value, uint64_t t, const char* context) {
    int w = -1;
    // Wire contract v2: enable carries the ground cursor when
    // known (air resumes there, no catch-up replay); legacy
    // exact {0x42,1} when unknown; disable exact {0x42,0}.
    uint32_t cursor_run = 0;
    uint64_t cursor_expected = 0;
    const bool cursor_known =
        value && air_log::cursor(&cursor_run, &cursor_expected);
    if (ctrl_sockfd >= 0) {
        const std::vector<uint8_t> payload =
            value ? air_log::enable_payload(cursor_known, cursor_run,
                                            cursor_expected)
                  : air_log::disable_payload();
        const std::vector<uint8_t> f = sky_proto.build(
            sky::CMD_KA_LOG_STREAM, payload.data() + 1, payload.size() - 1);
        w = bb_socket_write(ctrl_sockfd, f.data(), (uint32_t)f.size(), 200);
    }
    if (w > 0) {
        air_log_send_failed_value_ = -1;
        printf("ar8030: air log stream %s commanded (cmd 0x42, "
               "logstream=1, %s%s) -> %d%s\n",
               value ? "enable" : "disable", context,
               cursor_known ? ", cursor resume" : "",
               w,
               value ? "; running proof is the first accepted "
                       "text chunk"
                     : "");
        return;
    }
    if (air_log_send_failed_value_ != value) {
        air_log_send_failed_value_ = value;
        printf("ar8030: WARNING air log stream %s commanded (cmd 0x42, "
               "logstream=1, %s) -> %d - send failed, retrying; "
               "further failures quiet until a send lands\n",
               value ? "enable" : "disable", context, w);
    }
    air_log_gate_.send_failed(t, value);
}

// One KA_MSG_LOG chunk, CRC-valid and parsed by the scanner.
// Arrival is capability/uncommanded evidence only (B7): text
// presence on the wire is not proof the reassembler accepts
// it (absurd offset, duplicate, stale proof), so RUNNING and
// liveness move only on writer accepted-feedback polled in
// housekeeping below. Bounded intake to the sidecar writer -
// never a wait on the card here.
void Ar8030Link::note_air_log_chunk(const air_log::Chunk& chunk) {
    const uint64_t t = now_ms();
    // Chunk evidence updates capability (run111 C17).
    if (!air_takes_log_stream_.load()) {
        air_takes_log_stream_ = true;
        air_log_cap_known_ = true;
    }
    const bool sidecar_ok =
        sd_log::writing() && !air_log::faulted();
    const auto a =
        air_log::note_arrival(air_log_gate_, chunk, t, sidecar_ok);
    if (a.loud_uncommanded)
        printf("ar8030: WARNING air log stream chunks arriving while "
               "not commanded (run=%08x offset=%llu; ground restart "
               "against a still-streaming air, or a disable ignored) "
               "- sending disable\n",
               chunk.run_id, (unsigned long long)chunk.offset);
    if (a.send >= 0) air_log_send(a.send, t, "uncommanded chunks");
}

// Debug Info commands the air log stream as it commands the SD
// log: sd_log::enabled() is the one commanded state every Debug
// path (Ascent menu, legacy OSD, startup) already drives, so the
// gate polls it on the radio thread beside the other fire-and-
// forget sends. Enable only where logstream=1 was said or chunk
// evidence proved it, and only while the sidecar can write
// (run111 C11: no card / capped / faulted disables the stream
// loud instead of streaming into the void).
void Ar8030Link::air_log_housekeeping() {
    const uint64_t t = now_ms();
    if (t - air_log_tick_ms_ < 100) return;
    air_log_tick_ms_ = t;
    // Drain scanner work deferred by the per-feed bound (C15).
    {
        std::vector<air_log::Chunk> chunks;
        air_log_scanner_.feed(nullptr, 0, &chunks);
        for (const auto& chunk : chunks) note_air_log_chunk(chunk);
    }
    // Rejected-streak resync request from the writer (C14).
    {
        uint32_t run;
        uint64_t expected;
        if (air_log::take_resync_request(&run, &expected)) {
            printf("ar8030: air log stream resync requested "
                   "(run=%08x cursor=%llu); re-enabling with cursor\n",
                   run, (unsigned long long)expected);
            air_log_gate_.request_resync();
        }
    }
    const bool linked = link_state_.load() == 2;
    const bool sidecar_ok = sd_log::writing() && !air_log::faulted();
    // Accepted-evidence feedback (B7): the reassembler's
    // verdict, published by the writer before its card
    // write/fsync, is the only RUNNING/liveness input.
    // Polled before the gate tick so fresh evidence beats a
    // due silence loud on the same tick.
    {
        air_log::AcceptedEvidence ev;
        air_log::Gate::Actions pa;
        while (air_log::poll_accepted(air_log_gate_, t, sidecar_ok,
                                      &ev, &pa)) {
            if (pa.running_proof)
                printf("ar8030: air log stream RUNNING (first "
                       "accepted text chunk run=%08x offset=%llu "
                       "flags=0x%02x; sidecar beside the SD log)\n",
                       ev.run_id, (unsigned long long)ev.offset,
                       ev.flags);
        }
    }
    const auto a =
        air_log_gate_.tick(t, sd_log::enabled(), linked, sidecar_ok);
    if (a.send >= 0)
        air_log_send(a.send, t, a.send ? "Debug Info ON" : "Debug Info OFF");
    if (a.loud_no_capability)
        printf("ar8030: WARNING air log stream NOT AVAILABLE - this air "
               "unit does not say logstream=1 (old or stock air); no 0x42 "
               "sent, SD log unaffected, no air sidecar this run\n");
    if (a.loud_sidecar)
        printf("ar8030: WARNING air log stream commanded != writing - "
               "sidecar not writing (no card, capped, or faulted); "
               "stream not commanded / disabled until writing "
               "resumes, check card space/mount\n");
    if (a.running_expired)
        printf("ar8030: WARNING air log stream RUNNING expired - "
               "silence past the liveness bound while commanded\n");
    if (a.loud_not_running)
        printf("ar8030: WARNING air log stream commanded != running - "
               "no text/heartbeat liveness for 2.5 s accumulated "
               "commanded+linked (flaps do not reset it); enable "
               "retries at a bounded rate, check the air side\n");
    if (a.stats_line) {
        const air_log::Stats s = air_log::stats();
        const auto sc = air_log_scanner_.stats();
        const std::string sidecar = air_log::current_sidecar();
        printf("ar8030: air log stream session stats bytes=%llu gaps=%llu "
               "gap_bytes=%llu dupes=%llu queue_dropped=%llu/%llu "
               "chunks=%llu rejected=%llu proof=%llu heartbeat=%llu "
               "scan_frames=%llu scan_log=%llu scan_bad_crc=%llu "
               "scan_bad_chunk=%llu scan_resync=%llu scan_overflow=%llu "
               "scan_deferred=%llu scan_resets=%llu sidecar=%s\n",
               (unsigned long long)s.bytes, (unsigned long long)s.gaps,
               (unsigned long long)s.gap_bytes,
               (unsigned long long)s.dupe_bytes,
               (unsigned long long)s.queue_dropped_chunks,
               (unsigned long long)s.queue_dropped_bytes,
               (unsigned long long)s.chunks,
               (unsigned long long)s.rejected,
               (unsigned long long)s.proof_chunks,
               (unsigned long long)s.heartbeat_chunks,
               (unsigned long long)sc.frames,
               (unsigned long long)sc.log_frames,
               (unsigned long long)sc.bad_crc,
               (unsigned long long)sc.bad_chunk,
               (unsigned long long)sc.resync_bytes,
               (unsigned long long)sc.overflow_drops,
               (unsigned long long)sc.deferred,
               (unsigned long long)sc.resets,
               sidecar.empty() ? "(closed/none)" : sidecar.c_str());
    }
}

// Applied-state echo (run114, shadow): record a sent frame in
// the echo history if its cmd is recordable. Seq/cmd/payload
// come from the built frame, exactly as sent.
void Ar8030Link::echo_record_frame(const std::vector<uint8_t>& f,
                                   uint64_t now) {
    if (f.size() < 12 || !echo_shadow::recordable(f[6])) return;
    const unsigned body = (unsigned)(f[4] | (f[5] << 8)) >> 4;
    if (body < 1 || 6 + body + 5 != f.size()) return;
    echo_.record_send(f[3], f[6],
                      echo_shadow::hash16(f[6], f.data() + 7, body - 1),
                      now);
}

void Ar8030Link::echo_print_events(const echo_shadow::Events& ev) {
    for (int i = 0; i < ev.n; i++) {
        const echo_shadow::Event& e = ev.items[i];
        switch (e.kind) {
            case echo_shadow::Event::Kind::Unknown:
                printf("ar8030: echo UNKNOWN reason=%s\n", e.reason);
                break;
            case echo_shadow::Event::Kind::Diverged:
                printf("ar8030: echo DIVERGED reason=%s\n", e.reason);
                break;
            case echo_shadow::Event::Kind::Recovered:
                printf("ar8030: echo RECOVERED reason=%s\n", e.reason);
                break;
            case echo_shadow::Event::Kind::WiringFault:
                printf("ar8030: WIRING FAULT echo divergence channel=%s "
                       "reason=%s commanded != running %.1f judged s - "
                       "WIRING FAULT delivery-blocking\n",
                       echo_shadow::channel_name(e.channel), e.reason,
                       e.div_s);
                break;
        }
    }
}

// Debug Info commands the echo as it commands the log stream:
// enable=1 only after echo=1 was said and Debug is on, disable
// when Debug goes off, nothing sent to incapable air or into a
// dead link. Judging and the 5 s summary ride the same 100 ms
// tick on the radio thread; the summary prints while Debug is
// on (the shadow's bench mode), counts are the 5 s window,
// unknown_s/div_s are cumulative judged time this link.
void Ar8030Link::echo_housekeeping() {
    const uint64_t t = now_ms();
    if (t - echo_tick_ms_ < 100) return;
    echo_tick_ms_ = t;
    const bool debug_on = sd_log::enabled();
    const bool linked = link_state_.load() == 2;
    if (debug_on && !echo_debug_was_on_) {
        echo_.snapshot_and_reset_window();  // window starts at Debug on
        echo_log_ms_ = t;
    }
    echo_debug_was_on_ = debug_on;

    const bool desired = debug_on && air_takes_echo_ && linked;
    if (desired != echo_enabled_sent_ && t >= echo_send_retry_ms_) {
        const int v = desired ? 1 : 0;
        if (air_takes_echo_ && linked && ctrl_sockfd >= 0) {
            const std::vector<uint8_t> f =
                sky_proto.build_u8(sky::KA_CMD_ECHO, (uint8_t)v);
            const int w =
                bb_socket_write(ctrl_sockfd, f.data(), (uint32_t)f.size(), 200);
            if (w > 0) {
                echo_enabled_sent_ = desired;
                echo_send_failed_value_ = -1;
                echo_.set_enabled(desired, t);
                if (desired) echo_.snapshot_and_reset_window();
                printf("ar8030: echo %s commanded (cmd 0x5f, echo=1, "
                       "Debug Info %s) -> %d%s\n",
                       v ? "enable" : "disable", v ? "ON" : "OFF", w,
                       v ? "; running proof is the first accepted echo TLV"
                         : "");
            } else {
                echo_send_retry_ms_ = t + 1000;
                if (echo_send_failed_value_ != v) {
                    echo_send_failed_value_ = v;
                    printf("ar8030: WARNING echo %s commanded (cmd 0x5f, "
                           "echo=1) -> %d - send failed, retrying; further "
                           "failures quiet until a send lands\n",
                           v ? "enable" : "disable", w);
                }
            }
        } else if (air_echo_cap_known_ && !air_takes_echo_) {
            // Incapable air: never send 0x5f to it, and it cannot
            // be echoing at our command - no disable owed.
            echo_enabled_sent_ = false;
            echo_.set_enabled(false, t);
        }
        // Else link down / capability unknown: no send into a
        // dead link; echo_enabled_sent_ keeps the enable (or
        // the disable owed if Debug went off) across the drop,
        // settled at relink once INFO judges capability.
    }
    // Judging follows the landed enable; after a flap the air
    // may still be echoing at our earlier command.
    echo_.set_enabled(desired && echo_enabled_sent_, t);

    echo_shadow::TickInput in;
    in.debug_on = debug_on;
    in.linked = linked;
    in.lf_cap = air_takes_link_fallback_.load();
    in.bc_cap = air_takes_byte_cap_.load();
    in.lf_cmd = link_fallback_mode_.load() == 0
                    ? -1
                    : link_fallback_rung_.load();
    const int bc = byte_cap.load();
    in.bc_cmd = bc < 0 ? 0 : bc > 2 ? 2 : bc;
    echo_print_events(echo_.tick(in, t));

    if ((debug_on || echo_enabled_sent_) && t - echo_log_ms_ >= 5000) {
        echo_log_ms_ = t;
        const echo_shadow::Snapshot s = echo_.snapshot_and_reset_window();
        char lf_echo[16], bc_echo[16], bc_scale[16], seq[16], cmd[16];
        char ack_lag[32], echo_lag[32], age[16], lf_fs[16];
        if (s.lf_echo == -2) snprintf(lf_echo, sizeof lf_echo, "na");
        else snprintf(lf_echo, sizeof lf_echo, "%d", s.lf_echo);
        if (s.lf_fs < 0) snprintf(lf_fs, sizeof lf_fs, "na");
        else snprintf(lf_fs, sizeof lf_fs, "%d", s.lf_fs);
        if (s.bc_echo < 0) snprintf(bc_echo, sizeof bc_echo, "na");
        else snprintf(bc_echo, sizeof bc_echo, "%d", s.bc_echo);
        if (s.bc_scale < 0) snprintf(bc_scale, sizeof bc_scale, "na");
        else snprintf(bc_scale, sizeof bc_scale, "%d", s.bc_scale);
        if (s.seq < 0) snprintf(seq, sizeof seq, "na");
        else snprintf(seq, sizeof seq, "%d", s.seq);
        if (s.cmd < 0) snprintf(cmd, sizeof cmd, "na");
        else snprintf(cmd, sizeof cmd, "0x%02x", s.cmd);
        if (s.ack_p50 < 0) snprintf(ack_lag, sizeof ack_lag, "na");
        else snprintf(ack_lag, sizeof ack_lag, "%d/%d", s.ack_p50, s.ack_p99);
        if (s.echo_p50 < 0) snprintf(echo_lag, sizeof echo_lag, "na");
        else snprintf(echo_lag, sizeof echo_lag, "%d/%d", s.echo_p50, s.echo_p99);
        if (s.age_ms_max < 0) snprintf(age, sizeof age, "na");
        else snprintf(age, sizeof age, "%d", s.age_ms_max);
        printf("ar8030: echo5s state=%s cap=%d en=%d pics=%llu echo=%llu "
               "dup=%llu stale=%llu malformed=%llu unknown_s=%.1f div_s=%.1f "
               "lf_cmd=%d lf_echo=%s bc_cmd=%d bc_echo=%s bc_scale=%s "
               "seq=%s cmd=%s ack_lag_ms=%s echo_lag_ms=%s age_ms_max=%s "
               "lf_fs=%s\n",
               echo_shadow::chan_name(s.overall), s.cap ? 1 : 0,
               s.enabled ? 1 : 0, (unsigned long long)s.pics,
               (unsigned long long)s.echo, (unsigned long long)s.dup,
               (unsigned long long)s.stale,
               (unsigned long long)s.malformed, s.unknown_s, s.div_s,
               s.lf_cmd, lf_echo, s.bc_cmd, bc_echo, bc_scale, seq, cmd,
               ack_lag, echo_lag, age, lf_fs);
    }
}

void Ar8030Link::link_fallback_housekeeping() {
    const uint64_t t = now_ms();
    if (t - link_fallback_tick_ms_ < 100) return;
    link_fallback_tick_ms_ = t;
    const int mode = link_fallback_mode_.load();
    if (mode == 0) {
        if (link_fallback_ladder_mode_ != 0) {
            link_fallback_ladder_.set_mode(link_fallback::Mode::Off, t);
            link_fallback_ladder_mode_ = 0;
            link_fallback_prev_valid_ = false;
            link_fallback_was_linked_ = false;
        }
        return;
    }
    const bool linked = link_state_.load() == 2;
    // Log margin only while the producer stamp is fresh (run 109):
    // a stale SNR/label pair must not print as the margin at a step.
    auto margin_log = [&]() {
        const uint64_t stamp = link_fallback_snr_ms_.load();
        const int label = link_fallback_mcs_label_.load();
        const int snr_x10 = link_fallback_snr_x10_.load();
        return linked && radio_fw == 1 && stamp && t >= stamp &&
                       t - stamp <= 2000 && label >= -1 && snr_x10 > 0
                   ? link_fallback::margin_db(snr_x10 / 10.0, label)
                   : 99.0;
    };
    auto actuate = [&](const link_fallback::Ladder::Event& e) {
        link_fallback_rung_ = link_fallback_ladder_.rung();
        // R2b width cap is ladder state now (run 37): sync the
        // atomic + CAM_MAX_BW to it on every actuation, width-only
        // events included. Narrowing only on sustained bad after
        // entering R2, never from the R0 start alone (run 107);
        // release on leaving R2.
        if (link_fallback_ladder_.width_capped() != link_fallback_width_cap_.load()) {
            link_fallback_width_cap_ = link_fallback_ladder_.width_capped();
            if (link_fallback_width_cap_.load()) {
                printf("ar8030: link fallback R2a -> R2b width cap 20 MHz (%s, manual %d, score %.0f slow %.0f margin %.1f dB)\n",
                       e.why, max_bw_mhz.load(), link_fallback_ladder_.fast_score(),
                       link_fallback_ladder_.slow_score(),
                       margin_log());
                request_setting(CAM_MAX_BW, 20);
            } else {
                printf("ar8030: link fallback R2b width cap released (%s)\n", e.why);
                request_setting(CAM_MAX_BW, link_fallback_eff_max_bw() == 0 || link_fallback_eff_max_bw() >= 40 ? 40 : 20);
            }
        }
        if (e.changed)
            // Transition log carries the SNR margin (run 34):
            // margin at the step is what tells a predictive
            // thin-margin step from a loss-driven one in the
            // range-walk log. 99 = absent/bogus inputs.
            printf("ar8030: link fallback R%d -> R%d (%s, score %.0f slow %.0f, resent %.1f%% stall %.1f%%, margin %.1f dB, confirm %.1f r2_confirm %.1f)%s\n",
                   e.from, e.to, e.why, link_fallback_ladder_.fast_score(), link_fallback_ladder_.slow_score(),
                   link_fallback_ladder_.resent_rate() * 100, link_fallback_ladder_.stall_rate() * 100,
                   margin_log(),
                   link_fallback_ladder_.confirm_x10() / 10.0, link_fallback_ladder_.r2_confirm_x10() / 10.0,
                   air_takes_link_fallback_ ? "" : " [air unit does not take Link Fallback: not actuated]");
        if (air_takes_link_fallback_ && link_fallback_ladder_.rung() >= 0) link_fallback_send_ = link_fallback_ladder_.rung();
        caps_now(true);
    };
    if (mode != link_fallback_ladder_mode_) {
        link_fallback_ladder_mode_ = mode;
        link_fallback_prev_valid_ = false;
        actuate(link_fallback_ladder_.set_mode(mode == 2 ? link_fallback::Mode::LockR0 : link_fallback::Mode::Auto, t));
    }
    if (linked && !link_fallback_was_linked_) {
        link_fallback_prev_valid_ = false;
        actuate(link_fallback_ladder_.link_up(t));
    }
    link_fallback_was_linked_ = linked;
    // The 100 ms sample: counter deltas since the last tick. A reset
    // (radio restart, link re-form) invalidates one tick, never a
    // negative delta read as collapse.
    link_fallback::Sample s;
    const uint32_t blocks = rs_blocks_.load(), known = rs_known_.load(), stalls = rs_stalls_.load();
    if (linked && radio_fw == 1 && resend_known_.load() && link_fallback_prev_valid_ &&
        known >= link_fallback_prev_known_ && blocks >= link_fallback_prev_blocks_ && stalls >= link_fallback_prev_stalls_) {
        s.valid = true;
        s.d_resent = blocks - link_fallback_prev_blocks_;
        s.d_known = known - link_fallback_prev_known_;
        s.d_stall = stalls - link_fallback_prev_stalls_;
        const int fec_raw = link_fallback_fec_x10000_.load();
        s.fec_valid = fec_raw >= 0 && fec_raw < 9900;  // ~100% = absent/bogus
        s.fec_error = s.fec_valid ? fec_raw / 10000.0 : 0;
        const uint64_t fec_stamp = link_fallback_fec_ms_.load();
        s.fec_age_ms = fec_stamp && t >= fec_stamp ? t - fec_stamp : 99999;
    }
    {   // Run103: margin arrives even with no resend map.
        // Freshness is the producer stamp (rf stores only when
        // frames seen): stable thin margin stays fresh, outage
        // ages out >2 s and ladder clears floor.
        const int label = link_fallback_mcs_label_.load();
        const int snr_x10 = link_fallback_snr_x10_.load();
        const uint64_t stamp = link_fallback_snr_ms_.load();
        const bool fresh = stamp && t >= stamp && t - stamp <= 2000;
        // Run 107: label >= -1 required - below that margin_db is
        // the 99 unknown-row sentinel, which must not read as
        // good margin for the burst gate (or score as margin).
        s.margin_valid = linked && radio_fw == 1 && fresh &&
                         label >= -1 && snr_x10 > 0;
        s.margin_db = s.margin_valid ? link_fallback::margin_db(snr_x10 / 10.0, label) : 99;
        s.margin_age_ms = stamp && t >= stamp ? t - stamp : 99999;
    }
    const bool prev_was_valid = link_fallback_prev_valid_;
    link_fallback_prev_blocks_ = blocks; link_fallback_prev_known_ = known; link_fallback_prev_stalls_ = stalls;
    link_fallback_prev_valid_ = linked && radio_fw == 1 && resend_known_.load();
    static uint64_t last_valid_ms = 0;
    if (s.valid && s.d_known) last_valid_ms = t;
    const char* absent_why = s.valid && s.d_known ? "ok"
        : !linked ? "unlinked" : radio_fw != 1 ? "radio_fw"
        : !resend_known_.load() ? "no_resend_map" : !prev_was_valid ? "prev_invalid"
        : known < link_fallback_prev_known_ || blocks < link_fallback_prev_blocks_ || stalls < link_fallback_prev_stalls_
            ? "counter_reset" : "known_not_advancing";
    // Run 107 burst episodes: cumulative ignored count is
    // caller-side so it survives ladder resets (mode/link-up).
    static unsigned burst_ignored_total = 0;
    const auto e = link_fallback_ladder_.tick(s, linked, t);
    if (e.burst_ended) {
        if (e.burst_ignored) burst_ignored_total++;
        printf("ar8030: link fallback burst episode %s ticks %u peak_resent %.1f%% peak_stall %.1f%% min_margin %.1f dB peak_want R%d peak_confirm %.1f inhibited %d burst_ignored_total %u\n",
               e.burst_ignored ? "ignored" : "not ignored", e.burst_ticks,
               e.burst_peak_resent_rate * 100, e.burst_peak_stall_rate * 100,
               e.burst_min_margin_db, e.burst_peak_want,
               e.burst_peak_confirm_x10 / 10.0,
               e.burst_inhibited ? 1 : 0, burst_ignored_total);
    }
    link_fallback_rung_ = link_fallback_ladder_.rung();
    link_fallback_score_ = last_valid_ms && t - last_valid_ms <= 1000
        ? (int)(link_fallback_ladder_.fast_score() + 0.5) : -1;
    if (e.changed || e.width_changed) actuate(e);
    // 1 Hz refresh: the air unit lets go after 5 s of silence.
    if (link_fallback_active() && linked && t - link_fallback_refresh_ms_ >= 1000) {
        link_fallback_refresh_ms_ = t;
        link_fallback_send_ = link_fallback_ladder_.rung();
    }
    // DVR whole-picture recording kills strips/beam racing: warn,
    // never force the recording mode (design).
    if (rec_stream_.load() && !link_fallback_rec_warned_) {
        link_fallback_rec_warned_ = true;
        printf("ar8030: link fallback mode with a whole-picture DVR recording: strips and beam racing are off while it runs (share/ring/caps still apply) - strip-tracks recording keeps them\n");
    } else if (!rec_stream_.load()) {
        link_fallback_rec_warned_ = false;
    }
    if (t - link_fallback_log_ms_ >= 5000) {
        link_fallback_log_ms_ = t;
        const int rung = link_fallback_ladder_.rung();
        printf("ar8030: link fallback %s R%d%s score %d slow %.0f resent %.1f%% stall %.1f%% stalls1s %u dwell %llus fec %.1f%% snr %.1f margin %.1f profile %d mcs %d bw %d air %s rec %s burst_ignored %u confirm %.1f absent=%s\n",
               mode == 2 ? "LOCK R0" : "AUTO", rung,
               link_fallback_ladder_.width_capped() ? "b" : rung == 2 ? "a" : "",
               link_fallback_score_.load(), link_fallback_ladder_.slow_score(),
               link_fallback_ladder_.resent_rate() * 100, link_fallback_ladder_.stall_rate() * 100,
               link_fallback_ladder_.stall_count_1s(),
               (unsigned long long)(link_fallback_ladder_.dwell_ms() / 1000),
               link_fallback_fec_x10000_.load() >= 0 && link_fallback_fec_x10000_.load() < 9900
                   ? link_fallback_fec_x10000_.load() / 100.0 : -1.0,
               link_fallback_snr_x10_.load() > 0 ? link_fallback_snr_x10_.load() / 10.0 : -1.0,
               margin_log(),
               link_fallback_eff_profile(), link_fallback_eff_max_mcs(), link_fallback_eff_max_bw(),
               air_takes_link_fallback_ ? "linkfallback=1" : "no-linkfallback", rec_stream_.load() ? "whole" : "off",
               burst_ignored_total, link_fallback_ladder_.confirm_x10() / 10.0,
               absent_why);
    }
}

// Predictive MCS shadow (run 66, radio/predict_mcs.hpp): its own
// 100 ms tick on the stats thread beside link_fallback_housekeeping - it
// cannot ride Link Fallback's, which returns at once when Link Fallback is OFF, and
// the clean labels need Link-Fallback-off flights. OFF returns on the one
// atomic read (after printing totals once if it was on): today
// exactly, Link Fallback scoring/ladder/caps untouched. SHADOW actuates
// nothing: no MCS cap (send_caps re-forms the link - rejected
// permanently), no bitrate scale. It scores the three candidate
// rules against MCS label drops within 500 ms, fire and verdict
// both logged so the outcome is part of the record.
void Ar8030Link::predict_reset_totals() {
    predict_ticks_ = predict_valid_ = 0;
    for (int i = 0; i < predict::kRuleCount; i++)
        predict_fires_[i] = predict_hits_[i] = predict_false_[i] = 0;
    predict_drops_ = predict_drops_hit_ = 0;
    predict_lead_sum_ms_ = 0;
    predict_lead_n_ = 0;
    predict_w_ticks_ = predict_w_valid_ = predict_w_fires_ = 0;
    predict_w_drops_ = predict_w_hit_ = predict_w_false_ = 0;
    for (auto& p : predict_pending_) p.used = false;
    predict_last_fire_any_ms_ = 0;
}

void Ar8030Link::predict_print_totals(const char* why) {
    unsigned fires = 0, hits = 0, false_ = 0;
    for (int i = 0; i < predict::kRuleCount; i++) {
        fires += predict_fires_[i];
        hits += predict_hits_[i];
        false_ += predict_false_[i];
    }
    if (!predict_ticks_ && !fires && !predict_drops_) return;
    printf("ar8030: predict shadow totals (%s): ticks %u valid %u fires A/B/C %u/%u/%u "
           "hits %u/%u/%u false %u/%u/%u drops %u predicted %u lead mean %.0f ms n=%u\n",
           why, predict_ticks_, predict_valid_,
           predict_fires_[0], predict_fires_[1], predict_fires_[2],
           predict_hits_[0], predict_hits_[1], predict_hits_[2],
           predict_false_[0], predict_false_[1], predict_false_[2],
           predict_drops_, predict_drops_hit_,
           predict_lead_n_ ? (double)predict_lead_sum_ms_ / predict_lead_n_ : -1.0,
           predict_lead_n_);
    (void)fires; (void)hits; (void)false_;
}

void Ar8030Link::predict_housekeeping() {
    const bool on = predict_mcs.load() == 1;
    if (!on) {
        if (predict_was_on_) {
            predict_print_totals("toggle off");
            predict_reset_totals();
            predict_hist_.reset();
            predict_prev_valid_ = false;
            predict_was_on_ = false;
            predict_was_linked_ = false;
        }
        return;
    }
    const uint64_t t = now_ms();
    if (t - predict_tick_ms_ < 100) return;
    predict_tick_ms_ = t;
    if (!predict_was_on_) {
        predict_was_on_ = true;
        predict_reset_totals();
        predict_hist_.reset();
        predict_prev_valid_ = false;
        predict_log_ms_ = t;
        printf("ar8030: predict shadow on (rules A margin<4 slope<-4 resent, "
               "B margin<2 slope<-2, C margin<6 slope<-6 resent/fec; log-only)\n");
    }
    const bool linked = link_state_.load() == 2;
    if (linked && !predict_was_linked_) {
        predict_reset_totals();
        predict_hist_.reset();
        predict_prev_valid_ = false;
        predict_last_label_ = -99;
    } else if (!linked && predict_was_linked_) {
        predict_print_totals("link loss");
        predict_reset_totals();
        predict_hist_.reset();
        predict_prev_valid_ = false;
        predict_last_label_ = -99;
    }
    predict_was_linked_ = linked;
    predict_ticks_++;
    predict_w_ticks_++;

    const uint32_t blocks = rs_blocks_.load(), known = rs_known_.load(),
                   stalls = rs_stalls_.load();
    const int snr_x10 = link_fallback_snr_x10_.load();
    const int label = link_fallback_mcs_label_.load();
    const int bw = last_bw_idx.load();
    const int fec_raw = link_fallback_fec_x10000_.load();
    if (fec_raw != predict_fec_prev_) {
        predict_fec_prev_ = fec_raw;
        predict_fec_seen_ms_ = t;
    }
    const uint64_t fec_age = predict_fec_seen_ms_ ? t - predict_fec_seen_ms_ : 99999;

    // Label drop = the primary label. Counted whether or not a rule
    // fired (recall's denominator); a drop within 500 ms of any fire
    // is predicted, and stamps the pending verdicts it satisfies.
    if (linked && label > -90 && predict_last_label_ > -90 &&
        label < predict_last_label_) {
        predict_drops_++;
        predict_w_drops_++;
        if (predict_last_fire_any_ms_ &&
            t - predict_last_fire_any_ms_ <= predict::kVerdictMs)
            predict_drops_hit_++;
        for (auto& p : predict_pending_)
            if (p.used && p.drop_at_ms < 0 && label < p.fire_label &&
                t > p.fire_ms && t - p.fire_ms <= predict::kVerdictMs)
                p.drop_at_ms = (int64_t)(t - p.fire_ms);
    }
    // Margin history resets on a label or bandwidth change: margin
    // jumps up when the row drops, a slope across that is fiction.
    if (label != predict_last_label_ || bw != predict_last_bw_)
        predict_hist_.reset();
    predict_last_label_ = label;
    predict_last_bw_ = bw;

    // Verdicts due: +500 ms after each fire, from the pending ring.
    for (auto& p : predict_pending_) {
        if (!p.used || t - p.fire_ms < predict::kVerdictMs) continue;
        p.used = false;
        const bool hit = p.drop_at_ms >= 0;
        if (hit) {
            predict_hits_[p.rule]++;
            predict_w_hit_++;
            predict_lead_sum_ms_ += (uint64_t)p.drop_at_ms;
            predict_lead_n_++;
        } else {
            predict_false_[p.rule]++;
            predict_w_false_++;
        }
        const uint32_t dk = known > p.known && blocks >= p.blocks &&
                            stalls >= p.stalls ? known - p.known : 0;
        printf("ar8030: predict shadow verdict rule %c +500ms mcs %d->%d %s "
               "resent %.1f%% stall %.1f%% link-fallback %s\n",
               predict::kRules[p.rule].name, p.fire_label, label,
               hit ? ("drop_at +" + std::to_string(p.drop_at_ms) + "ms").c_str()
                   : "no drop",
               dk ? 100.0 * (blocks - p.blocks) / dk : -1.0,
               dk ? 100.0 * (stalls - p.stalls) / dk : -1.0,
               link_fallback_mode_.load() == 0 ? "off"
                   : ("R" + std::to_string(p.fire_rung) + "->R" +
                      std::to_string(link_fallback_rung_.load())).c_str());
    }

    predict::Sample s;
    const bool counters_ok = linked && radio_fw == 1 && resend_known_.load() &&
        predict_prev_valid_ && known > predict_prev_known_ &&
        blocks >= predict_prev_blocks_ && stalls >= predict_prev_stalls_;
    if (counters_ok && predict::margin_inputs_valid(snr_x10, label)) {
        s.valid = true;
        s.margin_db = link_fallback::margin_db(snr_x10 / 10.0, label);
        s.resent_rate = (double)(blocks - predict_prev_blocks_) /
                        (known - predict_prev_known_);
        s.fec_valid = predict::fec_usable(fec_raw, fec_age);
        s.fec = s.fec_valid ? fec_raw / 10000.0 : 0;
        predict_hist_.push(t, s.margin_db);
        s.slope_valid = predict_hist_.slope(s.slope_db_s);
        predict_last_margin_ = s.margin_db;
        predict_last_slope_ = s.slope_valid ? s.slope_db_s : 0.0;
        predict_valid_++;
        predict_w_valid_++;
    }
    predict_prev_blocks_ = blocks;
    predict_prev_known_ = known;
    predict_prev_stalls_ = stalls;
    predict_prev_valid_ = linked && radio_fw == 1 && resend_known_.load();

    if (s.valid) {
        for (int i = 0; i < predict::kRuleCount; i++) {
            if (!predict::fires(predict::kRules[i], s)) continue;
            if (predict_last_fire_ms_[i] &&
                t - predict_last_fire_ms_[i] < predict::kRefractoryMs)
                continue;
            predict_last_fire_ms_[i] = t;
            predict_last_fire_any_ms_ = t;
            predict_fires_[i]++;
            predict_w_fires_++;
            for (auto& p : predict_pending_) {
                if (p.used) continue;
                p.used = true;
                p.rule = i;
                p.fire_ms = t;
                p.fire_label = label;
                p.fire_rung = link_fallback_rung_.load();
                p.drop_at_ms = -1;
                p.blocks = blocks; p.known = known; p.stalls = stalls;
                break;
            }
            printf("ar8030: predict shadow fire rule %c margin %.1f dB slope %.1f dB/s "
                   "snr %.1f mcs %d bw %d fec %s resent %.1f%% link-fallback %s\n",
                   predict::kRules[i].name, s.margin_db, s.slope_db_s,
                   snr_x10 / 10.0, label, bw,
                   s.fec_valid ? (std::to_string(fec_raw / 100.0) + "%").c_str()
                               : "absent",
                   s.resent_rate * 100,
                   link_fallback_mode_.load() == 0 ? "off"
                       : ("R" + std::to_string(link_fallback_rung_.load()) + " score " +
                          std::to_string(link_fallback_score_.load())).c_str());
        }
    }

    if (t - predict_log_ms_ >= 5000) {
        predict_log_ms_ = t;
        printf("ar8030: predict shadow 5s ticks %u valid %u fires %u drops %u hit %u "
               "false %u fec_age_ms %llu margin %.1f slope %.1f rules A/B/C cum fires "
               "%u/%u/%u hits %u/%u/%u drops %u predicted %u\n",
               predict_w_ticks_, predict_w_valid_, predict_w_fires_,
               predict_w_drops_, predict_w_hit_, predict_w_false_,
               (unsigned long long)fec_age, predict_last_margin_,
               predict_last_slope_,
               predict_fires_[0], predict_fires_[1], predict_fires_[2],
               predict_hits_[0], predict_hits_[1], predict_hits_[2],
               predict_drops_, predict_drops_hit_);
        predict_w_ticks_ = predict_w_valid_ = predict_w_fires_ = 0;
        predict_w_drops_ = predict_w_hit_ = predict_w_false_ = 0;
    }
}
// Strips asked during the handshake: a sequence number none of its frames
// has, the handshake's own count left where it was.
void Ar8030Link::hs_ask_strips(int n, const char *when) {
    if (ctrl_sockfd < 0) return;
    const uint8_t keep = sky_proto.seq();
    sky_proto.set_seq((uint8_t)(0x40 + (hs_idr_n_++ & 0x1F)));
    std::vector<uint8_t> f = sky_proto.build_u8(sky::CMD_KA_STRIPS, (uint8_t)n);
    sky_proto.set_seq(keep);
    const int w = bb_socket_write(ctrl_sockfd, f.data(), (uint32_t)f.size(), 200);
    strips_asked_ms_ = now_ms();
    if (w > 0) echo_record_frame(f, strips_asked_ms_);   // its echo has a send to go with
    printf("ar8030: asked the air unit for %d strips a picture, %s (seq=0x%02X) -> %d\n", n, when, f[3], w);
}

// A handshake from the run loop, and what became of it. The radio's answer to a
// write says only that it queued the frame, and a link that went down while the
// ten went out has lost some of them, the video config or the power as likely
// as any: then all of it goes again, on the link that is up by then. At most
// kHsTries times for a link; after that the silent-video rule is what is left.
void Ar8030Link::run_handshake(bool link_up, int only_first) {
    const unsigned downs = link_downs_.load();
    hs_owed_ms_ = 0;
    hs_pump_ = true;                     // the video read in its pauses
    send_air_handshake(link_up, only_first);
    hs_pump_ = false;
    const bool dropped = link_downs_.load() != downs;
    if (!dropped && !hs_lost_) { hs_tries_ = 0; return; }
    if (++hs_tries_ > kHsTries) {
        printf("ar8030: HANDSHAKE STILL NOT WHOLE after %d more tries (%s, %d frames not taken) - "
               "the air unit may run without its settings\n", kHsTries, dropped ? "the link went down in it" : "link up", hs_lost_);
        return;
    }
    printf("ar8030: the handshake did not all get there (%s, %d frames not taken) - again (%d/%d)\n",
           dropped ? "the link went down in it" : "link up", hs_lost_, hs_tries_, kHsTries);
    hs_owed_ms_ = now_ms() + 300;
}

// The handshake's 250 ms pauses. Sent from the run loop it held the video
// reads for its whole 2.5 s: the radio's buffer overflowed, the backlog came
// at once at the end, and the gate (resync) only went live and asked for a
// keyframe after it - 3.6-4.1 s from link-up to a picture. Read the video
// here as the run loop does. Nothing is sent from it but a keyframe or
// strips ask (request_air_idr, hs_ask_strips: their own sequence numbers).
void Ar8030Link::hs_pause(int ms) {
    if (!hs_pump_ || sockfd < 0) { usleep((useconds_t)ms * 1000); return; }
    if (hs_buf_.size() < AR_READ_CHUNK) hs_buf_.resize(AR_READ_CHUNK);
    const uint64_t until = now_ms() + (uint64_t)ms;
    for (;;) {
        const uint64_t t = now_ms();
        // (The link down: what still comes is no picture of the next one's.)
        if (t >= until || *should_stop || drop_unseen()) return;
        const int left = (int)(until - t);
        int rd;
        const int pf = poll_fd(sockfd);
        if (pf >= 0) {
            rd = arlink_socket_read_now(sockfd, hs_buf_.data(), (uint32_t)hs_buf_.size());
            if (rd == 0) {
                struct pollfd q = { pf, POLLIN, 0 };
                const int pr = poll(&q, 1, left);
                if (pr > 0 && (q.revents & (POLLERR | POLLHUP | POLLNVAL))) {
                    usleep((useconds_t)left * 1000);   // the run loop sees to a dead socket
                    return;
                }
                if (pr <= 0) continue;
                rd = arlink_socket_read_now(sockfd, hs_buf_.data(), (uint32_t)hs_buf_.size());
            }
        } else {
            rd = bb_socket_read(sockfd, hs_buf_.data(), (uint32_t)hs_buf_.size(), left < 1 ? 1 : left);
        }
        if (rd <= 0) {
            if (rd < 0 && pf >= 0) { usleep((useconds_t)left * 1000); return; }
            usleep(2000);   // a read that failed at once: not round as fast as it can
            continue;
        }
        read_rx_us = arlink_socket_rx_ns ? arlink_socket_rx_ns(sockfd) / 1000 : 0;
        read_timeouts = 0;
        last_data_ms = now_ms();
        total_bytes += (unsigned long long)rd;
        consume(hs_buf_.data(), (size_t)rd);
    }
}

// Every paired unit as a candidate, on every target: the radio admits the
// AP it was told (BB_SET_AP_MAC) or any candidate - Open8030's DEV
// (src/dev.c ar_dev_idle_evaluate, from stock's 0x228a30) as stock's - so
// whichever unit is on links, and identify_peer() reads which. Stock pushes
// its whole pairing list this way, and so did the VRX Pro here all along; a
// native receiver named one unit at a time until #35, and a unit that was on
// waited for its turn (with three paired, 4 s in every 24). The answer
// (cand_rc_) decides whether try_next_peer() takes turns: only while the
// radio refuses the list (Open8030: -11 until it is ready).
void Ar8030Link::push_candidates(const char *why) {
    bb_dev_handle_t *dev = (bb_dev_handle_t *)bb_dev;
    if (!dev || (peers_.empty() && ap_index == 0)) return;   // (one asked for that is none: the list emptied)
    static_assert(sizeof(bb_conf_candidates_t) == 402, "BB_SET_CANDIDATES takes 402 bytes");
    bb_conf_candidates_t cand;
    memset(&cand, 0, sizeof(cand));
    cand.slot = (uint8_t)slot;   // the link's own, as its sockets
    int n = 0;
    const radio::Peer *cur = peer();
    if (cur) memcpy(cand.mac_tab[n++].addr, cur->data(), BB_MAC_LEN);
    for (const auto &q : peers_) {
        if (n >= BB_CONFIG_MAX_SLOT_CANDIDATE) break;
        if (cur && q == *cur) continue;
        memcpy(cand.mac_tab[n++].addr, q.data(), BB_MAC_LEN);
    }
    cand.mac_num = (uint8_t)n;
    const int r = ar_ioctl(dev, BB_SET_CANDIDATES, &cand, NULL);
    if (r != cand_rc_ || strcmp(why, "turn"))
        printf("ar8030: BB_SET_CANDIDATES(%d paired units, %s) -> %d\n", n, why, r);
    cand_rc_ = r;
}
