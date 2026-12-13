#include "receiver_controls.hpp"
#include "system/air/camera.hpp"
#include "system/air/encoder.hpp"
#include "system/air/power.hpp"
#include "system/air/bandwidth.hpp"
#include <algorithm>
#include <cstdio>
#include <stdexcept>

namespace kestrel_ui {
void ReceiverControls::update(BackendState& state, uint64_t now) {
    const auto g = ground_.state();
    const bool linked = g.link.active && g.link.state == gnd::kLinkUp &&
        g.link.last_update_ms && now / 1000 >= g.link.last_update_ms && now / 1000 - g.link.last_update_ms < 6000;
    const auto unit = unit_.state();
    auto& details = state.link;
    details.distance_m = linked ? g.dist_m : -1;
    details.bandwidth_step = linked ? g.link.bw_step : -1;
    details.air_power_mw = linked ? g.link.air_pwr_mw : 0;
    details.air_live_dbm = linked ? air_.state().live_dbm : 0;
    { const auto e0 = encoder_.state();
      details.race_mode = e0.race_mode; details.race_rung = e0.race_rung;
      details.race_score = e0.race_score; }
    details.video_mbps = linked ? g.video_mbps : 0;
    details.link_mbps = linked ? g.link.rx_data_rate_kbps / 1000.0f : 0;
    details.standby = linked && unit.low_power;
    details.vtx_temperature_valid = linked && unit.vtx_temp_valid;
    details.vtx_temperature_c = unit.vtx_cpu_c;
    const std::array<uint32_t,5> versions{camera_.version(),encoder_.version(),air_.version(),unit_.version(),ground_.version()};
    if (initialized_ && versions == versions_ && linked == connected_ && state.service.connected == service_connected_) return;
    service_connected_ = state.service.connected;
    initialized_ = true; versions_ = versions; connected_ = linked;
    const auto c = camera_.state(); const auto e = encoder_.state();
    const auto a = air_.state(); const auto u = unit_.state();
    const bool p1 = u.info.get("model").find("P1 Air") != std::string::npos;
    controls_.clear();
    auto choice = [&](const char* id, int value, bool known, bool supported,
                      std::vector<ReceiverChoice> choices, const char* why = "") {
        auto& control = controls_[id];
        control.value = value; control.known = linked && known;
        control.enabled = linked && known && supported;
        control.choices = std::move(choices);
        control.reason = !linked ? "Connect an air unit." : !supported ? why : !known ? "Waiting for the air unit's settings." : "";
    };
    // Values and labels match VRX Pro's on-wire domains. The camera rows the air
    // unit applies, as the VRX Pro's menu has them (UnitState::cam_settings):
    // those its info lists (cam_ctrl=: the Lites all of them, with White Balance's
    // Lock current; the P1 EV, White Balance Auto with Lock current and the
    // kelvin presets, Rotate, Saturation, Contrast, Sharpness, 3D DNR), all but
    // Lock current where it lists none (stock, an older kestrel-air). A kestrel-air
    // has said once its info came; a P1 that lists none applies none (its
    // settings echo back all the same: no proof the sensor has them).
    const char* cam_reason = "Not on this air unit: its camera has no such setting.";
    const bool cam_said = u.stock || (u.info.kestrel && !u.info.get("model").empty());
    const bool cam_listed = !u.info.get("cam_ctrl").empty() || !u.info.get("cam").empty();
    const uint16_t cam = !cam_said || (p1 && !cam_listed) ? 0 : u.cam_settings;
    auto has=[&](uint16_t bit){return (cam & bit) == bit;};
    const bool wb_lock=cam && air::cam_wb_lock(cam), wb_kelvin=cam && air::cam_wb_kelvin(cam);
    // The VRX Pro's own tables (system/air/camera.hpp), by the value on the wire.
    auto table=[](const int* values,const char* const* labels,int n) {
        std::vector<ReceiverChoice> out;
        for(int i=0;i<n;++i) out.push_back({values?values[i]:i,labels[i]});
        return out;
    };
    auto levels=[](int max) {
        std::vector<ReceiverChoice> out;
        for(int k=0;k<=max;++k) out.push_back({k,air::cam_auto_label(k)});
        return out;
    };
    choice("Rotate",c.angle,c.angle_n || c.camera_n,has(air::kCamRotate),table(nullptr,air::kRotateLabels,2),cam_reason);
    // Scene: not listed where the air unit says it has none (the P1 Air: no
    // other tuning to switch to), as the VRX Pro's menu leaves it out.
    if(!cam || has(air::kCamScene))
        choice("Scene",c.scene,c.camera_n,has(air::kCamScene),table(air::kSceneVals,air::kSceneLabels,air::kSceneCount),cam_reason);
    choice("EV",c.ev_x10,c.camera_n,has(air::kCamEv),table(air::kEvSteps,air::kEvLabels,air::kEvCount),cam_reason);
    // Auto, then what the air unit takes: Lock current (wb_lock, kestrel-air), the
    // kelvin presets (wb, or an air unit that lists nothing) - the VRX Pro's.
    std::vector<ReceiverChoice> wb{{0,"Auto"}};
    if(wb_lock) wb.push_back({-1,"Lock current"});
    if(wb_kelvin) for(int i=1;i<air::kWbCount;++i) wb.push_back({air::wb_kelvin(i),air::wb_label(i)});
    choice("White Balance",c.awb,c.camera_n,has(air::kCamWb),wb,cam_reason);
    if(wb_lock && controls_["White Balance"].enabled)
        controls_["White Balance"].reason=wb_kelvin ?
            "Auto adapts white balance; Lock current holds the current colors, a Kelvin preset the camera tuning's for that light, across restarts." :
            "Auto adapts white balance; Lock current holds the current colors across restarts.";
    else if(cam!=air::kCamAll && wb_kelvin && controls_["White Balance"].enabled)
        controls_["White Balance"].reason="Auto adapts white balance; a Kelvin preset holds the camera tuning's colors for that light.";
    choice("Saturation",c.sat,c.camera_n,has(air::kCamSat),levels(air::kCamSatMax),cam_reason);
    choice("Contrast",c.contrast,c.camera_n,has(air::kCamContrast),levels(air::kCamContrastMax),cam_reason);
    choice("Sharpness",c.sharp,c.camera_n,has(air::kCamSharpness),levels(air::kCamSharpMax),cam_reason);
    // 1 is the tuning's own (the air default), shown Auto as the OSD
    // menu maps it; unmapped it rendered as a bare "1" (run 47).
    choice("3D DNR",c.dnr3d==1?5:c.dnr3d,c.dnr_n || c.camera_n,has(air::kCamDnr3d),table(air::kDnrVals,air::kDnrLabels,air::kDnrCount),cam_reason);
    choice("Focus Mode",c.focus,c.camera_n,has(air::kCamFocus),{{0,"OFF"},{1,"ON"}},cam_reason);
    // The air unit's own video modes it can switch to: those its info lists
    // (modes=, the P1 Air: 540p60 where its sensor bins, 720p90, 1080p60),
    // else the universal ones
    // (720p60/100, 1080p60/100) plus any its features add (864p120/144 on a
    // Lite+, 720p90 on a P1 Air that lists none). Screen Mode Auto follows the
    // stream; 1080p100 is captured and decoded at 100 fps but this HDMI output
    // tops out at 1080p60.
    // The mode it runs stays in the list whatever its feature bits say (they
    // arrive after the mode at link-up), so the row names it.
    std::vector<ReceiverChoice> modes;
    int offered = 0;
    for (int i = 0; i < int(video_modes_.size()); i++) {
        const auto& v = video_modes_[i];
        const bool runs = air::video_mode_offered(u.modes_said, u.video_modes, u.features, i, v.need, v.listed_only);
        offered += runs;
        if (runs || i == c.video_mode) modes.push_back({i, v.name});
    }
    // A list of one (a P1 Air whose sensor driver has no 720p modes) is a
    // reading: nothing else to pick.
    const bool one_mode = u.modes_said && offered <= 1;
    choice("Video Mode", c.video_mode, c.mode_n && c.video_mode >= 0,
           (u.info.kestrel || u.stock) && !one_mode, modes,
           !one_mode ? "Requires a recognized air unit." :
           offered ? "This air unit runs this mode only: there is no other to pick." :
                     "This air unit lists no video mode this receiver has.");
    choice("Max Bitrate",e.max_kbps,true,u.info.kestrel,table(air::kArMaxBrVals,air::kArMaxBrLabels,air::kArMaxBrCount),
           "Requires an fpvOS air unit.");
    // Strips: only where both ends can (the feature bit), not listed otherwise.
    if(linked && (u.features & air::kFeatStrips))
        choice("Strips",e.strips,true,true,table(air::kArStripsVals,air::kArStripsLabels,air::kArStripsCount));
    // Early Strip: only where the air unit takes it live (its info's earlyfrac=1).
    if(linked && u.early_frac)
        choice("Early Strip",e.early_strip_frac,true,true,table(air::kArEarlyFracVals,air::kArEarlyFracLabels,air::kArEarlyFracCount));
    // Ring Cap: only where the air unit takes it live (its info's ringcap=1).
    if(linked && u.ring_cap)
        choice("Ring Cap",e.ring_cap_ms,true,true,table(air::kArRingCapVals,air::kArRingCapLabels,air::kArRingCapCount));
    // Bitrate Share: only where the air unit takes it live (bitrateshare=1).
    if(linked && u.bitrate_share)
        choice("Bitrate Share",e.bitrate_share,true,true,table(air::kArShareVals,air::kArShareLabels,air::kArShareCount));
    // Binning Filter: only where the air unit takes it live (binningfilter=1).
    if(linked && u.binning_filter)
        choice("Binning Filter",e.binning_filter,true,true,table(air::kArBinningVals,air::kArBinningLabels,air::kArBinningCount));
    // Codec Clock: only where the air unit takes it live (codecclock=1).
    if(linked && u.codec_clock)
        choice("Codec Clock",e.codec_clock,true,true,table(air::kArCodecClockVals,air::kArCodecClockLabels,air::kArCodecClockCount));
    // RDO Skip: only where the air unit takes it (rdoskip=1).
    if(linked && u.rdo_skip)
        choice("RDO Skip",e.rdo_skip,true,true,table(air::kArRdoSkipVals,air::kArRdoSkipLabels,air::kArRdoSkipCount));
    // Strip Shape: only where the air unit takes it live (stripshape=1).
    if(linked && u.strip_shape)
        choice("Strip Shape",e.strip_shape,true,true,table(air::kArStripShapeVals,air::kArStripShapeLabels,air::kArStripShapeCount));
    // Loop Filter: only where the air unit takes it (loopfilter=1).
    if(linked && u.loop_filter)
        choice("Loop Filter",e.loop_filter,true,true,table(air::kArLoopFilterVals,air::kArLoopFilterLabels,air::kArLoopFilterCount));
    // Strip Geom: only where the air unit takes it (stripgeom=1).
    if(linked && u.strip_geom)
        choice("Strip Geom",e.strip_geom,true,true,table(air::kArStripGeomVals,air::kArStripGeomLabels,air::kArStripGeomCount));
    // Search Prune: only where the air unit takes it (searchprune=1).
    if(linked && u.search_prune)
        choice("Search Prune",e.search_prune,true,true,table(air::kArSearchPruneVals,air::kArSearchPruneLabels,air::kArSearchPruneCount));
    // Strip Overlap: only where the air unit takes it (stripoverlap=1).
    if(linked && u.strip_overlap)
        choice("Strip Overlap",e.strip_overlap,true,true,table(air::kArStripOverlapVals,air::kArStripOverlapLabels,air::kArStripOverlapCount));
    // Chroma QP: only where the air unit takes it (chromaqp=1).
    if(linked && u.chroma_qp)
        choice("Chroma QP",e.chroma_qp,true,true,table(air::kArChromaQpVals,air::kArChromaQpLabels,air::kArChromaQpCount));
    // Queue Reorder: only where the air unit takes it (qreorder=1).
    if(linked && u.queue_reorder)
        choice("Queue Reorder",e.queue_reorder,true,true,table(air::kArQueueReorderVals,air::kArQueueReorderLabels,air::kArQueueReorderCount));
    // Predictive MCS: only where the air unit takes it (predict=1).
    if(linked && u.predict_mcs)
        choice("Predictive MCS",e.predict_mcs,true,true,table(air::kArPredictMcsVals,air::kArPredictMcsLabels,air::kArPredictMcsCount));
    // Byte Cap: only where the air unit takes it (bytecap=1).
    if(linked && u.byte_cap)
        choice("Byte Cap",e.byte_cap,true,true,table(air::kArByteCapVals,air::kArByteCapLabels,air::kArByteCapCount));
    // Decode Defer: ground only, always listed/editable (OFF
    // must be reachable without a link; nothing is sent to the
    // air unit either way).
    choice("Decode Defer",e.decode_defer,true,true,table(air::kArDecodeDeferVals,air::kArDecodeDeferLabels,air::kArDecodeDeferCount));
    { auto& rc = controls_["Decode Defer"];
      rc.known = true; rc.enabled = true;
      rc.reason = e.decode_defer == 0 ? "Off is today's behaviour and log lines exactly."
        : "SHADOW: ground log line only - was the previous bottom strip deferrable, centre reap by bottom overlap. No feed order changes, nothing dropped, nothing sent to the air unit."; }
    // E2E Timestamps: ground only, always listed/editable
    // (OFF must be reachable without a link; nothing is sent
    // to the air unit either way).
    choice("E2E Timestamps",e.e2e_ts,true,true,table(air::kArE2eTsVals,air::kArE2eTsLabels,air::kArE2eTsCount));
    { auto& rc = controls_["E2E Timestamps"];
      rc.known = true; rc.enabled = true;
      rc.reason = e.e2e_ts == 0 ? "Off is today's behaviour and log lines exactly."
        : e.e2e_ts == 1 ? "LOG: 5 s per-strip stage line in the ground log (enc/queue/radio/parse/dec wait+work/disp, glass bands panel-excluded). Nothing sent to the air unit."
        : "OSD: LOG plus a block on the stats screen - glass top/mid/bot p50/p95 (age at lit + exposure/2, panel excluded), stage p50, clock quality and n. Nothing sent to the air unit; no control loop reads it."; }
    // Grouped experiment profiles (run 71): ground-only grouping
    // over the rows above, derived from their values (CUSTOM when
    // they match no profile). Each listed only where the air unit
    // takes every underlying row it would set; Decode Defer and
    // E2E Timestamps are ground-only and always available.
    if(linked && u.rdo_skip && u.search_prune && u.loop_filter && u.chroma_qp) {
        choice("Fast Encode",
               air::fast_encode_profile(e.rdo_skip,e.search_prune,e.loop_filter,e.chroma_qp),
               true,true,table(air::kArFastEncodeVals,air::kArFastEncodeLabels,air::kArFastEncodeCount));
        if(controls_["Fast Encode"].enabled)
            controls_["Fast Encode"].reason=
                "ON sets RDO Skip ON, Search Prune BOTH, Loop Filter OFF, Chroma QP +12; "
                "OFF restores today's values. CUSTOM: the rows below were set individually.";
    }
    if(linked && u.strip_geom && u.strip_shape && u.strip_overlap) {
        choice("Strip Profile",
               air::strip_profile(e.strip_geom,e.strip_shape,e.strip_overlap),
               true,true,table(air::kArStripProfileVals,air::kArStripProfileLabels,air::kArStripProfileCount));
        if(controls_["Strip Profile"].enabled)
            controls_["Strip Profile"].reason=
                "MILD sets Strip Geom FRONT1, Strip Shape MILD, Strip Overlap 8; STRONG sets "
                "FRONT2, STRONG, 8; CURRENT restores today's values. CUSTOM: set individually.";
    }
    if(linked && u.queue_reorder && u.predict_mcs && u.byte_cap) {
        choice("Diagnostics",
               air::diagnostics_profile(e.queue_reorder,e.predict_mcs,e.byte_cap,e.decode_defer,e.e2e_ts),
               true,true,table(air::kArDiagnosticsVals,air::kArDiagnosticsLabels,air::kArDiagnosticsCount));
        if(controls_["Diagnostics"].enabled)
            controls_["Diagnostics"].reason=
                "SHADOW sets Queue Reorder, Predictive MCS, Byte Cap and Decode Defer to "
                "SHADOW and E2E Timestamps to LOG (OSD kept); OFF turns all five off. "
                "Log-only either way. CUSTOM: set individually.";
    }
    // TEMPORARY HTS Poke: only where the air unit takes it
    // (htspoke=1, sc231ai only). Session-only; the reason carries
    // the warning where it is seen before the row moves.
    if(linked && u.hts_poke) {
        choice("HTS Poke",e.hts_poke,true,true,table(air::kArHtsPokeVals,air::kArHtsPokeLabels,air::kArHtsPokeCount));
        if(controls_["HTS Poke"].enabled)
            controls_["HTS Poke"].reason="Bench poke: Camera Lock must be OFF. 2240 is normal.";
    }
    // Binned 544: only where the air unit takes it (binned544=1).
    if(linked && u.binned544)
        choice("Binned 544",e.binned544,true,true,table(air::kArBinned544Vals,air::kArBinned544Labels,air::kArBinned544Count));
    // TEMPORARY debug540 rows: only where the air unit takes them
    // (debug540=1). Each row edits its field of the packed value.
    if(linked && u.debug540) {
        choice("540 Debug",e.debug540&7,true,true,table(air::kArDebug540Vals,air::kArDebug540Labels,air::kArDebug540Count));
        choice("Scaler Ratio",(e.debug540>>3)&3,true,true,table(air::kArScalerRatioVals,air::kArScalerRatioLabels,air::kArScalerRatioCount));
        choice("Scaler Enable",(e.debug540>>5)&3,true,true,table(air::kArScalerEnableVals,air::kArScalerEnableLabels,air::kArScalerEnableCount));
        choice("Scaler Out",(e.debug540>>7)&3,true,true,table(air::kArScalerOutVals,air::kArScalerOutLabels,air::kArScalerOutCount));
    }
    // Race Mode: always listed and editable (OFF must be reachable
    // before/without a link); actuation needs race=1, and the reason
    // says truthfully when it cannot actuate.
    choice("Race Mode",e.race_mode,true,true,{{0,"OFF"},{1,"AUTO"},{2,"RACE"}});
    { auto& rc = controls_["Race Mode"];
      rc.known = true; rc.enabled = true;
      rc.reason = e.race_mode == 0 ? "Off is today's behaviour exactly."
        : !linked ? "Armed: actuates when an air unit that says race=1 links."
        : !u.race ? "This air unit does not take Race Mode (it never said race=1): score logs, nothing actuates."
        : e.race_score < 0 ? "No score signal (Open8030 resend map absent): ladder holds at R2."
        : "AUTO owns Link Profile and Ring Cap while active; Max Bandwidth/Bitrate ceilings still bind. Whole-picture DVR recording turns strips/beam racing off."; }
    // Max Exposure: only where the air unit takes it live (its info's maxexp=1).
    if(linked && (u.features & air::kFeatMaxExp))
        choice("Max Exposure",e.max_exp_us,true,true,table(air::kArMaxExpVals,air::kArMaxExpLabels,air::kArMaxExpCount));
    // Anti-Flicker likewise (antiflicker=1).
    if(linked && (u.features & air::kFeatAntiFlicker))
        choice("Anti-Flicker",e.antiflicker_hz,true,true,
               table(air::kArAntiFlickerVals,air::kArAntiFlickerLabels,air::kArAntiFlickerCount));
    // Share the legacy menu's mode/level mapping and per-air-unit limits: the
    // saved level fitted to this air unit's list, as the link sends it. Known
    // once the air unit has said what it is (prj), as in the legacy menu.
    const int power_now=ar_pwr_fit(a.prj,a.tx_power_want_mw,a.fine);
    const bool power_known=a.tx_power_want_mw>0 && a.prj>0;
    const bool automatic=ar_pwr_is_auto(power_now);
    int tops[kArPwrTopsMax];
    const int count=ar_pwr_tops(a.prj,a.fine,automatic,tops);
    std::vector<ReceiverChoice> powers, power_modes;
    for(int i=0;i<count;++i) powers.push_back({tops[i],kArPwrLevels[ar_pwr_index(tops[i])].label});
    for(int mode=0;mode<2;++mode)
        if(ar_pwr_pick(a.prj,a.fine,mode,ar_pwr_top(power_now))>=0)
            power_modes.push_back({mode,mode?"AUTO":"FIXED"});
    choice("power_mode",automatic,power_known,g.rf_caps & gnd::RF_CAP_POWER,power_modes,
           "The radio does not expose power control.");
    choice("power",ar_pwr_top(power_now),power_known,g.rf_caps & gnd::RF_CAP_POWER,powers,
           "The radio does not expose power control.");
    choice("max_bw",g.max_bw_mhz,true,g.radio_fw==1,table(kArMaxBwVals,kArMaxBwLabels,kArMaxBwCount),"Requires Open8030.");
    choice("bw_auto",g.bw_auto,true,g.radio_fw==1,{{0,"OFF"},{1,"AUTO"}},"Requires Open8030.");

    choice("standby",u.standby,u.standby_n,true,{{0,"OFF"},{1,"ON"}});
    std::vector<ReceiverChoice> mcs{{-1,"AUTO"}};
    for(int i=0;i<12;++i) mcs.push_back({i,"MCS "+std::to_string(i)});
    choice("max_mcs",g.max_mcs,true,g.radio_fw==1,mcs,"Requires Open8030.");
    choice("link_profile",g.link_profile,true,g.radio_fw==1,{{0,"LOW LATENCY"},{1,"BALANCED"},{2,"QUALITY"}},"Requires Open8030.");
    auto& fw=controls_["radio_firmware"]; fw.known=true; fw.text=g.radio_fw?"OPEN8030":"STOCK";
    fw.reason="Native SDIO firmware is supplied by fpvOS; live firmware replacement is not supported.";
    auto& bind=controls_["bind"]; bind.known=true; bind.enabled=state.service.connected; bind.action=true;
    bind.text=g.bind_state==gnd::BIND_RUNNING?"ENTER: CANCEL":"ENTER: BIND";
    if(g.bind_state==gnd::BIND_RUNNING) bind.reason="Binding: "+std::to_string(g.bind_secs_left)+" seconds remaining.";
    else if(g.bind_state==gnd::BIND_FAILED) bind.reason="No air unit found. Press OK to retry.";
    else if(g.bind_state==gnd::BIND_OK) bind.reason="Binding succeeded.";
    state.controls=controls_;
    state.air_info.clear();
    if(linked && u.info.version) {
        state.air_info["model"]=u.info.get("model");
        if(state.air_info["model"].empty()) state.air_info["model"]=ar_air_name(a.prj);
        state.air_info["hw_version"]=u.info.hw<0?"--":std::to_string(u.info.hw)+" / RF "+std::to_string(u.info.rf_hw);
        char serial[48]; std::snprintf(serial,sizeof(serial),"%s%06X",ar_air_sn_prefix(a.prj),u.info.chipid);
        state.air_info["sn"]=p1 && !u.info.chipid ? "--" : serial;
        state.air_info["sw_version"]=std::to_string(u.info.stock[0])+"."+std::to_string(u.info.stock[1])+"."+std::to_string(u.info.stock[2]);
        for(int i=0;i<u.info.kv_n;++i) state.air_info[u.info.kv[i].key]=u.info.kv[i].value;
        if(u.info.proto) state.air_info["proto"]=std::to_string(u.info.proto);
        std::string caps;
        for(int i=0;i<u.info.caps_n;++i) caps+=std::string(i?", ":"")+u.info.caps[i];
        if(!caps.empty()) state.air_info["caps"]=caps;
    }
}
std::string ReceiverControls::apply(const std::string& id,int value,uint64_t now) {
    BackendState current; current.service.connected=service_connected_; update(current,now); initialized_=false;
    const auto at=controls_.find(id);
    if(at==controls_.end() || !at->second.enabled) throw std::runtime_error(at==controls_.end()?"Control unavailable":at->second.reason);
    if(!at->second.action && std::none_of(at->second.choices.begin(),at->second.choices.end(),[&](const auto& x){return x.value==value;}))
        throw std::invalid_argument("Unsupported control value");
    if(id=="bind") {ground_.bind();return "Binding requested";}
    if(id=="Max Bitrate") encoder_.set_max_bitrate(value);
    else if(id=="Strips") encoder_.set_strips(value);
    else if(id=="Early Strip") encoder_.set_early_strip_frac(value);
    else if(id=="Ring Cap") encoder_.set_ring_cap(value);
    else if(id=="Bitrate Share") encoder_.set_bitrate_share(value);
    else if(id=="Binning Filter") encoder_.set_binning_filter(value);
    else if(id=="Codec Clock") encoder_.set_codec_clock(value);
    else if(id=="RDO Skip") encoder_.set_rdo_skip(value);
    else if(id=="Strip Shape") encoder_.set_strip_shape(value);
    else if(id=="Loop Filter") encoder_.set_loop_filter(value);
    else if(id=="Strip Geom") encoder_.set_strip_geom(value);
    else if(id=="Search Prune") encoder_.set_search_prune(value);
    else if(id=="Strip Overlap") encoder_.set_strip_overlap(value);
    else if(id=="Chroma QP") encoder_.set_chroma_qp(value);
    else if(id=="Queue Reorder") encoder_.set_queue_reorder(value);
    else if(id=="Predictive MCS") encoder_.set_predict_mcs(value);
    else if(id=="Byte Cap") encoder_.set_byte_cap(value);
    else if(id=="Decode Defer") encoder_.set_decode_defer(value);
    else if(id=="E2E Timestamps") encoder_.set_e2e_ts(value);
    // Grouped profiles (run 71): expand to the underlying rows'
    // existing setters, only where the value actually changes (a
    // recreate row already at its tuple value must not recreate
    // again). CUSTOM is individual control: applying it is a
    // no-op, the rows below keep whatever they hold.
    else if(id=="Fast Encode") {
        if(value==0 || value==1) {
            const auto e=encoder_.state(); const auto& t=air::kFastEncodeTuples[value];
            if(e.rdo_skip!=t.rdo_skip) encoder_.set_rdo_skip(t.rdo_skip);
            if(e.search_prune!=t.search_prune) encoder_.set_search_prune(t.search_prune);
            if(e.loop_filter!=t.loop_filter) encoder_.set_loop_filter(t.loop_filter);
            if(e.chroma_qp!=t.chroma_qp) encoder_.set_chroma_qp(t.chroma_qp);
        }
    }
    else if(id=="Strip Profile") {
        if(value>=0 && value<=2) {
            const auto e=encoder_.state(); const auto& t=air::kStripTuples[value];
            if(e.strip_geom!=t.strip_geom) encoder_.set_strip_geom(t.strip_geom);
            if(e.strip_shape!=t.strip_shape) encoder_.set_strip_shape(t.strip_shape);
            if(e.strip_overlap!=t.strip_overlap) encoder_.set_strip_overlap(t.strip_overlap);
        }
    }
    else if(id=="Diagnostics") {
        if(value==0 || value==1) {
            const auto e=encoder_.state();
            if(e.queue_reorder!=value) encoder_.set_queue_reorder(value);
            if(e.predict_mcs!=value) encoder_.set_predict_mcs(value);
            if(e.byte_cap!=value) encoder_.set_byte_cap(value);
            if(e.decode_defer!=value) encoder_.set_decode_defer(value);
            // SHADOW brings E2E LOG up from OFF and keeps OSD;
            // OFF turns E2E off with the shadows.
            if(value==1 && e.e2e_ts==0) encoder_.set_e2e_ts(1);
            if(value==0 && e.e2e_ts!=0) encoder_.set_e2e_ts(0);
        }
    }
    else if(id=="HTS Poke") encoder_.set_hts_poke(value);  // TEMPORARY
    else if(id=="Binned 544") encoder_.set_binned544(value);
    // TEMPORARY debug540: merge the row's field into the packed value.
    else if(id=="540 Debug") encoder_.set_debug540((encoder_.state().debug540&~7)|(value&7));
    else if(id=="Scaler Ratio") encoder_.set_debug540((encoder_.state().debug540&~(3<<3))|((value&3)<<3));
    else if(id=="Scaler Enable") encoder_.set_debug540((encoder_.state().debug540&~(3<<5))|((value&3)<<5));
    else if(id=="Scaler Out") encoder_.set_debug540((encoder_.state().debug540&~(3<<7))|((value&3)<<7));
    else if(id=="Race Mode") encoder_.set_race_mode(value);
    else if(id=="Max Exposure") encoder_.set_max_exposure(value);
    else if(id=="Anti-Flicker") encoder_.set_antiflicker(value);
    else if(id=="Video Mode") camera_.set_mode(value);
    else if(id=="power" || id=="power_mode") {
        const auto a=air_.state();
        const int now_mw=ar_pwr_fit(a.prj,a.tx_power_want_mw,a.fine);
        const bool mode=id=="power_mode" ? value!=0 : ar_pwr_is_auto(now_mw);
        const int top=id=="power" ? value : ar_pwr_top(now_mw);
        const int encoded=ar_pwr_pick(a.prj,a.fine,mode,top);
        if(encoded<0) throw std::invalid_argument("Unsupported TX power mode");
        air_.set_tx_power(encoded);
    }
    else if(id=="max_bw") ground_.set_max_bandwidth(value);
    else if(id=="bw_auto") ground_.set_bw_auto(value!=0);
    else if(id=="standby") unit_.set_standby(value!=0);
    else if(id=="max_mcs") ground_.set_max_mcs(value);
    else if(id=="link_profile") ground_.set_link_profile(value);
    else {
        const std::map<std::string,air::CameraField> fields{{"Rotate",air::CameraField::ANGLE},{"Scene",air::CameraField::SCENE},
            {"EV",air::CameraField::EV},{"White Balance",air::CameraField::AWB},{"Saturation",air::CameraField::SAT},
            {"Contrast",air::CameraField::CONTRAST},{"Sharpness",air::CameraField::SHARPNESS},{"3D DNR",air::CameraField::DNR3D},{"Focus Mode",air::CameraField::FOCUS}};
        auto f=fields.find(id); if(f==fields.end()) throw std::invalid_argument("Unknown receiver control");
        camera_.set(f->second,value);
    }
    // A queued transport operation is not an acknowledgement from the hardware.
    return "Change requested; waiting for receiver/air-unit state";
}
}
