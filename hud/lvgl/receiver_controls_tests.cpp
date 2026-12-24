#include "receiver_controls.hpp"
#include "controller.hpp"
#include "system/air/power.hpp"
#include <cstdio>
#include <algorithm>
#include <cstring>
#include <stdexcept>
using namespace kestrel_ui;
namespace {
void check(bool ok, const char* why) { if (!ok) throw std::runtime_error(why); }
template<class I, class S> struct Fake : I {
    S value{}; uint32_t revision=1; int calls=0, last=0;
    S state() const override { return value; }
    uint32_t version() const override { return revision; }
    void watch(bus::Waker*) override {}
    Ticket request(int v) { ++calls; last=v; return {uint32_t(calls),v}; }
};
struct Camera : Fake<air::Camera,air::CameraState> {
    air::CameraField field{};
    Ticket set(air::CameraField f,int v) override { field=f; return request(v); }
    Ticket set_mode(int v) override { return request(v); }
};
struct Encoder : Fake<air::Encoder,air::EncoderState> { int byte_cap_calls=0; Ticket set_max_bitrate(int v) override { return request(v); } Ticket set_max_exposure(int v) override { return request(v); } Ticket set_antiflicker(int v) override { return request(v); } Ticket set_strips(int v) override { return request(v); } Ticket set_early_strip_frac(int v) override { return request(v); } Ticket set_ring_cap(int v) override { return request(v); } Ticket set_bitrate_share(int v) override { return request(v); } Ticket set_binning_filter(int v) override { return request(v); } Ticket set_codec_clock_split(int v) override { return request(v); } Ticket set_rdo_skip(int v) override { return request(v); } Ticket set_strip_shape(int v) override { return request(v); } Ticket set_loop_filter(int v) override { return request(v); } Ticket set_hts_poke(int v) override { return request(v); } Ticket set_strip_geom(int v) override { return request(v); } Ticket set_search_prune(int v) override { return request(v); } Ticket set_strip_overlap(int v) override { return request(v); } Ticket set_chroma_qp(int v) override { return request(v); } Ticket set_queue_reorder(int v) override { return request(v); } Ticket set_predict_mcs(int v) override { return request(v); } Ticket set_byte_cap(int v) override { ++byte_cap_calls; return request(v); } Ticket set_decode_defer(int v) override { return request(v); } Ticket set_e2e_ts(int v) override { return request(v); } Ticket set_binned544(int v) override { return request(v); } Ticket set_debug540(int v) override { return request(v); } Ticket set_link_fallback_mode(int v) override { return request(v); } };
struct Air : Fake<air::Radio,air::RadioState> { bool take_resend(air::Resend&) override {return false;} uint64_t resends_dropped() const override {return 0;} Ticket set_tx_power(int v) override { return request(v); } };
struct Unit : Fake<air::Unit,air::UnitState> {
    Ticket set_standby(bool v) override { return request(v); }
};
struct Ground : Fake<gnd::Radio,gnd::RadioState> {
    Ticket set_firmware(int v) override {return request(v);}
    Ticket set_link_profile(int v) override {return request(v);}
    Ticket set_frame(int v) override {return request(v);}
    Ticket set_max_mcs(int v) override {return request(v);}
    Ticket set_max_bandwidth(int v) override {return request(v);}
    Ticket set_steady(bool v) override {return request(v);}
    Ticket set_bw_auto(bool v) override {return request(v);}
    Ticket set_channel(int v) override {return request(v);}
    Ticket set_channel_auto(bool) override {return {};}
    void region_changed() override {}
    void search_channels() override {request(0);}
    void scan_screen(bool) override {}
    void bind() override {request(0);}
    bool take_scan(gnd::ScanSample&) override {return false;}
    bool take_rate(float&) override {return false;}
    uint64_t dropped() const override {return 0;}
};
}
int main() {
    try {
        Camera camera; Encoder encoder; Air air; Unit unit; Ground ground;
        ReceiverControls controls(camera,encoder,air,unit,ground,
                                  {{"540p60",0,true},{"720p60",0},{"720p90",0x4000},{"720p100",0},{"864p120",0x40},
                                   {"864p144",0x100},{"1080p60",0},{"1080p100",0}});
        Model model; Controller controller(model); auto& state=model.backend;
        const auto now=monotonic_us();
        state.service.connected=true;
        ground.value.link.active=true; ground.value.link.state=gnd::kLinkUp;
        ground.value.link.last_update_ms=now/1000;
        ground.value.radio_fw=1; ground.value.rf_caps=gnd::RF_CAP_POWER;
        camera.value.camera_n=1; unit.value.info.version=true; unit.value.info.kestrel=true;
        unit.value.info.kv_n=1; std::strcpy(unit.value.info.kv[0].key,"model");
        std::strcpy(unit.value.info.kv[0].value,"BETAFPV P1 Air");
        ground.value.dist_m=42; ground.value.link.bw_step=4;
        ground.value.link.air_pwr_mw=101; ground.value.video_mbps=4.5f;
        ground.value.link.rx_data_rate_kbps=9700;
        unit.value.low_power=true; unit.value.vtx_temp_valid=false;
        controls.update(state,now);
        check(state.link.distance_m==42 && state.link.bandwidth_step==4 && state.link.air_power_mw==101 &&
              state.link.video_mbps==4.5f && state.link.link_mbps==9.7f && state.link.standby && !state.link.vtx_temperature_valid,
              "HUD consumes calibrated native units and actual standby without fabricating temperature");
        check(!state.controls.at("EV").enabled,"P1 settings echoes must not enable missing ISP controls");
        {
            // 3D DNR (run 47): the air default 1 is the tuning's own,
            // shown Auto (5), not a bare "1"; Off/Low/... pass through.
            camera.value.dnr3d=1; camera.value.dnr_n=1; ++camera.revision;
            controls.update(state,now);
            check(state.controls.at("3D DNR").value==5,"3D DNR 1 (tuning's) reads Auto");
            camera.value.dnr3d=0; ++camera.revision; controls.update(state,now);
            check(state.controls.at("3D DNR").value==0,"3D DNR 0 reads Off");
            camera.value.dnr3d=5; ++camera.revision; controls.update(state,now);
            check(state.controls.at("3D DNR").value==5,"3D DNR 5 reads Auto");
        }
        {
            // Video Mode: the modes any air unit has, those its feature bits
            // add, and always the one it runs (the bits arrive after it).
            auto offered=[&]{ std::string s; for(const auto& m:state.controls.at("Video Mode").choices) s+=m.label+" "; return s; };
            auto changed=[&]{ ++camera.revision; ++unit.revision; controls.update(state,now); };
            camera.value.mode_n=1; camera.value.video_mode=1; unit.value.features=0; changed();
            check(offered()=="720p60 720p100 1080p60 1080p100 ","Video Mode offers only what any air unit has without feature bits, and not listed-only 540p60");
            unit.value.features=0x40; changed();
            check(offered()=="720p60 720p100 864p120 1080p60 1080p100 ","Video Mode adds the modes the air unit's features give");
            unit.value.features=0x4000; changed();
            check(offered()=="720p60 720p90 720p100 1080p60 1080p100 ","Video Mode adds 720p90 where the air unit says it has it");
            unit.value.features=0; camera.value.video_mode=5; changed();
            check(offered()=="720p60 720p100 864p144 1080p60 1080p100 ","Video Mode names the running mode before its feature bit arrives");
            // An air unit that lists its modes (modes=) is offered those, and
            // no other its feature bits would give.
            unit.value.modes_said=true; unit.value.video_modes=1u<<1|1u<<6; unit.value.features=0x40;
            camera.value.video_mode=6; changed();
            check(offered()=="720p60 1080p60 ","Video Mode offers only the modes the air unit lists");
            check(state.controls.at("Video Mode").enabled,"Video Mode is a choice where it lists two");
            auto refused=[&](int mode){
                try { controls.apply("Video Mode",mode,now); } catch(const std::invalid_argument&) { return camera.calls==0; }
                return false;
            };
            check(refused(4) && refused(0),"A mode the air unit does not list is not asked for, 540p60 included");
            // The P1 Air: 720p90 and 1080p60, 720p90 asked for at 90; not
            // 720p60, 720p100 or 1080p100, which it would run as 1080p60, at
            // 90 and at 60.
            unit.value.video_modes=1u<<2|1u<<6; unit.value.features=0x4000; changed();
            check(offered()=="720p90 1080p60 " && state.controls.at("Video Mode").enabled,
                  "Video Mode offers a P1 Air its two modes");
            check(refused(0) && refused(1) && refused(3) && refused(7),
                  "A P1 Air is not asked for 540p60 it does not list, 720p60, 720p100 or 1080p100");
            // 540p dropped run 88: listed by air, never offered.
            unit.value.video_modes=1u<<0|1u<<2|1u<<6; changed();
            check(offered()=="720p90 1080p60 " && refused(0),
                  "Video Mode never offers 540p60 (dropped run 88)");
            // A P1 Air whose sensor driver has no 720p modes: 1080p60 alone,
            // named, with nothing to pick.
            unit.value.video_modes=1u<<6; unit.value.features=0; changed();
            check(offered()=="1080p60 ","Video Mode offers a P1 Air its 1080p60 alone");
            check(!state.controls.at("Video Mode").enabled &&
                  state.controls.at("Video Mode").reason.find("only")!=std::string::npos,
                  "Video Mode is a reading where the air unit runs one mode");
            // Listed but none of the list's: the one it runs, named.
            unit.value.video_modes=0; camera.value.video_mode=4; changed();
            check(offered()=="864p120 " && !state.controls.at("Video Mode").enabled,
                  "Video Mode names the running mode an unknown list leaves out, and offers no other");
            camera.value.mode_n=0; camera.value.video_mode=1; unit.value.features=0;
            unit.value.modes_said=false; unit.value.video_modes=0; changed();
        }
        {
            // Strips: listed only where both ends can (the feature bit), after
            // Max Bitrate, the air unit's count by value.
            check(!state.controls.count("Strips"),"Strips not listed without the feature bit");
            unit.value.features=air::kFeatStrips; encoder.value.strips=2; ++unit.revision; ++encoder.revision;
            controls.update(state,now);
            const auto& strips=state.controls.at("Strips");
            check(strips.enabled && strips.choices.size()==4 && strips.choices[0].label=="OFF" && strips.choices[3].value==4,
                  "Strips offers OFF/2/3/4 where both ends can");
            model.tab=0;
            const auto rows=model.rows(now);
            check(rows[2].id=="Strips" && rows[2].value=="2" && rows[2].editable,"Strips follows Max Bitrate and shows the count");
            controls.apply("Strips",3,now);
            check(encoder.calls==1 && encoder.last==3,"Strips asks the encoder for the count");
            encoder.calls=0; unit.value.features=0; ++unit.revision; controls.update(state,now);
            check(!state.controls.count("Strips"),"Strips goes when the bit does");
            // Max Exposure: listed only where the air unit takes it live, after
            // Max Bitrate and Strips, in us on the wire.
            check(!state.controls.count("Max Exposure"),"Max Exposure not listed without maxexp=1");
            unit.value.features=air::kFeatStrips|air::kFeatMaxExp; encoder.value.max_exp_us=4000;
            ++unit.revision; ++encoder.revision; controls.update(state,now);
            const auto& exp=state.controls.at("Max Exposure");
            check(exp.enabled && exp.choices.size()==9 && exp.choices[3].value==4000 && exp.choices[8].label=="OFF",
                  "Max Exposure offers 1 to 10 ms and OFF");
            const auto rows2=model.rows(now);
            check(rows2[2].id=="Strips" && rows2[3].id=="Early Strip" && rows2[4].id=="Codec Clock" && rows2[5].id=="Strip Overlap" && rows2[6].id=="Byte Cap" && rows2[7].id=="Ring Cap" && rows2[8].id=="Bitrate Share" && rows2[9].id=="Link Fallback" && rows2[10].id=="Max Exposure" && rows2[10].value=="4 ms" && rows2[10].editable,
                  "Max Exposure follows Strips and shows the cap");
            controls.apply("Max Exposure",2000,now);
            check(encoder.calls==1 && encoder.last==2000,"Max Exposure asks the encoder for the cap in us");
            encoder.calls=0; unit.value.features=air::kFeatMaxExp; ++unit.revision; controls.update(state,now);
            check(model.rows(now)[2].id=="Early Strip" && model.rows(now)[3].id=="Codec Clock" && model.rows(now)[4].id=="Strip Overlap" && model.rows(now)[5].id=="Byte Cap" && model.rows(now)[6].id=="Ring Cap" && model.rows(now)[7].id=="Bitrate Share" && model.rows(now)[8].id=="Link Fallback" && model.rows(now)[9].id=="Max Exposure","Link Fallback always listed, Max Exposure follows it");
            unit.value.features=0; ++unit.revision; controls.update(state,now);
            check(!state.controls.count("Max Exposure"),"Max Exposure goes when maxexp does");
            // Early Strip always present (visibility bug): held loud
            // without earlyfrac, editable persisted, sends when capable.
            unit.value.features=air::kFeatStrips|air::kFeatMaxExp; unit.value.early_frac=false;
            encoder.value.early_strip_frac=650; ++unit.revision; ++encoder.revision; controls.update(state,now);
            check(state.controls.count("Early Strip") && state.controls.at("Early Strip").enabled &&
                  state.controls.at("Early Strip").value==650 &&
                  state.controls.at("Early Strip").reason.find("HELD")!=std::string::npos,
                  "Early Strip present held without earlyfrac");
            encoder.calls=0; controls.apply("Early Strip",700,now);
            check(encoder.calls==1 && encoder.last==700,"Early Strip apply persists/sends held value");
            unit.value.early_frac=true; ++unit.revision; controls.update(state,now);
            check(state.controls.at("Early Strip").reason.find("HELD")==std::string::npos,
                  "Early Strip held clears with earlyfrac");
            check(state.controls.count("Codec Clock") && state.controls.at("Codec Clock").choices.size()==6,"Codec Clock six-state row always present");
            // Ring Cap: always present/editable, HELD loud without
            // ringcap=1 (persisted value visible, OFF reachable).
            check(state.controls.count("Ring Cap") && state.controls.at("Ring Cap").enabled &&
                  state.controls.at("Ring Cap").reason.find("HELD")!=std::string::npos,
                  "Ring Cap present held without ringcap=1");
            encoder.calls=0; controls.apply("Ring Cap",0,now);
            check(encoder.calls==1 && encoder.last==0,"Ring Cap OFF reachable without ringcap=1");
            unit.value.ring_cap=true; encoder.value.ring_cap_ms=8;
            ++unit.revision; ++encoder.revision; controls.update(state,now);
            const auto& cap=state.controls.at("Ring Cap");
            check(cap.enabled && cap.choices.size()==3 && cap.choices[0].label=="OFF" && cap.choices[1].value==8 && cap.choices[2].value==4,
                  "Ring Cap offers OFF/8 ms/4 ms where the air unit takes it");
            const auto rows_cap=model.rows(now);
            check(rows_cap[3].id=="Early Strip" && rows_cap[4].id=="Codec Clock" && rows_cap[7].id=="Ring Cap" && rows_cap[7].value=="8 ms" && rows_cap[7].editable &&
                  state.controls.at("Ring Cap").reason.find("HELD")==std::string::npos,
                  "Ring Cap follows Early Strip and shows the cap");
            encoder.calls=0;
            controls.apply("Ring Cap",4,now);
            check(encoder.calls==1 && encoder.last==4,"Ring Cap asks the encoder for the cap in ms");
            // Bitrate Share (run 44): always present/editable,
            // HELD loud without bitrateshare=1, after Ring Cap
            // and before Link Fallback, CURRENT first (today exactly).
            check(state.controls.count("Bitrate Share") && state.controls.at("Bitrate Share").enabled &&
                  state.controls.at("Bitrate Share").reason.find("HELD")!=std::string::npos,
                  "Bitrate Share present held without bitrateshare=1");
            encoder.calls=0; controls.apply("Bitrate Share",0,now);
            check(encoder.calls==1 && encoder.last==0,"Bitrate Share CURRENT reachable without bitrateshare=1");
            unit.value.bitrate_share=true; encoder.value.bitrate_share=420;
            ++unit.revision; ++encoder.revision; controls.update(state,now);
            const auto& share=state.controls.at("Bitrate Share");
            check(share.enabled && share.choices.size()==4 && share.choices[0].value==0 &&
                  share.choices[0].label=="CURRENT" && share.choices[1].value==500 &&
                  share.choices[2].value==420 && share.choices[3].value==360,
                  "Bitrate Share offers CURRENT/50/42/36% where the air unit takes it");
            const auto rows_share=model.rows(now);
            check(rows_share[7].id=="Ring Cap" && rows_share[8].id=="Bitrate Share" &&
                  rows_share[8].value=="42%" && rows_share[9].id=="Link Fallback" && rows_share[8].editable,
                  "Bitrate Share follows Ring Cap and shows the share");
            encoder.calls=0;
            controls.apply("Bitrate Share",500,now);
            check(encoder.calls==1 && encoder.last==500,"Bitrate Share asks the encoder for permille");
            encoder.calls=0; unit.value.bitrate_share=false; ++unit.revision; controls.update(state,now);
            check(state.controls.count("Bitrate Share") && state.controls.at("Bitrate Share").enabled &&
                  state.controls.at("Bitrate Share").value==420 &&
                  state.controls.at("Bitrate Share").reason.find("HELD")!=std::string::npos,
                  "Bitrate Share stays held visible when bitrateshare goes");
            // RDO Skip / Strip Shape (run 61): listed only where
            // the air unit takes them (rdoskip=1 / stripshape=1),
            // after Early Strip, OFF/CURRENT first (today exactly).
            check(!state.controls.count("RDO Skip"),"RDO Skip not listed without rdoskip=1");
            check(!state.controls.count("Strip Shape"),"Strip Shape not listed without stripshape=1");
            // Grouped profiles (run 71): not listed until every
            // underlying row they set is taken by the air unit.
            check(!state.controls.count("Fast Encode") && !state.controls.count("Strip Profile") &&
                  !state.controls.count("Diagnostics"),
                  "Profiles not listed without all their underlying caps");
            unit.value.rdo_skip=true; unit.value.strip_shape=true;
            encoder.value.rdo_skip=1; encoder.value.strip_shape=1;
            ++unit.revision; ++encoder.revision; controls.update(state,now);
            check(!state.controls.count("RDO Skip") && !state.controls.count("Strip Shape") &&
                  !state.controls.count("Fast Encode") && !state.controls.count("Strip Profile"),
                  "RDO/Shape/bundles absent even where advertised (deleted run 88)");
            // Loop Filter / HTS Poke (run 62): listed only where
            // the air unit takes them (loopfilter=1 / htspoke=1),
            // after Strip Shape, ON/2240 first (today exactly).
            check(!state.controls.count("Loop Filter"),"Loop Filter not listed without loopfilter=1");
            check(!state.controls.count("HTS Poke"),"HTS Poke not listed without htspoke=1");
            // Strip Geom / Search Prune (run 63): likewise gated
            // (stripgeom=1 / searchprune=1), after Loop Filter,
            // CURRENT first (today exactly).
            check(!state.controls.count("Strip Geom"),"Strip Geom not listed without stripgeom=1");
            check(!state.controls.count("Search Prune"),"Search Prune not listed without searchprune=1");
            // Strip Overlap: always present/editable, HELD loud
            // without stripoverlap=1 (persisted value visible,
            // 16 reachable); Chroma QP stays gated/deleted.
            check(state.controls.count("Strip Overlap") && state.controls.at("Strip Overlap").enabled &&
                  state.controls.at("Strip Overlap").reason.find("HELD")!=std::string::npos,
                  "Strip Overlap present held without stripoverlap=1");
            check(!state.controls.count("Chroma QP"),"Chroma QP not listed without chromaqp=1");
            // Queue Reorder / Predictive MCS (run 66): likewise
            // gated (qreorder=1 / predict=1), after Chroma QP,
            // OFF first (today exactly), SHADOW only.
            check(!state.controls.count("Queue Reorder"),"Queue Reorder not listed without qreorder=1");
            check(!state.controls.count("Predictive MCS"),"Predictive MCS not listed without predict=1");
            // Byte Cap: always present/editable, HELD loud
            // without bytecap=1, OFF/SOFT/HARD actuating labels.
            // Decode Defer (run 68): ground only, always listed.
            check(state.controls.count("Byte Cap") && state.controls.at("Byte Cap").enabled &&
                  state.controls.at("Byte Cap").reason.find("HELD")!=std::string::npos &&
                  state.controls.at("Byte Cap").choices.size()==3 &&
                  state.controls.at("Byte Cap").choices[1].label=="SOFT" &&
                  state.controls.at("Byte Cap").choices[2].label=="HARD",
                  "Byte Cap present held OFF/SOFT/HARD without bytecap=1");
            encoder.calls=0; controls.apply("Byte Cap",0,now);
            check(encoder.calls==1 && encoder.last==0,"Byte Cap OFF reachable without bytecap=1");
            encoder.calls=0; controls.apply("Strip Overlap",0,now);
            check(encoder.calls==1 && encoder.last==0,"Strip Overlap 16 reachable without stripoverlap=1");
            check(state.controls.count("Decode Defer"),"Decode Defer listed without air caps");
            unit.value.loop_filter=true; unit.value.hts_poke=true;
            unit.value.strip_geom=true; unit.value.search_prune=true;
            unit.value.strip_overlap=true; unit.value.chroma_qp=true;
            unit.value.queue_reorder=true; unit.value.predict_mcs=true;
            unit.value.byte_cap=true;
            encoder.value.loop_filter=0; encoder.value.hts_poke=2080;
            encoder.value.strip_geom=2; encoder.value.search_prune=3;
            encoder.value.strip_overlap=1; encoder.value.chroma_qp=2;
            encoder.value.queue_reorder=1; encoder.value.predict_mcs=1;
            encoder.value.byte_cap=1; encoder.value.decode_defer=1;
            ++unit.revision; ++encoder.revision; controls.update(state,now);
            check(!state.controls.count("Loop Filter"),"Loop Filter absent (deleted run 88)");
            const auto& hp=state.controls.at("HTS Poke");
            check(hp.enabled && hp.choices.size()==8 && hp.choices[0].value==2240 &&
                  hp.choices[0].label=="2240" && hp.choices[7].value==1960 &&
                  hp.choices[7].label=="1960" &&
                  hp.reason.find("2240 is normal")!=std::string::npos,
                  "HTS Poke offers 2240..1960 with the bench warning");
            check(!state.controls.count("Strip Geom"),"Strip Geom absent (deleted run 88)");
            check(!state.controls.count("Search Prune"),"Search Prune absent (deleted run 88)");
            check(state.controls.count("Strip Overlap") && state.controls.at("Strip Overlap").choices.size()==3,"Strip Overlap 16/8/0 present run102");
            check(!state.controls.count("Chroma QP"),"Chroma QP absent (deleted run 88)");
            const auto& qr=state.controls.at("Queue Reorder");
            check(qr.enabled && qr.choices.size()==2 && qr.choices[0].value==0 &&
                  qr.choices[0].label=="OFF" && qr.choices[1].value==1 &&
                  qr.choices[1].label=="SHADOW",
                  "Queue Reorder offers OFF/SHADOW where the air unit takes it");
            const auto& pm=state.controls.at("Predictive MCS");
            check(pm.enabled && pm.choices.size()==2 && pm.choices[0].value==0 &&
                  pm.choices[0].label=="OFF" && pm.choices[1].value==1 &&
                  pm.choices[1].label=="SHADOW",
                  "Predictive MCS offers OFF/SHADOW where the air unit takes it");
            const auto& bc=state.controls.at("Byte Cap");
            check(bc.enabled && bc.choices.size()==3 && bc.choices[0].value==0 &&
                  bc.choices[0].label=="OFF" && bc.choices[1].value==1 &&
                  bc.choices[1].label=="SOFT" && bc.choices[2].value==2 &&
                  bc.choices[2].label=="HARD" &&
                  bc.reason.find("HELD")==std::string::npos &&
                  state.controls.at("Strip Overlap").reason.find("HELD")==std::string::npos,
                  "Byte Cap offers OFF/SOFT/HARD, HELD clears with caps");
            const auto& dd=state.controls.at("Decode Defer");
            check(dd.enabled && dd.choices.size()==2 && dd.choices[0].value==0 &&
                  dd.choices[0].label=="OFF" && dd.choices[1].value==1 &&
                  dd.choices[1].label=="SHADOW",
                  "Decode Defer offers OFF/SHADOW without air caps");
            const auto rows_lf=model.rows(now);
            check(std::none_of(rows_lf.begin(),rows_lf.end(),[](const auto& r){
                      return r.id=="Fast Encode"||r.id=="Strip Profile"||r.id=="RDO Skip"||
                             r.id=="Strip Shape"||r.id=="Loop Filter"||r.id=="Strip Geom"||
                             r.id=="Search Prune"||r.id=="Chroma QP";}),
                  "deleted geometry rows absent from menu (run 88)");
            check(std::any_of(rows_lf.begin(),rows_lf.end(),[](const auto& r){return r.id=="Strip Overlap" && r.editable;}),
                  "Strip Overlap row present editable");
            check(std::any_of(rows_lf.begin(),rows_lf.end(),[](const auto& r){return r.id=="Byte Cap" && r.editable;}),
                  "Byte Cap row present editable");
            // Diagnostics control remains; its menu-row insertion
            // lives in hud/lvgl/model.cpp (coordinator lane).
            check(state.controls.count("Diagnostics"),"Diagnostics profile remains");
            encoder.value.e2e_ts=1; ++encoder.revision; controls.update(state,now);
            check(state.controls.at("Diagnostics").value==1 &&
                  state.controls.at("Diagnostics").reason.find("Byte Cap is unchanged")!=std::string::npos,
                  "Diagnostics SHADOW reads SHADOW with Byte Cap SOFT actuating (decoupled)");
            encoder.value.e2e_ts=0; ++encoder.revision; controls.update(state,now);
            // Profile apply expands to the underlying setters, only
            // where a value changes; CUSTOM is a no-op. The fake
            // encoder's state does not move, so counts are against
            // the tuple above: Fast ON already holds (0), Fast OFF
            // flips all four, Strip MILD flips Geom only (Shape
            // MILD and Overlap 8 already hold), Diagnostics SHADOW
            // adds E2E LOG only, Diagnostics OFF flips the four
            // shadows (E2E already OFF).
            encoder.calls=0; encoder.byte_cap_calls=0; controls.apply("Diagnostics",1,now);
            check(encoder.calls==1 && encoder.last==1 && encoder.byte_cap_calls==0,
                  "Diagnostics SHADOW adds E2E LOG, Byte Cap untouched");
            encoder.calls=0; encoder.byte_cap_calls=0; controls.apply("Diagnostics",0,now);
            // 3, not the old 4: the fourth call was the Byte Cap clear.
            check(encoder.calls==3 && encoder.byte_cap_calls==0,
                  "Diagnostics OFF asks the shadows off, actuating Byte Cap SOFT untouched");
            encoder.calls=0;
            controls.apply("HTS Poke",2240,now);
            check(encoder.calls==1 && encoder.last==2240,"HTS Poke asks the encoder for the HTS");
            encoder.calls=0;
            controls.apply("Queue Reorder",1,now);
            check(encoder.calls==1 && encoder.last==1,"Queue Reorder asks the encoder for SHADOW");
            encoder.calls=0;
            controls.apply("Predictive MCS",0,now);
            check(encoder.calls==1 && encoder.last==0,"Predictive MCS asks the encoder for OFF");
            encoder.calls=0;
            controls.apply("Byte Cap",2,now);
            check(encoder.calls==1 && encoder.last==2,"Byte Cap asks the encoder for HARD");
            encoder.calls=0;
            controls.apply("Strip Overlap",2,now);
            check(encoder.calls==1 && encoder.last==2,"Strip Overlap asks the encoder for 0");
            encoder.calls=0;
            controls.apply("Decode Defer",1,now);
            check(encoder.calls==1 && encoder.last==1,"Decode Defer asks for SHADOW");
            // E2E Timestamps (run 64, OSD run 67): ground
            // only, always listed/editable, OFF/LOG/OSD, at
            // the end of VIDEO.
            { const auto& e2e=state.controls.at("E2E Timestamps");
              check(e2e.enabled && e2e.choices.size()==3 &&
                    e2e.choices[0].label=="OFF" && e2e.choices[1].label=="LOG" &&
                    e2e.choices[2].label=="OSD",
                    "E2E Timestamps offers OFF/LOG/OSD without air caps"); }
            encoder.calls=0;
            controls.apply("E2E Timestamps",2,now);
            check(encoder.calls==1 && encoder.last==2,"E2E Timestamps asks for OSD");
            encoder.calls=0; unit.value.loop_filter=false; unit.value.hts_poke=false;
            unit.value.strip_geom=false; unit.value.search_prune=false;
            unit.value.strip_overlap=false; unit.value.chroma_qp=false;
            unit.value.queue_reorder=false; unit.value.predict_mcs=false;
            unit.value.byte_cap=false;
            ++unit.revision; controls.update(state,now);
            check(!state.controls.count("Loop Filter"),"Loop Filter goes when loopfilter does");
            check(!state.controls.count("HTS Poke"),"HTS Poke goes when htspoke does");
            check(!state.controls.count("Strip Geom"),"Strip Geom goes when stripgeom does");
            check(!state.controls.count("Search Prune"),"Search Prune goes when searchprune does");
            check(state.controls.count("Strip Overlap") && state.controls.at("Strip Overlap").enabled &&
                  state.controls.at("Strip Overlap").value==1 &&
                  state.controls.at("Strip Overlap").reason.find("HELD")!=std::string::npos,
                  "Strip Overlap stays held visible when stripoverlap goes");
            check(!state.controls.count("Chroma QP"),"Chroma QP goes when chromaqp does");
            check(!state.controls.count("Queue Reorder"),"Queue Reorder goes when qreorder does");
            check(!state.controls.count("Predictive MCS"),"Predictive MCS goes when predict does");
            check(state.controls.count("Byte Cap") && state.controls.at("Byte Cap").enabled &&
                  state.controls.at("Byte Cap").value==1 &&
                  state.controls.at("Byte Cap").reason.find("HELD")!=std::string::npos,
                  "Byte Cap SOFT stays held visible when bytecap goes");
            encoder.calls=0; controls.apply("Byte Cap",0,now);
            check(encoder.calls==1 && encoder.last==0,"Byte Cap OFF reachable after bytecap goes");
            encoder.calls=0; controls.apply("Strip Overlap",0,now);
            check(encoder.calls==1 && encoder.last==0,"Strip Overlap 16 reachable after stripoverlap goes");
            check(!state.controls.count("Fast Encode") && !state.controls.count("Strip Profile") &&
                  !state.controls.count("Diagnostics"),
                  "Profiles go when an underlying cap does (Diagnostics: queue/predict, not bytecap)");
            check(state.controls.count("Decode Defer"),"Decode Defer stays without air caps");
            encoder.calls=0; unit.value.rdo_skip=false; unit.value.strip_shape=false;
            ++unit.revision; controls.update(state,now);
            check(!state.controls.count("RDO Skip"),"RDO Skip goes when rdoskip does");
            check(!state.controls.count("Strip Shape"),"Strip Shape goes when stripshape does");
            encoder.calls=0; unit.value.ring_cap=false; ++unit.revision; controls.update(state,now);
            check(state.controls.count("Ring Cap") && state.controls.at("Ring Cap").enabled &&
                  state.controls.at("Ring Cap").value==8 &&
                  state.controls.at("Ring Cap").reason.find("HELD")!=std::string::npos,
                  "Ring Cap stays held visible when ringcap goes");
            encoder.calls=0; controls.apply("Ring Cap",0,now);
            check(encoder.calls==1 && encoder.last==0,"Ring Cap OFF reachable after ringcap goes");
            encoder.calls=0; unit.value.early_frac=false; ++unit.revision; controls.update(state,now);
            check(state.controls.count("Early Strip") &&
                  state.controls.at("Early Strip").reason.find("HELD")!=std::string::npos,
                  "Early Strip stays held when earlyfrac goes");
            unit.value.features=0; ++unit.revision; controls.update(state,now);
            // Anti-Flicker: listed only where the air unit takes it live, after
            // Max Exposure, in Hz on the wire.
            check(!state.controls.count("Anti-Flicker"),"Anti-Flicker not listed without antiflicker=1");
            unit.value.features=air::kFeatMaxExp|air::kFeatAntiFlicker; encoder.value.antiflicker_hz=50;
            ++unit.revision; ++encoder.revision; controls.update(state,now);
            const auto& af=state.controls.at("Anti-Flicker");
            check(af.enabled && af.choices.size()==3 && af.choices[0].value==0 && af.choices[0].label=="OFF" &&
                  af.choices[1].value==50 && af.choices[1].label=="50 Hz" &&
                  af.choices[2].value==60 && af.choices[2].label=="60 Hz","Anti-Flicker offers OFF, 50 Hz and 60 Hz");
            const auto rows4=model.rows(now);
            check(rows4[2].id=="Early Strip" && rows4[3].id=="Codec Clock" && rows4[6].id=="Ring Cap" && rows4[7].id=="Bitrate Share" && rows4[8].id=="Link Fallback" && rows4[9].id=="Max Exposure" && rows4[10].id=="Anti-Flicker" && rows4[10].value=="50 Hz" && rows4[10].editable,
                  "Anti-Flicker follows Max Exposure and shows the frequency");
            controls.apply("Anti-Flicker",60,now);
            check(encoder.calls==1 && encoder.last==60,"Anti-Flicker asks the encoder for the frequency in Hz");
            encoder.calls=0; unit.value.features=air::kFeatAntiFlicker; ++unit.revision; controls.update(state,now);
            check(model.rows(now)[9].id=="Anti-Flicker","Anti-Flicker follows Link Fallback without the others");
            unit.value.features=0; ++unit.revision; controls.update(state,now);
            check(!state.controls.count("Anti-Flicker"),"Anti-Flicker goes when antiflicker does");
        }
        {
            // Unlinked: Overlap/ByteCap/Ring/Share rows present,
            // enabled, HELD loud, OFF/16/CURRENT reachable.
            ground.value.link.active=false; ++ground.revision; controls.update(state,now);
            for(const char* id : {"Strip Overlap","Byte Cap","Ring Cap","Bitrate Share"})
                check(state.controls.count(id) && state.controls.at(id).enabled &&
                      state.controls.at(id).reason.find("HELD")!=std::string::npos,
                      "Overlap/ByteCap/Ring/Share present enabled HELD unlinked");
            encoder.calls=0; controls.apply("Byte Cap",0,now);
            check(encoder.calls==1 && encoder.last==0,"Byte Cap OFF reachable unlinked");
            encoder.calls=0; controls.apply("Strip Overlap",0,now);
            check(encoder.calls==1 && encoder.last==0,"Strip Overlap 16 reachable unlinked");
            encoder.calls=0; controls.apply("Ring Cap",0,now);
            check(encoder.calls==1 && encoder.last==0,"Ring Cap OFF reachable unlinked");
            encoder.calls=0; controls.apply("Bitrate Share",0,now);
            check(encoder.calls==1 && encoder.last==0,"Bitrate Share CURRENT reachable unlinked");
            // Run108 rename: the row ID, label, choices, help and
            // reasons are Link Fallback in unlinked, linked-but-
            // incapable, and capable states; values stay 0/1/2.
            encoder.value.link_fallback_mode=1; encoder.value.link_fallback_score=-1;
            unit.value.link_fallback=false;
            ++encoder.revision; ++unit.revision; controls.update(state,now);
            check(state.controls.count("Link Fallback") && !state.controls.count("Race Mode"),
                  "Link Fallback row ID renamed unlinked");
            {
                const auto& lf=state.controls.at("Link Fallback");
                check(lf.enabled && lf.value==1 && lf.choices.size()==3 &&
                      lf.choices[0].value==0 && lf.choices[0].label=="OFF" &&
                      lf.choices[1].value==1 && lf.choices[1].label=="AUTO" &&
                      lf.choices[2].value==2 && lf.choices[2].label=="LOCK R0",
                      "Link Fallback choices OFF/AUTO/LOCK R0");
                check(lf.reason.find("linkfallback=1")!=std::string::npos &&
                      lf.reason.find("Race Mode")==std::string::npos,
                      "Link Fallback unlinked reason renamed");
            }
            {
                bool found=false;
                for(const auto& row:model.rows(now)) if(row.id=="Link Fallback") {
                    found=true;
                    check(row.name=="Link Fallback" &&
                          row.help.find("LOCK R0 locks R0")!=std::string::npos &&
                          row.help.find("linkfallback=1")!=std::string::npos &&
                          row.help.find("Race Mode")==std::string::npos &&
                          row.help.find("RACE")==std::string::npos,
                          "Link Fallback unavailable/help row renamed");
                }
                check(found,"Link Fallback menu row present unlinked");
            }
            encoder.calls=0; controls.apply("Link Fallback",2,now);
            check(encoder.calls==1 && encoder.last==2,"Link Fallback LOCK R0 apply identity");
            ground.value.link.active=true; ++ground.revision; controls.update(state,now);
            check(state.controls.at("Link Fallback").reason.find("does not take Link Fallback")!=std::string::npos &&
                  state.controls.at("Link Fallback").reason.find("Race Mode")==std::string::npos,
                  "Link Fallback incapable-air reason renamed");
            unit.value.link_fallback=true; ++unit.revision; controls.update(state,now);
            check(state.controls.at("Link Fallback").reason.find("No score signal")!=std::string::npos,
                  "Link Fallback capable no-score reason");
            encoder.value.link_fallback_score=42; ++encoder.revision; controls.update(state,now);
            check(state.controls.at("Link Fallback").reason.find("AUTO owns Link Profile")!=std::string::npos,
                  "Link Fallback capable reason");
            encoder.value.link_fallback_mode=0; encoder.value.link_fallback_score=-1;
            unit.value.link_fallback=false;
            ++encoder.revision; ++unit.revision; controls.update(state,now);
        }
        check(state.controls.at("Max Bitrate").enabled,"P1 bitrate is supported");
        {
            // The VRX Pro's tables, by the value on the wire: an air unit
            // whose info lists no camera settings (the Lite) takes them all.
            std::strcpy(unit.value.info.kv[0].value,"Ascent Lite"); ++unit.revision; controls.update(state,now);
            const auto& rotate=state.controls.at("Rotate").choices;
            check(rotate.size()==2 && rotate[0].value==0 && rotate[1].value==1 && rotate[1].label=="180",
                  "Rotate sends 0/1 as the VRX Pro does, shown as 0/180");
            const auto& wb=state.controls.at("White Balance").choices;
            check(wb.size()==32 && wb.front().label=="Auto" && wb[1].value==4000 && wb.back().value==7000 && wb.back().label=="7000K",
                  "White balance is Auto plus 4000-7000 K");
            const auto& rates=state.controls.at("Max Bitrate").choices;
            check(rates.size()==13 && rates.front().label=="AUTO" && rates.back().value==40000,"Bitrate list is the VRX Pro's");
            check(state.controls.at("Scene").enabled && state.controls.at("Focus Mode").enabled,
                  "An air unit that lists no camera settings takes every one");
            std::strcpy(unit.value.info.kv[0].value,"BETAFPV P1 Air"); ++unit.revision; controls.update(state,now);
        }
        // Radio choices use wire values, preserve power mode, and reject
        // unsupported levels rather than exposing a combined mode/level list.
        air.value.prj=AR_AIR_LITE; air.value.tx_power_want_mw=25; ++air.revision;
        ground.value.max_bw_mhz=40; ++ground.revision; controls.update(state,now);
        check(state.controls.at("max_bw").choices.size()==5 && state.controls.at("max_bw").value==40,
              "Open8030 exposes AUTO and 5/10/20/40 MHz");
        state.vrx.connected=true;state.vrx.mcs=5;state.vrx.stamp_us=now;model.tab=1;
        const auto radio_rows=model.rows(now);
        auto has_row=[&](const char* id){return std::any_of(radio_rows.begin(),radio_rows.end(),
            [&](const auto& row){return row.id==id;});};
        check(has_row("max_bw") && has_row("power_mode"),"Native radio menu exposes both new controls");
        model.tab=0;
        controls.apply("max_bw",20,now);
        check(ground.last==20,"Bandwidth sends MHz, not menu index");
        controls.apply("max_bw",0,now); check(ground.last==0,"AUTO sends zero");
        bool bad_bw=false;
        try {controls.apply("max_bw",80,now);} catch(const std::invalid_argument&) {bad_bw=true;}
        check(bad_bw,"Reject unsupported bandwidth");
        // Link Profile: the radio config's profile index, sent live.
        check(has_row("link_profile") && state.controls.at("link_profile").choices.size()==3 &&
              state.controls.at("link_profile").value==1,"Native radio menu offers the three link profiles, BALANCED by default");
        controls.apply("link_profile",2,now); check(ground.last==2,"QUALITY sends profile 2");
        controls.apply("link_profile",0,now); check(ground.last==0,"LOW LATENCY sends profile 0");
        bool bad_profile=false;
        try {controls.apply("link_profile",3,now);} catch(const std::invalid_argument&) {bad_profile=true;}
        check(bad_profile,"Reject an unknown link profile");
        // Radio Frame: the pilot can take the short one back.
        check(has_row("radio_frame") && state.controls.at("radio_frame").choices.size()==2 &&
              state.controls.at("radio_frame").value==(ground.value.frame_mode==0?0:2),"Native radio menu offers Radio Frame, as the radio is asked for it");
        controls.apply("radio_frame",0,now); check(ground.last==0,"STANDARD sends frame mode 0");
        controls.apply("radio_frame",2,now); check(ground.last==2,"SHORT sends frame mode 2");
        // Auto Bandwidth: OFF by default (manual to the cap), AUTO sent live.
        check(has_row("bw_auto") && state.controls.at("bw_auto").choices.size()==2 &&
              state.controls.at("bw_auto").value==0,"Native radio menu offers Auto Bandwidth, OFF by default");
        controls.apply("bw_auto",1,now); check(ground.last==1,"AUTO sends bw_auto on");
        controls.apply("bw_auto",0,now); check(ground.last==0,"OFF sends bw_auto off");
        bool bad_bwa=false;
        try {controls.apply("bw_auto",2,now);} catch(const std::invalid_argument&) {bad_bwa=true;}
        check(bad_bwa,"Reject an unknown Auto Bandwidth value");
        controls.apply("power_mode",1,now);
        check(air.last==101,"Stock Lite AUTO selects its supported 100mW cap");
        air.value.tx_power_want_mw=101; ++air.revision; controls.update(state,now);
        check(state.controls.at("power").choices.size()==1 && state.controls.at("power").value==100,
              "Stock AUTO exposes only supported cap, separate from mode");
        controls.apply("power_mode",0,now); check(air.last==100,"FIXED preserves AUTO cap");
        // A level saved for another air unit (500mW AUTO from a Lite+) reads
        // as what this one runs, fitted as the link sends it: 100mW AUTO.
        air.value.tx_power_want_mw=501; ++air.revision; controls.update(state,now);
        check(state.controls.at("power_mode").value==1 && state.controls.at("power").value==100,
              "Saved power is fitted to the connected air unit");
        controls.apply("power_mode",0,now); check(air.last==100,"FIXED from a fitted AUTO keeps its level");
        // Before the air unit has said what it is, its levels are not known.
        air.value.prj=0; ++air.revision; controls.update(state,now);
        check(!state.controls.at("power").enabled && !state.controls.at("power_mode").enabled,
              "Power waits for the air unit's type");
        air.value.prj=AR_AIR_P1;air.value.fine=1;air.value.tx_power_want_mw=151;++air.revision;
        controls.update(state,now); controls.apply("power",200,now);
        check(air.last==201,"P1 power level edit preserves AUTO encoding");
        bool bad_power=false;
        try {controls.apply("power",500,now);} catch(const std::invalid_argument&) {bad_power=true;}
        check(bad_power,"P1 never offers unsupported 500mW");
        ground.value.radio_fw=0;++ground.revision;controls.update(state,now);
        check(!state.controls.at("max_bw").enabled && !state.controls.at("bw_auto").enabled,
              "Native width controls require Open8030");
        ground.value.radio_fw=1;ground.value.link.active=false;++ground.revision;controls.update(state,now);
        check(!state.controls.at("max_bw").enabled && !state.controls.at("power_mode").enabled,
              "Disconnected radio cannot apply power or bandwidth");
        ground.value.link.active=true;++ground.revision;controls.update(state,now);
        ground.calls=0;air.calls=0;encoder.calls=0;
        controls.apply("Max Bitrate",18000,now);
        check(encoder.calls==1 && encoder.last==18000,"Bitrate uses kbps, not an option index");
        bool rejected=false;
        try {controls.apply("Max Bitrate",18,now);} catch(const std::invalid_argument&) {rejected=true;}
        check(rejected && encoder.calls==1,"Invalid value must not reach transport");
        // Its info's cam_ctrl=, and the camera settings the link reads in it
        // (Ar8030Link::note_air_info: all of them where it has none).
        auto cam_ctrl=[&](const char* list) {
            unit.value.info.kv_n=list?2:1;
            std::strcpy(unit.value.info.kv[1].key,"cam_ctrl");
            std::strcpy(unit.value.info.kv[1].value,list?list:"");
            unit.value.cam_settings=list?air::cam_settings_of(list):air::kCamAll;
            ++unit.revision; controls.update(state,now);
        };
        cam_ctrl("ev,wb_lock");
        check(state.controls.at("EV").enabled && state.controls.at("White Balance").enabled,"P1 advertises implemented controls explicitly");
        check(!state.controls.at("Saturation").enabled && !state.controls.at("Rotate").enabled,"Capability list does not enable unrelated controls");
        controls.apply("White Balance",-1,now);
        check(camera.field==air::CameraField::AWB && camera.last==-1,"P1 lock uses its advertised value");
        rejected=false;
        try{controls.apply("White Balance",5200,now);}catch(const std::invalid_argument&){rejected=true;}
        check(rejected,"Uncalibrated Kelvin presets are not offered on P1");
        camera.value.ev_x10=-7;camera.value.awb=-1;++camera.revision;
        controls.update(state,now);
        model.menu_open=true;model.side=1;model.tab=0;model.stage=MenuStage::Browse;
        { const auto r=model.rows(now); model.selected=int(std::find_if(r.begin(),r.end(),
              [](const auto& row){return row.id=="EV";})-r.begin()); }
        controller.apply_receiver=[&](const std::string& id,int v){return controls.apply(id,v,monotonic_us());};
        // No Scene row where the air unit has none: EV follows Rotate.
        check(model.rows(now)[10].id=="EV" && model.rows(now)[10].value=="-0.7" && model.rows(now)[11].value=="Lock current",
              "Camera readback updates EV and signed WB lock");
        controller.key(Key::Enter);controller.key(Key::Down);controller.key(Key::Enter);
        check(camera.field==air::CameraField::EV && camera.last==-3,"Next edit starts from reported EV");
        check(model.rows(now)[10].value=="-0.7","Request alone must not claim application");
        camera.value.ev_x10=-3;++camera.revision;controls.update(state,now);
        check(model.rows(now)[10].value=="-0.3","Applied camera report completes edit");
        cam_ctrl("not_ev,wb_lock_extra");
        check(!state.controls.at("EV").enabled && !state.controls.at("White Balance").enabled,"Capability tokens require an exact match");
        cam_ctrl("rotate,ev,wb,wb_lock,sat,contrast,sharpness,3dnr");
        check(state.controls.at("Rotate").enabled && state.controls.at("Saturation").enabled &&
              state.controls.at("Contrast").enabled && state.controls.at("Sharpness").enabled &&
              state.controls.at("3D DNR").enabled,"P1 advertising its ISP settings enables them");
        check(!state.controls.count("Scene") && !state.controls.at("Focus Mode").enabled,
              "Unlisted P1 controls: Scene not listed, Focus Mode unavailable");
        controls.apply("White Balance",5200,now);
        check(camera.field==air::CameraField::AWB && camera.last==5200,"P1 advertising wb takes Kelvin presets");
        controls.apply("White Balance",-1,now);
        check(camera.field==air::CameraField::AWB && camera.last==-1,"P1 keeps Lock current beside Kelvin presets");
        cam_ctrl(nullptr);
        check(!state.controls.at("EV").enabled,"Reconnecting to older P1 firmware disables missing controls");
        std::strcpy(unit.value.info.kv[0].value,"Ascent Lite"); ++unit.revision;
        controls.update(state,now);
        controls.apply("White Balance",5200,now);
        check(camera.field==air::CameraField::AWB && camera.last==5200,"White balance uses Kelvin");
        controls.apply("EV",-7,now);
        check(camera.field==air::CameraField::EV && camera.last==-7,"EV uses tenths, including negative values");
        rejected=false;
        try{controls.apply("White Balance",-1,now);}catch(const std::invalid_argument&){rejected=true;}
        check(rejected,"A Lite that lists nothing has no Lock current");
        cam_ctrl("rotate,scene,ev,wb,wb_lock,sat,contrast,sharpness,3dnr,focus");
        check(state.controls.at("Rotate").enabled && state.controls.at("Scene").enabled &&
              state.controls.at("Focus Mode").enabled && state.controls.at("3D DNR").enabled,"A Lite listing all its settings keeps every row");
        controls.apply("White Balance",-1,now);
        check(camera.field==air::CameraField::AWB && camera.last==-1,"A Lite listing wb_lock takes Lock current");
        controls.apply("White Balance",5200,now);
        check(camera.field==air::CameraField::AWB && camera.last==5200,"A Lite keeps the Kelvin presets beside Lock current");
        cam_ctrl(nullptr);
        controls.update(state,now);
        state.vrx.connected=true; state.vrx.mcs=5; state.vrx.stamp_us=now;
        model.menu_open=true; model.side=1; model.tab=0; model.selected=1; model.stage=MenuStage::Browse;
        controller.apply_receiver=[&](const std::string& id,int v){return controls.apply(id,v,monotonic_us());};
        controller.key(Key::Enter); controller.key(Key::Down); controller.key(Key::Back);
        check(encoder.calls==1 && model.pending("Max Bitrate"),"Arrows and Back stage without sending");
        controller.key(Key::Enter); controller.key(Key::Enter);
        check(encoder.calls==2 && encoder.last==6000 && !model.pending("Max Bitrate"),"OK applies actual value exactly once");
        check(model.rows(now)[1].value=="AUTO","Queued request is not a hardware readback");
        controller.key(Key::Enter); controller.key(Key::Down);
        ground.value.link.active=false; ++ground.revision; controls.update(state,now);
        controller.tick(now);
        check(model.stage==MenuStage::Browse && !model.pending("Max Bitrate"),"Disconnect cancels pending remote edit");
        check(encoder.calls==2,"Disconnect must not send a stale setting");
        ground.value.link.active=true; ++ground.revision; controls.update(state,now);
        check(model.rows(now)[1].value=="AUTO","Reconnect follows live value without stale preview");
        controller.apply_receiver=[](const std::string&,int)->std::string {throw std::runtime_error("transport down");};
        controller.key(Key::Enter); controller.key(Key::Down); controller.key(Key::Enter);
        check(!model.pending("Max Bitrate") && model.rows(now)[1].value=="AUTO","Failed apply clears preview");
        check(model.feedback.find("transport down")!=std::string::npos,"Apply error is visible");
        controls.update(state,now+6000001);
        check(!state.controls.at("Max Bitrate").enabled && state.air_info.empty(),"Stale radio data disables controls and identity");
        ground.value.link.active=false; ++ground.revision; controls.update(state,now);
        controls.apply("bind",0,now);
        check(ground.calls==1,"Binding available without an air connection");
        // Run93 VIDEO eject deleted: unlinked tab0 survives tick.
        model.menu_open=true;model.side=1;model.tab=0;model.selected=0;model.stage=MenuStage::Browse;
        controller.tick(now);
        check(model.tab==0,"VIDEO tab reachable unlinked, no eject");
        std::puts("PASS: receiver values, capability gating, staged edits, disconnect and failure recovery");
        return 0;
    } catch(const std::exception& e) {std::fprintf(stderr,"FAIL: %s\n",e.what()); return 1;}
}
