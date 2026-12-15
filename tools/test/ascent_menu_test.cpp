#include "app/ascent_menu.hpp"
#include "radio/ar8030_sky.hpp"
#include "region/settings.hpp"
#include "hud/lvgl/controller.hpp"
#include "display/settings.hpp"
#include <cstdio>
#include <stdexcept>
#include <unistd.h>
using namespace kestrel_ui;
namespace {
void check(bool ok,const char* why) {if(!ok) throw std::runtime_error(why);}
struct Radio : gnd::Radio {
    gnd::RadioState value{}; gnd::ScanSample sample{}; bool have=false,fast=false; int changed=-1,auto_hop=-1;
    gnd::RadioState state() const override {return value;}
    uint32_t version() const override {return 0;}
    void watch(bus::Waker*) override {}
    Ticket set_firmware(int) override {return {};}
    Ticket set_link_profile(int) override {return {};}
    Ticket set_frame(int) override {return {};}
    Ticket set_max_mcs(int) override {return {};}
    Ticket set_max_bandwidth(int) override {return {};}
    Ticket set_steady(bool) override {return {};}
    Ticket set_bw_auto(bool) override {return {};}
    Ticket set_channel(int f) override {changed=f;return {1,f};}
    Ticket set_channel_auto(bool hop) override {auto_hop=hop?1:0;return {};}
    void region_changed() override {}
    void search_channels() override {changed=0;}
    void scan_screen(bool v) override {fast=v;}
    void bind() override {}
    bool take_scan(gnd::ScanSample& s) override {if(!have)return false;s=sample;have=false;return true;}
    bool take_rate(float&) override {return false;}
    uint64_t dropped() const override {return 0;}
};
}
int main() {
 try {
    char dir[]="ascent-menu-test-XXXXXX"; check(mkdtemp(dir),"Create private test directory");
    const std::string path=std::string(dir)+"/settings";
    {
      Settings settings; settings.load(path); zones::load(settings);
      ascent::RegionMenu regions; BackendState state; regions.update(state);
      check(!state.controls.at("country").enabled,"Country requires area");
      const int zone=zones::find("America/Toronto"), area=zones::zone(zone).area, country=zones::zone(zone).country;
      regions.apply("area",area); regions.apply("country",country); regions.apply("timezone",zone); regions.apply("licence",1);
      regions.update(state);
      check(zones::selected()==zone && state.controls.at("country").value==country,"Area, country and zone are coherent");
      bool failed=false; try {regions.apply("timezone",-1);} catch(const std::invalid_argument&) {failed=true;}
      check(failed && zones::selected()==zone,"Invalid dependent choice leaves region unchanged");
      settings.flush(); Settings loaded; loaded.load(path);
      check(loaded.get(region::setting::time_zone)=="America/Toronto" && loaded.get(region::setting::amateur_licence),"Region persists through shared settings");
      Model model; Controller controller(model); Radio radio; ascent::ChannelMenu channels(radio);
      auto now=monotonic_us(); model.backend.service.connected=true;
      model.backend.vrx.connected=true; model.backend.vrx.mcs=5; model.backend.vrx.stamp_us=now;
      radio.value.link.tx_freq=5800; radio.value.link.bw_step=4; radio.value.rf_caps=gnd::RF_CAP_CHAN;
      radio.sample.chan_num=3; radio.sample.last_update_ms=now/1000;
      radio.sample.freq_mhz[0]=5800; radio.sample.power_dbm[0]=-90;
      radio.sample.freq_mhz[1]=5820; radio.sample.power_dbm[1]=-95;
      radio.sample.freq_mhz[2]=5780; radio.sample.power_dbm[2]=-85;
      radio.have=true; channels.update(model.backend,now,true);
      check(radio.fast && model.backend.channels.readings.front().mhz==5780,"Scan sorted and fast polling requested");
      controller.apply_receiver=[&](const std::string& id,int value) {check(id=="channel","Channel dispatch");return channels.apply(value,model.backend);};
      model.channel_open=true; model.channel_mhz=5800;
      controller.key(Key::Up); check(model.channel_mhz==5820 && radio.changed==-1,"Quietest selects by peak without changing RF");
      controller.key(Key::Enter); check(radio.changed==5820,"OK requests selected frequency");
      controller.key(Key::Down); check(model.channel_mhz==5800,"Down returns to current link");
      model.channel_mhz=0; radio.changed=-1; controller.key(Key::Enter);
      check(radio.auto_hop==0 && radio.changed==0,"AUTO forgets the FIXED channel, then searches");
      now+=1000; radio.sample.last_update_ms=now/1000; radio.sample.power_dbm[1]=-110; radio.have=true;
      channels.update(model.backend,now,true);
      check(model.backend.channels.readings.back().peak_dbm==-95,"Peak holds for thirty seconds");
      channels.update(model.backend,now+7000000,true);
      bool stale=false; try {channels.apply(5800,model.backend);} catch(const std::runtime_error&) {stale=true;}
      check(stale,"Stale scan cannot retune");
      controller.key(Key::Back); check(!model.channel_open,"Back closes scan");
      model.clock=4; check(!model.clock_text(1730808000,now).empty(),"Always clock displays");
      model.clock=2; model.backend.media.video_monitored=true; model.backend.media.video_stamp_us=now;
      check(model.clock_text(1730808000,now).empty(),"Idle-only clock hides over fresh video");
      model.backend.media.video_stamp_us=0;
      check(!model.clock_text(1730808000,now).empty(),"Idle-only clock displays without video");
      // Run 58: every non-heading row in every tab carries help, and
      // the longest fits the menu's 20-line help area at ~60 chars a
      // line (the old 10-line cap cut Phase Target/Estimator/Slack
      // Floor before their rollback tail, silently).
      // Strip Hold (run106): default ON, row beside Tear Fallback
      // group in DISPLAY > ADVANCED, OFF/ON choices only.
      check(settings.get(display::setting::tear_hold)==1,"Strip Hold defaults ON");
      check(model.focus_row("tear_hold",now) && model.rows(now)[model.selected].id=="tear_hold" &&
            model.rows(now)[model.selected].name=="Strip Hold","Strip Hold row present");
      { auto& c=model.backend.controls["tear_hold"];
        c.known=true; c.enabled=true; c.value=1; c.text="ON";
        c.choices={{0,"OFF"},{1,"ON"}};
        check(model.focus_row("tear_hold",now),"Strip Hold row focusable with control");
        const auto row=model.rows(now)[model.selected];
        check(row.editable && row.value=="ON" && row.options.size()==2 &&
              row.options[0]=="OFF" && row.options[1]=="ON","Strip Hold OFF/ON choices, ON shown");
        c.enabled=false; c.reason="Strip Hold applies in TEAR front-buffer mode only.";
        check(model.focus_row("tear_hold",now) && model.rows(now)[model.selected].disabled,
              "Strip Hold disabled outside TEAR"); }
      for (int t = 0; t < 8; t++) {
        model.tab = t;
        for (const auto& row : model.rows(now)) {
          if (row.heading) continue;
          check(!row.help.empty(), "Every menu row carries help");
          check(row.help.size() <= 20 * 60, "Menu help fits the 20-line help area");
        }
      }
    }
    unlink(path.c_str()); rmdir(dir);
    puts("PASS: region persistence, dependent choices, channel controls, freshness, peak hold and clock"); return 0;
 } catch(const std::exception& e) {fprintf(stderr,"FAIL: %s\n",e.what()); return 1;}
}
