#include "controller.hpp"
#include <cstdio>
#include "system/gnd/radio.hpp"
#include "system/air/power.hpp"

namespace kestrel_ui {
namespace {
std::string number(float value, const char* format) {
    char text[80]; std::snprintf(text, sizeof(text), format, value); return text;
}
}
std::string Controller::recording_text(uint64_t now) const {
    if (!model_.backend.media.recording) return {};
    const auto seconds = was_recording_ && now >= recording_since_ ? (now - recording_since_) / 1000000 : 0;
    char text[40]; canopy::recording_label(text, sizeof(text), unsigned(seconds));
    return text;
}
HudData Controller::hud_data(uint64_t now,bool recording_snapshot) const {
    const auto& m = model_;
    if(!recording_snapshot && m.scene==SceneMode::GalleryPlayback) {
        auto data=m.backend.playback_hud?*m.backend.playback_hud:HudData{};
        data.enabled=m.hud_visible();data.show_status=false;
        data.theme=m.theme;data.text_scale=m.ui_scale;data.details=m.show_details;
        return data;
    }
    const auto& t = m.backend.vrx;
    const auto& f = m.backend.flight;
    const bool fresh = f.stamp_us && now >= f.stamp_us && now - f.stamp_us < 2000000;
    HudData data;
    data.text_scale=m.ui_scale;
    data.enabled = recording_snapshot || (m.hud_visible() && (m.show_hud || m.menu_open)); data.details = m.show_details; data.theme = m.theme; data.simulated = m.simulated;
    if (!data.enabled) { data.show_status = false; return data; }
    data.show_status = m.show_status(now); data.status = m.status(now);
    auto visual = m.visual;
    if (!visual.visible && m.menu_open && !recording_snapshot) {
        visual.visible = true; visual.rule = visual.shade = visual.block = 1;
        visual.idle_dim = visual.rail_dim = 0.65f;
    }
    for (int side = 0; side < 2; ++side) {
        auto& p = data.panels[side];
        p.visible = visual.visible && (recording_snapshot || m.show_hud || m.menu_open); p.fresh = fresh;
        p.picked = !recording_snapshot && m.menu_open && m.stage == MenuStage::Pick && m.side == side;
        p.shade = visual.shade; p.rule = visual.rule; p.block = visual.block;
        p.dim = visual.idle_dim; p.rail_dim = visual.rail_dim;
    }
    auto& left = data.panels[0]; auto& right = data.panels[1];
    // Armed colours both canopies' rules, as on the VRX Pro (hud_canopy.cpp);
    // only the left one says ARMED.
    left.armed = right.armed = fresh && f.arm == 1;
    const bool use_cell = m.per_cell && f.have_cell_v;
    left.upper_label = "CELL";
    left.recording = recording_text(now);
    left.lower_label = "SAG";
    if (fresh && (use_cell || f.have_pack_v)) {
        left.primary = number(use_cell ? f.cell_v : f.pack_v, "%.2f"); left.primary_unit = "V";
    }
    if (fresh && f.have_amps) { left.secondary = number(f.amps, "%.1f"); left.secondary_unit = "A"; }
    if (fresh && f.arm == 0) left.state = "DISARMED";
    else if (left.armed) {
        if (f.have_timer && now >= armed_since_ && now - armed_since_ >= 1800000) { char text[24]; std::snprintf(text, sizeof(text), "%d'%02d\"", f.timer_s / 60, f.timer_s % 60); left.state = text; }
        else left.state = "ARMED";
    }
    left.state_opacity = 1;
    if (fresh && f.have_cell_v) {
        left.upper_level = std::clamp((f.cell_v - 3.3f) / 0.9f, 0.0f, 1.0f);
        left.lower_level = std::clamp((cell_peak_ - f.cell_v) / 0.5f, 0.0f, 1.0f);
    }
    // The rows read as on the VRX Pro's canopy (hud/hud_canopy.cpp): what is
    // known, nothing in place of what is not.
    const bool have_mode = fresh && f.have_mode;
    left.detail1 = std::string("\xee\x80\x80   ") +
        (have_mode ? std::string(f.mode, std::find(f.mode, f.mode + sizeof(f.mode), '\0')) : std::string());
    const auto& link = m.backend.link;
    const bool linked = t.link_valid(now);
    const int distance = linked ? link.distance_m : -1;
    if (distance >= 0) left.detail1 += std::string(have_mode ? "  • " : "• ") + "\xee\x80\x82 " + (distance >= 1000 ? number(distance / 1000.0f, "%.2fkm") : std::to_string(distance) + "m");
    left.detail1_quiet = !have_mode && distance < 0;
    const bool temperature = t.local_fresh(now) && t.cpu_temperature_x100 != Telemetry::unavailable;
    // The VRX Pro's thresholds and words (render/software/canopy.hpp).
    const auto temperature_alert = canopy::temperature_alert;
    left.detail2 = "\xee\x80\x81   " + (temperature ? number(t.cpu_temperature_x100 / 100.0f, "VRX %.0fC") : "VRX --C");
    left.detail2_alert = temperature ? temperature_alert(t.cpu_temperature_x100 / 100.0f) : 0;
    // Local hardware readings may be absent independently of the RF link.
    left.detail2_tail = t.local_fresh(now) && t.voltage_mv > 0 ? "   " + number(t.voltage_mv / 1000.0f, "%.1fV") : std::string();
    if (t.local_fresh(now) && t.voltage_mv > 0) {
        const float volts = t.voltage_mv / 1000.0f;
        left.supply_alert = canopy::cell_alert(volts / canopy::supply_cells(volts));
    }
    const auto rc = m.rc_signal(now);
    right.upper_label = rc.label(); right.upper_level = rc.level(); right.lower_label = "VIDEO";
    if (fresh && f.have_speed) { right.primary = number(f.speed_kmh, "%.0f"); right.primary_unit = "km/h"; }
    if (distance >= 0) { right.secondary = std::to_string(distance); right.secondary_unit = "m"; }
    if (linked && link.standby) { right.state = "STANDBY"; right.state_opacity = 1; }
    if (visual.mark > 0) { right.state = "IDLE"; right.state_opacity = visual.mark; }
    right.lower_alert = warning_.level();
    // The VIDEO track is the range left, the warning's own blocks (as on the
    // VRX Pro), not the MCS rung.
    right.lower_level = m.link_range(now).norm;
    const bool frequency_valid = t.link_valid(now) && (t.frequency_mhz > 0 || t.frequency_raw != Telemetry::unavailable);
    const std::string frequency = t.frequency_mhz > 0 ? std::to_string(t.frequency_mhz) + " MHz" : std::to_string(t.frequency_raw);
    std::string power = "--mW";
    if (linked && link.air_power_mw > 0) {
        power = std::to_string(link.air_power_mw) + "mW";
        for (const auto& level : kArPwrLevels) if (level.mw == link.air_power_mw) power = level.label;
    }
    std::string channel;
    if (frequency_valid && t.frequency_mhz > 0)
        channel = std::to_string(t.frequency_mhz) + (linked ? std::string("@") + gnd::bw_step_label(link.bandwidth_step) : std::string()) + "MHz";
    const bool have_power = linked && link.air_power_mw > 0;
    const bool have_temp = linked && link.vtx_temperature_valid;
    std::string lead = !channel.empty() && have_power ? "VTX " + channel + " • " + power :
                       !channel.empty() ? "VTX " + channel : have_power ? "VTX " + power : std::string();
    if (have_temp) right.detail1 = lead.empty() ? std::string("VTX ") : lead + " • ";
    else right.detail1 = lead;
    right.detail1_tail = (have_temp ? number(link.vtx_temperature_c, "%.0fC") : std::string()) + "   \xee\x80\x80";
    right.detail1_alert = have_temp ? temperature_alert(link.vtx_temperature_c) : 0;
    const auto& v = m.backend.video;
    const bool video_fresh = v.stamp_us && now >= v.stamp_us && now - v.stamp_us < 2000000;
    const int fps = canopy::snapped_fps(v.fps);
    const std::string mode = video_fresh && v.height > 0 ? std::to_string(v.height) + "p" + (fps > 0 ? std::to_string(fps) : std::string()) : "--";
    const std::string rate = linked && link.video_mbps > 0.05f && link.link_mbps > 0.05f ?
        number(link.video_mbps, "%.1f") + "/" + number(link.link_mbps, "%.1fMbps") :
        linked && link.video_mbps > 0.05f ? number(link.video_mbps, "%.1fMbps") : "--";
    right.detail2 = rate + " • " + (video_fresh && v.latency_ms >= 0 ? "lat s0 " + number(v.latency_ms, "%.0fms") : "--") + " • " + mode;
    if (link.link_fallback_mode != 0 && link.link_fallback_rung >= 0)
        right.detail2 += " • R" + std::to_string(link.link_fallback_rung) + " " +
            (link.link_fallback_score >= 0 ? std::to_string(link.link_fallback_score) : std::string("--"));
    right.detail2 += "   \xee\x80\x81";
    // Renderer-neutral, display-ready instruments. The passive View never
    // infers units, cell count, capacity, signal source or telemetry freshness.
    auto add = [&](HudMetricId id, const char* label, bool valid, std::string value, const char* unit = "") -> HudMetric& {
        data.metrics.push_back({id, valid, false, 0, label, valid ? std::move(value) : "--", unit, {}});
        return data.metrics.back();
    };
    const bool pack = fresh && f.have_pack_v;
    const bool cell = fresh && f.have_cell_v;
    const float voltage = pack ? f.pack_v : f.cell_v;
    auto& volts = add(HudMetricId::Voltage, pack ? "PACK" : cell ? "CELL" : "PACK", pack || cell, number(voltage, "%.2f"), "V");
    volts.metered = true; volts.level = (pack || cell) ? std::clamp(voltage / (pack ? 30.0f : 5.0f), 0.0f, 1.0f) : 0;
    volts.scale = pack || !cell ? std::vector<std::string>{"0", "10", "20", "30"} : std::vector<std::string>{"0", "1", "2", "3", "4", "5"};
    add(HudMetricId::Current, "CURRENT", fresh && f.have_amps, number(f.amps, "%.2f"), "A");
    auto& signal = add(HudMetricId::Rc, rc.label(), rc.source != RcSource::Unavailable, std::to_string(rc.percent), "%");
    signal.metered = true; signal.level = rc.level(); signal.scale = {"0", "25", "50", "75", "100"};
    // t.mcs is the radio's index; the MCS it names is two under it (ar_mcs_label).
    auto& video = add(HudMetricId::Mcs, "VIDEO MCS", t.link_valid(now) && t.mcs >= 0, std::to_string(ar_mcs_label(t.mcs)));
    video.metered = true; video.level = right.lower_level;
    add(HudMetricId::FrequencyRaw, t.frequency_mhz > 0 ? "FREQUENCY" : "FREQ RAW", frequency_valid, frequency);
    add(HudMetricId::ReceiverVoltage, "RX SUPPLY", t.local_fresh(now) && t.voltage_mv > 0, number(t.voltage_mv / 1000.0f, "%.2f"), "V");
    add(HudMetricId::CpuTemperature, "VRX CPU", t.local_fresh(now) && t.cpu_temperature_x100 != Telemetry::unavailable, number(t.cpu_temperature_x100 / 100.0f, "%.0f"), "C");
    add(HudMetricId::RfTemperatureRaw, "RF TEMP RAW", t.fresh(now) && t.rf_temperature_raw != Telemetry::unavailable, std::to_string(t.rf_temperature_raw));
    add(HudMetricId::FlightState, "FC STATE", fresh && f.arm >= 0, f.arm == 1 ? "ARMED" : "DISARMED");
    add(HudMetricId::FlightMode, "MODE", fresh && f.have_mode, std::string(f.mode, std::find(f.mode, f.mode + sizeof(f.mode), '\0')));
    add(HudMetricId::FlightTimer, "FLIGHT TIMER", fresh && f.have_timer, std::to_string(f.timer_s), "s");
    add(HudMetricId::Speed, "SPEED", fresh && f.have_speed, number(f.speed_kmh, "%.0f"), "km/h");
    add(HudMetricId::Altitude, "ALTITUDE", fresh && f.have_alt, number(f.alt_m, "%.1f"), "m");
    add(HudMetricId::FcVariant, "FC", m.backend.serial.fresh(now) && !m.backend.serial.variant.empty(), m.backend.serial.variant);
    add(HudMetricId::FcFirmware, "FC FW", m.backend.serial.fresh(now) && !m.backend.serial.firmware.empty(), m.backend.serial.firmware);
    add(HudMetricId::MspFeed, "MSP FEED", m.backend.serial.fresh(now), "ACTIVE");
    add(HudMetricId::RfState, "RECEIVER LINK", t.fresh(now), t.link_valid(now) ? "RF CONNECTED" : m.status(now));
    add(HudMetricId::QualityRaw, "QUALITY RAW", t.link_valid(now) && t.quality_raw != Telemetry::unavailable, std::to_string(t.quality_raw));
    add(HudMetricId::DistanceRaw, "DISTANCE RAW", t.link_valid(now) && t.distance_raw != Telemetry::unavailable, std::to_string(t.distance_raw));
    add(HudMetricId::UiCadence, "UI LIMIT", true, std::to_string(m.fps), "Hz");
    return data;
}
} // namespace kestrel_ui
