#include "model.hpp"
#include "msp_names.hpp"
#include "hud/hud_theme.hpp"
#include <cctype>
#include <cstring>
#include <ctime>
#include <sstream>
#include <stdexcept>

namespace kestrel_ui {
namespace {
MenuRow reading(std::string id, std::string name, std::string value, std::string help) {
    return {std::move(name), std::move(value), false, std::move(id), std::move(help), {}};
}
MenuRow choice(std::string id, std::string name, int current, std::vector<std::string> options, std::string help) {
    const std::string value = options.at(size_t(current));
    return {std::move(name), value, true, std::move(id), std::move(help), std::move(options)};
}
}
const char* key_name(Key key) {
    static const char* names[] = {"menu", "up", "down", "left", "right", "enter", "back", "quit", "record"};
    return names[static_cast<unsigned>(key)];
}
bool parse_key(const std::string& text, Key& key) {
    if (text.size() > 32) return false;
    std::string normalized;
    for (unsigned char c : text) normalized += char(std::tolower(c));
    while (!normalized.empty() && std::isspace(static_cast<unsigned char>(normalized.back()))) normalized.pop_back();
    size_t first = normalized.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return false;
    normalized.erase(0, first);
    if (normalized == "ok" || normalized == "return") normalized = "enter";
    if (normalized == "esc" || normalized == "cancel") normalized = "back";
    if (normalized == "rec") normalized = "record";
    for (unsigned i = 0; i <= unsigned(Key::Record); ++i) if (normalized == key_name(static_cast<Key>(i))) { key = static_cast<Key>(i); return true; }
    return false;
}
std::string Model::status(uint64_t now) const {
    if (backend.media.video_monitored && backend.media.video_fresh(now)) return "RECEIVING VIDEO";
    const auto& telemetry = backend.vrx;
    if (!telemetry.fresh(now)) return telemetry.stamp_us ? "BACKEND STALE" : "WAITING FOR BACKEND";
    if (!telemetry.connected) return "NO RF LINK";
    if (telemetry.mcs < 0) return "LINK UP / NO VALID MCS";
    if (backend.media.video_monitored) return backend.media.video_fresh(now) ? "RECEIVING VIDEO" : "RF CONNECTED / WAITING FOR VIDEO";
    return "RF CONNECTED / VIDEO UNVERIFIED";
}
bool Model::show_status(uint64_t now) const {
    if(scene==SceneMode::GalleryPlayback)return false;
    // Decoded video is independent of RF telemetry (including recorded replay).
    // Never cover a fresh picture with the opaque idle scene.
    return backend.media.video_monitored ? !backend.media.video_fresh(now) : !backend.vrx.link_valid(now);
}
RcSignal Model::rc_signal(uint64_t now) const {
    const auto& flight = backend.flight;
    if (!flight.stamp_us || now < flight.stamp_us || now - flight.stamp_us >= 2000000) return {};
    // RSSI is signal strength, not packet delivery quality. Keep the source
    // distinct and prefer real LQ when a backend supplies it, including 0% LQ.
    if (flight.have_lq && flight.lq_pct >= 0 && flight.lq_pct <= 100)
        return {RcSource::LinkQuality, flight.lq_pct};
    if (flight.have_rssi && flight.rssi_pct >= 0 && flight.rssi_pct <= 100)
        return {RcSource::Rssi, flight.rssi_pct};
    return {};
}
SceneMode Model::scene_mode() const {
    if (scene == SceneMode::GalleryBrowse || scene == SceneMode::GalleryPlayback) return scene;
    return menu_open ? SceneMode::Menu : SceneMode::Live;
}
bool Model::hud_visible() const {
    const auto mode = scene_mode();
    return mode == SceneMode::Live || mode == SceneMode::Menu ||
        (mode == SceneMode::GalleryPlayback && playback_hud_enabled && bool(backend.playback_hud));
}
const char* Model::tab_name(int t) {
    static const char* names[] = {"VIDEO", "RADIO", "HUD", "DISPLAY", "DVR", "SYSTEM", "INFO", "SERIAL"};
    return names[t >= 0 && t < 8 ? t : 0];
}
std::vector<int> Model::side_tabs() const {
    if (side == 0) return {2, 3, 4, 5};
    return backend.vrx.connected ? std::vector<int>{0, 1, 7, 6} : std::vector<int>{1, 7, 6};
}
int Model::remembered_section() const {
    const auto tabs = side_tabs();
    return std::find(tabs.begin(), tabs.end(), remembered_tab_[side]) == tabs.end() ? tabs.front() : remembered_tab_[side];
}
int Model::first_row(uint64_t now) const {
    const auto items = rows(now);
    for (size_t i = 0; i < items.size(); ++i) if (!items[i].heading) return int(i);
    return 0;
}
bool Model::focus_row(const std::string& id, uint64_t now) {
    const int was_side = side, was_tab = tab;
    for (int s : {0, 1}) {
        side = s;
        for (int t : side_tabs()) {
            tab = t;
            const auto items = rows(now);
            for (size_t i = 0; i < items.size(); ++i)
                if (!items[i].heading && items[i].id == id) {
                    remembered_tab_[s] = t; selected = int(i); ++menu_version;
                    return true;
                }
        }
    }
    side = was_side; tab = was_tab;
    return false;
}
gnd::LinkRange Model::link_range(uint64_t now) const {
    return gnd::link_range(backend.vrx.link_valid(now), backend.vrx.mcs, backend.link.bandwidth_step,
                           backend.link.air_power_mw, backend.link.air_live_dbm);
}
std::vector<MenuRow> Model::rows(uint64_t now) const {
    // Labels/order/help mirror hud/osd_menu_rows.cpp. Do not give a control a
    // pretend value or accept an edit when this platform cannot apply it.
    auto unavailable = [&](std::string id, std::string name, std::string help) {
        const auto found = backend.controls.find(id);
        if (found != backend.controls.end()) {
            const auto& c = found->second;
            auto row = reading(id, name, c.known ? c.text : "--", help);
            for (const auto& option : c.choices) row.options.push_back(option.label);
            if (c.known && !c.choices.empty()) {
                int index = setting(id);
                row.value = index >= 0 && index < int(c.choices.size()) ? c.choices[index].label : std::to_string(c.value);
            }
            row.action = c.action && c.enabled;
            row.editable = c.enabled && !c.action && c.choices.size() > 1;
            row.disabled = !c.enabled;
            if (!c.reason.empty()) row.help += " " + c.reason;
            return row;
        }
        auto row = reading(std::move(id), std::move(name), "UNAVAILABLE", std::move(help));
        row.disabled = true;
        row.help += " Not yet supported on Ascent.";
        return row;
    };
    auto heading = [](const char* name) {
        auto row = reading(name, name, "", ""); row.heading = true; return row;
    };
    const auto& serial = backend.serial;
    if (tab == 0) {
        std::vector<MenuRow> result;
        // Scene where receiver_controls lists it (not on an air unit without it).
        const bool scene = !backend.controls.count("Rotate") || backend.controls.count("Scene");
        // Run 47: per-row help naming the default and the latency-relevant
        // fact; the generic line hid which rows are temporal (3D DNR),
        // which are tuning-relative (Auto = the tuning's value) and that
        // there is no WDR/HDR mode on the P1 Air to turn off.
        const std::pair<const char*, const char*> cam_rows[] = {
            {"Video Mode", "The air unit's capture format."},
            {"Max Bitrate", "Cap on the video bitrate. AUTO follows the link."},
            {"Rotate", "Turns the sensor image 180 degrees at the next pipeline restart."},
            {"Scene", "The camera tuning set (Race/Standard) where the air unit has more than one; the P1 Air has one and no WDR/HDR mode."},
            {"EV", "Auto-exposure target, in stops. Default 0. It moves the exposure/gain operating point, so it can lengthen exposure in the dark - Max Exposure still caps it."},
            {"White Balance", "Auto, Lock current, or a kelvin preset from the tuning. Default Auto."},
            {"Saturation", "Auto is the tuning's colour; 5 is the tuning's value, 1-10 scale it. Default Auto."},
            {"Contrast", "Auto is the tuning's gamma; 5 is the tuning's value, 1-10 scale it. Default Auto."},
            {"Sharpness", "Auto is the tuning's detail strength; 5 is the tuning's value. Default Auto. More sharpness is more detail for the encoder to spend bits on."},
            {"3D DNR", "Temporal noise reduction in the air ISP. Auto (the default) is the tuning's strength; Off removes the temporal filtering - cleaner motion edges, more grain for the encoder. Its latency cost is unmeasured; A/B it on span/glass, not on feel alone."},
            {"Focus Mode", "Encoder side QP: detail kept in the centre at the edges' expense."},
        };
        for (const auto& [name, help] : cam_rows)
            if (scene || strcmp(name, "Scene"))
                result.push_back(unavailable(name, name, help));
        // After Max Bitrate, each only where it can be had (receiver_controls
        // lists it then): Strips where both ends can, Early Strip where the
        // air unit takes it live, Max Exposure where the air unit takes it
        // live, then Anti-Flicker likewise - as the VRX Pro's menu has them.
        int at = 2;
        if (backend.controls.count("Strips"))
            result.insert(result.begin() + at++, unavailable("Strips", "Strips",
                "Each picture sent as strips of rows, the top one out of the air unit's encoder sooner: "
                "lower latency. More strips: lower still, but less detail in each and more joins where "
                "they meet. OFF: whole pictures."));
        if (backend.controls.count("Early Strip"))
            result.insert(result.begin() + at++, unavailable("Early Strip", "Early Strip",
                "How far into each strip the air unit's encoder starts on it, as a share of the strip's "
                "rows: sooner is less latency, too soon and the encoder reads rows the camera has not "
                "written yet (a torn picture). 65% is today's behaviour; 55-60% is bench only. Takes "
                "effect at the next picture. Needs VIDEO > Strips at 2 or more."));
        if (backend.controls.count("Binning Filter"))
            result.insert(result.begin() + at++, unavailable("Binning Filter", "Binning Filter",
                "The air ISP's binning_filter gate, one bit with no register image behind it: "
                "what it does to the picture is unmeasured. OFF is today's behaviour (the "
                "960x540 scaler output alone) and the safe default. A/B it at 540p: edges and "
                "field of view, sharpness, the air log's extent check and binning_filter "
                "readback. Applies LIVE; if the picture breaks, flip it back OFF."));
        if (backend.controls.count("Codec Clock"))
            result.insert(result.begin() + at++, unavailable("Codec Clock", "Codec Clock",
                "Wave521C codec clock on both ends, air encoder and this unit's decoder. "
                "DEFAULT is the bootloader rate, today's behaviour. Vendor software caps "
                "at 300 MHz; 400/500 are direct clock-source writes and 500 is the "
                "ceiling - 600 blacked the picture on device (noise, then black "
                "until changed back and restarted) and is gated out; a saved 600 "
                "clamps to 500. Step up one at a time and watch temperature and "
                "picture stability. Applies LIVE; temperature is logged while raised "
                "and 100 C reverts that end to 300 MHz. DEFAULT restores the "
                "bootloader rate only at next boot, so note the dmesg clock register "
                "before raising it."));
        // Grouped experiment profiles (run 71) head the experiment
        // block, above the individual rows they set: one flip for
        // the grouped bench cell, the rows below for the fallback
        // cells. CUSTOM means the underlying rows were set
        // individually and match no profile; selecting CUSTOM
        // changes nothing.
        if (backend.controls.count("Fast Encode"))
            result.insert(result.begin() + at++, unavailable("Fast Encode", "Fast Encode",
                "Grouped profile over the four encode rows below. OFF is today's behaviour "
                "exactly (RDO Skip OFF, Search Prune CURRENT, Loop Filter ON, Chroma QP "
                "CURRENT) and the safe default. ON sets all four to their bound-first "
                "experiment cells at once (RDO Skip ON, Search Prune BOTH, Loop Filter OFF, "
                "Chroma QP +12) for one grouped bench cell; only rows that change are sent, "
                "and each changed row recreates the encoder channel as its own flip would "
                "(brief picture break - bench/pre-flight). The individual rows stay "
                "editable: flip one after ON and this row reads CUSTOM, which is individual "
                "control and changes nothing when selected. Judge ON against OFF in one "
                "session (air log strip encode line, span/glass, PPS proofs for Loop Filter "
                "and Chroma QP first, quality on a complex scene); if the group gains or "
                "loses, the individual rows below isolate which lever. OFF is the rollback."));
        if (backend.controls.count("Strip Profile"))
            result.insert(result.begin() + at++, unavailable("Strip Profile", "Strip Profile",
                "Grouped profile over Strip Geom, Strip Shape and Strip Overlap below. "
                "CURRENT is today's behaviour exactly (Geom CURRENT, Shape CURRENT, Overlap "
                "16) and the safe default. MILD sets Geom FRONT1, Shape MILD, Overlap 8; "
                "STRONG sets Geom FRONT2, Shape STRONG, Overlap 8. Only rows that change "
                "are sent; Geom and Overlap recreate the encoder channel as their own flips "
                "would (brief picture break - bench/pre-flight, not mid-recording), Shape "
                "is live. The individual rows stay editable: flip one and this row reads "
                "CUSTOM (individual control, selecting it changes nothing). Judge margin "
                "and severe tears at fixed phase, not span (Geom grows span by design), "
                "plus seam stills at the joins and top-band quality; CURRENT is the "
                "rollback."));
        if (backend.controls.count("Diagnostics"))
            result.insert(result.begin() + at++, unavailable("Diagnostics", "Diagnostics",
                "Grouped profile over the shadow rows: Queue Reorder, Predictive MCS, Byte "
                "Cap and Decode Defer, plus E2E Timestamps. OFF is today's behaviour and "
                "log lines exactly and the safe default. SHADOW sets all four shadows to "
                "SHADOW and E2E Timestamps to LOG (an E2E OSD already set is kept); OFF "
                "turns all five off. Log-only either way: nothing is reordered, capped, "
                "predicted into the link or deferred, and no actuation cell exists behind "
                "any of them - safe to fly, and the grouped cell is the one to leave on "
                "for range flights. The individual rows stay editable: flip one and this "
                "row reads CUSTOM (individual control, selecting it changes nothing). OFF "
                "is the rollback."));
        if (backend.controls.count("RDO Skip"))
            result.insert(result.begin() + at++, unavailable("RDO Skip", "RDO Skip",
                "Skip rate-distortion optimisation in the air encoder (the Wave5 rdo_skip "
                "bit upstream defaults on; the vendor runs it off). OFF is today's behaviour "
                "exactly and the safe default. ON should encode faster; at the same bitrate "
                "the rate control pays in QP, so judge picture quality on a complex scene "
                "(foliage, fast pan), not a static room. A change recreates the encoder "
                "channel (a brief picture break) - bench/pre-flight, not in-flight flipping. "
                "Judge it on the air log's strip encode line (mean/min, coded KB) plus glass, "
                "OFF-ON-OFF in one session. OFF is the rollback."));
        if (backend.controls.count("Strip Shape"))
            result.insert(result.begin() + at++, unavailable("Strip Shape", "Strip Shape",
                "Per-strip bitrate shares at 4 strips. CURRENT is today's row-proportional "
                "split exactly. MILD/STRONG move bits from the top strips to the bottom at "
                "the same total (strip 0: 28.6% to 21.8%/17.6%): strip 0 gates the beam "
                "race, the bottom strips have most of a frame more slack and usually the "
                "detail. Top-band quality is what pays; looking down or indoors the detail "
                "is at the top and shaping starves it. Live, no picture break. Judge it on "
                "the air log's coded KB/strip (did the shares move?) plus span/margin and "
                "glass; CURRENT is the rollback."));
        if (backend.controls.count("Loop Filter"))
            result.insert(result.begin() + at++, unavailable("Loop Filter", "Loop Filter",
                "HEVC deblocking loop filter in the air encoder. ON is today's behaviour "
                "exactly and the safe default (SAO is already off in the shipped stream "
                "either way - this is deblock only). OFF should encode and decode faster; "
                "at the same bitrate the rate control pays in QP, so judge blocking on a "
                "complex scene (foliage, fast pan, gradients) and check the strip joins "
                "on a horizon, not a static room. A change recreates the encoder channel "
                "(a brief picture break) - bench/pre-flight, not in-flight flipping. "
                "Judge it on the air log's strip encode line (lf 1/0, mean/min, coded "
                "KB) plus span/glass, ON-OFF-ON in one session. ON is the rollback."));
        if (backend.controls.count("Strip Geom"))
            result.insert(result.begin() + at++, unavailable("Strip Geom", "Strip Geom",
                "Strip heights at 1080p 4 strips. CURRENT is today's 5/4/4/4 CTU-row "
                "split exactly (coded 336/288/288/264). FRONT1 4/4/4/5 and FRONT2 "
                "3/4/5/5 front-load the strips the beam reaches first - centre "
                "encode-out about 1/2 ms earlier in the model - but the last strip "
                "grows to 328 coded rows, so judge margin and severe tears at fixed "
                "phase, not span (span grows by design). FRONT1 joins at row 512, "
                "just above centre: check the seam on a horizon; FRONT2 joins keep "
                "off centre. Other modes stay CURRENT. A change recreates the "
                "encoder channel (a brief picture break) - bench/pre-flight, and "
                "not mid-recording (strip tracks size from the SPS). Judge on the "
                "air log's strip encode line (geom, per-strip mean/min, coded KB) "
                "plus margin/severe/glass, CURRENT-FRONT-CURRENT. CURRENT is the "
                "rollback."));
        if (backend.controls.count("Search Prune"))
            result.insert(result.begin() + at++, unavailable("Search Prune", "Search Prune",
                "Air encoder search pruning. CURRENT is vendor search exactly (both "
                "controls untouched) and the safe default. MERGE1 caps merge "
                "candidates 2 to 1, TMVP0 turns temporal MV prediction off, BOTH "
                "is both - each trims mode-decision work on inter blocks. Judge "
                "quality on a complex high-motion scene (foliage, fast pan), not "
                "a static room; the rate control pays in QP at the same bitrate. "
                "A change recreates the encoder channel (a brief picture break) - "
                "bench/pre-flight, not in-flight flipping. Judge it on the air "
                "log's strip encode line (prune, mean/min, coded KB) plus glass, "
                "CURRENT-cell-CURRENT in one session, Shape/Geom/RDO pinned. "
                "CURRENT is the rollback."));
        if (backend.controls.count("Strip Overlap"))
            result.insert(result.begin() + at++, unavailable("Strip Overlap", "Strip Overlap",
                "Rows each strip codes past its joins, cut off again on the ground. "
                "16 is today's behaviour exactly and the safe default. 8 codes 48 fewer "
                "rows a picture at 1080p 4 strips (about 0.3 ms serial encode in the "
                "model, the last strip moves too, so margin can improve at fixed phase) "
                "but the shown join rows sit 8 rows from the coded edge instead of 16: "
                "check the seam on a horizon and a sky gradient at joins 320/576/832, "
                "not a static room. A change recreates the encoder channel (a brief "
                "picture break) - bench/pre-flight, not in-flight flipping, and not "
                "mid-recording. Judge it on the air log's strip encode line (ov, "
                "per-strip mean/min, coded KB) plus margin/severe/glass, 16-8-16 in "
                "one session, Geom pinned CURRENT first. 16 is the rollback."));
        if (backend.controls.count("Chroma QP"))
            result.insert(result.begin() + at++, unavailable("Chroma QP", "Chroma QP",
                "PPS chroma QP offset in the air encoder (Cb and Cr alike). CURRENT is "
                "untouched, byte-for-byte, and the safe default. +6/+12 code chroma "
                "coarser; at fixed bitrate the rate control re-spends the saved bits on "
                "finer luma, so airtime does not fall - only entropy/transform work and "
                "the largest-picture tail can win, and converting bits to latency needs "
                "a paired Max Bitrate cut. FIRST bench gate: parse the PPS from a DVR "
                "capture and confirm pps_cb/cr_qp_offset is +6/+12 - if the firmware "
                "ignores it on the HEVC path the item is dead whatever the timings say. "
                "Judge colour bleeding on saturated edges (gates, flags, foliage), "
                "Focus Mode in its flown state. A change recreates the encoder channel "
                "(a brief picture break) - bench/pre-flight. Judge it on the air log's "
                "strip encode line (chroma, mean/min, coded KB mean/max) plus glass, "
                "CURRENT-+6-+12-CURRENT. CURRENT is the rollback."));
        if (backend.controls.count("Queue Reorder"))
            result.insert(result.begin() + at++, unavailable("Queue Reorder", "Queue Reorder",
                "SHADOW measurement only - nothing is reordered. OFF is today's "
                "behaviour exactly and the safe default. SHADOW makes the air unit "
                "log, every 5 s, how often strip 0 of a picture queues behind the "
                "previous picture's bottom strips in its local ring (the bytes a "
                "future reorder could overtake), split from the chip queue which "
                "cannot be reordered. No picture, timing or bitrate change; safe "
                "to fly. The data decides: actuation is built only if at least 3% "
                "of pictures show 1 ms or more of chip-ok opportunity on range "
                "flights into breakup (plus one clean flight), and killed if "
                "under 1% reach 0.5 ms at range. Fly it with Predictive MCS "
                "SHADOW and Debug Info on, Race/Ring Cap/Shape/Geom at flown "
                "values, and note the settings - the air log's qreorder shadow "
                "line carries them. OFF is the rollback."));
        if (backend.controls.count("Predictive MCS"))
            result.insert(result.begin() + at++, unavailable("Predictive MCS", "Predictive MCS",
                "SHADOW measurement only - nothing is predicted into the link. OFF "
                "is today's behaviour exactly and the safe default. SHADOW scores "
                "three margin/slope rules (A/B/C in the log) against MCS drops "
                "500 ms later, ground-side and log-only: no MCS cap, no bitrate "
                "cut, Race untouched. Safe to fly, Race on or off (off gives the "
                "clean labels). A bitrate pre-cut is built only if a rule reaches "
                "50% precision at 150 ms median lead over at least 3 range "
                "flights; otherwise this closes as a measured no. Fly it with "
                "Queue Reorder SHADOW and Debug Info on, settings noted. OFF is "
                "the rollback."));
        if (backend.controls.count("Byte Cap"))
            result.insert(result.begin() + at++, unavailable("Byte Cap", "Byte Cap",
                "SHADOW measurement only - no bitrate is capped. OFF is today's "
                "behaviour exactly and the safe default. SHADOW makes the air unit "
                "log, every 5 s, the scale a queue-aware byte cap would have asked "
                "for at each picture (a knee/floor grid from queue age), joined to "
                "that picture's bytes and queue time realised. No picture, timing "
                "or bitrate change; safe to fly. Actuation is built only if a grid "
                "cell binds at least 3% of pictures with bound queue p95 at least "
                "2 ms on range flights and a bench step test shows the encoder "
                "answering inside one picture; killed if queue age p99 stays under "
                "4 ms at range. Fly it with Queue Reorder, Predictive MCS and "
                "Decode Defer SHADOW, Debug Info on, settings noted - the air "
                "log's bytecap shadow line carries them. OFF is the rollback."));
        if (backend.controls.count("HTS Poke"))
            result.insert(result.begin() + at++, unavailable("HTS Poke", "HTS Poke",
                "TEMPORARY bench poke (HTS trim stage 1): shortens the sensor's line "
                "blanking live, frame length raised to hold 60 fps; readout falls about "
                "0.29 ms per 40 step at the bottom row. Camera Lock must be OFF - the "
                "air refuses the poke while it holds, and refuses Camera Lock while "
                "poked. 1080p60 only. Step down one at a time, about 30 s each, watch "
                "picture integrity (banding, dropped lines, black level - repeat the "
                "last clean step in the dark at high gain; seams may be Early Strip, "
                "raise it a notch and re-judge) and span p95 in the screen lock log; "
                "the air log carries readbacks and VIF/ISP/CVISP counter deltas. "
                "Exposure readings read high by the trim ratio while poked. 2240 "
                "restores normal exactly; a mode round-trip or air restart also does. "
                "Not saved: every start is 2240. Bench only, do not fly it."));
        if (backend.controls.count("Binned 544"))
            result.insert(result.begin() + at++, unavailable("Binned 544", "Binned 544",
                "Bench variant of 540p: OFF is the CVISP scaler 960x540 from the full "
                "1920x1080 readout. ON loads the sensor 2x2-binned at 960x544 (a "
                "multiple-of-8 height; 540 is not) at the NEXT 540p selection - select "
                "1080p, then 540p again - and the encoder crops 544 to 540. Tests "
                "whether the ISP refused binned 960x540 over height alignment. "
                "Fail-fast to 1080p if it does not start."));
        if (backend.controls.count("540 Debug"))
            result.insert(result.begin() + at++, unavailable("540 Debug", "540 Debug",
                "TEMPORARY bench menu (kept until the 540 variant is settled - "
                "the discriminator is not benched yet): variant for the next "
                "540p selection - select 1080p, then 540p again. OFF is normal "
                "(scaler, or Binned 544 if that is ON). SCALER forces the 2:1 "
                "scaler, BIN GATE adds the binning_filter bit, BINNED 544 forces "
                "the binned sensor, WIDTH-LIE declares the binned frame 1920x544, "
                "ROW-BIN bins sensor rows only (1920x540, full FOV) and the scaler "
                "halves width to 960x540. "
                "Applied registers and scaler readbacks are in the air log "
                "(debug540/scaler540). "
                "A stall falls back to 1080p; OFF + round-trip restores normal."));
        if (backend.controls.count("Ring Cap"))
            result.insert(result.begin() + at++, unavailable("Ring Cap", "Ring Cap",
                "Bound how long encoded video may queue on the air unit before it is sent. "
                "Past the cap the encoder pauses and pictures repeat instead of arriving late; "
                "a picture queued over 25 ms is dropped whole. OFF is today's behaviour. "
                "8 ms first: 4 ms can pause on normal radio jitter and cost frame rate. "
                "Check the air unit's 5 s log ring lines for the queue it bounds."));
        if (backend.controls.count("Bitrate Share"))
            result.insert(result.begin() + at++, unavailable("Bitrate Share", "Bitrate Share",
                "A/B test: the video's flat share of link throughput. CURRENT is today's behaviour "
                "exactly (about 57% at a strong link, less at low MCS, and the exposure coefficient "
                "can raise it). 50/42/36% are the Race rung shares without the rest of a rung: "
                "smaller pictures, less queueing, less detail. Capped at today's share, so it "
                "only ever lowers the bitrate; Race Mode wins while active and Max Bitrate still "
                "binds. Judge it on the air log's ring verdict line plus span and glass, A/B/A "
                "in one session. CURRENT is the rollback."));
        result.insert(result.begin() + at++, unavailable("Race Mode", "Race Mode",
            "Signal-score ladder: AUTO steps share, resend cap, Ring Cap and focus QP between R0 Race (50% share, cap 2), R1 Cruise (42%, cap 3) and R2 Weak (36%, cap 4, MCS 6, 20 MHz) as the link fades and recovers; RACE locks R0. Down fast, up one rung per 10 s. OFF is today's behaviour exactly. Needs an air unit that says race=1 and Open8030 both ends for the score; without them nothing actuates. AUTO owns Link Profile/Ring Cap while active and restores yours on OFF; Max Bandwidth/Bitrate ceilings and your Slack Floor permission still bind (R1/R2 raise the effective floor to 4.0 ms)."));
        if (backend.controls.count("Max Exposure"))
            result.insert(result.begin() + at++, unavailable("Max Exposure", "Max Exposure",
                "Longest exposure the camera's auto exposure may use. It only binds when the "
                "camera would expose longer (indoors/dark; no effect in bright light): the gain "
                "makes up the light until it runs out, then the picture darkens instead. Shorter: "
                "less motion blur and half the exposure less glass latency (the HUD lat number "
                "excludes exposure), more grain when dark. OFF, the default: the tuning table's "
                "own - 10 ms before any gain, up to 16.5 ms in the dark. Saved here and resent "
                "at link-up; the air unit does not store it."));
        if (backend.controls.count("Anti-Flicker"))
            result.insert(result.begin() + at++, unavailable("Anti-Flicker", "Anti-Flicker",
                "Stops mains lighting from flickering or banding in the picture by holding the camera's "
                "exposure at whole mains half-cycles. Pick your mains frequency (50 Hz: Europe, most of Asia; "
                "60 Hz: the Americas). Latency: none on the P1 Air and AIO, which only shorten the exposure; "
                "the Ascent Lite lengthens a short one to a half-cycle indoors: up to 4 ms more at 60 Hz, "
                "5 ms at 50 Hz, and more motion blur. No effect in bright light, or with Max Exposure under "
                "10 ms (50 Hz) or 8 ms (60 Hz)."));
        // Last VIDEO rows, appended not inserted: always-on
        // diagnostics must not shift the camera rows above.
        if (backend.controls.count("Decode Defer"))
            result.push_back(unavailable("Decode Defer", "Decode Defer",
                "Ground-only SHADOW measurement - no decode order changes and "
                "nothing is dropped. OFF is today's behaviour and log lines "
                "exactly. SHADOW logs, every 5 s, how often the previous "
                "picture's bottom strip was still queued unfed when a newer top "
                "strip was fed (the only strips a future defer could hold), and "
                "centre-strip decode time split by bottom-strip overlap. "
                "Actuation is built only if deferrable reaches 3% of pictures "
                "at range with overlap reap p95 at least 0.5 ms over clean; "
                "killed under 1% or a split under 0.2 ms. Nothing is sent to "
                "the air unit. OFF is the rollback."));
        if (backend.controls.count("E2E Timestamps"))
            result.push_back(unavailable("E2E Timestamps", "E2E Timestamps",
                "Ground-only end-to-end stage timing. OFF is today's behaviour "
                "and log lines exactly. LOG adds a 5 s line per strip (enc, air queue, "
                "radio, header parse, decode wait and work, display) with unified "
                "percentiles, picture sequence range and clock quality, plus glass "
                "age-at-lit bands with panel response excluded and named. OSD is LOG "
                "plus that readout on the stats screen: glass top/mid/bot p50 and p95, "
                "stage p50 of the slowest strip, clock quality and n. Nothing is "
                "sent to the air unit and no control loop reads it. OFF is the rollback."));
        return result;
    }
    if (tab == 1) {
        std::vector<MenuRow> result;
        if (!backend.vrx.link_valid(now))
            result.push_back(unavailable("bind", "Bind", "Pairs this VRX with an air unit; shown only while unlinked. Enter opens a 120 s window: hold the air unit's bind button until its LED turns red. Enter again cancels. A bound unit is saved and rejoined at boot."));
        else {
            result.push_back(unavailable("channel", "Channel", "Where the link sits, what is on every channel and what your country allows."));
            result.push_back(unavailable("power_mode", "TX Power Mode", "FIXED holds the selected power; AUTO uses it as the upper limit. Available levels depend on the air unit."));
            result.push_back(unavailable("power", "TX Power", "The air unit's video TX power; this VRX's uplink follows the same level. More reaches further and runs hotter. Standby and a hot air unit sit below the level asked for."));
        }
        if (backend.vrx.link_valid(now) && backend.controls.count("max_mcs")) result.push_back(unavailable("max_mcs", "Max MCS", "The highest receive MCS this radio's policy may use. AUTO is not uncapped: the Link Profile still caps 40 MHz (MCS 8 LOW LATENCY/BALANCED, MCS 10 QUALITY), and Race R2 caps at MCS 6. A lower Max MCS binds below those: fewer resends and a steadier tail, less throughput. Receive side only; the air unit's uplink MCS follows its own policy."));
        if (backend.vrx.link_valid(now) && backend.controls.count("link_profile")) result.push_back(unavailable("link_profile", "Link Profile", "LOW LATENCY drops the rate at the first errored frames and drops a block stalled 2 frames at both ends instead of resending it (resend cap 2/off 4): steady latency, a picture given up now and then, a softer picture indoors. QUALITY follows the signal and lets resends repair what is lost, uncapped: the most picture, latency varies more. BALANCED, the default: as QUALITY (resends uncapped), at most MCS 8 at 40 MHz. Race Mode owns this while active and restores yours on OFF. Applied at once, no restart."));
        if (backend.vrx.link_valid(now) && backend.controls.count("max_bw")) result.push_back(unavailable("max_bw", "Max Bandwidth", "Limit the video link width. AUTO sends no cap here (the radio config's range is the limit) and caps the air unit at 40 MHz. 5 and 10 cap this radio only; the air unit's cap is 20. Whether the width follows the signal under the cap is Auto Bandwidth."));
        if (backend.vrx.link_valid(now) && backend.controls.count("bw_auto")) result.push_back(unavailable("bw_auto", "Auto Bandwidth", "AUTO: the link width follows the signal under the Max Bandwidth cap, narrowing at range instead of erroring at 40 MHz, widening again close in. Each step re-forms the link briefly. OFF, the default: manual to the cap. OFF is sent only from the menu, not at link-up, so a radio whose config enables it (VRX Pro) keeps following the signal until toggled. Applied at once, no restart."));
        result.push_back(unavailable("radio_firmware", "VRX Radio Firmware", "This VRX's own radio firmware. The air unit's is not changed."));
        if (backend.vrx.link_valid(now)) result.push_back(unavailable("standby", "Auto Standby", "The air unit parks itself at standby power (13 dBm, one TX path) while idle. This is that setting, saved on the air unit - not its state now, which the HUD STANDBY label shows. Arming always leaves standby; a hot air unit on the bench parks anyway, even with this OFF."));
        return result;
    }
    if (tab == 2) {
        std::vector<MenuRow> result{
            choice("hud", "HUD Style", show_hud ? 1 : 0, {"OFF", hud_style == "vector" ? "VECTOR" : "CANOPY"}, "Which overlay is drawn over the video: OFF, or the canopy side panels. Saved; applies as it is nudged."),
            backend.bf_available?choice("bf_osd", "Betaflight OSD", bf_osd, {"OFF","ON"}, "Draw Betaflight's own OSD across the screen. The elements are Betaflight's: enable and place them there; the canopy reads its figures off this canvas and hides the ones it shows itself. Elements that overlap can lose their glyphs and read wrong."):
                reading("bf_osd","Betaflight OSD","ASSETS MISSING","Install the generated Betaflight glyph atlas.")};
        if (show_hud && hud_style != "vector") result.push_back(choice("per_cell", "Canopy Voltage", per_cell ? 0 : 1, {"PER CELL", "PACK"},
            "The canopy's headline voltage: PER CELL reads the same on any pack size; PACK is the whole pack. Needs the Betaflight battery element (see Betaflight OSD)."));
        result.push_back(choice("clock", "Clock", clock, {"OFF","IDLE ONLY 12H","IDLE ONLY 24H","ON 12H","ON 24H"}, "When the time is shown at the top of the screen, and how it is written: OFF, IDLE ONLY (no video) or ON, each 12H or 24H. The clock itself is SYSTEM > Area's zone over the battery clock."));
        result.push_back(choice("dynamic", "Dynamic HUD", dynamic, {"OFF","SMALL","MEDIUM","EXTREME"}, "Move the panels horizontally and vertically with the aircraft's camera IMU or flight-controller attitude, while keeping them level. OFF by default here. Needs motion data: no camera IMU and no Betaflight pitch/roll elements means no movement. The camera tilt is learned each time it arms."));
        result.push_back(choice("debug", "Debug Info", debug, {"OFF","ON"}, "Show the radio's current frame and bandwidth under the right panel. Also starts the SD log (fpvOS_*.log on the recordings card, newest 30 kept); OFF closes it. No card mounted: RAM only."));
        result.push_back(choice("link_edge_warning", "Link Edge Warning", link_edge_warning, {"OFF","ON"}, "Screen-edge glow only; the canopy VIDEO track keeps its colours either way. Amber at 5-7 of 12 range blocks left, red at 4 or fewer, or no new picture for 400 ms on a link that was delivering."));
        result.push_back(choice("fps_counter", "FPS Counter", fps_counter, {"OFF","ON"}, "Show the screen's frame rate and its slowest frame of the last second in the top right corner, menu open or not."));
        return result;
    }
    if (tab == 3) {
        std::vector<std::string> themes;
        std::vector<std::string> scales;
        for(int i=5;i<=20;++i) scales.push_back(std::to_string(i/10)+"."+std::to_string(i%10)+"x");
        for (int i = 0; i < hud_theme_count(); ++i) themes.push_back(hud_theme_at(i).name);
        return {choice("theme", "Theme", theme, std::move(themes), "Which hues carry which meaning. Recolours the HUD and menu only; the video and Betaflight's own OSD glyphs do not change."),
            choice("ui_scale", "UI Scaling", ui_scale-5, scales, "Size of HUD type and menu contents. The menu panel stays put."),
            // Editable only where the platform publishes a backlight control
            // (a built-in panel); on HDMI it is the monitor's.
            backend.controls.count("brightness") ? unavailable("brightness", "Brightness", "The built-in screen's backlight, 10-100% in tens - never 0, so the menu stays readable. Saved, and set again at the next start. This is the panel backlight, not a picture brightness: it lifts video and HUD together.") :
                reading("brightness", "Brightness", "MONITOR", "Use the external monitor's brightness control. HDMI does not expose a local panel backlight."),
            heading("ADVANCED"),
            backend.controls.count("screen_mode") ? unavailable("screen_mode", "Screen Mode", "Select the HDMI output resolution and refresh rate. Confirm the new picture within 15 seconds or it will revert.") : reading("screen_mode", "Screen Mode", screen_mode, "The current HDMI output mode."),
            unavailable("beam_race", "Beam Racing", "Show a picture from its first strip, the rest decoded into the buffer being scanned: ~10 ms less latency, a visible tear where the beam passes the decoder. ON gates each picture on the last strip arriving in time; TEAR flips strip 0 unconditionally and is the smoother of the two on a noisy link. Off is the safe default; only helps at 4 strips. A whole-picture DVR recording turns the strips (and this) off while it runs; a strip-tracks recording does not."),
            // Phase Target and Estimator sit right under Beam Racing: at the
            // end of this long list they fell below the fold and read as missing.
            unavailable("phase_target", "Phase Target", "TEAR front-buffer mode only: a dial on the beam target, -6 to +8 ms in 1 ms steps. 0 ms is today's phase and the safe default; +3 ms is the old Front Phase ON exactly (a stored Front Phase ON migrates to +3). Positive phases strip 0 earlier against the beam: pic margin rises about 1 ms per step and latency rises with it. Negative phases strip 0 later: latency falls, margin falls, tearing deepens. Measured margin p50 is -1.9 to -4.4 ms today; the aim is +3 to +5 ms, so +5 to +8 is the region under test and -3 is the latency-side control. The effective target clamps to 0.5..14 ms, so the dial saturates at the extremes on some walk levels. Gated and OFF ignore it. Camera Lock's anchor shifts with it. Applies LIVE within a second. A/B it in TEAR with Camera Lock on, one step per pack (-3, 0, +3, +5, +8 suggested), and compare the screen lock log: phase-target, pic margin p50/min, severe, degraded duty, pacing sd and latency."),
            unavailable("phase_auto", "Phase AUTO", "MANUAL is today and the safe default: the Phase Target dial above runs exactly. AUTO (gated, TEAR front only) replaces the dial with an absolute beam target computed from measured headroom, not by probing into tearing: span p95 prices the target (span 11.7 ms = 6.0 ms, Phase 0 geometry; compressed span earns a later phase, fat span prices earlier) and the pic-margin p10 tail prices it again against a -5.2 ms setpoint, and the desired target is whichever demands more headroom. The setpoint slews at most 0.25 ms per step (0.5 ms safety raise) with a 15 s dwell and 0.2 ms deadband, measurements EMA-smoothed, and the outer loop freezes while SCHED is in ACQUIRE or slack is off target, so it cannot fight the estimator or wobble the phase. Lowering additionally refuses a window already tearing/banding badly; raising is never refused. Bounds 3.5..9.0 ms. Needs Fast Settle SCHED + CURRENT and Camera Lock off; without SCHED TRACK it holds its starting target. Applies LIVE within a second; MANUAL restores the stored dial. Watch phase-auto target/desired/span-ema/tail-ema and adjust lines on the screen lock log, plus bands by eye."),
            unavailable("estimator", "Estimator", "Which camera-rate and phase estimator the panel clock lock runs. CURRENT is the default and the one that flies: a 5 s fit over per-second median slack, blended slowly, with a drift term correcting phase - locked, it is essentially perfect. LSQ-4S (BENCH) is least squares over the last 4 s of per-picture camera timestamps, demoted to bench-only after actuating worse in flight twice (rate noise at 1.8 ms rms); use it only for a deliberate A/B pack, Camera Lock off. Its shadow would-be actuation rides the screen lock log in CURRENT (lsq-shadow base/drift, deltas vs actual, fitmed-ema), so the comparison runs without actuating it. Run-72 authority stands if benched: sigma-scaled blend, base movement capped 10 ppm/s once estimated, phase from the fitted line clamped to median +-600 us. Applies LIVE within a second."),
            unavailable("tear_fallback", "Tear Fallback", "The degraded fallback: 2 consecutive bad seconds (severe tears, margin -8 ms or deeper, over budget) suspend beam racing into whole-picture timing for 5 s, then racing resumes. ON is today's behaviour and the safe default. OFF never suspends - TEAR stays front-buffer however deep the severe tears run, and flipping OFF mid-hold restores racing within a second; severe/torn counting and the screen lock log (tear-fallback, inhibit, severe, degraded duty) keep running, so an OFF pack still shows the seconds that would have tripped. Either way there is no trip in the first 10 s after link-up while the phase settles (the inhibit field counts it down). Applies LIVE within a second. A/B it cold: one pack ON, one OFF, compare tearing, latency jumps and degraded duty on the screen lock log."),
            unavailable("osd_overlay", "OSD Overlay", "Price cell for the full-screen HUD overlay plane the display blends over the video every refresh (about 498 MB/s of scanout read at 1080p60, mostly transparent). ON is today's behaviour and the default. OFF disables the plane itself while flying - no HUD at all - so a pack OFF against a pack ON prices the plane in glass, beam margin and severe tears (screen lock log: osd-overlay). The menu and gallery always bring the plane back while they are open, so OFF is recoverable and a stored OFF cannot hide the menu; closing the menu returns to the cell. Not a flight mode: if OFF prices under 0.1 ms the plane is free and this row goes; if it prices 0.2 ms or more the fix is a smaller plane, not flying without a HUD. Applies LIVE. Bench it alternating in one session, everything else pinned, DVR off."),
            unavailable("cam_lock", "Camera Lock", "Hold the air unit's camera on a capture-time grid this screen sends, trimming its frame length so pictures land a fixed slack before the deadline. The panel trim freezes while it holds - it is the one loop that owns the camera phase. Needs a kestrel-air air unit that says camlock=1 (SC231AI); with anything else it does nothing. Off is the safe default and today's behaviour. Simulated settle is a few seconds; if the median slack is not in band within 15 s the panel lock resumes on its own and this row shows FALLBACK - toggle it off and on to try again. Slack Floor steps and Commit Lead shifts move the grid with them."),
            unavailable("slack_target", "Slack Target", "How long before the commit deadline a picture waits. 7 ms is the safe default (~0.05 repeats a second). 4 ms is ~3 ms less latency and ~0.3 repeats a second on a typical link, one hitch every few seconds. Only takes effect with Beam Racing off."),
            unavailable("fast_settle", "Fast Settle", "How the panel clock lock acquires phase after link-up or a disturbance. STANDARD is today and the safe default (gain 0.02/s, slew 4/1 ppm/s, drift cap 200 ppm; settle ~90-150 s, quiet once locked). FAST retunes the whole loop (gain 0.06, slew 40/2, cap 500; settle ~35-47 s but the settled trim swings ~30-49 ppm). SCHED is gated acquisition only: gain scheduled 0.08-0.22/s by error, braking drift, exponential slew up to 40 ppm/s, and a precision-weighted base prior, then STANDARD tracking bit-for-bit once settled - the settle/acq/overshoot fields on the screen lock log time it. Applies LIVE within a second; flipping to SCHED mid-lock only re-acquires if phase is over 2.5 ms out. Watch the first minute at FAST or SCHED for black flashes (panel re-lock); flip back to STANDARD if the picture flashes."),
            unavailable("commit_lead", "Commit Lead", "How long before the vblank the screen commits the newest picture. 2.0 ms is today's lead and the safe default. 1.2 ms commits 0.8 ms later; the gain comes as the clock lock re-centres the phase on the later deadline over the following seconds - about 0.8 ms less display wait once it has, nothing at the instant you flip it. The margin above the ~0.8 ms cliff (a commit inside it lands on the next vblank) drops from 1.2 ms to 0.4 ms, so a late wake can miss the vblank and repeat a refresh: if repeats or late flips rise, flip it back to 2.0 ms. Applies LIVE - the next commit deadline uses the new lead, no restart or link-up needed."),
            unavailable("slack_floor", "Slack Floor", "The lowest beam-racing slack target the adaptive walk may step down to. 4.0 ms is today's behaviour and the safe default: the target holds 4 ms, loosens to 6 ms on a late flip, and tightens back after 60 net clean seconds. A lower floor permits earned steps below 4 ms (4.0 to 3.0 to 2.5 to 2.0) only on a clean, tight link - net clean seconds with no torn or refused pictures, and the recent p01 slack still clearing the deadline by 1 ms after the step - so on a typical link it may never step down at all, which is itself the measurement that the arrival spread has not shrunk. Any late flip still loosens straight to 6 ms, and re-tightening walks back down. Beam Racing only: Slack Target (whole picture) is unchanged. Sub-4 ms floors are 540p-only - at 1080 the 10-12 ms span makes them infeasible, so the row is disabled (4.0 ms held) until a 540 picture is running, and disabled with Beam Racing off. Applies LIVE: raising the floor above the current target raises the target at once; lowering it only permits future step-downs. Watch the screen lock log for the step-down and blocked-by-gate lines."),
            unavailable("span_target", "Span Target", "Derive the gated beam-racing slack target from the measured strip span: clamp(span p95 - 4 ms, 4, 8) ms, raising the adaptive target when the span demands it. OFF is today's behaviour and the safe default (4 ms, loosening to 6 ms). At 1080p the span measures 10-12.2 ms, so ON holds about 7.5-8 ms in gated mode. Ignored in TEAR front-buffer mode (flown worse there - the log reads span-target ignored-front); Phase Target is the TEAR knob. Applies LIVE within a second.")};
    }
    if (tab == 4) return {
        reading("dvr_source", "Source", "FPV STREAM", "Records the received video. Screen capture requires a hardware compositor-to-encoder path."),
        unavailable("dvr_mode", "Stream Mode", "Whole picture: REC asks the air unit for whole pictures while it runs, so beam racing goes off. Strip tracks: the strips stay on (beam racing stays on) and each strip is recorded to its own track in the one .mp4, for joining on a PC. Needs VIDEO > Strips at 2 or more. Takes effect at the next recording."),
        unavailable("record", "Recording", "Start or stop recording; the REC button does the same. Video only: no audio is recorded (there is no microphone path or audio track)."),
        unavailable("gallery", "Gallery", "Browse and play recordings."),
        unavailable("folder", "Folder", "Where recordings are written, as fpvOS_YYYYMMDD_HHMMSS.mp4 by the local clock (SYSTEM > Timezone); a _1, _2... suffix keeps a same-second name from overwriting, and a .mp4.telemetry.jsonl sidecar sits beside each. Exports land in exports/ as -hud-/-combined- files. The SD log (Debug Info) sits beside them on the same card, so a format erases both."),
        unavailable("space", "Space Left", "Room remaining where recordings are written, in binary GB as df reads it. -- means no card is mounted there."),
        unavailable("format_card", "Format SD Card", "Erases the WHOLE SD card and formats it as one exFAT DVR partition. Settings and pairing are carried across; recordings, SD logs and anything else on the card are erased. Enter, then Enter again within 5 s (not a double press); leaving the row disarms it. Refused while recording or armed.")};
    if (tab == 5) return {
        reading("build", "Build", build, "When this receiver application was built."),
        reading("version", "Version", version, "The receiver application version and source revision."),
        reading("decoder", "Decoder", decoder, "The Ascent hardware video decoder."),
        heading("WHERE YOU FLY"),
        unavailable("licence", "Amateur Licence", "Whether you hold an amateur radio licence. With it, the amateur band of your country's ITU region reads OK on the channel page and AUTO may pick a channel there; without it AUTO stays in the licence-exempt ranges. A channel you pick yourself and the TX power caps shown are not enforced either way."),
        unavailable("area", "Area", "Where you fly, starting with the part of the world. Sets the time zone the clock and recording filenames use, and which channels the channel page allows. The zone only offsets the clock - the clock itself comes from the battery clock, set by the Flasher's Sync time. Or set the zone from a phone, on the VRX's web page."),
        unavailable("country", "Country", "The country you fly in: its rules for the radio's channels."),
        unavailable("timezone", "Timezone", "Which of the country's time zones the clock and recording filenames use. The channel rules are the country's either way.")};
    if (tab == 6) {
        auto info = [&](const char* key) { auto it=backend.air_info.find(key); return it==backend.air_info.end()?std::string("--"):it->second; };
        std::vector<MenuRow> rows{heading("AIR UNIT"),
            reading("model","Model",info("model"),"The air unit on the other end of the link, as it reports itself."),
            reading("hw_version","HW Version",info("hw_version"),"As stock shows it: the board's version, then the RF board's."),
            reading("sn","SN",info("sn"),"As stock shows it: the model, then the radio chip's ID."),
            reading("sw_version","SW Version",info("sw_version"),"The Caddx firmware on the air unit, as stock shows it. With fpvOS it is the stock firmware fpvOS runs on.")};
        // The VRX Pro's FPVOS block (hud/osd_menu_rows.cpp): only when
        // kestrel-air says what it is, with the same names and values.
        auto have = [&](const char* key) { const auto it=backend.air_info.find(key); return it!=backend.air_info.end() && !it->second.empty(); };
        if (have("os") || have("ver") || have("radio") || have("radiofw") || have("kernel") || have("sensor")) {
            auto value = [&](const char* key) { return have(key) ? info(key) : std::string("--"); };
            std::string air_app = value("ver");
            if (have("ver") && have("proto")) air_app += " (protocol " + info("proto") + ")";
            std::string firmware = value("radiofw");
            if (firmware == "open8030") firmware = "Open8030";
            else if (firmware == "stock") firmware = "Stock";
            rows.push_back(heading("FPVOS"));
            rows.push_back(reading("os","fpvOS",value("os"),"The fpvOS air image the unit was flashed with."));
            rows.push_back(reading("ver","kestrel-air",air_app,"fpvOS's air app: it runs the camera and the radio in place of Caddx's."));
            rows.push_back(reading("radio","Radio Driver",have("radio") ? "ar_libre " + info("radio") : "--","What drives the AR8030 radio on the air unit."));
            rows.push_back(reading("radiofw","Radio Firmware",firmware,"What runs on the air unit's AR8030 radio chip: the stock firmware, or Open8030, the open one (Lite and Lite+)."));
            rows.push_back(reading("kernel","Kernel",value("kernel"),"The air unit's Linux kernel (the stock one)."));
            rows.push_back(reading("sensor","Camera",value("sensor"),"The camera's image sensor."));
            if (have("caps")) {
                rows.push_back(heading("CAPABILITIES"));
                rows.push_back(reading("caps","Capabilities",info("caps"),"What this air unit's kestrel-air has on, as it names it. Air Timing: its times in each slice. Radio Clock: pictures stamped on the radio's clock. Frame Clock: its radio's frame, for exact latency. Sensor Timing: readout and exposure, for STATS. Intra Refresh: no keyframe spikes. Camera IMU: the camera's gyro with the video. FC IMU: the flight controller's gyro instead. Bandwidth Cap: takes the VRX's limit. Exposure Cap: takes VIDEO > Max Exposure. Strips: sends pictures as strips this goggle joins (VIDEO > Strips). TX Power Levels, TX Power 400mW: the levels TX Power offers it besides Caddx's. 864p120, 864p144: Video Mode offers a 1536x864 window at 120 or 144 fps. 720p90: Video Mode offers 720p at 90 fps (the P1 Air)."));
            }
        }
        return rows;
    }
    return {heading("FLIGHT CONTROLLER"),
        // Run 51: run 50 defined these on the OSD menu only; this menu
        // still said "now"/"total" without the 3 s window or the
        // cumulative-since-start scope.
        reading("receiving", "Receiving", serial.fresh(now) ? "YES" : "NO", "YES means an MSP frame from the flight controller arrived within the last 3 s; NO means none has, or the link is down."),
        reading("frames", "Frames", std::to_string(serial.frames), "MSP frames received and understood since this receiver started."),
        reading("data", "Data", std::to_string(serial.bytes) + " B", "Flight controller bytes received since this receiver started, header and checksum included.")};
}
int Model::setting(const std::string& id) const {
    if (const auto c = backend.controls.find(id); c != backend.controls.end()) {
        const auto preview = receiver_preview_.find(id);
        const int value = preview == receiver_preview_.end() ? c->second.value : preview->second;
        for (size_t i=0;i<c->second.choices.size();++i) if (c->second.choices[i].value==value) return int(i);
        return -1;
    }
    if (id == "hud") return show_hud ? 1 : 0;
    if (id == "per_cell") return per_cell ? 0 : 1;
    if (id == "theme") return theme;
    if (id == "details") return show_details ? 1 : 0;
    if (id == "repeat") return key_repeat ? 1 : 0;
    if (id == "fps") return fps - 1;
    if (id == "clock") return clock;
    if (id == "bf_osd") return bf_osd;
    if (id == "debug") return debug;
    if (id == "fps_counter") return fps_counter;
    if (id == "link_edge_warning") return link_edge_warning;
    if (id == "dynamic") return dynamic;
    if (id == "ui_scale") return ui_scale-5;
    return 0;
}
void Model::set_setting(const std::string& id, int value) {
    if (const auto c = backend.controls.find(id); c != backend.controls.end()) {
        if (value >= 0 && value < int(c->second.choices.size())) receiver_preview_[id]=c->second.choices[value].value;
        else receiver_preview_.erase(id);
        return;
    }
    if (id == "hud") show_hud = value != 0;
    else if (id == "per_cell") per_cell = value == 0;
    else if (id == "theme") theme = value;
    else if (id == "details") show_details = value != 0;
    else if (id == "repeat") key_repeat = value != 0;
    else if (id == "fps") fps = std::clamp(value + 1, 1, 60);
    else if (id == "clock") clock = std::clamp(value,0,4);
    else if (id == "bf_osd") bf_osd=value!=0;
    else if (id == "debug") debug=value!=0;
    else if (id == "fps_counter") fps_counter=value!=0;
    else if (id == "link_edge_warning") link_edge_warning=value!=0;
    else if (id == "dynamic") dynamic=std::clamp(value,0,3);
    else if (id == "ui_scale") ui_scale=std::clamp(value+5,5,20);
}
void Model::set_preferences(const UiPreferences& p) {
    if (p.theme < 0 || p.theme >= hud_theme_count() || p.fps < 1 || p.fps > 60 || p.clock<0 || p.clock>4 || p.dynamic<0 || p.dynamic>3 || p.ui_scale<5 || p.ui_scale>20)
        throw std::invalid_argument("Invalid UI preferences");
    theme = p.theme; fps = p.fps; show_details = p.details; key_repeat = p.repeat; show_hud = p.hud; per_cell = p.per_cell;
    clock=p.clock;
    bf_osd=p.bf_osd;debug=p.debug;dynamic=p.dynamic;
    ui_scale=p.ui_scale; link_edge_warning=p.link_edge_warning; fps_counter=p.fps_counter;
}
std::string Model::clock_text(std::time_t wall_time,uint64_t now) const {
    if(!hud_visible() || !clock || (clock<=2 && !show_status(now))) return {};
    std::tm tm{};
    if(!localtime_r(&wall_time,&tm)) return {};
    char text[32]; std::strftime(text,sizeof(text),clock%2?"%I:%M %p":"%H:%M",&tm);
    return text;
}
bool Model::edit_intact() const {
    const auto menu = rows(monotonic_us());
    return tab == edit_tab_ && selected >= 0 && selected < int(menu.size()) && menu[selected].editable && menu[selected].id == edit_id_;
}
int Model::option_index() const { return stage == MenuStage::Edit ? setting(edit_id_) : 0; }
std::string Model::selected_help(uint64_t now) const {

    const auto menu = rows(now);
    if (selected < 0 || selected >= int(menu.size())) return "";
    const auto& row = menu[selected];
    std::string help = row.help;
    const auto changed = pending_.find(row.id);
    if (changed != pending_.end() && changed->second >= 0 && changed->second < int(row.options.size()))
        help = "Pending: " + row.options[changed->second] + " -> " + row.value + ". OK applies it.\n" + help;
    return feedback.empty() ? help : feedback;
}
std::string Model::describe() const {
    std::ostringstream out;
    out << "OK open=" << menu_open << " stage=" << (!menu_open ? "closed" : stage == MenuStage::Pick ? "pick" : stage == MenuStage::Browse ? "browse" : "edit")
        << " side=" << (side ? "air" : "ground") << " tab=" << tab_name(tab) << " row=" << selected
        << " theme=" << hud_theme_at(theme).name << " fps=" << fps << " details=" << show_details << " repeat=" << key_repeat
        << " keys=" << key_count << " last=" << last_key << " hud_pid=" << hud_pid << " hud_restarts=" << hud_restarts
        << " vrx_temp_c=" << (backend.vrx.cpu_temperature_x100 == Telemetry::unavailable ? std::string("--")
                              : std::to_string(backend.vrx.cpu_temperature_x100 / 100))
        << " video_fps=" << backend.video.fps << " latency_ms=" << backend.video.latency_ms
        << " idle_shown=" << show_status(monotonic_us())
        << " backend_connected=" << backend.service.connected << " backend_session=" << backend.service.session
        << " backend_caps=" << backend.service.capabilities << " provider_connected=" << backend.service.provider_connected
        << " msp_frames=" << backend.serial.frames << " pack_valid=" << backend.flight.have_pack_v
        << " pack_v=" << (backend.flight.have_pack_v ? backend.flight.pack_v : -1.0f)
        << " scene=" << int(scene_mode()) << " recording=" << backend.media.recording
        << " gallery_selected=" << gallery_selected << " delete_confirm=" << !gallery_delete_name.empty()
        << " exporting=" << backend.export_busy << " export_percent=" << backend.export_percent
        << " gallery_actions=" << !gallery_action_name.empty() << " gallery_action=" << int(gallery_action)
        << " gallery_count=" << backend.recordings.size()
        << " delete_chosen=" << gallery_delete_chosen
        << " playing=" << backend.media.playing << " paused=" << backend.playback_paused
        << " seeking=" << backend.playback_seeking << " duration_us=" << backend.playback_duration_us
        << " playback_controls=" << playback_controls_visible
        << " playback_us=" << backend.playback_position_us << " recorded_hud=" << bool(backend.playback_hud)
        << " playback_hud=" << playback_hud_enabled << " playback_dx=" << backend.playback_dx
        << " playback_bank=" << backend.playback_bank << " playback_warning=" << backend.playback_warning;
    return out.str();
}
} // namespace kestrel_ui
