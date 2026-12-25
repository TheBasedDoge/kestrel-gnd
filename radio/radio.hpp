#pragma once
// The radio's own terms: the fields of the air unit's settings it carries,
// its RF controls, what it holds, and the commands it carries out, in order,
// on its own thread. The rest of kestrel-gnd sees none of it: it calls the
// parts the radio carries (system/air/, system/gnd/), which radio::Model
// implements and turns into these. A radio implements radio::Link
// (radio/link.hpp) - radio/ar8030_link is the one there is.

#include <cstdint>
#include <cstring>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "system/air/camera.hpp"
#include "system/air/power.hpp"
#include "system/air/setting_descriptors.hpp"

namespace radio {

// An air-unit setting the radio sends (request_setting(field, value)): the
// camera's (air::CameraField, the same numbers) and the others riding the
// same queue.
enum CamField { CAM_EV = 1, CAM_SAT, CAM_CONTRAST, CAM_SHARPNESS,
                CAM_SCENE,
                // This ordinal (cmd_cb id 0x306) was Anti-Flicker
                // (sky cmd 0x1F) - dropped because stock's own Camera
                // menu has no such row at all (confirmed against a
                // photo of it: Scene, EV, Saturation, Sharpness,
                // Contrast, WB, Rotate, Ratio, 3D DNR only). Reused
                // here for "Focus Mode", sky cmd 0x0E
                // (CMD_SET_CHN_FOCUS) - present in stock's Display
                // tab (also confirmed by photo) and already had its
                // own wire command and SkyConfig field, just never
                // wired to the menu.
                CAM_FOCUS, CAM_AWB,
                // Air-unit standby / low-RF-power mode. Not a camera
                // setting, but it travels the same sky socket, so it
                // rides the same queue rather than growing a second one.
                CAM_STANDBY,
                // Air-unit RF bandwidth, sky cmd 0x24.
                CAM_BW,
                // Air-unit TX power in mW, sky cmd 0x22.
                CAM_PWR,
                // Camera rotation - stock's "Rotate" row, sky cmd 0x06.
                CAM_ANGLE,
                // Image aspect ratio - WAS stock's "Ratio" row, sky cmd
                // 0x07. Menu row removed (verification pass found this
                // air unit acks the SET but, unlike every other camera
                // field, never reflects a change in its own status
                // echo - looks unsupported on this hardware). The
                // ordinal stays reserved and unused rather than being
                // deleted: main.cpp computes CamField from a literal
                // cmd_cb id as (cmd - 0x300), so CAM_3DNR's 0x30D only
                // lines up with CAM_3DNR's ordinal as long as nothing
                // shifts into this slot.
                CAM_RATIO_UNUSED,
                // 3D DNR, sky cmd 0x1B. body[35] of the config carries it
                // too, but that is the air's echo in its status report -
                // writing it there is acked and ignored.
                CAM_3DNR,
                // Ours: the cap on the air unit's video bitrate, kbps
                // (0 = none), sky cmd 0x40 - kestrel-air only. 0x30E.
                CAM_MAX_KBPS,
                // Ours: the cap on the video link's bandwidth, MHz (20
                // or 40), sky cmd 0x41 - kestrel-air only. 0x30F.
                CAM_MAX_BW,
                // Dead slot, kept only for its ordinal: the air log
                // stream (sky cmd 0x42, logstream=1, commanded by
                // Debug Info) is sent directly by the air_log gate
                // (ar8030_link_air.cpp), never through
                // request_setting/CamField, and nothing references
                // CAM_AIR_LOG. Deleting it would shift every later
                // ordinal (see above), so it stays as a placeholder.
                CAM_AIR_LOG,
                // Ours, not menu ids either: AUTO in a known country
                // (region_auto_apply). The air unit's work channel
                // list, sky cmd 0x29 (region_q_lists_, the value its
                // length), then its own hopping on or off, sky cmd
                // 0x21 (the value the link's channel, kHz).
                CAM_WORK_LIST, CAM_HOP_ON, CAM_HOP_OFF,
                // Ours: the cap on the air unit's auto exposure, us (0 =
                // none), sky cmd 0x43 - a kestrel-air that says maxexp=1.
                CAM_MAX_EXP_US,
                // Ours: the strips a picture is encoded in (1: whole
                // pictures), sky cmd 0x44 - a kestrel-air that says strips=N/M.
                CAM_STRIPS,
                // Ours: the mains frequency its exposure avoids the flicker
                // of, Hz (50, 60; 0 = off), sky cmd 0x45 - a kestrel-air that
                // says antiflicker=1.
                CAM_ANTIFLICKER,
                // Ours: how far into each strip the air unit's encoder
                // starts on it, per mille (0: off, else 400..850), sky cmd
                // 0x46 - a kestrel-air that says earlyfrac=1. Sent when
                // asked (VIDEO > Early Strip) and when its info first says
                // it takes it; a change recreates the encoder channel.
                CAM_EARLY_STRIP_FRAC,
                // Ours: the age cap on the air unit's packet ring, ms
                // (0: off, else 8 or 4), sky cmd 0x49 - a kestrel-air that
                // says ringcap=1. Sent when asked (VIDEO > Ring Cap) and
                // when its info first says it takes it; live on the air
                // unit, no channel recreate.
                CAM_RING_CAP,
                // Ours: the Bitrate Share A/B permille (0: CURRENT,
                // else 500/420/360), sky cmd 0x53 - a kestrel-air
                // that says bitrateshare=1. Sent when asked (VIDEO >
                // Bitrate Share) and when its info first says it
                // takes it; live on the air unit.
                CAM_BITRATE_SHARE,
                // Ours: the ISP binning_filter gate, on/off, sky cmd
                // 0x4d - a kestrel-air that says binningfilter=1. Sent
                // when asked (VIDEO > Binning Filter) and when its
                // info first says it takes it; live on the air unit.
                CAM_BINNING_FILTER,
                // Ours: Wave521C codec clock MHz (0 bootloader rate,
                // else 300/400/500/600), sky cmd 0x52 - a kestrel-air
                // that says codecclock=1. Sent when asked (VIDEO >
                // Codec Clock) and when its info first says it takes
                // it; live on the air unit, and applied to this
                // unit's decoder locally at the same time.
                CAM_CODEC_CLOCK,
                // Ours: RDO Skip on/off, sky cmd 0x54 - a
                // kestrel-air that says rdoskip=1. Sent when asked
                // (VIDEO > RDO Skip) and when its info first says
                // it takes it; a change recreates its channel.
                CAM_RDO_SKIP,
                // Ours: Strip Shape profile, sky cmd 0x55 - a
                // kestrel-air that says stripshape=1. Sent when
                // asked (VIDEO > Strip Shape) and when its info
                // first says it takes it; live on the air unit.
                CAM_STRIP_SHAPE,
                // Ours: Loop Filter on/off, sky cmd 0x56 - a
                // kestrel-air that says loopfilter=1. Sent when
                // asked (VIDEO > Loop Filter) and when its info
                // first says it takes it; a change recreates
                // its channel. ON is today exactly.
                CAM_LOOP_FILTER,
                // TEMPORARY HTS Poke, sky cmd 0x57 - a
                // kestrel-air that says htspoke=1 (sc231ai
                // only). Session-only: sent only when the row
                // moves, never on info, link-up or air restart
                // (the row resets to 2240 then instead).
                CAM_HTS_POKE,
                // Ours: Strip Geom profile, sky cmd 0x58 - a
                // kestrel-air that says stripgeom=1. Sent when
                // asked (VIDEO > Strip Geom) and when its info
                // first says it takes it; a change recreates
                // its channel. CURRENT is today exactly.
                CAM_STRIP_GEOM,
                // Ours: Search Prune profile, sky cmd 0x59 - a
                // kestrel-air that says searchprune=1. Sent
                // when asked (VIDEO > Search Prune) and when
                // its info first says it takes it; a change
                // recreates its channel. CURRENT is vendor.
                CAM_SEARCH_PRUNE,
                // Ours: Strip Overlap profile, sky cmd 0x5a - a
                // kestrel-air that says stripoverlap=1. Sent when
                // asked (VIDEO > Strip Overlap) and when its info
                // first says it takes it; a change recreates
                // its channel. 16 is today exactly.
                CAM_STRIP_OVERLAP,
                // Ours: Chroma QP profile, sky cmd 0x5b - a
                // kestrel-air that says chromaqp=1. Sent when
                // asked (VIDEO > Chroma QP) and when its info
                // first says it takes it; a change recreates
                // its channel. CURRENT is untouched.
                CAM_CHROMA_QP,
                // Ours: Queue Reorder profile, sky cmd 0x5c - a
                // kestrel-air that says qreorder=1. Sent when
                // asked (VIDEO > Queue Reorder) and when its info
                // first says it takes it. OFF is today exactly;
                // SHADOW is log-only, FIFO untouched.
                CAM_QUEUE_REORDER,
                // Ours: Predictive MCS profile, sky cmd 0x5d - a
                // kestrel-air that says predict=1. Sent when
                // asked (VIDEO > Predictive MCS) and when its
                // info first says it takes it. The predictor
                // runs here; the air actuates nothing.
                CAM_PREDICT,
                // Ours: Byte Cap profile, sky cmd 0x5e - a
                // kestrel-air that says bytecap=1. Sent when
                // asked (VIDEO > Byte Cap) and when its info
                // first says it takes it. OFF is today exactly;
                // SOFT/HARD actuate the queue-aware byte cap
                // (legacy stored 1 = SOFT).
                CAM_BYTE_CAP,
                // Ours: the bench binned 960x544 variant, on/off, sky
                // cmd 0x4e - a kestrel-air that says binned544=1. Sent
                // when asked (VIDEO > Binned 544) and when its info
                // first says it takes it; applies at the next 540p
                // selection on the air unit.
                CAM_BINNED544,
                // TEMPORARY debug540 packed variant+pokes, sky cmd
                // 0x4f - a kestrel-air that says debug540=1.
                CAM_DEBUG540,
                // Ours: RADIO > Link Profile for the air unit's radio
                // (0 low latency, 1 balanced, 2 quality), sky cmd 0x4a -
                // a kestrel-air that says retxcap=1. Its radio's profiles
                // differ only in the resend cap, so LOW LATENCY bounds
                // the video downlink's stalls too, not just our uplink's.
                // Sent when the menu changes it and when its info first
                // says it takes it; BALANCED while our radio is stock
                // (the profile is an Open8030 setting here).
                CAM_LINK_PROFILE,
                // Ours: camera lock's grid, sky cmd 0x4b - a kestrel-air
                // that says camlock=1. The grid itself rides in the
                // Ours: Link Fallback's rung, sky cmd 0x4c - a kestrel-air
                // that says linkfallback=1 (or legacy race=1).
                // Fire-and-forget (no ack wait, 1 Hz
                // refresh); never rides this queue - the marker exists
                // so the field numbering stays in one place.
                CAM_LINK_FALLBACK };

// RF controls on our own radio: rf_control(field, value).
enum RfField { RF_TX_POWER = 1, RF_MCS, RF_LNA, RF_BW, RF_CHAN, RF_HOP,
               RF_TX_POWER_FIT = 100 };   // ours: the chosen power fitted to the air unit now

// The settings it holds and its pairing window (radio::Link::held), which the
// model hands on to the parts they belong to, with the last command carried
// out.
struct State {
    int radio_fw = 0;              // our radio's firmware: 0 stock, 1 Open8030
    int link_profile = 1;          // its Open8030 config: 0 low latency, 1 balanced, 2 quality
    int tx_power_mw = 0;           // TX Power as held (stock's encoding)
    int tx_power_want_mw = 0;      // TX Power as chosen
    int max_mcs = -1;
    int frame_mode = 0;
    int max_kbps = 0;
    int max_exp_us = 0;
    int antiflicker_hz = 0;        // Anti-Flicker: 50 or 60 Hz mains (0: off)
    int strips = 1;                // strips asked of the air unit (1: whole pictures)
    int early_strip_frac = 650;    // per mille (0: off, else 400..850)
    int ring_cap_ms = 0;           // the packet ring's age cap, ms (0: off, else 8 or 4)
    int bitrate_share = 0;         // flat share permille (0: CURRENT, else 500/420/360)
    int binning_filter = 0;        // the ISP binning_filter gate (0: off, 1: on)
    int codec_clock = 0;               // run89 enum 0..5
    int codec_clock_air = 0;           // commanded air MHz derived
    int codec_clock_goggle = 0;        // commanded goggle MHz derived
    bool codec_clock_air_held = false; // air-raised but capability absent
    int rdo_skip = 0;              // Wave5 rdo_skip (0: vendor off, 1: on)
    int strip_shape = 0;           // per-strip bitrate profile (0 CURRENT, 1 MILD, 2 STRONG)
    int loop_filter = 1;           // HEVC loop filter (1: on/today, 0: off)
    int hts_poke = 2240;           // TEMPORARY HTS poke (2240: normal, session-only)
    int strip_geom = 0;            // strip CTU-row split (0 CURRENT, 1 FRONT1, 2 FRONT2)
    int search_prune = 0;          // encoder search prune (0 CURRENT, 1 MERGE1, 2 TMVP0, 3 BOTH)
    int strip_overlap = 0;         // strip overlap rows (0: 16 today, 1: 8, 2: 0)
    int chroma_qp = 0;             // PPS chroma QP offset (0 CURRENT, 1 +6, 2 +12)
    int queue_reorder = 0;         // queue reorder shadow (0 OFF, 1 SHADOW)
    int predict_mcs = 0;           // predictive MCS shadow (0 OFF, 1 SHADOW)
    int byte_cap = 0;              // byte cap (0 OFF, 1 SOFT, 2 HARD; actuating)
    int decode_defer = 0;          // Decode Defer (0 OFF, 1 SHADOW; ground only, no sky cmd)
    int e2e_ts = 0;                // E2E Timestamps (0 OFF, 1 LOG, 2 OSD; ground only, no sky cmd)
    int binned544 = 0;             // the bench binned 960x544 variant (0: off, 1: on)
    int debug540 = 0;              // TEMPORARY debug540 packed variant+pokes (0: normal)
    int link_fallback_mode = 0;             // Link Fallback: 0 OFF, 1 AUTO, 2 LOCK R0
    int link_fallback_rung = -1;            // the ladder's rung 0..2 (-1: OFF)
    int link_fallback_score = -1;           // fast signal score 0..100 (-1: none)
    bool link_fallback_air = false;         // the air unit says linkfallback=1
    int max_bw_mhz = 0;
    int steady = 0;
    int bw_auto = 0;               // width follows SNR under the cap (Open8030 here)
    bool chan_auto = false;        // channel adaptation on
    int chan_hop = 0;              // AUTO HOP (1) or AUTO (0)
    int bind_state = 0;            // gnd::BindState
    int bind_secs_left = 0;
    unsigned bind_peer = 0;        // peer MAC, packed big-endian
    unsigned linked_peer = 0;      // the unit on the link, once read (0: none), packed as bind_peer
    int paired_count = 0;          // how many are paired: any of them may link
    bool linked_other = false;     // it is not the one that was linked last
    bool linked_unnamed = false;   // linked to one of them, and the radio does not say which
    // The last command the radio has carried out (CommandMsg::seq): the menu
    // shows what it asked for until then.
    uint32_t commands_taken = 0;
    bool resend_known = false;     // the air radio's resends are known (air::Radio::take_resend)
};
inline bool operator==(const State& a, const State& b) {
    return a.radio_fw == b.radio_fw && a.link_profile == b.link_profile && a.tx_power_mw == b.tx_power_mw &&
           a.tx_power_want_mw == b.tx_power_want_mw && a.max_mcs == b.max_mcs &&
           a.frame_mode == b.frame_mode && a.max_kbps == b.max_kbps && a.max_exp_us == b.max_exp_us && a.antiflicker_hz == b.antiflicker_hz && a.strips == b.strips && a.early_strip_frac == b.early_strip_frac && a.ring_cap_ms == b.ring_cap_ms && a.bitrate_share == b.bitrate_share && a.binning_filter == b.binning_filter && a.codec_clock == b.codec_clock && a.codec_clock_air == b.codec_clock_air && a.codec_clock_goggle == b.codec_clock_goggle && a.codec_clock_air_held == b.codec_clock_air_held && a.rdo_skip == b.rdo_skip && a.strip_shape == b.strip_shape && a.loop_filter == b.loop_filter && a.hts_poke == b.hts_poke && a.strip_geom == b.strip_geom && a.search_prune == b.search_prune && a.strip_overlap == b.strip_overlap && a.chroma_qp == b.chroma_qp && a.queue_reorder == b.queue_reorder && a.predict_mcs == b.predict_mcs && a.byte_cap == b.byte_cap && a.decode_defer == b.decode_defer && a.e2e_ts == b.e2e_ts && a.binned544 == b.binned544 && a.debug540 == b.debug540 && a.link_fallback_mode == b.link_fallback_mode && a.link_fallback_rung == b.link_fallback_rung && a.link_fallback_score == b.link_fallback_score && a.link_fallback_air == b.link_fallback_air && a.max_bw_mhz == b.max_bw_mhz &&
           a.steady == b.steady && a.bw_auto == b.bw_auto && a.chan_auto == b.chan_auto && a.chan_hop == b.chan_hop &&
           a.bind_state == b.bind_state && a.bind_secs_left == b.bind_secs_left && a.bind_peer == b.bind_peer &&
           a.linked_peer == b.linked_peer && a.paired_count == b.paired_count && a.linked_other == b.linked_other && a.linked_unnamed == b.linked_unnamed &&
           a.commands_taken == b.commands_taken && a.resend_known == b.resend_known;
}
inline bool operator!=(const State& a, const State& b) { return !(a == b); }

// ---- commands -----------------------------------------------------------------
// What the parts are asked (radio::Model makes one of each change, numbered
// in order, and saves what is a setting). The radio carries them out on its
// own thread (radio::Link::apply), in order, so its settings have one writer.
namespace cmd {
struct CameraSetting { int field; int value; };           // CamField
struct RfControl { int field; int value; int fixed_mhz; };   // RfField; fixed_mhz: RF_CHAN's, else -1
struct MaxBitrate { int kbps; };
struct MaxExposure { int us; };        // 0: no cap
struct AntiFlicker { int hz; };        // 50 or 60 Hz mains, 0: off
struct Strips { int n; };              // 1: whole pictures, 2-4 strips
struct EarlyStripFrac { int frac; };    // per mille (0: off, else 400..950)
struct RingCap { int ms; };             // the ring's age cap, ms (0: off, else 8 or 4)
struct BitrateShare { int permille; };  // flat share (0: CURRENT, else 500/420/360)
struct BinningFilter { int on; };       // the ISP binning_filter gate (0: off, 1: on)
struct CodecClockSplit { int state; };     // run89 enum 0 bothDEF 1 goggle500 2 air500 3 both500
struct RdoSkip { int on; };             // Wave5 rdo_skip (0: vendor off, 1: on)
struct StripShape { int profile; };     // per-strip bitrate profile (0 CURRENT, 1 MILD, 2 STRONG)
struct LoopFilter { int on; };          // HEVC loop filter (1: on/today, 0: off)
struct HtsPoke { int hts; };            // TEMPORARY HTS poke (2240 normal .. 1960, session-only)
struct StripGeom { int profile; };      // strip CTU-row split (0 CURRENT, 1 FRONT1, 2 FRONT2)
struct SearchPrune { int profile; };    // encoder search prune (0 CURRENT, 1 MERGE1, 2 TMVP0, 3 BOTH)
struct StripOverlap { int profile; };   // strip overlap rows (0: 16 today, 1: 8, 2: 0)
struct ChromaQp { int profile; };       // PPS chroma QP offset (0 CURRENT, 1 +6, 2 +12)
struct QueueReorder { int profile; };   // queue reorder shadow (0 OFF, 1 SHADOW)
struct PredictMcs { int profile; };     // predictive MCS shadow (0 OFF, 1 SHADOW)
struct ByteCap { int profile; };        // byte cap (0 OFF, 1 SOFT, 2 HARD; actuating)
struct DecodeDefer { int mode; };       // Decode Defer (0 OFF, 1 SHADOW; ground only)
struct E2eTs { int mode; };             // E2E Timestamps (0 OFF, 1 LOG, 2 OSD; ground only)
struct Binned544 { int on; };           // the bench binned 960x544 variant (0: off, 1: on)
struct Debug540 { int packed; };        // TEMPORARY debug540 packed variant+pokes
struct LinkFallback { int mode; };          // Link Fallback: 0 OFF, 1 AUTO, 2 LOCK R0
struct MaxBandwidth { int mhz; };      // 0: no cap
struct Firmware { int firmware; };
struct LinkProfile { int profile; };   // 0 low latency, 1 balanced, 2 quality
struct FrameMode { int mode; };
struct MaxMcs { int mcs; };
struct Steady { int on; };
struct BwAuto { int on; };             // width follows SNR under the Max Bandwidth cap
struct ChannelHop { int hop; };
struct VideoMode { int index; };
struct Bind {};
struct RegionChanged {};
struct ScanScreen { bool open; };     // the channel-scan screen: scan fast while open
}  // namespace cmd
using Command = std::variant<cmd::CameraSetting, cmd::RfControl,
                             cmd::MaxBitrate, cmd::MaxBandwidth, cmd::Firmware, cmd::FrameMode,
                             cmd::MaxMcs, cmd::Steady, cmd::ChannelHop, cmd::VideoMode, cmd::Bind,
                             cmd::RegionChanged, cmd::ScanScreen, cmd::MaxExposure, cmd::Strips,
                             cmd::LinkProfile, cmd::AntiFlicker, cmd::EarlyStripFrac,
                             cmd::RingCap, cmd::BitrateShare, cmd::BwAuto, cmd::LinkFallback,
                             cmd::BinningFilter, cmd::Binned544, cmd::Debug540, cmd::CodecClockSplit,
                             cmd::RdoSkip, cmd::StripShape, cmd::LoopFilter,
                             cmd::HtsPoke, cmd::StripGeom,
                             cmd::SearchPrune, cmd::StripOverlap,
                             cmd::ChromaQp, cmd::QueueReorder,
                             cmd::PredictMcs, cmd::ByteCap,
                             cmd::DecodeDefer, cmd::E2eTs>;

// A command as the radio's queue holds it: numbered in the order it was
// asked (from 1; 0 is no command).
struct CommandMsg {
    uint32_t seq = 0;
    Command c;
};

// Each value in the range the radio and the settings file take, whatever
// was asked: a channel picked is FIXED from then on (fixed_mhz),
// Max Bandwidth 0 (no cap), 5, 10, 20 or 40 (a stock radio takes 20 or 40),
// the frame 0 or 2, Max MCS 0..13 or -1, the link profile 0..2 (else
// BALANCED, 1), the rest on or off.
inline void normalize(Command& c) {
    if (auto* a = std::get_if<cmd::RfControl>(&c)) {
        a->fixed_mhz = a->field == RF_CHAN ? (a->value > 0 ? a->value / 1000 : 0) : -1;
    } else if (auto* a = std::get_if<cmd::MaxBandwidth>(&c)) {
        const int m = a->mhz;
        a->mhz = m == 0 || m == 5 || m == 10 || m == 20 ? m : 40;
    } else if (auto* a = std::get_if<cmd::Firmware>(&c)) {
        a->firmware = a->firmware == 1 ? 1 : 0;
    } else if (auto* a = std::get_if<cmd::LinkProfile>(&c)) {
        a->profile = a->profile >= 0 && a->profile <= 2 ? a->profile : 1;
    } else if (auto* a = std::get_if<cmd::FrameMode>(&c)) {
        a->mode = a->mode == 0 ? 0 : 2;
    } else if (auto* a = std::get_if<cmd::MaxMcs>(&c)) {
        a->mcs = a->mcs >= 0 && a->mcs <= 13 ? a->mcs : -1;
    } else if (auto* a = std::get_if<cmd::Steady>(&c)) {
        a->on = a->on ? 1 : 0;
    } else if (auto* a = std::get_if<cmd::BwAuto>(&c)) {
        a->on = a->on ? 1 : 0;
    } else if (auto* a = std::get_if<cmd::ChannelHop>(&c)) {
        a->hop = a->hop ? 1 : 0;
    } else if (auto* a = std::get_if<cmd::EarlyStripFrac>(&c)) {
        // The clamp mirrors the air side's (kestrel-air video_set_early_strip_frac):
        // 0 is off, else 400..950 per mille (90/95% for the 540p variants).
        const int f = a->frac;
        a->frac = f <= 0 ? 0 : f < 400 ? 400 : f > 950 ? 950 : f;
    } else if (auto* a = std::get_if<cmd::LinkFallback>(&c)) {
        a->mode = a->mode == 1 || a->mode == 2 ? a->mode : 0;
    } else if (auto* a = std::get_if<cmd::RingCap>(&c)) {
        // The menu's three values only: OFF, 8 ms, 4 ms.
        a->ms = a->ms <= 0 ? 0 : a->ms < 6 ? 4 : 8;
    } else if (auto* a = std::get_if<cmd::BitrateShare>(&c)) {
        // The menu's four values only: CURRENT, 50/42/36%.
        a->permille = a->permille == 500 || a->permille == 420 ||
                              a->permille == 360 ? a->permille : 0;
    } else if (auto* a = std::get_if<cmd::BinningFilter>(&c)) {
        a->on = a->on ? 1 : 0;
    } else if (auto* a = std::get_if<cmd::CodecClockSplit>(&c)) {
        a->state = a->state >= 0 && a->state <= 5 ? a->state : 0;
    } else if (auto* a = std::get_if<cmd::RdoSkip>(&c)) {
        a->on = a->on ? 1 : 0;
    } else if (auto* a = std::get_if<cmd::StripShape>(&c)) {
        // The menu's three profiles only: CURRENT, MILD, STRONG.
        a->profile = a->profile == 1 || a->profile == 2 ? a->profile : 0;
    } else if (auto* a = std::get_if<cmd::LoopFilter>(&c)) {
        a->on = a->on ? 1 : 0;
    } else if (auto* a = std::get_if<cmd::HtsPoke>(&c)) {
        // TEMPORARY: the menu's eight steps only; anything else is
        // normal (the air whitelist refuses it too).
        const int h = a->hts;
        a->hts = h >= 1960 && h <= 2240 && (2240 - h) % 40 == 0 ? h : 2240;
    } else if (auto* a = std::get_if<cmd::StripGeom>(&c)) {
        // The menu's three profiles only: CURRENT, FRONT1, FRONT2.
        a->profile = a->profile == 1 || a->profile == 2 ? a->profile : 0;
    } else if (auto* a = std::get_if<cmd::SearchPrune>(&c)) {
        // The menu's four profiles only: CURRENT..BOTH.
        a->profile = a->profile >= 1 && a->profile <= 3 ? a->profile : 0;
    } else if (auto* a = std::get_if<cmd::StripOverlap>(&c)) {
        // Descriptor domain (16/8/0): identity for 0/1/2, else 0
        // (16, today), never clamped to 2.
        a->profile = air::setting_desc::coerce(
            air::setting_desc::by_id(air::setting_desc::Id::StripOverlap),
            a->profile);
    } else if (auto* a = std::get_if<cmd::ChromaQp>(&c)) {
        // The menu's three profiles only: CURRENT, +6, +12.
        a->profile = a->profile == 1 || a->profile == 2 ? a->profile : 0;
    } else if (auto* a = std::get_if<cmd::QueueReorder>(&c)) {
        // Descriptor domain OFF/SHADOW: no actuation profile exists.
        a->profile = air::setting_desc::coerce(
            air::setting_desc::by_id(air::setting_desc::Id::QueueReorder),
            a->profile);
    } else if (auto* a = std::get_if<cmd::PredictMcs>(&c)) {
        a->profile = air::setting_desc::coerce(
            air::setting_desc::by_id(air::setting_desc::Id::PredictMcs),
            a->profile);
    } else if (auto* a = std::get_if<cmd::ByteCap>(&c)) {
        // Descriptor domain OFF/SOFT/HARD (actuating; legacy
        // stored 1 = SOFT): identity for 0/1/2, else 0 (OFF),
        // never clamped to HARD.
        a->profile = air::setting_desc::coerce(
            air::setting_desc::by_id(air::setting_desc::Id::ByteCap),
            a->profile);
    } else if (auto* a = std::get_if<cmd::DecodeDefer>(&c)) {
        a->mode = air::setting_desc::coerce(
            air::setting_desc::by_id(air::setting_desc::Id::DecodeDefer),
            a->mode);
    } else if (auto* a = std::get_if<cmd::E2eTs>(&c)) {
        // Descriptor domain OFF/LOG/OSD (run92 QA: OSD was
        // silently normalized to OFF by a hand-copied domain).
        a->mode = air::setting_desc::coerce(
            air::setting_desc::by_id(air::setting_desc::Id::E2eTs),
            a->mode);
    } else if (auto* a = std::get_if<cmd::Binned544>(&c)) {
        a->on = a->on ? 1 : 0;
    } else if (auto* a = std::get_if<cmd::Debug540>(&c)) {
        // TEMPORARY: variant 0-5, presets 0-3/0-3/0-2.
        const int v = a->packed & 7;
        a->packed = (v > 5 ? 0 : v) | (a->packed & 0x1f8);
        if (((a->packed >> 7) & 3) > 2) a->packed &= ~(3 << 7);
    }
}

}  // namespace radio
