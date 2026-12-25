#pragma once
// The radio's settings (see Setting, base/settings.hpp). main() reads them
// into the Ar8030Config at start; the changes asked of the parts are saved by
// the model as they are asked (radio::Model::save).

#include <string>

#include "base/settings.hpp"
#include "system/air/power.hpp"

namespace radio::setting {

// RADIO: the channel (FIXED, MHz; 0 for none) and AUTO HOP; the caps on the
// video's bitrate (kbps, 0 none), bandwidth (MHz) and MCS (-1 AUTO); Steady.
inline constexpr Setting<int> ar8030_chan_mhz{"ar8030_chan_mhz", 0};
inline constexpr Setting<int> ar8030_chan_hop{"ar8030_chan_hop", 0};
inline constexpr Setting<int> ar8030_max_kbps{"ar8030_max_kbps", 0};
// VIDEO > Max Exposure: the air unit's auto exposure goes no longer, us (0 none,
// the default: a cap trades the picture indoors for a few ms, the pilot's choice).
inline constexpr Setting<int> ar8030_max_exp_us{"ar8030_max_exp_us", 0};
// VIDEO > Anti-Flicker: the mains frequency the air unit's auto exposure keeps
// to whole half-cycles of, Hz (50 or 60; 0 OFF, the default: its camera's own).
inline constexpr Setting<int> ar8030_antiflicker_hz{"ar8030_antiflicker_hz", 0};
// VIDEO > Strips: the strips a kestrel-air that has them encodes each picture
// in (KA_CMD_STRIPS), sent as each one, joined again here; 1: whole pictures.
// 2 by default: row 0 lit 35.5-36.4 ms (whole pictures 39.3) with one join;
// 3 and 4 are faster (32.4, 31.2) but each join is one more place the strips
// meet and each strip has fewer bits for its detail.
inline constexpr Setting<int> ar8030_strips{"ar8030_strips", 4};
// VIDEO > Early Strip: how far into each strip a kestrel-air that says
// earlyfrac=1 starts its encoder on it, per mille (0: off, else 400..850).
// 650 is today's behaviour (KA_EARLY_STRIP_FRAC's default); 55-60% is
// bench only - below 57.5% the encoder can catch the camera mid-strip and
// read rows not written yet, a torn picture.
inline constexpr Setting<int> ar8030_early_strip_frac{"ar8030_early_strip_frac", 650};
// VIDEO > Ring Cap: the age bound on the air unit's packet ring, ms (0: OFF,
// the default: today's depth-only bound; else 8 or 4). Past the cap the air
// unit pauses its encoder's input until the ring drains and drops a picture
// whose head slice is over 25 ms old whole: repeats instead of queued
// latency. Sent once its info says ringcap=1.
inline constexpr Setting<int> ar8030_ring_cap_ms{"ar8030_ring_cap_ms", 0};
// VIDEO > Bitrate Share: the A/B test setting (run 44). 0: CURRENT,
// the default - today's strategy share x82 and fps coefficient
// exactly. Else a flat share of throughput in permille (menu
// 500/420/360, the Link Fallback rung shares) bypassing strategy/x82/fps_coef,
// capped air-side at today's share at the current MCS so it can only
// lower the target. Link Fallback rungs win while active. Sent once its info
// says bitrateshare=1.
inline constexpr Setting<int> ar8030_bitrate_share{"ar8030_bitrate_share", 0};
// VIDEO > Binning Filter: the air ISP's binning_filter gate (0: OFF, the
// default: scaler 540p output alone; 1: ON, the vendor stage's one bit,
// ISP 0x3c40 bit 0 - no register image exists for it, so what it does to
// the picture is a bench A/B). Sent once its info says binningfilter=1.
inline constexpr Setting<int> ar8030_binning_filter{"ar8030_binning_filter", 0};
// VIDEO > Codec Clock (run 89 split): ONE persisted enum, four
// states: 0 both DEFAULT, 1 goggle decoder 500, 2 air encoder 500,
// 3 both 500. Legacy MHz on this key migrates 0->0, 500->3 loud,
// 300/400/600/garbage->0 loud. Rollback run88 reads 1/2/3 invalid
// and rewrites DEFAULT loud (raised state lost, never stale
// both-500). Air 500 raises Early floor; goggle 500 shares core
// with the DVR encoder. air 600 gated/refused, goggle 600 bench-only; 100 C reverts that end to 300.
inline constexpr Setting<int> ar8030_codec_clock{"ar8030_codec_clock", 0};
// VIDEO > RDO Skip (run 61): the Wave5 sequence-init rdo_skip bit
// (0: OFF, the default, the vendor value and today's behaviour; 1:
// ON, upstream's default - RDO skipped, encode cheaper, RC pays in
// QP). A change recreates the air encoder channel. Sent once its
// info says rdoskip=1.
inline constexpr Setting<int> ar8030_rdo_skip{"ar8030_rdo_skip", 0};
// VIDEO > Strip Shape (run 61): per-strip bitrate profile at 4
// strips (0: CURRENT, the default, row-proportional exactly; 1:
// MILD, 2: STRONG - bits move top to bottom at constant total,
// strip 0 is the beam-race gate). Live. Sent once its info says
// stripshape=1.
inline constexpr Setting<int> ar8030_strip_shape{"ar8030_strip_shape", 0};
// VIDEO > Loop Filter (run 62): the Wave5 HEVC deblocking loop
// filter (1: ON, the default, today's behaviour exactly - the
// control is not even set air-side; 0: OFF, sequence-init
// DISABLED, PPS disable_deblk so the decoder skips it too; SAO is
// already off either way). A change recreates the air encoder
// channel. Sent once its info says loopfilter=1.
inline constexpr Setting<int> ar8030_loop_filter{"ar8030_loop_filter", 1};
// VIDEO > Strip Geom (run 63): the strip CTU-row split at 1080p 4
// strips (0: CURRENT, the default, today's 5/4/4/4 exactly; 1:
// FRONT1 4/4/4/5, 2: FRONT2 3/4/5/5 - front-loaded toward the
// rows the beam reaches first, last strip's coded height grows
// 264 -> 328). Other modes stay CURRENT air-side whatever this
// says. A change recreates the air encoder channel. Sent once its
// info says stripgeom=1.
inline constexpr Setting<int> ar8030_strip_geom{"ar8030_strip_geom", 0};
// VIDEO > Search Prune (run 63, stage 1): air encoder search
// pruning (0: CURRENT, the default, vendor search with both
// controls untouched; 1: MERGE1 merge candidates 2->1, 2: TMVP0
// temporal MV prediction off, 3: BOTH). Sequence-init controls; a
// change recreates the air encoder channel. Sent once its info
// says searchprune=1.
inline constexpr Setting<int> ar8030_search_prune{"ar8030_search_prune", 0};
// VIDEO > Strip Overlap (run 65): rows each strip codes past its
// joins (0: 16, the default, today exactly; 1: 8 - 48 fewer coded
// rows a picture at 1080p 4 strips, the last strip moves too; 2: 0;
// the seam check is the verdict). Persisted across boot (prune88
// honours valid 0/1/2, invalid rewrites to 0 counted). The overlap
// rides the packet header, so the joiner is unchanged. A change recreates the air encoder
// channel. Sent once its info says stripoverlap=1.
inline constexpr Setting<int> ar8030_strip_overlap{"ar8030_strip_overlap", 0};
// VIDEO > Chroma QP (run 65): PPS chroma QP offsets (0: CURRENT,
// the default, untouched byte-for-byte; 1: +6, 2: +12, Cb and Cr
// alike). Sequence-init only; a change recreates the air encoder
// channel. Sent once its info says chromaqp=1. Bench first gate:
// the PPS offset parsed out of a DVR capture - absent kills it.
inline constexpr Setting<int> ar8030_chroma_qp{"ar8030_chroma_qp", 0};
// VIDEO > Queue Reorder (run 66, shadow stage Q0): cross-picture
// radio queue reordering measurement (0: OFF, the default, today
// exactly; 1: SHADOW - the air unit logs ring-composition snapshots
// at strip 0/1, FIFO untouched, nothing reordered). Actuation
// profiles are not offered in this build. Sent once its info says
// qreorder=1. Gate/kill in round12/queue-predictive.md.
inline constexpr Setting<int> ar8030_queue_reorder{"ar8030_queue_reorder", 0};
// VIDEO > Predictive MCS (run 66, shadow stage P1): margin/slope
// MCS-drop predictor scoring (0: OFF, the default, today exactly;
// 1: SHADOW - ground log-only fire/verdict lines, no MCS cap, no
// bitrate scale, Link Fallback untouched). Sent once its info says
// predict=1 (the air records it for log context only).
inline constexpr Setting<int> ar8030_predict_mcs{"ar8030_predict_mcs", 0};
// VIDEO > Byte Cap: queue-aware per-picture byte cap,
// actuating (0: OFF, the default, today exactly; 1: SOFT -
// legacy stored 1 reads SOFT; 2: HARD). Diagnostics SHADOW
// never arms it. Sent once its info says bytecap=1; held loud
// in the menu until then. Gate/kill in
// round12/tail-levers.md section 2.
inline constexpr Setting<int> ar8030_byte_cap{"ar8030_byte_cap", 0};
// VIDEO > Decode Defer (run 68, shadow stage): ground-only
// decode scheduling measurement (0: OFF, the default, today
// exactly; 1: SHADOW - at each strip 0/1 feed, where the
// previous bottom strip was, plus centre reap by bottom
// overlap; no feed order changes, nothing dropped). No sky
// command, nothing sent to the air unit. Gate/kill in
// round12/tail-levers.md section 1.
inline constexpr Setting<int> ar8030_decode_defer{"ar8030_decode_defer", 0};
// VIDEO > E2E Timestamps (run 64 stage 1, run 67 OSD):
// ground-only end-to-end stage timing (0: OFF, the default -
// today's behaviour and log lines exactly; 1: LOG - the
// renderer's 5 s E2E line, per strip, unified percentiles;
// 2: OSD - LOG plus the stats-screen block). No sky command,
// nothing sent to the air unit, no control consumer. Saved
// like the other VIDEO rows.
inline constexpr Setting<int> ar8030_e2e_ts{"ar8030_e2e_ts", 0};
// VIDEO > HTS Poke (run 62) deliberately has NO setting here: it
// is a session-only bench poke (2240 normal at every start, never
// saved, never resent - a saved trim would reapply uncommanded at
// link-up, possibly into a mode whose compensation is invalid).
// Do not "fix" this by adding one.
// VIDEO > Binned 544: bench variant of the 540p mode (0: OFF, the
// default: the CVISP scaler 960x540 from 1920x1080; 1: ON, the sensor
// binned 960x544 at the next 540p selection, encoder crops to 540 -
// the height-alignment discriminator: 540 is not a multiple of 8).
// Sent once its info says binned544=1.
inline constexpr Setting<int> ar8030_binned544{"ar8030_binned544", 0};
// TEMPORARY debug540 (run 26 bench; REMOVE with the debug menu rows):
// VIDEO > 540 Debug / Scaler Ratio / Scaler Enable / Scaler Out,
// packed: variant bits 0-2 (0 OFF normal, 1 SCALER, 2 BIN GATE,
// 3 BINNED 544, 4 WIDTH-LIE, 5 ROW-BIN), ratio preset bits 3-4, enable preset
// bits 5-6, out-geom preset bits 7-8. 0 is the normal scaler path.
// Sent once its info says debug540=1.
inline constexpr Setting<int> ar8030_debug540{"ar8030_debug540", 0};
// VIDEO > Link Fallback: 0 OFF (the default: today's behaviour exactly),
// 1 AUTO (the signal-score ladder R0-R2 owns Link Profile, Ring Cap,
// share, resend cap and, at R2, MCS/width caps), 2 LOCK R0 (locked R0).
// Needs a kestrel-air that says linkfallback=1 (the pre-rename race=1
// capability is also accepted); with anything else nothing actuates and
// the row says so. Run108 renamed the persisted key; the legacy key
// below is a migration tombstone only (radio/link_fallback_setting.hpp
// copies it to the new key and removes it before link config is read).
inline constexpr Setting<int> ar8030_link_fallback_mode{"ar8030_link_fallback_mode", 0};
inline constexpr Setting<int> ar8030_race_mode_legacy{"ar8030_race_mode", 0};
inline constexpr Setting<int> ar8030_max_bw_mhz{"ar8030_max_bw_mhz", 40};
// RADIO > Auto Bandwidth: Open8030 here follows the SNR with the link width
// (1), under the Max Bandwidth cap, instead of running manual to the cap
// (0, the default: today's behaviour on the P1 goggle, whose radio config
// ships bw_auto off). Sent live and at every link-up while on (request
// 0x0c5a0039, send_caps); off is sent only from the menu, to lift an on, so
// a radio whose config enables it (VRX Pro) keeps it until told otherwise.
inline constexpr Setting<int> ar8030_bw_auto{"ar8030_bw_auto", 0};
inline constexpr Setting<int> ar8030_max_mcs{"ar8030_max_mcs", -1};
inline constexpr Setting<int> ar8030_steady{"ar8030_steady", 0};
// The VRX's radio firmware (1 Open8030 where it is on the unit, 0 stock) and
// its TDD frame (2 short, 0 standard, stock's: the short one's uplink is some
// 3 dB weaker): bb_only.sh loads them with the radio.
inline constexpr Setting<int> ar8030_firmware{"ar8030_firmware", 1};
inline constexpr Setting<int> ar8030_frame_mode{"ar8030_frame_mode", 0};
// RADIO > Link Profile, Open8030 on the VRX: the radio config bb_only.sh
// uploads with it (0 open8030-lowlatency.json, 1 open8030.json, 2
// open8030-quality.json).
inline constexpr Setting<int> ar8030_link_profile{"ar8030_link_profile", 1};
// TX power, mW in stock's encoding (N hold, N+1 auto capped at N).
inline constexpr Setting<int> tx_power_mw{"tx_power_mw", kArPwrDefaultMw};
// The last air unit linked to (its radio MAC, as a number).
inline constexpr Setting<int> ar8030_last_peer{"ar8030_last_peer", 0};
// The bring-up: decode on, the baseband's slot and port, its bandwidth gear
// (-1 the radio's own), stock's PRJ_DISPATCH values (-1 off), the fastest
// capture-to-arrival the air delay is pinned to (ms), the MSP port to drain
// (0 off), stock's RF config on replay, the bring-up watchdog.
inline constexpr Setting<int> ar8030_decode{"ar8030_decode", 1};
inline constexpr Setting<int> ar8030_slot{"ar8030_slot", 0};
inline constexpr Setting<int> ar8030_port{"ar8030_port", 3};
inline constexpr Setting<int> ar8030_bw{"ar8030_bw", -1};
inline constexpr Setting<int> prj_rf_bw{"prj_rf_bw", -1};
inline constexpr Setting<int> prj_rf_pwr_mw{"prj_rf_pwr_mw", -1};
inline constexpr Setting<int> air_bw{"air_bw", -1};
inline constexpr Setting<float> air_floor_ms{"air_floor_ms", 20.5f};
inline constexpr Setting<int> msp_bb_port{"msp_bb_port", 2};
inline constexpr Setting<int> replay_stock_rf{"replay_stock_rf", 1};
inline constexpr Setting<int> bb_watchdog{"bb_watchdog", 0};
// Pictures to the decoder slice by slice (0: whole).
inline constexpr Setting<int> stream_decode{"stream_decode", 1};

// An air unit's own, under the key its MAC names (sky_<MAC>): each of its
// camera's settings as it last reported them (def: what it says now), the TX
// power chosen for it, and what it is (its features, 0x100 set once known).
inline MadeSetting<int> air_camera(const std::string& air, const char* what, int def = 0) {
    return {air + "_" + what, def};
}
inline MadeSetting<int> air_tx_power_mw(const std::string& air, int def) {
    return {air + "_tx_power_mw", def};
}
inline MadeSetting<int> air_features(const std::string& air) { return {air + "_air", 0}; }
// What it is (its project number, system/air/power.hpp): its power levels, before it has said so
// on a link that was lost and reopened.
inline MadeSetting<int> air_prj(const std::string& air) { return {air + "_prj", 0}; }
// The strips it can encode a picture in (its info's strips=N/M, M), for the
// ask at the start of the next handshake.
inline MadeSetting<int> air_strips(const std::string& air) { return {air + "_strips", 0}; }
// The distance's zero for an air unit (by its radio MAC, no colons), as
// "<power-up id>:<raw>".

}  // namespace radio::setting
