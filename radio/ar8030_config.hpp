#pragma once
// What the AR8030 link runs with: the settings file's values and the command
// line's, read by main() and given to the link when it is made
// (Ar8030Link's constructor). After that, the link's values are its own -
// changed by its commands and its threads, nothing else.
#include <cstdlib>
#include <cstdint>
#include <array>
#include <optional>
#include <string>

#include "system/air/power.hpp"
#include "system/gnd/uplink_power.hpp"

struct Ar8030Config {
    // Native SDIO has no vendor daemon or factory pairing store.
    bool native_sdio = false;
    std::string pairing_file;
    std::optional<std::array<uint8_t, 4>> peer;
    // The channel and width to start on (--ar8030-freq / --ar8030-bw).
    // Defaults taken from the stock boot log for this board (rf_board 16):
    //   gui_fpv_bb_set_freq, freq=5740000 ; gui_fpv_bb_set_bandwidth, bandwidth=0
    unsigned freq_khz = 5740000;
    // -1 = leave the radio on whatever bandwidth it negotiates.
    //
    // Forcing this from the ground does NOT work and measurably hurts: the air
    // unit is the AP and owns the channel, so a unilateral BB_SET_BANDWIDTH(20M)
    // on the DEV side is accepted (returns 0) and then costs throughput -
    // measured 3.06 -> 2.10 Mbps at the USB layer, MCS 10 -> 8.
    int bandwidth = -1;
    bool do_pair = false;
    int ap_index = 0;                // which bb_mac_addr_N to use as the AP
    bool chan_auto = true;           // channel adaptation (scan for the AP)
    bool chan_manual_cli = false;    // --ar8030-chan-manual: pinned to freq_khz from the start
    int chan_hop = 0;                // ar8030_chan_hop: AUTO (0) or AUTO HOP (1)
    int chan_fixed_mhz = 0;          // ar8030_chan_mhz: FIXED there, 0 AUTO / AUTO HOP

    // TX power: stock's encoding (N = hold N mW, N+1 = auto capped at N), as
    // chosen, and our radio's own dBm.
    int tx_power_dbm = kArPwrLevels[ar_pwr_index(kArPwrDefaultMw)].dbm;
    int tx_power_mw = kArPwrDefaultMw;
    int tx_power_want_mw = kArPwrDefaultMw;
    // Our radio's own power by the level: its board's (gnd::uplink_dbm),
    // loaded by the launcher from the board's list (gnd::uplink_load).
    gnd::UplinkLevels uplink = gnd::uplink_builtin();

    // The fastest a picture's first slice gets from its capture stamp to our
    // read: the one calibration the air delay needs, since our clock and the
    // air unit's are not synced (air_floor_ms). Measured with both clocks
    // synced to a host over USB, on the stock air firmware: 17.4-17.9 ms on
    // 2026-09-29 (1080p100 and 720p100), 20.1-20.7 ms on 2026-09-30 (1080p100,
    // three thousand pictures a run) - it moves with the link, so the figure
    // is only as good as this number for the setup at hand.
    int air_floor_us = 20500;

    bool skip_handshake = false;
    int standby_mode = -1;           // -1 leaves the air unit's standby alone, 0/1 pushed after every handshake
    int prj_rf_bw = -1;              // BB_SET_PRJ_DISPATCH cmd 138 (stock: 4); -1 on either disables it
    int prj_rf_pwr_mw = -1;          // (stock: 500)
    int air_bw = -1;                 // air-side bandwidth, sky cmd 0x24, UNVERIFIED units; -1 disables
    int max_kbps = 0;                // ar8030_max_kbps: the video bitrate cap sent at link-up, 0 = none
    int max_exp_us = 0;              // ar8030_max_exp_us: the exposure cap (0 none), sent once its info says maxexp=1
    int antiflicker_hz = 0;          // ar8030_antiflicker_hz: 50 or 60 Hz mains (0 off), sent once its info says antiflicker=1
    int strips = 2;                  // ar8030_strips: strips asked of an air unit that has them (1: whole pictures)
    int early_strip_frac = 650;      // ar8030_early_strip_frac: per mille, sent once its info says earlyfrac=1
    int ring_cap_ms = 0;             // ar8030_ring_cap_ms: the ring's age cap, sent once its info says ringcap=1
    int bitrate_share = 0;           // ar8030_bitrate_share: flat share permille, sent once its info says bitrateshare=1
    int binning_filter = 0;          // ar8030_binning_filter: ISP gate on/off, sent once its info says binningfilter=1
    int codec_clock = 0;             // ar8030_codec_clock: codec MHz, local decoder + sent once its info says codecclock=1
    int rdo_skip = 0;                // ar8030_rdo_skip: Wave5 rdo_skip on/off, sent once its info says rdoskip=1
    int strip_shape = 0;             // ar8030_strip_shape: per-strip bitrate profile, sent once its info says stripshape=1
    int loop_filter = 1;             // ar8030_loop_filter: HEVC loop filter on/off, sent once its info says loopfilter=1
    int strip_geom = 0;              // ar8030_strip_geom: strip CTU-row split, sent once its info says stripgeom=1
    int search_prune = 0;            // ar8030_search_prune: encoder search prune, sent once its info says searchprune=1
    int strip_overlap = 0;           // ar8030_strip_overlap: strip overlap rows profile, sent once its info says stripoverlap=1
    int chroma_qp = 0;               // ar8030_chroma_qp: PPS chroma QP offset profile, sent once its info says chromaqp=1
    int queue_reorder = 0;           // ar8030_queue_reorder: queue reorder shadow, sent once its info says qreorder=1
    int predict_mcs = 0;             // ar8030_predict_mcs: predictive MCS shadow, sent once its info says predict=1
    int byte_cap = 0;                // ar8030_byte_cap: byte cap shadow, sent once its info says bytecap=1
    int decode_defer = 0;            // ar8030_decode_defer: Decode Defer 0 OFF / 1 SHADOW, ground only
    int e2e_ts = 0;                  // ar8030_e2e_ts: E2E Timestamps 0 OFF / 1 LOG / 2 OSD, ground only
    int hts_poke = 2240;             // TEMPORARY HTS poke: session-only, NOT read from settings, never resent
    int binned544 = 0;               // ar8030_binned544: bench binned variant on/off, sent once its info says binned544=1
    int debug540 = 0;                // TEMPORARY ar8030_debug540 packed variant+pokes, sent once its info says debug540=1
    int race_mode = 0;               // ar8030_race_mode: 0 OFF, 1 AUTO, 2 RACE (radio/race_mode.hpp)
    int tdd_phase = 0;               // tdd_phase: N3 on/off, sent once its info says tddphase=1
    bool air_logs = false;           // hud_debug: the air unit's flight logs, sent at link-up
    // Pictures decoded from their first slice (Vdec::stream_supported): on
    // unless KESTREL_STREAM_DECODE=0 or stream_decode 0.
    bool stream_decode = !(getenv("KESTREL_STREAM_DECODE") && atoi(getenv("KESTREL_STREAM_DECODE")) == 0);
    int max_bw_mhz = 40;             // ar8030_max_bw_mhz: 5/10/20/40, 0 AUTO (stock: 20 or 40)
    int max_mcs = -1;                // ar8030_max_mcs: Open8030 here, -1 none
    int steady = 0;                  // ar8030_steady: Open8030 here
    int bw_auto = 0;                 // ar8030_bw_auto: Open8030 here, width follows SNR under the cap
    int radio_fw = 0;                // ar8030_firmware: 0 stock, 1 Open8030 (bb_only.sh loads it)
    int link_profile = 1;            // ar8030_link_profile: 0 low latency, 1 balanced, 2 quality (sent live)
    int frame_mode = 2;              // ar8030_frame_mode: 2 short, 0 standard
    int replay_stock_rf = 1;         // replay stock's startup SET sequence verbatim
    // BB socket port carrying the flight controller's MSP stream, or 0 to
    // leave it alone (2: it rides the telemetry socket).
    int msp_bb_port = 2;
    // --debug-bb-dump: a raw copy of the port-2 telemetry stream (configure +
    // RX only, never TX); --debug-replay: video from a file instead of the
    // baseband; --debug-video-dump: the video socket's bytes to a file.
    std::string dump_path, replay_path, video_dump_path;
    bool decode_enabled = false;     // --ar8030-decode; off = link/OSD only
    // --ar8030-mode WxH@FPS: retune the camera after the handshake (0: what
    // the stock handshake configured).
    int mode_w = 0, mode_h = 0, mode_fps = 0, mode_chn = 0;
    bool probe_modes = false;        // --debug-probe-modes
    bool probe_rf = false;           // --debug-probe-rf
};
