#pragma once
// The air unit's video encoder: the cap on its bitrate, and the one on its
// camera's exposure (kestrel-air's two caps on the picture it sends), and
// the strips it sends each picture in.
#include <cstdint>

#include "system/part.hpp"

namespace air {

struct EncoderState {
    int max_kbps = 0;              // 0: none
    int max_exp_us = 0;            // 0: none
    int antiflicker_hz = 0;        // 50 or 60 Hz mains (0: off)
    int strips = 1;                // pictures in strips (1: whole pictures)
    int early_strip_frac = 650;    // per mille (0: off, else 400..950)
    int ring_cap_ms = 0;           // the packet ring's age cap, ms (0: off, else 8 or 4)
    int bitrate_share = 0;         // flat share permille (0: CURRENT, else 500/420/360)
    int binning_filter = 0;        // the ISP binning_filter gate (0: off, 1: on)
    int codec_clock = 0;           // Wave521C codec clock MHz (0: bootloader rate)
    int rdo_skip = 0;              // Wave5 rdo_skip (0: vendor off, 1: on)
    int strip_shape = 0;           // per-strip bitrate profile (0 CURRENT, 1 MILD, 2 STRONG)
    int loop_filter = 1;           // HEVC deblocking loop filter (1: on/today, 0: off)
    int hts_poke = 2240;           // TEMPORARY HTS poke (2240: normal; session-only, never saved)
    int strip_geom = 0;            // strip CTU-row split (0 CURRENT, 1 FRONT1, 2 FRONT2)
    int search_prune = 0;          // encoder search prune (0 CURRENT, 1 MERGE1, 2 TMVP0, 3 BOTH)
    int strip_overlap = 0;         // strip overlap rows (0: 16 today, 1: 8)
    int chroma_qp = 0;             // PPS chroma QP offset (0 CURRENT, 1 +6, 2 +12)
    int queue_reorder = 0;         // queue reorder shadow (0 OFF, 1 SHADOW)
    int predict_mcs = 0;           // predictive MCS shadow (0 OFF, 1 SHADOW)
    int byte_cap = 0;              // byte cap shadow (0 OFF, 1 SHADOW)
    int decode_defer = 0;          // Decode Defer (0 OFF, 1 SHADOW; ground only)
    int e2e_ts = 0;                // E2E Timestamps (0 OFF, 1 LOG, 2 OSD; ground only)
    int binned544 = 0;             // the bench binned 960x544 variant (0: off, 1: on)
    int debug540 = 0;              // TEMPORARY debug540 packed variant+pokes (0: normal)
    int race_mode = 0;             // Race Mode: 0 OFF, 1 AUTO, 2 RACE
    int race_rung = -1;            // the ladder's rung 0..2 (-1: OFF)
    int race_score = -1;           // fast signal score 0..100 (-1: no score signal)
    bool race_air = false;         // the air unit says race=1 (actuation possible)
    uint32_t taken = 0;            // the last change carried out (Ticket::seq)
};

// Max Bitrate: kestrel-air's video bitrate cap, kbps (0 = AUTO: it follows the
// link, up to 20 Mbps; a cap above that lets kestrel-air go to it, 40 at most,
// on a link that carries it - 40 MHz). Below the link's own rate it buys a
// steadier picture and shorter slices on the air; stock air units ignore it.
static const int kArMaxBrVals[]     = { 0, 6000, 8000, 10000, 12000, 15000, 18000, 20000, 22000, 25000,
                                        30000, 35000, 40000 };
static const char* kArMaxBrLabels[] = { "AUTO", "6 Mbps", "8 Mbps", "10 Mbps", "12 Mbps",
                                        "15 Mbps", "18 Mbps", "20 Mbps", "22 Mbps", "25 Mbps",
                                        "30 Mbps", "35 Mbps", "40 Mbps" };
static const int kArMaxBrCount = 13;
static inline int ar_maxbr_index(int kbps) {
    for (int i = 0; i < kArMaxBrCount; i++) if (kArMaxBrVals[i] == kbps) return i;
    return 0;
}
// Max Exposure: the longest exposure the air unit's auto exposure may use, us
// (0, OFF: its camera's own - 10 ms indoors on the P1, 16.5 in the dark). Past
// it the gain makes up the rest: less blur and a fresher picture, more grain
// in low light. A kestrel-air that says maxexp=1 in its info takes it live.
static const int kArMaxExpVals[]     = { 1000, 2000, 3000, 4000, 5000, 6000, 8000, 10000, 0 };
static const char* kArMaxExpLabels[] = { "1 ms", "2 ms", "3 ms", "4 ms", "5 ms", "6 ms", "8 ms",
                                         "10 ms", "OFF" };
static const int kArMaxExpCount = 9;
static inline int ar_maxexp_index(int us) {
    for (int i = 0; i < kArMaxExpCount; i++) if (kArMaxExpVals[i] == us) return i;
    return kArMaxExpCount - 1;   // OFF
}
// Anti-Flicker: the mains frequency (Hz; 0, OFF: none) whose lighting the air
// unit's auto exposure keeps from flickering - an exposure longer than a mains
// half-cycle shortened to whole ones. A kestrel-air that says antiflicker=1 in
// its info takes it live.
static const int kArAntiFlickerVals[]     = { 0, 50, 60 };
static const char* kArAntiFlickerLabels[] = { "OFF", "50 Hz", "60 Hz" };
static const int kArAntiFlickerCount = 3;
static inline int ar_antiflicker_index(int hz) {
    for (int i = 0; i < kArAntiFlickerCount; i++) if (kArAntiFlickerVals[i] == hz) return i;
    return 0;   // OFF
}
// Strips: each picture encoded and sent as strips of rows, the top one out of
// the air unit's encoder sooner (ar8030_strips; OFF: whole pictures).
static const int kArStripsVals[]     = { 1, 2, 3, 4 };
static const char* kArStripsLabels[] = { "OFF", "2", "3", "4" };
static const int kArStripsCount = 4;
// Early Strip: how far into each strip the air unit's encoder starts on it,
// as a share of the strip's rows (ar8030_early_strip_frac; OFF: marks at each
// strip's last row, as before). 65% is today's behaviour; 55-60% is bench
// only (below 57.5% the encoder can catch the camera mid-strip and read rows
// not written yet: a torn picture). 90/95% exist for the 540p variants,
// whose coded rows land slower (run 38: the air unit also guards the
// effective value - SCALER/BIN GATE >= 90%, binned/ROW-BIN >= 80% - and
// logs requested vs effective). A change takes effect at the next picture.
static const int kArEarlyFracVals[]     = { 0, 400, 450, 500, 550, 600, 650, 700, 750, 800, 850, 900, 950 };
static const char* kArEarlyFracLabels[] = { "OFF", "40%", "45%", "50%", "55%", "60%", "65%", "70%", "75%", "80%", "85%", "90%", "95%" };
static const int kArEarlyFracCount = 13;
// Ring Cap: the age bound on the air unit's packet ring (ar8030_ring_cap_ms;
// OFF: today's depth-only bound, some four pictures). 8 ms first: 4 ms can
// pause on normal TDD jitter and cost frame rate. A kestrel-air that says
// ringcap=1 in its info takes it live.
static const int kArRingCapVals[]     = { 0, 8, 4 };
static const char* kArRingCapLabels[] = { "OFF", "8 ms", "4 ms" };
static const int kArRingCapCount = 3;
// Bitrate Share: the A/B test setting (ar8030_bitrate_share; CURRENT:
// today's strategy share x82 and fps coefficient exactly, the
// default). A flat share bypasses those, capped air-side at today's
// share at the current MCS so it only ever lowers the target; the
// values are the Race rung shares, for direct comparison without the
// rest of a rung. A kestrel-air that says bitrateshare=1 takes it live.
static const int kArShareVals[]     = { 0, 500, 420, 360 };
static const char* kArShareLabels[] = { "CURRENT", "50%", "42%", "36%" };
static const int kArShareCount = 4;
// Binning Filter: the air ISP's binning_filter gate (ar8030_binning_filter;
// OFF: the scaler 540p output alone, today's behaviour). A kestrel-air that
// says binningfilter=1 in its info takes it live.
static const int kArBinningVals[]     = { 0, 1 };
static const char* kArBinningLabels[] = { "OFF", "ON" };
static const int kArBinningCount = 2;

// Codec Clock: Wave521C clock both ends (ar8030_codec_clock; DEFAULT:
// bootloader rate, today's behaviour). 600 MHz GATED OUT run 33:
// on device 600 showed noise then black picture until changed back
// and restarted; 500 MHz works (goggle SoC ~63 C). Menu offers up
// to 500; saved/requested 600 clamps to 500 in link/air paths and
// the kernel parameter refuses >500.
static const int kArCodecClockVals[]     = { 0, 300, 400, 500 };
static const char* kArCodecClockLabels[] = { "DEFAULT", "300 MHz", "400 MHz", "500 MHz" };
static const int kArCodecClockCount = 4;

// RDO Skip (run 61): the Wave5 sequence-init rdo_skip bit
// (ar8030_rdo_skip; OFF: the vendor value, today's behaviour).
// ON is upstream's default: encode cheaper, more bits at the same
// QP, RC pays in QP. A change recreates the air encoder channel.
// Only an air unit that says rdoskip=1 takes it.
static const int kArRdoSkipVals[]     = { 0, 1 };
static const char* kArRdoSkipLabels[] = { "OFF", "ON" };
static const int kArRdoSkipCount = 2;
// Strip Shape (run 61): per-strip bitrate profile at 4 strips
// (ar8030_strip_shape; CURRENT: row-proportional exactly, today's
// behaviour). MILD/STRONG move bits top to bottom at constant
// total: strip 0 (the beam-race gate) 28.6% -> 21.8%/17.6%.
// Live. Only an air unit that says stripshape=1 takes it.
static const int kArStripShapeVals[]     = { 0, 1, 2 };
static const char* kArStripShapeLabels[] = { "CURRENT", "MILD", "STRONG" };
static const int kArStripShapeCount = 3;
// Loop Filter (run 62): the Wave5 HEVC deblocking loop filter
// (ar8030_loop_filter; ON: today's behaviour exactly, the control
// untouched air-side; OFF: sequence-init DISABLED, the PPS tells
// this unit's decoder to skip deblocking too). SAO is already off
// in the shipped stream either way. A change recreates the air
// encoder channel. Only an air unit that says loopfilter=1.
static const int kArLoopFilterVals[]     = { 1, 0 };
static const char* kArLoopFilterLabels[] = { "ON", "OFF" };
static const int kArLoopFilterCount = 2;
// TEMPORARY HTS Poke (run 62): the SC231AI's line length, 2240
// (normal) down to 1960 in 40 steps, VTS raised air-side to hold
// 60 fps. Session-only: no setting, 2240 at every start, reset
// when the air restarts, never resent. Camera Lock must be OFF
// (the air refuses both ways). Only an air unit that says
// htspoke=1 (sc231ai only). Remove with the stage-2 setting.
static const int kArHtsPokeVals[]     = { 2240, 2200, 2160, 2120, 2080, 2040, 2000, 1960 };
static const char* kArHtsPokeLabels[] = { "2240", "2200", "2160", "2120", "2080", "2040", "2000", "1960" };
static const int kArHtsPokeCount = 8;
// Strip Geom (run 63): the strip CTU-row split at 1080p 4 strips
// (ar8030_strip_geom; CURRENT: today's 5/4/4/4 exactly). FRONT1
// 4/4/4/5 / FRONT2 3/4/5/5 front-load the strips the beam reaches
// first; the last strip's coded height grows 264 -> 328 rows. A
// change recreates the air encoder channel. Only an air unit that
// says stripgeom=1.
static const int kArStripGeomVals[]     = { 0, 1, 2 };
static const char* kArStripGeomLabels[] = { "CURRENT", "FRONT1", "FRONT2" };
static const int kArStripGeomCount = 3;
// Search Prune (run 63, stage 1): air encoder search pruning
// (ar8030_search_prune; CURRENT: vendor search, both controls
// untouched). MERGE1 caps merge candidates 2->1, TMVP0 turns
// temporal MV prediction off, BOTH is both. A change recreates
// the air encoder channel. Only an air unit that says
// searchprune=1.
static const int kArSearchPruneVals[]     = { 0, 1, 2, 3 };
static const char* kArSearchPruneLabels[] = { "CURRENT", "MERGE1", "TMVP0", "BOTH" };
static const int kArSearchPruneCount = 4;
// Strip Overlap (run 65): rows coded past each strip join
// (ar8030_strip_overlap; 16: today exactly, 8: 48 fewer coded rows
// a picture at 1080p 4 strips, last strip moves too - the seam
// check is the verdict). A change recreates the air encoder
// channel. Only an air unit that says stripoverlap=1.
static const int kArStripOverlapVals[]     = { 0, 1 };
static const char* kArStripOverlapLabels[] = { "16", "8" };
static const int kArStripOverlapCount = 2;
// Chroma QP (run 65): PPS chroma QP offsets (ar8030_chroma_qp;
// CURRENT: untouched, byte-for-byte). +6/+12 starve chroma; RC
// re-spends the bits on luma at fixed kbps, so the bench gates on
// the PPS offset parsed from a DVR capture first. A change
// recreates the air encoder channel. Only an air unit that says
// chromaqp=1.
static const int kArChromaQpVals[]     = { 0, 1, 2 };
static const char* kArChromaQpLabels[] = { "CURRENT", "+6", "+12" };
static const int kArChromaQpCount = 3;
// Queue Reorder (run 66, shadow Q0): OFF is today exactly, SHADOW
// logs ring-composition snapshots air-side, FIFO untouched. No
// actuation cell exists in this build. Only qreorder=1.
static const int kArQueueReorderVals[]     = { 0, 1 };
static const char* kArQueueReorderLabels[] = { "OFF", "SHADOW" };
static const int kArQueueReorderCount = 2;
// Predictive MCS (run 66, shadow P1): OFF is today exactly, SHADOW
// scores margin/slope rules ground-side, log-only. No bitrate or
// MCS-cap cell exists in this build. Only predict=1.
static const int kArPredictMcsVals[]     = { 0, 1 };
static const char* kArPredictMcsLabels[] = { "OFF", "SHADOW" };
static const int kArPredictMcsCount = 2;
// Byte Cap (run 68, shadow): OFF is today exactly, SHADOW logs
// the would-be scale grid air-side, no scale applied. No
// actuation cell exists in this build. Only bytecap=1.
static const int kArByteCapVals[]     = { 0, 1 };
static const char* kArByteCapLabels[] = { "OFF", "SHADOW" };
static const int kArByteCapCount = 2;
// Decode Defer (run 68, shadow): ground-only gate
// (ar8030_decode_defer; OFF: today's behaviour exactly,
// SHADOW: deferrable-bottom + centre-reap overlap line in the
// ground log). Nothing sent to the air unit either way.
static const int kArDecodeDeferVals[]     = { 0, 1 };
static const char* kArDecodeDeferLabels[] = { "OFF", "SHADOW" };
static const int kArDecodeDeferCount = 2;
// E2E Timestamps (run 64 stage 1, run 67 OSD): ground-only
// gate (ar8030_e2e_ts; OFF: today's behaviour exactly, LOG:
// the renderer's 5 s per-strip stage line, OSD: LOG plus the
// stats-screen glass/stage block). Nothing sent to the air
// unit either way.
static const int kArE2eTsVals[] = { 0, 1, 2 };
static const char* kArE2eTsLabels[] = { "OFF", "LOG", "OSD" };
static const int kArE2eTsCount = 3;

// Grouped experiment profiles (run 71): ground-only menu grouping
// over the run 61-68 rows above - no new sky command, no air-side
// state. A profile row sets its underlying rows to a fixed tuple
// through their existing setters (only the ones that change, so no
// needless encoder recreates); the individual rows stay listed and
// editable, and any tuple that matches no profile reads CUSTOM
// (selecting CUSTOM changes nothing: individual control). Profile
// state is derived from the underlying values, so it persists and
// is resent on link-up exactly as they are, and the settings
// record derives the same names. Defaults are today-exact:
// Fast Encode OFF, Strip Profile CURRENT, Diagnostics OFF.
// Fast Encode ON is the bound-first stack (RDO Skip ON, Search
// Prune BOTH, Loop Filter OFF, Chroma QP +12); OFF restores each
// row's today value. Strip Profile MILD is Geom FRONT1 + Shape
// MILD + Overlap 8, STRONG is FRONT2 + STRONG + 8. Diagnostics
// SHADOW is Queue/Predictive/Byte Cap/Decode Defer SHADOW plus
// E2E Timestamps LOG (an E2E OSD already set is kept and still
// reads SHADOW; Diagnostics OFF turns E2E off with the shadows).
// Shadows stay shadow-only: no profile value actuates anything
// the individual rows could not.
struct FastEncodeTuple { int rdo_skip, search_prune, loop_filter, chroma_qp; };
static const FastEncodeTuple kFastEncodeTuples[] = {{0, 0, 1, 0}, {1, 3, 0, 2}};
static const int kArFastEncodeVals[] = { 0, 1, 2 };
static const char* kArFastEncodeLabels[] = { "OFF", "ON", "CUSTOM" };
static const int kArFastEncodeCount = 3;
static inline int fast_encode_profile(int rdo_skip, int search_prune, int loop_filter, int chroma_qp) {
    for (int i = 0; i < 2; ++i) {
        const FastEncodeTuple& t = kFastEncodeTuples[i];
        if (rdo_skip == t.rdo_skip && search_prune == t.search_prune &&
            loop_filter == t.loop_filter && chroma_qp == t.chroma_qp) return i;
    }
    return 2;  // CUSTOM
}
struct StripTuple { int strip_geom, strip_shape, strip_overlap; };
static const StripTuple kStripTuples[] = {{0, 0, 0}, {1, 1, 1}, {2, 2, 1}};
static const int kArStripProfileVals[] = { 0, 1, 2, 3 };
static const char* kArStripProfileLabels[] = { "CURRENT", "MILD", "STRONG", "CUSTOM" };
static const int kArStripProfileCount = 4;
static inline int strip_profile(int strip_geom, int strip_shape, int strip_overlap) {
    for (int i = 0; i < 3; ++i) {
        const StripTuple& t = kStripTuples[i];
        if (strip_geom == t.strip_geom && strip_shape == t.strip_shape &&
            strip_overlap == t.strip_overlap) return i;
    }
    return 3;  // CUSTOM
}
static const int kArDiagnosticsVals[] = { 0, 1, 2 };
static const char* kArDiagnosticsLabels[] = { "OFF", "SHADOW", "CUSTOM" };
static const int kArDiagnosticsCount = 3;
static inline int diagnostics_profile(int queue_reorder, int predict_mcs, int byte_cap,
                                      int decode_defer, int e2e_ts) {
    const int shadows = (queue_reorder == 1) + (predict_mcs == 1) +
                        (byte_cap == 1) + (decode_defer == 1);
    if (shadows == 4 && e2e_ts >= 1) return 1;  // SHADOW (E2E LOG or OSD)
    if (shadows == 0 && e2e_ts == 0) return 0;  // OFF
    return 2;  // CUSTOM
}
// Settings-record names for the derived profile state.
static inline const char* fast_encode_name(int profile) {
    return profile == 0 ? "off" : profile == 1 ? "on" : "custom";
}
static inline const char* strip_profile_name(int profile) {
    return profile == 0 ? "current" : profile == 1 ? "mild" :
           profile == 2 ? "strong" : "custom";
}
static inline const char* diagnostics_name(int profile) {
    return profile == 0 ? "off" : profile == 1 ? "shadow" : "custom";
}

// Binned 544: the bench binned 960x544 variant of the 540p mode
// (ar8030_binned544; 0: OFF, the default, the CVISP scaler 960x540;
// 1: ON, sensor binned at the next 540p selection). Only an air unit
// that says binned544=1 in its info takes it.
static const int kArBinned544Vals[]     = { 0, 1 };
static const char* kArBinned544Labels[] = { "OFF", "ON" };
static const int kArBinned544Count = 2;

// TEMPORARY debug540 rows (REMOVE with the debug menu): variant and
// the raw scaler register poke presets. Packed in ar8030_debug540:
// variant bits 0-2, ratio 3-4, enable 5-6, out-geom 7-8.
static const int kArDebug540Vals[]        = { 0, 1, 2, 3, 4, 5 };
static const char* kArDebug540Labels[]    = { "OFF", "SCALER", "BIN GATE", "BINNED 544", "WIDTH-LIE", "ROW-BIN" };
static const int kArDebug540Count = 6;
static const int kArScalerRatioVals[]     = { 0, 1, 2, 3 };
static const char* kArScalerRatioLabels[] = { "TEMPLATE", "1:1", "2:1", "4:1" };
static const int kArScalerRatioCount = 4;
static const int kArScalerEnableVals[]     = { 0, 1, 2, 3 };
static const char* kArScalerEnableLabels[] = { "VENDOR", "PORT0", "NONE", "ALL" };
static const int kArScalerEnableCount = 4;
static const int kArScalerOutVals[]     = { 0, 1, 2 };
static const char* kArScalerOutLabels[] = { "960x540", "1920x1080", "960x544" };
static const int kArScalerOutCount = 3;
// The air unit's feature bit (air::UnitState::features) saying both ends can:
// its kestrel-air sends strips and this goggle joins them (= the radio's
// Ar8030Link::kAirFeatStrips).
static const uint16_t kFeatStrips = 0x2000;
// ... and the one saying it takes Max Exposure live (its info's maxexp=1, =
// Ar8030Link::kAirFeatMaxExp).
static const uint16_t kFeatMaxExp = 0x1000;
// ... and Anti-Flicker (its info's antiflicker=1, = Ar8030Link::kAirFeatAntiFlicker).
static const uint16_t kFeatAntiFlicker = 0x8000;
static inline int ar_strips_index(int n) {
    for (int i = 0; i < kArStripsCount; i++) if (kArStripsVals[i] == n) return i;
    return n < 1 ? 0 : kArStripsCount - 1;
}

class Encoder : public Part<EncoderState> {
public:
    virtual Ticket set_max_bitrate(int kbps) = 0;   // RADIO > Max Bitrate (kestrel-air takes it)
    virtual Ticket set_max_exposure(int us) = 0;    // VIDEO > Max Exposure (a kestrel-air that says maxexp=1)
    virtual Ticket set_antiflicker(int hz) = 0;     // VIDEO > Anti-Flicker (one that says antiflicker=1)
    virtual Ticket set_strips(int n) = 0;           // VIDEO > Strips (one that says strips=N/M, M > 1)
    virtual Ticket set_early_strip_frac(int frac) = 0;  // VIDEO > Early Strip (one that says earlyfrac=1)
    virtual Ticket set_ring_cap(int ms) = 0;            // VIDEO > Ring Cap (one that says ringcap=1)
    virtual Ticket set_bitrate_share(int permille) = 0; // VIDEO > Bitrate Share (one that says bitrateshare=1)
    virtual Ticket set_binning_filter(int on) = 0;
    virtual Ticket set_codec_clock(int mhz) = 0;        // VIDEO > Codec Clock (one that says codecclock=1)      // VIDEO > Binning Filter (one that says binningfilter=1)
    virtual Ticket set_rdo_skip(int on) = 0;            // VIDEO > RDO Skip (one that says rdoskip=1)
    virtual Ticket set_strip_shape(int profile) = 0;    // VIDEO > Strip Shape (one that says stripshape=1)
    virtual Ticket set_loop_filter(int on) = 0;         // VIDEO > Loop Filter (one that says loopfilter=1)
    virtual Ticket set_hts_poke(int hts) = 0;           // TEMPORARY VIDEO > HTS Poke (one that says htspoke=1)
    virtual Ticket set_strip_geom(int profile) = 0;     // VIDEO > Strip Geom (one that says stripgeom=1)
    virtual Ticket set_search_prune(int profile) = 0;   // VIDEO > Search Prune (one that says searchprune=1)
    virtual Ticket set_strip_overlap(int profile) = 0;  // VIDEO > Strip Overlap (one that says stripoverlap=1)
    virtual Ticket set_chroma_qp(int profile) = 0;      // VIDEO > Chroma QP (one that says chromaqp=1)
    virtual Ticket set_queue_reorder(int profile) = 0;  // VIDEO > Queue Reorder (one that says qreorder=1)
    virtual Ticket set_predict_mcs(int profile) = 0;    // VIDEO > Predictive MCS (one that says predict=1)
    virtual Ticket set_byte_cap(int profile) = 0;       // VIDEO > Byte Cap (one that says bytecap=1)
    virtual Ticket set_decode_defer(int mode) = 0;      // VIDEO > Decode Defer (ground only)
    virtual Ticket set_e2e_ts(int mode) = 0;            // VIDEO > E2E Timestamps (ground only)
    virtual Ticket set_binned544(int on) = 0;           // VIDEO > Binned 544 (one that says binned544=1)
    virtual Ticket set_debug540(int packed) = 0;        // TEMPORARY VIDEO > 540 Debug rows (one that says debug540=1)
    virtual Ticket set_race_mode(int mode) = 0;         // VIDEO > Race Mode (one that says race=1)
};

}  // namespace air
