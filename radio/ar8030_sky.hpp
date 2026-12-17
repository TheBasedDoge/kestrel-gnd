#ifndef AR8030_SKY_H
#define AR8030_SKY_H

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

// The "sky" (air-unit / camera) control protocol.
//
// It rides inside the port-2 BB socket as a byte stream of FE A5 frames. The
// baseband knows nothing about them - they are payload written with
// bb_socket_write() and read back with bb_socket_read().
//
// Frame layout (verified against all 26 frames of a stock clean boot; the
// builder below reproduces every one of them byte-exactly):
//
//   FE A5 | hchk | seq | len16 | cmd | payload[] | 00 | crc32c[4]
//
//   hchk   = (seq + len16_lo + len16_hi) & 0xFF
//   len16  = little-endian u16, = (1 + payload_len) << 4.
//            The low nibble is a flag: 0 in commands, 8 in the air unit's
//            replies, so an ack is recognised by (len16 & 0xF) == 8.
//   00     = one pad byte the stock framer always appends
//   crc32c = CRC-32C (Castagnoli, poly 0x1EDC6F41 reflected), init 0,
//            xorout 0, taken over every preceding byte, stored little-endian.
//            Note init/xorout are 0, not the usual 0xFFFFFFFF.
//
// The air unit acknowledges each command with a frame carrying the same cmd
// byte, the ack flag, and a one-byte status (0 = accepted).
namespace sky {
struct PeriodStatus { bool temperature_valid; int temperature_c; bool low_power; };
// cmd 0x05, including the command byte, already validated to at least 34 bytes.
// fpvOS ground/reports.c uses signed degrees (127 = unavailable) and flags;
// stock uses unsigned degrees and the empirically calibrated standby field.
inline PeriodStatus period_status(const uint8_t* payload, bool fpvos) {
    return {!fpvos || payload[1] != 127,
            fpvos ? int(int8_t(payload[1])) : int(payload[1]),
            fpvos ? (payload[29] & 1) != 0 : ((unsigned(payload[29]) << 8) | payload[30]) >= 780};
}


// Wire command ids, recovered from ar_ldy_gnd's GUI command dispatcher.
enum Cmd : uint8_t {
    CMD_SET_SCENES        = 0x01,  // u32 scene index
    CMD_SET_EV            = 0x02,  // i32 EV x10 (-30..30 => -3.0..+3.0 EV)
    CMD_SET_SAT           = 0x03,  // u32 saturation
    CMD_SET_SHARPNESS     = 0x04,  // u32 sharpness
    CMD_SET_AWB           = 0x05,  // u32 colour temperature (0 = auto)
    CMD_SET_ANGLE         = 0x06,  // u32 - camera rotation, stock's "Rotate" row
    CMD_SET_IMAGE_RATIO   = 0x07,  // u32 aspect ratio index
    CMD_SET_CHN_RES       = 0x08,  // {u8 chn, u16 w, u16 h, u8 fps}  <- video mode
    CMD_SET_REC_LOOP      = 0x0B,  // u32 loop-record device
    CMD_FORMAT_SKY        = 0x0C,  // no payload
    CMD_SET_CHN_FOCUS     = 0x0E,  // {u8 chn, u8 enable}
    CMD_SET_BB_FREQ       = 0x21,  // {u8 hop_en, u8 slot, u32 freq_khz}  <- RF channel
    CMD_SET_WORK_CHAN_LIST= 0x29,  // u32 freq_khz[n]  - SG_MSG_ID_SET_WORK_CHAN_LIST
    CMD_RECORD_TRIG       = 0x0F,  // 5 bytes
    CMD_SET_CONFIG        = 0x10,  // full 49-byte config + TLV tail
    CMD_SKY_CFG_RESET     = 0x1E,  // u32
    CMD_SET_3DNR          = 0x1B,  // u32 0 off, 1 bin's, 2/3/4 low/mid/high (osd.cpp kDnrVals)
    // u32 boolean enable flag. ar_ldy_gnd has a handler for it
    // (GUI_CMD_SET_CAM_ANTI_FLICKER at 0x88e74) and the air unit ACKs it, but
    // stock's own Camera menu has no Anti-Flicker row at all - confirmed
    // against a photo of the stock UI (Scene/EV/Saturation/Sharpness/
    // Contrast/WB/Rotate/Ratio/3D DNR, nothing else). Not exposed in our menu
    // either, for the same reason: it is not a setting stock ever lets you
    // touch, so there is nothing to match it against.
    CMD_SET_ANTI_FLICKER  = 0x1F,
    CMD_SET_BB_PWR        = 0x22,  // u16 mW
    CMD_ENABLE_IDR        = 0x20,  // u8 1: send a keyframe (stock's "enable I-frames"; the handshake has it)
    CMD_SET_STANDBY       = 0x23,  // u8
    // Ask the air unit for its measured video delay. Stock's ground app polls
    // this rather than trying to reconcile clocks: the air computes the number
    // locally, where the capture and transmit timestamps share one clock
    // domain, so the constant offset that blocks a ground-side calculation
    // never arises. Dispatched by the air firmware's
    // sky handler tbh table at index 0x26 -> fpv_video_parser_delay_rsp(),
    // which scales the raw value by 8/10, 9/10 or 10/10 depending on the
    // pipeline mode before replying.
    CMD_GET_VIDEO_DELAY   = 0x26,  // u8 mode -> air replies with the delay
    CMD_SET_BB_BANDWIDTH  = 0x24,  // u8
    CMD_SET_VIDEO_STRATEGY= 0x25,  // u8
    CMD_SET_CONTRAST      = 0x27,  // u32 contrast
    CMD_KA_MAX_BITRATE    = 0x40,  // u32 kbps, 0 = none - kestrel-air only (stock logs and ignores it)
    CMD_KA_MAX_BW         = 0x41,  // u8 MHz, 20 or 40 (0 = none) - kestrel-air only
    CMD_KA_LOG_STREAM     = 0x42,  // u8 enable: stream the air log as
                                  // KA_MSG_LOG 0x60 chunks (base/air_log.hpp)
                                  // to the SD sidecar - kestrel-air that
                                  // says logstream=1 in its info. Sent
                                  // only with that capability and Debug
                                  // Info on; never to old/stock air.
    CMD_KA_MAX_EXP        = 0x43,  // u32 us, the auto exposure's longest exposure, 0 = none - kestrel-air
                                   // that says maxexp=1 in its info
    CMD_KA_STRIPS         = 0x44,  // u8: strips a picture is encoded in (1: whole) - kestrel-air that says
                                   // strips=N/M in its info
    CMD_KA_ANTIFLICKER    = 0x45,  // u8 Hz, the mains frequency its exposure avoids the flicker of: 50 or 60,
                                  // 0 = off - kestrel-air that says antiflicker=1 in its info
    CMD_KA_EARLY_STRIP_FRAC = 0x46, // u32 per mille: how far into each strip the encoder starts on it
                                  // (0: off, else 550..850) - kestrel-air that says earlyfrac=1
                                  // in its info; a change recreates the encoder channel
    // 0x47 genlock, 0x48 tdd-phase: deleted run96, wire codes reserved.
    CMD_KA_RING_CAP       = 0x49,  // u32 ms: the age cap on the air unit's packet ring (0: off,
                                  // else 8 or 4) - kestrel-air that says ringcap=1 in its info;
                                  // live, no channel recreate. 0x49 is the next free command
                                  // (0x40..0x48 are taken).
    CMD_KA_LINK_PROFILE   = 0x4a,  // u8: RADIO > Link Profile (0 low latency, 1 balanced,
                                  // 2 quality) for the air unit's radio, whose profiles
                                  // differ only in the resend cap - kestrel-air that says
                                  // retxcap=1 in its info. 0x4a is the next free command
                                  // (0x40..0x49 are taken).
    // 0x4b cam-lock: deleted run96 ground, wire code reserved.
    CMD_KA_LINK_FALLBACK = 0x4c,  // u8 rung 0/1/2, 0xff off: Link Fallback's ladder
                                  // (radio/link_fallback.hpp) - kestrel-air that says
                                  // linkfallback=1 (or legacy race=1) in its info.
                                  // Fire-and-forget, refreshed
                                  // at 1 Hz; the air unit lets go on silence/link
                                  // loss. 0x4c is the next free command
                                  // (0x40..0x4b are taken).
    CMD_KA_BINNING_FILTER = 0x4d,  // u8 on (1) or off (0): the ISP binning_filter
                                  // gate (ISP 0x3c40 bit 0) - kestrel-air that
                                  // says binningfilter=1 in its info; live, no
                                  // channel recreate. 0x4d is the next free
                                  // command (0x40..0x4c are taken).
    CMD_KA_CODEC_CLOCK    = 0x52,  // u16 LE MHz (0 bootloader rate, else
                                  // 300/400/500/600): Wave521C codec
                                  // clock - kestrel-air that says
                                  // codecclock=1 in its info; live.
                                  // 0x52 is the next free command
                                  // (0x40..0x51 are taken).
    CMD_KA_BINNED544      = 0x4e,  // u8 on (1) or off (0): the bench binned
                                  // 960x544 variant at the next 540p
                                  // selection - kestrel-air that says
                                  // binned544=1 in its info. 0x4e is the
                                  // next free command (0x40..0x4d taken).
    CMD_KA_BITRATE_SHARE  = 0x53,  // u32 permille: VIDEO > Bitrate Share
                                  // A/B (0 CURRENT = today exactly,
                                  // else flat 500/420/360 capped at
                                  // today's share) - kestrel-air that
                                  // says bitrateshare=1 in its info;
                                  // live. 0x53 is the next free command
                                  // (0x40..0x52 are taken; 0x50/0x51
                                  // are the air's INFO/FRAME messages).
    CMD_KA_RDO_SKIP       = 0x54,  // u8 on (1) or off (0): VIDEO > RDO Skip,
                                  // the Wave5 sequence-init rdo_skip bit
                                  // (fpvOS 0050) - kestrel-air that says
                                  // rdoskip=1 in its info; a change
                                  // recreates its encoder channel. OFF
                                  // is the vendor value, today's
                                  // behaviour. 0x54 is the next free
                                  // command (0x40..0x53 are taken;
                                  // 0x50/0x51 are INFO/FRAME).
    CMD_KA_STRIP_SHAPE    = 0x55,  // u8 profile: VIDEO > Strip Shape
                                  // (0 CURRENT row-proportional, the
                                  // default; 1 MILD, 2 STRONG, bits
                                  // top to bottom at 4 strips) -
                                  // kestrel-air that says stripshape=1
                                  // in its info; live. 0x55 is the next
                                  // free command after RDO Skip's 0x54.
    CMD_KA_LOOP_FILTER    = 0x56,  // u8 on (1) or off (0): VIDEO > Loop
                                  // Filter, the Wave5 HEVC deblocking
                                  // loop filter - kestrel-air that
                                  // says loopfilter=1 in its info; a
                                  // change recreates its encoder
                                  // channel. ON is today exactly
                                  // (control untouched, SAO already
                                  // off either way). 0x56 is the next
                                  // free command after Strip Shape's
                                  // 0x55.
    CMD_KA_HTS_POKE       = 0x57,  // TEMPORARY: u16 LE HTS (2240 normal
                                  // .. 1960 by 40): VIDEO > HTS Poke,
                                  // the SC231AI line-blanking bench
                                  // poke - kestrel-air that says
                                  // htspoke=1 (sc231ai only).
                                  // Session-only, never saved or
                                  // resent. 0x57 is the next free
                                  // command after Loop Filter's 0x56.
                                  // Remove with the stage-2 driver
                                  // setting.
    CMD_KA_STRIP_GEOM     = 0x58,  // u8 profile: VIDEO > Strip
                                  // Geom, the strip CTU-row split
                                  // at 1080p 4 strips (0 CURRENT
                                  // 5/4/4/4 today, 1 FRONT1
                                  // 4/4/4/5, 2 FRONT2 3/4/5/5) -
                                  // kestrel-air that says
                                  // stripgeom=1 in its info; a
                                  // change recreates its encoder
                                  // channel. 0x58 is the next free
                                  // command after HTS Poke's 0x57.
    CMD_KA_SEARCH_PRUNE   = 0x59,  // u8 profile: VIDEO > Search
                                  // Prune stage 1 (0 CURRENT
                                  // vendor, 1 MERGE1, 2 TMVP0, 3
                                  // BOTH) - kestrel-air that says
                                  // searchprune=1 in its info; a
                                  // change recreates its encoder
                                  // channel. 0x59 is the next free
                                  // command after Strip Geom's
                                  // 0x58.
    CMD_KA_STRIP_OVERLAP  = 0x5a,  // u8 profile: VIDEO > Strip
                                  // Overlap (0: 16 rows past each
                                  // strip join, today; 1: 8; 2: 0,
                                  // no overlap) -
                                  // kestrel-air that says
                                  // stripoverlap=1 in its info; a
                                  // change recreates its encoder
                                  // channel. 0x5a is the next free
                                  // command after Search Prune's
                                  // 0x59.
    CMD_KA_CHROMA_QP      = 0x5b,  // u8 profile: VIDEO > Chroma QP
                                  // (0 CURRENT untouched, 1 +6,
                                  // 2 +12 PPS cb/cr offsets) -
                                  // kestrel-air that says
                                  // chromaqp=1 in its info; a
                                  // change recreates its encoder
                                  // channel. 0x5b is the next free
                                  // command after Strip Overlap's
                                  // 0x5a.
    CMD_KA_QUEUE_REORDER  = 0x5c,  // u8 profile: VIDEO > Queue
                                  // Reorder (0 OFF today, 1
                                  // SHADOW log-only snapshots,
                                  // FIFO untouched) -
                                  // kestrel-air that says
                                  // qreorder=1 in its info.
                                  // 0x5c is the next free
                                  // command after Chroma QP's
                                  // 0x5b.
    CMD_KA_PREDICT        = 0x5d,  // u8 profile: VIDEO >
                                  // Predictive MCS (0 OFF, 1
                                  // SHADOW; the predictor runs
                                  // here, the air only records
                                  // it for log context) -
                                  // kestrel-air that says
                                  // predict=1 in its info.
                                  // 0x5d is the next free
                                  // command after Queue
                                  // Reorder's 0x5c.
    CMD_KA_BYTE_CAP       = 0x5e,  // u8 profile: VIDEO > Byte
                                  // Cap (0 OFF today, 1 SOFT,
                                  // 2 HARD; both actuate the
                                  // queue-aware per-picture cap) -
                                  // kestrel-air that says
                                  // bytecap=1 in its info.
                                  // 0x5e is the next free command
                                  // after Predictive MCS's 0x5d.
    CMD_KA_DEBUG540       = 0x4f,  // TEMPORARY: u8 variant, u8 pokes (ratio
                                  // bits 0-1, enable 2-3, out-geom 4-5) -
                                  // kestrel-air that says debug540=1.
                                  // 0x4f is the next free command
                                  // (0x40..0x4e taken). Remove with the
                                  // debug menu.
    // Applied-state echo (run114, shadow): u8 0/1 enable for the
    // strip-0 extras echo TLV (radio/echo_shadow.hpp) -
    // kestrel-air that says echo=1 in its info. Sent only with
    // that capability and Debug Info on; never to incapable air.
    // 0x5f is the next free command (0x40..0x5e taken).
    KA_CMD_ECHO           = 0x5f,
};

// Slice-extras TLV ids (the extras after the 42-byte packet
// header). Cross-check vs kestrel_air.h on the air side: these
// values and the echo TLV layout in radio/echo_shadow.hpp must
// match the air's exactly, neither side may drift alone.
inline constexpr uint8_t kExtrasXorTlvId = 0x02;   // 06 02 <XOR32>
inline constexpr uint8_t kExtrasXorTlvLen = 6;
inline constexpr uint8_t kExtrasEchoTlvId = 0x03;  // 08 03 seq cmd hash16 state16
inline constexpr uint8_t kExtrasEchoTlvLen = 8;

// The FPV-channel (ch0) video modes this camera accepts, taken from the mode
// list in the stock GlassesUI binary rather than guessed. ch1 (the air unit's
// own recording channel) offers a different set - 1080P100, 2.7KP30, 4KP30,
// 4KP60 - which we do not expose here because ch1 is not what we decode.
struct VideoMode {
    const char* name;
    uint16_t    w;
    uint16_t    h;
    uint8_t     fps;
    uint16_t    need = 0;   // kestrel-air feature bits the mode takes (0: any air unit); 0x100 and
                            // up are said in its info, not its header (Ar8030Link::kAirFeat864p144)
    bool        listed_only = false;  // offered only where its info lists it (modes=): no feature
                                      // bit gives it, and an air unit that lists none (stock, the
                                      // Lites) is never offered or asked for it
};
extern const VideoMode kFpvModes[];
extern const int       kFpvModeCount;

// Index of the mode stock boots into (1080p100, sent as 120), used as the menu
// default.
int default_fpv_mode_index();

// The modes of the list an air unit says it runs, bit i for kFpvModes[i]:
// kestrel-air's info's modes=, "WxH@fps" comma-separated as SET_CHN_RES asks
// for them (anything after the rate is skipped). One the list has not is left
// out.
uint32_t modes_of(const std::string& list);
// What to ask an air unit that runs these modes for, in place of one of this
// size it does not run: the fastest it runs of the size (the P1 Air: 720p90
// for 720p100, 1080p60 for 1080p100), else the default where it runs it, else
// the last of the list it runs (the largest, at its fastest). -1 where it runs
// none.
int fallback_mode_index(uint32_t modes, unsigned w, unsigned h);

// The subset of the SET_CONFIG (cmd 0x10) body we understand and want to
// control. Offsets were recovered from the serialiser in ar_ldy_gnd, not
// guessed.
//
// The stock capture is still used as the template for the whole 59-byte body so
// every byte we have NOT identified keeps its stock value; only these fields are
// overwritten, plus the timestamp.
struct SkyConfig {
    uint16_t ch0_w = 1920, ch0_h = 1080;  uint8_t ch0_fps = 120;   // the FPV stream
    uint16_t ch1_w = 1920, ch1_h = 1080;  uint8_t ch1_fps = 60;    // air-unit recording
    int8_t   ev_x10        = 0;
    uint8_t  scenes        = 0;
    uint8_t  saturation    = 0;
    uint8_t  sharpness     = 0;
    uint16_t awb_cct       = 0;
    uint8_t  angle         = 0;
    uint8_t  image_ratio   = 1;
    uint8_t  focus_en      = 0;
    uint8_t  anti_flicker  = 0;
    uint8_t  video_strategy= 0;
    uint8_t  contrast      = 0;   // 0-15: the body packs it into a nibble
    // 3D DNR, body[35]. Levels, not a flag: the stock goggle stores
    // Off/Low/Mid/High as 1/2/3/4 and writes 0 only when it has never been
    // set (which its UI renders as Off) - though the air unit takes 1 as its
    // tuning bin's own, not off (osd.cpp kDnrVals). Proved on hardware -
    // switching stock to High moved exactly this byte 0 -> 4 in the air
    // unit's cmd 0x03 report.
    uint8_t  dnr_3d        = 0;
};

// Overwrite the known fields of a 59-byte SET_CONFIG body in place, and stamp it
// with the current time (stock sends a live gettimeofday here, so replaying a
// captured frame also replays a stale clock). Returns false if len is wrong.
bool patch_config_payload(uint8_t *payload, size_t len, const SkyConfig &cfg);

// Read the known fields back out of a 59-byte body (used to seed defaults from
// the stock capture).
bool read_config_payload(const uint8_t *payload, size_t len, SkyConfig *out);

// Frame builder / parser. Owns the outgoing sequence counter, which the air
// unit tracks: it starts at 1 and must increase monotonically per frame.
class Proto {
    public:
        // Wrap cmd+payload into a complete FE A5 frame, consuming one seq.
        std::vector<uint8_t> build(uint8_t cmd, const uint8_t* payload, size_t len);
        std::vector<uint8_t> build(uint8_t cmd) { return build(cmd, nullptr, 0); }

        // Convenience wrappers for the fixed-width setters.
        std::vector<uint8_t> build_u8 (uint8_t cmd, uint8_t v)  { return build(cmd, &v, 1); }
        std::vector<uint8_t> build_u32(uint8_t cmd, uint32_t v);

        // Video mode. chn 0 is the low-latency FPV stream that reaches us over
        // the port-3 socket; chn 1 is the air unit's own recording channel.
        // Stock boots at ch0 = 1920x1080@120, ch1 = 1920x1080@60.
        std::vector<uint8_t> set_chn_res(uint8_t chn, uint16_t w, uint16_t h, uint8_t fps);

        // RF channel. This is how stock moves the AIR unit: the ground side's
        // BB_SET_CHAN only retunes the ground, and stock issues no remote
        // ioctl at all. Note it carries the
        // frequency in kHz, not a channel index, so the two ends do not have to
        // agree on the ordering of their channel tables.
        std::vector<uint8_t> set_bb_freq(bool hop_en, uint8_t slot, uint32_t freq_khz);

        // The channel list the air unit is allowed to use, as raw kHz values.
        // ar_ldy_gnd:0x89318 logs this as SG_MSG_ID_SET_WORK_CHAN_LIST and
        // sends count*4 bytes. Distinct from the ground-side
        // BB_SET_WORK_CHAN_LIST ioctl, which carries channel *indices*.
        std::vector<uint8_t> set_work_chan_list(const uint32_t *freq_khz, size_t n);

        uint8_t seq() const { return seq_; }
        void set_seq(uint8_t s) { seq_ = s; }

        // Validate a received frame and pull out cmd/status. Returns false if
        // the frame is truncated, mis-sized or fails CRC.
        static bool parse(const uint8_t* buf, size_t len,
                          uint8_t* cmd, bool* is_ack, uint8_t* status);

        static uint32_t crc32c(const uint8_t* d, size_t n);

        // The air unit's status report (inbound cmd 0x03) is a 49-byte config
        // body followed by a TLV tail: {u8 len, u8 tag, u8 value[len-2]}, where
        // len counts itself and the tag. Stock's GlassesUI parses it the same
        // way, skipping 50 bytes (cmd + body) before walking the tags
        // (GlassesUI:0x869ec). Returns the first byte of the tag's value, or -1.
        static int find_tlv(const uint8_t* payload, size_t len, uint8_t tag);

        // TLV tags carried in cmd 0x03, named from stock's RSV_SKY_CAM_CFG log
        // line ("sky_prj_name=%d, sensor_type=%d, standby_mode=%d, ...").
        enum SkyTlv : uint8_t {
            TLV_SKY_PRJ_NAME  = 0x11,
            TLV_STANDBY_MODE  = 0x12,  // 1 = low-power/standby, 0 = normal
            TLV_SENSOR_TYPE   = 0x13,
            TLV_SKY_RF_HWVER  = 0x14,
        };
        static const size_t kStatusTlvOffset = 50;  // cmd byte + 49-byte body

    private:
        uint8_t seq_ = 1;
};

}  // namespace sky

#endif
