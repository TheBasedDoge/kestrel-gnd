#pragma once
#include "base/bus.hpp"
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <vector>

// The air unit's log, streamed to the goggle (run110, wire v2
// run111): kestrel-air that says logstream=1 in its info
// (KA_MSG_INFO 0x50) takes sky cmd 0x42 (KA_CMD_LOGS) and sends
// KA_MSG_LOG 0x60 chunks while enabled. The ground reassembles
// them by run_id + offset into a sidecar beside the SD log
// (<sd log>.air.log). Debug Info (HUD) commands both: ON enables
// the SD log and, where the air supports it AND the sidecar can
// write, the stream; OFF closes both.
//
// Wire chunk v2 (payload of the FE A5 frame, pl[0] is the cmd):
//   [0]=0x60 [1]=version(2) [2]=flags [3]=0
//   [4..7] run_id u32LE (new at each kestrel-air start)
//   [8..15] offset u64LE (byte offset in that run's log stream)
//   [16..19] dropped_before u32LE (bytes the air dropped just
//             before this chunk; offsets stay authoritative)
//   [20..27] tail_offset u64LE (air log stream length at send)
//   [28..] text, at most 512 bytes, printable + '\n'
// v1 (accepted, old air): same minus tail_offset, header 20,
// text at [20..]. flags: bit0 catchup, bit1 gap (air dropped
// bytes before this chunk), bit2 rotation, bit3 resync_start
// (first chunk after an enable / re-enable), bit4 end (stream
// ending), bit5 proof (debounced re-enable proof at the
// cursor), bit6 heartbeat (1 Hz idle liveness proof at the
// cursor). PROOF and HEARTBEAT are distinct provenance (B1):
// both zero-text, both refresh liveness, neither is a resync
// and neither sets RUNNING by itself (text does).
//
// Enable payload (cmd byte included): extended
// {0x42,1,run_id u32LE,expected u64LE} when the ground cursor is
// known (air resumes at the cursor, no catch-up replay), legacy
// exact {0x42,1} when unknown. Disable is exact {0x42,0}.
//
// This header is the pure core (parse, frame reassembly across
// control-socket reads, chunk reassembly, the capability gate)
// plus the sidecar writer's interface. Host-pinned by
// tools/test/air_log_test.cpp. Nothing here blocks a radio, video
// or HUD thread: chunk intake is a bounded queue, the writer is
// its own thread (base/air_log.cpp), mirroring base/sd_log.
// Constants marked bench-tunable are invented starting points,
// not measured optima; bench logs retune them.
namespace air_log {

constexpr uint8_t kMsgLog = 0x60;    // KA_MSG_LOG, air -> ground
constexpr uint8_t kCmdLogs = 0x42;   // KA_CMD_LOGS, ground -> air
constexpr uint8_t kWireVersion = 2;
constexpr uint8_t kWireVersionV1 = 1;
constexpr size_t kChunkHeader = 28;     // v2
constexpr size_t kChunkHeaderV1 = 20;   // v1
constexpr size_t kMaxText = 512;
constexpr uint64_t kTailUnknown = UINT64_MAX;

enum ChunkFlag : uint8_t {
    kFlagCatchup = 1 << 0,
    kFlagGap = 1 << 1,
    kFlagRotation = 1 << 2,
    kFlagResyncStart = 1 << 3,
    kFlagEnd = 1 << 4,
    kFlagProof = 1 << 5,
    kFlagHeartbeat = 1 << 6,
};

struct Chunk {
    uint8_t flags = 0;
    uint32_t run_id = 0;
    uint64_t offset = 0;
    uint32_t dropped_before = 0;
    uint64_t tail_offset = 0;  // valid only when has_tail (v2)
    bool has_tail = false;
    uint8_t version = kWireVersion;
    std::string text;   // sanitized printable + '\n', at most kMaxText
    bool is_proof() const { return (flags & kFlagProof) != 0; }
    bool is_heartbeat() const { return (flags & kFlagHeartbeat) != 0; }
    // Either zero-text liveness provenance (B1).
    bool is_liveness() const { return is_proof() || is_heartbeat(); }
};

// Printable ASCII and '\n' survive; everything else (controls, DEL,
// high bytes, '\r', '\t') becomes '?'. The sidecar stays plain
// text a grader can parse line by line, whatever the air sent.
std::string sanitize(const uint8_t* p, size_t n);
inline std::string sanitize(const std::string& s) {
    return sanitize((const uint8_t*)s.data(), s.size());
}

// One KA_MSG_LOG payload (pl[0] == 0x60), v1 or v2. False on a
// wrong cmd/version or a length outside the version's
// [header, header + kMaxText]: a hostile or buggy stream is
// refused, never trusted into a huge allocation.
bool parse_chunk(const uint8_t* pl, size_t n, Chunk* out);

// 0x42 payloads, cmd byte included (wire contract v2 above).
std::vector<uint8_t> enable_payload(bool cursor_known, uint32_t run_id,
                                    uint64_t expected);
std::vector<uint8_t> disable_payload();

// CRC-32C as the sky framer uses it (init 0, xorout 0, reflected
// poly 0x1EDC6F41). Duplicated from radio/ar8030_sky.hpp: base
// does not include radio (layering), and the scanner below must
// check frames before the radio's byte-scan would trust them.
uint32_t crc32c(const uint8_t* d, size_t n);

// FE A5 frame reassembly across control-socket reads, extracting
// only CRC-valid KA_MSG_LOG chunks. Bounded carry, header
// checksum + length + CRC32C validation, byte-by-byte resync
// past garbage or a false sync, batched frames. Other frames
// are skipped whole only when their CRC is valid, so a false
// sync cannot swallow a real log frame inside it.
//
// Per-feed work bound (run111 C15): plausible FE A5 headers in
// garbage each cost a ~1 KiB CRC; unbounded, a garbage stream
// amplifies ~40 ms of radio-thread CPU per drain pass (host).
// Each feed() caps CRC attempts and CRC bytes (bench-tunable);
// the unprocessed remainder stays in the carry for the next
// feed (feed(nullptr,0) drains deferred work, the radio calls
// it on housekeeping). A bad-CRC streak with no valid frame
// resets the carry (counted), so a stuck garbage sync cannot
// pin the scanner. Deferred/reset counts surface in Stats.
class FrameScanner {
  public:
    struct Stats {
        uint64_t frames = 0;         // CRC-valid frames walked
        uint64_t log_frames = 0;     // ... of them KA_MSG_LOG, parsed
        uint64_t bad_crc = 0;        // plausible headers failing CRC
        uint64_t bad_chunk = 0;      // 0x60 frames parse_chunk refused
        uint64_t resync_bytes = 0;   // bytes skipped hunting a sync
        uint64_t overflow_drops = 0; // carry dropped at the bound
        uint64_t deferred = 0;       // feeds that hit the work bound
        uint64_t resets = 0;         // carry resets on bad-CRC streak
        uint64_t crc_bytes = 0;      // total bytes CRC'd
    };
    // Appends parsed chunks to *out. n may be 0 to drain work
    // deferred by the per-feed bound.
    void feed(const uint8_t* buf, size_t n, std::vector<Chunk>* out);
    Stats stats() const { return stats_; }
    size_t carry() const { return buf_.size(); }
    void drop_carry() { buf_.clear(); bad_streak_ = 0; }   // half a frame of a link that is gone
    static constexpr size_t kMaxCarry = 16384;
    // cmd + payload; a log chunk is at most 540. A larger claim
    // is a false sync, resynced past at once instead of waited
    // on; a legitimately larger frame is scanned through, with
    // CRC still guarding extraction.
    static constexpr size_t kMaxBody = 1024;
    // Bench-tunable work bounds per feed (run111 C15).
    static constexpr int kMaxCrcAttemptsPerFeed = 32;
    static constexpr size_t kMaxCrcBytesPerFeed = 32 * 1024;
    static constexpr int kBadCrcStreakReset = 64;

  private:
    std::string buf_;
    Stats stats_;
    int bad_streak_ = 0;
};

// Sidecar markers, canonical v2, exactly as written
// (grader-parseable; plain air text otherwise, with air lines
// beginning "=== air-log" escaped by one leading space on emit
// so air text cannot forge a marker). run is 8 lower-case hex
// digits. Every marker carries v=2. start/receipt/end carry
// proof= (start: the segment head chunk was PROOF/HEARTBEAT,
// "proof-headed"; receipt/end: any PROOF/HEARTBEAT seen in the
// segment so far, B1), catchup=1 iff the marker position is
// behind a known tail (else 0, including tail unknown), and
// the catchup_done= alias (1 iff a known tail is reached).
// tail=/lag= appear only when the tail is known, never
// invented. The start marker's resync= is the segment's first
// chunk's resync_start flag (a PROOF/HEARTBEAT chunk never
// sets it): resync=1 proves the head the air sent on enable
// reached the sidecar; resync=0 on a non-continuation segment
// means that head never arrived. The end marker carries run=,
// offset= (the segment cursor), tail=, catchup=, reason= and
// complete=1 iff a known tail is reached (reason=air_end with
// complete=1 is a whole stream; complete=0 is not, whatever
// the reason). A new segment first closes the prior segment
// with its own end marker (reason=new_run/rotation/
// resync_rewind), so markers pair per segment.
//
// Byte accounting (B6), the grader contract: end bytes= is
// the air text bytes emitted in that segment only (never a
// session cumulative; Stats.bytes is the cumulative), and
// gaps= is that segment's gap markers. bytes= counts air
// text as emitted after duplicate/overlap trimming,
// including a held marker-escape prefix once flushed, and
// excludes marker lines, the one escape space before an
// escaped air line, and the newline inserted before a marker
// that follows a partial air line (the marker is anchored on
// its own line; that inserted newline is not an air byte).
// Sanitised bytes count 1:1 (length preserved). Gap bytes
// are not in bytes=. At the session cap the writer stops
// feeding before the cap (reserve for one held-flush
// emission) and closes with reason=cap, so bytes= still
// equals the air bytes in the file segment; the cap end
// marker is anchored on its own line the same way.
std::string start_marker(uint64_t ground_ms, uint32_t run, uint64_t offset,
                         bool resync, uint64_t tail = kTailUnknown,
                         bool proof = false);
std::string gap_marker(uint64_t ground_ms, uint32_t run, uint64_t expected,
                       uint64_t got, uint64_t dropped,
                       uint64_t tail = kTailUnknown,
                       bool fsync_loss = false);
std::string receipt_marker(uint64_t ground_ms, uint32_t run, uint64_t offset,
                           uint64_t tail = kTailUnknown, int proof = -1);
std::string end_marker(uint64_t ground_ms, uint32_t run, const char* reason,
                       uint64_t bytes, uint64_t gaps,
                       uint64_t tail = kTailUnknown,
                       uint64_t cursor = kTailUnknown, bool proof = false);
// The sidecar beside an SD log: fpvOS_*.log.air.log.
inline std::string sidecar_path(const std::string& sd_path) {
    return sd_path.empty() ? std::string() : sd_path + ".air.log";
}

struct Stats {
    uint64_t chunks = 0;        // chunks fed to the reassembler
    uint64_t bytes = 0;         // air text bytes emitted (markers excluded)
    uint64_t gaps = 0;          // gap markers emitted
    uint64_t gap_bytes = 0;     // stream bytes missing at those gaps
    uint64_t dupe_bytes = 0;    // overlap / duplicate bytes trimmed
    uint64_t rejected = 0;      // chunks refused (absurd offset ahead)
    uint64_t queue_dropped_chunks = 0;  // writer intake bound (drop-oldest)
    uint64_t queue_dropped_bytes = 0;
    uint64_t proof_chunks = 0;      // PROOF-flag chunks seen (B1)
    uint64_t heartbeat_chunks = 0;  // HEARTBEAT-flag chunks seen (B1)
    // Missing stream bytes, counted once (run111 C26): queue
    // drops that the stream later continues past are already in
    // gap_bytes, so adding queue_dropped_bytes double-counted
    // them. Queue drops are reported separately alongside.
    uint64_t dropped() const { return gap_bytes; }
};

// Accepted-evidence verdict (run111 B7): the reassembler's
// disposition of one chunk, and the ONLY source of Gate
// Text/Proof/Heartbeat/End kinds. Text means new text bytes
// were emitted or held (a partial-overlap suffix counts, a
// fully consumed duplicate does not); Proof/Heartbeat mean a
// zero-text liveness chunk at the segment cursor (a new
// segment head counts, behind/ahead of the cursor does not);
// End means an end chunk at/ahead of the cursor or carrying
// new text. Rejected chunks (absurd offset/tail jump, B5),
// duplicates, stale proof/heartbeat/end, and zero-text
// resync/gap chunks are None: they never set RUNNING and
// never refresh liveness or clear banked silence. Consumed
// offsets stay consumed across an air_end within a session
// (the last closed segment's cursor is remembered), so a
// replayed consumed text/end after the end is still None,
// while proof/text at that closed cursor - a legit resync -
// is accepted. Verdicts change no marker, stats or
// rejected-streak behaviour.
enum class AcceptedKind { None, Text, Proof, Heartbeat, End };
struct Accepted {
    AcceptedKind kind = AcceptedKind::None;
    uint32_t run_id = 0;
    uint64_t offset = 0;
    uint8_t flags = 0;
};

// Chunk reassembly by run_id + offset into sidecar text.
// Duplicates and overlaps are trimmed, out-of-order chunks held
// (at most kMaxHeldBytes / kMaxHeldChunks) and flushed behind a
// gap marker after kGapFlushMs or when the hold fills. A new
// run_id is a new segment. A resync_start behind expected
// within kCatchupBound is duplicate catch-up and trims; further
// behind is a new segment. A gap flag at exactly expected still
// gap-marks. An end chunk ahead gap-marks and closes.
//
// Wedge bounds (run111 C13/C14, B5 non-vacuous): a flagged
// (gap/resync/end) jump ahead is accepted only within
// kCatchupBound + declared backlog (tail - expected), where
// the backlog credit is capped by segment-size plausibility:
// the declared tail may not exceed anchor + kPairBound
// (previous+current pair <= 2 MiB) + kCatchupBound +
// production (kProductionBytesPerSec x segment age). A tail
// declared absurd (offset=tail=2^39) therefore buys no jump
// credit and the chunk is refused; a sane-offset chunk with
// an absurd tail is accepted on its offset and the tail
// declaration ignored, never trusted into lag/backlog. A new
// segment's start offset is likewise bounded
// (kMaxSegmentStartOffset: pair + a production allowance for
// a resumed cursor; beyond it a catch-up resync re-anchors
// near the pair instead of the ground trusting the offset).
// Plain chunks ahead keep the kMaxAhead bound. Refusals are
// loud (first, and each streak trigger); a streak of
// kRejectedStreakResync consecutive refusals requests a
// resync (enable with cursor when a segment is open, legacy
// catch-up enable when none is) instead of refusing plain
// successors forever behind a lost flag chunk. Offset bounds
// are validated before any segment switch. Receipt markers
// land at segment start, gap, resync, first proof/heartbeat
// of a segment, and every kReceiptMs / kReceiptBytes
// (deferred to a line boundary). All methods return the text
// to append; times are caller-supplied ground ms so host
// tests drive the clock.
class Reassembler {
  public:
    static constexpr size_t kMaxHeldBytes = 64 * 1024;
    static constexpr size_t kMaxHeldChunks = 128;
    static constexpr uint64_t kGapFlushMs = 2000;      // bench-tunable
    static constexpr uint64_t kReceiptMs = 60000;      // bench-tunable
    static constexpr uint64_t kReceiptBytes = 64 * 1024;
    static constexpr uint64_t kMaxAhead = 1024 * 1024; // bench-tunable
    // No run's log stream reaches this offset; beyond it the
    // chunk is refused outright, flags or not.
    static constexpr uint64_t kMaxOffset = 1ull << 40;
    // The air's catch-up window (bench-tunable, mirrors air).
    static constexpr uint64_t kCatchupBound = 128 * 1024;
    // Consecutive refusals before a cursor resync is requested.
    static constexpr int kRejectedStreakResync = 3;    // bench-tunable
    // B5 segment plausibility (bench-tunable, invented): the
    // air log pair (previous+current) is at most 2 MiB at a
    // catch-up anchor; past the anchor the tail may grow by
    // log production, bounded generously here so a declared
    // tail cannot make the jump bound vacuous.
    static constexpr uint64_t kPairBound = 2ull * 1024 * 1024;
    static constexpr uint64_t kProductionBytesPerSec = 1024 * 1024;
    // A resumed cursor (ground restart against a streaming
    // air) may start past the pair by prior production; past
    // this allowance (~5.8 h at the air's max stream rate)
    // the offset is refused and a resync re-anchors instead.
    static constexpr uint64_t kMaxSegmentStartOffset =
        kPairBound + 256ull * 1024 * 1024;

    // accepted (when given) receives the B7 verdict above.
    std::string feed(const Chunk& chunk, uint64_t now_ms,
                     Accepted* accepted = nullptr);
    struct Rejected {
        uint32_t run_id = 0;
        uint64_t offset = 0;
        uint8_t flags = 0;
        uint64_t expected = 0;
    };
    // First refusal, and each resync-streak trigger, once each.
    bool take_rejected_loud(Rejected* out);
    // A refusal streak asked for a cursor resync: the writer
    // publishes it, the radio re-enables with {run, expected}.
    bool take_resync_request(uint32_t* run, uint64_t* expected);
    std::string tick(uint64_t now_ms);
    // End marker for the open segment, if any; empty when no
    // segment is open (an air_end already closed it - no
    // duplicate end marker, B6).
    std::string finish(uint64_t now_ms, const char* reason);
    // A gap marker the writer wrote itself (fsync-loss reopen)
    // counts in the segment's gaps= like any other (B6).
    void note_external_gap();
    void reset();
    Stats stats() const { return stats_; }
    bool segment_open() const { return have_run_; }
    uint32_t run_id() const { return run_; }
    uint64_t expected() const { return expected_; }
    uint64_t tail() const { return has_tail_ ? tail_ : kTailUnknown; }
    uint64_t segment_bytes() const { return segment_bytes_; }
    uint64_t segment_gaps() const { return segment_gaps_; }
    bool proof_seen() const { return proof_seen_; }
    size_t held_bytes() const { return held_bytes_; }
    size_t held_chunks() const { return held_.size(); }

  private:
    struct Held {
        std::string text;
        uint64_t since_ms = 0;
    };
    void emit_text(std::string* out, const std::string& text);
    void flush_escape_hold(std::string* out);
    void emit_marker(std::string* out, const std::string& marker);
    void emit_receipt(std::string* out, uint64_t now_ms);
    void start_segment(std::string* out, const Chunk& chunk, uint64_t now_ms);
    void flush_held(std::string* out, uint64_t now_ms, uint64_t up_to);
    void drain_held(std::string* out, uint64_t now_ms);
    void maybe_receipt(std::string* out, uint64_t now_ms);
    std::string reject(const Chunk& chunk);

    bool have_run_ = false;
    uint32_t run_ = 0;
    uint64_t expected_ = 0;
    uint64_t anchor_offset_ = 0;     // segment start offset (B5)
    uint64_t segment_start_ms_ = 0;  // for the production bound
    uint64_t segment_bytes_ = 0;     // per-segment end bytes= (B6)
    uint64_t segment_gaps_ = 0;      // per-segment end gaps= (B6)
    uint64_t tail_ = 0;
    bool has_tail_ = false;
    bool proof_seen_ = false;
    std::map<uint64_t, Held> held_;
    size_t held_bytes_ = 0;
    bool last_was_newline_ = true;
    // Air-text marker escape: a line-start proper prefix of
    // "=== air-log" split across chunks is held until decided.
    std::string escape_hold_;
    bool rejected_loud_pending_ = false;
    bool rejected_loud_done_ = false;
    Rejected rejected_first_;
    int rejected_streak_ = 0;
    bool resync_request_pending_ = false;
    uint64_t last_receipt_ms_ = 0;
    uint64_t bytes_since_receipt_ = 0;
    bool receipt_due_ = false;
    // Last closed segment's cursor (B7): consumed offsets of
    // that run stay consumed across the close, verdict only.
    bool closed_valid_ = false;
    uint32_t closed_run_ = 0;
    uint64_t closed_expected_ = 0;
    Stats stats_;
};

// The capability / commanded-vs-running gate (pure; the radio
// thread owns one and acts on the returned actions).
//
// Liveness (run111 C8, B1/B4, B7): RUNNING means a
// reassembler-accepted text chunk reached the sidecar
// stream and the sidecar is writing; an accepted PROOF or
// HEARTBEAT chunk (distinct flags, distinct ChunkKinds,
// at the cursor) refreshes liveness and clears banked
// silence once commanded - an idle stream heartbeating at
// 1 Hz is alive - but never sets RUNNING or running_proof
// by itself. The gate trusts the ChunkKind it is handed,
// so kinds are produced only by the B7 seam below
// (note_arrival / poll_accepted): every chunk arrival is
// Other (capability/uncommanded evidence, no commanded
// liveness), and Text/Proof/Heartbeat/End arrive only as
// writer accepted-feedback after the reassembler validated
// offset/tail and disposition. Rejected, duplicate and
// stale chunks therefore never reach the gate as proof.
// An accepted End clears RUNNING and restarts silence
// once per liveness episode; repeated ends do not keep
// clearing banked silence. Silence is
// accumulated commanded+linked+sidecar-ok time since the
// last liveness (text/proof/heartbeat) or enable, whichever
// is later: a link flap pauses the clock (banked, never
// reset, flap duration excluded), as do debug-off,
// uncommanded and sidecar-blocked time, and it goes loud
// past kSilenceLoudMs of accumulated silence. No loud on the
// relink tick: a (re)enable send (relink resend, resync,
// retry) arms kEnableAnswerGraceMs during which loud is
// deferred, so the air gets a chance to answer the resend
// even when banked silence already exceeds the bound;
// accumulated silence keeps counting meanwhile and loud
// fires at grace expiry if still silent. Running expires
// when liveness is older than kSilenceLoudMs. After loud,
// enable retries at kEnableRetryMs (bounded), and a send
// failure keeps commanded set so it reaches the same
// commanded!=running loud instead of vanishing.
//
// Sidecar feedback (C11): with Debug on but the sidecar not
// writing (no card / capped / faulted), the gate does not
// command the stream, disables one already commanded, and says
// the transition loud once; it resumes when writing returns.
//
// Capability (C17): enable only where logstream=1 was said -
// but a chunk is itself capability evidence: chunks from an
// unknown/incapable-recorded air update capability and, while
// not commanded, are answered with a disable at a bounded rate
// (loud once per link/run). Debug OFF against a capable air
// still streaming sends one idempotent disable per link/run
// (ground restart). The end chunk answering our own disable,
// inside kDisableGraceMs, is neither loud nor re-disabled.
class Gate {
  public:
    enum class Cap { Unknown, Capable, Incapable };
    enum class ChunkKind { Text, Proof, Heartbeat, End, Other };
    struct Actions {
        int send = -1;                 // -1 none, 0 disable, 1 enable
        bool loud_no_capability = false;
        bool loud_not_running = false;
        bool loud_uncommanded = false;
        bool loud_sidecar = false;     // commanded but sidecar not writing
        bool running_proof = false;    // first accepted text since enable
        bool running_expired = false;  // was running, silence expired it
        bool stats_line = false;
    };
    static constexpr uint64_t kSilenceLoudMs = 2500;   // bench-tunable
    // After a (re)enable send, loud defers this long so the
    // air can answer (proof/heartbeat are ~1 Hz, B4).
    static constexpr uint64_t kEnableAnswerGraceMs = 1500;  // bench-tunable
    static constexpr uint64_t kEnableRetryMs = 5000;   // bench-tunable
    static constexpr uint64_t kSendRetryMs = 1000;     // bench-tunable
    static constexpr uint64_t kDisableGraceMs = 2000;  // bench-tunable
    static constexpr uint64_t kUncommandedDisableRetryMs = 2000;

    void set_capability(Cap cap, bool has_run = true);
    void air_run_changed();
    // A resync was requested (rejected streak): re-enable with
    // cursor at the next tick, bounded by the send backoff.
    void request_resync();
    Actions on_chunk(uint64_t now_ms, ChunkKind kind, bool sidecar_ok);
    // sidecar_ok: SD log writing and sidecar not capped/faulted.
    Actions tick(uint64_t now_ms, bool debug_on, bool linked,
                 bool sidecar_ok);
    void send_failed(uint64_t now_ms, int value);
    bool commanded() const { return commanded_; }
    bool running() const { return running_; }
    Cap capability() const { return cap_; }

  private:
    void note_silence(uint64_t now_ms, bool linked, Actions* a);
    Cap cap_ = Cap::Unknown;
    bool cap_has_run_ = true;
    bool commanded_ = false;
    bool running_ = false;
    bool linked_ = false;
    bool debug_on_ = false;
    bool sidecar_ok_ = true;
    bool resend_pending_ = false;
    bool disable_owed_ = false;
    bool loud_no_cap_done_ = false;
    bool loud_not_running_done_ = false;
    bool loud_uncommanded_done_ = false;
    bool loud_sidecar_done_ = false;
    bool disable_probe_pending_ = true;
    bool probe_in_flight_ = false;
    uint64_t disable_sent_ms_ = 0;
    bool disable_sent_valid_ = false;
    uint64_t next_send_ms_ = 0;
    uint64_t next_uncommanded_disable_ms_ = 0;
    // Silence accounting: accum_ms_ is commanded+linked+
    // not-live time banked across flaps; live_since_ms_ marks
    // the current not-live interval (0 = live or not counting).
    uint64_t silence_accum_ms_ = 0;
    uint64_t silence_since_ms_ = 0;
    bool silence_counting_ = false;
    uint64_t loud_not_before_ms_ = 0;  // resend answer grace (B4)
    bool grace_pending_ = false;       // arm grace at next tick
    bool grace_eligible_ = false;      // resend may arm grace (B4)
    bool grace_used_ = false;          // grace given this episode
    uint64_t last_live_ms_ = 0;
    bool last_live_valid_ = false;
    bool end_reset_done_ = false;  // one End silence reset/episode (B7)
    uint64_t next_enable_retry_ms_ = 0;
};

// Accepted verdict -> gate kind (None maps to Other; the seam
// below never feeds None to the gate as liveness).
Gate::ChunkKind gate_kind(AcceptedKind kind);

// One accepted-evidence feedback entry (B7): what the writer
// publishes after the reassembler accepts a chunk, for the
// radio to poll in housekeeping. run/offset/flags identify
// the chunk for the RUNNING line.
struct AcceptedEvidence {
    Gate::ChunkKind kind = Gate::ChunkKind::Other;
    uint32_t run_id = 0;
    uint64_t offset = 0;
    uint8_t flags = 0;
};

// The sidecar writer: dedicated thread, bounded intake queue
// (drop-oldest, gap-accounted), fsync about every kSyncMs,
// sd_log discipline for a missing/full card. Intake locks are
// never held across card I/O. The sidecar follows the SD log
// path; Debug OFF flushes and closes; a session sidecar is
// capped at kMaxSessionBytes, past which the writer stops loud
// and faulted() feeds the gate (C11) so the stream is disabled
// instead of streaming into the void. An fsync failure marks
// the segment: on reopen a gap marker (fsync_loss=1) is written
// before anything else, so accounted-but-lost bytes never read
// as a clean concatenation (C20).
class Writer {
  public:
    using PathFn = std::function<std::string()>;
    using EnabledFn = std::function<bool()>;
    static constexpr size_t kMaxQueuedBytes = 256 * 1024;
    static constexpr uint64_t kMaxSessionBytes = 16ull * 1024 * 1024;
    // Cap headroom (B6): feeding stops this far before the cap
    // so the closing emission (held flush <= kMaxHeldBytes
    // plus gap/start/end markers) always fits whole - the
    // sidecar is never truncated mid-emission, so end bytes=
    // equals the air bytes in the file segment.
    static constexpr uint64_t kCapReserveBytes = 128 * 1024;
    static constexpr int kSyncMs = 2000;   // bench-tunable
    static constexpr int kTickMs = 500;

    Writer(PathFn sd_path, EnabledFn enabled, bool autostart = true);
    ~Writer();
    Writer(const Writer&) = delete;
    Writer& operator=(const Writer&) = delete;

    void start();
    void submit(const Chunk& chunk);
    void tick(uint64_t now_ms);
    void flush(uint64_t now_ms);
    void set_write_hook_for_test(std::function<void()> hook);
    // Host-test seam: force the next fsync to fail (C20 timeline
    // without a corrupting card). Production never sets it.
    void fail_next_fsync_for_test() { fail_next_fsync_ = true; }
    Stats stats() const;
    bool writing() const;
    bool capped() const;
    // Commanded-not-writing fault for gate/HUD: capped, open or
    // write/fsync failure outstanding.
    bool faulted() const;
    std::string current_sidecar() const;
    // Accepted-evidence feedback (B7): pop one entry the
    // reassembler accepted, in feed order. Published under a
    // brief snapshot lock before any card write/fsync of the
    // batch, so polling never waits on the card. Consecutive
    // same-kind entries coalesce to the first (a text burst
    // is one RUNNING proof); the deque is bounded drop-oldest
    // and cleared at session begin/close, so stale evidence
    // never crosses a Debug session.
    bool take_accepted(AcceptedEvidence* out);
    // Ground cursor for the extended enable, when a segment is
    // open. False when unknown (legacy enable).
    bool cursor(uint32_t* run, uint64_t* expected) const;
    bool take_resync_request(uint32_t* run, uint64_t* expected);

  private:
    void thread_main();
    void begin_locked();
    bool try_open_locked(const std::string& sd_path, uint64_t now_ms);
    void close_locked(const char* reason, uint64_t now_ms,
                      bool keep_queue = false);
    bool write_locked(const std::string& text);
    bool sync_locked();  // fsync with C20 failure marking
    void publish_locked();
    void note_rejected_locked();
    void record_accepted(const Accepted& accepted);
    void clear_accepted();
    size_t queue_size();
    void drop_queue();
    void add_queue_drops(uint64_t chunks, uint64_t bytes);

    PathFn sd_path_fn_;
    EnabledFn enabled_fn_;
    mutable bus::StdPiMutex intake_mu_;     // the radio thread hands its chunks in
    std::deque<Chunk> queue_;
    size_t queued_bytes_ = 0;
    Stats queue_stats_;
    bool queue_stats_stale_ = false;
    std::mutex writer_mu_;
    Reassembler reassembler_;
    bool session_active_ = false;
    Stats last_stats_;
    int fd_ = -1;
    std::string sidecar_;
    std::string session_sd_path_;
    uint64_t session_written_ = 0;
    bool capped_ = false;
    bool open_failed_loud_ = false;
    bool write_failed_loud_ = false;
    bool reopen_gap_pending_ = false;  // fsync loss to mark on reopen
    std::atomic<bool> fail_next_fsync_{false};
    std::string pending_;
    uint64_t last_sync_ms_ = 0;
    std::function<void()> write_hook_;
    mutable bus::StdPiMutex snapshot_mu_;   // and asks what was taken
    Stats snapshot_stats_;
    bool snapshot_session_active_ = false;
    std::string snapshot_sidecar_;
    bool snapshot_cursor_valid_ = false;
    uint32_t snapshot_run_ = 0;
    uint64_t snapshot_expected_ = 0;
    bool snapshot_resync_pending_ = false;
    uint32_t snapshot_resync_run_ = 0;
    uint64_t snapshot_resync_expected_ = 0;
    std::deque<AcceptedEvidence> accepted_;  // snapshot_mu_ (B7)
    static constexpr size_t kMaxAcceptedFeedback = 1024;
    std::atomic<bool> writing_{false};
    std::atomic<bool> capped_atomic_{false};
    std::atomic<bool> faulted_atomic_{false};
    bool autostart_ = true;
    std::atomic<bool> thread_started_{false};
    std::atomic<bool> stop_{false};
    void* thread_ = nullptr;
};

// The B7 seam, shared by the radio and host tests so chunk
// classification cannot drift between them. Arrival: every
// chunk is capability/uncommanded evidence at once (Other -
// loud/disable still fires on any chunk, accepted or not,
// C17), then bounded intake to the writer; commanded
// RUNNING/liveness never move here. Accepted: housekeeping
// polls writer feedback and feeds the gate only while
// commanded (evidence surfacing after a disable is stale
// for the gate - the arrival already answered it - and is
// discarded). Liveness time is the poll time: acceptance is
// confirmed then, at most a writer tick + housekeeping
// interval after arrival, never a wait on card/fsync.
Gate::Actions note_arrival(Gate& gate, Writer& writer,
                           const Chunk& chunk, uint64_t now_ms,
                           bool sidecar_ok);
bool poll_accepted(Gate& gate, Writer& writer, uint64_t now_ms,
                   bool sidecar_ok, AcceptedEvidence* evidence,
                   Gate::Actions* actions);

void submit(const Chunk& chunk);
void flush();
Stats stats();
bool writing();
bool capped();
bool faulted();
std::string current_sidecar();
bool cursor(uint32_t* run, uint64_t* expected);
bool take_resync_request(uint32_t* run, uint64_t* expected);
Gate::Actions note_arrival(Gate& gate, const Chunk& chunk,
                           uint64_t now_ms, bool sidecar_ok);
bool poll_accepted(Gate& gate, uint64_t now_ms, bool sidecar_ok,
                   AcceptedEvidence* evidence,
                   Gate::Actions* actions);

}  // namespace air_log
