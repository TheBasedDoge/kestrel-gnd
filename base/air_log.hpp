#pragma once
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <vector>

// The air unit's log, streamed to the goggle (run110): kestrel-air
// that says logstream=1 in its info (KA_MSG_INFO 0x50) takes sky
// cmd 0x42 (KA_CMD_LOGS, u8 enable) and sends KA_MSG_LOG 0x60
// chunks while enabled. The ground reassembles them by run_id +
// offset into a sidecar beside the SD log (<sd log>.air.log), so a
// flight's air evidence lands on the card with the ground log
// instead of dying in air RAM. Debug Info (HUD) commands both:
// ON enables the SD log and, where the air supports it, the
// stream; OFF closes both.
//
// Wire chunk (payload of the FE A5 frame, pl[0] is the cmd byte):
//   [0]=0x60 [1]=version(1) [2]=flags [3]=0
//   [4..7] run_id u32LE (new at each kestrel-air start)
//   [8..15] offset u64LE (byte offset in that run's log stream)
//   [16..19] dropped_before u32LE (bytes the air dropped just
//             before this chunk; offsets stay authoritative here)
//   [20..] text, at most 512 bytes, printable + '\n'
// flags: bit0 catchup, bit1 gap (air dropped bytes before this
// chunk), bit2 rotation (air rotated its log), bit3 resync_start
// (first chunk after an enable / re-enable), bit4 end (stream
// ending: disable taken, or the air log closed).
//
// This header is the pure core (parse, frame reassembly across
// control-socket reads, chunk reassembly, the capability gate)
// plus the sidecar writer's interface. Host-pinned by
// tools/test/air_log_test.cpp. Nothing here blocks a radio, video
// or HUD thread: chunk intake is a bounded queue, the writer is
// its own thread (base/air_log.cpp), mirroring base/sd_log.
namespace air_log {

constexpr uint8_t kMsgLog = 0x60;    // KA_MSG_LOG, air -> ground
constexpr uint8_t kCmdLogs = 0x42;   // KA_CMD_LOGS, ground -> air, u8 enable
constexpr uint8_t kWireVersion = 1;
constexpr size_t kChunkHeader = 20;
constexpr size_t kMaxText = 512;

enum ChunkFlag : uint8_t {
    kFlagCatchup = 1 << 0,
    kFlagGap = 1 << 1,
    kFlagRotation = 1 << 2,
    kFlagResyncStart = 1 << 3,
    kFlagEnd = 1 << 4,
};

struct Chunk {
    uint8_t flags = 0;
    uint32_t run_id = 0;
    uint64_t offset = 0;
    uint32_t dropped_before = 0;
    std::string text;   // sanitized printable + '\n', at most kMaxText
};

// Printable ASCII and '\n' survive; everything else (controls, DEL,
// high bytes, '\r', '\t') becomes '?'. The sidecar stays plain
// text a grader can parse line by line, whatever the air sent.
std::string sanitize(const uint8_t* p, size_t n);
inline std::string sanitize(const std::string& s) {
    return sanitize((const uint8_t*)s.data(), s.size());
}

// One KA_MSG_LOG payload (pl[0] == 0x60). False on a wrong cmd,
// version, or a length outside [kChunkHeader, kChunkHeader +
// kMaxText]: a hostile or buggy stream is refused, never trusted
// into a huge allocation. Text is sanitized here and again in
// Reassembler::feed (direct Chunk callers get the same guarantee).
bool parse_chunk(const uint8_t* pl, size_t n, Chunk* out);

// CRC-32C as the sky framer uses it (init 0, xorout 0, reflected
// poly 0x1EDC6F41). Duplicated from radio/ar8030_sky.hpp: base
// does not include radio (layering), and the scanner below must
// check frames before the radio's byte-scan would trust them.
uint32_t crc32c(const uint8_t* d, size_t n);

// FE A5 frame reassembly across control-socket reads, extracting
// only CRC-valid KA_MSG_LOG chunks. The radio's existing scan
// (scan_air_status) is a per-read byte scan with no CRC and no
// carry: a frame split across reads is lost there, which 0x50 /
// 0x51 survive only because they are small and periodic - a log
// chunk is neither. This scanner keeps a bounded carry, validates
// header checksum + length + CRC32C, resyncs byte by byte past
// garbage or a false sync, and handles batched frames. Other
// frames are skipped whole only when their CRC is valid, so a
// false sync cannot swallow a real log frame inside it.
class FrameScanner {
  public:
    struct Stats {
        uint64_t frames = 0;         // CRC-valid frames walked
        uint64_t log_frames = 0;     // ... of them KA_MSG_LOG, parsed
        uint64_t bad_crc = 0;        // plausible headers failing CRC
        uint64_t bad_chunk = 0;      // 0x60 frames parse_chunk refused
        uint64_t resync_bytes = 0;   // bytes skipped hunting a sync
        uint64_t overflow_drops = 0; // carry dropped at the bound
    };
    // Appends parsed chunks to *out. Bounded: the carry never
    // exceeds kMaxCarry; a peer that never completes a frame
    // loses its oldest bytes, counted, never memory.
    void feed(const uint8_t* buf, size_t n, std::vector<Chunk>* out);
    Stats stats() const { return stats_; }
    size_t carry() const { return buf_.size(); }
    static constexpr size_t kMaxCarry = 16384;
    // cmd + payload; a log chunk is at most 532. A larger claim
    // is a false sync, resynced past at once instead of waited
    // on; a legitimately larger frame is scanned through, with
    // CRC still guarding extraction.
    static constexpr size_t kMaxBody = 1024;

  private:
    std::string buf_;
    Stats stats_;
};

// Sidecar markers, exactly as written (grader-parseable; plain
// air text otherwise). run is 8 lower-case hex digits. The start
// marker's resync= is the segment's first chunk's resync_start
// flag: resync=1 proves the head the air sent on enable reached
// the sidecar (whatever its offset - catch-up may start far
// into the stream); resync=0 on a non-continuation segment
// means that head never arrived (writer queue overflow ate it),
// however small the offset. The grader judges a dropped start
// on this alone, never on the offset.
std::string start_marker(uint64_t ground_ms, uint32_t run, uint64_t offset,
                         bool resync);
std::string gap_marker(uint64_t ground_ms, uint32_t run, uint64_t expected,
                       uint64_t got, uint64_t dropped);
std::string receipt_marker(uint64_t ground_ms, uint32_t run, uint64_t offset);
std::string end_marker(uint64_t ground_ms, const char* reason, uint64_t bytes,
                       uint64_t gaps);
// The sidecar beside an SD log: fpvOS_*.log.air.log. Appending
// (not replacing .log) keeps the pairing greppable, sorts the
// sidecar directly after its ground log, and cannot collide with
// the .frames.csv / .telemetry.jsonl sidecar shapes.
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
    uint64_t dropped() const { return gap_bytes + queue_dropped_bytes; }
};

// Chunk reassembly by run_id + offset into sidecar text.
// Duplicates and overlaps are trimmed, out-of-order chunks held
// (at most kMaxHeldBytes / kMaxHeldChunks) and flushed behind a
// gap marker after kGapFlushMs or when the hold fills. A new
// run_id is a new segment (start marker; the old run's held
// chunks flush behind their own gap first, never silently). A
// resync_start behind the expected offset within kCatchupBound
// is duplicate catch-up and trims; further behind, the air's
// stream rewound past anything catch-up explains (rotation /
// copytruncate generation), so it is a new segment, never
// dup-trimmed forever. Ahead of expected, it gap-marks. A gap
// flag at exactly the expected offset still gap-marks (dropped
// may be 0/unknown): a lost generation whose successor happens
// to start where the old one ended must not silently
// concatenate. An end chunk ahead of expected gap-marks and
// closes, never held/dropped. A gap or end chunk ahead of
// expected gap-marks at any distance up to kMaxOffset: the air
// has declared the intervening bytes gone (or the stream over),
// so refusing it for distance would wedge the stream behind a
// hole it already confessed - only a plain chunk far ahead is
// refused (kMaxAhead), and the first refusal of a session is
// surfaced loud via take_rejected_loud(). Offset bounds are
// validated before any segment switch, so a hostile new run_id
// emits no markers and flips no state. Receipt markers land at
// segment start, gap, resync, and every kReceiptMs /
// kReceiptBytes of emitted text (deferred to a line boundary so
// a marker never splits an air log line a grader must parse).
// All methods return the text to append to the sidecar (possibly
// empty); the writer owns the file. Times are ground ms, caller
// supplied, so host tests drive the clock.
class Reassembler {
  public:
    static constexpr size_t kMaxHeldBytes = 64 * 1024;
    static constexpr size_t kMaxHeldChunks = 128;
    static constexpr uint64_t kGapFlushMs = 2000;
    static constexpr uint64_t kReceiptMs = 60000;
    static constexpr uint64_t kReceiptBytes = 64 * 1024;
    // A plain chunk further than this ahead of expected is
    // refused: one buggy offset must not wedge the stream into
    // trimming every real chunk as a duplicate forever. Resync,
    // gap and end chunks are exempt (see above): they declare
    // the jump, so they gap-mark instead of being refused.
    static constexpr uint64_t kMaxAhead = 1024 * 1024;
    // No run's log stream reaches this offset; beyond it the
    // chunk is refused outright, flags or not (wrap-proofing
    // the arithmetic).
    static constexpr uint64_t kMaxOffset = 1ull << 40;
    // The air's catch-up window: a resync_start further than
    // this behind expected is a new segment (see above).
    static constexpr uint64_t kCatchupBound = 128 * 1024;

    std::string feed(const Chunk& chunk, uint64_t now_ms);
    // The first refused chunk since reset(), once: the writer
    // says it loud on the ground log (a refused chunk is air
    // evidence that never reached the sidecar, and the stats /
    // close lines carry the running rejected= count). False
    // when no rejection is waiting to be said.
    struct Rejected {
        uint32_t run_id = 0;
        uint64_t offset = 0;
        uint8_t flags = 0;
        uint64_t expected = 0;  // stream position it was judged at
    };
    bool take_rejected_loud(Rejected* out);
    // Gap-timeout flush; call on the writer's tick.
    std::string tick(uint64_t now_ms);
    // Flush held chunks behind gap markers, then the end marker.
    // The segment closes; stats survive until reset() so the
    // caller can log the session totals.
    std::string finish(uint64_t now_ms, const char* reason);
    void reset();  // new session: state and stats cleared
    Stats stats() const { return stats_; }
    bool segment_open() const { return have_run_; }
    uint32_t run_id() const { return run_; }
    uint64_t expected() const { return expected_; }
    size_t held_bytes() const { return held_bytes_; }
    size_t held_chunks() const { return held_.size(); }

  private:
    struct Held {
        std::string text;
        uint64_t since_ms = 0;
    };
    void emit_text(std::string* out, const std::string& text);
    void emit_marker(std::string* out, const std::string& marker);
    void emit_receipt(std::string* out, uint64_t now_ms);
    void start_segment(std::string* out, const Chunk& chunk, uint64_t now_ms);
    void flush_held(std::string* out, uint64_t now_ms, uint64_t up_to);
    void drain_held(std::string* out, uint64_t now_ms);
    void maybe_receipt(std::string* out, uint64_t now_ms);

    bool have_run_ = false;
    uint32_t run_ = 0;
    uint64_t expected_ = 0;
    std::map<uint64_t, Held> held_;  // by offset
    size_t held_bytes_ = 0;
    bool last_was_newline_ = true;
    bool rejected_loud_pending_ = false;  // first refusal unsaid
    bool rejected_loud_done_ = false;     // ... and said once only
    Rejected rejected_first_;
    uint64_t last_receipt_ms_ = 0;
    uint64_t bytes_since_receipt_ = 0;
    bool receipt_due_ = false;
    Stats stats_;
};

// The capability / commanded-vs-running gate (pure; the radio
// thread owns one and acts on the returned actions). Enable is
// sent only when Debug is on, the link is up, and the air's info
// said logstream=1 - never to an old or stock air unit, which is
// instead said loud once per air run (once per link for stock,
// which has no run). Re-sends on link-up, air run change, and
// capability first landing. Disable on Debug OFF where the
// capability was seen; a disable owed across a link drop goes
// out on the next link-up. A ground restart with Debug OFF
// against a capable air that is still streaming from the
// previous ground run sends one idempotent disable on link-up /
// capability landing / air run change (once per link/run, never
// per tick): Debug OFF must mean the stream is off, not merely
// that this process never asked. Chunks arriving while not
// commanded are loud once per link/run and answered with a
// disable (the end chunk answering our own disable, inside
// kDisableGraceMs, is neither). First chunk after an enable is
// the running proof; commanded with no chunk in
// kRunningProofMs is loud once, re-armed by the next (re)send.
class Gate {
  public:
    enum class Cap { Unknown, Capable, Incapable };
    struct Actions {
        int send = -1;                 // -1 none, 0 disable, 1 enable
        bool loud_no_capability = false;
        bool loud_not_running = false;
        bool loud_uncommanded = false;  // chunk while not commanded
        bool running_proof = false;    // first chunk since the enable
        bool stats_line = false;       // session ended: log the totals
    };
    static constexpr uint64_t kRunningProofMs = 5000;
    static constexpr uint64_t kSendRetryMs = 1000;
    // After our disable, the air's end chunk (and in-flight
    // chunks) are expected, not uncommanded streaming.
    static constexpr uint64_t kDisableGraceMs = 2000;

    // Capability from the air's info / announcement. Incapable
    // (old kestrel info without logstream, or stock) clears any
    // commanded state: nothing is ever sent to such an air unit.
    // Unknown (link just came up, info not landed) keeps it, so a
    // disable owed across the drop is not forgotten.
    void set_capability(Cap cap, bool has_run = true);
    void air_run_changed();  // resend + loud flags re-armed
    Actions on_chunk(uint64_t now_ms);
    Actions tick(uint64_t now_ms, bool debug_on, bool linked);
    // The socket write failed: an enable retries after a backoff
    // (never a 100 ms spam into a dead link), a disable stays owed.
    void send_failed(uint64_t now_ms, int value);
    bool commanded() const { return commanded_; }
    bool running() const { return running_; }
    Cap capability() const { return cap_; }

  private:
    Cap cap_ = Cap::Unknown;
    bool cap_has_run_ = true;  // kestrel-air (run=) vs stock (none)
    bool commanded_ = false;
    bool running_ = false;
    bool linked_ = false;
    bool resend_pending_ = false;
    bool disable_owed_ = false;
    bool loud_no_cap_done_ = false;
    bool loud_not_running_done_ = false;
    bool loud_uncommanded_done_ = false;
    // Idempotent Debug-OFF disable owed once per link/run (the
    // restart case above); probe_in_flight_ tells send_failed a
    // failed probe re-arms the probe instead of owing a disable
    // for a stream we never commanded.
    bool disable_probe_pending_ = true;
    bool probe_in_flight_ = false;
    uint64_t disable_sent_ms_ = 0;
    bool disable_sent_valid_ = false;
    uint64_t sent_ms_ = 0;
    bool sent_valid_ = false;
    uint64_t next_send_ms_ = 0;
};

// The sidecar writer: a dedicated thread (started lazily on the
// first submit, or by start()), a bounded intake queue
// (kMaxQueuedBytes, drop-oldest with gap accounting - a dropped
// chunk surfaces as an offset gap marker, never a silent hole),
// fsync about every kSyncMs, and the sd_log discipline for a
// missing or full card: loud on the transition, retry on the
// tick, a late card opens the sidecar with the queued chunks.
// Intake is split from writer state (the sd_log shape): submit()
// and stats() take only the intake/snapshot locks, which are
// never held across a card write or fsync; tick() swaps the
// queue out under the intake lock and writes outside it, so a
// stuck card cannot block the radio thread. stats() reads the
// writer's published snapshot (may lag one in-flight batch)
// merged with live queue-drop counters.
// The sidecar follows the SD log: a new SD path (new Debug
// session, or sd_log's reopen after a write failure) closes the
// old sidecar behind an end marker and opens the new one on the
// next chunk. Debug OFF flushes and closes. A session sidecar
// is capped at kMaxSessionBytes; past it the writer stops loud
// (commanded != writing) instead of filling the card.
//
// Path/enabled providers are injected so host tests drive a temp
// directory; production uses sd_log::current_path / enabled.
class Writer {
  public:
    using PathFn = std::function<std::string()>;
    using EnabledFn = std::function<bool()>;
    static constexpr size_t kMaxQueuedBytes = 256 * 1024;
    static constexpr uint64_t kMaxSessionBytes = 16ull * 1024 * 1024;
    static constexpr int kSyncMs = 2000;
    static constexpr int kTickMs = 500;

    // autostart false: no thread, tick() driven by the caller
    // (host tests with a fake clock).
    Writer(PathFn sd_path, EnabledFn enabled, bool autostart = true);
    ~Writer();
    Writer(const Writer&) = delete;
    Writer& operator=(const Writer&) = delete;

    void start();  // writer thread; submit() also starts it
    // Non-blocking intake from the radio thread. Bounded queue,
    // drop-oldest; never waits on the card.
    void submit(const Chunk& chunk);
    // One writer pass at ground time now_ms (the thread calls
    // this; host tests call it directly with a fake clock and no
    // thread). Returns after at most one bounded write batch.
    void tick(uint64_t now_ms);
    // Exit drain: feed every queued chunk, write pending, end
    // marker reason=exit, fsync, close. Beside sd_log::flush()
    // on the ascent exit paths, so a session Debug left on does
    // not lose its tail to process exit. May wait on the card
    // (bounded queue); never called from the radio thread.
    void flush(uint64_t now_ms);
    // Host-test seam: called inside the write path (writer lock
    // held, intake lock free) before each write/fsync batch, so
    // a test can block the card and prove submit()/stats() do
    // not wait behind it. Production never sets it.
    void set_write_hook_for_test(std::function<void()> hook);
    Stats stats() const;
    bool writing() const;          // sidecar open and under the cap
    bool capped() const;
    std::string current_sidecar() const;

  private:
    void thread_main();
    void begin_locked();  // new Debug session: stats and cap reset
    bool try_open_locked(const std::string& sd_path);  // writer_mu_ held
    void close_locked(const char* reason, uint64_t now_ms,
                      bool keep_queue = false);
    bool write_locked(const std::string& text);        // false: card failed
    void publish_locked();  // snapshot for stats()/current_sidecar()
    // Say the session's first refused chunk loud on stdout (the
    // ground SD log, as every writer warning here); later
    // refusals ride the rejected= count on the close line.
    void note_rejected_locked();
    size_t queue_size();    // intake lock, brief
    // Drain the intake queue counting every chunk dropped.
    void drop_queue();
    void add_queue_drops(uint64_t chunks, uint64_t bytes);

    PathFn sd_path_fn_;
    EnabledFn enabled_fn_;
    // Intake: the radio thread's lock. Held only to queue/swap/
    // count, never across reassembler feed, write, or fsync.
    mutable std::mutex intake_mu_;
    std::deque<Chunk> queue_;
    size_t queued_bytes_ = 0;
    Stats queue_stats_;               // queue drops, merged into stats()
    bool queue_stats_stale_ = false;  // drops of a closed session
    // Writer state: tick()/flush() only. Held across card I/O;
    // nothing on the radio thread ever waits for it.
    std::mutex writer_mu_;
    Reassembler reassembler_;
    bool session_active_ = false;
    Stats last_stats_;  // closed session's totals, for the stats line
    int fd_ = -1;
    std::string sidecar_;
    std::string session_sd_path_;
    uint64_t session_written_ = 0;
    bool capped_ = false;
    bool open_failed_loud_ = false;   // transition said; retries quiet
    bool write_failed_loud_ = false;
    std::string pending_;             // emitted, not yet on the card
    uint64_t last_sync_ms_ = 0;
    std::function<void()> write_hook_;  // test seam, writer_mu_ held
    // Published snapshot: written briefly by the writer, read by
    // stats()/current_sidecar() without the writer lock.
    mutable std::mutex snapshot_mu_;
    Stats snapshot_stats_;
    bool snapshot_session_active_ = false;
    std::string snapshot_sidecar_;
    std::atomic<bool> writing_{false};
    std::atomic<bool> capped_atomic_{false};
    bool autostart_ = true;
    std::atomic<bool> thread_started_{false};
    std::atomic<bool> stop_{false};
    void* thread_ = nullptr;          // std::thread, kept out of the header
};

// The process-wide writer on sd_log's path/enabled, and its
// intake. submit() is the radio thread's whole obligation.
void submit(const Chunk& chunk);
void flush();  // exit drain beside sd_log::flush(), reason=exit
Stats stats();
bool writing();
std::string current_sidecar();

}  // namespace air_log
