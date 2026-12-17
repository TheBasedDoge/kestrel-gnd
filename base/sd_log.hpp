#pragma once
#include <cstddef>
#include <string>

// The log on the recordings partition: everything kestrel-gnd prints (stdout
// and stderr) also goes to <dir>/fpvOS_YYYYMMDD_HHMMSS.log, named as the
// recordings are, so a flight's log survives the goggle being switched off
// (/var/log is in RAM). The service's own log keeps everything as before.
//
// Nothing that prints waits on the card: a thread passes each line on to the
// original output and keeps it in memory; another writes that to the card and
// syncs every 2 s. A card that falls more than 1 MB behind loses text, never
// time. The newest kKeep logs are kept: each starts with its number
// ("sd-log: log #N"), as the clock may not say which is newest.
//
// Only while HUD > Debug Info is on: each time it is turned on, a new log
// from then on. Commanded on is not writing (run104 L22): with no card the
// writer retries the open on its sync tick (a late-inserted card starts
// logging with no menu toggle), a write/fsync failure closes the log loud
// and the next tick reopens, and transitions - never every retry - are
// said loud. Text printed while commanded on but not writing is held in
// the same capped pending buffer and lands in the log once one opens.
// Run110 vs the DVR's card logic: an open also requires a pending
// buffer's worth of free space (the DVR's storage floor, in log terms),
// so a full card is quietly not-writing instead of cycling stub logs;
// turning off drains the reader pipe before closing, so the tail lands;
// held text discarded by turning off before a log opens is counted loud.
//
// Run111 (swarm audit C18-C23/C26): a log rolls to a new numbered log at
// 64 MiB (bench-tunable, not measured) with prune-to-30 at the roll, so
// the family is bounded by count and by size; repeated write-fail/reopen
// stub cycles back off exponentially and cap into a cooldown with one
// probe, pruning the family at the bound, loud on transitions only; a
// chunk whose fsync fails is requeued whole (never accounted landed -
// it may duplicate if the cache landed after all); the directory is
// fsynced once per create and once per prune batch, never per chunk;
// the mount's identity (st_dev + f_type) is recorded at open and
// rechecked at reopen, a change said loud and adopted with a prune.
namespace sd_log {
// How many of `logs` existing logs prune() deletes so the new one is the
// keep-th: the newest keep-1 stay. Pure; host-pinned (run 49).
inline std::size_t prune_count(std::size_t logs, std::size_t keep) {
    return keep == 0 ? logs : logs > keep - 1 ? logs - (keep - 1) : 0;
}
// Rollover due (run111 C19): this log has reached the roll size. Pure.
inline bool should_roll(std::size_t written, std::size_t roll_bytes) {
    return roll_bytes > 0 && written >= roll_bytes;
}
// Reopen delay after the `streak`-th consecutive stub failure (run111
// C18): the first failure reopens on the next tick as before, then the
// delay doubles from base_ms, and at cap_streak the cycle cap holds
// reopen for cooldown_ms (one probe after it). Pure; host-pinned.
inline int reopen_delay_ms(unsigned streak, int base_ms, int cooldown_ms,
                           unsigned cap_streak) {
    if (streak <= 1) return 0;
    if (streak >= cap_streak) return cooldown_ms;
    long delay = base_ms;
    for (unsigned i = 2; i < streak; i++) delay *= 2;
    return delay > cooldown_ms ? cooldown_ms : (int)delay;
}
// Dropped bytes still un-noted after a note write (run111 C20/C26):
// the note counts as landed only whole AND fsynced. A partial note is
// an unreadable fragment, an fsync-failed note may never reach the
// card - either way the full count is re-noted in the next log, once,
// never double-counted and never silently cleared. Pure; host-pinned.
inline std::size_t note_lost_left(std::size_t lost, std::size_t note_written,
                                  std::size_t note_len, bool fsync_ok) {
    return (note_len > 0 && note_written >= note_len && fsync_ok) ? 0 : lost;
}
// Where the logs go; nothing is written before set_enabled(true).
void init(const std::string& dir);
// On: a new log, if dir is a mounted partition (not the plain mount point;
// says why not otherwise). Off: what is pending written, the log closed.
void set_enabled(bool on);
// The log being written now (empty while off OR commanded on but not
// writing): others name their files after it (the radio's per-frame log,
// <log without .log>.frames.csv). Status lines must claim from this, not
// from the commanded setting.
std::string current_path();
// Commanded state (HUD > Debug Info) vs actual: enabled() && !writing()
// is the fault state - commanded on, no log open, retrying.
bool enabled();
bool writing();
// stdout and stderr back to where they went before the first log: for a re-exec,
// whose new process has none of these threads (async-signal-safe).
void restore_output();
// What was printed so far, onto the card now (the reader is given up to
// 300 ms to empty the pipe): before the process ends or execs, as these
// threads do not outlive it. may_wait false - from a signal handler, or a
// thread that must not hang on the card: no lock is waited for (a part held
// by a thread is skipped), nothing allocated, no stdio.
void flush(bool may_wait = true);
// Where a crash report is written straight to, as the process dies before
// the reader would pass it on: the output before the redirect (stderr while
// there is none) and the card's log (-1 while off). Async-signal-safe.
void crash_fds(int* out, int* card);

// Host-test seams (run111 C23): fault injection and time/size scaling
// for tools/test/sd_log_test.cpp. Every default is inert; production
// never calls these. They exist because head-fsync failure, a 64 MiB
// roll and a minute-long cooldown cannot be waited out in the gate,
// and an untested fix is how run110's gaps shipped.
namespace testing {
// Roll size / sync tick / reopen backoff / free-space floor, scaled.
void set_roll_bytes(std::size_t bytes);
void set_sync_ms(int ms);
void set_backoff_ms(int base_ms, int cooldown_ms);
void set_min_free(std::size_t bytes);
// Called instead of fsync(fd) when set: return 0 to proceed with the
// real fsync, -1 (errno set) to fail it. is_dir marks directory syncs.
using FsyncHook = int (*)(int fd, bool is_dir);
void set_fsync_hook(FsyncHook hook);
// Fail one step of redirect(): 1 pipe, 2 stdout dup2, 3 stderr dup2.
void set_redirect_fail_step(int step);
// The reader stalls this long on its next chunk (drain-timeout case).
void set_reader_stall_ms(int ms);
unsigned drain_timeouts();
// Pretend the mount's identity is this (card-swap case).
void set_mount_identity_override(bool on, unsigned long long dev,
                                 unsigned long type);
}  // namespace testing
}  // namespace sd_log
