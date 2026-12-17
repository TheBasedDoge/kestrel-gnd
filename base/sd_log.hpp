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
namespace sd_log {
// How many of `logs` existing logs prune() deletes so the new one is the
// keep-th: the newest keep-1 stay. Pure; host-pinned (run 49).
inline std::size_t prune_count(std::size_t logs, std::size_t keep) {
    return keep == 0 ? logs : logs > keep - 1 ? logs - (keep - 1) : 0;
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
}
