#include "base/sd_log.hpp"
#include "base/mounted_dir.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cerrno>
#include <cstring>
#include <ctime>
#include <dirent.h>
#include <fcntl.h>
#include <mutex>
#include <pthread.h>
#include <set>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace sd_log {
namespace {

constexpr size_t kKeep = 30;              // logs kept on the card
constexpr size_t kMaxPending = 1 << 20;   // text not yet on the card, at most
constexpr int kSyncMs = 2000;
// Free space a log open requires (run110, DVR's storage floor in log
// terms: StreamRecorder refuses under 64 MiB, DvrWriter keeps 300 MiB).
// Without it a full card cycled open-head-write-fail every sync tick,
// leaving a stub log and a loud pair of lines per cycle; with it the
// writer stays quietly not-writing until space is freed. One pending
// buffer's worth, so what is held can land once a log opens.
constexpr size_t kMinFree = kMaxPending;
// Rollover size (run111 C19): one log is bounded, the family is
// kKeep of these. 64 MiB is bench-tunable, NOT measured - chosen to
// match the sidecar/frames caps' order, to be tuned on the bench
// against DVR headroom (30 x 64 MiB worst case is still large; the
// count, this size, or both may need to come down - judgement item).
constexpr size_t kRollBytes = 64u << 20;
// Stub-cycle bound (run111 C18): a log that fails before this much
// landed is a stub; consecutive stubs back the reopen off (first
// retry immediate, then doubling from kBackoffBaseMs) and at
// kStubCycleCap reopen holds for kCooldownMs, one probe after it,
// doubling per failed probe to kCooldownMaxMs. All bench-tunable.
constexpr size_t kStubProgressBytes = 256u << 10;
constexpr int kBackoffBaseMs = 4000;
constexpr int kCooldownMs = 60000;
constexpr int kCooldownMaxMs = 600000;
constexpr unsigned kStubCycleCap = 5;

// Everything the reader and writer threads touch. They are detached and run
// until the process ends, so this is made once and never destroyed: as plain
// globals, exit() ran their destructors while the writer could still be
// swapping `pending` (a double free, SIGABRT in sd-log-write after
// "kestrel-gnd done."), and exit's own flush of stdout reaches the reader.
struct State {
    std::string log_dir;
    // Where stdout went before (the service's log), once redirected; and the
    // pipe's end the reader reads, with whether it holds text it has read
    // and not passed on yet. Atomics: a signal handler reads them.
    std::atomic<int> out_fd{-1};
    std::atomic<int> pipe_fd{-1};
    std::atomic<bool> reader_busy{false};
    std::mutex m;        // the three below
    std::condition_variable cv;
    std::atomic<int> file_fd{-1};   // the log on the card, -1 while off (set under m)
    std::string path;    // ... and its name
    std::string pending;
    size_t dropped = 0;
    std::atomic<size_t> written{0};   // bytes landed+synced, this log
    // Commanded (Debug Info on) vs writing (file_fd >= 0): run104 L22.
    // Commanded with no fd is the fault state the writer retries out of.
    std::atomic<bool> commanded{false};
    std::atomic<bool> writer_started{false};
    bool redirect_warned = false;     // under write_m
    // Rotation once per commanded-on period (adversarial N1):
    // write-fail/reopen cycles on a full card must not prune
    // one retained log per cycle and eat the history. Run111:
    // prune_next_open re-arms it only at bounded points - rollover,
    // the stub-cycle cap, a mount-identity change - never per retry.
    bool pruned_this_enable = false;  // under write_m
    bool prune_next_open = false;     // under write_m
    unsigned last_number = 0;         // under write_m
    // Rotation/orphan counts from a prune whose open then failed
    // (run111 C26: the floor check after prune ate the count, and
    // the recovered log's head claimed 0 deleted). Carried to the
    // head of the log that finally opens; cleared there.
    size_t pending_rotated = 0;       // under write_m
    size_t pending_orphans = 0;       // under write_m
    // Stub-cycle state (run111 C18), under write_m.
    unsigned stub_streak = 0;
    unsigned suppressed_failures = 0;  // failures since the last loud line
    int cooldown_ms = kCooldownMs;     // current cap cooldown (doubles)
    std::atomic<long long> next_open_at_ms{0};  // monotonic; 0 = now
    // Mount identity (run111 C22), under write_m: recorded at the
    // first successful open, rechecked at every reopen.
    bool have_identity = false;
    unsigned long long identity_dev = 0;    // st_dev of the log dir
    unsigned long identity_type = 0;        // statvfs f_type
    std::atomic<unsigned> drain_timeouts{0};
    std::mutex write_m;  // one writer on the card at a time (the thread, or turning off)
    // Test seams (testing:: below); defaults inert.
    std::atomic<size_t> roll_bytes{kRollBytes};
    std::atomic<int> sync_ms{kSyncMs};
    std::atomic<int> backoff_base_ms{kBackoffBaseMs};
    std::atomic<int> backoff_cooldown_ms{0};   // 0 = kCooldownMs ladder
    std::atomic<size_t> min_free{kMinFree};
    std::atomic<testing::FsyncHook> fsync_hook{nullptr};
    std::atomic<int> redirect_fail_step{0};
    std::atomic<int> reader_stall_ms{0};
    std::atomic<bool> identity_override_on{false};
    std::atomic<unsigned long long> identity_override_dev{0};
    std::atomic<unsigned long> identity_override_type{0};
};
State& state = *new State();   // never deleted, on purpose

std::string& log_dir = state.log_dir;
std::atomic<int>& out_fd = state.out_fd;
std::atomic<int>& pipe_fd = state.pipe_fd;
std::atomic<bool>& reader_busy = state.reader_busy;
std::mutex& m = state.m;
std::condition_variable& cv = state.cv;
std::atomic<int>& file_fd = state.file_fd;
std::string& pending = state.pending;
std::string& path_now = state.path;
size_t& dropped = state.dropped;
std::atomic<size_t>& written = state.written;
std::atomic<bool>& commanded = state.commanded;
std::atomic<bool>& writer_started = state.writer_started;
std::mutex& write_m = state.write_m;

long long now_ms() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

// Every fsync in this file goes through here (run111 C23): the test
// hook can fail/count them (head fsync had zero regression coverage);
// production has no hook and this is plain fsync. is_dir marks the
// once-per-create/prune directory syncs (C21).
int sync_fd(int fd, bool is_dir) {
    if (auto hook = state.fsync_hook.load()) {
        const int r = hook(fd, is_dir);
        if (r != 0) return r;   // hook set errno
    }
    return fsync(fd);
}

// Directory fsync, once per create and once per prune batch (run111
// C21): the entry, not the data. Coalesced to those two points -
// never per chunk - because on exFAT each flush may cost whole-device
// writeback including the DVR's (audit C21); the head/chunk fsyncs
// already pay that on their own cadence. Failure is loud: a log whose
// name may not survive a power cut must not claim otherwise silently.
bool sync_dir(const std::string& dir) {
    const int dfd = open(dir.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (dfd < 0) return false;
    const int r = sync_fd(dfd, true);
    const int err = errno;
    close(dfd);
    if (r != 0) {
        printf("sd-log: WARNING directory sync of %s failed (%s) - log "
               "names may not survive a power cut, check card mount\n",
               dir.c_str(), strerror(err));
        return false;
    }
    return true;
}

// A log's number, from the line it starts with (0: a log from before they
// were numbered). The clock cannot tell the order the logs were made in: the
// PMIC's clock comes up at 2017-08-04 09:00 on every cold boot the pcf8563
// is not read (S36rtc), and then names and mtimes alike call a new log older
// than last year's.
unsigned log_number(const std::string& path) {
    const int fd = open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    char head[64];
    const ssize_t n = read(fd, head, sizeof head - 1);
    close(fd);
    if (n <= 0) return 0;
    head[n] = 0;
    unsigned v = 0;
    return sscanf(head, "sd-log: log #%u", &v) == 1 ? v : 0;
}

bool is_log_name(const std::string& n) {
    // A streamed air sidecar (<log>.air.log) also starts fpvOS_
    // and ends .log, but it is not a log: its head is an air-log
    // marker, so it numbered #0, sorted oldest, and rotation
    // pruned the newest flight's sidecar first while counting
    // it against retention (run110 verifier). Sidecars leave
    // only with their own log, in prune() below.
    const bool sidecar =
        n.size() > 8 && n.compare(n.size() - 8, 8, ".air.log") == 0;
    return !sidecar && n.rfind("fpvOS_", 0) == 0 && n.size() > 4 &&
           n.compare(n.size() - 4, 4, ".log") == 0;
}

// The logs in dir, oldest first by number (unnumbered ones first, by name).
std::vector<std::pair<unsigned, std::string>> existing_logs(const std::string& dir) {
    std::vector<std::pair<unsigned, std::string>> logs;
    DIR* d = opendir(dir.c_str());
    if (!d) return logs;
    while (struct dirent* e = readdir(d)) {
        const std::string n = e->d_name;
        if (is_log_name(n)) logs.emplace_back(log_number(dir + "/" + n), n);
    }
    closedir(d);
    std::sort(logs.begin(), logs.end());
    return logs;
}

// Companion of a log name: <base>.frames.csv, its roll segments
// <base>.N.frames.csv (run111 C19), or <log>.air.log. Returns the
// base log name it belongs to, or "" if n is no companion.
std::string companion_base_log(const std::string& n) {
    if (n.rfind("fpvOS_", 0) != 0) return "";
    const std::string air = ".air.log";
    if (n.size() > air.size() &&
        n.compare(n.size() - air.size(), air.size(), air) == 0) {
        const std::string base = n.substr(0, n.size() - air.size());
        return is_log_name(base) ? base : "";
    }
    const std::string frames = ".frames.csv";
    if (n.size() > frames.size() &&
        n.compare(n.size() - frames.size(), frames.size(), frames) == 0) {
        std::string base = n.substr(0, n.size() - frames.size());
        // Strip a .N segment tag if present.
        const size_t dot = base.find_last_of('.');
        if (dot != std::string::npos && dot + 1 < base.size() &&
            base.find_first_not_of("0123456789", dot + 1) == std::string::npos)
            base.erase(dot);
        const std::string log = base + ".log";
        return is_log_name(log) ? log : "";
    }
    return "";
}

// The newest kKeep - 1 stay, the one about to be made is the kKeep-th.
// Its number. Also sweeps orphan companions (run111 C26): a frames/
// air companion whose log is gone (deleted by hand, an older prune, a
// crash between unlinks) leaked forever and counted against the card
// the DVR needs. Companions of a log still present - including one
// whose unlink just failed - are its evidence, never swept.
unsigned prune(const std::string& dir, size_t* gone_out, size_t* orphans_out) {
    *gone_out = 0;
    *orphans_out = 0;
    const auto logs = existing_logs(dir);
    const unsigned next = logs.empty() ? 1 : logs.back().first + 1;
    std::set<std::string> remaining;
    for (const auto& l : logs) remaining.insert(l.second);
    bool deleted_any = false;
    // Run 49: rotation was silent - a missing old log read as never written.
    // Said in the new log's head + the enable line (printf here would not
    // reach the card: the pipe is not redirected / file_fd not set yet).
    // Run110: counted only where the unlink landed - a failed removal
    // claimed as deleted is the same lie in the other direction.
    for (size_t i = 0; i < prune_count(logs.size(), kKeep); i++) {
        const std::string& n = logs[i].second;
        if (unlink((dir + "/" + n).c_str()) != 0) continue;
        (*gone_out)++;
        deleted_any = true;
        remaining.erase(n);
        // Its companions go with it - via the orphan sweep below,
        // now that its log is gone (run110: only once the log itself
        // is gone; companions of a log whose unlink failed stay).
    }
    if (DIR* d = opendir(dir.c_str())) {
        while (struct dirent* e = readdir(d)) {
            const std::string n = e->d_name;
            const std::string base = companion_base_log(n);
            if (!base.empty() && !remaining.count(base) &&
                unlink((dir + "/" + n).c_str()) == 0) {
                (*orphans_out)++;
                deleted_any = true;
            }
        }
        closedir(d);
    }
    // One directory sync for the whole batch (C21), not per unlink.
    if (deleted_any) sync_dir(dir);
    return next;
}

// Writes chunk (and the dropped-bytes note) and fsyncs. False on any
// write/fsync failure, with *consumed chunk bytes the caller may treat
// as landed, *err the errno, *lost_left dropped bytes whose note did
// not land whole-and-synced, and *fsync_failed distinguishing the
// C20 case: chunk fully written but fsync failed is NOT landed -
// *consumed is 0 and the caller requeues it whole (it may duplicate
// in the family if the cache landed after all; a duplicate is
// recoverable evidence, a silently accounted loss is not). `written`
// counts only landed+synced bytes, for the same reason.
bool write_out(int fd, const std::string& chunk, size_t lost,
               size_t* consumed, int* err, size_t* lost_left,
               bool* fsync_failed) {
    *consumed = 0;
    *err = 0;
    *lost_left = lost;
    *fsync_failed = false;
    size_t note_written = 0, note_len = 0;
    if (lost) {
        char note[96];
        const int k = snprintf(note, sizeof note, "sd-log: %zu bytes not written, the card was behind\n", lost);
        if (k > 0) {
            note_len = (size_t)k;
            while (note_written < note_len) {
                const ssize_t r = write(fd, note + note_written, note_len - note_written);
                if (r <= 0) {
                    if (r < 0 && errno == EINTR) continue;
                    *err = r < 0 ? errno : EIO;
                    *lost_left = note_lost_left(lost, note_written, note_len, false);
                    return false;
                }
                note_written += (size_t)r;
            }
        }
    }
    size_t w = 0;
    for (; w < chunk.size();) {
        const ssize_t r = write(fd, chunk.data() + w, chunk.size() - w);
        if (r <= 0) {
            if (r < 0 && errno == EINTR) continue;
            *err = r < 0 ? errno : EIO;
            *consumed = w;   // in the file, remainder requeued (as before)
            *lost_left = note_lost_left(lost, note_written, note_len, false);
            return false;
        }
        w += (size_t)r;
    }
    *consumed = w;
    if ((!chunk.empty() || lost) && sync_fd(fd, false) != 0) {
        *err = errno;
        *fsync_failed = true;
        *consumed = 0;       // never accounted landed (C20)
        *lost_left = note_lost_left(lost, note_written, note_len, false);
        return false;
    }
    *lost_left = note_lost_left(lost, note_written, note_len, true);
    written += note_written + w;
    return true;
}

void register_stub_failure();   // below; write_m held
void note_progress();           // below; write_m held

// Writing -> failed transition: close, clear the path so
// current_path() stops claiming, requeue what did not land ahead of
// newer pending text. Loud on the transition into failure; repeated
// stub failures are counted and said at the cap/recovery, not per
// cycle (run111 C18 - the cycle itself is bounded by backoff, and
// the loud lines with it). write_m held, m not held.
void fail_close(int fd, const std::string& chunk, size_t consumed, int err,
                size_t lost_left = 0, bool fsync_failed = false) {
    const bool first = state.stub_streak == 0;
    if (first) {
        if (fsync_failed)
            printf("sd-log: WARNING card fsync failed (%s) - SD LOG NOT WRITING, "
                   "chunk requeued whole (may duplicate if the cache landed), "
                   "closing and retrying, check card space/mount\n",
                   strerror(err));
        else
            printf("sd-log: WARNING card write failed (%s) - SD LOG NOT WRITING, "
                   "closing and retrying on the sync tick, check card space/mount\n",
                   strerror(err));
    }
    {
        std::lock_guard<std::mutex> lk(m);
        if (file_fd == fd) { file_fd = -1; path_now.clear(); }
        dropped += lost_left;
        const std::string rest = chunk.substr(consumed);
        if (rest.size() + pending.size() <= kMaxPending) pending = rest + pending;
        else dropped += rest.size();
    }
    close(fd);
    // A log that got real text down before failing is not a stub
    // cycle: reset the streak (recovery said in note_progress when
    // the threshold was crossed; here just don't back off).
    if (written.load() >= kStubProgressBytes) {
        state.stub_streak = 0;
        state.suppressed_failures = 0;
        state.cooldown_ms = state.backoff_cooldown_ms.load()
                                ? state.backoff_cooldown_ms.load() : kCooldownMs;
        state.next_open_at_ms = 0;
    } else {
        register_stub_failure();
    }
}

// One more consecutive stub failure (write-fail close of a log that
// barely landed, or a created file whose head write/fsync failed):
// set the reopen delay, and at the cycle cap prune the family to
// bound and say so loud once. write_m held.
void register_stub_failure() {
    state.stub_streak++;
    if (state.stub_streak > 1) state.suppressed_failures++;
    const int cooldown = state.backoff_cooldown_ms.load()
                             ? state.backoff_cooldown_ms.load()
                             : state.cooldown_ms;
    const int delay = reopen_delay_ms(state.stub_streak,
                                      state.backoff_base_ms.load(),
                                      cooldown, kStubCycleCap);
    state.next_open_at_ms = delay > 0 ? now_ms() + delay : 0;
    if (state.stub_streak >= kStubCycleCap) {
        // Bound reached: prune the family now (stubs included) so a
        // corrupting card cannot accumulate them, then hold reopen
        // for the cooldown - one probe after it. Loud transition.
        size_t gone = 0, orphans = 0;
        if (!log_dir.empty() && mounted_dir::on_mounted_partition(log_dir)) {
            const unsigned next = prune(log_dir, &gone, &orphans);
            state.pending_rotated += gone;
            state.pending_orphans += orphans;
            if (next > 0 && next - 1 > state.last_number)
                state.last_number = next - 1;
        }
        printf("sd-log: WARNING %u consecutive stub logs failed - SD LOG NOT "
               "WRITING, reopen held %d ms (one probe after), family pruned "
               "(%zu old, %zu orphan companions), check card space/mount\n",
               state.stub_streak, delay, gone, orphans);
        state.suppressed_failures = 0;
        // Next failed probe waits longer, bounded.
        if (!state.backoff_cooldown_ms.load())
            state.cooldown_ms = std::min(state.cooldown_ms * 2, kCooldownMaxMs);
    }
}

// A chunk landed and this log has real progress: the stub streak is
// over. Recovery is a transition, said loud if failures were
// suppressed. write_m held.
void note_progress() {
    if (state.stub_streak == 0) return;
    if (written.load() < kStubProgressBytes) return;
    printf("sd-log: card writing again after %u stub failure(s) "
           "(%u not said individually)\n",
           state.stub_streak, state.suppressed_failures);
    state.stub_streak = 0;
    state.suppressed_failures = 0;
    state.cooldown_ms = state.backoff_cooldown_ms.load()
                            ? state.backoff_cooldown_ms.load() : kCooldownMs;
    state.next_open_at_ms = 0;
}

void reader(int pipe_fd) {
    pthread_setname_np(pthread_self(), "sd-log-read");
    // Run 53: first enable can come from the OSD menu thread (FIFO 30
    // via configure_thread); the log threads must not inherit it -
    // the writer fsyncs every 2 s and would compete with the screen.
    { sched_param sp{}; pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp); }
    char buf[4096];
    for (;;) {
        const ssize_t n = read(pipe_fd, buf, sizeof buf);
        if (n <= 0) { if (n < 0 && errno == EINTR) continue; break; }
        reader_busy = true;
        if (const int stall = state.reader_stall_ms.exchange(0)) {
            struct timespec ts = {stall / 1000, (stall % 1000) * 1000000L};
            while (nanosleep(&ts, &ts) != 0 && errno == EINTR) {}
        }
        for (ssize_t w = 0; w < n;) {                     // the service's log first, as before
            const ssize_t r = write(out_fd, buf + w, (size_t)(n - w));
            if (r <= 0) { if (r < 0 && errno == EINTR) continue; break; }
            w += r;
        }
        std::lock_guard<std::mutex> lk(m);
        if (commanded) {   // held (capped) even while no log is open yet
            if (pending.size() + (size_t)n <= kMaxPending) pending.append(buf, (size_t)n);
            else dropped += (size_t)n;
        }
        reader_busy = false;
    }
}

enum class OpenResult { Opened, NotReady, CreatedButFailed };
OpenResult try_open(bool loud_fail);   // below; write_m held

// Rollover (run111 C19): this log reached the roll size. Say so in
// the old log, close it, prune-to-30 and open the next numbered log
// at once; companions follow current_path() to the new name. If the
// new open is NotReady (floor/mount), pending is held and the sync
// tick retries with the prune still armed. write_m held, fd open.
void roll_log(int fd) {
    char note[160];
    const int k = snprintf(note, sizeof note,
                           "sd-log: rolling to a new log at %zu bytes "
                           "(roll size %zu, bench-tunable)\n",
                           written.load(), state.roll_bytes.load());
    size_t consumed = 0, lost_left = 0;
    int err = 0;
    bool fsync_failed = false;
    const std::string chunk(note, k > 0 ? (size_t)k : 0);
    if (!write_out(fd, chunk, 0, &consumed, &err, &lost_left, &fsync_failed)) {
        fail_close(fd, chunk, consumed, err, lost_left, fsync_failed);
        return;
    }
    printf("%s", note);
    {
        std::lock_guard<std::mutex> lk(m);
        if (file_fd == fd) { file_fd = -1; path_now.clear(); }
    }
    close(fd);
    state.prune_next_open = true;
    if (try_open(false) == OpenResult::CreatedButFailed)
        register_stub_failure();
}

void writer() {
    pthread_setname_np(pthread_self(), "sd-log-write");
    { sched_param sp{}; pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp); }  // see reader()
    for (;;) {
        {
            std::unique_lock<std::mutex> lk(m);
            cv.wait_for(lk, std::chrono::milliseconds(state.sync_ms.load()));
        }
        std::lock_guard<std::mutex> wl(write_m);
        if (!commanded) continue;
        // Commanded on but no log (card absent at enable, or closed
        // after a write failure): retry the open on this existing sync
        // tick, unless stub-cycle backoff is holding it (C18).
        // Failures stay quiet - the fault was said loud at the
        // transition into it; success says so in try_open.
        if (file_fd < 0) {
            if (now_ms() < state.next_open_at_ms.load()) continue;
            if (try_open(false) == OpenResult::CreatedButFailed)
                register_stub_failure();
            if (file_fd < 0) continue;
        }
        std::string chunk;
        size_t lost = 0;
        int fd;
        {
            std::lock_guard<std::mutex> lk(m);
            chunk.swap(pending);
            lost = dropped; dropped = 0;
            fd = file_fd;
        }
        if (fd < 0) continue;   // turned off between the checks
        size_t consumed = 0, lost_left = 0;
        int err = 0;
        bool fsync_failed = false;
        if (!write_out(fd, chunk, lost, &consumed, &err, &lost_left,
                       &fsync_failed)) {
            fail_close(fd, chunk, consumed, err, lost_left, fsync_failed);
            continue;
        }
        note_progress();
        if (should_roll(written.load(), state.roll_bytes.load()))
            roll_log(fd);
    }
}

// stdout and stderr through a pipe: once, at the first log. A partial
// failure restores BOTH originals (run111 C23): stdout redirected to
// a pipe with no reader would eat all output and eventually block
// whoever prints - worse than no SD log.
bool redirect() {
    if (out_fd >= 0) return true;
    const int fail_step = state.redirect_fail_step.load();
    int p[2];
    if (fail_step == 1 || pipe2(p, O_CLOEXEC) != 0) {
        if (!state.redirect_warned) {
            state.redirect_warned = true;
            printf("sd-log: WARNING cannot redirect the output - SD LOG NOT WRITING\n");
        }
        return false;
    }
    fflush(stdout); fflush(stderr);
    const int saved_out = fcntl(STDOUT_FILENO, F_DUPFD_CLOEXEC, 0);
    const int saved_err = fcntl(STDERR_FILENO, F_DUPFD_CLOEXEC, 0);
    const bool out_ok = saved_out >= 0 && fail_step != 2 &&
                        dup2(p[1], STDOUT_FILENO) >= 0;
    const bool err_ok = out_ok && saved_err >= 0 && fail_step != 3 &&
                        dup2(p[1], STDERR_FILENO) >= 0;
    if (!out_ok || !err_ok) {
        // Restore whichever half landed, close everything we made.
        if (saved_out >= 0) dup2(saved_out, STDOUT_FILENO);
        if (saved_err >= 0) dup2(saved_err, STDERR_FILENO);
        if (saved_out >= 0) close(saved_out);
        if (saved_err >= 0) close(saved_err);
        close(p[0]); close(p[1]);
        if (!state.redirect_warned) {
            state.redirect_warned = true;
            printf("sd-log: WARNING cannot redirect the output - SD LOG NOT WRITING\n");
        }
        return false;
    }
    out_fd = saved_out;
    close(saved_err);
    close(p[1]);
    pipe_fd = p[0];
    std::thread(reader, p[0]).detach();
    return true;
}

}  // namespace

void init(const std::string& dir) {
    std::lock_guard<std::mutex> wl(write_m);
    log_dir = dir;
}

namespace {
// Mount identity now (C22): st_dev of the log dir + f_type of its
// filesystem. False if it cannot be read (treated as no evidence,
// not as a change).
bool mount_identity(unsigned long long* dev, unsigned long* type) {
    if (state.identity_override_on.load()) {
        *dev = state.identity_override_dev.load();
        *type = state.identity_override_type.load();
        return true;
    }
    struct stat st {};
    struct statvfs vfs {};
    if (stat(log_dir.c_str(), &st) != 0 ||
        statvfs(log_dir.c_str(), &vfs) != 0)
        return false;
    *dev = (unsigned long long)st.st_dev;
    *type = (unsigned long)vfs.f_type;
    return true;
}

// One open attempt: mount check, identity recheck, prune, floor,
// create, head, dir sync. write_m held, commanded on, no log open.
// loud_fail says why not (the commanded transition); writer retries
// pass false so a missing card does not spam every sync tick.
// Success is always loud - it is the fail -> writing transition, and
// the line lands in the new log. CreatedButFailed (a file was made
// and its head did not land) feeds the stub-cycle bound; NotReady
// (no mount, no space, no redirect) creates nothing and retries
// quietly at tick rate, as a late card insert should.
OpenResult try_open(bool loud_fail) {
    if (log_dir.empty()) {
        if (loud_fail)
            printf("sd-log: WARNING no log directory set - SD LOG NOT WRITING, RAM only\n");
        return OpenResult::NotReady;
    }
    // Redirect first: if it cannot, no log file is created for a log
    // nothing can reach (and retries do not churn files on the card).
    if (!redirect()) return OpenResult::NotReady;
    // The partition, not the mount point S35dvrpart makes in any case: a
    // directory on the same device as its parent is not mounted (as the DVR
    // checks it).
    if (!mounted_dir::on_mounted_partition(log_dir) ||
        !mounted_dir::ensure_dir(log_dir)) {
        if (loud_fail)
            printf("sd-log: WARNING %s is not a mounted recordings partition - SD LOG NOT WRITING, RAM only, check card mount (retrying)\n", log_dir.c_str());
        return OpenResult::NotReady;
    }
    // Mount identity (run111 C22): a card pulled and another (or the
    // same, remounted) inserted while not writing must not silently
    // continue the old card's numbering/retention assumptions. A
    // change is loud, adopted, and prunes the new card's family to
    // bound. First open records it without a word.
    unsigned long long dev = 0;
    unsigned long type = 0;
    const bool have_id = mount_identity(&dev, &type);
    if (have_id && state.have_identity &&
        (dev != state.identity_dev || type != state.identity_type)) {
        printf("sd-log: WARNING mount identity changed (dev %llu type 0x%lx "
               "-> dev %llu type 0x%lx) - card swapped or remounted, "
               "adopting and pruning the family\n",
               state.identity_dev, state.identity_type, dev, type);
        state.identity_dev = dev;
        state.identity_type = type;
        state.prune_next_open = true;
    }
    unsigned number;
    if (!state.pruned_this_enable || state.prune_next_open) {
        size_t gone = 0, orphans = 0;
        number = prune(log_dir, &gone, &orphans);
        state.pruned_this_enable = true;
        state.prune_next_open = false;
        state.pending_rotated += gone;    // survives a floor fail (C26)
        state.pending_orphans += orphans;
        // Reserve the pruned number even if this open fails:
        // a retry must reuse it, not restart at #1 and have
        // the next rotation delete the newest log as oldest.
        state.last_number = number - 1;
    } else {
        // Reopen: no rotation (adversarial N1), but rescan the numbers
        // (run110): the card may have been swapped while not writing,
        // and last_number+1 on a card whose logs run higher would make
        // this newest log the oldest by number at the next rotation.
        number = state.last_number + 1;
        const auto logs = existing_logs(log_dir);
        if (!logs.empty()) number = std::max(number, logs.back().first + 1);
    }
    // Room first, as REC start purges then checks (run110): a card
    // without a pending buffer's worth free gets no stub log and no
    // open/fail loud cycle; the sync tick retries quietly until space
    // is freed. After prune, so rotation's freed space counts.
    {
        struct statvfs space {};
        const size_t free_bytes = statvfs(log_dir.c_str(), &space) == 0
            ? (size_t)space.f_bavail * (size_t)space.f_frsize : 0;
        if (free_bytes < state.min_free.load()) {
            if (loud_fail)
                printf("sd-log: WARNING %s has only %zu bytes free - SD LOG NOT WRITING, RAM only, check card space (retrying)\n",
                       log_dir.c_str(), free_bytes);
            return OpenResult::NotReady;
        }
    }
    // Named as the recordings are (DVR::format_timestamped_filename: local
    // time, fpvOS_YYYYMMDD_HHMMSS), so a flight's log sorts with its videos.
    // A name already there gets _1, _2...: with the clock reset (see
    // log_number), two boots reach this at the same second.
    char stamp[32];
    const time_t now = time(nullptr);
    struct tm lt;
    localtime_r(&now, &lt);
    strftime(stamp, sizeof stamp, "%Y%m%d_%H%M%S", &lt);
    std::string path;
    int fd = -1;
    for (int k = 0; k < 100 && fd < 0; k++) {
        path = log_dir + "/fpvOS_" + stamp + (k ? "_" + std::to_string(k) : "") + ".log";
        fd = open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_APPEND | O_CLOEXEC, 0644);
        if (fd < 0 && errno != EEXIST) break;
    }
    if (fd < 0) {
        if (loud_fail)
            printf("sd-log: WARNING cannot open %s: %s - SD LOG NOT WRITING, RAM only (retrying)\n",
                   path.c_str(), strerror(errno));
        return OpenResult::NotReady;
    }
    const size_t rotated = state.pending_rotated;
    const size_t orphans = state.pending_orphans;
    size_t head_bytes = 0;
    {
        char head[256];
        int k = snprintf(head, sizeof head,
                         "sd-log: log #%u on this card (rotation deleted %zu old, newest %zu kept)\n",
                         number, rotated, kKeep);
        if (k > 0 && orphans > 0)
            k += snprintf(head + k, sizeof head - (size_t)k,
                          "sd-log: swept %zu orphan companion(s) whose log was gone\n",
                          orphans);
        // Head-write failure is a failed open, checked (run104 L22):
        // a log whose first line cannot land is not writing.
        bool head_ok = k > 0;
        for (int w = 0; head_ok && w < k;) {
            const ssize_t r = write(fd, head + w, (size_t)(k - w));
            if (r <= 0) {
                if (r < 0 && errno == EINTR) continue;
                head_ok = false;
                if (loud_fail)
                    printf("sd-log: WARNING head write to %s failed (%s) - SD LOG NOT WRITING, RAM only (retrying)\n",
                           path.c_str(), r < 0 ? strerror(errno) : "short write");
            } else w += (int)r;
        }
        if (head_ok) head_bytes = (size_t)k;
        // And synced before "writing" is claimed (run110): until the
        // first writer tick the head - the log's number, which rotation
        // orders by - was page cache only, and a power cut in that
        // window left an unnumbered log rotation deletes first.
        if (head_ok && sync_fd(fd, false) != 0) {
            head_ok = false;
            if (loud_fail)
                printf("sd-log: WARNING head sync to %s failed (%s) - SD LOG NOT WRITING, RAM only (retrying)\n",
                       path.c_str(), strerror(errno));
        }
        if (!head_ok) { close(fd); unlink(path.c_str()); return OpenResult::CreatedButFailed; }
    }
    // The name itself durable, once (C21): without the directory
    // sync a power cut can keep the data and lose the entry. A
    // failure is loud in sync_dir but does not un-claim writing -
    // the log is open and syncing; only its name is at risk.
    sync_dir(log_dir);
    written = head_bytes;
    state.last_number = number;
    state.pending_rotated = 0;
    state.pending_orphans = 0;
    if (have_id && !state.have_identity) {
        state.have_identity = true;
        state.identity_dev = dev;
        state.identity_type = type;
    }
    {
        std::lock_guard<std::mutex> lk(m);
        file_fd = fd;
        path_now = path;
    }
    printf("sd-log: this log is also in %s (HUD > Debug Info is on, rotation deleted %zu old)\n",
           path.c_str(), rotated);
    return OpenResult::Opened;
}
long wait_drained(int fd, int ms);   // below, with flush()
}  // namespace

void set_enabled(bool on) {
    std::lock_guard<std::mutex> wl(write_m);
    if (!on) {
        // The reader first (run110): text already printed sits in the
        // pipe until the reader moves it to pending, and swapping
        // pending without draining lost the tail - in the host repro
        // every line printed since enable, the "this log is also in"
        // line included, 19 rounds in 20. Bounded as flush() bounds
        // it; commanded stays on while draining so the reader holds
        // what it moves. (Stdio's own buffer is the caller's: ascent
        // line-buffers stdout, stderr is unbuffered.)
        if (commanded && pipe_fd >= 0) {
            const long queued = wait_drained(pipe_fd, 300);
            if (queued >= 0) {
                // Drain timeout (run111 C23): was silent - the tail
                // it failed to move was lost uncounted. Counted and
                // loud now; the bytes stay in the pipe for the
                // service log but will not reach the card log.
                state.drain_timeouts++;
                printf("sd-log: WARNING reader drain timed out turning off - "
                       "%ld byte(s) still in the pipe will not reach the "
                       "card log\n", queued);
                fflush(stdout);   // loud means out, not stdio-buffered
            }
        }
        // What is pending goes to the card, then the log is closed.
        int fd;
        std::string chunk;
        size_t lost;
        bool was_commanded;
        {
            std::lock_guard<std::mutex> lk(m);
            was_commanded = commanded.exchange(false);
            state.pruned_this_enable = false;
            state.prune_next_open = false;
            // A user toggle is an intervention: stub backoff resets.
            state.stub_streak = 0;
            state.suppressed_failures = 0;
            state.next_open_at_ms = 0;
            fd = file_fd; file_fd = -1;
            path_now.clear();
            chunk.swap(pending);
            lost = dropped; dropped = 0;
        }
        if (!was_commanded && fd < 0) return;
        if (fd < 0) {
            // Held text is discarded here; say how much (run110: it
            // was swapped out and dropped without a word).
            printf("sd-log: off (HUD > Debug Info), was commanded ON but NOT WRITING - no log was open, %zu held bytes and %zu dropped bytes discarded\n",
                   chunk.size(), lost);
            return;
        }
        char kOff[128];
        snprintf(kOff, sizeof kOff, "sd-log: off (HUD > Debug Info), %zu bytes this log\n",
                 written.load());
        chunk += kOff;
        size_t consumed = 0, lost_left = 0;
        int err = 0;
        bool fsync_failed = false;
        if (!write_out(fd, chunk, lost, &consumed, &err, &lost_left,
                       &fsync_failed))
            printf("sd-log: WARNING card %s failed (%s) on close - log truncated (%zu of %zu bytes landed, %zu dropped bytes un-noted), check card space/mount\n",
                   fsync_failed ? "fsync" : "write", strerror(err),
                   consumed, chunk.size(), lost_left);
        close(fd);
        printf("%s", kOff);
        return;
    }
    bool was_commanded;
    {
        std::lock_guard<std::mutex> lk(m);
        was_commanded = commanded.exchange(true);
        if (file_fd >= 0) return;
    }
    if (!writer_started.exchange(true)) std::thread(writer).detach();
    // Redirect even if the card is absent: output still reaches the
    // service log through the reader, and pending text is held for the
    // log the writer's retry opens when a card appears.
    redirect();
    // Re-applying settings while already commanded must not defeat
    // the stub-cycle backoff; a fresh toggle resets it in the off path.
    if (was_commanded && now_ms() < state.next_open_at_ms.load()) return;
    if (try_open(!was_commanded) == OpenResult::CreatedButFailed)
        register_stub_failure();
}

std::string current_path() {
    std::lock_guard<std::mutex> lk(m);
    return file_fd >= 0 ? path_now : std::string();
}

bool enabled() { return commanded.load(); }
bool writing() { return file_fd.load() >= 0; }

void restore_output() {
    const int fd = out_fd;
    if (fd < 0) return;
    dup2(fd, STDOUT_FILENO);
    dup2(fd, STDERR_FILENO);
}

namespace {
void sleep_ms(int ms) {
    struct timespec ts = {0, ms * 1000000L};
    while (nanosleep(&ts, &ts) != 0 && errno == EINTR) {}
}

// Until the reader has passed on all that is in the pipe, or ms are up.
// Idle twice in a row: it may have read a chunk and not yet said so.
// Returns -1 drained, else bytes still queued at the timeout (C23).
long wait_drained(int fd, int ms) {
    bool was_idle = false;
    int queued = 0;
    for (int t = 0; t < ms; t += 5) {
        queued = 0;
        const bool idle = ioctl(fd, FIONREAD, &queued) == 0 && queued == 0 && !reader_busy;
        if (idle && was_idle) return -1;
        was_idle = idle;
        sleep_ms(5);
    }
    if (ioctl(fd, FIONREAD, &queued) != 0) queued = 0;
    return queued;
}
}  // namespace

void flush(bool may_wait) {
    const int rd = pipe_fd;
    if (rd < 0) return;   // never on
    if (may_wait) { fflush(stdout); fflush(stderr); }
    const long queued = wait_drained(rd, may_wait ? 300 : 100);
    if (may_wait && queued >= 0) {
        state.drain_timeouts++;
        printf("sd-log: WARNING reader drain timed out on flush - %ld "
               "byte(s) still in the pipe may not reach the card log\n",
               queued);
        fflush(stdout);
    }
    std::unique_lock<std::mutex> wl(write_m, std::defer_lock);
    if (may_wait) {
        wl.lock();
    } else {
        // The writer holds it only while it writes a chunk: a moment, unless
        // it is the thread that crashed.
        for (int t = 0; t < 100 && !wl.try_lock(); t += 5) sleep_ms(5);
        if (!wl.owns_lock()) return;
    }
    std::unique_lock<std::mutex> lk(m, std::defer_lock);
    if (may_wait) lk.lock();
    else if (!lk.try_lock()) return;
    const int fd = file_fd;
    if (fd < 0) return;
    if (may_wait) {
        std::string chunk;
        chunk.swap(pending);
        const size_t lost = dropped;
        dropped = 0;
        lk.unlock();
        size_t consumed = 0, lost_left = 0;
        int err = 0;
        bool fsync_failed = false;
        if (!write_out(fd, chunk, lost, &consumed, &err, &lost_left,
                       &fsync_failed)) {
            fail_close(fd, chunk, consumed, err, lost_left, fsync_failed);
            wait_drained(rd, 300);   // loud line reaches the service log before exec/exit
        } else {
            note_progress();
            // No rollover on the exit path: the process is leaving,
            // and a fresh empty log would claim a flight that ended.
        }
        return;
    }
    // No allocation here: the text as it is, then nothing pending.
    for (size_t w = 0; w < pending.size();) {
        const ssize_t r = write(fd, pending.data() + w, pending.size() - w);
        if (r <= 0) { if (r < 0 && errno == EINTR) continue; break; }
        w += (size_t)r;
    }
    pending.clear();
    sync_fd(fd, false);
}

void crash_fds(int* out, int* card) {
    const int o = out_fd;
    *out = o >= 0 ? o : STDERR_FILENO;
    *card = file_fd;
}

namespace testing {
void set_roll_bytes(size_t bytes) { state.roll_bytes = bytes; }
void set_sync_ms(int ms) { state.sync_ms = ms; }
void set_backoff_ms(int base_ms, int cooldown_ms) {
    state.backoff_base_ms = base_ms;
    state.backoff_cooldown_ms = cooldown_ms;
    state.cooldown_ms = cooldown_ms;
}
void set_min_free(size_t bytes) { state.min_free = bytes; }
void set_fsync_hook(FsyncHook hook) { state.fsync_hook = hook; }
void set_redirect_fail_step(int step) { state.redirect_fail_step = step; }
void set_reader_stall_ms(int ms) { state.reader_stall_ms = ms; }
unsigned drain_timeouts() { return state.drain_timeouts.load(); }
void set_mount_identity_override(bool on, unsigned long long dev,
                                 unsigned long type) {
    state.identity_override_dev = dev;
    state.identity_override_type = type;
    state.identity_override_on = on;
}
}  // namespace testing

}  // namespace sd_log
