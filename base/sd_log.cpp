#include "base/sd_log.hpp"
#include "base/mounted_dir.hpp"

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstdio>
#include <cerrno>
#include <cstring>
#include <ctime>
#include <dirent.h>
#include <fcntl.h>
#include <mutex>
#include <pthread.h>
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
    std::atomic<size_t> written{0};   // bytes onto the card, this log
    // Commanded (Debug Info on) vs writing (file_fd >= 0): run104 L22.
    // Commanded with no fd is the fault state the writer retries out of.
    std::atomic<bool> commanded{false};
    std::atomic<bool> writer_started{false};
    bool redirect_warned = false;     // under write_m
    // Rotation once per commanded-on period (adversarial N1):
    // write-fail/reopen cycles on a full card must not prune
    // one retained log per cycle and eat the history.
    bool pruned_this_enable = false;  // under write_m
    unsigned last_number = 0;         // under write_m
    std::mutex write_m;  // one writer on the card at a time (the thread, or turning off)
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

// The logs in dir, oldest first by number (unnumbered ones first, by name).
std::vector<std::pair<unsigned, std::string>> existing_logs(const std::string& dir) {
    std::vector<std::pair<unsigned, std::string>> logs;
    DIR* d = opendir(dir.c_str());
    if (!d) return logs;
    while (struct dirent* e = readdir(d)) {
        const std::string n = e->d_name;
        // A streamed air sidecar (<log>.air.log) also starts fpvOS_
        // and ends .log, but it is not a log: its head is an air-log
        // marker, so it numbered #0, sorted oldest, and rotation
        // pruned the newest flight's sidecar first while counting
        // it against retention (run110 verifier). Sidecars leave
        // only with their own log, in prune() below.
        const bool sidecar =
            n.size() > 8 && n.compare(n.size() - 8, 8, ".air.log") == 0;
        if (!sidecar && n.rfind("fpvOS_", 0) == 0 && n.size() > 4 &&
            n.compare(n.size() - 4, 4, ".log") == 0)
            logs.emplace_back(log_number(dir + "/" + n), n);
    }
    closedir(d);
    std::sort(logs.begin(), logs.end());
    return logs;
}

// The newest kKeep - 1 stay, the one about to be made is the kKeep-th.
// Its number.
unsigned prune(const std::string& dir, size_t* gone_out) {
    *gone_out = 0;
    const auto logs = existing_logs(dir);
    const unsigned next = logs.empty() ? 1 : logs.back().first + 1;
    // Run 49: rotation was silent - a missing old log read as never written.
    // Said in the new log's head + the enable line (printf here would not
    // reach the card: the pipe is not redirected / file_fd not set yet).
    // Run110: counted only where the unlink landed - a failed removal
    // claimed as deleted is the same lie in the other direction.
    for (size_t i = 0; i < prune_count(logs.size(), kKeep); i++) {
        const std::string& n = logs[i].second;
        if (unlink((dir + "/" + n).c_str()) != 0) continue;
        (*gone_out)++;
        // Its per-frame radio log and streamed air log with it
        // (run110: sidecars are ≤16 MiB each and must not outlive
        // retention) - only once the log itself is gone: companions
        // of a log whose unlink failed are that log's evidence,
        // not orphans to sweep.
        unlink((dir + "/" + n.substr(0, n.size() - 4) + ".frames.csv").c_str());
        unlink((dir + "/" + n + ".air.log").c_str());
    }
    return next;
}

// Writes chunk (and the dropped-bytes note) and fsyncs. False on any
// write/fsync failure, with *consumed chunk bytes that did land, *err
// the errno and *lost_left dropped bytes whose note did not land: the
// caller says the transition loud, closes, and requeues the rest and
// the un-noted loss - a full/removed card must not silently discard
// forever (run104 L22; before, warn-once and every later chunk was
// dropped; run110: the note itself was the one loss never requeued).
bool write_out(int fd, const std::string& chunk, size_t lost,
               size_t* consumed, int* err, size_t* lost_left) {
    *consumed = 0;
    *err = 0;
    *lost_left = lost;
    if (lost) {
        char note[96];
        const int k = snprintf(note, sizeof note, "sd-log: %zu bytes not written, the card was behind\n", lost);
        if (k > 0) {
            for (int w = 0; w < k;) {
                const ssize_t r = write(fd, note + w, (size_t)(k - w));
                if (r <= 0) {
                    if (r < 0 && errno == EINTR) continue;
                    *err = r < 0 ? errno : EIO;
                    return false;
                }
                w += (int)r;
            }
            *lost_left = 0;   // the note landed; only the chunk can fail now
        }
    }
    for (size_t w = 0; w < chunk.size();) {
        const ssize_t r = write(fd, chunk.data() + w, chunk.size() - w);
        if (r <= 0) {
            if (r < 0 && errno == EINTR) continue;
            *err = r < 0 ? errno : EIO;
            *consumed = w;
            return false;
        }
        w += (size_t)r;
        written += (size_t)r;
        *consumed = w;
    }
    if ((!chunk.empty() || lost) && fsync(fd) != 0) {
        *err = errno;
        return false;
    }
    return true;
}

// Writing -> failed transition, loud once per failure (the next failure
// is a new log's, after a reopen): say it, close, clear the path so
// current_path() stops claiming, requeue what did not land ahead of
// newer pending text. write_m held, m not held.
void fail_close(int fd, const std::string& chunk, size_t consumed, int err,
                size_t lost_left = 0) {
    printf("sd-log: WARNING card write failed (%s) - SD LOG NOT WRITING, "
           "closing and retrying on the sync tick, check card space/mount\n",
           strerror(err));
    {
        std::lock_guard<std::mutex> lk(m);
        if (file_fd == fd) { file_fd = -1; path_now.clear(); }
        dropped += lost_left;
        const std::string rest = chunk.substr(consumed);
        if (rest.size() + pending.size() <= kMaxPending) pending = rest + pending;
        else dropped += rest.size();
    }
    close(fd);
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

bool try_open(bool loud_fail);   // below; write_m held

void writer() {
    pthread_setname_np(pthread_self(), "sd-log-write");
    { sched_param sp{}; pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp); }  // see reader()
    for (;;) {
        {
            std::unique_lock<std::mutex> lk(m);
            cv.wait_for(lk, std::chrono::milliseconds(kSyncMs));
        }
        std::lock_guard<std::mutex> wl(write_m);
        if (!commanded) continue;
        // Commanded on but no log (card absent at enable, or closed
        // after a write failure): retry the open on this existing sync
        // tick. Failures stay quiet - the fault was said loud at the
        // transition into it; success says so in try_open.
        if (file_fd < 0 && !try_open(false)) continue;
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
        if (!write_out(fd, chunk, lost, &consumed, &err, &lost_left))
            fail_close(fd, chunk, consumed, err, lost_left);
    }
}

// stdout and stderr through a pipe: once, at the first log.
bool redirect() {
    if (out_fd >= 0) return true;
    int p[2];
    if (pipe2(p, O_CLOEXEC) != 0) return false;
    fflush(stdout); fflush(stderr);
    const int fd = fcntl(STDOUT_FILENO, F_DUPFD_CLOEXEC, 0);   // not for children
    if (fd < 0 || dup2(p[1], STDOUT_FILENO) < 0 || dup2(p[1], STDERR_FILENO) < 0) {
        if (!state.redirect_warned) {
            state.redirect_warned = true;
            printf("sd-log: WARNING cannot redirect the output - SD LOG NOT WRITING\n");
        }
        return false;
    }
    out_fd = fd;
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
// One open attempt: mount check, prune, create, head, redirect.
// write_m held, commanded on, no log open. loud_fail says why not (the
// commanded transition); writer retries pass false so a missing card
// does not spam every sync tick. Success is always loud - it is the
// fail -> writing transition, and the line lands in the new log.
bool try_open(bool loud_fail) {
    if (log_dir.empty()) {
        if (loud_fail)
            printf("sd-log: WARNING no log directory set - SD LOG NOT WRITING, RAM only\n");
        return false;
    }
    // Redirect first: if it cannot, no log file is created for a log
    // nothing can reach (and retries do not churn files on the card).
    if (!redirect()) return false;
    // The partition, not the mount point S35dvrpart makes in any case: a
    // directory on the same device as its parent is not mounted (as the DVR
    // checks it).
    if (!mounted_dir::on_mounted_partition(log_dir) ||
        !mounted_dir::ensure_dir(log_dir)) {
        if (loud_fail)
            printf("sd-log: WARNING %s is not a mounted recordings partition - SD LOG NOT WRITING, RAM only, check card mount (retrying)\n", log_dir.c_str());
        return false;
    }
    size_t rotated = 0;
    unsigned number;
    if (!state.pruned_this_enable) {
        number = prune(log_dir, &rotated);
        state.pruned_this_enable = true;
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
        if (free_bytes < kMinFree) {
            if (loud_fail)
                printf("sd-log: WARNING %s has only %zu bytes free - SD LOG NOT WRITING, RAM only, check card space (retrying)\n",
                       log_dir.c_str(), free_bytes);
            return false;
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
        return false;
    }
    {
        char head[128];
        const int k = snprintf(head, sizeof head,
                               "sd-log: log #%u on this card (rotation deleted %zu old, newest %zu kept)\n",
                               number, rotated, kKeep);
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
        // And synced before "writing" is claimed (run110): until the
        // first writer tick the head - the log's number, which rotation
        // orders by - was page cache only, and a power cut in that
        // window left an unnumbered log rotation deletes first.
        if (head_ok && fsync(fd) != 0) {
            head_ok = false;
            if (loud_fail)
                printf("sd-log: WARNING head sync to %s failed (%s) - SD LOG NOT WRITING, RAM only (retrying)\n",
                       path.c_str(), strerror(errno));
        }
        if (!head_ok) { close(fd); unlink(path.c_str()); return false; }
    }
    written = 0;
    state.last_number = number;
    {
        std::lock_guard<std::mutex> lk(m);
        file_fd = fd;
        path_now = path;
    }
    printf("sd-log: this log is also in %s (HUD > Debug Info is on, rotation deleted %zu old)\n",
           path.c_str(), rotated);
    return true;
}
void wait_drained(int fd, int ms);   // below, with flush()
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
        if (commanded && pipe_fd >= 0) wait_drained(pipe_fd, 300);
        // What is pending goes to the card, then the log is closed.
        int fd;
        std::string chunk;
        size_t lost;
        bool was_commanded;
        {
            std::lock_guard<std::mutex> lk(m);
            was_commanded = commanded.exchange(false);
            state.pruned_this_enable = false;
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
        if (!write_out(fd, chunk, lost, &consumed, &err, &lost_left))
            printf("sd-log: WARNING card write failed (%s) on close - log truncated (%zu of %zu bytes landed, %zu dropped bytes un-noted), check card space/mount\n",
                   strerror(err), consumed, chunk.size(), lost_left);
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
    try_open(!was_commanded);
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
void wait_drained(int fd, int ms) {
    bool was_idle = false;
    for (int t = 0; t < ms; t += 5) {
        int queued = 0;
        const bool idle = ioctl(fd, FIONREAD, &queued) == 0 && queued == 0 && !reader_busy;
        if (idle && was_idle) return;
        was_idle = idle;
        sleep_ms(5);
    }
}
}  // namespace

void flush(bool may_wait) {
    const int rd = pipe_fd;
    if (rd < 0) return;   // never on
    if (may_wait) { fflush(stdout); fflush(stderr); }
    wait_drained(rd, may_wait ? 300 : 100);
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
        if (!write_out(fd, chunk, lost, &consumed, &err, &lost_left)) {
            fail_close(fd, chunk, consumed, err, lost_left);
            wait_drained(rd, 300);   // loud line reaches the service log before exec/exit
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
    fsync(fd);
}

void crash_fds(int* out, int* card) {
    const int o = out_fd;
    *out = o >= 0 ? o : STDERR_FILENO;
    *card = file_fd;
}

}  // namespace sd_log
