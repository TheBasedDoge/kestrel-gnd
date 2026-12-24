// Test of base/sd_log.cpp: the log reaches the card and is closed when turned
// off, a process using it exits cleanly with its threads still running, and
// the logs kept are the newest by their number, not by the clock.
// Before sd_log's shared state was made never to be destroyed, exit() tore it
// down under them: depending on the order static destructors ran in, the
// writer swapped a freed string (heap corruption, SIGABRT in sd-log-write,
// as kestrel-gnd did on a VRX Pro) or exit() and the writer deadlocked on the
// destroyed condition variable and mutex (a hang). Run against the old code,
// this test aborts in both rounds.
//
// Each case runs in a child, as sd_log takes over the process's stdout. The
// "card" is a tmpfs mount (/dev/shm, /tmp or /run, whichever is a mount
// point), since sd_log only writes to a mounted partition.
//   g++ -std=c++17 -I. -pthread -o sd_log_test base/sd_log.cpp tools/test/sd_log_test.cpp && ./sd_log_test
// base/sd_log.cpp first on the link line: the order that took the old code
// down every time.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <fcntl.h>
#include <csignal>
#include <sched.h>
#include <set>
#include <string>
#include <vector>
#include <sys/file.h>
#include <sys/mount.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include "base/frame_log.hpp"
#include "base/sd_log.hpp"

static int fails;
static int checks;
static int skips;
#define CHECK(c) do { checks++; if (!(c)) { fails++; std::printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)
// Run111 C23: a skipped case is a hole in the gate's population, not a
// pass. Skips print, count, appear in the suite summary, and fail the
// suite unless SD_LOG_TEST_ALLOW_SKIP=1 was set explicitly.
#define SKIP(...) do { skips++; std::printf("SKIP: "); std::printf(__VA_ARGS__); std::printf("\n"); } while (0)

// A directory that is the root of its own mount, as sd_log requires.
static std::string mounted_dir() {
    for (const char *d : {"/dev/shm", "/tmp", "/run"}) {
        struct stat st, parent;
        const std::string up = std::string(d) + "/..";
        if (stat(d, &st) == 0 && S_ISDIR(st.st_mode) && stat(up.c_str(), &parent) == 0 &&
            parent.st_dev != st.st_dev && access(d, W_OK) == 0)
            return d;
    }
    return "";
}

static std::set<std::string> logs_in(const std::string &dir) {
    std::set<std::string> out;
    if (DIR *d = opendir(dir.c_str())) {
        while (struct dirent *e = readdir(d)) {
            const std::string n = e->d_name;
            const bool sidecar =
                n.size() > 8 && n.compare(n.size() - 8, 8, ".air.log") == 0;
            if (!sidecar && n.rfind("fpvOS_", 0) == 0 && n.size() > 4 &&
                n.compare(n.size() - 4, 4, ".log") == 0)
                out.insert(n);
        }
        closedir(d);
    }
    return out;
}

static std::string read_file(const std::string &path) {
    std::string s;
    if (FILE *f = fopen(path.c_str(), "r")) {
        char buf[4096];
        size_t n;
        while ((n = fread(buf, 1, sizeof buf, f)) > 0) s.append(buf, n);
        fclose(f);
    }
    return s;
}

// Runs fn in a child; its exit status (or 128 + the signal that killed it).
// A child still there after 20 s is stuck and is killed by its alarm.
template <class F> static int in_child(F fn) {
    fflush(stdout);
    const pid_t pid = fork();
    if (pid == 0) { alarm(20); fn(); exit(0); }
    int st = 0;
    waitpid(pid, &st, 0);
    return WIFSIGNALED(st) ? 128 + WTERMSIG(st) : WEXITSTATUS(st);
}

// Like in_child, but fn's return is the child's exit code, so a child
// can assert on sd_log's status API from inside.
template <class F> static int in_child_rc(F fn) {
    fflush(stdout);
    const pid_t pid = fork();
    if (pid == 0) { alarm(30); _exit(fn()); }
    int st = 0;
    waitpid(pid, &st, 0);
    return WIFSIGNALED(st) ? 128 + WTERMSIG(st) : WEXITSTATUS(st);
}

// Poll pred every 100 ms for up to ~8 s (several 2 s sync ticks).
template <class F> static bool wait_for(F pred) {
    for (int i = 0; i < 80; i++) {
        if (pred()) return true;
        usleep(100 * 1000);
    }
    return pred();
}

// The log is written to the card, synced while on, and closed when off.
static void test_log_reaches_card(const std::string &dir) {
    const std::set<std::string> before = logs_in(dir);
    const int r = in_child([&] {
        sd_log::init(dir);
        sd_log::set_enabled(true);
        for (int i = 0; i < 50; i++) printf("sd_log_test line %d\n", i);
        fflush(stdout);
        usleep(2600 * 1000);                     // one 2 s sync
        sd_log::set_enabled(false);
        _exit(0);                                // nothing more through the pipe
    });
    CHECK(r == 0);
    std::set<std::string> made;
    for (const std::string &n : logs_in(dir)) if (!before.count(n)) made.insert(n);
    CHECK(made.size() == 1);
    for (const std::string &n : made) {
        const std::string text = read_file(dir + "/" + n);
        CHECK(text.find("sd-log: this log is also in") != std::string::npos);
        CHECK(text.find("sd_log_test line 0\n") != std::string::npos);
        CHECK(text.find("sd_log_test line 49\n") != std::string::npos);
        CHECK(text.find("sd-log: off") != std::string::npos);
        unlink((dir + "/" + n).c_str());
    }
}

// Exiting as returning from main does (static destructors run) with the log
// on and text pending. Before the fix this hung or aborted.
static void test_clean_exit_with_writer_running(const std::string &dir) {
    const std::set<std::string> before = logs_in(dir);
    for (int round = 0; round < 2; round++) {
        const int r = in_child([&] {
            sd_log::init(dir);
            sd_log::set_enabled(true);
            // Well past the short-string size, so `pending` holds heap memory.
            for (int i = 0; i < 200; i++) printf("pending text that the writer has not flushed yet %d\n", i);
            fflush(stdout);
            usleep(300 * 1000);                  // the reader has it all
        });
        CHECK(r == 0);
        if (r != 0) printf("  child exit status %d (134: SIGABRT, 142: hung, killed by its alarm)\n", r);
    }
    for (const std::string &n : logs_in(dir)) if (!before.count(n)) unlink((dir + "/" + n).c_str());
}

// Logs from a clock ahead of this one (as every log is once the goggle's
// clock is back at 2017): the oldest by number go, and a new log - which
// sorts first by name - stays at the next start.
static void test_prune_by_number(const std::string &dir) {
    const std::set<std::string> before = logs_in(dir);
    std::vector<std::string> old;
    for (int i = 1; i <= 30; i++) {
        char name[64];
        snprintf(name, sizeof name, "fpvOS_20991231_%06d.log", i);
        old.push_back(name);
        if (FILE *f = fopen((dir + "/" + name).c_str(), "w")) {
            fprintf(f, "sd-log: log #%d on this card\nold log\n", i);
            fclose(f);
        }
    }
    auto start = [&] {
        return in_child([&] {
            sd_log::init(dir);
            sd_log::set_enabled(true);
            sd_log::set_enabled(false);
            _exit(0);
        });
    };
    CHECK(start() == 0);
    std::set<std::string> first;
    for (const std::string &n : logs_in(dir))
        if (!before.count(n) && n.rfind("fpvOS_2099", 0) != 0) first.insert(n);
    CHECK(first.size() == 1);
    for (const std::string &n : first)
        CHECK(read_file(dir + "/" + n).rfind("sd-log: log #31 on this card (rotation deleted 1 old, newest 30 kept)\n", 0) == 0);
    CHECK(start() == 0);   // most likely the same second: the name gets _1
    const std::set<std::string> now = logs_in(dir);
    for (const std::string &n : first) CHECK(now.count(n) == 1);   // the newer one stayed
    CHECK(!now.count(old[0]) && !now.count(old[1]));             // the two oldest went
    CHECK(now.count(old[2]) == 1 && now.count(old[29]) == 1);
    for (const std::string &n : now) if (!before.count(n)) unlink((dir + "/" + n).c_str());
}

// Run104 L22: commanded on with no card is a fault state, not writing;
// when the directory appears (late card insert) the writer's sync-tick
// retry opens a log with no menu toggle, and text printed while not
// writing was held and lands in it.
static void test_late_dir_retry(const std::string &dir) {
    const std::string blocker = dir + "/sdlog_blocker_" + std::to_string(getpid());
    const std::string logdir = blocker + "/rec";
    unlink(blocker.c_str());
    if (FILE *f = fopen(blocker.c_str(), "w")) fclose(f);   // a file, not a dir
    const int r = in_child_rc([&]() -> int {
        sd_log::init(logdir);
        sd_log::set_enabled(true);
        if (!sd_log::enabled() || sd_log::writing() || !sd_log::current_path().empty())
            return 2;   // commanded on, truthfully not writing
        printf("sd_log_test held while no card\n");
        fflush(stdout);
        unlink(blocker.c_str());
        mkdir(blocker.c_str(), 0755);          // the card "arrives"
        if (!wait_for([] { return sd_log::writing(); })) return 3;
        if (sd_log::current_path().empty()) return 4;
        printf("sd_log_test after late card\n");
        fflush(stdout);
        sd_log::flush();   // reader drains the pipe into pending first
        sd_log::set_enabled(false);
        if (sd_log::enabled() || sd_log::writing()) return 5;
        return 0;
    });
    CHECK(r == 0);
    if (r != 0) printf("  late-dir child exit %d\n", r);
    const std::set<std::string> made = logs_in(logdir);
    CHECK(made.size() == 1);
    for (const std::string &n : made) {
        const std::string text = read_file(logdir + "/" + n);
        CHECK(text.find("SD LOG NOT WRITING") != std::string::npos);
        CHECK(text.find("sd_log_test held while no card\n") != std::string::npos);
        CHECK(text.find("sd-log: this log is also in") != std::string::npos);
        CHECK(text.find("sd_log_test after late card\n") != std::string::npos);
        CHECK(text.find("sd-log: off") != std::string::npos);
        unlink((logdir + "/" + n).c_str());
    }
    rmdir(logdir.c_str());
    rmdir(blocker.c_str());
}

// Run104 L22: a write failure (RLIMIT_FSIZE stands in for a full card)
// closes the log loud and stops claiming to write; once writes can land
// again the next sync tick reopens a new log and the unwritten remainder
// is requeued into it, not silently discarded forever.
static void test_write_failure_reopen(const std::string &dir) {
    const std::set<std::string> before = logs_in(dir);
    const int r = in_child_rc([&]() -> int {
        signal(SIGXFSZ, SIG_IGN);
        struct rlimit rl;
        if (getrlimit(RLIMIT_FSIZE, &rl) != 0) return 2;
        const rlim_t hard = rl.rlim_max;
        rl.rlim_cur = 4096;
        if (setrlimit(RLIMIT_FSIZE, &rl) != 0) return 2;
        sd_log::init(dir);
        sd_log::set_enabled(true);
        if (!sd_log::writing()) return 3;
        for (int i = 0; i < 300; i++)
            printf("sd_log_test fill line %d padding padding\n", i);
        fflush(stdout);
        if (!wait_for([] { return sd_log::enabled() && !sd_log::writing() &&
                                  sd_log::current_path().empty(); }))
            return 4;   // failure closed it; status stops claiming
        rl.rlim_cur = hard;
        if (setrlimit(RLIMIT_FSIZE, &rl) != 0) return 5;
        if (!wait_for([] { return sd_log::writing(); })) return 6;
        printf("sd_log_test recovered after full card\n");
        fflush(stdout);
        usleep(2600 * 1000);                   // one sync of the new log
        sd_log::set_enabled(false);
        return 0;
    });
    CHECK(r == 0);
    if (r != 0) printf("  write-failure child exit %d\n", r);
    std::string all;
    size_t made = 0;
    for (const std::string &n : logs_in(dir)) if (!before.count(n)) {
        made++;
        all += read_file(dir + "/" + n);
        unlink((dir + "/" + n).c_str());
    }
    CHECK(made >= 2);                          // failed log + reopened log
    CHECK(all.find("WARNING card write failed") != std::string::npos);
    CHECK(all.find("sd_log_test fill line 299") != std::string::npos);
    CHECK(all.find("sd_log_test recovered after full card\n") != std::string::npos);
    CHECK(all.find("sd-log: off") != std::string::npos);
}

// The child's service log to /dev/null, before sd_log captures it: the
// volume tests would otherwise print megabytes into the test log.
static void silence_stdout() {
    const int fd = open("/dev/null", O_WRONLY);
    if (fd >= 0) { dup2(fd, STDOUT_FILENO); dup2(fd, STDERR_FILENO); close(fd); }
}

// Run110, toggle-off tail loss: lines printed and Debug turned off at
// once, with no sync tick in between. The reader had not yet moved the
// pipe's text to pending when set_enabled(false) swapped pending, so
// the log held only its head and the off line (19 of 20 host repro
// rounds). Turning off now drains the reader first.
static void test_toggle_off_tail_lands(const std::string &dir) {
    for (int round = 0; round < 3; round++) {
        const std::set<std::string> before = logs_in(dir);
        const int r = in_child([&] {
            silence_stdout();
            sd_log::init(dir);
            sd_log::set_enabled(true);
            for (int i = 0; i < 200; i++)
                printf("sd_log_test tail line %d padding padding padding\n", i);
            fflush(stdout);
            sd_log::set_enabled(false);   // no sleep: the race itself
            _exit(0);
        });
        CHECK(r == 0);
        std::set<std::string> made;
        for (const std::string &n : logs_in(dir)) if (!before.count(n)) made.insert(n);
        CHECK(made.size() == 1);
        for (const std::string &n : made) {
            const std::string text = read_file(dir + "/" + n);
            CHECK(text.find("sd-log: this log is also in") != std::string::npos);
            CHECK(text.find("sd_log_test tail line 0 ") != std::string::npos);
            CHECK(text.find("sd_log_test tail line 199 ") != std::string::npos);
            CHECK(text.find("sd-log: off") != std::string::npos);
            unlink((dir + "/" + n).c_str());
        }
    }
}

// Run110, held text discarded silently: commanded on with no card,
// text held, Debug turned off before a card arrives. The held bytes
// were swapped out and dropped without a word; the off line now
// counts them.
static void test_held_discard_counted(const std::string &dir) {
    const std::string blocker = dir + "/sdlog_blocker2_" + std::to_string(getpid());
    const std::string capture = dir + "/sdlog_capture_" + std::to_string(getpid());
    unlink(blocker.c_str());
    if (FILE *f = fopen(blocker.c_str(), "w")) fclose(f);
    const int r = in_child([&] {
        const int fd = open(capture.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (fd >= 0) { dup2(fd, STDOUT_FILENO); dup2(fd, STDERR_FILENO); close(fd); }
        sd_log::init(blocker + "/rec");
        sd_log::set_enabled(true);
        printf("sd_log_test held then discarded\n");
        fflush(stdout);
        usleep(300 * 1000);               // the reader holds it in pending
        sd_log::set_enabled(false);
        fflush(stdout);                   // capture is fully buffered here
        usleep(300 * 1000);               // the reader passes the off line on
        _exit(0);
    });
    CHECK(r == 0);
    const std::string text = read_file(capture);
    CHECK(text.find("SD LOG NOT WRITING") != std::string::npos);
    CHECK(text.find("held bytes and") != std::string::npos);
    CHECK(text.find("discarded") != std::string::npos);
    CHECK(text.find(" 0 held bytes") == std::string::npos);
    unlink(capture.c_str());
    unlink(blocker.c_str());
}

// Run110, full card stub cycle: with less than a pending buffer free
// an open must not create a log at all (the DVR's storage floor), and
// freeing space lets the sync tick open one with the held text in it.
// A small tmpfs in a user namespace stands in for the full card;
// skipped where the namespace is refused.
static void test_full_card_no_stub(const std::string &dir) {
    const std::string mountpoint = dir + "/sdlog_small_" + std::to_string(getpid());
    mkdir(mountpoint.c_str(), 0755);
    const int r = in_child_rc([&]() -> int {
        const uid_t uid = getuid();
        const gid_t gid = getgid();
        if (unshare(CLONE_NEWUSER | CLONE_NEWNS) != 0) return 77;
        // Map ourselves to root in the namespace, or the tmpfs root
        // is owned by an unmapped uid and nothing can be written.
        auto map_id = [](const char *path, const std::string &text) {
            const int fd = open(path, O_WRONLY);
            if (fd < 0) return false;
            const bool ok = write(fd, text.data(), text.size()) == (ssize_t)text.size();
            close(fd);
            return ok;
        };
        if (!map_id("/proc/self/setgroups", "deny") ||
            !map_id("/proc/self/uid_map", "0 " + std::to_string(uid) + " 1") ||
            !map_id("/proc/self/gid_map", "0 " + std::to_string(gid) + " 1") ||
            setgid(0) != 0 || setuid(0) != 0)
            return 77;
        if (mount("tmpfs", mountpoint.c_str(), "tmpfs", 0, "size=2097152") != 0)
            return 77;
        silence_stdout();
        const std::string fill = mountpoint + "/fill";
        const int fd = open(fill.c_str(), O_WRONLY | O_CREAT, 0644);
        if (fd < 0) return 2;
        static const char zeros[65536] = {};
        for (int i = 0; i < 24; i++)      // 1.5 MiB of the 2 MiB card
            if (write(fd, zeros, sizeof zeros) != (ssize_t)sizeof zeros) return 2;
        close(fd);
        sd_log::init(mountpoint);
        sd_log::set_enabled(true);
        if (!sd_log::enabled() || sd_log::writing()) return 3;
        if (!logs_in(mountpoint).empty()) return 4;   // no stub log
        printf("sd_log_test held while card full\n");
        fflush(stdout);
        unlink(fill.c_str());             // space freed
        if (!wait_for([] { return sd_log::writing(); })) return 5;
        printf("sd_log_test after space freed\n");
        fflush(stdout);
        sd_log::flush();
        sd_log::set_enabled(false);
        const std::set<std::string> made = logs_in(mountpoint);
        if (made.size() != 1) return 6;
        const std::string text = read_file(mountpoint + "/" + *made.begin());
        if (text.find("sd_log_test held while card full\n") == std::string::npos)
            return 7;
        if (text.find("sd_log_test after space freed\n") == std::string::npos)
            return 8;
        return 0;
    });
    if (r == 77) SKIP("user namespace refused - full-card case not run");
    else CHECK(r == 0);
    if (r != 0 && r != 77) printf("  full-card child exit %d\n", r);
    rmdir(mountpoint.c_str());
}

// Run110, card swapped while not writing: a reopen numbered from
// last_number alone would put the newest log below the swapped-in
// card's numbers, and the next rotation would delete it first. The
// reopen rescans and numbers above what is there. A #999 log planted
// during write-failure cycles stands in for the other card.
static void test_reopen_number_rescans(const std::string &dir) {
    const std::set<std::string> before = logs_in(dir);
    const std::string planted = dir + "/fpvOS_20990101_000000.log";
    const int r = in_child_rc([&]() -> int {
        silence_stdout();
        // Run111 C18 backoff would (correctly) slow these cycles;
        // scale it down so this case still exercises reopen cycles.
        sd_log::testing::set_backoff_ms(100, 400);
        signal(SIGXFSZ, SIG_IGN);
        struct rlimit rl;
        if (getrlimit(RLIMIT_FSIZE, &rl) != 0) return 2;
        const rlim_t hard = rl.rlim_max;
        rl.rlim_cur = 4096;
        if (setrlimit(RLIMIT_FSIZE, &rl) != 0) return 2;
        sd_log::init(dir);
        sd_log::set_enabled(true);
        if (!sd_log::writing()) return 3;
        for (int i = 0; i < 300; i++)
            printf("sd_log_test swap fill line %d padding padding\n", i);
        fflush(stdout);
        if (!wait_for([] { return sd_log::enabled() && !sd_log::writing(); }))
            return 4;
        if (FILE *f = fopen(planted.c_str(), "w")) {
            fprintf(f, "sd-log: log #999 on this card\nanother card's log\n");
            fclose(f);
        }
        usleep(4500 * 1000);              // reopen cycles under the limit
        rl.rlim_cur = hard;
        if (setrlimit(RLIMIT_FSIZE, &rl) != 0) return 5;
        if (!wait_for([] { return sd_log::writing(); })) return 6;
        unsigned number = 0;
        const std::string head = read_file(sd_log::current_path());
        if (sscanf(head.c_str(), "sd-log: log #%u", &number) != 1) return 7;
        if (number < 1000) return 8;      // numbered below the other card
        printf("sd_log_test recovered on swapped card\n");
        fflush(stdout);
        usleep(2600 * 1000);
        sd_log::set_enabled(false);
        return 0;
    });
    CHECK(r == 0);
    if (r != 0) printf("  reopen-number child exit %d\n", r);
    for (const std::string &n : logs_in(dir))
        if (!before.count(n)) unlink((dir + "/" + n).c_str());
    unlink(planted.c_str());
}

// Run110, rotation claimed a deletion that failed: the oldest log is
// a directory, its unlink fails, and the new log's head must say 0
// deleted, not 1.
static void test_prune_counts_only_deleted(const std::string &dir) {
    if (!logs_in(dir).empty()) {
        SKIP("logs already in %s - prune-count case not run", dir.c_str());
        return;
    }
    std::vector<std::string> planted;
    for (int i = 1; i <= 30; i++) {
        char name[64];
        snprintf(name, sizeof name, "fpvOS_20991231_%06d.log", i);
        planted.push_back(name);
        if (i == 1) mkdir((dir + "/" + name).c_str(), 0755);
        else if (FILE *f = fopen((dir + "/" + name).c_str(), "w")) {
            fprintf(f, "sd-log: log #%d on this card\nold log\n", i);
            fclose(f);
        }
    }
    const int r = in_child([&] {
        silence_stdout();
        sd_log::init(dir);
        sd_log::set_enabled(true);
        sd_log::set_enabled(false);
        _exit(0);
    });
    CHECK(r == 0);
    for (const std::string &n : logs_in(dir)) {
        if (n.rfind("fpvOS_2099", 0) != 0) {
            const std::string text = read_file(dir + "/" + n);
            CHECK(text.find("rotation deleted 0 old") != std::string::npos);
            unlink((dir + "/" + n).c_str());
        }
    }
    struct stat st;
    CHECK(stat((dir + "/" + planted[0]).c_str(), &st) == 0);   // still there
    rmdir((dir + "/" + planted[0]).c_str());
    for (size_t i = 1; i < planted.size(); i++) unlink((dir + "/" + planted[i]).c_str());
}

// Run110, the dropped-bytes note itself lost: pending overflows while
// no card (dropped counted), then the card appears under a file-size
// limit the head fits but the note does not. The un-noted loss must
// be requeued, so the recovered log's note counts the overflow and
// the requeued chunk together, not the chunk alone.
static void test_lost_note_requeued(const std::string &dir) {
    const std::string blocker = dir + "/sdlog_blocker3_" + std::to_string(getpid());
    const std::string logdir = blocker + "/rec";
    unlink(blocker.c_str());
    if (FILE *f = fopen(blocker.c_str(), "w")) fclose(f);
    const int r = in_child_rc([&]() -> int {
        silence_stdout();
        signal(SIGXFSZ, SIG_IGN);
        sd_log::init(logdir);
        sd_log::set_enabled(true);
        if (sd_log::writing()) return 2;
        for (int i = 0; i < 24000; i++)
            printf("sd_log_test overflow line %d padding padding padding\n", i);
        fflush(stdout);
        usleep(600 * 1000);               // reader: pending capped, rest dropped
        struct rlimit rl;
        if (getrlimit(RLIMIT_FSIZE, &rl) != 0) return 3;
        const rlim_t hard = rl.rlim_max;
        rl.rlim_cur = 100;                // the head fits, the note does not
        if (setrlimit(RLIMIT_FSIZE, &rl) != 0) return 3;
        unlink(blocker.c_str());
        mkdir(blocker.c_str(), 0755);     // the card "arrives"
        if (!wait_for([&] {
                return !logs_in(logdir).empty() && !sd_log::writing();
            }))
            return 4;                     // opened, note failed, closed loud
        rl.rlim_cur = hard;
        if (setrlimit(RLIMIT_FSIZE, &rl) != 0) return 5;
        if (!wait_for([] { return sd_log::writing(); })) return 6;
        printf("sd_log_test recovered after lost note\n");
        fflush(stdout);
        usleep(2600 * 1000);
        sd_log::set_enabled(false);
        return 0;
    });
    CHECK(r == 0);
    if (r != 0) printf("  lost-note child exit %d\n", r);
    size_t biggest_note = 0;
    std::string all;
    for (const std::string &n : logs_in(logdir)) {
        const std::string text = read_file(logdir + "/" + n);
        all += text;
        for (size_t at = 0; (at = text.find("sd-log: ", at)) != std::string::npos; at++) {
            size_t v = 0;
            if (sscanf(text.c_str() + at, "sd-log: %zu bytes not written", &v) == 1)
                biggest_note = std::max(biggest_note, v);
        }
        unlink((logdir + "/" + n).c_str());
    }
    // The overflow (~300 KB dropped) is noted in the recovered log.
    // Before the fix the note was lost with its failed write: either
    // no note at all (the capped chunk requeued whole and landed), or
    // a note of the chunk alone (~1,048,000, the chunk dropped on
    // requeue and its first line nowhere). After it, the note counts
    // the overflow, and the chunk either landed or is counted too.
    CHECK(biggest_note > 200000 &&
          (all.find("sd_log_test overflow line 0 ") != std::string::npos ||
           biggest_note > 1200000));
    rmdir(logdir.c_str());
    rmdir(blocker.c_str());
}

// Run110 verifier, sidecar counted as a log: fpvOS_*.log.air.log
// matches fpvOS_ + .log, its head is an air-log marker so it
// numbered #0 and sorted oldest - rotation pruned the newest
// flight's sidecar first and counted it against retention.
// Sidecars beside retained logs survive, the pruned log's
// sidecar (and .frames.csv) go with it, the deleted count and
// the new log's number stay honest. And companions are unlinked
// only when their log's unlink landed.
static void test_sidecar_not_a_log(const std::string &dir) {
    if (!logs_in(dir).empty()) {
        SKIP("logs already in %s - sidecar case not run", dir.c_str());
        return;
    }
    auto plant = [&](int i, bool log_is_dir) {
        char name[64];
        snprintf(name, sizeof name, "fpvOS_20991231_%06d.log", i);
        if (log_is_dir) mkdir((dir + "/" + name).c_str(), 0755);
        else if (FILE *f = fopen((dir + "/" + name).c_str(), "w")) {
            fprintf(f, "sd-log: log #%d on this card\nold log\n", i);
            fclose(f);
        }
        if (FILE *f = fopen((dir + "/" + name + ".air.log").c_str(), "w")) {
            fprintf(f, "=== air-log start ground_ms=1 run=00000001 "
                       "offset=0 ===\nsidecar %d\n", i);
            fclose(f);
        }
        const std::string frames =
            dir + "/" + std::string(name).substr(0, std::string(name).size() - 4) +
            ".frames.csv";
        if (FILE *f = fopen(frames.c_str(), "w")) { fprintf(f, "frames %d\n", i); fclose(f); }
        return std::string(name);
    };
    auto exists = [&](const std::string &n) {
        struct stat st;
        return stat((dir + "/" + n).c_str(), &st) == 0;
    };
    auto start = [&] {
        return in_child([&] {
            silence_stdout();
            sd_log::init(dir);
            sd_log::set_enabled(true);
            sd_log::set_enabled(false);
            _exit(0);
        });
    };
    // 30 logs, each with sidecars: exactly the oldest log goes,
    // with its companions; every retained sidecar stays,
    // newest included; new log is #31, deleted count 1.
    std::vector<std::string> planted;
    for (int i = 1; i <= 30; i++) planted.push_back(plant(i, false));
    CHECK(start() == 0);
    CHECK(!exists(planted[0]));
    CHECK(!exists(planted[0] + ".air.log"));
    CHECK(!exists(planted[0].substr(0, planted[0].size() - 4) + ".frames.csv"));
    for (size_t i = 1; i < planted.size(); i++) {
        CHECK(exists(planted[i]));
        CHECK(exists(planted[i] + ".air.log"));
    }
    CHECK(exists(planted[29] + ".air.log"));  // newest sidecar survives
    for (const std::string &n : logs_in(dir))
        if (n.rfind("fpvOS_2099", 0) != 0)
            CHECK(read_file(dir + "/" + n).rfind(
                      "sd-log: log #31 on this card (rotation deleted 1 old, "
                      "newest 30 kept)\n", 0) == 0);
    for (const std::string &n : logs_in(dir)) unlink((dir + "/" + n).c_str());
    for (const std::string &n : planted) {
        unlink((dir + "/" + n).c_str());
        unlink((dir + "/" + n + ".air.log").c_str());
        unlink((dir + "/" + n.substr(0, n.size() - 4) + ".frames.csv").c_str());
    }
    // Oldest log cannot be unlinked (a directory): deleted 0,
    // and its companions are NOT swept - they are its evidence.
    planted.clear();
    for (int i = 1; i <= 30; i++) planted.push_back(plant(i, i == 1));
    CHECK(start() == 0);
    CHECK(exists(planted[0]));
    CHECK(exists(planted[0] + ".air.log"));
    CHECK(exists(planted[0].substr(0, planted[0].size() - 4) + ".frames.csv"));
    CHECK(exists(planted[29] + ".air.log"));
    for (const std::string &n : logs_in(dir))
        if (n.rfind("fpvOS_2099", 0) != 0) {
            CHECK(read_file(dir + "/" + n).find("rotation deleted 0 old") !=
                  std::string::npos);
            unlink((dir + "/" + n).c_str());
        }
    rmdir((dir + "/" + planted[0]).c_str());
    for (const std::string &n : planted) {
        unlink((dir + "/" + n).c_str());
        unlink((dir + "/" + n + ".air.log").c_str());
        unlink((dir + "/" + n.substr(0, n.size() - 4) + ".frames.csv").c_str());
    }
}


// ---- Run111 timelines (C18-C23/C26) ----

static size_t count_occurrences(const std::string &text, const std::string &needle) {
    size_t n = 0;
    for (size_t at = 0; (at = text.find(needle, at)) != std::string::npos; at++)
        n++;
    return n;
}

static unsigned head_number(const std::string &text) {
    unsigned v = 0;
    return sscanf(text.c_str(), "sd-log: log #%u", &v) == 1 ? v : 0;
}

// Fsync fault-injection seam state (child processes copy it).
static int g_fail_file_fsyncs;
static int g_dir_syncs;
static int g_file_syncs;
static int fsync_hook(int, bool is_dir) {
    if (is_dir) { g_dir_syncs++; return 0; }
    g_file_syncs++;
    if (g_fail_file_fsyncs > 0) {
        g_fail_file_fsyncs--;
        errno = EIO;
        return -1;
    }
    return 0;
}

// Run111 C23/C20, head fsync had zero coverage: the head sync fails,
// the open must fail loud, leave no stub file, claim not-writing, and
// the writer's retry (hook cleared by the failure itself) opens the
// log with the warning inside it.
static void test_head_fsync_failure_no_stub_recovers(const std::string &dir) {
    const std::set<std::string> before = logs_in(dir);
    const int r = in_child_rc([&]() -> int {
        silence_stdout();
        sd_log::testing::set_sync_ms(200);
        sd_log::testing::set_fsync_hook(&fsync_hook);
        g_fail_file_fsyncs = 1;          // the head sync
        sd_log::init(dir);
        sd_log::set_enabled(true);
        if (sd_log::writing()) return 2; // claimed writing on a failed head
        for (const std::string &n : logs_in(dir))
            if (!before.count(n)) return 3;   // stub left behind
        if (!wait_for([] { return sd_log::writing(); })) return 4;
        printf("sd_log_test after head fsync recovery\n");
        fflush(stdout);
        sd_log::flush();
        sd_log::set_enabled(false);
        return 0;
    });
    CHECK(r == 0);
    if (r != 0) printf("  head-fsync child exit %d\n", r);
    std::set<std::string> made;
    for (const std::string &n : logs_in(dir)) if (!before.count(n)) made.insert(n);
    CHECK(made.size() == 1);
    for (const std::string &n : made) {
        const std::string text = read_file(dir + "/" + n);
        CHECK(text.find("head sync") != std::string::npos);
        CHECK(text.find("SD LOG NOT WRITING") != std::string::npos);
        CHECK(text.find("sd_log_test after head fsync recovery\n") != std::string::npos);
        unlink((dir + "/" + n).c_str());
    }
}

// Run111 C21, directory fsync coalescing: once at create, never per
// chunk sync (on exFAT each flush may cost whole-device writeback).
static void test_dir_fsync_once_per_create_not_per_chunk(const std::string &dir) {
    const std::set<std::string> before = logs_in(dir);
    const int r = in_child_rc([&]() -> int {
        silence_stdout();
        sd_log::testing::set_fsync_hook(&fsync_hook);
        sd_log::init(dir);
        sd_log::set_enabled(true);
        if (!sd_log::writing()) return 2;
        if (g_dir_syncs < 1) return 3;        // create did not sync the dir
        const int at_create = g_dir_syncs;
        for (int i = 0; i < 3; i++) {
            printf("sd_log_test chunk %d\n", i);
            fflush(stdout);
            sd_log::flush();
        }
        if (g_dir_syncs != at_create) return 4;   // per-chunk dir sync
        if (g_file_syncs < 3) return 5;           // chunks did sync
        sd_log::set_enabled(false);
        return 0;
    });
    CHECK(r == 0);
    if (r != 0) printf("  dir-fsync child exit %d\n", r);
    for (const std::string &n : logs_in(dir))
        if (!before.count(n)) unlink((dir + "/" + n).c_str());
}

// Run111 C20, fsync-failure chunk accounted landed: the chunk writes
// whole, fsync fails, and the old code consumed it - gone if the
// cache was. Now it requeues whole into the reopened log, loud, and
// the recovered log (not only the failed one) holds the line.
static void test_chunk_fsync_failure_requeued_not_landed(const std::string &dir) {
    const std::set<std::string> before = logs_in(dir);
    const int r = in_child_rc([&]() -> int {
        silence_stdout();
        sd_log::testing::set_sync_ms(200);
        sd_log::testing::set_fsync_hook(&fsync_hook);
        sd_log::init(dir);
        sd_log::set_enabled(true);
        if (!sd_log::writing()) return 2;
        printf("sd_log_test before fsync failure\n");
        fflush(stdout);
        sd_log::flush();
        g_fail_file_fsyncs = 1;          // the next chunk's fsync
        printf("sd_log_test fsync-fail chunk line\n");
        fflush(stdout);
        sd_log::flush();                 // write lands, fsync fails
        if (sd_log::writing()) return 3; // still claiming the failed log
        if (!wait_for([] { return sd_log::writing(); })) return 4;
        usleep(600 * 1000);              // writer lands the requeue
        printf("sd_log_test after fsync recovery\n");
        fflush(stdout);
        sd_log::flush();
        sd_log::set_enabled(false);
        return 0;
    });
    CHECK(r == 0);
    if (r != 0) printf("  chunk-fsync child exit %d\n", r);
    std::string all, newest;
    unsigned best = 0;
    size_t made = 0;
    for (const std::string &n : logs_in(dir)) if (!before.count(n)) {
        made++;
        const std::string text = read_file(dir + "/" + n);
        all += text;
        if (head_number(text) >= best) { best = head_number(text); newest = text; }
        unlink((dir + "/" + n).c_str());
    }
    CHECK(made >= 2);
    CHECK(all.find("WARNING card fsync failed") != std::string::npos);
    CHECK(newest.find("sd_log_test fsync-fail chunk line\n") != std::string::npos);
    CHECK(newest.find("sd_log_test after fsync recovery\n") != std::string::npos);
}

// Run111 C18, reopen stub cycle: space plentiful, every chunk fails
// (RLIMIT stands in for fsync/write EIO on a corrupting card). The
// old code made a stub every tick forever, pruning never re-ran, and
// a loud pair per cycle. Now: backoff + cycle cap bound the stubs,
// the family prunes to 30 at the bound, loud is transitions only,
// and lifting the failure recovers through the probe.
static void test_stub_cycle_backoff_cap_bounds_logs_and_loud(const std::string &dir) {
    if (!logs_in(dir).empty()) {
        SKIP("logs already in %s - stub-cycle case not run", dir.c_str());
        return;
    }
    std::vector<std::string> planted;
    for (int i = 1; i <= 25; i++) {
        char name[64];
        snprintf(name, sizeof name, "fpvOS_20991231_%06d.log", i);
        planted.push_back(name);
        if (FILE *f = fopen((dir + "/" + name).c_str(), "w")) {
            fprintf(f, "sd-log: log #%d on this card\nold log\n", i);
            fclose(f);
        }
    }
    const std::string capture = dir + "/sdlog_capture_stub_" + std::to_string(getpid());
    const int r = in_child_rc([&]() -> int {
        const int cfd = open(capture.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (cfd >= 0) { dup2(cfd, STDOUT_FILENO); dup2(cfd, STDERR_FILENO); close(cfd); }
        sd_log::testing::set_sync_ms(200);
        sd_log::testing::set_backoff_ms(400, 3000);
        signal(SIGXFSZ, SIG_IGN);
        struct rlimit rl;
        if (getrlimit(RLIMIT_FSIZE, &rl) != 0) return 2;
        const rlim_t hard = rl.rlim_max;
        rl.rlim_cur = 200;               // head fits, chunk does not
        if (setrlimit(RLIMIT_FSIZE, &rl) != 0) return 2;
        sd_log::init(dir);
        sd_log::set_enabled(true);
        for (int i = 0; i < 300; i++)
            printf("sd_log_test stub fill line %d padding padding\n", i);
        fflush(stdout);
        usleep(7500 * 1000);             // unbounded: ~30 stubs + 30 loud pairs
        rl.rlim_cur = hard;
        if (setrlimit(RLIMIT_FSIZE, &rl) != 0) return 3;
        if (!wait_for([] { return sd_log::writing(); })) return 4;
        printf("sd_log_test recovered after stub cap\n");
        fflush(stdout);
        usleep(600 * 1000);
        sd_log::set_enabled(false);
        usleep(300 * 1000);
        return 0;
    });
    CHECK(r == 0);
    if (r != 0) printf("  stub-cycle child exit %d\n", r);
    const std::set<std::string> now = logs_in(dir);
    CHECK(now.size() <= 30);             // family bounded at the cap prune
    CHECK(!now.count(planted[0]));       // prune at the bound ate the oldest
    size_t stubs = 0;
    std::string all;
    for (const std::string &n : now) {
        if (n.rfind("fpvOS_2099", 0) != 0) stubs++;
        all += read_file(dir + "/" + n);
        unlink((dir + "/" + n).c_str());
    }
    CHECK(stubs <= 8);                   // backoff+cap, not one per tick
    const std::string cap = read_file(capture);
    CHECK(count_occurrences(cap, "WARNING card write failed") == 1);
    CHECK(cap.find("consecutive stub logs") != std::string::npos);
    CHECK(count_occurrences(cap, "WARNING") <= 4);
    CHECK(all.find("sd_log_test recovered after stub cap\n") != std::string::npos);
    unlink(capture.c_str());
}

// Run111 C19, unbounded log: at the roll size (scaled) a new numbered
// log starts, prune-to-30 runs at each roll, the family stays 30,
// each log is bounded by roll + one chunk, and the pruned log's
// companions (frames segment included) go with it.
static void test_rollover_bounded_family_prunes(const std::string &dir) {
    if (!logs_in(dir).empty()) {
        SKIP("logs already in %s - rollover case not run", dir.c_str());
        return;
    }
    std::vector<std::string> planted;
    for (int i = 1; i <= 30; i++) {
        char name[64];
        snprintf(name, sizeof name, "fpvOS_20991231_%06d.log", i);
        planted.push_back(name);
        if (FILE *f = fopen((dir + "/" + name).c_str(), "w")) {
            fprintf(f, "sd-log: log #%d on this card\nold log\n", i);
            fclose(f);
        }
    }
    const std::string base1 = planted[0].substr(0, planted[0].size() - 4);
    for (const std::string &c : {base1 + ".frames.csv", base1 + ".1.frames.csv",
                                 planted[0] + ".air.log"})
        if (FILE *f = fopen((dir + "/" + c).c_str(), "w")) { fprintf(f, "x\n"); fclose(f); }
    const int r = in_child_rc([&]() -> int {
        silence_stdout();
        sd_log::testing::set_sync_ms(200);
        sd_log::testing::set_roll_bytes(8192);
        sd_log::init(dir);
        sd_log::set_enabled(true);
        if (!sd_log::writing()) return 2;
        for (int batch = 0; batch < 24; batch++) {
            for (int i = 0; i < 30; i++)
                printf("sd_log_test roll batch %d line %d padding\n", batch, i);
            fflush(stdout);
            usleep(220 * 1000);
        }
        sd_log::set_enabled(false);
        return 0;
    });
    CHECK(r == 0);
    if (r != 0) printf("  rollover child exit %d\n", r);
    const std::set<std::string> now = logs_in(dir);
    CHECK(now.size() == 30);
    CHECK(!now.count(planted[0]) && !now.count(planted[1]) && !now.count(planted[2]));
    struct stat st;
    CHECK(stat((dir + "/" + base1 + ".frames.csv").c_str(), &st) != 0);
    CHECK(stat((dir + "/" + base1 + ".1.frames.csv").c_str(), &st) != 0);
    CHECK(stat((dir + "/" + planted[0] + ".air.log").c_str(), &st) != 0);
    unsigned best = 0;
    bool saw_roll_note = false;
    for (const std::string &n : now) {
        const std::string text = read_file(dir + "/" + n);
        best = std::max(best, head_number(text));
        if (text.find("rolling to a new log") != std::string::npos)
            saw_roll_note = true;
        if (n.rfind("fpvOS_2099", 0) != 0 &&
            stat((dir + "/" + n).c_str(), &st) == 0)
            CHECK(st.st_size <= 8192 + 4096);
        unlink((dir + "/" + n).c_str());
    }
    CHECK(best >= 34);                   // #31 at enable, rolls after
    CHECK(saw_roll_note);
}

// Run111 C22, mount identity: the card under the log dir changes
// (seam stands in for a swap/remount); the next open says so loud
// once, adopts, and does not repeat it on the open after.
static void test_mount_identity_change_loud_adopted_once(const std::string &dir) {
    const std::set<std::string> before = logs_in(dir);
    const int r = in_child_rc([&]() -> int {
        silence_stdout();
        sd_log::testing::set_sync_ms(200);
        sd_log::init(dir);
        sd_log::set_enabled(true);
        if (!sd_log::writing()) return 2;
        sd_log::set_enabled(false);
        sd_log::testing::set_mount_identity_override(true, 999999, 0x1234);
        sd_log::set_enabled(true);       // reopen on the "other card"
        if (!sd_log::writing()) return 3;
        printf("sd_log_test on swapped card\n");
        fflush(stdout);
        sd_log::flush();
        sd_log::set_enabled(false);
        sd_log::set_enabled(true);       // adopted: no second warning
        if (!sd_log::writing()) return 4;
        sd_log::set_enabled(false);
        return 0;
    });
    CHECK(r == 0);
    if (r != 0) printf("  mount-identity child exit %d\n", r);
    std::string all;
    for (const std::string &n : logs_in(dir)) if (!before.count(n)) {
        all += read_file(dir + "/" + n);
        unlink((dir + "/" + n).c_str());
    }
    CHECK(count_occurrences(all, "mount identity changed") == 1);
    CHECK(all.find("sd_log_test on swapped card\n") != std::string::npos);
}

// Run111 C26, rotation count lost across the floor check: prune
// deletes, the free-space floor refuses the open, and the log that
// finally opens must still say what rotation deleted.
static void test_rotation_count_survives_floor_fail(const std::string &dir) {
    if (!logs_in(dir).empty()) {
        SKIP("logs already in %s - rotation-count case not run", dir.c_str());
        return;
    }
    std::vector<std::string> planted;
    for (int i = 1; i <= 30; i++) {
        char name[64];
        snprintf(name, sizeof name, "fpvOS_20991231_%06d.log", i);
        planted.push_back(name);
        if (FILE *f = fopen((dir + "/" + name).c_str(), "w")) {
            fprintf(f, "sd-log: log #%d on this card\nold log\n", i);
            fclose(f);
        }
    }
    const int r = in_child_rc([&]() -> int {
        silence_stdout();
        sd_log::testing::set_sync_ms(200);
        sd_log::testing::set_min_free(SIZE_MAX);   // floor refuses, whatever is free
        sd_log::init(dir);
        sd_log::set_enabled(true);
        if (sd_log::writing()) return 2;
        if (logs_in(dir).size() != 29) return 3;    // prune already ran
        sd_log::testing::set_min_free(0);          // space freed
        if (!wait_for([] { return sd_log::writing(); })) return 4;
        sd_log::set_enabled(false);
        return 0;
    });
    CHECK(r == 0);
    if (r != 0) printf("  rotation-count child exit %d\n", r);
    bool head_says_one = false;
    for (const std::string &n : logs_in(dir)) {
        if (n.rfind("fpvOS_2099", 0) != 0 &&
            read_file(dir + "/" + n).find("rotation deleted 1 old") !=
                std::string::npos)
            head_says_one = true;
        unlink((dir + "/" + n).c_str());
    }
    CHECK(head_says_one);
    CHECK(!logs_in(dir).count(planted[0]));
}

// Run111 C26, orphan companions leak: companions whose log is gone
// are swept at prune (frames segments included); a retained log's
// companions are its evidence and stay.
static void test_orphan_companions_swept_retained_kept(const std::string &dir) {
    if (!logs_in(dir).empty()) {
        SKIP("logs already in %s - orphan case not run", dir.c_str());
        return;
    }
    auto plant = [&](const std::string &n) {
        if (FILE *f = fopen((dir + "/" + n).c_str(), "w")) {
            fprintf(f, "x\n");
            fclose(f);
        }
    };
    const std::string kept = "fpvOS_20991231_000005.log";
    if (FILE *f = fopen((dir + "/" + kept).c_str(), "w")) {
        fprintf(f, "sd-log: log #5 on this card\nkept\n");
        fclose(f);
    }
    plant("fpvOS_20991231_000005.frames.csv");
    plant("fpvOS_20991231_000005.1.frames.csv");
    plant(kept + ".air.log");
    plant("fpvOS_20991231_000009.frames.csv");      // orphans: no #9 log
    plant("fpvOS_20991231_000009.2.frames.csv");
    plant("fpvOS_20991231_000009.log.air.log");
    const int r = in_child([&] {
        silence_stdout();
        sd_log::init(dir);
        sd_log::set_enabled(true);
        sd_log::set_enabled(false);
        _exit(0);
    });
    CHECK(r == 0);
    auto exists = [&](const std::string &n) {
        struct stat st;
        return stat((dir + "/" + n).c_str(), &st) == 0;
    };
    CHECK(exists(kept));
    CHECK(exists("fpvOS_20991231_000005.frames.csv"));
    CHECK(exists("fpvOS_20991231_000005.1.frames.csv"));
    CHECK(exists(kept + ".air.log"));
    CHECK(!exists("fpvOS_20991231_000009.frames.csv"));
    CHECK(!exists("fpvOS_20991231_000009.2.frames.csv"));
    CHECK(!exists("fpvOS_20991231_000009.log.air.log"));
    bool head_says_swept = false;
    for (const std::string &n : logs_in(dir)) {
        if (n != kept &&
            read_file(dir + "/" + n).find("swept 3 orphan") != std::string::npos)
            head_says_swept = true;
        unlink((dir + "/" + n).c_str());
    }
    CHECK(head_says_swept);
    for (const char *n : {"fpvOS_20991231_000005.frames.csv",
                          "fpvOS_20991231_000005.1.frames.csv"})
        unlink((dir + "/" + n).c_str());
    unlink((dir + "/" + kept + ".air.log").c_str());
}

// Run111 C23, toggle drain timeout silent: the reader stalls (seam),
// turning off cannot drain the pipe in 300 ms, and the tail loss is
// counted and loud instead of vanishing.
static void test_toggle_drain_timeout_counted_loud(const std::string &dir) {
    const std::set<std::string> before = logs_in(dir);
    const std::string capture = dir + "/sdlog_capture_drain_" + std::to_string(getpid());
    const int r = in_child_rc([&]() -> int {
        const int cfd = open(capture.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (cfd >= 0) { dup2(cfd, STDOUT_FILENO); dup2(cfd, STDERR_FILENO); close(cfd); }
        sd_log::testing::set_reader_stall_ms(900);
        sd_log::init(dir);
        sd_log::set_enabled(true);
        for (int i = 0; i < 50; i++) printf("sd_log_test drain line %d\n", i);
        fflush(stdout);
        usleep(100 * 1000);              // reader has it, stalled
        sd_log::set_enabled(false);      // drain times out at 300 ms
        if (sd_log::testing::drain_timeouts() < 1) return 2;
        usleep(1500 * 1000);             // reader passes the loud line on
        return 0;
    });
    CHECK(r == 0);
    if (r != 0) printf("  drain-timeout child exit %d\n", r);
    const std::string cap = read_file(capture);
    CHECK(cap.find("drain timed out") != std::string::npos);
    unlink(capture.c_str());
    for (const std::string &n : logs_in(dir))
        if (!before.count(n)) unlink((dir + "/" + n).c_str());
}

// Run111 C23, redirect partial failure: stdout dup2 lands, stderr
// fails (seam) - the old code left stdout on a readerless pipe,
// eating all output. Both originals are restored, loud, and a later
// enable redirects cleanly.
static void test_redirect_partial_failure_restores_output(const std::string &dir) {
    const std::set<std::string> before = logs_in(dir);
    const std::string capture = dir + "/sdlog_capture_redir_" + std::to_string(getpid());
    const int r = in_child_rc([&]() -> int {
        const int cfd = open(capture.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (cfd >= 0) { dup2(cfd, STDOUT_FILENO); dup2(cfd, STDERR_FILENO); close(cfd); }
        setvbuf(stdout, nullptr, _IOLBF, 0);
        sd_log::testing::set_redirect_fail_step(3);   // stderr dup2
        sd_log::init(dir);
        sd_log::set_enabled(true);
        if (sd_log::writing()) return 2;
        printf("sd_log_test stdout still works after redirect failure\n");
        fflush(stdout);
        sd_log::testing::set_redirect_fail_step(0);
        sd_log::set_enabled(true);       // retry: redirects cleanly
        if (!sd_log::writing()) return 3;
        printf("sd_log_test after redirect recovery\n");
        fflush(stdout);
        sd_log::flush();
        sd_log::set_enabled(false);
        usleep(300 * 1000);
        return 0;
    });
    CHECK(r == 0);
    if (r != 0) printf("  redirect child exit %d\n", r);
    const std::string cap = read_file(capture);
    CHECK(cap.find("cannot redirect") != std::string::npos);
    CHECK(cap.find("sd_log_test stdout still works after redirect failure\n") !=
          std::string::npos);
    std::string all;
    for (const std::string &n : logs_in(dir)) if (!before.count(n)) {
        all += read_file(dir + "/" + n);
        unlink((dir + "/" + n).c_str());
    }
    CHECK(all.find("sd_log_test after redirect recovery\n") != std::string::npos);
    unlink(capture.c_str());
}

int main() {
    // Run 57: an idle frame-log pass must not fsync the card.
    CHECK(!frame_log::should_sync(0, 0));
    CHECK(frame_log::should_sync(1, 0));
    CHECK(frame_log::should_sync(0, 1));
    // Run111 C19/C20 frames companion, pure halves (frame_log.cpp is
    // not in this target's link; the thread uses exactly these):
    // segment naming, roll cap, fsync-failure accounting.
    CHECK(frame_log::segment_path("/c/fpvOS_x.frames.csv", 0) ==
          "/c/fpvOS_x.frames.csv");
    CHECK(frame_log::segment_path("/c/fpvOS_x.frames.csv", 1) ==
          "/c/fpvOS_x.1.frames.csv");
    CHECK(frame_log::segment_path("/c/fpvOS_x.frames.csv", 12) ==
          "/c/fpvOS_x.12.frames.csv");
    CHECK(!frame_log::should_roll(63u << 20, 64u << 20));
    CHECK(frame_log::should_roll(64u << 20, 64u << 20));
    CHECK(frame_log::account_chunk(100, 100, true).landed == 100);
    CHECK(frame_log::account_chunk(100, 100, true).dropped == 0);
    CHECK(frame_log::account_chunk(40, 100, true).dropped == 60);
    // fsync failed: nothing landed, whole chunk dropped-and-noted.
    CHECK(frame_log::account_chunk(100, 100, false).landed == 0);
    CHECK(frame_log::account_chunk(100, 100, false).dropped == 100);
    CHECK(frame_log::segment_to_prune(29, 30) == -1);
    CHECK(frame_log::segment_to_prune(30, 30) == 0);
    CHECK(frame_log::segment_to_prune(45, 30) == 15);
    // Run111 C18 backoff ladder, pure: first retry immediate, then
    // doubling, cap streak holds for the cooldown.
    CHECK(sd_log::reopen_delay_ms(1, 4000, 60000, 5) == 0);
    CHECK(sd_log::reopen_delay_ms(2, 4000, 60000, 5) == 4000);
    CHECK(sd_log::reopen_delay_ms(3, 4000, 60000, 5) == 8000);
    CHECK(sd_log::reopen_delay_ms(4, 4000, 60000, 5) == 16000);
    CHECK(sd_log::reopen_delay_ms(5, 4000, 60000, 5) == 60000);
    CHECK(sd_log::reopen_delay_ms(9, 4000, 60000, 5) == 60000);
    // Run111 C20/C26 partial-note accounting, pure: only a whole,
    // fsynced note clears the count; partial or unsynced re-notes
    // the full count once, never double, never silent.
    CHECK(sd_log::note_lost_left(500, 40, 40, true) == 0);
    CHECK(sd_log::note_lost_left(500, 40, 40, false) == 500);
    CHECK(sd_log::note_lost_left(500, 17, 40, true) == 500);
    CHECK(sd_log::note_lost_left(500, 0, 40, false) == 500);
    // Run111 C19 roll due, pure.
    CHECK(!sd_log::should_roll((64u << 20) - 1, 64u << 20));
    CHECK(sd_log::should_roll(64u << 20, 64u << 20));

    // One at a time on this machine: the logs of two runs (two build trees'
    // ctest) in the same folder would be pruned and counted by each other.
    const int lock = open("/tmp/kestrel_sd_log_test.lock", O_RDWR | O_CREAT | O_CLOEXEC, 0666);
    if (lock >= 0) flock(lock, LOCK_EX);
    const std::string dir = mounted_dir();
    if (dir.empty()) {
        SKIP("no tmpfs mount to stand in for the card - suite not run");
        printf("sd_log_test: %d checks, %d failed, %d skipped\n",
               checks, fails, skips);
        return getenv("SD_LOG_TEST_ALLOW_SKIP") ? 0 : 1;
    }
    // Run 49: rotation arithmetic (newest keep-1 stay, new log is keep-th).
    CHECK(sd_log::prune_count(0, 30) == 0);
    CHECK(sd_log::prune_count(29, 30) == 0);
    CHECK(sd_log::prune_count(30, 30) == 1);
    CHECK(sd_log::prune_count(31, 30) == 2);
    CHECK(sd_log::prune_count(5, 1) == 5);
    CHECK(sd_log::prune_count(5, 0) == 5);
    test_log_reaches_card(dir);
    test_late_dir_retry(dir);
    test_write_failure_reopen(dir);
    test_toggle_off_tail_lands(dir);
    test_held_discard_counted(dir);
    test_full_card_no_stub(dir);
    test_reopen_number_rescans(dir);
    test_prune_counts_only_deleted(dir);
    test_sidecar_not_a_log(dir);
    test_lost_note_requeued(dir);
    // Run111 timelines; the family cases need an empty card dir and
    // skip loud (counted, suite-failing) if earlier cases leaked.
    test_head_fsync_failure_no_stub_recovers(dir);
    test_dir_fsync_once_per_create_not_per_chunk(dir);
    test_chunk_fsync_failure_requeued_not_landed(dir);
    test_mount_identity_change_loud_adopted_once(dir);
    test_toggle_drain_timeout_counted_loud(dir);
    test_redirect_partial_failure_restores_output(dir);
    test_stub_cycle_backoff_cap_bounds_logs_and_loud(dir);
    test_rollover_bounded_family_prunes(dir);
    test_rotation_count_survives_floor_fail(dir);
    test_orphan_companions_swept_retained_kept(dir);
    test_clean_exit_with_writer_running(dir);
    test_prune_by_number(dir);
    printf("sd_log_test: %d checks, %d failed, %d skipped%s\n",
           checks, fails, skips,
           skips && !getenv("SD_LOG_TEST_ALLOW_SKIP")
               ? " - SKIPS FAIL THE GATE (SD_LOG_TEST_ALLOW_SKIP=1 to allow)"
               : "");
    if (fails) return 1;
    if (skips && !getenv("SD_LOG_TEST_ALLOW_SKIP")) return 1;
    printf("sd_log_test: all passed\n");
    return 0;
}
