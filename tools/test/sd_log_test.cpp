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
#define CHECK(c) do { if (!(c)) { fails++; std::printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)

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
    if (r == 77) printf("sd_log_test: user namespace refused - full-card case skipped\n");
    CHECK(r == 0 || r == 77);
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
        printf("sd_log_test: logs already in %s - prune-count case skipped\n",
               dir.c_str());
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
        printf("sd_log_test: logs already in %s - sidecar case skipped\n",
               dir.c_str());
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

int main() {
    // Run 57: an idle frame-log pass must not fsync the card.
    CHECK(!frame_log::should_sync(0, 0));
    CHECK(frame_log::should_sync(1, 0));
    CHECK(frame_log::should_sync(0, 1));

    // One at a time on this machine: the logs of two runs (two build trees'
    // ctest) in the same folder would be pruned and counted by each other.
    const int lock = open("/tmp/kestrel_sd_log_test.lock", O_RDWR | O_CREAT | O_CLOEXEC, 0666);
    if (lock >= 0) flock(lock, LOCK_EX);
    const std::string dir = mounted_dir();
    if (dir.empty()) {
        printf("sd_log_test: no tmpfs mount to stand in for the card - skipped\n");
        return 0;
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
    test_clean_exit_with_writer_running(dir);
    test_prune_by_number(dir);
    printf(fails ? "sd_log_test: %d FAILED\n" : "sd_log_test: all passed\n", fails);
    return fails ? 1 : 0;
}
