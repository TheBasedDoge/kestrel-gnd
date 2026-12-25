#include "base/shell.hpp"

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <system_error>
#include <thread>

#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

int spawn_close_descriptors(posix_spawn_file_actions_t* fa) {
#if defined(__GLIBC__) && !defined(KESTREL_TEST_PORTABLE_SPAWN)
    return posix_spawn_file_actions_addclosefrom_np(fa, 3);
#else
    // musl has no addclosefrom extension. Close the open descriptors through
    // standard spawn actions; descriptors opened concurrently must use CLOEXEC.
    DIR* fds = opendir("/proc/self/fd");
    if (!fds) return errno;
    int action_error = 0;
    while (const dirent* entry = readdir(fds)) {
        char* end = nullptr;
        const long fd = strtol(entry->d_name, &end, 10);
        if (end != entry->d_name && !*end && fd >= 3 && fd != dirfd(fds)) {
            action_error = posix_spawn_file_actions_addclose(fa, int(fd));
            if (action_error) break;
        }
    }
    closedir(fds);
    return action_error;
#endif
}

// A child starts with the scheduling policy, the priority and the CPU set of
// the thread that spawned it, and hands them to everything it starts in turn.
// The menu's helpers are started from real-time threads, some pinned to one
// core (the VRX Pro's keys, its radio): the format, the Wi-Fi daemons, and the
// kestrel-gnd a helper starts again, then ran real-time or on one core, until
// the next boot. The thread that spawns is therefore put at the normal policy
// and on every core first - one made for the spawn, so the caller's own
// scheduling is not touched. (Not posix_spawn's scheduling attributes: musl
// has none, and neither libc has one for the CPU set.)
static void plain_scheduling() {
    sched_param normal{};
    const int err = pthread_setschedparam(pthread_self(), SCHED_OTHER, &normal);
    cpu_set_t every;
    CPU_ZERO(&every);
    for (int c = 0; c < CPU_SETSIZE; c++) CPU_SET(c, &every);
    const bool everywhere = sched_setaffinity(0, sizeof every, &every) == 0;   // the calling thread; the kernel keeps the cores there are
    // Said: left as it was, the helper runs real-time or on one core, as before.
    if (err || !everywhere)
        printf("shell: a helper keeps its caller's %s (%s)\n", err ? "scheduling" : "CPU set", strerror(err ? err : errno));
}

static int spawn_shell(const char* cmd);

int run_shell(const char* cmd) {
    int status = 127 << 8;
    try {
        std::thread([&] { plain_scheduling(); status = spawn_shell(cmd); }).join();
    } catch (const std::system_error& e) {
        printf("shell: a helper runs with its caller's scheduling, no thread to start it from (%s)\n", e.what());
        status = spawn_shell(cmd);   // no thread to be had: as the caller
    }
    return status;
}

// Spawned as system() does (no copy of kestrel's memory map, which fork()
// would lock the RT threads out of while it is made).
static int spawn_shell(const char* cmd) {
    char* const argv[] = { (char*)"sh", (char*)"-c", (char*)cmd, nullptr };
    posix_spawn_file_actions_t fa;
    posix_spawnattr_t at;
    posix_spawn_file_actions_init(&fa);
    if (spawn_close_descriptors(&fa)) {
        posix_spawn_file_actions_destroy(&fa);
        return 127 << 8;
    }
    posix_spawnattr_init(&at);
    sigset_t none;
    sigemptyset(&none);
    posix_spawnattr_setsigmask(&at, &none);
    posix_spawnattr_setflags(&at, POSIX_SPAWN_SETSIGMASK);
    pid_t pid = -1;
    const int err = posix_spawn(&pid, "/bin/sh", &fa, &at, argv, environ);
    posix_spawn_file_actions_destroy(&fa);
    posix_spawnattr_destroy(&at);
    if (err != 0) return 127 << 8;   // as system(): the shell "exited 127"
    int status = 0;
    while (waitpid(pid, &status, 0) < 0)
        if (errno != EINTR) return -1;
    return status;
}
