// The locks of base/bus.hpp that lend their holder the priority of who waits
// (PiMutex, StdPiMutex): that they are such locks, and that the kernel does
// lend it - read from /proc while a real-time thread waits, not timed: how
// long a wait gets depends on what else runs. Needs real-time scheduling, as
// root has; without it that part is skipped (77), not passed: on a receiver it
// has to end 0.
#include "base/bus.hpp"
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <mutex>
#include <sched.h>
#include <string>
#include <sys/syscall.h>
#include <thread>
#include <unistd.h>

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; std::printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)

// The priority a thread runs at now (/proc's 18th field): 20 for an ordinary
// one, -1-N for one at SCHED_FIFO N, or lent it.
static int running_at(int tid) {
    char text[512] = {};
    FILE* f = std::fopen(("/proc/self/task/" + std::to_string(tid) + "/stat").c_str(), "r");
    if (!f) return 0;
    const size_t n = std::fread(text, 1, sizeof text - 1, f);
    std::fclose(f);
    const char* at = n ? std::strrchr(text, ')') : nullptr;   // the name may hold spaces
    int priority = 0;
    if (!at || std::sscanf(at + 1, " %*c %*d %*d %*d %*d %*d %*u %*u %*u %*u %*u %*u %*u %*d %*d %d", &priority) != 1) return 0;
    return priority;
}

// What the holder of an M, an ordinary thread, runs at once a thread at
// SCHED_FIFO 20 has waited for it for up to a second; 0: refused real time.
template <class M> static int lent() {
    M m;
    std::atomic<int> holder_tid{0}, state{0};   // 0 unknown, 1 about to wait, -1 refused
    std::atomic<bool> let_go{false};
    std::thread holder([&] {
        std::lock_guard<M> l(m);
        holder_tid = int(syscall(SYS_gettid));
        while (!let_go) usleep(1000);
    });
    while (!holder_tid) usleep(1000);
    std::thread high([&] {
        sched_param p{};
        p.sched_priority = 20;
        if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &p) != 0) { state = -1; return; }
        state = 1;
        std::lock_guard<M> l(m);
    });
    while (!state) usleep(1000);
    int now = running_at(holder_tid);
    for (int i = 0; state == 1 && now == 20 && i < 1000; i++) { usleep(1000); now = running_at(holder_tid); }
    let_go = true;
    high.join();
    holder.join();
    return state < 0 ? 0 : now;
}

int main() {
    // It still is a std::mutex: a condition variable waits with it.
    {
        bus::StdPiMutex m;
        std::condition_variable cv;
        bool said = false;
        std::thread t([&] { std::lock_guard<std::mutex> l(m); said = true; cv.notify_one(); });
        std::unique_lock<std::mutex> l(m);
        CHECK(cv.wait_for(l, std::chrono::seconds(5), [&] { return said; }));
        l.unlock();
        t.join();
    }
    // What was asked for is what there is.
    { bus::PiMutex a; bus::StdPiMutex b; }
#ifdef __GLIBC__
    // The lock itself, not its count: glibc keeps the protocol in its kind.
    {
        bus::StdPiMutex pi;
        std::mutex plain;
        CHECK(pi.native_handle()->__data.__kind & 32);        // PTHREAD_MUTEX_PRIO_INHERIT_NP
        CHECK(!(plain.native_handle()->__data.__kind & 32));
    }
#endif
    bus::say_lock_protocol();
    CHECK(bus::lock_protocol().plain == 0);
    CHECK(bus::lock_protocol().inherit >= 3);

    const int plain = lent<std::mutex>();
    if (!plain) {
        std::printf("pi_mutex_test: %s; what the kernel lends needs real-time scheduling, refused here: SKIPPED\n",
                    fails ? "FAILED" : "the locks are right");
        return fails ? 1 : 77;
    }
    const int std_pi = lent<bus::StdPiMutex>(), pi = lent<bus::PiMutex>();
    std::printf("the holder, an ordinary thread, while one at FIFO 20 waits: std::mutex %d, StdPiMutex %d, PiMutex %d (-21: at FIFO 20)\n",
                plain, std_pi, pi);
    CHECK(plain == 20);
    CHECK(std_pi == -21);
    CHECK(pi == -21);
    // Text kept for after the lock.
    {
        char text[64] = {};
        FILE* f = fmemopen(text, sizeof text, "w");
        std::mutex m;
        {
            bus::AfterUnlock say(f);
            std::lock_guard<std::mutex> l(m);
            say("%d ", 1);
            say("%s", "two");
            std::fflush(f);
            CHECK(!text[0]);
        }
        std::fclose(f);
        CHECK(!std::strcmp(text, "1 two"));
    }
    if (fails) std::printf("pi_mutex_test: %d FAILED\n", fails);
    else std::printf("pi_mutex_test: all passed\n");
    return fails ? 1 : 0;
}
