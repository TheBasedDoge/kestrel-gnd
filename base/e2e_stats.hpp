#pragma once
// E2E Timestamps, stage 1 (run 64, round11/e2e-timestamps.md):
// ground-only, log-only measurement. VIDEO > E2E Timestamps
// OFF (default: today's behaviour and log lines exactly) / LOG
// (the renderer's 5 s E2E line). No OSD value in stage 1 - the
// stats-screen block and counter burn-in are stage 3 of the
// design, deliberately not built here; LOG is the whole gate.
// No protocol: nothing is sent to the air unit (no sky command
// allocated; 0x5a stays the next free after Search Prune's
// 0x59), no control loop consumes any of it - measurement only,
// like the pacing stats. The mode lives here as one atomic so
// the radio (which owns the setting) and the renderer (which
// prints) share it without a new dependency either way.
#include <algorithm>
#include <atomic>
#include <cstdint>
#include <vector>

namespace e2e {

inline std::atomic<int>& mode() {
    static std::atomic<int> m{0};   // 0 OFF, 1 LOG
    return m;
}
inline bool log_on() { return mode().load(std::memory_order_relaxed) == 1; }

// Which clock the enc/rf split rests on (the total never does:
// capture is here - (d + enc), so offset error shifts capture
// and encoder-out together and only rf absorbs it). Printed
// with every E2E line; unverified figures are suppressed
// upstream as today and never reach a sample.
enum ClockQ : uint8_t {
    kClockCoarse = 0,       // 1 Hz ms offset: split good to ~1 ms
    kClockCounted = 1,      // frame edges counted, not yet verified
    kClockVerified = 2,     // counted + fastest-slice floor check
    kClockExact = 3,        // Open8030 frame stamps
};
inline const char* clock_name(int q) {
    switch (q) {
        case kClockExact: return "frame/exact";
        case kClockVerified: return "frame/verified";
        case kClockCounted: return "frame/unverified";
        default: return "coarse-ms";
    }
}

// One stage's samples in a window. The one percentile dialect
// for every E2E figure (blind spot 6): p10/p50/p90/p99/max,
// index q*(n-1) - the rule tstat_pct_sorted (air) and the
// pacing stats already use. Pure, host-tested
// (tools/test/e2e_stats_test.cpp).
struct Series {
    std::vector<uint32_t> v;
    void add(uint32_t us) { if (v.size() < 8192) v.push_back(us); }
    void clear() { v.clear(); }
    size_t n() const { return v.size(); }
    // Sort once, then pct() reads. Returns n.
    size_t finalize() { std::sort(v.begin(), v.end()); return v.size(); }
    // q_permille 0..1000 on a finalized series; -1 empty.
    int64_t pct(int q_permille) const {
        if (v.empty()) return -1;
        if (q_permille < 0) q_permille = 0;
        if (q_permille > 1000) q_permille = 1000;
        return v[(size_t)((int64_t)q_permille * (int64_t)(v.size() - 1) / 1000)];
    }
    double pct_ms(int q_permille) const {
        const int64_t x = pct(q_permille);
        return x < 0 ? -1.0 : x / 1000.0;
    }
};

}  // namespace e2e
