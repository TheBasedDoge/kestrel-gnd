#pragma once
// BUFFER DVR probe instrumentation (run 85, round14/dvr-buffer-direct.md):
// the numbers the bench gates judge - GE2D copy time, encoder submit-to-
// release time, drops - kept as a bounded ring of recent samples so a
// 3-minute recording costs no more memory than a 3-second one. Pure logic,
// host-tested (tools/test/buffer_dvr_test.cpp); dvr/buffer_recorder.cpp
// owns the thread that fills these.
#include <algorithm>
#include <cstdint>
#include <vector>

namespace dvr::buffer_probe {

// One duration distribution over the most recent kCap samples (2 minutes
// at 60 fps). count() is every sample ever added; the percentiles read
// the ring, so a long recording's p95 is its recent p95, not its first
// minute's. Percentile is nearest-rank on a sorted copy - called on the
// recorder's own low-priority thread at log time, never per frame.
class Durations {
public:
    static constexpr size_t kCap = 7200;
    void add(uint32_t us) {
        if (ring_.size() < kCap) ring_.push_back(us);
        else ring_[next_] = us;
        next_ = (next_ + 1) % kCap;
        ++count_;
        if (us > max_) max_ = us;
    }
    void clear() { ring_.clear(); next_ = 0; count_ = 0; max_ = 0; }
    uint64_t count() const { return count_; }
    uint32_t max() const { return max_; }
    // 0 when empty. pct in (0, 100].
    uint32_t percentile(int pct) const {
        if (ring_.empty()) return 0;
        std::vector<uint32_t> sorted = ring_;
        std::sort(sorted.begin(), sorted.end());
        size_t rank = (size_t(pct) * sorted.size() + 99) / 100;
        if (rank == 0) rank = 1;
        if (rank > sorted.size()) rank = sorted.size();
        return sorted[rank - 1];
    }
    uint32_t p50() const { return percentile(50); }
    uint32_t p95() const { return percentile(95); }

private:
    std::vector<uint32_t> ring_;
    size_t next_ = 0;
    uint64_t count_ = 0;
    uint32_t max_ = 0;
};

// The MP4 duration (90 kHz ticks) for a picture submitted after the
// previous one at prev_us, this one at cur_us (capture stamps, us).
// Nominal within a quarter interval (StreamRecorder's rule); a real gap
// (dropped pictures, a link stall) keeps its length, clamped to
// [1 ms, 1 s] so a clock step cannot write an absurd duration. The gap is
// charged to the picture after it - the one-frame shift the synchronous
// encoder writer forces (its packet for a picture can leave before the
// next picture's stamp is known); total duration is preserved.
inline unsigned ticks_for_delta(uint64_t prev_us, uint64_t cur_us, unsigned nominal) {
    if (!prev_us || cur_us <= prev_us) return nominal;
    uint64_t delta = cur_us - prev_us;
    if (delta < 1000) delta = 1000;
    if (delta > 1000000) delta = 1000000;
    const unsigned measured = unsigned(delta * 90000 / 1000000);
    const unsigned quarter = nominal / 4;
    if (measured + quarter >= nominal && measured <= nominal + quarter) return nominal;
    return measured ? measured : nominal;
}

// The bounded hand-off's verdict, pure so the drop rule is testable
// without a thread: a picture is taken only while accepting and the
// queue has room; everything else is a counted drop, never a wait.
inline bool queue_accepts(bool accepting, size_t queued, size_t cap) {
    return accepting && queued < cap;
}

}  // namespace dvr::buffer_probe
