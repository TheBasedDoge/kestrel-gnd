#pragma once
// Strip Overlap commanded-vs-running echo (run104, audit L16):
// the air unit already stamps the rows it actually codes past
// each strip join into every strip header (KA_H_STRIP_OV,
// parsed ground-side as SliceHeader.strip_ov); nothing compared
// it with the commanded profile. This is that comparison: pure
// state, caller feeds observations and the commanded profile,
// transitions are returned for the caller to log loud. No wire
// change. ByteCap/Early have no such header echo; their running
// truth stays the air log (bytecap5s / encoder record) until a
// report field is added by decision.
#include <atomic>
#include <cstdint>

namespace radio {

// Profile -> rows coded past each join (descriptor domain
// {0:"16", 1:"8", 2:"0"}; garbage profile reads 16, matching
// normalize/air identity-else-0).
inline int overlap_rows_for_profile(int profile) {
    return profile == 1 ? 8 : profile == 2 ? 0 : 16;
}

struct OverlapEcho {
    enum class Event { None, Fault, Recovered };

    // One judged check. applicable=false (unlinked, capability
    // absent/HELD, or strips<=1 where the air stamps 0 by
    // construction) clears any mismatch run without a fault:
    // held-loud in the menu is the truth there, not this echo.
    // observed_rows<0 = no fresh strip header; that also clears
    // the run (no evidence is not a mismatch).
    Event check(bool applicable, int commanded_profile,
                int observed_rows, int64_t now_us) {
        if (!applicable || observed_rows < 0) {
            mismatch_since_us_ = -1;
            if (fault_) { fault_ = false; return Event::Recovered; }
            return Event::None;
        }
        if (observed_rows == overlap_rows_for_profile(commanded_profile)) {
            mismatch_since_us_ = -1;
            if (fault_) { fault_ = false; return Event::Recovered; }
            return Event::None;
        }
        if (mismatch_since_us_ < 0) mismatch_since_us_ = now_us;
        // Commanded != running for over 2 s is delivery-blocking
        // (standing rule; same bound as the Late wiring fault).
        if (!fault_ && now_us - mismatch_since_us_ > 2000000) {
            fault_ = true;
            return Event::Fault;
        }
        return Event::None;
    }

    bool fault() const { return fault_; }
    int64_t mismatch_since_us() const { return mismatch_since_us_; }

private:
    int64_t mismatch_since_us_ = -1;
    bool fault_ = false;
};

// Latest strip-header observation, written on the radio thread
// (StripVideo::nal), read by the UI/landing tick. Rows -1 until
// the first strip arrives.
inline std::atomic<int>& overlap_observed_rows() {
    static std::atomic<int> rows{-1};
    return rows;
}
inline std::atomic<int64_t>& overlap_observed_us() {
    static std::atomic<int64_t> us{0};
    return us;
}
inline void overlap_observe(int rows, int64_t now_us) {
    overlap_observed_rows().store(rows, std::memory_order_relaxed);
    overlap_observed_us().store(now_us, std::memory_order_relaxed);
}

}  // namespace radio
