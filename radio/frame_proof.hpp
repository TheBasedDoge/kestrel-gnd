#pragma once
// Is the radio on the TDD frame it was asked for? Asking (SET 16) is one thing,
// its answer another, and the frame that runs a third: this goes by the last,
// the frame's length as our radio has it now.
#include <cmath>
#include <cstdint>

namespace radio {

// The mode a frame of this length is: 2 short, 0 standard, 1 long, -1 none of
// them. Each of the six is its own length, the first three at 40 MHz, the
// others at 20 and narrower (radio/frame_edge.h).
inline int tdd_frame_mode(double us) {
    static constexpr struct { double us; int mode; } kFrames[] = {
        { 3250.56, 2 }, { 4233.60, 0 }, { 5398.40, 1 }, { 4650.88, 2 }, { 5633.92, 0 }, { 7964.80, 1 } };
    for (const auto& f : kFrames) if (std::fabs(us - f.us) < 2.0) return f.mode;
    return -1;
}
inline const char* tdd_frame_name(int mode) {
    return mode == 2 ? "SHORT" : mode == 0 ? "STANDARD" : mode == 1 ? "LONG" : "UNKNOWN";
}

// What to say about it, and when: once per ask, and a mismatch again every 30 s
// for as long as it lasts.
class FrameProof {
public:
    enum class Say { Nothing, AsAsked, Mismatch, Unknown };
    static constexpr uint64_t kSettleMs = 1000;      // a frame change takes some frames, and a read or two
    static constexpr uint64_t kGiveUpMs = 10000;     // no length by then: not known
    static constexpr uint64_t kAgainMs = 30000;
    static constexpr int kReads = 3;                 // in a row before it is a mismatch

    // asked: the mode asked for, -1 none on this link yet; asked_ms: when. us: the
    // frame's length now, 0 not known.
    Say see(int asked, uint64_t asked_ms, double us, uint64_t now_ms) {
        if (asked < 0) { said_ = Say::Nothing; wrong_ = 0; return Say::Nothing; }
        if (asked_ms != asked_ms_) { asked_ms_ = asked_ms; said_ = Say::Nothing; wrong_ = 0; }
        if (now_ms < asked_ms + kSettleMs) return Say::Nothing;
        const Say v = us <= 0 ? Say::Unknown : tdd_frame_mode(us) == asked ? Say::AsAsked : Say::Mismatch;
        wrong_ = v == Say::Mismatch ? wrong_ + 1 : 0;
        if (v == Say::Mismatch && wrong_ < kReads) return Say::Nothing;
        if (v == Say::Unknown && (said_ != Say::Nothing || now_ms < asked_ms + kGiveUpMs)) return Say::Nothing;
        if (v == said_ && (v != Say::Mismatch || now_ms < said_ms_ + kAgainMs)) return Say::Nothing;
        said_ = v;
        said_ms_ = now_ms;
        return v;
    }

private:
    Say said_ = Say::Nothing;
    uint64_t asked_ms_ = 0, said_ms_ = 0;
    int wrong_ = 0;
};

}  // namespace radio
