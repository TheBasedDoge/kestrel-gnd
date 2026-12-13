#pragma once
// Decode Defer shadow (run 68, round12/tail-levers.md section
// 1): ground-only, log-only measurement. VIDEO > Decode Defer
// OFF (default: today's behaviour and log lines exactly) /
// SHADOW (the strips thread classifies, at each strip 0/1 feed,
// where the previous picture's bottom strip was, and records
// centre-strip reap beside bottom-strip overlap). No sky
// command, nothing sent to the air unit, no feed order changed:
// deferring is a later, gated build, and skipping/dropping a
// bottom strip is rejected outright - it breaks that strip's
// reference chain until intra-refresh or a keyframe.
//
// The question: is there anything to defer? Each strip has its
// own Wave5 decoder instance and queue, one thread feeds them
// top-first already, and a bottom strip already in flight
// cannot be recalled. Only a bottom strip still queued unfed
// when a newer strip 0/1 is fed could be held behind it, and
// only if the shared Wave5 core serialises instances in feed
// order - which the overlap-vs-clean centre reap split prices.
// Pure classification, host-tested
// (tools/test/decode_defer_test.cpp); wave5_strips.cpp owns the
// counters. The mode lives here as one atomic so the radio
// (which owns the setting) and the strips thread share it
// without a radio dependency in hal/ (the e2e::mode pattern).
#include <atomic>
#include <cstdint>

namespace decode_defer {

inline std::atomic<int>& mode() {
    static std::atomic<int> m{0};   // 0 OFF, 1 SHADOW
    return m;
}
inline bool shadow_on() { return mode().load(std::memory_order_relaxed) == 1; }
inline int clamp_mode(int m) { return m == 1 ? 1 : 0; }
inline const char* mode_name(int m) { return m == 1 ? "SHADOW" : "OFF"; }
// The ground codec-clock setting (MHz, 0: DEFAULT), for the
// shadow line's context: reap times are not comparable across
// clock cells. Set by the radio where it applies the setting.
inline std::atomic<int>& codec_clock_mhz() {  // commanded goggle MHz
    static std::atomic<int> m{0};
    return m;
}
inline std::atomic<int>& codec_clock_actual_mhz() {  // thermal actual
    static std::atomic<int> m{0};
    return m;
}
inline std::atomic<int>& codec_clock_retained() {  // DEFAULT but live register retained raised
    static std::atomic<int> m{0};
    return m;
}

// Where the previous picture's bottom strip was when a newer
// strip 0/1 was fed.
enum class Kind {
    QueuedUnfed,  // bottom of newer-1 queued unfed: deferrable
    InFlight,     // bottom of newer-1 already fed: already spent
    DoneAbsent,   // neither queued nor in flight: done, or never came
    Older,        // queued bottom older than newer-1: backlog
                  // deeper than one picture, a different regime,
                  // counted apart and never deferred
    Keyframe,     // queued bottom of newer-1 is a keyframe:
                  // never deferrable in any actuation
};

// newer_pic: the strip 0/1 picture just fed. queued_pic /
// flight_pic: the bottom strip's queue-front / in-flight
// picture, -1 where none. queued_key: the queued bottom packet
// is a keyframe. A queued newer-or-later bottom (its own
// picture's top not yet fed - out-of-order arrival) is not the
// previous bottom at all: DoneAbsent, the previous one is gone.
inline Kind classify(int64_t newer_pic, int64_t queued_pic, bool queued_key,
                     int64_t flight_pic) {
    const int64_t prev = newer_pic - 1;
    if (queued_pic >= 0 && queued_pic < prev) return Kind::Older;
    if (queued_pic >= 0 && queued_pic == prev)
        return queued_key ? Kind::Keyframe : Kind::QueuedUnfed;
    if (flight_pic >= 0 && flight_pic == prev) return Kind::InFlight;
    return Kind::DoneAbsent;
}

// Centre reap attribution: did a bottom-strip flight overlap
// the centre strip's flight [centre_fed, centre_reap]? Overlap
// is a correlation sample, not a saving - the log prints both
// distributions and never a difference labelled gain.
inline bool overlaps(uint64_t centre_fed_us, uint64_t centre_reap_us,
                     uint64_t bottom_fed_us, uint64_t bottom_reap_us) {
    return bottom_fed_us < centre_reap_us && centre_fed_us < bottom_reap_us;
}

}  // namespace decode_defer
