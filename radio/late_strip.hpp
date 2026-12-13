#pragma once
// Late strips (run 66, ground prerequisite for Queue Reorder
// actuation; round12/queue-predictive.md section 1.3): the ground
// half that must land and soak before the air may ever reorder.
// Pure classification, host-tested (tools/test/late_strip_test.cpp);
// ar8030_link_video.cpp and strip_video.cpp own the state.
//
// Today every header whose picture counter differs from the last is
// a "new picture", so a bottom strip of N arriving after strip 0 of
// N+1 (what reorder would do on purpose) re-fires new-picture
// handling and is then dropped as stale - reorder as shipped would
// silently delete exactly the strips it delays. The fix: track the
// newest picture seen (max_hseq); a header one picture behind it
// with strip index >= 1 is a late strip - not new, not stale, its
// NALs decode - while anything >= 2 pictures behind, or strip 0
// behind, keeps today's stale drop. Under FIFO nothing is ever
// late, so the late-strips counter reading 0 in flight logs is the
// soak proof this change is inert before air reorders.
#include <cstdint>

namespace late_strip {

enum class Kind {
    Same,     // same picture as the newest (delta 0)
    Forward,  // newer than the newest (delta > 0): a new picture
    Late,     // one behind, strip >= 1: decode, count, nothing else
    Behind,   // behind and not late: today's stale path decides
};

// delta is the int16 picture-counter step from the newest seen.
// cap_older: this header's capture stamp is older than the newest
// picture's (a late strip's must be; a behind header with a newer
// capture is a restart/clock case for the stale path, not a late
// strip). strip: the header says strip (KA_SLICE_STRIP); idx its
// strip index, -1 where not said.
inline Kind classify(int delta, bool strip, int idx, bool cap_older) {
    if (delta == 0) return Kind::Same;
    if (delta > 0) return Kind::Forward;
    if (delta == -1 && strip && idx >= 1 && cap_older) return Kind::Late;
    return Kind::Behind;
}

inline int delta_of(uint16_t hseq, uint16_t max_hseq) {
    return (int16_t)(uint16_t)(hseq - max_hseq);
}

// StripVideo's unwrapped picture number for one packet, against the
// newest picture anchor: a late strip keeps its own number (anchor
// - 1), it does not drag the anchor back. Forward packets advance
// the anchor (the caller stores it); same/late/behind do not.
inline int64_t packet_pic(int64_t anchor_pic, uint16_t hseq) {
    return anchor_pic + (int16_t)((uint16_t)hseq - (uint16_t)anchor_pic);
}
inline bool advances_anchor(int64_t anchor_pic, uint16_t hseq) {
    return (int16_t)((uint16_t)hseq - (uint16_t)anchor_pic) > 0;
}

// StripVideo's picture anchor, with re-base on counter regression
// (run 70, g19b9f6af flight): run 66's anchor only ever advanced,
// so when the air counter went backwards - a channel remake /
// rearm restarting seq below the anchor - every later picture
// read as behind it, picture_start's pic != anchor guard gave
// empty timing, and cap_air_us was 0 for the rest of the flight:
// LSQ starved (zero-cap +303/5 s), camlock fell back, margin
// walked. A single behind strip 0 is reorder/out-of-order and
// must not move the anchor; three consecutive advancing strip 0s
// behind it, or one more than 64 behind (the joiner's own
// restart bound), is a restarted counter: re-base onto it.
// Late strips (idx >= 1) never count toward the streak.
struct Anchor {
    int64_t pic = -1;          // newest picture, unwrapped
    int64_t regress_last = -2; // last behind strip-0 picture
    int regress_streak = 0;
    // This packet's unwrapped picture; rebased says the anchor
    // just moved backwards onto a restarted counter (the caller
    // drops per-picture timing keyed to the old numbering).
    int64_t packet(uint16_t hseq, int idx, bool& rebased) {
        rebased = false;
        if (pic < 0) { pic = hseq; return pic; }
        const int64_t this_pic = packet_pic(pic, hseq);
        const int64_t delta = this_pic - pic;
        if (delta > 0) {
            pic = this_pic;
            regress_streak = 0;
            return this_pic;
        }
        if (idx == 0 && delta < 0) {
            if (this_pic == regress_last + 1) ++regress_streak;
            else regress_streak = 1;
            regress_last = this_pic;
            if (delta < -64 || regress_streak >= 3) {
                pic = this_pic;
                regress_streak = 0;
                rebased = true;
            }
        }
        return this_pic;
    }
};

}  // namespace late_strip
