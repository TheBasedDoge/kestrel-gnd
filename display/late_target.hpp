#pragma once
// Late-band percentage target actuation (run 90, gated,
// session-only, default OFF). Adversarial shape: the null
// integral, exactly one offset state. Slow integral on late-%
// error (worst-strip phase <0 or never adopted,
// display/late_fraction.hpp), slew/deadband/clamp, manual
// Phase 0 mutually exclusive. NOT two-state, NOT quantile
// seeding: skew/LSQ/tail/jump stay logging/gate/veto, never
// add to phase. Jumps/config freeze + discard window, hold
// offset, no stepping. Learned offset never persists; link
// loss reverts to manual point and requires re-arm.
//
// Ownership: CURRENT/SCHED trim owns inner phase/slope;
// constant 6 ms base (walk tightening deleted run92); this integral owns
// only a slow offset on that level in TEAR front mode; Tear
// Fallback owns suspension. Freeze outside settled inner
// state. Candidates 1/2/5% (Alex toggle), chosen
// pre-takeoff session-only; 10% deleted
// from actuation. Depth rides beside fraction in readout.
#include <algorithm>
#include <cmath>

namespace display {

inline bool valid_late_target_pct(int pct) {
    return pct == 0 || pct == 1 || pct == 2 || pct == 5;
}
inline int late_target_candidate_index(int pct) {
    return pct == 1 ? 0 : pct == 2 ? 1 : pct == 5 ? 2 : -1;
}

struct LateTarget {
    static constexpr double kOffsetClampUs = 3000.0;  // +-3 ms
    static constexpr double kSlewUsPerTick = 50.0;  // /5s =100/10s
    static constexpr double kGainUsPerPpTick = 100.0;
