#pragma once
// The AR9311 screen's commit timing (display/ar9311_screen.cpp), as pure
// functions so the deadline/slack arithmetic is tested without a display
// (tools/test/commit_timing_test.cpp).
//
// One commit a frame, the fixed commit lead before the vblank it is for, with
// the newest picture and UI: a commit is applied at the next vblank (one
// made 0.8 ms before it still was), and only one can be pending.
// Committed as soon as a picture came, it was pending all frame - right
// after a vblank, the loop being free only then - and every picture
// decoded mid-frame waited for the vblank after next: a whole frame
// more (measured 15.6-16.6 ms from the commit to the screen, every
// picture).
//
// The lead is a fixed internal 2000 us (run87 prune; handler,
// virtual and setting deleted run99). TEAR slack is measured to
// vblank less lead, so the lead is phase geometry: zeroing it
// at the same target would be Phase -2, not free latency.
// The cost is margin: a commit made less than ~0.8 ms before the vblank
// lands on the one after (the cliff below), so the lead's margin above
// the cliff drops from 1.2 ms to 0.4 ms, and a late wake of the commit
// thread can miss the vblank and repeat a refresh.
//
// The cliff is NOT the lead: commit_vblank_for_us predicts which vblank
// a commit made now lands on, which is a property of the hardware
// (0.8 ms), not of the setting. A commit that wakes late and goes out
// between the cliff and the lead still lands on the coming vblank, at
// either lead; predicting with the lead would call it a frame late and
// miscount beam racing's torn pictures. Only the deadline moves.
#include <cmath>
#include <cstdint>

namespace display {

// The two Commit Lead values, us. 2000 is the default (today's lead);
// 1200 is the short one. Nothing else is valid: a hand-edited settings
// value must not run the commit at an unadvertised lead, least of all
// one at or under the cliff.
inline constexpr uint64_t kCommitLeadDefaultUs = 2000;
// A commit made less than this long before the vblank lands on the one
// after (measured on this screen: 0.8 ms before still landed on it).
inline constexpr uint64_t kCommitCliffUs = 800;


// When the next commit goes: the coming vblank less the lead. 0 (now)
// without a vblank to go by.
inline uint64_t commit_deadline_us(uint64_t last_vblank_us, uint64_t frame_us,
                                   uint64_t now_us, uint64_t lead_us) {
    if (!last_vblank_us || now_us < last_vblank_us || now_us - last_vblank_us > 1000000)
        return 0;
    const uint64_t next =
        last_vblank_us + ((now_us - last_vblank_us) / frame_us + 1) * frame_us;
    return next > lead_us ? next - lead_us : 0;
}

// Beam racing: the vblank a commit made now would land on, by the cliff
// (above), not the lead. 0 without a vblank to go by.
inline uint64_t commit_vblank_for_us(uint64_t last_vblank_us, uint64_t frame_us,
                                     uint64_t now_us) {
    if (!last_vblank_us || now_us < last_vblank_us || now_us - last_vblank_us > 1000000)
        return 0;
    uint64_t next =
        last_vblank_us + ((now_us - last_vblank_us) / frame_us + 1) * frame_us;
    if (next - now_us < kCommitCliffUs) next += frame_us;
    return next;
}

// Next grid vblank, no commit cliff: the beam's own schedule,
// for consumers that release at vblank itself (run105 tear hold).
// commit_vblank_for_period_us adds the cliff because a commit
// made inside it lands a refresh later; a release at vblank
// must not roll a whole period. Same anchor-age cap.
inline double next_vblank_period_us(double last_vblank_us,
                                   double period_us, uint64_t now_us) {
    // Double anchor end-to-end: flooring a fractional-period grid
    // point to integer us each adopt discards ~0.5 us at 60 Hz,
    // a cumulative 30 us/s phantom drift (run105 review).
    if (!(last_vblank_us > 0) || !(period_us > 0) ||
        double(now_us) < last_vblank_us ||
        double(now_us) - last_vblank_us > 1000000)
        return 0;
    return last_vblank_us +
           (std::floor((double(now_us) - last_vblank_us) / period_us) + 1.0) *
               period_us;
}

// Beam racing: when the scan-out reaches a picture row, for the early
// gate (ar9311_screen.cpp's early_safe). The row is the source's (the last
// strip's first row); the beam scans panel rows, and the scaler stretches
// the picture over the panel, so the row the beam reaches it at is scaled
// by panel/source. Unscaled, an upscaled picture (540p on a 1080p panel)
// read as reached a whole strip-height before the beam got there, so the
// gate refused pictures that would have made it - its 3 ms margin was
// effectively ~8.7 ms at 540p; a downscaled one read as reached late,
// which is the unsafe side. 0 where either height is unknown (the gate
// refuses).
// Double-vblank form (run 87 predicted vblank on the actual
// period grid); 0 where geometry is unknown, as below.
inline double beam_reach_us_d(double vblank_us, uint32_t source_row,
                              uint32_t source_height, uint32_t panel_height,
                              double row_time_us) {
    if (!source_height || !panel_height || !(row_time_us > 0) ||
        !(vblank_us > 0))
        return 0;
    const double panel_row = double(source_row) * double(panel_height) / double(source_height);
    return vblank_us + panel_row * row_time_us;
}

inline uint64_t beam_reach_us(uint64_t vblank_us, uint32_t source_row,
                              uint32_t source_height, uint32_t panel_height,
                              double row_time_us) {
    if (!source_height || !panel_height || !(row_time_us > 0)) return 0;
    const double panel_row = double(source_row) * double(panel_height) / double(source_height);
    return vblank_us + uint64_t(panel_row * row_time_us);
}

// Slack: how long before the commit deadline (a vblank less the lead) a
// picture ready at ready_us is ready - the first deadline not before
// it, less ready_us. The lock holds this at its target, so the deadline
// here must be the same one commit_deadline_us commits at, lead
// included, or the lock centres the phase on a deadline the commit does
// not use.
inline double commit_slack_us(uint64_t ready_us, double vblank_us, double refresh_us,
                              uint64_t lead_us) {
    const double t = double(ready_us) + double(lead_us);
    const double n = vblank_us + std::ceil((t - vblank_us) / refresh_us) * refresh_us;
    return n - t;
}

// Run 87: the same predictions on the ACTUAL (trim-derived)
// period, display/panel_period.hpp. The integer versions above
// extrapolate on the nominal grid: at trim -210 ppm the
// predicted vblank drifts from the real beam ~210 us per second
// of vblank age and sawtooths back on UI commits - a phantom
// phase term inside every slack/margin/strip-phase sample.
// These take the period as a double and return double us; the
// cliff is still the hardware's 0.8 ms, not the lead.
inline double commit_vblank_for_period_us(uint64_t last_vblank_us,
                                          double period_us,
                                          uint64_t now_us) {
    if (!last_vblank_us || !(period_us > 0) || now_us < last_vblank_us ||
        now_us - last_vblank_us > 1000000)
        return 0;
    double next = double(last_vblank_us) +
                  (std::floor(double(now_us - last_vblank_us) / period_us) +
                   1.0) * period_us;
    if (next - double(now_us) < double(kCommitCliffUs)) next += period_us;
    return next;
}

inline double commit_deadline_period_us(uint64_t last_vblank_us,
                                        double period_us, uint64_t now_us,
                                        uint64_t lead_us) {
    if (!last_vblank_us || !(period_us > 0) || now_us < last_vblank_us ||
        now_us - last_vblank_us > 1000000)
        return 0;
    const double next = double(last_vblank_us) +
                        (std::floor(double(now_us - last_vblank_us) /
                                    period_us) +
                         1.0) * period_us;
    return next > double(lead_us) ? next - double(lead_us) : 0;
}

}  // namespace display
