#pragma once
// Camera Lock ground sender (display/ar9311_screen.cpp drives it once a
// second; the air loop is kestrel-air camera/camlock.c, KA_CMD_CAM_LOCK
// 0x4b). Upstream has the air loop and no sender; this is ours.
//
// The ground sends a capture-time grid on the air clock: a period (the
// panel's refresh, trim frozen while the lock holds) and an anchor, one
// capture time on it. The anchor is computed ONCE from a median pair -
// the picture whose slack was the median, its capture pts paired with
// its ready time in the screen - as
//
//     anchor = pts_median + (median_slack - target_slack)
//
// (slack over target: pictures ready too early, capture later). It is
// then re-sent unchanged every 2.5 s and shifted when the target
// moves (Slack Floor step, loosening, Commit Lead) by
// cam_lock_anchor_shift_us below - a target RAISE moves the anchor
// EARLIER (capture earlier, slack larger), the opposite sign to the
// target delta; the caller once passed the target delta itself, so
// every raise under Camera Lock phased strip 0 later by the raise
// instead of earlier (Span Target ON in TEAR front mode measurably
// worsened tearing, run 24 flight; a loosening 4 -> 6 ms likewise
// drove the median 2 ms under target until the fallback guard
// resumed the panel lock). It is NEVER recomputed from fresh
// medians, or the grid would
// chase the jitter it exists to remove. A fresh anchor is computed
// only on engage and on a ready-event change (degraded whole-picture,
// beam racing toggled, source/mode change), where the old grid's
// meaning changed with the event.
//
// Fallback guard: if the median slack is not within target +-0.5 ms by
// 15 s after engage/re-anchor (sim settle 2.5-4.3 s), the air side is
// not holding - the screen sends disable, resumes the panel lock, and
// latches fallback until the setting is toggled. Settled is not a
// latch either (run 73, 2026-12-12 flight): camlock settled for the
// first time on device, then median slack sat ~8 ms against a 3 ms
// target for the whole flight with trim frozen and severe tears
// 25-50/window - settled had latched on a band crossing and nothing
// ever re-checked it, and switching estimator/profile could not help
// because the grid owns sensor phase either way. A settled lock whose
// median stays >1.5 ms off target for 5 consecutive seconds falls
// back the same way; the panel lock it returns to is the known-good
// CURRENT behaviour. Run 75 audit: a steady off-target slack is
// exactly what an anchor computed from a transient median pair
// produces (the grid then holds the wrong phase perfectly), and
// one engage event cannot distinguish that from a constant
// calibration offset - so the first settled-then-lost re-anchors
// once from a fresh (steady) median pair instead of falling back.
// If the fresh anchor also settles then loses by a similar amount,
// that is the calibration-constant evidence, and it falls back.
// Pure logic, tested
// without a display (tools/test/cam_lock_test.cpp), like
// display/slack_floor.hpp. Default OFF: never engaged, never sends.
#include <cmath>
#include <cstdint>

namespace display {

inline constexpr uint64_t kCamLockResendUs = 2500000;   // re-send the same grid
inline constexpr uint64_t kCamLockGuardUs = 15000000;   // settle by then or fall back
inline constexpr double kCamLockBandUs = 500;           // median within target +- this
inline constexpr double kCamLockLostBandUs = 1500;      // settled but this far off...
inline constexpr int kCamLockLostTicks = 5;             // ...for this many 1 s ticks: fall back

// How far the anchor moves when the target and/or the commit lead
// move, us (+ = capture later). Slack = deadline - ready and ready
// follows capture 1:1, so holding slack at a target raised by D
// needs capture D earlier: -(new_target - old_target). The lead
// term is the other sign: slack is measured to vblank - lead, so
// dropping the lead 2.0 -> 1.2 ms makes every slack read +0.8 ms
// with no phase change; capture 0.8 ms later (old_lead - new_lead)
// brings the reading back to the same target. Consistent with
// engage(): anchor = pts + (median - target) falls as target rises.
inline double cam_lock_anchor_shift_us(double new_target_us, double old_target_us,
                                       double old_lead_us, double new_lead_us) {
    return -(new_target_us - old_target_us) + (old_lead_us - new_lead_us);
}

struct CamLockGrid {
    bool enable = false;
    uint32_t period_q8 = 0;   // us x 256
    uint32_t anchor_low = 0;  // low 32 bits of an anchor capture time, air clock us
};

class CamLockSender {
  public:
    enum class Action { None, Send, Fallback, Reanchor };

    // Engage (or re-anchor after a ready-event change) from a median
    // pair. Always sends the new grid.
    // fresh: a new toggle-on engage (clears the one re-anchor
    // retry); a re-anchor engage preserves it.
    Action engage(uint64_t now_us, int64_t pts_median_air_us, double median_slack_us,
                  double target_us, double period_us, bool fresh = true) {
        if (fresh) retried_ = false;
        anchor_air_us_ = pts_median_air_us +
                         int64_t(std::llround(median_slack_us - target_us));
        period_us_ = period_us;
        target_us_ = target_us;
        engaged_ = true;
        settled_ = false;
        lost_ticks_ = 0;
        lost_settle_ = false;
        settle_s_ = -1;
        since_us_ = now_us;
        last_send_us_ = now_us;
        return Action::Send;
    }

    // The target and/or lead moved: shift the anchor by
    // delta_us = cam_lock_anchor_shift_us(...) (+ = capture
    // later; a target raise is a negative delta), re-send, and
    // restart the guard - the loop must re-settle on the new phase.
    Action shift(uint64_t now_us, double delta_us, double target_us, double period_us) {
        if (!engaged_) return Action::None;
        anchor_air_us_ += int64_t(std::llround(delta_us));
        period_us_ = period_us;
        target_us_ = target_us;
        settled_ = false;
        lost_ticks_ = 0;
        lost_settle_ = false;
        settle_s_ = -1;
        since_us_ = now_us;
        last_send_us_ = now_us;
        return Action::Send;
    }

    // Once a second with the median slack. Re-sends the same grid
    // every kCamLockResendUs (link loss / air restart recovery; the
    // air side lets go after 30 s of silence), records settle, and
    // trips the fallback guard.
    Action tick(uint64_t now_us, double median_slack_us) {
        if (!engaged_) return Action::None;
        const double err = wrap_us(median_slack_us - target_us_, period_us_);
        if (!settled_ && std::fabs(err) <= kCamLockBandUs) {
            settled_ = true;
            settle_s_ = double(now_us - since_us_) / 1e6;
        }
        if (!settled_ && now_us - since_us_ > kCamLockGuardUs) {
            engaged_ = false;
            return Action::Fallback;
        }
        // Settled watchdog (run 73): settled latching on a band
        // crossing while the median then sits milliseconds off
        // target froze trim at a tearing phase for a whole flight.
        if (settled_) {
            if (std::fabs(err) > kCamLockLostBandUs) {
                if (++lost_ticks_ >= kCamLockLostTicks) {
                    settled_ = false;
                    lost_ticks_ = 0;
                    lost_settle_ = true;
                    if (!retried_) {
                        // Anchor may have been computed from a
                        // transient median: re-anchor once from
                        // the now-steady median (caller sets its
                        // re-anchor flag; engage(fresh=false)).
                        retried_ = true;
                        since_us_ = now_us;
                        return Action::Reanchor;
                    }
                    engaged_ = false;
                    return Action::Fallback;
                }
            } else {
                lost_ticks_ = 0;
            }
        }
        if (now_us - last_send_us_ >= kCamLockResendUs) {
            last_send_us_ = now_us;
            return Action::Send;
        }
        return Action::None;
    }

    void disengage() { engaged_ = false; settled_ = false; lost_ticks_ = 0; retried_ = false; }

    bool engaged() const { return engaged_; }
    bool settled() const { return settled_; }
    // The last Fallback was a settled lock lost, not a settle timeout.
    bool lost_settle() const { return lost_settle_; }
    double settle_s() const { return settle_s_; }
    double target_us() const { return target_us_; }
    int64_t anchor_air_us() const { return anchor_air_us_; }

    CamLockGrid grid() const {
        CamLockGrid g;
        g.enable = engaged_;
        g.period_q8 = uint32_t(std::llround(period_us_ * 256.0));
        g.anchor_low = uint32_t(anchor_air_us_);
        return g;
    }
    static CamLockGrid disable_grid() { return CamLockGrid{}; }

    static double wrap_us(double err_us, double period_us) {
        if (period_us <= 0) return err_us;
        double e = std::fmod(err_us, period_us);
        if (e >= period_us / 2) e -= period_us;
        if (e < -period_us / 2) e += period_us;
        return e;
    }

  private:
    bool engaged_ = false;
    bool settled_ = false;
    int lost_ticks_ = 0;
    bool lost_settle_ = false;
    bool retried_ = false;  // the one settled-then-lost re-anchor is spent
    int64_t anchor_air_us_ = 0;
    double period_us_ = 0;
    double target_us_ = 0;
    double settle_s_ = -1;
    uint64_t since_us_ = 0;
    uint64_t last_send_us_ = 0;
};

}  // namespace display
