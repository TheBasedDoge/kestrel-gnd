#pragma once
#include "hal/vdec.hpp"
#include "display/ascent_mode.hpp"
#include "base/damage.hpp"
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

namespace display {
class ScreenError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};
// Video DMA-BUF and ARGB UI have independent producers. Hardware blends them
// at scanout; the presenter retains each buffer until flip completion.
class PlaneScreen : public hal::FrameSink {
  public:
    // Copies into a free UI scanout buffer on the caller's thread. Never waits
    // for video or a vblank; a busy ring drops the update rather than video.
    virtual void overlay(const uint32_t *argb, unsigned width, unsigned height) = 0;
    virtual void overlay_damage(const uint32_t *argb, unsigned width, unsigned height,
                                const std::vector<base::Damage>&) { overlay(argb, width, height); }
    // Recorded playback may intentionally stop feeding while paused. Keep its
    // last picture until an explicit decoder flush; live reception times out.
    virtual void hold_video(bool) {}
    // Which air unit the pictures come from (its radio MAC, hex): a screen
    // that follows the camera keeps each one's camera rate.
    virtual void set_source(const std::string&) {}
    // Beam racing (Ar9311Screen only): show a picture from its first strip.
    // Other screens ignore it.
    virtual void set_beam_race(bool) {}
    // Beam racing mode (Ar9311Screen only): 0 off, 1 gated, 2 tear (flip
    // strip 0 unconditionally). Other screens ignore it; the default keeps
    // the old bool behaviour.
    virtual void set_beam_race_mode(int mode) { set_beam_race(mode != 0); }
    // Slack target (Ar9311Screen only): how long before the commit deadline
    // a picture waits, us. Other screens ignore it.
    virtual void set_slack_target_us(double) {}
    // Fast Settle (Ar9311Screen only): the clock lock's trim-step retune
    // (display/clock_lock.hpp) - Standard or the faster gain/slew preset.
    // Applies live; other screens ignore it.
    virtual void set_fast_settle(bool) {}
    // Commit Lead (Ar9311Screen only): how long before the vblank the
    // screen commits, us - 2000 (the default) or 1200
    // (display/commit_lead.hpp). Applies live; other screens ignore it.
    virtual void set_commit_lead_us(int) {}
    // Slack Floor (Ar9311Screen only): the lowest adaptive beam slack
    // target, us - 4000 (the default, today's behaviour), 3000, 2500
    // or 2000 (display/slack_floor.hpp). Applies live; other screens
    // ignore it.
    virtual void set_slack_floor_us(int) {}
    // Span Target (Ar9311Screen only): beam target derived from the
    // measured span p95 (display/span_target.hpp). Off is today's
    // target. Applies live; other screens ignore it.
    virtual void set_span_target(bool) {}
    // Phase Target (Ar9311Screen only): TEAR front-buffer mode
    // only, beam target dial -6..+8 ms in 1 ms steps
    // (display/span_target.hpp). 0 is today's target, +3 the
    // old Front Phase toggle ON. Applies live; other screens
    // ignore it.
    virtual void set_phase_target_ms(int) {}
    // Estimator (Ar9311Screen only): 0 CURRENT (today's stack),
    // 1 LSQ-4S (4 s least squares over camera timestamps).
    // Applies live; other screens ignore it.
    virtual void set_estimator_mode(int) {}
    // Pipeline config change (Ar9311Screen only, run 39): a menu
    // toggle that steps the ready-cap pipeline delay - 1 video
    // mode, 2 Codec Clock, 3 Strips, 4 Early Strip. The LSQ fit
    // assumes that delay constant, so the screen resets it at
    // its next tick instead of reading the step as a rate.
    // Other screens ignore it.
    virtual void note_pipeline_config_change(int) {}
    // Tear Fallback (Ar9311Screen only): ON (default) is today's
    // degraded trip - 2 bad seconds suspend racing into
    // whole-picture timing for the hold. OFF never suspends;
    // severe/torn counting continues. Applies live; other
    // screens ignore it.
    virtual void set_tear_fallback(bool) {}
    // Race Mode's raise of the effective Slack Floor (us, 0 none) and
    // its Degraded Hold (seconds, 30 today): the user's Slack Floor
    // is a permission ceiling, the ladder may raise the effective
    // floor at R1/R2 and shorten the degraded hold at R2. Raising
    // lifts the live target at once; lowering only permits future
    // earned step-downs. Other screens ignore both.
    virtual void set_race_slack_raise_us(int) {}
    virtual void set_degraded_hold_s(int) {}
    // Genlock (Ar9311Screen only): the air unit's camera phase chases this
    // panel's vblank. Other screens ignore it. The sender carries the phase
    // error (us, + = the camera's frame starts late) to the air unit; the
    // screen calls it at most once a second, on its own thread. Set once at
    // startup, before the screen's thread starts.
    virtual void set_genlock(bool) {}
    virtual void set_genlock_sender(std::function<void(int32_t)>) {}
    // TDD Phase / N3 (Ar9311Screen only): the air unit's camera phase
    // chases the radio's TDD frame instead of this panel's vblank. Other
    // screens ignore it. The sender carries on/off to the air unit; the
    // screen calls it when the setting changes, on the menu thread. While
    // it is on, genlock stands down: exactly one loop owns the camera VTS.
    virtual void set_tdd_phase(bool) {}
    virtual void set_tdd_phase_sender(std::function<void(int)>) {}
    // Camera Lock (Ar9311Screen only): the air unit's camera held on a
    // capture-time grid this screen sends (display/cam_lock.hpp). The
    // sender carries the grid (enable, period us x 256, anchor low 32
    // bits on the air clock) to the air unit; the screen calls it on
    // its own thread. cam_lock_fallback: the guard tripped and the
    // panel lock resumed - the menu shows it, so ON never lies.
    virtual void set_cam_lock(bool) {}
    virtual void set_cam_lock_sender(std::function<void(bool, uint32_t, uint32_t)>) {}
    virtual bool cam_lock_fallback() const { return false; }
    struct VideoStats {
        uint64_t stamp_us = 0;
        int width = 0, height = 0, fps = 0;
        float latency_ms = -1;
        uint64_t pts_us = 0; // timestamp of the last completed video flip
        // The last decoded picture this pipeline could not scan out (its size
        // or format): dropped, not shown, not a display failure.
        uint64_t rejected_us = 0;
        int rejected_width = 0, rejected_height = 0;
    };
    virtual VideoStats video_stats() const { return {}; }
    virtual bool supports_mode(AscentMode mode) const { return mode == AscentMode{}; }
    virtual void run() = 0;
    virtual uint64_t presented() const = 0;
    // Completed flips which replaced the UI buffer, independently of video.
    virtual uint64_t overlay_presented() const { return 0; }
    virtual bool failed() const = 0;
};
} // namespace display
