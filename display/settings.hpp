#pragma once
// The display's settings (see Setting, base/settings.hpp).

#include <string>

#include "base/settings.hpp"

namespace display::setting {

// Native Ascent HDMI profile; written only after the user confirms a trial.
inline constexpr Setting<int> ascent_screen_height{"ascent_screen_height", 1080};
inline constexpr Setting<int> ascent_screen_hz{"ascent_screen_hz", 60};
// DISPLAY > Brightness on a box with a built-in panel's backlight
// (platform/backlight.hpp), percent; 0 never set: the level fpvOS starts with.
inline constexpr Setting<int> backlight_percent{"backlight_percent", 0};

// DISPLAY > Screen Mode, the screen's own (by the ID in its EDID; "" for a
// screen with none): "WxH@Hz", unset for Auto. A mode picked in the menu is
// on trial the first time: screen_mode_try names the screen and the mode,
// and is taken back at the next start (app/main.cpp).
inline MadeSetting<std::string> screen_mode(const std::string& screen_id) {
    return {screen_id.empty() ? std::string("screen_mode") : "screen_mode_" + screen_id, ""};
}
inline constexpr Setting<std::string> screen_mode_try{"screen_mode_try", ""};
// DISPLAY > Refresh Sync, the screen's own too: 0 OFF, 1 NUDGE (was ON), 2 FOLLOW (was FREE).
inline MadeSetting<int> display_lock(const std::string& screen_id) {
    return {screen_id.empty() ? std::string("display_lock") : "display_lock_" + screen_id, 0};
}
// DISPLAY > Sync To: 1 the first slice, 2 the last. Sync Margin, ms.
inline constexpr Setting<int> display_lock_slice{"display_lock_slice", 1};
inline constexpr Setting<int> display_lock_margin_ms{"display_lock_margin_ms", 0};
// The camera's own frame period as measured, one per video mode
// ("camera_period_us_1080p100"): Screen Mode Auto trims the screen's clock
// to it (DrmDevice), straight away for a mode seen before.
inline MadeSetting<float> camera_period(int lines, int fps) {
    return {"camera_period_us_" + std::to_string(lines) + "p" + std::to_string(fps), 0.0f};
}

// The renderer: each commit this long before the vblank it is for, and a
// picture less than the slack from one waits for the next; off, a commit
// at once (the deadline commit is what Refresh Sync times).
inline constexpr Setting<int> deadline_commit{"deadline_commit", 1};
inline constexpr Setting<float> commit_margin_ms{"commit_margin_ms", 1.2f};
inline constexpr Setting<float> commit_min_slack_ms{"commit_min_slack_ms", 0.6f};
// Under VRR, pictures in halves (two commits each).
inline constexpr Setting<int> vrr_halves{"vrr_halves", 1};
// The low-latency switches (app/main.cpp): a picture up before it is all
// decoded, and pictures in halves on two planes.
inline constexpr Setting<int> early_present{"early_present", 1};
inline constexpr Setting<int> video_halves{"video_halves", 1};
// Beam racing on the AR9311 screen (display/ar9311_screen.cpp): a picture
// up from its first strip, tearing allowed. Off by default: it trades a
// visible tear for ~10 ms, and only helps at 4 strips.
// 0 off, 1 on (gated: each picture waits for its last strip to arrive in
// time), 2 tear (strip 0 flips unconditionally - the smoother mode on a
// noisy link; see round4/beam-robustness-audit.md).
inline constexpr Setting<int> beam_race{"beam_race", 0};
// Slack target on the AR9311 screen (display/ar9311_screen.cpp): how long
// before the commit deadline a picture waits, us. 7000 is the safe default
// (~0.05 repeats a second); 4000 saves ~3 ms for ~0.3 repeats a second on a
// typical link. Takes effect with Beam Racing off (racing runs at
// 4000 already); the value is
// remembered while racing and applied when it stops.
inline constexpr Setting<int> slack_target_us{"slack_target_us", 7000};
// Genlock RETIRED (run 25, screen branch deleted run 40): never
// actuated (VBLANK write path),
// superseded by Camera Lock; menu row and handler removed, startup
// forces it off and ignores any stored value. The key stays defined
// so old settings files load unchanged.
inline constexpr Setting<int> genlock{"genlock", 0};
// TDD Phase (N3) RETIRED (run 25, screen branch deleted run 40):
// measured null; menu row and
// handler removed, startup forces it off and ignores any stored
// value. The key stays defined so old settings files load unchanged.
inline constexpr Setting<int> tdd_phase{"tdd_phase", 0};
// Fast Settle (DISPLAY > ADVANCED): the clock lock's settle cell
// (display/clock_lock.hpp). 0 Standard (today's values, the default),
// 1 Fast (gain 0.02 -> 0.06/s, slew 4/1 -> 40/2 ppm/s, drift cap
// 200 -> 500 ppm; settles ~35-47 s instead of ~90-150 s, settled trim
// swings more, panel may blink), 2 SCHED (run 74, gated): gain-scheduled
// acquisition only - scheduled gain, braking drift, precision-weighted
// base prior - over Standard tracking bit-for-bit once settled. Values
// outside 0..2 clamp to Standard. Applies live at the next one-second
// update, no link-up needed.
inline constexpr Setting<int> clock_lock_fast_settle{"clock_lock_fast_settle", 0};
// Commit Lead (DISPLAY > ADVANCED): how long before the vblank the
// AR9311 screen commits the newest picture, us (display/commit_lead.hpp).
// 2000 is today's lead and the default; 1200 commits 0.8 ms later, and
// the clock lock - which measures slack to the deadline, vblank less
// lead - re-centres the phase 0.8 ms later, so pictures wait 0.8 ms
// less once it has. The margin above the ~0.8 ms cliff (a commit inside
// it lands on the next vblank) drops from 1.2 ms to 0.4 ms, so a late
// wake can miss the vblank and repeat a refresh. Applies live: the next
// commit deadline and the next slack sample use the new lead.
inline constexpr Setting<int> commit_lead_us{"commit_lead_us", 2000};
// Slack Floor (DISPLAY > ADVANCED): the lowest beam-racing slack target
// the adaptive walk may step down to, us (display/slack_floor.hpp).
// 4000 is today's behaviour and the default - the beam target is 4 ms,
// loosening to 6 ms on a late flip and tightening back after 60 net
// clean seconds. A lower floor (3000/2500/2000) permits earned steps
// below 4 ms (net clean seconds, a p01 gate, no torn/refused pressure);
// any late flip still loosens straight to 6 ms. Beam racing only,
// and sub-4 floors are 540p-only (run 25: at 1080 the 10-12 ms
// span makes them infeasible; stored sub-4 is held at 4000 until a
// 540 picture runs). Applies live: raising the
// floor above the current target raises the target at once; lowering
// it only permits future step-downs.
inline constexpr Setting<int> slack_floor_us{"slack_floor_us", 4000};
// Span Target (DISPLAY > ADVANCED): derive the beam-racing slack
// target from the measured strip-span distribution,
// clamp(span_p95 - 4 ms, 4, 8) ms, raising the adaptive walk's level
// when the span demands it (display/span_target.hpp). 0 is today's
// behaviour and the default - the walk's 4/6 ms levels exactly. At
// 1080p span 10-11.6 ms the derived target is ~7.5-8 ms: up to
// +2 ms over the loosened 6 ms, bought back by not alternating into
// degraded whole-picture timing. Gated beam racing only: ignored
// in TEAR front-buffer mode (flown worse there; menu row
// disabled while TEAR is selected). Applies live within a second either way.
inline constexpr Setting<int> span_target{"span_target", 0};
// Phase Target (DISPLAY > ADVANCED, run 29): TEAR front-buffer
// mode only - a dial on the beam target, -6..+8 ms in 1 ms
// steps (display/span_target.hpp point 3). 0 is today's
// behaviour and the default; positive phases strip 0 earlier
// (pic margin up ~1 ms/step, latency up with it), negative
// later (latency down, margin down). Aim: margin p50 +3..+5 ms.
// Span Target is ignored in TEAR front mode either way (it
// worsened tearing flown there); gated mode keeps Span Target
// and ignores this. Applies live within a second.
inline constexpr Setting<int> phase_target_ms{"phase_target_ms", 0};
// Phase AUTO (DISPLAY > ADVANCED, run 77): margin-regulator TEAR
// phase. 0 MANUAL is today's behaviour and the default - the Phase
// Target dial above runs exactly. 1 AUTO (gated) owns an absolute
// beam target computed from measured span p95 + margin tail,
// slew-limited, frozen during SCHED ACQUIRE (display/phase_auto.hpp).
// No probing into tearing. The manual dial is stored untouched
// while AUTO runs and returns when AUTO is switched off.
inline constexpr Setting<int> phase_auto{"phase_auto", 0};
// Front Phase, the run 25 fixed +3.0 ms toggle Phase Target
// replaces. The key stays for migration and rollback: a stored
// 1 with no phase_target_ms stored migrates to +3 at startup,
// and the menu mirrors the dial back here (1 only at +3) so a
// rollback build reads the phase it understands.
inline constexpr Setting<int> front_phase{"front_phase", 0};
// Estimator (DISPLAY > ADVANCED, run 30): which camera-rate/phase
// estimator the panel clock lock runs. 0 CURRENT is today's stack
// (5 s fit over per-second median slack, blended, drift term) and
// the default. 1 LSQ-4S is least squares over the last 4 s of
// per-picture camera timestamps (display/lsq_estimator.hpp): rate
// from the fit (clamped +-300 ppm), phase from the fitted line,
// Camera Lock anchor from the fit when it engages. The fit runs
// in shadow either way and the screen-lock line logs its settle
// state, so the A/B compares settle time, pacing and glass on
// the same log fields. Applies live within a second.
inline constexpr Setting<int> estimator_mode{"estimator_mode", 0};
// Tear Fallback (DISPLAY > ADVANCED, run 32): the degraded
// fallback that suspends beam racing into whole-picture timing
// for the hold after 2 consecutive bad seconds (severe tears
// over budget, display/span_target.hpp point 4). 1 ON is
// today's behaviour and the default. 0 OFF never suspends -
// TEAR stays front-buffer however deep the severe tears run,
// and switching OFF mid-hold restores racing within a second;
// severe/torn counting and logging continue either way, so the
// log shows the seconds that would have tripped. Either way,
// no trip in the first 10 s after link-up (settle inhibit).
// Applies live within a second.
inline constexpr Setting<int> tear_fallback{"tear_fallback", 1};
// OSD Overlay (DISPLAY > ADVANCED, run 69): the full-screen
// ARGB overlay plane's price cell (display/osd_overlay.hpp).
// 1 ON is today's behaviour and the default. 0 OFF commits the
// plane fb=0 (disabled, not transparent) while flying, pricing
// its scanout read + blend; the menu/gallery force it back on
// while up, so OFF is always recoverable and never a flight
// mode. Applies live.
inline constexpr Setting<int> osd_overlay{"osd_overlay", 1};
// Camera Lock (DISPLAY > ADVANCED): the air unit's camera held on a
// capture-time grid this screen sends (display/cam_lock.hpp), trimming
// its frame length instead of the panel chasing it. Off by default -
// today's behaviour exactly. Needs a kestrel-air air unit that says
// camlock=1 (SC231AI only). While it holds, the panel trim freezes,
// genlock/N3 stand down (exactly one VTS owner), and Slack Floor
// steps shift the grid anchor; if the median slack is not in band by
// 15 s the panel lock resumes on its own.
inline constexpr Setting<int> cam_lock{"cam_lock", 0};
// VSync (atomic commits) or not; no display at all (benchmarks).
inline constexpr Setting<bool> vsync{"vsync", false};
inline constexpr Setting<bool> no_display{"no_display", false};
inline constexpr Setting<int> video_zpos{"video_zpos", 1};
// VRR (FreeSync over HDMI): opt-in on the goggle, where it needs fpvOS's
// kernel and a sink that declares it.
#if defined(__aarch64__) || defined(__arm__)
constexpr bool kVrrDefault = false;
#else
constexpr bool kVrrDefault = true;
#endif
inline constexpr Setting<bool> enable_vrr{"enable_vrr", kVrrDefault};

}  // namespace display::setting
