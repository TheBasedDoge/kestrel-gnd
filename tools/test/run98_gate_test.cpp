// Run98 gate: one offset candidate, symmetric level catch-up,
// frame-rate pulse servo, step-aware rate history (retained).
#include "display/clock_lock.hpp"
#include "display/capture_fit.hpp"
#include <cmath>
#include <cstdio>
using display::ClockLock;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { ++fails; std::printf("FAIL "); \
    std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

static ClockLock settled() {
    ClockLock q(-190); q.set_beam_race(true); q.set_beam_target_us(6000);
    q.set_settle_mode(2); q.seed_saved_rate(-190);
    for (int sec = 0; sec < 60; ++sec)
        q.update(sec, 6000, 16667, true, 2, false);
    return q;
}
// One judged second with 60 Hz servo/ramp plant, camera -190.
static double plant_second(ClockLock& q, int sec, double slack,
                           double* dev_integral = nullptr,
                           int event = 2,
                           bool suppress_off_target = false) {
    double prev = q.trim_ppm();
    double trim = q.update(sec, slack, 16667, true, event,
                           suppress_off_target);
    double dev_int = 0;
    for (int f = 0; f < 60; ++f) {
        double tt = sec + f / 60.0;
        double applied = q.pulse_active() ? q.pulse_servo(tt)
            : prev + (trim - prev) * f / 60.0;
        q.note_applied_trim(tt, applied);
        dev_int += (applied - q.base_ppm()) / 60.0;
        slack += (applied + 190) / 60.0;
    }
    double end = q.pulse_active() ? q.pulse_servo(sec + 1.0) : trim;
    q.note_applied_trim(sec + 1.0, end);
    if (dev_integral) *dev_integral = dev_int;
    return slack;
}

int main() {
    // Symmetric level catch-up, sub-threshold 1 ms both ways.
    for (double step : {1000.0, -1000.0}) {
        auto q = settled();
        double base0 = q.base_ppm();
        unsigned hist0 = q.history_n(), seg0 = q.segment_id();
        double slack = 6000 + step;
        double extreme = slack;
        for (int sec = 60; sec < 100; ++sec) {
            slack = plant_second(q, sec, slack);
            extreme = step > 0 ? std::min(extreme, slack)
                               : std::max(extreme, slack);
        }
        std::printf("level step %+.0f triggers %u slack %.0f extreme %.0f "
                    "peak %.0f dur %.2f base %.1f->%.1f hist %u->%u seg %u->%u\n",
                    step, q.level_trigger_count(), slack, extreme,
                    q.last_pulse().peak_dev_ppm, q.last_pulse().duration_s,
                    base0, q.base_ppm(), hist0, q.history_n(),
                    seg0, q.segment_id());
        CHECK(q.level_trigger_count() == 1, "level fire once step %+.0f", step);
        CHECK(q.candidate_info().evidence & ClockLock::kEvLevel,
              "level evidence flag");
        CHECK(std::fabs(slack - (6000 + std::copysign(300.0, step))) < 250,
              "level residual buffer slack %.0f step %+.0f", slack, step);
        CHECK(step > 0 ? extreme > 5950 : extreme < 6050,
              "level no cross target extreme %.0f", extreme);
        CHECK(q.last_pulse().peak_dev_ppm <= 500.1, "level cap500");
        CHECK(std::fabs(q.base_ppm() - base0) < 5, "level base retained");
        CHECK(q.history_n() >= hist0 - 5, "history retained %u->%u",
              hist0, q.history_n());
        CHECK(q.segment_id() == seg0 + 1, "one segment per candidate");
        CHECK(!q.pulse_active(),
              "deviation returned to base");
    }
    // Gradual excess (200 us/s, below cumulative 300 gate).
    {
        auto q = settled(); double slack = 6000;
        for (int sec = 60; sec < 72 && !q.level_trigger_count(); ++sec) {
            slack += 200;
            slack = plant_second(q, sec, slack);
        }
        CHECK(q.level_trigger_count() == 1, "gradual level fire");
        CHECK(!(q.candidate_info().evidence & ClockLock::kEvCumulative),
              "gradual not cumulative");
    }
    // Noise / single second neither direction.
    for (double step : {1000.0, -1000.0}) {
        auto q = settled();
        q.update(60, 6000 + step, 16667, true, 2, false);
        for (int sec = 61; sec < 70; ++sec)
            q.update(sec, 6000, 16667, true, 2, false);
        CHECK(q.level_trigger_count() == 0, "single second no level");
        auto q2 = settled();
        for (int sec = 60; sec < 80; ++sec)
            q2.update(sec, 6000 + (sec % 2 ? step : -step),
                      16667, true, 2, false);
        CHECK(q2.level_trigger_count() == 0, "alternating noise no level");
    }
    // Cancel on return, both directions.
    for (double step : {1000.0, -1000.0}) {
        auto q = settled(); double slack = 6000 + step; int sec = 60;
        for (; sec < 80 && !q.level_trigger_count(); ++sec)
            slack = plant_second(q, sec, slack);
        CHECK(q.pulse_active(), "cancel setup pulse active");
        q.update(sec, 6000 - std::copysign(100.0, step),
                 16667, true, 2, false);
        std::printf("cancel step %+.0f corr %.0f cancels %u why %s\n", step,
                    q.jump_correction_us(), q.pulse_cancel_count(),
                    ClockLock::pulse_cancel_name(q.last_cancel().cancel));
        CHECK(q.jump_correction_us() == 0 && q.pulse_cancel_count() >= 1,
              "cancel on return step %+.0f", step);
        for (int f = 0; f < 600 && q.pulse_active(); ++f)
            q.pulse_servo(sec + f / 60.0);
        CHECK(!q.pulse_active(), "cancel deviation returns");
    }
    // Target step / Late lowering must not arm; genuine jump
    // after target settled does.
    {
        auto q = settled();
        for (int k = 0; k < 5; ++k) {
            q.note_target_step(-200);
            q.set_beam_target_us(6000 - 200 * (k + 1));
            for (int sec = 60 + k * 5; sec < 65 + k * 5; ++sec)
                q.update(sec, 6000, 16667, true, 2, false);
        }
        CHECK(q.level_trigger_count() == 0,
              "Late lowering target steps do not arm level");
        // Target settled at 5000, slack at target, then genuine
        // +1 ms offset step at constant target.
        for (int sec = 85; sec < 100; ++sec)
            q.update(sec, 5000, 16667, true, 2, false);
        double slack = 6000;
        for (int sec = 100; sec < 130 && !q.level_trigger_count(); ++sec)
            slack = plant_second(q, sec, slack);
        CHECK(q.level_trigger_count() == 1,
              "genuine offset after target settled fires");
    }
    // Deficit median level fire (percentiles never reach SCHED).
    {
        auto q = settled(); double slack = 5000;
        for (int sec = 60; sec < 90 && !q.level_trigger_count() && !q.jump_count(); ++sec)
            slack = plant_second(q, sec, slack);
        CHECK(q.level_trigger_count() == 1 || q.jump_count() >= 1,
              "deficit median candidate fire");
        CHECK(q.candidate_info().evidence &
              (ClockLock::kEvMedian | ClockLock::kEvLevel),
              "deficit median/level evidence flag %u",
              q.candidate_info().evidence);
        CHECK(!q.inner_settled(), "Late held during deficit pulse");
    }
    // Frame servo timing/overshoot for jump corrections.
    for (double corr : {1500.0, 2000.0, 3000.0}) {
        auto q = settled(); double slack = 6000 - corr;
        double overshoot = 0, dev_int = 0;
        for (int sec = 60; sec < 90; ++sec) {
            double before = slack;
            slack = plant_second(q, sec, slack, &dev_int);
            overshoot = std::max(overshoot, slack - 6000);
            (void)before; (void)dev_int;
        }
        for (int sec = 90; sec < 95; ++sec) {
            slack = plant_second(q, sec, slack);
            overshoot = std::max(overshoot, slack - 6000);
        }
        std::printf("servo corr %.0f dur %.2f peak %.0f slack %.0f over %.0f\n",
                    corr, q.last_pulse().duration_s,
                    q.last_pulse().peak_dev_ppm, slack, overshoot);
        CHECK(q.last_pulse().peak_dev_ppm <= 500.1, "servo cap500");
        CHECK(overshoot < 100, "servo overshoot %.0f", overshoot);
        CHECK(std::fabs(slack - 6000) < 200, "servo recovers %.0f", slack);
        CHECK(q.last_pulse().duration_s > 3 &&
              q.last_pulse().duration_s < 10, "servo duration %.2f",
              q.last_pulse().duration_s);
    }
    {   // Applied dev integral exactness across a judged second.
        auto q = settled(); double slack = 3000, dev_int = 0;
        for (int sec = 60; sec < 63; ++sec)
            slack = plant_second(q, sec, slack, &dev_int);
        q.update(63, slack, 16667, true, 2, false);
        std::printf("applied dev-int %.1f avg %.1f\n", dev_int,
                    q.applied_dev_avg_last());
        CHECK(std::fabs(q.applied_dev_avg_last() - dev_int) < 30,
              "applied dev integral exactness");
    }
    // Consolidation equivalence: no double fire/segment.
    {
        auto q = settled(); unsigned seg0 = q.segment_id();
        q.update(60, 3000, 16667, true, 2, false);  // immediate
        unsigned jumps = q.jump_count();
        q.update(61, 3000, 16667, true, 2, false);
        q.update(62, 3000, 16667, true, 2, false);
        CHECK(q.jump_count() == jumps && q.segment_id() == seg0 + 1 &&
              q.candidate_fire_count() == 1,
              "immediate no double fire/segment jumps %u seg %u",
              q.jump_count(), q.segment_id());
        CHECK(q.candidate_info().evidence & ClockLock::kEvMedian,
              "immediate median evidence");
    }
    {
        // Latched double-step: one segment, accumulated offset.
        auto q = settled(); unsigned seg0 = q.segment_id();
        q.update(60, 4000, 16667, false);
        q.update(61, 2000, 16667, false);
        CHECK(std::fabs(q.pending_jump_us() + 4000) < 100,
              "latch accumulates %.0f", q.pending_jump_us());
        CHECK(q.segment_id() == seg0 + 2, "latch double-step two segments");
        q.update(62, 2000, 16667, true, 2, false);
        CHECK(q.jump_correction_us() > 3500, "latch fires full");
        CHECK(q.segment_id() == seg0 + 2, "latch fire no re-segment");
    }
    {
        // Latched return cancels, no pulse.
        auto q = settled();
        q.update(60, 3000, 16667, false);
        q.update(61, 6000, 16667, true, 2, false);
        CHECK(q.jump_correction_us() == 0 && !q.pulse_active(),
              "latch return cancel");
    }
    {
        // Distribution shift alone (median unchanged; p05 is
        // margin/logging only, never passed to SCHED): no
        // candidate, no segment, no pulse, no freeze.
        auto q = settled(); unsigned jumps = q.jump_count();
        unsigned seg0 = q.segment_id();
        for (int sec = 60; sec < 70; ++sec)
            q.update(sec, 6000, 16667, true, 2, false);
        CHECK(q.jump_count() == jumps && q.segment_id() == seg0 &&
              q.jump_correction_us() == 0 && q.slope_freeze_s() == 0 &&
              q.candidate_info().state == ClockLock::CandidateState::Idle,
              "percentile-shift alone no candidate/segment/pulse");
    }
    {
        // Sub-threshold median deficit: level channel fires.
        auto q = settled(); double slack = 5000;
        for (int sec = 60; sec < 90 && !q.level_trigger_count(); ++sec)
            slack = plant_second(q, sec, slack);
        CHECK(q.level_trigger_count() == 1,
              "median deficit level fire");
        // Run101: cumulative deleted (collapsed into Level);
        // gradual err is Level's channel, no cumulative bit.
        auto c = settled(); double sl = 6000;
        for (int sec = 60; sec < 75 && !c.level_trigger_count(); ++sec) {
            sl -= 200; sl = plant_second(c, sec, sl);
        }
        CHECK(!(c.candidate_info().evidence & ClockLock::kEvCumulative),
              "cumulative deleted evidence %u", c.candidate_info().evidence);
        auto e = settled();
        e.update(60, 3000, 16667, true, 1, false);
        e.update(61, 3000, 16667, true, 1, false);
        CHECK(e.jump_correction_us() == 0 && e.pending_jump_us() == 0,
              "event switch no pulse");
    }
    // Review blockers: gap-resume stale integral, latch partial
    // return, servo stall step, config-cancel deviation return.
    {
        auto q = settled(); double slack = 3000;
        q.update(60, slack, 16667, true, 2, false);
        unsigned jumps = q.jump_count();
        for (int f = 0; f < 60 * 10; ++f) {
            double tt = 60 + f / 60.0;
            double applied = q.pulse_active() ? q.pulse_servo(tt)
                                              : q.trim_ppm();
            q.note_applied_trim(tt, applied);
            slack += (applied + 190) / 60.0;
        }
        q.update(71, slack, 16667, true, 2, false);  // gap resume
        q.update(72, slack, 16667, true, 2, false);
        CHECK(q.jump_count() == jumps && q.jump_correction_us() == 0,
              "gap resume no spurious opposite pulse jumps %u corr %.0f",
              q.jump_count(), q.jump_correction_us());
    }
    {
        auto q = settled();
        q.update(60, 0, 16667, false, 2, false);      // latch -6000
        q.update(61, 700, 16667, true, 2, false);     // partial return
        // Not cancelled: fires the reduced -5300 offset at once
        // (err still +5300, far outside the return band).
        CHECK(q.jump_correction_us() > 4000,
              "latch partial return fires reduced offset %.0f",
              q.jump_correction_us());
    }
    {
        auto q = settled();
        q.update(60, 3000, 16667, true, 2, false);
        double trim = q.trim_ppm();
        for (int f = 1; f <= 24; ++f) trim = q.pulse_servo(60 + f / 60.0);
        double stalled = q.pulse_servo(70.0);
        CHECK(std::fabs(stalled - trim) <= 250.0 * 0.05 + 0.01,
              "servo stall step capped 50ms %.2f ppm",
              std::fabs(stalled - trim));
    }
    {
        auto q = settled();
        q.update(60, 3000, 16667, true, 2, false);
        for (int f = 1; f <= 24; ++f) q.pulse_servo(60 + f / 60.0);
        q.note_config_change();
        CHECK(q.jump_correction_us() == 0 && q.pulse_active(),
              "config cancel servo keeps deviation return");
        for (int f = 0; f < 60 * 5 && q.pulse_active(); ++f)
            q.pulse_servo(61 + f / 60.0);
        CHECK(!q.pulse_active() &&
              std::fabs(q.trim_ppm() - q.base_ppm()) < 0.01,
              "config cancel deviation returned to base");
    }
    // Step-aware history: 1 ms step mid-window, base not tilted,
    // history retained (uncorrected bias would be ~33 ppm/45 s).
    {
        auto q = settled(); double slack = 7000;
        unsigned hist0 = q.history_n();
        for (int sec = 60; sec < 140; ++sec)
            slack = plant_second(q, sec, slack);
        std::printf("step-fit base %.1f hist %u->%u segments %u slack %.0f\n",
                    q.base_ppm(), hist0, q.history_n(),
                    q.history_segments(), slack);
        CHECK(std::fabs(q.base_ppm() + 190) < 10,
              "step fit base unbiased %.1f", q.base_ppm());
        CHECK(q.history_n() >= 40 && q.segment_id() >= 1,
              "step fit history retained n %u seg %u",
              q.history_n(), q.history_segments());
    }
    // Capture fit step intercept: +1 ms done step mid-window.
    {
        display::CaptureFit f; const double period = 16663.5;
        for (int pic = 0; pic < 660; ++pic) {
            if (pic == 330) f.note_step();
            for (int strip = 0; strip < 4; ++strip) {
                double cap = 1e9 + pic * period + strip * 4000.0;
                double done = 2e9 + (cap - 1e9) * 1.00002 +
                    strip * 500.0 + (pic >= 330 ? 1000.0 : 0.0);
                f.feed(cap, uint64_t(done), strip);
            }
        }
        auto r = f.result(period);
        std::printf("capture step slope %.1f n %u segments %u base %.1f\n",
                    r.slope_ppm, r.n, r.segments, r.base_candidate_ppm);
        CHECK(r.valid && std::fabs(r.slope_ppm - 20) < 5,
              "capture step slope unbiased %.1f", r.slope_ppm);
        CHECK(r.n > 2000 && r.segments == 2,
              "capture history retained n %u seg %u", r.n, r.segments);
    }
    // Parallel-audit blockers: delayed capture note, latched
    // double-step segments, Late-on level, event-switch level.
    {
        display::CaptureFit f; const double period = 16663.5;
        double step_done = 0;
        for (int pic = 0; pic < 660; ++pic) {
            if (pic == 510) f.note_step(step_done, 2e9 + (510 * period) * 1.00002 + 1000.0);  // detected 3 s late
            for (int strip = 0; strip < 4; ++strip) {
                double cap = 1e9 + pic * period + strip * 4000.0;
                double done = 2e9 + (cap - 1e9) * 1.00002 +
                    strip * 500.0 + (pic >= 330 ? 1000.0 : 0.0);
                if (pic == 390 && strip == 0) step_done = done;  // since: end of step second
                f.feed(cap, uint64_t(done), strip);
            }
        }
        auto r = f.result(period);
        std::printf("capture delayed-note slope %.1f n %u seg %u retained %u excluded %u\n",
                    r.slope_ppm, r.n, r.segments,
                    f.last_step_retained(), f.last_step_excluded());
        CHECK(r.valid && std::fabs(r.slope_ppm - 20) < 5,
              "capture delayed note slope unbiased %.1f", r.slope_ppm);
        CHECK(r.n > 1500 && r.segments == 2 &&
              f.last_step_excluded() <= 760,
              "capture history retained, transition/intermediate excluded n %u retained %u excluded %u",
              r.n, f.last_step_retained(), f.last_step_excluded());
    }
    {
        auto q = settled(); unsigned seg0 = q.segment_id();
        q.update(60, 4000, 16667, false, 2, false);
        q.update(61, 2000, 16667, false, 2, false);
        CHECK(q.segment_id() == seg0 + 2,
              "latched double-step two segments %u", q.segment_id());
        double slack = 2000;
        for (int sec = 62; sec < 150; ++sec)
            slack = plant_second(q, sec, slack);
        std::printf("double-step base %.1f slack %.0f\n",
                    q.base_ppm(), slack);
        CHECK(std::fabs(q.base_ppm() + 190) < 10,
              "double-step base unbiased %.1f", q.base_ppm());
    }
    {
        // Late armed, stable target: genuine offset fires level;
        // Late lowering steps alone do not arm it.
        auto q = settled();
        for (int sec = 60; sec < 85; ++sec) {
            if (sec % 5 == 0) q.note_target_step(-200);
            q.update(sec, 6000, 16667, true, 2, false);
        }
        CHECK(q.level_trigger_count() == 0,
              "Late lowering does not arm level (Late-on)");
        double slack = 7000;
        for (int sec = 85; sec < 120 && !q.level_trigger_count(); ++sec)
            slack = plant_second(q, sec, slack);
        CHECK(q.level_trigger_count() == 1,
              "Late-on constant-target level fires");
    }
    {
        auto q = settled();
        for (int sec = 60; sec < 75; ++sec)
            q.update(sec, 3000, 16667, true, 1, false);
        CHECK(q.jump_correction_us() == 0 && !q.pulse_active() &&
              q.level_trigger_count() == 0,
              "event switch no level fire at 15 s");
    }
    {
        // Step-back during level pulse: strong median jump must
        // fire, not strand deficit on slow drift.
        auto q = settled(); double slack = 7000; int sec = 60;
        for (; sec < 90 && !q.level_trigger_count(); ++sec)
            slack = plant_second(q, sec, slack);
        CHECK(q.level_trigger_count() == 1, "step-back setup level fire");
        slack -= 2000;  // step back past target in one second
        unsigned jumps = q.jump_count();
        for (int end = sec + 40; sec < end; ++sec)
            slack = plant_second(q, sec, slack);
        std::printf("step-back jumps %u slack %.0f\n", q.jump_count(), slack);
        CHECK(q.jump_count() > jumps && std::fabs(slack - 6000) < 400,
              "step-back jump fires, slack recovered %.0f", slack);
    }
    {
        // 30 Hz servo cadence: braking still holds.
        auto q = settled(); double slack = 3000, overshoot = 0;
        q.update(60, slack, 16667, true, 2, false);
        for (int f = 0; f < 30 * 20; ++f) {
            double tt = 60 + f / 30.0;
            double applied = q.pulse_active() ? q.pulse_servo(tt)
                                              : q.trim_ppm();
            q.note_applied_trim(tt, applied);
            slack += (applied + 190) / 30.0;
            overshoot = std::max(overshoot, slack - 6000);
            if (f % 30 == 29 && f < 30 * 19)
                q.update(61 + f / 30, slack, 16667, true, 2, false);
        }
        std::printf("30hz servo slack %.0f overshoot %.0f\n", slack, overshoot);
        CHECK(overshoot < 150 && std::fabs(slack - 6000) < 200,
              "30hz servo overshoot %.0f slack %.0f", overshoot, slack);
    }
    {
        // Under-correction: +600 step during level pulse, level
        // refires after completion instead of stranding.
        auto q = settled(); double slack = 7000; int sec = 60;
        for (; sec < 90 && !q.level_trigger_count(); ++sec)
            slack = plant_second(q, sec, slack);
        slack += 1000;
        for (int end = sec + 40; sec < end; ++sec)
            slack = plant_second(q, sec, slack);
        std::printf("under-correct lvl %u slack %.0f\n",
                    q.level_trigger_count(), slack);
        CHECK(q.level_trigger_count() >= 2 &&
              std::fabs(slack - 6000) < 500,
              "level refires under-corrected slack %.0f", slack);
    }
    {
        // Gap resume after level fire: level refires.
        auto q = settled(); double slack = 5000; int sec = 60;
        for (; sec < 90 && !q.level_trigger_count(); ++sec)
            slack = plant_second(q, sec, slack);
        sec += 10; slack = 5000;  // judged gap, resume deficit
        for (int end = sec + 40; sec < end; ++sec)
            slack = plant_second(q, sec, slack);
        std::printf("gap-resume lvl %u slack %.0f\n",
                    q.level_trigger_count(), slack);
        CHECK(q.level_trigger_count() >= 2 &&
              std::fabs(slack - 6000) < 500,
              "level refires after gap resume slack %.0f", slack);
    }
    {
        // Event cancel during level pulse: servo completion of
        // the deviation return must not re-arm level at the new
        // event's level (review blocker).
        auto q = settled(); double slack = 7000; int sec = 60;
        for (; sec < 90 && !q.level_trigger_count(); ++sec)
            slack = plant_second(q, sec, slack);
        for (int end = sec + 30; sec < end; ++sec)
            slack = plant_second(q, sec, 6900, nullptr, 1);
        std::printf("event-cancel lvl %u slack %.0f\n",
                    q.level_trigger_count(), slack);
        CHECK(q.level_trigger_count() == 1,
              "event cancel not undone by completion lvl %u",
              q.level_trigger_count());
    }
    {
        // Jump extension upgrades pulse reason Level->Jump;
        // completion must still re-arm level for the residual
        // (review blocker).
        auto q = settled(); double slack = 7000; int sec = 60;
        for (; sec < 90 && !q.level_trigger_count(); ++sec)
            slack = plant_second(q, sec, slack);
        slack += 2000;  // jump extension during level pulse
        for (int end = sec + 15; sec < end; ++sec)
            slack = plant_second(q, sec, slack);
        slack += 1100;  // late residual step
        for (int end = sec + 40; sec < end; ++sec)
            slack = plant_second(q, sec, slack);
        std::printf("jump-upgrade lvl %u slack %.0f\n",
                    q.level_trigger_count(), slack);
        CHECK(q.level_trigger_count() >= 2 &&
              std::fabs(slack - 6000) < 500,
              "level refires after jump upgrade lvl %u slack %.0f",
              q.level_trigger_count(), slack);
    }
    for (double resume_slack : {6900.0, 5100.0}) {
        // Gap + event switch during/after level pulse: resume
        // at the new population's level must not refire
        // (review blocker; have_=false skips candidate branch).
        auto q = settled();
        double slack = resume_slack > 6000 ? 7000 : 5000;
        int sec = 60;
        for (; sec < 90 && !q.level_trigger_count(); ++sec)
            slack = plant_second(q, sec, slack);
        sec += 10;  // judged gap, event changes in the gap
        for (int end = sec + 30; sec < end; ++sec)
            slack = plant_second(q, sec, resume_slack, nullptr, 1);
        std::printf("gap-event resume %.0f lvl %u slack %.0f\n",
                    resume_slack, q.level_trigger_count(), slack);
        CHECK(q.level_trigger_count() == 1,
              "gap+event no refire resume %.0f lvl %u",
              resume_slack, q.level_trigger_count());
    }
    {
        // Gap + event switch, no prior pulse: no level fire at
        // the new population level.
        auto q = settled(); int sec = 70; double slack = 6000;
        for (int end = sec + 30; sec < end; ++sec)
            slack = plant_second(q, sec, 6900, nullptr, 1);
        std::printf("gap-event nopulse lvl %u slack %.0f\n",
                    q.level_trigger_count(), slack);
        CHECK(q.level_trigger_count() == 0,
              "gap+event no pulse lvl %u", q.level_trigger_count());
    }
    {
        // Weak Returned cancel on the event-switch second must
        // not skip the disarm.
        auto q = settled(); double slack = 7000; int sec = 60;
        for (; sec < 90 && !q.level_trigger_count(); ++sec)
            slack = plant_second(q, sec, slack);
        slack = plant_second(q, sec++, 5700, nullptr, 1);
        for (int end = sec + 30; sec < end; ++sec)
            slack = plant_second(q, sec, 6900, nullptr, 1);
        std::printf("weak-return-event lvl %u slack %.0f\n",
                    q.level_trigger_count(), slack);
        CHECK(q.level_trigger_count() == 1,
              "weak return switch no refire lvl %u",
              q.level_trigger_count());
    }
    // Run112: SCHED level recovery fires at all Phase offsets.
    // suppress_off_target=true is the Phase!=0 watchdog
    // suppression; it must no longer suppress level, either sign.
    for (double step : {1000.0, -1000.0}) {
        auto q = settled(); double slack = 6000 + step;
        for (int sec = 60; sec < 90 && !q.level_trigger_count(); ++sec)
            slack = plant_second(q, sec, slack, nullptr, 2, true);
        std::printf("run112 phase-offset level step %+.0f triggers %u "
                    "diverged %u\n", step, q.level_trigger_count(),
                    q.diverged());
        CHECK(q.level_trigger_count() == 1,
              "level fires under watchdog suppression step %+.0f", step);
        CHECK(q.diverged() == 0,
              "watchdog suppression unchanged step %+.0f", step);
    }
    {
        // Dial-step timeline: Phase dial +2 ms, slack follows
        // halfway (explained innov, no jump) and err +1 ms
        // persists. Pending-step block + 10 s inhibit: no fire
        // through the inhibit; fires after (streak) even though
        // Phase!=0 keeps suppress_off_target=true throughout.
        auto q = settled();
        q.note_target_step(2000);
        q.set_beam_target_us(8000);
        for (int sec = 60; sec < 70; ++sec)
            q.update(sec, 7000, 16667, true, 2, true);
        CHECK(q.level_trigger_count() == 0 && q.jump_count() == 0,
              "dial follow no fire during inhibit lvl %u jumps %u",
              q.level_trigger_count(), q.jump_count());
        int fire_sec = -1;
        for (int sec = 70; sec < 80 && !q.level_trigger_count(); ++sec) {
            q.update(sec, 7000, 16667, true, 2, true);
            if (q.level_trigger_count()) fire_sec = sec;
        }
        std::printf("run112 dial-step fire sec %d lvl %u\n", fire_sec,
                    q.level_trigger_count());
        CHECK(q.level_trigger_count() == 1 && fire_sec >= 72,
              "dial persistent err fires after inhibit sec %d", fire_sec);
    }
    {
        // Late-armed equivalent, small target step: Late lowers
        // target 200 us (consumed sec 60, inhibit to sec 70),
        // then sustained excess err -1 ms. No fire during the
        // inhibit; the small step does not suppress level after.
        auto q = settled();
        q.note_target_step(-200);
        q.set_beam_target_us(5800);
        q.update(60, 6000, 16667, true, 2, false);
        for (int sec = 61; sec < 70; ++sec)
            q.update(sec, 6800, 16667, true, 2, false);
        CHECK(q.level_trigger_count() == 0,
              "Late small-step no fire during inhibit");
        int fire_sec = -1;
        for (int sec = 70; sec < 80 && !q.level_trigger_count(); ++sec) {
            q.update(sec, 6800, 16667, true, 2, false);
            if (q.level_trigger_count()) fire_sec = sec;
        }
        std::printf("run112 late-step fire sec %d lvl %u\n", fire_sec,
                    q.level_trigger_count());
        CHECK(q.level_trigger_count() == 1 && fire_sec >= 72,
              "Late persistent err fires after inhibit sec %d", fire_sec);
    }
    std::printf(fails ? "run98 gate FAILED %d\n" : "run98 gate PASS\n", fails);
    return fails ? 1 : 0;
}
