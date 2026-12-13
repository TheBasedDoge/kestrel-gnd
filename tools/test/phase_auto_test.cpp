// Phase AUTO margin regulator (display/phase_auto.hpp), replaying
// the measured 2026-12-12 operating points. No display needed.
#include "display/phase_auto.hpp"

#include <cmath>
#include <cstdio>

namespace {
int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { ++failures; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)
bool near(double a, double b) { return std::fabs(a - b) <= 1; }

using namespace display;
// SCHED Phase 0 held clean: span p95 11.7 ms, margin p50 ~-2 ms,
// tail p10 near the -5.2 ms setpoint, severe 3/5 s.
PhaseAuto::Observation clean_obs() {
    PhaseAuto::Observation o;
    o.eligible = true;
    o.settled = true;
    o.span_p95_us = 11700;
    o.margin_tail_us = -5200;
    o.slack_error_us = 200;
    o.severe = 3;
    o.pictures = 300;
    o.presented_total = 300;
    o.presented_repeat = 6;
    return o;
}
}  // namespace

int main() {
    // Pricing geometry: today's span prices Phase 0's 6 ms;
    // compressed span earns later, fat span prices earlier, bounds
    // clamp. Margin price shifts 1:1 from the tail setpoint.
    CHECK(near(phase_auto_span_target_us(11700), 6000), "span price 11.7");
    CHECK(near(phase_auto_span_target_us(10200), 4500), "span price compressed");
    CHECK(near(phase_auto_span_target_us(9200), 3500), "span price floor");
    CHECK(near(phase_auto_span_target_us(15300), 9000), "span price banding cap");
    CHECK(near(phase_auto_span_target_us(-1), 6000), "span price none");
    CHECK(near(phase_auto_initial_target_us(11700), 6000), "initial 11.7");
    CHECK(near(phase_auto_initial_target_us(15300), 7000), "initial conservative cap");
    CHECK(near(phase_auto_margin_target_us(6000, -5200), 6000), "margin price at setpoint");
    CHECK(near(phase_auto_margin_target_us(3000, -8200), 6000), "margin price true -3");
    CHECK(near(phase_auto_margin_target_us(6000, -2200), 3500), "margin price headroom clamps");

    // Clean held point: desired = current, deadband holds forever.
    // No probing: clean windows earn nothing.
    {
        PhaseAuto a;
        a.enable(0, 11700);
        auto o = clean_obs();
        for (int t = 5; t <= 120; t += 5) {
            auto e = a.tick(t, o);
            CHECK(e.action == PhaseAuto::Action::Hold, "clean holds t=%d", t);
        }
        CHECK(near(a.target_us(), 6000) && near(a.desired_us(), 6000),
              "clean point parked at 6ms");
        CHECK(a.last_reason() == PhaseAuto::Reason::Deadband, "deadband reason");
    }

    // Span compression earns latency by computation: span 10.2 ms
    // with tail improving as span shrinks prices 4.5 ms; the
    // setpoint slews 250 us per dwell, frozen windows in between
    // (ACQUIRE) neither move it nor update the EMAs.
    {
        PhaseAuto a;
        a.enable(0, 11700);
        auto o = clean_obs();
        a.tick(15, o);  // seed EMAs at the clean point
        o.span_p95_us = 10200;
        o.margin_tail_us = -3700;  // 1.5 ms more headroom at same target
        // EMA windows converge; dwell from enable is 15 s.
        PhaseAuto::Event e;
        double t = 20;
        for (; t <= 200 && a.target_us() > 4600; t += 5) {
            e = a.tick(t, o);
            if (e.action == PhaseAuto::Action::Adjust) {
                CHECK(e.to_us >= e.from_us - 250, "slew limit lowering");
                // Simulate SCHED ACQUIRE after the step: frozen.
                auto f = o;
                f.settled = false;
                f.span_p95_us = 15300;  // garbage during slew
                auto fe = a.tick(t + 2, f);
                CHECK(fe.action == PhaseAuto::Action::Hold &&
                          fe.reason == PhaseAuto::Reason::Frozen,
                      "frozen in ACQUIRE");
                CHECK(a.span_ema_us() < 12000, "EMA not polluted in ACQUIRE");
                // Margin tail follows the setpoint down 1:1.
                o.margin_tail_us -= (e.from_us - e.to_us);
            }
        }
        CHECK(a.target_us() <= 4750, "span compression lowered target, got %.0f",
              a.target_us());
        CHECK(a.desired_us() >= 4400 && a.desired_us() <= 4700,
              "desired near span price 4.5ms, got %.0f", a.desired_us());
    }

    // Margin tail demands headroom span does not: tail -8.2 ms at
    // span 11.7 prices 9.0 ms (safety slew 500 us/step), even
    // though severe is clean - measured margin, not tearing, moves it.
    {
        PhaseAuto a;
        a.enable(0, 11700);
        auto o = clean_obs();
        a.tick(15, o);
        o.margin_tail_us = -8200;
        PhaseAuto::Event e;
        for (int t = 20; t <= 120; t += 5) {
            e = a.tick(t, o);
            if (e.action == PhaseAuto::Action::Adjust) {
                CHECK(e.to_us - e.from_us <= 500, "safety slew limit");
                o.margin_tail_us += (e.to_us - e.from_us);
            }
        }
        CHECK(a.target_us() >= 8000, "tail raised target, got %.0f", a.target_us());
    }

    // Banding geometry: span 15.3 ms prices the 9 ms cap from span
    // alone, severe ~0 notwithstanding.
    {
        PhaseAuto a;
        a.enable(0, 15300);
        CHECK(near(a.target_us(), 7000), "banding start conservative");
        auto o = clean_obs();
        o.span_p95_us = 15300;
        o.margin_tail_us = -3000;
        o.severe = 1;
        o.presented_repeat = 66;
        for (int t = 15; t <= 160; t += 5) a.tick(t, o);
        CHECK(a.target_us() >= 8500, "banding span raised target, got %.0f",
              a.target_us());
        CHECK(near(a.desired_us(), 9000), "banding desired cap");
    }

    // Lowering guard: computed headroom does not spend into a
    // tearing window; raising is never guarded.
    {
        PhaseAuto a;
        a.enable(0, 11700);
        auto o = clean_obs();
        a.tick(15, o);
        o.span_p95_us = 10200;
        o.margin_tail_us = -3700;
        o.severe = 30;
        for (int t = 20; t <= 80; t += 5) a.tick(t, o);
        CHECK(near(a.target_us(), 6000), "guard blocks lowering");
        CHECK(a.last_reason() == PhaseAuto::Reason::Guard, "guard reason");
        o.severe = 3;
        o.margin_tail_us = -8200;  // now desired is above current
        o.severe = 30;             // tearing badly, raise anyway
        bool raised = false;
        for (int t = 85; t <= 160; t += 5)
            if (a.tick(t, o).action == PhaseAuto::Action::Adjust) raised = true;
        CHECK(raised && a.target_us() > 6000, "raise never guarded");
    }

    // Dwell + deadband anti-wobble: alternating span noise around
    // the clean point moves nothing; a real step waits out dwell.
    {
        PhaseAuto a;
        a.enable(0, 11700);
        auto o = clean_obs();
        for (int t = 15; t <= 200; t += 5) {
            o.span_p95_us = (t / 5) % 2 ? 11400 : 12000;
            o.margin_tail_us = (t / 5) % 2 ? -4900 : -5500;
            a.tick(t, o);
        }
        CHECK(near(a.target_us(), 6000), "noise does not wobble setpoint, got %.0f",
              a.target_us());
    }

    // Emergency second: severe burst raises 500 us once, dwell
    // prevents ratcheting.
    {
        PhaseAuto a;
        a.enable(0, 11700);
        CHECK(a.tick_second(5, true, 25).action == PhaseAuto::Action::None,
              "emergency inside dwell holds");
        auto e = a.tick_second(10, true, 25);
        CHECK(e.action == PhaseAuto::Action::Adjust && near(e.to_us, 6500),
              "emergency raises 500us");
        CHECK(a.tick_second(12, true, 25).action == PhaseAuto::Action::None,
              "emergency dwell no ratchet");
    }

    // Ineligible / unsettled / disturbance / disable freeze.
    {
        PhaseAuto a;
        a.enable(0, 11700);
        auto o = clean_obs();
        o.span_p95_us = 10200;
        o.margin_tail_us = -3700;
        o.eligible = false;
        for (int t = 15; t <= 80; t += 5) a.tick(t, o);
        CHECK(near(a.target_us(), 6000), "ineligible freezes");
        o.eligible = true;
        o.settled = false;
        for (int t = 85; t <= 150; t += 5) a.tick(t, o);
        CHECK(near(a.target_us(), 6000), "ACQUIRE freezes");
        o.settled = true;
        o.slack_error_us = 3000;
        for (int t = 155; t <= 220; t += 5) a.tick(t, o);
        CHECK(near(a.target_us(), 6000), "off-target slack freezes");
        o.slack_error_us = 0;
        a.note_disturbance(225);
        for (int t = 230; t <= 240; t += 5) a.tick(t, o);
        CHECK(near(a.target_us(), 6000), "disturbance dwell freezes");
        a.disable();
        for (int t = 300; t <= 400; t += 5) a.tick(t, o);
        CHECK(near(a.target_us(), 6000), "disabled freezes");
    }

    // Run 87: frozen means frozen. The run-82 frozen safety
    // raise was a raise-only ratchet under Standard (settled =
    // SCHED TRACK never held); deleted. AUTO prices only in
    // TRACK; caller gates Standard loud-BLOCKED, manual holds.
    // Severe safety is independent (slack floor + fallback).
    {
        PhaseAuto a;
        a.enable(0, 11700);  // target 6000
        auto o = clean_obs();
        o.settled = false;
        o.slack_error_us = -2700;
        o.span_p95_us = 15500;
        o.margin_tail_us = -9000;
        o.severe = 21;
        auto e = a.tick(20, o);
        CHECK(e.action == PhaseAuto::Action::Hold &&
                  e.reason == PhaseAuto::Reason::Frozen &&
                  a.target_us() == 6000,
              "frozen holds, no ratchet raise (target %.0f)",
              a.target_us());
        // Repeated frozen windows never move it either way.
        for (int t = 25; t < 120; t += 5) a.tick(t, o);
        CHECK(a.target_us() == 6000, "frozen never ratchets");
    }

    if (failures) std::printf("phase_auto: %d failures\n", failures);
    else std::printf("phase_auto: all checks passed\n");
    return failures ? 1 : 0;
}
