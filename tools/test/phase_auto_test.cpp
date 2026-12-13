// Adaptive Phase AUTO (display/phase_auto.hpp), replaying the
// measured 2026-12-12 operating points. No display needed.
#include "display/phase_auto.hpp"

#include <cmath>
#include <cstdio>

namespace {
int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { ++failures; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)
bool near(double a, double b) { return std::fabs(a - b) <= 1; }

using namespace display;
PhaseAuto::Observation clean_obs() {
    PhaseAuto::Observation o;
    o.eligible = true;
    o.settled = true;
    o.span_p95_us = 11700;      // SCHED Phase 0 held
    o.margin_p50_us = -2000;
    o.slack_error_us = 200;
    o.severe = 3;
    o.pictures = 300;
    o.presented_total = 300;
    o.presented_repeat = 6;     // 2%
    o.presented_burst = 6;
    return o;
}
}  // namespace

int main() {
    // Span geometry: today's span starts at Phase 0's 6 ms target
    // and floors at 3.5 ms; compressed span earns lower, fat span
    // starts and floors higher.
    CHECK(near(phase_auto_initial_target_us(11700), 6000), "initial at span 11.7");
    CHECK(near(phase_auto_span_floor_us(11700), 3500), "floor at span 11.7");
    CHECK(near(phase_auto_initial_target_us(10000), 5500), "initial compressed span");
    CHECK(near(phase_auto_span_floor_us(10000), 3000), "floor compressed span");
    CHECK(near(phase_auto_initial_target_us(13000), 7000), "initial fat span");
    CHECK(near(phase_auto_span_floor_us(13000), 4800), "floor fat span");
    CHECK(near(phase_auto_initial_target_us(-1), 6000), "initial no span");

    // Probe: dwell windows earn nothing, then 3 clean settled
    // windows probe 0.5 ms closer, and the dwell restarts.
    {
        PhaseAuto a;
        a.enable(0, 11700);
        CHECK(near(a.target_us(), 6000), "enable target 6ms");
        auto o = clean_obs();
        CHECK(a.tick(5, o).action == PhaseAuto::Action::Hold, "dwell holds");
        CHECK(a.tick(15, o).action == PhaseAuto::Action::Hold, "dwell holds 15s");
        CHECK(a.tick(20, o).action == PhaseAuto::Action::Hold, "clean 1");
        CHECK(a.tick(25, o).action == PhaseAuto::Action::Hold, "clean 2");
        auto e = a.tick(30, o);
        CHECK(e.action == PhaseAuto::Action::Probe && near(e.from_us, 6000) &&
                  near(e.to_us, 5500),
              "3 clean windows probe to 5.5ms");
        CHECK(a.tick(35, o).reason == PhaseAuto::Reason::Dwell,
              "post-probe dwell");
    }

    // Neutral hysteresis: severe 10 (between clean 8 and bad 12)
    // neither probes nor backs off, and resets the clean streak.
    {
        PhaseAuto a;
        a.enable(0, 11700);
        auto o = clean_obs();
        a.tick(20, o);
        a.tick(25, o);
        o.severe = 10;
        auto e = a.tick(30, o);
        CHECK(e.action == PhaseAuto::Action::Hold &&
                  e.reason == PhaseAuto::Reason::None &&
                  near(a.target_us(), 6000),
              "neutral window holds");
        o.severe = 3;
        CHECK(a.tick(35, o).action == PhaseAuto::Action::Hold,
              "clean streak restarted after neutral");
    }

    // Backoff + learned floor + cooldown: two banding windows
    // retreat 0.5 ms; even long clean streaks cannot probe back
    // below the retreat point until memory decays.
    {
        PhaseAuto a;
        a.enable(0, 11700);
        auto o = clean_obs();
        o.presented_repeat = 60;  // 20% would be emergency; use 10%
        o.presented_repeat = 30;
        CHECK(a.tick(20, o).action == PhaseAuto::Action::Hold, "bad 1 holds");
        auto e = a.tick(25, o);
        CHECK(e.action == PhaseAuto::Action::Backoff &&
                  e.reason == PhaseAuto::Reason::Banding &&
                  near(e.to_us, 6500),
              "two banding windows back off to 6.5ms");
        o = clean_obs();
        // Cooldown 120 s, then 6 clean windows required; the floor
        // still blocks the probe back to 6.0 ms.
        for (int t = 45; t <= 175; t += 5) e = a.tick(t, o);
        CHECK(e.action == PhaseAuto::Action::Hold &&
                  e.reason == PhaseAuto::Reason::Floor &&
                  near(a.target_us(), 6500),
              "learned floor blocks re-probe, got reason %d target %.0f",
              int(e.reason), a.target_us());
        // Span improves >0.7 ms: memory retires, probe resumes
        // after the clean requirement (already met at the floor).
        o.span_p95_us = 10900;
        o.margin_p50_us = -1600;
        e = a.tick(180, o);
        CHECK(e.action == PhaseAuto::Action::Probe && near(e.to_us, 6000),
              "span improvement retires learned floor");
    }

    // Emergency: the Phase -6 signature backs off 1 ms at once,
    // and the 1 s path does the same without the 5 s aggregate.
    {
        PhaseAuto a;
        a.enable(0, 11700);
        auto o = clean_obs();
        o.severe = 123;
        o.margin_p50_us = -6600;
        auto e = a.tick(20, o);
        CHECK(e.action == PhaseAuto::Action::Backoff &&
                  e.reason == PhaseAuto::Reason::Emergency &&
                  near(e.to_us, 7000),
              "emergency window backs off 1ms");
        PhaseAuto b;
        b.enable(0, 11700);
        CHECK(b.tick_second(5, true, 25).action == PhaseAuto::Action::None,
              "emergency second inside dwell holds");
        e = b.tick_second(10, true, 25);
        CHECK(e.action == PhaseAuto::Action::Backoff && near(e.to_us, 7000),
              "emergency second backs off 1ms");
    }

    // Banding with severe ~0 (the first-segment failure): span
    // 15.3 ms + 2x 20% is an emergency even though severe is clean.
    {
        PhaseAuto a;
        a.enable(0, 11700);
        auto o = clean_obs();
        o.severe = 1;
        o.span_p95_us = 15300;
        o.presented_repeat = 66;
        o.presented_burst = 60;
        auto e = a.tick(20, o);
        CHECK(e.action == PhaseAuto::Action::Backoff &&
                  e.reason == PhaseAuto::Reason::Emergency,
              "banding proxy backs off despite severe ~0");
    }

    // Predicted margin: clean at margin -3.1 ms does not probe
    // into a predicted -3.6 ms budget violation.
    {
        PhaseAuto a;
        a.enable(0, 11700);
        auto o = clean_obs();
        o.margin_p50_us = -3100;
        a.tick(20, o);
        a.tick(25, o);
        auto e = a.tick(30, o);
        CHECK(e.action == PhaseAuto::Action::Hold &&
                  e.reason == PhaseAuto::Reason::PredictedMargin &&
                  near(a.target_us(), 6000),
              "predicted margin blocks probe");
    }

    // Span floor: repeated clean probes stop at 3.5 ms at span
    // 11.7 ms, never reaching the -3 ms dial's 3.0 ms target.
    {
        PhaseAuto a;
        a.enable(0, 11700);
        auto o = clean_obs();
        double t = 20;
        for (int i = 0; i < 40 && a.target_us() > 3500; ++i) {
            o.margin_p50_us = -2000 - (6000 - a.target_us());
            if (o.margin_p50_us < -3000) o.margin_p50_us = -3000;
            a.tick(t, o);
            t += 5;
        }
        CHECK(near(a.target_us(), 3500), "probes stop at span floor 3.5ms, got %.0f",
              a.target_us());
    }

    // Ineligible (camlock/gated/degraded) and unsettled windows
    // never earn probes; disable freezes the controller.
    {
        PhaseAuto a;
        a.enable(0, 11700);
        auto o = clean_obs();
        o.eligible = false;
        for (int t = 20; t <= 60; t += 5) a.tick(t, o);
        CHECK(near(a.target_us(), 6000), "ineligible never probes");
        o.eligible = true;
        o.settled = false;
        for (int t = 65; t <= 105; t += 5) a.tick(t, o);
        CHECK(near(a.target_us(), 6000), "unsettled never probes");
        a.disable();
        o.settled = true;
        for (int t = 110; t <= 150; t += 5) a.tick(t, o);
        CHECK(near(a.target_us(), 6000), "disabled never probes");
    }

    if (failures) std::printf("phase_auto: %d failures\n", failures);
    else std::printf("phase_auto: all checks passed\n");
    return failures ? 1 : 0;
}
