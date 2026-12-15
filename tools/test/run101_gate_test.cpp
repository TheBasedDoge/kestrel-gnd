// Run101 delivery gate: base beam target 6 -> 4 ms (Alex
// 2026-12-14 Phase -2 flight: strips too early at 6 ms base,
// Phase -2 = 4 ms target felt much better). Phase 0 is now
// that operating point. Knock-ons pinned here: Phase dial
// composition/clamp at base 4, Late escape clamp unchanged
// (negative authority -1.5 ms effective), severe tear
// threshold absolute/unchanged, and no current-state text or
// log line still claiming a 6 ms base (slack_floor_us=6000 is
// a rollback tombstone with no consumer, not the base).
#include "display/late_fraction.hpp"
#include "display/late_target.hpp"
#include "display/tear_fallback.hpp"
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
static int fails = 0;
#define CHECK(c, m) do { if (!(c)) { ++fails; std::printf("GATE FAIL %s\n", m); } \
                         else std::printf("GATE PASS %s\n", m); } while (0)
static bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }
#ifdef KESTREL_SOURCE_DIR
static std::string slurp(const char* rel) {
    std::ifstream f(std::string(KESTREL_SOURCE_DIR) + "/" + rel);
    std::ostringstream ss; ss << f.rdbuf(); return ss.str();
}
static bool contains(const std::string& hay, const char* needle) {
    return hay.find(needle) != std::string::npos;
}
#endif
int main() {
    using namespace display;
    CHECK(kBaseBeamTargetUs == 4000, "run101 base constant 4ms");
    CHECK(near(effective_beam_target_us(), 4000), "phase0 = old phase-2 point");
    CHECK(near(effective_beam_target_us(kBaseBeamTargetUs, true, -2), 2000),
          "phase-2 composes to 2ms");
    CHECK(near(effective_beam_target_us(kBaseBeamTargetUs, true, 8), 12000),
          "phase+8 composes to 12ms, dial clamp unchanged");
    CHECK(near(effective_beam_target_us(kBaseBeamTargetUs, true, -6), 500),
          "phase-6 saturates at 0.5ms floor");
    CHECK(near(effective_beam_target_us(kBaseBeamTargetUs, false, -2), 4000),
          "gated ignores dial at 4ms base");
    // Late escape clamp deliberately unchanged 2.5..10 ms:
    // offset clamp +-3 ms, negative authority -1.5 ms effective.
    CHECK(near(late_effective_target_us(kBaseBeamTargetUs, 0), 4000),
          "late offset 0 = base 4ms");
    CHECK(near(late_effective_target_us(kBaseBeamTargetUs, -3000), 2500),
          "late -3ms offset hits 2.5ms escape floor");
    CHECK(near(late_effective_target_us(kBaseBeamTargetUs, -1500), 2500),
          "late negative authority exactly -1.5ms effective");
    CHECK(near(late_effective_target_us(kBaseBeamTargetUs, 3000), 7000),
          "late +3ms offset = 7ms target");
    // Controller lower clamp derived from escape floor so
    // state == applied: -1500, not a phantom -3000.
    CHECK(LateTarget::kOffsetClampLoUs == -1500 &&
          LateTarget::kOffsetClampHiUs == 3000,
          "late offset clamp -1500/+3000 at base 4ms");
    // Severe tear threshold is absolute (half refresh), not
    // base-relative: unchanged by the base move.
    CHECK(kSevereTearMarginUs == -8000, "severe margin -8ms unchanged");
    CHECK(classify_tear(-8000) == TearClass::Severe &&
          classify_tear(-7999) == TearClass::Structural &&
          classify_tear(0) == TearClass::Clean,
          "tear classification unchanged");

    // --- Missing-floor hold (run101 scope addition) ---
    // Window truth: missing 2% of strip slots => 1% candidate
    // unreachable (pp<=0), 5% reachable; boundary missing==q
    // unreachable, just below prices.
    {
        auto mk = [](unsigned missing) {
            LateFraction lf; lf.set_expected_strips(4);
            for (int sec = 0; sec < 10; ++sec) {
                lf.add_lock_offset(sec + 0.5, 0);
                for (int i = 0; i < 240; ++i)
                    lf.add_strip(sec + 0.5, 6000, true, i % 4);
            }
            lf.add_missing_strips(9.5, int(missing));
            return lf.window(9.99, 10);
        };
        // strip_total = 2400 + missing; missing 49 => 2.0%
        auto w2 = mk(49);
        CHECK(w2.residual_unreachable[0],
              "missing 2% => 1% candidate unreachable");
        CHECK(!w2.residual_unreachable[2],
              "missing 2% => 5% candidate reachable");
        // missing 24 => 0.99% < 1% prices; 25 => 1.03% holds.
        CHECK(!mk(24).residual_unreachable[0],
              "missing just below 1% prices normally");
        CHECK(mk(25).residual_unreachable[0],
              "missing just above 1% unreachable");
        // Exact boundary: missing/(2400+missing)=1% has no
        // integer solution; pp<=0 is the equality rule in
        // code (q*total - missing <= 0), pinned by 24/25.
    }
    // Controller: unreachable holds loud, offset unchanged,
    // no slew toward clamp; recovery resumes without step;
    // in-flight decays across hold; watchdog still first.
    {
        auto good = [](double now) {
            LateTarget::Input in;
            in.now_s = now; in.tear_racing = true;
            in.inner_settled = true; in.window_valid = true;
            in.fill = 1.0; in.late_frac = 0.01; in.total = 3600;
            in.fit_valid = true; in.fit_n = 2400;
            in.fit_fill = 1.0; in.fit_missing_frac = 0.005;
            in.fit_lock_offset_n = 10;
            in.fit_raw_offset_us = 1000;  // reachable demand
            return in;
        };
        LateTarget lt; lt.set_mode(1);
        auto o = lt.tick(good(0));
        CHECK(o.delta_us > 0 && lt.offset_us() > 0,
              "reachable fit slews before hold");
        const double held_off = lt.offset_us();
        const double held_inflight = o.in_flight_us;
        for (int i = 1; i <= 4; ++i) {
            auto in = good(i * 5);
            in.fit_unreachable = true;
            in.fit_missing_frac = 0.016;  // Phase-2 log median
            in.fit_raw_offset_us = 6000;  // old +6ms demand
            o = lt.tick(in);
            CHECK(o.state == LateTarget::State::Holding &&
                  std::string(o.hold_reason) == "fit-unreachable-missing" &&
                  o.delta_us == 0 && lt.offset_us() == held_off,
                  "unreachable holds loud, offset unchanged");
        }
        CHECK(o.in_flight_us < held_inflight &&
              o.in_flight_us >= 0,
              "in-flight decays across hold, not frozen/lump-expired");
        // Recovery: missing drops below q, resumes bounded.
        o = lt.tick(good(25));
        CHECK(o.state != LateTarget::State::Holding &&
              std::fabs(o.delta_us) <= 500,
              "recovery resumes without step");
        // Candidate switch: same 1.6% missing, 2% mode prices
        // (screen passes unreachable per candidate; here the
        // flag is simply false for the 2% candidate).
        LateTarget lt2; lt2.set_mode(2);
        auto in2 = good(0); in2.fit_missing_frac = 0.016;
        in2.fit_unreachable = false;
        o = lt2.tick(in2);
        CHECK(o.state != LateTarget::State::Holding && o.delta_us > 0,
              "2% candidate prices at 1.6% missing");
        // Watchdog interaction: late far above target with
        // negative offset disarms even while unreachable
        // (safe direction: ramp toward more slack).
        LateTarget lt3; lt3.set_mode(1);
        auto in3 = good(0); in3.fit_raw_offset_us = -1000;
        lt3.tick(in3);  // offset negative
        in3 = good(5); in3.fit_unreachable = true;
        in3.late_frac = 0.05;  // > target + 2pp
        o = lt3.tick(in3);
        CHECK(o.state == LateTarget::State::WatchdogDisarm,
              "watchdog still first while unreachable");
    }
#ifdef KESTREL_SOURCE_DIR
    const std::string ascent = slurp("app/ascent_main.cpp");
    const std::string model = slurp("hud/lvgl/model.cpp");
    const std::string screen = slurp("display/ar9311_screen.cpp");
    CHECK(contains(ascent, "slack-constant=4000") &&
          !contains(ascent, "slack-constant=6000"),
          "link-up log states 4ms base");
    CHECK(contains(ascent, "constant 4ms target") &&
          !contains(ascent, "constant 6ms"),
          "phase ownership log states 4ms base");
    CHECK(contains(model, "beam slack base is constant 4.0 ms") &&
          !contains(model, "constant 6.0 ms"),
          "race menu text states 4ms base");
    CHECK(contains(screen, "kBaseBeamTargetUs") &&
          !contains(screen, "constant 6 ms"),
          "screen composes on named 4ms constant");
#endif
    std::printf(fails ? "run101 gate FAIL %d\n" : "run101 gate PASS\n", fails);
    return fails ? 1 : 0;
}
