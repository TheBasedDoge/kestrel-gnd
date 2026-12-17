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
#include "display/config_landing.hpp"
#include "display/clock_lock.hpp"
#include "base/mounted_dir.hpp"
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

using display::ClockLock;
static ClockLock settled4() {
    ClockLock q(-190); q.set_beam_race(true); q.set_beam_target_us(4000);
    q.set_settle_mode(2); q.seed_saved_rate(-190);
    for (int sec = 0; sec < 60; ++sec)
        q.update(sec, 4000, 16667, true, 2, false);
    return q;
}
static double plant4(ClockLock& q, int sec, double slack) {
    double prev = q.trim_ppm();
    double trim = q.update(sec, slack, 16667, true, 2, false);
    for (int f = 0; f < 60; ++f) {
        double tt = sec + f / 60.0;
        double applied = q.pulse_active() ? q.pulse_servo(tt)
            : prev + (trim - prev) * f / 60.0;
        q.note_applied_trim(tt, applied);
        slack += (applied + 190) / 60.0;
    }
    double end = q.pulse_active() ? q.pulse_servo(sec + 1.0) : trim;
    q.note_applied_trim(sec + 1.0, end);
    return slack;
}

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

    // --- Missing-floor hold (run101; run112 strict >) ---
    // Window truth: missing 2% of strip slots => 1% candidate
    // unreachable (missing_frac > q), 5% reachable; equality
    // missing_frac == q is reachable (tail gate holds there).
    {
        auto mk = [](unsigned missing) {
            LateFraction lf; lf.set_expected_strips(4);
            for (int sec = 0; sec < 10; ++sec) {
                for (int i = 0; i < 240; ++i)
                    lf.add_strip(sec + 0.5, 6000, true, i % 4);
            }
            lf.add_missing_strips(9.5, int(missing), LateMissingClass::Unjudged);
            return lf.window(9.99, 10);
        };
        // strip_total = 2400 + missing; missing 49 => 2.0%
        auto w2 = mk(49);
        CHECK(w2.strip_unreachable[0],
              "missing 2% => 1% candidate unreachable");
        CHECK(!w2.strip_unreachable[2],
              "missing 2% => 5% candidate reachable");
        // missing 24 => 0.99% < 1% prices; 25 => 1.03% holds.
        CHECK(!mk(24).strip_unreachable[0],
              "missing just below 1% prices normally");
        CHECK(mk(25).strip_unreachable[0],
              "missing just above 1% unreachable");
        // Exact equality: 2376 present + 24 missing = 2400
        // slots, missing_frac == 1% == q: reachable, tail 0.
        {
            LateFraction lf; lf.set_expected_strips(4);
            for (int i = 0; i < 594; ++i)
                for (int si = 0; si < 4; ++si)
                    lf.add_strip(i / 60.0, 6000, true, si);
            lf.add_missing_strips(9.5, 24, display::LateMissingClass::Unjudged);
            const auto eq = lf.window(9.99, 10);
            CHECK(!eq.strip_unreachable[0] &&
                      std::fabs(eq.strip_tail_n[0]) < 1e-6,
                  "missing==q equality reachable, tail 0");
        }
    }
    // Controller: unreachable holds loud, offset unchanged,
    // no slew toward clamp; recovery resumes without step;
    // in-flight decays across hold; watchdog still first.
    {
        auto good = [](double now) {
            LateTarget::Input in;
            in.now_s = now; in.tear_racing = true;
            in.inner_settled = true; in.strip_window_valid = true;
            in.strip_fill = 1.0; in.strip_late_frac = 0.01; in.strip_total = 14400;
            in.strip_fit_valid = true; in.strip_fit_n = 2400;
            in.strip_fit_fill = 1.0; in.strip_fit_missing_frac = 0.0;
            in.strip_fit_tail_n = 24;  // q=1% of 2400, no missing
            in.strip_fit_raw_offset_us = 1000;  // reachable demand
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
            in.strip_fit_unreachable = true;
            in.strip_fit_missing_frac = 0.016;  // Phase-2 log median
            in.strip_fit_raw_offset_us = 6000;  // old +6ms demand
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
        auto in2 = good(0); in2.strip_fit_missing_frac = 0.016;
        in2.strip_fit_unreachable = false;
        in2.strip_fit_tail_n = 38;  // 2% budget net of 1.6% missing
        o = lt2.tick(in2);
        CHECK(o.state != LateTarget::State::Holding && o.delta_us > 0,
              "2% candidate prices at 1.6% missing");
        // Watchdog interaction: strip late far above target with
        // negative offset disarms even while unreachable
        // (safe direction: ramp toward more slack).
        LateTarget lt3; lt3.set_mode(1);
        auto in3 = good(0); in3.strip_fit_raw_offset_us = -1000;
        lt3.tick(in3);  // offset negative
        in3 = good(5); in3.strip_fit_unreachable = true;
        in3.strip_late_frac = 0.05;  // > target + 2pp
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
          "link fallback menu text states 4ms base");
    CHECK(contains(screen, "kBaseBeamTargetUs") &&
          !contains(screen, "constant 6 ms"),
          "screen composes on named 4ms constant");
#endif
    // --- Link-drop landing: assumed constant ---
    {
        LandingTracker e{650};
        CHECK(!e.observe(true, 650), "held boot no reset");
        CHECK(!e.observe(false, 650), "boot first landing default no reset");
        CHECK(!e.observe(false, 650), "steady landed no reset");
        CHECK(!e.observe(true, 650) && !e.observe(false, 650),
              "link drop/return same value zero resets");
        bool flap_reset = false;
        for (int i = 0; i < 5; ++i)
            flap_reset |= e.observe(true, 650) || e.observe(false, 650);
        CHECK(!flap_reset, "capability flapping same value zero resets");
        CHECK(!e.observe(true, 700) && e.observe(false, 700),
              "changed while held one reset on landing");
        CHECK(!e.observe(false, 700), "no second reset after landing");
        CHECK(!e.observe(true, 700) && !e.observe(false, 700),
              "drop/return at new value zero resets");
        LandingTracker c{0};
        CHECK(c.observe(false, 500), "boot first landing non-default resets once");
        CHECK(!c.observe(true, 500) && !c.observe(false, 500),
              "codec drop/return same air MHz zero resets");
        CHECK(!c.observe(true, 0) && c.observe(false, 0),
              "codec changed while held one reset");
#ifdef KESTREL_SOURCE_DIR
        const std::string asc = slurp("app/ascent_main.cpp");
        CHECK(contains(asc, "late target restored") &&
              !contains(asc, "session-only gated arm"),
              "late target persisted and restored");
        CHECK(contains(asc, "/mnt/sd/fpvos/recordings"),
              "dvr_dir migrated to card mount");
        CHECK(contains(asc, "assumed constant - no config reset"),
              "landing same-value log line present");
        CHECK(!contains(asc, "capability landed - config reset"),
              "old unconditional landing reset gone");
#endif
    }
    // --- Pulse correction sized by measured err (Alex) ---
    {
        auto q = settled4(); double slack = 4600; int sec = 60;
        for (int i = 0; i < 2; ++i, ++sec) slack = plant4(q, sec, slack);
        slack += 2000;
        for (int end = sec + 45; sec < end; ++sec)
            slack = plant4(q, sec, slack);
        std::printf("pulse prior-err slack %.0f corr %.0f err-fire %.0f innov %.0f jumps %u\n",
                    slack, q.last_pulse().correction0_us,
                    q.last_pulse().err_at_fire_us,
                    q.last_pulse().innov_at_fire_us, q.jump_count());
        CHECK(std::fabs(slack - 4000) < 400,
              "step with prior err lands on target not prior err");
        CHECK(q.last_pulse().correction0_us > 2300,
              "correction capped at distance to target, exceeds innov");
        CHECK(q.jump_count() == 1, "no stacking re-fire same error");
    }
    {
        auto q = settled4(); double slack = 6000; int sec = 60;
        for (int end = sec + 45; sec < end; ++sec)
            slack = plant4(q, sec, slack);
        CHECK(std::fabs(slack - 4000) < 400, "settled step lands target");
        CHECK(std::fabs(q.last_pulse().correction0_us - 2000) < 300,
              "settled correction ~= innov");
    }
    {
        auto q = settled4();
        q.update(60, 6000, 16667, true, 2, false);
        CHECK(q.pulse_active() && q.jump_correction_us() != 0,
              "crossing setup pulse active");
        q.update(61, 3700, 16667, true, 2, false);
        CHECK(q.jump_correction_us() == 0 &&
              q.last_cancel().cancel == ClockLock::PulseCancel::Returned,
              "err crossing stops spend");
    }
    {
        auto q = settled4(); double slack = 6000; int sec = 60;
        slack = plant4(q, sec++, slack);
        slack = 4300; double extreme = slack;
        for (int end = sec + 45; sec < end; ++sec) {
            slack = plant4(q, sec, slack);
            extreme = std::min(extreme, slack);
        }
        std::printf("pulse partial-return slack %.0f extreme %.0f\n",
                    slack, extreme);
        CHECK(extreme > 3700, "partial return no overshoot past target band");
        CHECK(std::fabs(slack - 4000) < 500, "partial return settles near target");
    }
    {
        // Overcorrection direction: prior err +600, step +2000
        // => err -1400, correction 1400 < innov 2000.
        auto q = settled4(); double slack = 3400; int sec = 60;
        for (int i = 0; i < 2; ++i, ++sec) slack = plant4(q, sec, slack);
        slack += 2000;
        for (int end = sec + 45; sec < end; ++sec)
            slack = plant4(q, sec, slack);
        std::printf("pulse overcorr slack %.0f corr %.0f\n",
                    slack, q.last_pulse().correction0_us);
        CHECK(q.last_pulse().correction0_us < 1700,
              "correction capped below innov when prior err opposite");
        CHECK(std::fabs(slack - 4000) < 400,
              "overcorrection direction lands on target");
    }
    {
        // Stacking: second step during pulse replaces future
        // spend with measured err, never adds remainder.
        auto q = settled4(); double slack = 6000; int sec = 60;
        slack = plant4(q, sec++, slack);
        slack += 1500;
        double extreme = slack;
        for (int end = sec + 45; sec < end; ++sec) {
            slack = plant4(q, sec, slack);
            extreme = std::min(extreme, slack);
        }
        std::printf("pulse stacking slack %.0f extreme %.0f jumps %u\n",
                    slack, extreme, q.jump_count());
        CHECK(extreme > 3600, "stacking fire no remainder overshoot");
        CHECK(std::fabs(slack - 4000) < 400, "stacking lands on target");
    }
    {
        // Big opposite-sign jump during small pulse: merged,
        // never ignored, lands on target.
        auto q = settled4(); double slack = 5500; int sec = 60;
        slack = plant4(q, sec++, slack);  // small pulse err -1500
        slack -= 4000;  // opposite step, err now large positive
        double extreme = slack;
        for (int end = sec + 45; sec < end; ++sec) {
            slack = plant4(q, sec, slack);
            extreme = std::max(extreme, slack);
        }
        std::printf("step-merge slack %.0f jumps %u disp %s\n", slack,
                    q.jump_count(),
                    ClockLock::step_disposition_name(
                        q.candidate_info().disposition));
        CHECK(q.jump_count() >= 2, "opposite step during pulse recorded");
        CHECK(std::fabs(slack - 4000) < 500,
              "opposite step during pulse lands on target");
    }
    {
        // Two steps during one pulse, opposite signs.
        auto q = settled4(); double slack = 6000; int sec = 60;
        slack = plant4(q, sec++, slack);
        slack += 2000; slack = plant4(q, sec++, slack);
        slack -= 3000;
        for (int end = sec + 45; sec < end; ++sec)
            slack = plant4(q, sec, slack);
        std::printf("two-steps slack %.0f jumps %u\n", slack, q.jump_count());
        CHECK(q.jump_count() >= 3, "both mid-pulse steps recorded");
        CHECK(std::fabs(slack - 4000) < 500, "two steps land on target");
    }
    {
        // Adversarial fixes: nested dir on mounted card counts
        // mounted; rootfs dir does not. Landing held-change
        // resets once on landing, same-value does not.
        CHECK(!mounted_dir::on_mounted_partition("/usr"),
              "rootfs dir not mounted partition");
        display::LandingTracker lt{65};
        CHECK(lt.observe(false, 65) == false, "landing default no reset");
        CHECK(lt.observe(true, 80) == false, "held no reset");
        CHECK(lt.observe(false, 80) == true, "held change resets on landing");
        CHECK(lt.observe(true, 80) == false, "held again");
        CHECK(lt.observe(false, 80) == false, "same value landing no reset");
        display::LatePending lp; lp.command(2);
        display::LateTarget ltg; lp.consume(ltg);
        lp.note_watchdog_disarm();
        CHECK(lp.commanded.load() == 2 && lp.running.load() == 0 &&
              lp.watchdog_disarmed() && !lp.wiring_fault(ltg),
              "watchdog disarm keeps commanded, no wiring fault");
        lp.note_link_loss();
        CHECK(lp.commanded.load() == 2, "link loss keeps commanded");
    }
    std::printf(fails ? "run101 gate FAIL %d\n" : "run101 gate PASS\n", fails);
    return fails ? 1 : 0;
}
