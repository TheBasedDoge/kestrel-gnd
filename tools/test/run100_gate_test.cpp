// Run100 gate: Late residual independent of lock parking
// offset (Alex 2026-12-14: "in the late fraction residual,
// subtract the lock's offset so late is independent from
// that, lock offset should be avg of the difference between
// median slack and commanded target over the 10s window").
//
// Sign derivation under test: lock parks +delta high =>
// median slack +delta, worst-strip median M +delta, lock
// offset L +delta, so priced level M-L and raw are
// invariant. Opposite sign would move raw by -2delta.
// Shift only L by +delta (phases fixed) => raw moves by
// exactly +delta. Closed loop: L is measured against a
// commanded target that includes the Late offset itself;
// desired must converge without oscillation or in-flight
// double-count, and a parking-error step must not move the
// settled offset.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include "display/late_fraction.hpp"
#include "display/late_target.hpp"

static int fails = 0;
#define CHECK(c, m) do { if (!(c)) { ++fails; \
    std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, m); } } while (0)

using display::LateFraction;
using display::LateTarget;

// Run101: medians shifted -1000 so desired (~-970) sits
// inside the -1500 tightening authority at base 4ms; the
// old fixture desired -1970 saturated and masked parking
// dependence (adversarial blocker).
static const double kMed[4] = {3500, 3000, 2500, 2000};
static double jitter(int i) { return ((i * 37) % 21 - 10) * 100.0; }

// Ten judged seconds of strip population at phase level
// shift, one lock-offset sample per second.
static LateFraction feed(double shift, double lock_offset) {
    LateFraction lf;
    lf.set_expected_strips(4);
    for (int sec = 0; sec < 10; ++sec) {
        const double t = sec + 0.5;
        lf.add_lock_offset(t, lock_offset);
        for (int i = 0; i < 60; ++i)
            for (int si = 0; si < 4; ++si)
                lf.add_strip(t, kMed[si] + shift + jitter(i), true, si);
    }
    return lf;
}

static std::string read_src(const char* rel) {
#ifdef KESTREL_SOURCE_DIR
    std::ifstream f(std::string(KESTREL_SOURCE_DIR) + "/" + rel);
    std::stringstream ss; ss << f.rdbuf(); return ss.str();
#else
    (void)rel; return {};
#endif
}
static bool contains(const std::string& hay, const char* needle) {
    return hay.find(needle) != std::string::npos;
}

int main() {
    // --- Invariance / sign ---
    const auto base = feed(0, 0).window(9.99, 10);
    std::printf("base raw %.0f priced %.0f L %.0f n %u\n",
                base.residual_raw_offset_us[0], base.priced_level_us,
                base.lock_offset_us, base.lock_offset_n);
    CHECK(base.lock_offset_valid && base.lock_offset_n == 10,
          "lock offset sample count");
    CHECK(std::fabs(base.lock_offset_us) < 1, "baseline L zero");
    CHECK(base.residual_raw_offset_us[0] > -1400 &&
          base.residual_raw_offset_us[0] < -600,
          "baseline raw inside clamps (test validity)");

    // Lock parks +700 high: phases and L both shift.
    const auto parked = feed(700, 700).window(9.99, 10);
    std::printf("parked+700 raw %.0f priced %.0f L %.0f\n",
                parked.residual_raw_offset_us[0],
                parked.priced_level_us, parked.lock_offset_us);
    CHECK(std::fabs(parked.residual_raw_offset_us[0] -
                    base.residual_raw_offset_us[0]) <= 100,
          "raw invariant to lock parking shift (bin quantization)");
    CHECK(std::fabs(parked.priced_level_us - base.priced_level_us) <= 100,
          "priced level invariant to lock parking shift");

    // Shift only L: raw moves by exactly +delta.
    const auto only_l = feed(0, 700).window(9.99, 10);
    CHECK(std::fabs(only_l.residual_raw_offset_us[0] -
                    base.residual_raw_offset_us[0] - 700) < 1,
          "raw moves +delta when only lock offset shifts");

    // Shift only phases: raw moves by -delta (old behaviour
    // when the lock offset does not follow).
    const auto only_m = feed(700, 0).window(9.99, 10);
    CHECK(std::fabs(only_m.residual_raw_offset_us[0] -
                    base.residual_raw_offset_us[0] + 700) <= 100,
          "raw moves -delta when only phases shift");

    // Equal weight per second: a bucket with two samples
    // counts once in the average.
    {
        LateFraction lf;
        lf.set_expected_strips(4);
        for (int sec = 0; sec < 10; ++sec) {
            lf.add_lock_offset(sec + 0.5, sec == 9 ? 1000 : 0);
            if (sec == 9) lf.add_lock_offset(sec + 0.6, 1000);
            for (int i = 0; i < 60; ++i)
                for (int si = 0; si < 4; ++si)
                    lf.add_strip(sec + 0.5, kMed[si] + jitter(i),
                                 true, si);
        }
        const auto w = lf.window(9.99, 10);
        CHECK(w.lock_offset_n == 10 &&
              std::fabs(w.lock_offset_us - 100) < 1,
              "lock offset equal weight per second");
    }

    // Segment reset clears L with the strip population;
    // empty L is invalid, never a faked zero.
    {
        LateFraction lf = feed(0, 500);
        lf.segment_reset(LateFraction::ResetReason::Jump);
        const auto w = lf.window(9.99, 10);
        CHECK(!w.lock_offset_valid && w.lock_offset_n == 0 &&
              w.strip_n == 0,
              "segment reset clears lock offset with population");
    }

    // Controller holds loud when the fit has no lock-offset
    // sample; same input with samples actuates.
    {
        LateTarget lt; lt.set_mode(1);
        LateTarget::Input in;
        in.now_s = 100; in.tear_racing = true;
        in.inner_settled = true; in.window_valid = true;
        in.fill = 1.0; in.late_frac = 0.01; in.total = 3600;
        in.fit_valid = true; in.fit_raw_offset_us = 1000;
        in.fit_n = 2400; in.fit_fill = 1.0;
        in.fit_missing_frac = 0; in.fit_lock_offset_n = 0;
        auto o = lt.tick(in);
        CHECK(o.state == LateTarget::State::Holding &&
              std::strcmp(o.hold_reason, "lock-offset-low") == 0 &&
              o.offset_us == 0,
              "fit holds loud with no lock-offset sample");
        // One judged second must not price ten seconds of
        // strip median (adversarial blocker 1).
        in.fit_lock_offset_n = 4; in.now_s += 5;
        o = lt.tick(in);
        CHECK(o.state == LateTarget::State::Holding &&
              o.offset_us == 0,
              "fit holds below lock-offset floor");
        in.fit_lock_offset_n = 5; in.now_s += 5;
        o = lt.tick(in);
        CHECK(o.offset_us > 0, "fit actuates with lock-offset samples");
    }

    // --- Closed loop, production objects ---
    // Note: a parking step inside the window widens the
    // pooled residual quantile (two levels), so the offset
    // may take one slew tick before recovering; priced
    // level itself is invariant. Production jump
    // segmentation should catch a step this large.
    // Lock model (test-only): effective phase level lags the
    // commanded Late offset first-order; parking error e is
    // median slack minus commanded target at settle. Strip
    // phases sit at base + x_eff + e; the L sample is
    // e + x_eff - x_cmd, exactly what production feeds.
    {
        LateFraction lf;
        lf.set_expected_strips(4);
        LateTarget lt; lt.set_mode(1);
        double x_eff = 0, e = 800;
        double max_excursion_after_step = 0;
        int delta_sign_flips_after_settle = 0, last_sign = 0;
        double settled_offset = 0;
        for (int sec = 0; sec < 300; ++sec) {
            if (sec == 140) {  // parking-error step
                settled_offset = lt.offset_us();
                e = -600;
            }
            if (sec == 210) {  // disarm/re-arm: window segments
                lt.set_mode(1);
                lf.segment_reset(LateFraction::ResetReason::Config);
                last_sign = 0;
            }
            const double x_cmd = lt.offset_us();
            x_eff += 0.35 * (x_cmd - x_eff);
            const double t = sec + 0.5;
            lf.add_lock_offset(t, e + x_eff - x_cmd);
            for (int i = 0; i < 60; ++i)
                for (int si = 0; si < 4; ++si)
                    lf.add_strip(t, kMed[si] + x_eff + e + jitter(i),
                                 true, si);
            if (sec >= 140 && sec < 210)
                max_excursion_after_step = std::max(
                    max_excursion_after_step,
                    std::fabs(lt.offset_us() - settled_offset));
            if ((sec + 1) % 5 != 0 || sec < 9) continue;
            const double now = sec + 0.99;
            const auto w = lf.window(now, 10);
            LateTarget::Input in;
            in.now_s = now; in.tear_racing = true;
            in.inner_settled = true; in.window_valid = true;
            in.fill = 1.0; in.late_frac = 0.01; in.total = 3600;
            in.fit_valid = true;
            in.fit_raw_offset_us = w.residual_raw_offset_us[0];
            in.fit_quantile_us = w.residual_quantile_us[0];
            in.fit_n = w.strip_n; in.fit_fill = w.strip_fill;
            in.fit_missing_frac = w.strip_missing_frac;
            in.fit_lock_offset_n = w.lock_offset_n;
            const auto o = lt.tick(in);
            if (sec >= 90 && sec < 140 && o.delta_us != 0) {
                const int sign = o.delta_us > 0 ? 1 : -1;
                if (last_sign && sign != last_sign)
                    ++delta_sign_flips_after_settle;
                last_sign = sign;
            }
            if (sec % 20 == 19)
                std::printf("loop sec %d offset %.0f desired %.0f "
                            "raw %.0f L %.0f priced %.0f e %.0f\n",
                            sec, o.offset_us, o.desired_us,
                            in.fit_raw_offset_us, w.lock_offset_us,
                            w.priced_level_us, e);
        }
        std::printf("loop final offset %.0f settled %.0f excursion "
                    "%.0f flips %d\n", lt.offset_us(), settled_offset,
                    max_excursion_after_step,
                    delta_sign_flips_after_settle);
        // Desired is -(priced level + quantile) at x=0, about
        // -970 for this fixture, independent of e and inside
        // the run101 -1500 tightening authority, so parking
        // dependence cannot hide behind saturation.
        CHECK(settled_offset < -700 && settled_offset > -1300,
              "closed loop settles at priced desired despite e=+800");
        CHECK(delta_sign_flips_after_settle <= 1,
              "no oscillation after settle");
        CHECK(max_excursion_after_step < 600,
              "parking-error step does not drag settled offset");
        CHECK(lt.offset_us() < -700 && lt.offset_us() > -1300 &&
              std::fabs(lt.offset_us() - settled_offset) < 300,
              "re-arm reconverges to same desired");
    }

    // --- Production wiring assertions (source truth) ---
    const std::string screen = read_src("display/ar9311_screen.cpp");
    if (!screen.empty()) {
        CHECK(contains(screen, "add_lock_offset"),
              "screen feeds lock offset");
        CHECK(contains(screen, "median - clock_lock_.target_us()"),
              "lock offset is median slack minus commanded target");
        CHECK(contains(screen, "lock-offset %+.0f lock-n %u"),
              "late fit log carries lock-offset and count");
        CHECK(!contains(screen, "lock-err"),
              "misleading lock-err field deleted");
        CHECK(contains(screen, "fit_lock_offset_n = lw10.lock_offset_n"),
              "controller input carries lock-offset count");
        CHECK(contains(screen, "!late_segment_reset_this_second"),
              "lock offset skipped on segment-reset second");
        CHECK(!contains(screen, "racing_live() && !transition_q"),
              "lock offset feeds transition seconds (pairing)");
    }
    const std::string model = read_src("hud/lvgl/model.cpp");
    if (!model.empty())
        CHECK(contains(model, "independent of lock parking offset"),
              "menu help states new Late definition");

    if (fails) std::printf("run100 gate: %d FAILURES\n", fails);
    else std::printf("run100 gate: all checks pass\n");
    return fails ? 1 : 0;
}
