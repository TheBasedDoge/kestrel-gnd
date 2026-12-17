// Run100 gate, rewritten run112: the lock-offset residual
// pricing this gate originally pinned is DELETED. Actuating
// pricing is the direct pooled strip-phase quantile, so:
//  - a uniform phase shift (lock parking +delta) moves the
//    price by exactly -delta: there is no lock-offset term
//    cancelling it, and no add_lock_offset API at all;
//  - closed loop, the Late offset absorbs parking error e
//    (settled offset = -(base quantile) - e), stably, with
//    slew/in-flight accounting and no oscillation;
//  - a parking step segments the window (production jump
//    segmentation), the tail gate holds while it refills,
//    and the offset re-settles absorbing the new e;
//  - headers carry no residual/lock-offset/priced-level
//    pricing surface and LateTarget has no picture input.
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

// Medians chosen so the pooled 1% quantile (~+80 us) plus
// parking e=+-800 keeps the settled offset inside the
// -1500/+3000 authority both ways (no saturation masking).
static const double kMed[4] = {2500, 2000, 1500, 1000};
static double jitter(int i) { return ((i * 37) % 21 - 10) * 100.0; }

// Ten judged seconds of strip population at phase level shift.
static LateFraction feed(double shift) {
    LateFraction lf;
    lf.set_expected_strips(4);
    for (int sec = 0; sec < 10; ++sec) {
        const double t = sec + 0.5;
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
    // --- Direct pricing: shift moves price, nothing cancels ---
    const auto base = feed(0).window(9.99, 10);
    std::printf("base strip raw %.0f q %.0f tail %.0f frac %.3f\n",
                base.strip_raw_offset_us[0], base.strip_quantile_us[0],
                base.strip_tail_n[0], base.strip_late_frac);
    CHECK(base.strip_raw_valid[0] && !base.strip_unreachable[0],
          "baseline strip price valid/reachable");
    CHECK(std::fabs(base.strip_tail_n[0] - 24) < 1,
          "baseline tail_n 24 at 1%% of 2400");
    CHECK(base.strip_raw_offset_us[0] > -400 &&
              base.strip_raw_offset_us[0] < 200,
          "baseline raw inside clamps (test validity)");

    // Lock parks +700 high: every strip phase +700, price
    // tightens by 700. The deleted residual+lock-offset path
    // cancelled this; direct pricing must not.
    const auto parked = feed(700).window(9.99, 10);
    std::printf("parked+700 strip raw %.0f\n",
                parked.strip_raw_offset_us[0]);
    CHECK(std::fabs(parked.strip_raw_offset_us[0] -
                    base.strip_raw_offset_us[0] + 700) <= 100,
          "raw moves -delta with parking shift (no cancellation)");
    const auto parked_lo = feed(-700).window(9.99, 10);
    CHECK(std::fabs(parked_lo.strip_raw_offset_us[0] -
                    base.strip_raw_offset_us[0] - 700) <= 100,
          "raw moves +delta with negative parking shift");

    // Segment reset clears the strip population; empty window
    // is invalid with zero population, never a faked price.
    {
        LateFraction lf = feed(0);
        lf.segment_reset(LateFraction::ResetReason::Jump);
        const auto w = lf.window(9.99, 10);
        CHECK(!w.valid && w.strip_n == 0 && !w.strip_raw_valid[0],
              "segment reset clears strip population/price");
    }

    // Controller tail gate: same fit, tail below gate holds
    // loud, at gate actuates (bench-tunable kMinStripTailN).
    {
        LateTarget lt; lt.set_mode(1);
        LateTarget::Input in;
        in.now_s = 100; in.tear_racing = true;
        in.inner_settled = true; in.strip_window_valid = true;
        in.strip_fill = 1.0; in.strip_late_frac = 0.01;
        in.strip_total = 14400;
        in.strip_fit_valid = true; in.strip_fit_raw_offset_us = 1000;
        in.strip_fit_n = 2400; in.strip_fit_fill = 1.0;
        in.strip_fit_missing_frac = 0;
        in.strip_fit_tail_n = LateTarget::kMinStripTailN - 1;
        auto o = lt.tick(in);
        CHECK(o.state == LateTarget::State::Holding &&
                  std::strcmp(o.hold_reason, "fit-tail-low") == 0 &&
                  o.offset_us == 0,
              "fit holds loud below tail gate");
        in.strip_fit_tail_n = LateTarget::kMinStripTailN;
        in.now_s += 5;
        o = lt.tick(in);
        CHECK(o.offset_us > 0, "fit actuates at tail gate");
    }

    // --- Closed loop, production objects ---
    // Lock model (test-only): effective phase level lags the
    // commanded Late offset first-order; parking error e is
    // median slack minus commanded target at settle. Strip
    // phases sit at base + x_eff + e. Direct pricing settles
    // x_cmd = -(base 1% quantile) - e: Late absorbs e.
    {
        LateFraction lf;
        lf.set_expected_strips(4);
        LateTarget lt; lt.set_mode(1);
        double x_eff = 0, e = 800;
        int delta_sign_flips_after_settle = 0, last_sign = 0;
        double settled_offset = 0;
        bool tail_held_during_refill = false;
        for (int sec = 0; sec < 300; ++sec) {
            if (sec == 140) {  // parking-error step + segment
                settled_offset = lt.offset_us();
                e = -600;
                lf.segment_reset(LateFraction::ResetReason::Jump);
            }
            if (sec == 210) {  // disarm/re-arm: window segments
                lt.set_mode(1);
                lf.segment_reset(LateFraction::ResetReason::Config);
                last_sign = 0;
            }
            const double x_cmd = lt.offset_us();
            x_eff += 0.35 * (x_cmd - x_eff);
            const double t = sec + 0.5;
            for (int i = 0; i < 60; ++i)
                for (int si = 0; si < 4; ++si)
                    lf.add_strip(t, kMed[si] + x_eff + e + jitter(i),
                                 true, si);
            if ((sec + 1) % 5 != 0 || sec < 9) continue;
            const double now = sec + 0.99;
            const auto w10 = lf.window(now, 10);
            const auto w60 = lf.window(now, 60);
            LateTarget::Input in;
            in.now_s = now; in.tear_racing = true;
            in.inner_settled = true;
            in.strip_window_valid = w60.valid;
            in.strip_fill = w60.strip_fill;
            in.strip_late_frac = w60.strip_late_frac;
            in.strip_total = w60.strip_total;
            in.strip_fit_valid = w10.strip_n > 0;
            in.strip_fit_raw_offset_us = w10.strip_raw_offset_us[0];
            in.strip_fit_quantile_us = w10.strip_quantile_us[0];
            in.strip_fit_n = w10.strip_n;
            in.strip_fit_fill = w10.strip_fill;
            in.strip_fit_missing_frac = w10.strip_missing_frac;
            in.strip_fit_unreachable = w10.strip_unreachable[0];
            in.strip_fit_tail_n = w10.strip_tail_n[0];
            const auto o = lt.tick(in);
            if (sec >= 140 && sec < 150 &&
                o.state == LateTarget::State::Holding &&
                std::strcmp(o.hold_reason, "fit-tail-low") == 0)
                tail_held_during_refill = true;
            if (sec >= 90 && sec < 140 && o.delta_us != 0) {
                const int sign = o.delta_us > 0 ? 1 : -1;
                if (last_sign && sign != last_sign)
                    ++delta_sign_flips_after_settle;
                last_sign = sign;
            }
            if (sec % 20 == 19)
                std::printf("loop sec %d offset %.0f desired %.0f "
                            "raw %.0f tail %.0f strip-frac60 %.3f e %.0f\n",
                            sec, o.offset_us, o.desired_us,
                            in.strip_fit_raw_offset_us,
                            in.strip_fit_tail_n, in.strip_late_frac, e);
        }
        std::printf("loop final offset %.0f settled %.0f flips %d "
                    "mode %d\n",
                    lt.offset_us(), settled_offset,
                    delta_sign_flips_after_settle, lt.mode_pct());
        // Base quantile ~+80: settle x ~ -80-800 = -880 at
        // e=+800, x ~ -80+600 = +520 at e=-600. Absorption,
        // not invariance, is the direct-pricing contract.
        CHECK(settled_offset < -600 && settled_offset > -1200,
              "closed loop settles absorbing e=+800");
        CHECK(delta_sign_flips_after_settle <= 1,
              "no oscillation after settle");
        CHECK(tail_held_during_refill,
              "tail gate holds while segmented window refills");
        CHECK(lt.mode_pct() == 1,
              "no watchdog disarm through parking step");
        CHECK(lt.offset_us() > 200 && lt.offset_us() < 800,
              "re-arm reconverges absorbing e=-600");
    }

    // --- Deleted pricing surface stays deleted (headers) ---
    const std::string lf_h = read_src("display/late_fraction.hpp");
    const std::string lt_h = read_src("display/late_target.hpp");
    if (!lf_h.empty()) {
        CHECK(!contains(lf_h, "add_lock_offset") &&
                  !contains(lf_h, "residual_raw") &&
                  !contains(lf_h, "priced_level") &&
                  !contains(lf_h, "lock_offset_us"),
              "no residual/lock-offset pricing surface");
        CHECK(contains(lf_h, "strip_tail_n") &&
                  contains(lf_h, "strip_unreachable") &&
                  contains(lf_h, "pic_late_frac"),
              "strip tail/unreachable + pic diagnostic present");
    }
    if (!lt_h.empty()) {
        CHECK(!contains(lt_h, "double pic") &&
                  !contains(lt_h, "fit_lock_offset"),
              "LateTarget has no picture/lock-offset input");
        CHECK(contains(lt_h, "strip_fit_tail_n") &&
                  contains(lt_h, "kMinStripTailN") &&
                  contains(lt_h, "BENCH-TUNABLE"),
              "tail gate present and bench-tunable labelled");
    }

    if (fails) std::printf("run100 gate: %d FAILURES\n", fails);
    else std::printf("run100 gate: all checks pass\n");
    return fails ? 1 : 0;
}
