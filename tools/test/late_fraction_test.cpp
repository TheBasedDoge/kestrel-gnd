// Late-strip fraction (display/late_fraction.hpp, run112):
// target quantity is late strips everywhere; direct pooled
// strip-quantile pricing; picture fields diagnostic only
// (pic_*). Synthetic logic only; feel-labelled packs judge
// candidates on device.
#include "display/late_fraction.hpp"

#include <cmath>
#include <cstdio>
#include <random>

namespace {
int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { ++failures; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

// Feed 60 fps for dur_s: worst phase ~ N(mean, sd), all four
// strips at the worst phase (strip frac == picture frac), a
// superseded fraction contributing missing strip slots.
void feed(display::LateFraction& lf, double t0, double dur_s,
          double mean_us, double sd_us, double sup_frac,
          std::mt19937& rng) {
    std::normal_distribution<double> nd(mean_us, sd_us);
    std::uniform_real_distribution<double> ud(0, 1);
    const int n = int(dur_s * 60);
    for (int i = 0; i < n; ++i) {
        const double t = t0 + i / 60.0;
        if (ud(rng) < sup_frac) lf.add_superseded(t, 4);
        else {
            const double x = nd(rng);
            for (int si = 0; si < 4; ++si) lf.add_strip(t, x, true, si);
            lf.add_adopted(t, x, false);
        }
    }
}
// Deterministic per-strip population: strip medians med[4],
// common jitter ((i%11)-5)*100 us, worst = min strip.
void feed_strips(display::LateFraction& lf, const double med[4]) {
    for (int i = 0; i < 2200; ++i) {
        const double t = i / 60.0;
        const double j = ((i % 11) - 5) * 100.0;
        double worst = 1e18;
        for (int si = 0; si < 4; ++si) {
            lf.add_strip(t, med[si] + j, true, si);
            if (med[si] + j < worst) worst = med[si] + j;
        }
        lf.add_adopted(t, worst, false);
    }
}
}  // namespace

int main() {
    using namespace display;
    std::mt19937 rng(87);

    // Strip late counting: present phase < 0 only (0 is not
    // late); missing counts in the fraction numerator.
    {
        LateFraction lf;
        lf.add_strip(0, -1, true, 0);
        lf.add_strip(0, 0, true, 1);
        lf.add_strip(0, 1, true, 2);
        lf.add_strip(0, 0, false, 3);
        const auto w = lf.window(0.99, 10);
        CHECK(w.strip_late == 1 && w.strip_missing == 1 &&
                  w.strip_total == 4 &&
                  std::fabs(w.strip_late_frac - 0.5) < 1e-9,
              "strip late %u missing %u frac %.3f",
              w.strip_late, w.strip_missing, w.strip_late_frac);
    }

    // Uniform: phase U[-8000,8000], half late, prices ordered.
    {
        LateFraction lf;
        std::uniform_real_distribution<double> ud(-8000, 8000);
        for (int i = 0; i < 3600; ++i) {
            const double x = ud(rng);
            for (int si = 0; si < 4; ++si)
                lf.add_strip(i / 60.0, x, true, si);
            lf.add_adopted(i / 60.0, x, i % 97 == 0);
        }
        const auto w = lf.window(59.99, 60);
        CHECK(w.valid && w.strip_total == 14400 && w.pic_total == 3600,
              "uniform totals strip %u pic %u", w.strip_total, w.pic_total);
        CHECK(std::fabs(w.strip_late_frac - 0.5) < 0.03 &&
                  std::fabs(w.pic_late_frac - 0.5) < 0.03,
              "uniform late frac strip %.3f pic %.3f",
              w.strip_late_frac, w.pic_late_frac);
        CHECK(w.pic_boundary > 0, "boundary pics included/counted");
        CHECK(w.strip_raw_clamped[2], "uniform 5%% clamps");
        CHECK(w.strip_raw_offset_us[0] >= w.strip_raw_offset_us[1] &&
                  w.strip_raw_offset_us[1] >= w.strip_raw_offset_us[2] &&
                  w.strip_raw_offset_us[2] >= w.strip_raw_offset_us[3],
              "candidate offsets ordered");
        CHECK(w.pic_depth_mean_us > 3000, "pic depth mean %.0f",
              w.pic_depth_mean_us);
        CHECK(w.pic_depth_p90_us > 6000 && w.pic_depth_p90_us < 8000,
              "pic depth p90 %.0f ~7200", w.pic_depth_p90_us);
    }

    // Tight N(+2ms,1ms): ~2.3% late, 2% price near 0.
    {
        LateFraction lf;
        feed(lf, 0, 60, 2000, 1000, 0, rng);
        const auto w = lf.tick_candidates(60);
        CHECK(w.valid, "tight valid");
        CHECK(w.strip_late_frac > 0.01 && w.strip_late_frac < 0.04,
              "tight strip late frac %.3f", w.strip_late_frac);
        CHECK(std::fabs(w.strip_raw_offset_us[1]) < 600,
              "2%% offset %+.0f near 0", w.strip_raw_offset_us[1]);
        CHECK(w.strip_raw_offset_us[0] > w.strip_raw_offset_us[1] &&
                  w.strip_raw_offset_us[3] < w.strip_raw_offset_us[1],
              "price spacing 1%% %+.0f 10%% %+.0f",
              w.strip_raw_offset_us[0], w.strip_raw_offset_us[3]);
        CHECK(std::fabs(w.strip_median_us - 2000) < 300 &&
                  std::fabs(w.pic_median_worst_us - 2000) < 300,
              "medians strip %+.0f pic %+.0f",
              w.strip_median_us, w.pic_median_worst_us);
        CHECK(std::fabs(lf.applied_us(1) - w.strip_raw_offset_us[1]) < 1,
              "applied == strip raw at seed");
    }

    // Superseded slots late, floor binds: 3% superseded =>
    // 1%/2% unreachable (missing > q), 5% reachable.
    // Unreachable shadow applied holds, never chases +6 ms.
    {
        LateFraction lf;
        feed(lf, 0, 60, 4000, 500, 0.03, rng);
        const auto w = lf.tick_candidates(60);
        CHECK(w.pic_superseded > 50, "superseded %u", w.pic_superseded);
        CHECK(w.strip_late_frac >= 0.025, "strip late floor %.3f",
              w.strip_late_frac);
        CHECK(w.strip_unreachable[0] && w.strip_unreachable[1] &&
                  !w.strip_unreachable[2],
              "below-floor unreachable, 5%% reachable");
        CHECK(w.strip_tail_n[0] < 0 && w.strip_tail_n[2] > 0,
              "tail_n sign 1%% %.0f 5%% %.0f",
              w.strip_tail_n[0], w.strip_tail_n[2]);
        CHECK(lf.applied_us(0) == 0 &&
                  std::fabs(lf.applied_us(2) - w.strip_raw_offset_us[2]) < 1,
              "unreachable applied holds, reachable seeds");
    }

    // Bimodal + boundary sign counting.
    {
        LateFraction lf;
        for (int i = 0; i < 3600; ++i) {
            const double x = i % 2 ? 6000 : -2000;
            for (int si = 0; si < 4; ++si)
                lf.add_strip(i / 60.0, x, true, si);
            lf.add_adopted(i / 60.0, x, false);
        }
        const auto w = lf.window(60, 60);
        CHECK(std::fabs(w.strip_late_frac - 0.5) < 0.01, "bimodal frac");
        CHECK(w.strip_raw_offset_us[3] > 1500,
              "bimodal 10%% offset %+.0f crosses gap",
              w.strip_raw_offset_us[3]);
    }
    {
        LateFraction lf;
        for (int i = 0; i < 3600; ++i) {
            const double x = i % 2 ? 100 : -100;
            for (int si = 0; si < 4; ++si)
                lf.add_strip(i / 60.0, x, true, si);
            lf.add_adopted(i / 60.0, x, i % 2 == 0);
        }
        const auto w = lf.window(60, 60);
        CHECK(std::fabs(w.strip_late_frac - 0.5) < 0.01, "boundary frac");
        CHECK(std::fabs(w.strip_raw_offset_us[1] - 100) < 150,
              "boundary 2%% offset %+.0f", w.strip_raw_offset_us[1]);
    }

    // Shadow slew/deadband toward strip raw.
    {
        LateFraction lf;
        feed(lf, 0, 60, 2000, 1000, 0, rng);
        lf.tick_candidates(60);
        const double a0 = lf.applied_us(1);
        feed(lf, 60, 60, 0, 1000, 0, rng);
        const auto w = lf.tick_candidates(120);
        CHECK(w.strip_raw_offset_us[1] > a0 + 1000,
              "raw stepped %+.0f vs applied %+.0f",
              w.strip_raw_offset_us[1], a0);
        CHECK(std::fabs(lf.applied_us(1) - a0) <= 100.1,
              "applied slew %.0f/tick", lf.applied_us(1) - a0);
        CHECK(lf.deadband_us(1) >= 50 && lf.deadband_us(1) <= 500,
              "deadband %.0f in caps", lf.deadband_us(1));
    }

    // Segmentation / degraded fill / post-jump cleanliness.
    {
        LateFraction lf;
        feed(lf, 0, 60, 2000, 1000, 0, rng);
        lf.segment_reset(LateFraction::ResetReason::Jump);
        CHECK(lf.resets() == 1, "reset counted");
        CHECK(!lf.window(60, 60).valid, "window invalid after reset");
        feed(lf, 60, 10, 2000, 1000, 0, rng);
        const auto w = lf.window(120, 60);
        CHECK(!w.valid && w.strip_fill < 0.3,
              "degraded-gap strip fill %.2f invalid", w.strip_fill);
    }
    {
        LateFraction lf;
        feed(lf, 0, 60, -3000, 500, 0, rng);
        lf.segment_reset(LateFraction::ResetReason::Jump);
        feed(lf, 60, 60, 3000, 500, 0, rng);
        const auto w = lf.window(120, 60);
        CHECK(w.valid && w.strip_late_frac < 0.01,
              "post-jump strip frac %.3f clean", w.strip_late_frac);
    }

    CHECK(LateFraction::kBinHiUs == 16700.0 &&
              LateFraction::kBinWidthUs == 100.0 &&
              LateFraction::kBins == 307 &&
              LateFraction::kBinHiUs - LateFraction::kBinLoUs ==
                  LateFraction::kBins * LateFraction::kBinWidthUs,
          "grid hi %.0f bins %d", LateFraction::kBinHiUs,
          LateFraction::kBins);

    // Direct pooled pricing, medians 6/4.5/3/2 ms: strip 1%
    // quantile 1544, raw -1544. Picture diagnostic prices its
    // own worst-strip quantile (raw -1511), beside, never
    // consumed. (Pre-run112 hybrid residual raw was -1461.)
    {
        LateFraction lf;
        const double med[4] = {6000, 4500, 3000, 2000};
        feed_strips(lf, med);
        const auto w = lf.window(37, 60);
        CHECK(w.valid && w.worst_strip == 3, "direct valid/worst");
        for (int si = 0; si < 4; ++si)
            CHECK(std::fabs(w.strip_median_by_us[si] - (med[si] + 50)) < 1,
                  "direct median[%d] %.0f", si, w.strip_median_by_us[si]);
        CHECK(std::fabs(w.pic_median_worst_us - 2050) < 1,
              "direct pic median_worst %.0f", w.pic_median_worst_us);
        CHECK(std::fabs(w.strip_quantile_us[0] - 1544) < 1 &&
                  std::fabs(w.strip_raw_offset_us[0] - (-1544)) < 1,
              "direct strip q/raw %.0f/%.0f",
              w.strip_quantile_us[0], w.strip_raw_offset_us[0]);
        CHECK(std::fabs(w.pic_raw_offset_us[0] - (-1511)) < 1,
              "direct pic raw %.0f diagnostic", w.pic_raw_offset_us[0]);
        CHECK(std::fabs(w.strip_tail_n[0] - 88) < 1,
              "direct tail_n %.0f", w.strip_tail_n[0]);
        CHECK(lf.clamp_hi() == 0 && lf.strip_clamp_hi() == 0 &&
                  lf.clamp_lo() == 0 && lf.strip_clamp_lo() == 0,
              "direct no clamps");
    }

    // Saturated Early medians 14/13/12/11 ms read true; strip
    // 1% quantile 10544, raw at -4 ms clamp. No lock-offset
    // term exists to move this price.
    {
        LateFraction lf;
        const double med[4] = {14000, 13000, 12000, 11000};
        feed_strips(lf, med);
        const auto w = lf.window(37, 60);
        for (int si = 0; si < 4; ++si)
            CHECK(std::fabs(w.strip_median_by_us[si] - (med[si] + 50)) < 1,
                  "sat median[%d] %.0f true, not 9950 pile", si,
                  w.strip_median_by_us[si]);
        CHECK(std::fabs(w.strip_quantile_us[0] - 10544) < 1 &&
                  w.strip_raw_offset_us[0] == -4000 &&
                  w.pic_raw_offset_us[0] == -4000,
              "sat strip q %.0f raw at -4ms clamp",
              w.strip_quantile_us[0]);
        CHECK(lf.clamp_hi() == 0 && lf.strip_clamp_hi() == 0,
              "sat 11-14ms medians no longer clamp");
    }

    // INCONSISTENCY strip3-only-tail-prices-strip-q: strip3
    // late on 2% of pictures, others clean at +3 ms. Picture
    // late 2%, strip late 0.5%. At q=1% strip price tightens
    // (pooled quantile in +3 ms mass); picture diagnostic
    // would raise. Actuation follows the strip price.
    {
        LateFraction lf;
        for (int i = 0; i < 600; ++i) {
            const double t = i / 60.0;
            const double s3 = i % 50 == 0 ? -1000 : 3000;
            for (int si = 0; si < 3; ++si) lf.add_strip(t, 3000, true, si);
            lf.add_strip(t, s3, true, 3);
            lf.add_adopted(t, s3, false);
        }
        const auto w = lf.window(9.99, 10);
        CHECK(w.strip_late == 12 &&
                  std::fabs(w.strip_late_frac - 0.005) < 1e-9 &&
                  std::fabs(w.pic_late_frac - 0.02) < 1e-9,
              "strip3-only fracs strip %.3f pic %.3f",
              w.strip_late_frac, w.pic_late_frac);
        CHECK(w.strip_raw_offset_us[0] < -2500 &&
                  w.pic_raw_offset_us[0] > 500,
              "strip3-only strip raw %+.0f vs pic raw %+.0f",
              w.strip_raw_offset_us[0], w.pic_raw_offset_us[0]);
        CHECK(std::fabs(w.strip_tail_n[0] - 24) < 1,
              "strip3-only tail_n %.0f", w.strip_tail_n[0]);
    }

    // INCONSISTENCY phantom-strip0-tail-no-overprice: strip0
    // low-median (+1 ms, tight, never late); strips1-3 at
    // +8 ms with deep relative tail to +4 ms (never late).
    // Deleted hybrid priced worst level (+1) + pooled
    // residual tail (-4) = +3 ms demand for never-late
    // strips. Direct pooled q1% is strip0 mass: raw ~-1 ms.
    {
        LateFraction lf;
        for (int i = 0; i < 600; ++i) {
            const double t = i / 60.0;
            lf.add_strip(t, 1000, true, 0);
            const double hi = i % 25 == 0 ? 4000 : 8000;
            for (int si = 1; si < 4; ++si) lf.add_strip(t, hi, true, si);
            lf.add_adopted(t, 1000, false);
        }
        const auto w = lf.window(9.99, 10);
        CHECK(w.worst_strip == 0 && w.strip_late_frac == 0,
              "phantom worst strip0, no strip late");
        CHECK(std::fabs(w.strip_raw_offset_us[0] - (-1004)) < 50,
              "phantom strip raw %+.0f, no +3ms overprice",
              w.strip_raw_offset_us[0]);
    }

    // INCONSISTENCY early-high-deep-tail-not-dropped: Early
    // medians 14/13/12/11 ms, 2% of strips deep late at
    // -1.5 ms. Pooled 1% quantile sits in the deep tail and
    // prices a raise despite the high median.
    {
        LateFraction lf;
        const double med[4] = {14000, 13000, 12000, 11000};
        for (int i = 0; i < 2200; ++i) {
            const double t = i / 60.0;
            const double j = ((i % 11) - 5) * 100.0;
            const bool deep = i % 50 == 0;
            for (int si = 0; si < 4; ++si)
                lf.add_strip(t, deep ? -1500 : med[si] + j, true, si);
            lf.add_adopted(t, deep ? -1500 : med[3] + j, false);
        }
        const auto w = lf.window(37, 60);
        CHECK(std::fabs(w.strip_late_frac - 0.02) < 0.001 &&
                  w.strip_median_us > 11000,
              "early-high frac %.3f median %.0f",
              w.strip_late_frac, w.strip_median_us);
        CHECK(w.strip_raw_offset_us[0] > 1000 &&
                  !w.strip_raw_clamped[0],
              "early-high deep tail raw %+.0f not dropped",
              w.strip_raw_offset_us[0]);
    }

    // INCONSISTENCY missing-equality-reachable: missing
    // exactly q (24/2400=1%) reachable at present minimum
    // (p=0), tail_n=0 (tail gate holds actuation, not
    // unreachable). One more missing strip: strict >,
    // unreachable.
    {
        auto mk = [](unsigned missing) {
            LateFraction lf;
            for (int i = 0; i < 594; ++i)
                for (int si = 0; si < 4; ++si)
                    lf.add_strip(i / 60.0, 2000, true, si);
            lf.add_missing_strips(9.5, int(missing), LateMissingClass::Unjudged);
            return lf.window(9.99, 10);
        };
        const auto eq = mk(24);
        CHECK(!eq.strip_unreachable[0] &&
                  std::fabs(eq.strip_tail_n[0]) < 1e-6 &&
                  std::fabs(eq.strip_raw_offset_us[0] - (-2000)) < 1,
              "missing==q reachable raw %+.0f tail %.2f",
              eq.strip_raw_offset_us[0], eq.strip_tail_n[0]);
        const auto over = mk(25);
        CHECK(over.strip_unreachable[0] && over.strip_tail_n[0] < 0,
              "missing>q unreachable tail %.2f", over.strip_tail_n[0]);
        const auto under = mk(23);
        CHECK(!under.strip_unreachable[0] && under.strip_tail_n[0] > 0,
              "missing<q reachable tail %.2f", under.strip_tail_n[0]);
    }

    // Clamp counting boundary >= +16.7 ms.
    {
        LateFraction lf;
        lf.add_strip(0, 16699, true, 0);
        lf.add_strip(0, 14000, true, 1);
        CHECK(lf.strip_clamp_hi() == 0, "16699/14000 no strip clamp");
        lf.add_strip(0, 16700, true, 0);
        lf.add_strip(0, 20000, true, 2);
        lf.add_strip(0, -20000, true, 3);
        CHECK(lf.strip_clamp_hi() == 2 && lf.strip_clamp_lo() == 1,
              "strip clamps hi %u lo %u", lf.strip_clamp_hi(),
              lf.strip_clamp_lo());
        lf.add_adopted(0, 16699, false);
        CHECK(lf.clamp_hi() == 0, "adopted 16699 no clamp");
        lf.add_adopted(0, 16700, false);
        CHECK(lf.clamp_hi() == 1, "adopted 16700 clamps");
    }

    if (failures) std::printf("%d failures\n", failures);
    return failures ? 1 : 0;
}
