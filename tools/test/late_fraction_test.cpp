// Late-fraction shadow (display/late_fraction.hpp, run 87):
// denominator all pictures, never-adopted late, quantile
// candidates, slew/deadband, segmentation, boundary included.
// Synthetic logic only; feel-labelled packs judge candidates.
#include "display/late_fraction.hpp"

#include <cmath>
#include <cstdio>
#include <random>

namespace {
int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { ++failures; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

// Feed 60 fps for dur_s with worst phase ~ N(mean, sd), a
// superseded fraction, starting at t0.
void feed(display::LateFraction& lf, double t0, double dur_s,
          double mean_us, double sd_us, double sup_frac,
          std::mt19937& rng) {
    std::normal_distribution<double> nd(mean_us, sd_us);
    std::uniform_real_distribution<double> ud(0, 1);
    const int n = int(dur_s * 60);
    for (int i = 0; i < n; ++i) {
        const double t = t0 + i / 60.0;
        if (ud(rng) < sup_frac) lf.add_superseded(t);
        else lf.add_adopted(t, nd(rng), false);
    }
}
// Deterministic per-strip population: strip medians med[4],
// common jitter ((i%11)-5)*100 us, worst = min strip. Expected
// readouts below are bin-interpolated values worked out from
// the grid (median reads med+50: samples sit on bin edges).
void feed_strips(display::LateFraction& lf, const double med[4],
                 double lock_offset_us) {
    for (int sec = 0; sec <= 36; ++sec)
        lf.add_lock_offset(sec + 0.5, lock_offset_us);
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

    // Uniform distribution: worst phase U[-8000, 8000], half late.
    // Candidate offsets ordered, spacing = price list.
    {
        LateFraction lf;
        std::uniform_real_distribution<double> ud(-8000, 8000);
        for (int i = 0; i < 3600; ++i)
            lf.add_adopted(i / 60.0, ud(rng), i % 97 == 0);
        const auto w = lf.window(59.99, 60);
        CHECK(w.valid && w.total == 3600, "uniform total %u", w.total);
        CHECK(std::fabs(w.late_frac - 0.5) < 0.03,
              "uniform late frac %.3f", w.late_frac);
        CHECK(w.boundary > 0, "boundary pics included/counted");
        // 5% candidate: quantile at 5% of U[-8,8]ms = -7.2ms,
        // offset +7.2ms -> clamped +6ms, flagged.
        CHECK(w.raw_clamped[2], "uniform 5%% clamps");
        CHECK(w.raw_offset_us[0] >= w.raw_offset_us[1] &&
                  w.raw_offset_us[1] >= w.raw_offset_us[2] &&
                  w.raw_offset_us[2] >= w.raw_offset_us[3],
              "candidate offsets ordered");
        CHECK(w.depth_mean_us > 3000, "depth mean %.0f", w.depth_mean_us);
        // Depth p90 regression (run 87 review inverted it):
        // U[-8,8] late depths U[0,8]ms, p90 ~7.2ms, p10 ~0.8.
        CHECK(w.depth_p90_us > 6000 && w.depth_p90_us < 8000,
              "depth p90 %.0f ~7200", w.depth_p90_us);
    }

    // Tight distribution centred +2ms, sd 1ms: ~2.3% late.
    // 2% candidate offset near 0; 10% candidate negative (later
    // capture buys latency), 1% positive. Prices ordered.
    {
        LateFraction lf;
        feed(lf, 0, 60, 2000, 1000, 0, rng);
        const auto w = lf.tick_candidates(60);
        CHECK(w.valid, "tight valid");
        CHECK(w.late_frac > 0.01 && w.late_frac < 0.04,
              "tight late frac %.3f", w.late_frac);
        CHECK(std::fabs(w.raw_offset_us[1]) < 600,
              "2%% offset %+.0f near 0", w.raw_offset_us[1]);
        CHECK(w.raw_offset_us[0] > w.raw_offset_us[1] &&
                  w.raw_offset_us[3] < w.raw_offset_us[1],
              "price spacing 1%% %+.0f 10%% %+.0f",
              w.raw_offset_us[0], w.raw_offset_us[3]);
        CHECK(std::fabs(w.median_worst_us - 2000) < 300,
              "offset state median %+.0f", w.median_worst_us);
    }

    // Denominator: superseded counted late, floor binds.
    // 3% superseded + tight clean adopted: late frac >= 3%,
    // 1%/2% candidates unreachable -> clamp flagged, 5% finite.
    {
        LateFraction lf;
        feed(lf, 0, 60, 4000, 500, 0.03, rng);
        const auto w = lf.window(60, 60);
        CHECK(w.superseded > 50, "superseded %u", w.superseded);
        CHECK(w.late_frac >= 0.025, "late frac floor %.3f", w.late_frac);
        CHECK(w.raw_clamped[0] && w.raw_clamped[1],
              "below-floor candidates clamp");
        CHECK(!w.raw_clamped[2], "5%% reachable");
    }

    // Bimodal: half at +6ms, half at -2ms. Late 50%, median
    // between modes; 10% candidate must cross the gap.
    {
        LateFraction lf;
        for (int i = 0; i < 3600; ++i)
            lf.add_adopted(i / 60.0, i % 2 ? 6000 : -2000, false);
        const auto w = lf.window(60, 60);
        CHECK(std::fabs(w.late_frac - 0.5) < 0.01, "bimodal frac");
        CHECK(w.raw_offset_us[3] > 1500,
              "bimodal 10%% offset %+.0f crosses gap",
              w.raw_offset_us[3]);
    }

    // Boundary crossing / wrap: worst phase near 0 both sides
    // counts by sign, no wrap artefact.
    {
        LateFraction lf;
        for (int i = 0; i < 3600; ++i)
            lf.add_adopted(i / 60.0, i % 2 ? 100 : -100, i % 2 == 0);
        const auto w = lf.window(60, 60);
        CHECK(std::fabs(w.late_frac - 0.5) < 0.01, "boundary frac");
        CHECK(std::fabs(w.raw_offset_us[1] - 100) < 150,
              "boundary 2%% offset %+.0f", w.raw_offset_us[1]);
    }

    // Slew/deadband: applied moves at most 100us per tick toward
    // raw; counting-noise wobble inside deadband does not move it.
    {
        LateFraction lf;
        feed(lf, 0, 60, 2000, 1000, 0, rng);
        lf.tick_candidates(60);
        const double a0 = lf.applied_us(1);
        // Scene steps 2ms later: raw jumps ~+2ms, applied slews.
        feed(lf, 60, 60, 0, 1000, 0, rng);
        const auto w = lf.tick_candidates(120);
        CHECK(w.raw_offset_us[1] > a0 + 1000,
              "raw stepped %+.0f vs applied %+.0f",
              w.raw_offset_us[1], a0);
        CHECK(std::fabs(lf.applied_us(1) - a0) <= 100.1,
              "applied slew %.0f/tick", lf.applied_us(1) - a0);
        CHECK(lf.deadband_us(1) >= 50 && lf.deadband_us(1) <= 500,
              "deadband %.0f in caps", lf.deadband_us(1));
    }

    // Segmentation: reset clears window (jump/config), invalid
    // until refilled; degraded gap = low fill = invalid.
    {
        LateFraction lf;
        feed(lf, 0, 60, 2000, 1000, 0, rng);
        lf.segment_reset(LateFraction::ResetReason::Jump);
        CHECK(lf.resets() == 1, "reset counted");
        CHECK(!lf.window(60, 60).valid, "window invalid after reset");
        feed(lf, 60, 10, 2000, 1000, 0, rng);  // 10s in 60s window
        const auto w = lf.window(120, 60);
        CHECK(!w.valid && w.fill < 0.3,
              "degraded-gap fill %.2f invalid", w.fill);
    }

    // Jump vs slope separation is the skew estimator's job
    // (air_lsq_test); here: pre-jump samples do not contaminate
    // post-segment quantile.
    {
        LateFraction lf;
        feed(lf, 0, 60, -3000, 500, 0, rng);   // bad phase
        lf.segment_reset(LateFraction::ResetReason::Jump);
        feed(lf, 60, 60, 3000, 500, 0, rng);   // stepped good
        const auto w = lf.window(120, 60);
        CHECK(w.valid && w.late_frac < 0.01,
              "post-jump frac %.3f clean", w.late_frac);
    }

    // Early Strip cap +10 -> +16.7 ms (frame period): grid
    // tiles exactly, width unchanged.
    CHECK(LateFraction::kBinHiUs == 16700.0 &&
              LateFraction::kBinWidthUs == 100.0 &&
              LateFraction::kBins == 307 &&
              LateFraction::kBinHiUs - LateFraction::kBinLoUs ==
                  LateFraction::kBins * LateFraction::kBinWidthUs,
          "grid hi %.0f bins %d", LateFraction::kBinHiUs,
          LateFraction::kBins);

    // (a) Equivalence below the old cap: medians 6/4.5/3/2 ms,
    // every phase < +10 ms. Bin lo/width unchanged and the new
    // bins stay empty, so medians/quantiles/residual pricing
    // are exactly the old-grid values asserted here.
    {
        LateFraction lf;
        const double med[4] = {6000, 4500, 3000, 2000};
        feed_strips(lf, med, 0);
        const auto w = lf.window(37, 60);
        CHECK(w.valid && w.worst_strip == 3, "equiv valid/worst");
        for (int si = 0; si < 4; ++si)
            CHECK(std::fabs(w.strip_median_by_us[si] - (med[si] + 50)) < 1,
                  "equiv median[%d] %.0f", si, w.strip_median_by_us[si]);
        CHECK(std::fabs(w.median_worst_us - 2050) < 1 &&
                  std::fabs(w.priced_level_us - 2050) < 1,
              "equiv median_worst/priced %.0f/%.0f",
              w.median_worst_us, w.priced_level_us);
        CHECK(std::fabs(w.residual_quantile_us[0] - (-589)) < 1 &&
                  std::fabs(w.residual_raw_offset_us[0] - (-1461)) < 1,
              "equiv residual q/raw %.0f/%.0f",
              w.residual_quantile_us[0], w.residual_raw_offset_us[0]);
        CHECK(std::fabs(w.strip_quantile_us[0] - 1544) < 1 &&
                  std::fabs(w.raw_offset_us[0] - (-1511)) < 1,
              "equiv strip_q/raw %.0f/%.0f",
              w.strip_quantile_us[0], w.raw_offset_us[0]);
        CHECK(lf.clamp_hi() == 0 && lf.strip_clamp_hi() == 0 &&
                  lf.clamp_lo() == 0 && lf.strip_clamp_lo() == 0,
              "equiv no clamps");
    }

    // (b)+(c) Saturated Early case: medians 14/13/12/11 ms.
    // Old cap piled all four medians at 9950 and compressed
    // the residual quantile to ~-99; now medians read true,
    // residual jitter quantile is the same -589 as the
    // unsaturated case above (same jitter), and the invariant
    // sum priced+residual_q tracks the true strip 1% quantile
    // (within one bin). Raw stays at the -4 ms clamp either
    // way at lock offset 0 - no extra demand beyond the clamp.
    double saturated_sum = 0;
    {
        LateFraction lf;
        const double med[4] = {14000, 13000, 12000, 11000};
        feed_strips(lf, med, 0);
        const auto w = lf.window(37, 60);
        for (int si = 0; si < 4; ++si)
            CHECK(std::fabs(w.strip_median_by_us[si] - (med[si] + 50)) < 1,
                  "sat median[%d] %.0f true, not 9950 pile", si,
                  w.strip_median_by_us[si]);
        CHECK(std::fabs(w.median_worst_us - 11050) < 1 &&
                  std::fabs(w.priced_level_us - 11050) < 1,
              "sat median_worst/priced %.0f/%.0f",
              w.median_worst_us, w.priced_level_us);
        CHECK(std::fabs(w.residual_quantile_us[0] - (-589)) < 1,
              "sat residual q %.0f = unsaturated jitter",
              w.residual_quantile_us[0]);
        saturated_sum = w.priced_level_us + w.residual_quantile_us[0];
        CHECK(std::fabs(saturated_sum - w.strip_quantile_us[0]) < 100,
              "invariant sum %.0f vs strip 1%% q %.0f",
              saturated_sum, w.strip_quantile_us[0]);
        CHECK(w.residual_raw_offset_us[0] == -4000 &&
                  w.strip_raw_offset_us[0] == -4000 &&
                  w.raw_offset_us[0] == -4000,
              "sat raw at -4ms clamp as before");
        CHECK(lf.clamp_hi() == 0 && lf.strip_clamp_hi() == 0,
              "sat 11-14ms medians no longer clamp");
    }

    // (c) Documented pricing change: saturated medians with
    // the lock parked +8 ms high. Priced level now uses the
    // true worst median (11050-8000=3050; old capped grid
    // priced 9950-8000=1950, raw -1851). Invariant: priced +
    // residual_q + lock offset = same saturated sum as above.
    {
        LateFraction lf;
        const double med[4] = {14000, 13000, 12000, 11000};
        feed_strips(lf, med, 8000);
        const auto w = lf.window(37, 60);
        CHECK(std::fabs(w.priced_level_us - 3050) < 1 &&
                  std::fabs(w.residual_raw_offset_us[0] - (-2461)) < 1,
              "sat+lock priced/raw %.0f/%.0f (old capped 1950/-1851)",
              w.priced_level_us, w.residual_raw_offset_us[0]);
        CHECK(std::fabs(w.priced_level_us + w.residual_quantile_us[0] +
                        8000 - saturated_sum) < 1,
              "invariant sum holds under lock offset");
    }

    // Clamp counting boundary: strip_clamp_hi counts only
    // phase >= +16.7 ms (11-14 ms Early medians never do);
    // 16699 measures, 16700 piles and counts. Same boundary
    // for worst-phase clamp_hi; strip_clamp_lo mirrors it.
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
