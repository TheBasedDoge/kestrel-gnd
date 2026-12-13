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

    if (failures) std::printf("%d failures\n", failures);
    return failures ? 1 : 0;
}
