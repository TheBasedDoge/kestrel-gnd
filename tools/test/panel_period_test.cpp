// Timing source (display/panel_period.hpp, run 87): sign,
// predicted ticks never measure refresh, extrapolation accuracy,
// UI-commit phantom removal. Synthetic logic only - bench proof
// (flip-measured agreement <20 ppm) gates flight.
#include "display/commit_timing.hpp"
#include "display/panel_period.hpp"

#include <cmath>
#include <cstdio>

namespace {
int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { ++failures; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)
}  // namespace

int main() {
    using namespace display;
    const double nominal = 16667.0;
    // Sign: positive trim = slower panel = longer period (kernel
    // patch 0039). Trim -210 ppm => 16663.5 us, NOT 16670.5 (the
    // camlock report's backwards sign; a sign error here doubles
    // the phantom, mismatch ~420 ppm vs the 20 ppm warn bar).
    CHECK(std::fabs(panel_period_us(nominal, -210) - 16663.5) < 0.1,
          "trim -210 period %.2f, want 16663.5",
          panel_period_us(nominal, -210));
    CHECK(panel_period_us(nominal, 210) > nominal,
          "positive trim must lengthen period");
    CHECK(std::fabs(period_mismatch_ppm(panel_period_us(nominal, -210),
                                        panel_period_us(nominal, 210),
                                        nominal) + 420) < 1,
          "sign-error mismatch is ~2*|trim|");

    // Predicted ticks never update the EMA; real flips do.
    RefreshMeasure rm;
    unsigned missed = 0;
    const double period = panel_period_us(nominal, -210);
    uint64_t v = 1000000;
    rm.note_real_flip(v, nominal, period, true, &missed);
    for (int i = 0; i < 120; ++i) {  // 2 s of TEAR predicted ticks
        v += uint64_t(period);
        rm.note_predicted_tick();
    }
    CHECK(rm.ema_us == 0, "predicted ticks contaminated EMA (%.2f)",
          rm.ema_us);
    CHECK(rm.predicted_ticks == 120 && rm.real_ticks == 1,
          "source counts real %u predicted %u", rm.real_ticks,
          rm.predicted_ticks);
    // Real flips at the trimmed period measure it.
    double fv_d = 5000000;
    rm.note_real_flip(uint64_t(fv_d), nominal, period, true, &missed);
    for (int i = 0; i < 200; ++i) {
        fv_d += period;
        rm.note_real_flip(uint64_t(std::llround(fv_d)), nominal, period,
                          true, &missed);
    }
    CHECK(std::fabs(rm.ema_us - period) < 1.0,
          "flip EMA %.2f vs period %.2f", rm.ema_us, period);
    CHECK(std::fabs(period_mismatch_ppm(period, rm.ema_us, nominal)) < 20,
          "correct sign agrees <20 ppm");
    // Residual: predicted vs actual flip at ~2 s age < 50 us
    // when the grid period is right; ~420 us when sign-flipped.
    RefreshMeasure rm2;
    rm2.note_real_flip(1000000, nominal, period, true, &missed);
    const uint64_t real2 = 1000000 + uint64_t(std::llround(120 * period));
    rm2.note_real_flip(real2, nominal, period, true, &missed);
    CHECK(std::fabs(rm2.last_residual_us) < 50,
          "residual %.0f us at %.1f s age", rm2.last_residual_us,
          rm2.last_residual_age_s);
    RefreshMeasure rm3;
    const double wrong = panel_period_us(nominal, 210);
    rm3.note_real_flip(1000000, nominal, wrong, true, &missed);
    rm3.note_real_flip(real2, nominal, wrong, true, &missed);
    CHECK(std::fabs(rm3.last_residual_us) > 100,
          "sign-flipped residual %.0f must exceed 100 us",
          rm3.last_residual_us);

    // Extrapolation: predicted vblank within 50 us of the real
    // beam on the actual grid; nominal grid off by ~210 us per
    // second of age (the phantom). Age capped at the existing
    // 1 s stale bound (run 35: older anchor unjudged, returns 0).
    const uint64_t anchor = 1000000;
    const uint64_t now = anchor + 900000;
    CHECK(commit_vblank_for_period_us(anchor, period,
                                      anchor + 2000000) == 0,
          "stale >1 s anchor refused");
    const double pred = commit_vblank_for_period_us(anchor, period, now);
    const double beam = anchor +
        std::ceil(double(now - anchor) / period) * period;
    double pred_adj = pred;
    if (pred_adj - double(now) < 800) pred_adj += 0;  // cliff handled inside
    CHECK(std::fabs(pred - beam) < 50 || std::fabs(pred - beam - period) < 50,
          "extrapolated v %.0f beam %.0f", pred, beam);
    const double old = double(commit_vblank_for_us(anchor, 16667, now));
    CHECK(std::fabs(old - pred) > 100,
          "old nominal grid phantom %.0f us at 2 s age", old - pred);
    // Dual log accumulates the delta.
    VblankDualLog dual;
    dual.add(pred, old, 0.9);
    CHECK(dual.n == 1 && std::fabs(dual.mean_delta_us()) > 100,
          "dual delta %.0f", dual.mean_delta_us());

    // Sparse TEAR UI flips (run90): seconds apart, k>>3, EMA
    // must still measure (was frozen nominal, mismatch -400ppm).
    {
        RefreshMeasure rm4; unsigned missed4 = 0;
        rm4.note_real_flip(1000000, nominal, period, true, &missed4);
        rm4.note_real_flip(1000000 + uint64_t(300 * period),
                           nominal, period, true, &missed4);
        CHECK(std::fabs(rm4.ema_us - period) < 1.0,
              "sparse flip EMA %.2f vs %.2f", rm4.ema_us, period);
    }
    if (failures) std::printf("%d failures\n", failures);
    return failures ? 1 : 0;
}
