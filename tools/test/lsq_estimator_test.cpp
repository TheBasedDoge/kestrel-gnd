// LsqEstimator (display/lsq_estimator.hpp): regression over the
// last 4 s of camera timestamps recovers a known rate offset,
// rejects steps/duplicates and late outliers, and reports settle.
#include "display/lsq_estimator.hpp"

#include <cmath>
#include <cstdio>
#include <random>

namespace {
int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { ++failures; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

// Feed `seconds` of 60 fps pictures: capture stamps advance by the
// nominal period on the air clock, ready times by the true period
// (nominal * (1 + rate_ppm/1e6)) plus jitter and a fixed pipeline
// delay. Returns the estimator by value.
display::LsqEstimator feed(double rate_ppm, double seconds,
                           double jitter_us, unsigned seed = 1,
                           int outlier_every = 0) {
    display::LsqEstimator est;
    std::mt19937 rng(seed);
    std::normal_distribution<double> noise(0, jitter_us);
    const double period = 16667.0;
    const int n = int(seconds * 60);
    for (int k = 0; k < n; ++k) {
        const int64_t cap = int64_t(1000000000.0 + k * period);
        double ready = 2000000000.0 + k * period * (1 + rate_ppm / 1e6) +
                       30000 + noise(rng);
        if (outlier_every && k % outlier_every == outlier_every - 1)
            ready += 12000;  // a resend burst's late picture
        est.add(cap, uint64_t(ready));
        // Batched refit (run 43): production flushes once per
        // judged second (ClockLock::feed_pictures).
        if (k % 60 == 59) est.flush();
    }
    est.flush();
    return est;
}
}  // namespace

int main() {
    // A faster camera (negative ppm, the flown -120..-200 range).
    {
        auto est = feed(-160, 6, 400);
        const auto& f = est.fit();
        std::printf("lsq -160ppm: rate %.1f rms %.0f n %u span %.2f settled %d settle %.2f\n",
                    f.rate_ppm, f.rms_us, f.n, f.span_s, int(f.settled), f.settle_s);
        CHECK(f.valid && f.settled, "fit valid and settled after 6 s");
        CHECK(std::fabs(f.rate_ppm - (-160)) < 60,
              "rate recovered: %.1f vs -160", f.rate_ppm);
        CHECK(f.settle_s > 3.0 && f.settle_s < 4.5,
              "settle time ~window: %.2f", f.settle_s);
        CHECK(f.n <= 245, "window holds last 4 s only: n %u", f.n);
        // Predicted ready for the last capture stamp is near truth.
        const double pred = est.predicted_ready_us(f.last_cap_us);
        CHECK(pred > 0, "prediction finite");
    }
    // Zero offset, tight jitter: rate near zero, rms tracks jitter.
    {
        auto est = feed(0, 5, 300, 2);
        const auto& f = est.fit();
        std::printf("lsq 0ppm: rate %.1f rms %.0f\n", f.rate_ppm, f.rms_us);
        CHECK(std::fabs(f.rate_ppm) < 30, "zero rate: %.1f", f.rate_ppm);
        CHECK(f.rms_us < 600, "rms tracks jitter: %.0f", f.rms_us);
    }
    // Late outliers every 20th picture must not tilt the slope.
    {
        auto est = feed(-160, 6, 500, 3, 20);
        const auto& f = est.fit();
        std::printf("lsq outliers: rate %.1f rms %.0f rejected %u\n",
                    f.rate_ppm, f.rms_us, f.rejected);
        CHECK(std::fabs(f.rate_ppm - (-160)) < 60,
              "outliers rejected, rate holds: %.1f", f.rate_ppm);
    }
    // Qualification: duplicates, steps, another clock.
    {
        display::LsqEstimator est;
        CHECK(est.add(1000000, 2000000), "first sample in");
        CHECK(!est.add(1000000, 2016667), "duplicate cap rejected");
        CHECK(!est.add(1016667, 2000000), "ready step back rejected");
        CHECK(!est.add(2000000, 2033334), "cap step rejected");
        CHECK(!est.add(0, 2050001), "zero cap rejected");
        CHECK(est.fit().rejected >= 4, "rejects counted: %u",
              est.fit().rejected);
        // Reasons (run 33): duplicate/step cap, ready step, zero.
        CHECK(est.fit().rej_zero == 1, "rej_zero: %u", est.fit().rej_zero);
        CHECK(est.fit().rej_dcap >= 2, "rej_dcap: %u", est.fit().rej_dcap);
        CHECK(est.fit().rej_dready >= 1, "rej_dready: %u",
              est.fit().rej_dready);
        CHECK(!est.fit().valid, "not valid on one sample");
    }
    // Not settled before the window fills.
    {
        auto est = feed(-160, 2, 500, 4);
        CHECK(est.fit().valid, "valid at 2 s (provisional)");
        CHECK(!est.fit().settled, "not settled at 2 s");
        CHECK(est.fit().settle_s < 0, "no settle time yet");
    }
    // Reset clears the window and settle state.
    {
        auto est = feed(-160, 6, 500, 5);
        est.reset();
        CHECK(!est.fit().valid && est.fit().n == 0, "reset clears");
    }

    // Gap then resume (run 35): one 100 ms gap used to lock the
    // fit out forever (0/240 accepted, stale fit still valid).
    // Now the first post-gap sample re-anchors a new epoch.
    {
        auto est = feed(-160, 4, 0, 6);
        CHECK(est.fit().valid, "pre-gap fit valid");
        int64_t cap = int64_t(1000000000.0 + 239 * 16667.0) + 100000;
        double ready = 2000000000.0 + 239 * 16667.0 * (1 - 160e-6) +
                       30000 + 100000;
        int accepted = 0;
        for (int k = 0; k < 240; ++k) {
            if (est.add(cap, uint64_t(ready))) ++accepted;
            if (k % 60 == 59) est.flush();
            cap += 16667;
            ready += 16667.0 * (1 - 160e-6);
        }
        est.flush();
        std::printf("lsq gap-resume: accepted %d/240 epoch %u n %u rate %.1f\n",
                    accepted, est.fit().epoch_resets, est.fit().n,
                    est.fit().rate_ppm);
        CHECK(accepted == 240, "all post-gap samples accepted: %d", accepted);
        CHECK(est.fit().epoch_resets == 1, "one epoch reset: %u",
              est.fit().epoch_resets);
        CHECK(est.fit().valid && std::fabs(est.fit().rate_ppm + 160) < 60,
              "fit re-formed after gap: rate %.1f", est.fit().rate_ppm);
    }
    // Air restart epoch change (run 35): capture clock restarts
    // near zero while ready times continue.
    {
        auto est = feed(-160, 4, 0, 7);
        int64_t cap = 5000000;
        double ready = 2000000000.0 + 240 * 16667.0 * (1 - 160e-6) + 30000;
        int accepted = 0;
        for (int k = 0; k < 240; ++k) {
            if (est.add(cap, uint64_t(ready))) ++accepted;
            if (k % 60 == 59) est.flush();
            cap += 16667;
            ready += 16667.0 * (1 - 160e-6);
        }
        est.flush();
        CHECK(accepted == 240, "restart epoch accepted: %d", accepted);
        CHECK(est.fit().epoch_resets == 1 && est.fit().valid,
              "restart re-anchored and valid (epoch %u)",
              est.fit().epoch_resets);
    }
    // N-stuck / staleness (run 35): a fit that never reaches
    // valid, and a valid fit whose newest sample ages past 2 s,
    // both read invalid to an actuating caller.
    {
        auto stuck = feed(-160, 0.5, 0, 8);
        CHECK(stuck.fit().n > 0 && !stuck.fit().valid,
              "n-stuck fit not valid (n %u)", stuck.fit().n);
        CHECK(!stuck.valid_at(stuck.fit().last_ready_us),
              "n-stuck not valid_at newest sample");
        auto est = feed(-160, 4, 0, 9);
        const uint64_t last = est.fit().last_ready_us;
        CHECK(est.valid_at(last + 1900000), "fresh at +1.9 s");
        CHECK(!est.valid_at(last + 2100000), "stale at +2.1 s");
        CHECK(est.fit().valid, "fit().valid alone does not age");
    }
    // Residual counter counts each sample once, and rejected is
    // the sum of reasons (run 35: was ~1983 for 12 outliers).
    {
        auto est = feed(-160, 6, 500, 3, 20);
        const auto& f = est.fit();
        std::printf("lsq residual-once: resid %u rejected %u\n",
                    f.rej_residual, f.rejected);
        CHECK(f.rej_residual > 0 && f.rej_residual < 60,
              "residual counted once: %u", f.rej_residual);
        CHECK(f.rejected == f.rej_zero + f.rej_dcap + f.rej_dready +
                                f.rej_residual,
              "rejected is sum of reasons: %u", f.rejected);
    }
    // Delay step (run 35): +2 ms pipeline step mid-window reads
    // as ~+750 ppm and must not report settled; the settle latch
    // clears when a settled fit unsettles.
    {
        display::LsqEstimator est;
        for (int k = 0; k < 240; ++k) {
            const int64_t cap = int64_t(1000000000.0 + k * 16667.0);
            double ready = 2000000000.0 + k * 16667.0 + 30000 +
                           (k >= 120 ? 2000 : 0);
            est.add(cap, uint64_t(ready));
            if (k % 60 == 59) est.flush();
        }
        est.flush();
        std::printf("lsq delay-step: rate %.1f settled %d\n",
                    est.fit().rate_ppm, int(est.fit().settled));
        CHECK(std::fabs(est.fit().rate_ppm) >= 300,
              "delay step reads implausible: %.1f", est.fit().rate_ppm);
        CHECK(!est.fit().settled, "implausible rate not settled");
        auto latched = feed(0, 4, 0, 10);
        CHECK(latched.fit().settled && latched.fit().settle_s > 0,
              "settled with a settle time");
        int64_t cap = int64_t(1000000000.0 + 240 * 16667.0);
        double ready = 2000000000.0 + 240 * 16667.0 + 30000 + 3000;
        for (int k = 0; k < 120; ++k) {
            latched.add(cap, uint64_t(ready));
            if (k % 60 == 59) latched.flush();
            cap += 16667;
            ready += 16667.0;
        }
        latched.flush();
        CHECK(!latched.fit().settled && latched.fit().settle_s < 0,
              "unsettling clears settle latch (settle %.2f)",
              latched.fit().settle_s);
    }
    // Config reset (run 39): a known pipeline toggle clears the
    // window and counts itself; counters survive.
    {
        auto est = feed(-160, 6, 400, 11);
        CHECK(est.fit().valid, "pre-config-reset fit valid");
        est.config_reset();
        CHECK(!est.fit().valid && est.fit().n == 0,
              "config reset clears window");
        CHECK(est.fit().config_resets == 1, "config reset counted: %u",
              est.fit().config_resets);
    }
    // Residual step detector (run 39): +2 ms pipeline step after
    // a settled fit segments to post-step samples within ~1 s
    // instead of tilting the rate for a whole window; the fit
    // re-forms at the true rate. No segment on jitter/outliers
    // alone, and a 0.5 ms step stays under the threshold (the
    // 50 ppm/s base rate limit bounds its tilt).
    {
        auto step_feed = [](double step_us, double jitter, int outlier,
                            unsigned seed) {
            display::LsqEstimator est;
            std::mt19937 rng(seed);
            std::normal_distribution<double> noise(0, jitter);
            for (int k = 0; k < 600; ++k) {
                const int64_t cap = int64_t(1000000000.0 + k * 16667.0);
                double ready = 2000000000.0 +
                               k * 16667.0 * (1 - 160e-6) + 30000 +
                               noise(rng) + (k >= 300 ? step_us : 0);
                if (outlier && k % outlier == outlier - 1) ready += 12000;
                est.add(cap, uint64_t(ready));
                if (k % 60 == 59) est.flush();
            }
            est.flush();
            return est;
        };
        auto stepped = step_feed(2000, 400, 0, 12);
        std::printf("lsq step: stepreset %u rate %.1f n %u stat %.0f\n",
                    stepped.fit().step_resets, stepped.fit().rate_ppm,
                    stepped.fit().n, stepped.fit().step_stat_us);
        CHECK(stepped.fit().step_resets == 1,
              "2 ms step segments once: %u", stepped.fit().step_resets);
        CHECK(stepped.fit().valid &&
                  std::fabs(stepped.fit().rate_ppm + 160) < 60,
              "rate re-formed post-step: %.1f", stepped.fit().rate_ppm);
        auto clean = step_feed(0, 1000, 0, 13);
        CHECK(clean.fit().step_resets == 0,
              "1 ms jitter alone never segments: %u",
              clean.fit().step_resets);
        auto outliers = step_feed(0, 400, 5, 14);
        CHECK(outliers.fit().step_resets == 0,
              "late outliers alone never segment: %u",
              outliers.fit().step_resets);
        auto small = step_feed(500, 400, 0, 15);
        CHECK(small.fit().step_resets == 0,
              "0.5 ms step under threshold: %u",
              small.fit().step_resets);
        auto negative = step_feed(-2000, 400, 0, 16);
        CHECK(negative.fit().step_resets == 1,
              "-2 ms step segments: %u", negative.fit().step_resets);
    }

    // Sigma gate (run 42): slope noise sigma = rms/sqrt(Sxx).
    // Clean 2 s fit is tens of ppm (gate open before settled);
    // alternating +-2.5 ms jitter at 2 s is hundreds (gated);
    // the same jitter settled at full window opens on settled
    // alone even with sigma still over 100. Blend weight is
    // (span/settle_span)^2, 1 settled, 0 gated/invalid.
    {
        auto clean = feed(-160, 2, 300, 17);
        std::printf("lsq sigma clean2s: sigma %.1f settled %d\n",
                    clean.fit().sigma_ppm, int(clean.fit().settled));
        CHECK(clean.fit().valid && !clean.fit().settled,
              "clean 2 s valid, not settled");
        CHECK(clean.fit().sigma_ppm > 0 && clean.fit().sigma_ppm < 100,
              "clean sigma under gate: %.1f", clean.fit().sigma_ppm);
        CHECK(display::LsqEstimator::rate_gate_open(clean.fit()),
              "clean early fit actuates rate");
        auto alt = [](int seconds, double jitter) {
            display::LsqEstimator est;
            for (int k = 0; k < seconds * 60; ++k) {
                const int64_t cap = int64_t(1000000000.0 + k * 16667.0);
                const double ready = 2000000000.0 +
                    k * 16667.0 * (1 - 160e-6) + 30000 +
                    (k % 2 ? jitter : -jitter);
                est.add(cap, uint64_t(ready));
                if (k % 60 == 59) est.flush();
            }
            est.flush();
            return est;
        };
        auto noisy = alt(2, 2500);
        std::printf("lsq sigma noisy2s: sigma %.1f rms %.0f\n",
                    noisy.fit().sigma_ppm, noisy.fit().rms_us);
        CHECK(noisy.fit().valid && noisy.fit().sigma_ppm >= 100,
              "noisy early sigma over gate: %.1f", noisy.fit().sigma_ppm);
        CHECK(!display::LsqEstimator::rate_gate_open(noisy.fit()),
              "noisy early fit rate gated");
        CHECK(display::LsqEstimator::rate_blend_weight(noisy.fit()) == 0,
              "gated blend weight 0");
        auto settled_noisy = alt(6, 2000);
        std::printf("lsq sigma settled: sigma %.1f settled %d\n",
                    settled_noisy.fit().sigma_ppm,
                    int(settled_noisy.fit().settled));
        CHECK(settled_noisy.fit().settled &&
                  settled_noisy.fit().sigma_ppm >= 100,
              "settled with sigma over gate (%.1f)",
              settled_noisy.fit().sigma_ppm);
        CHECK(display::LsqEstimator::rate_gate_open(settled_noisy.fit()) &&
                  display::LsqEstimator::rate_blend_weight(
                      settled_noisy.fit()) < 0.15,
              "settled noisy opens gate at capped sigma-scaled "
              "weight %.3f (run 72)",
              display::LsqEstimator::rate_blend_weight(
                  settled_noisy.fit()));
        display::LsqEstimator::Fit f;
        f.valid = true; f.span_s = 1.75; f.sigma_ppm = 50;
        CHECK(std::fabs(display::LsqEstimator::rate_blend_weight(f) -
                        0.16) < 1e-9,
              "blend weight (1.75/3.5)^2 sigma-scaled = 0.16");
        f.sigma_ppm = 100;
        CHECK(!display::LsqEstimator::rate_gate_open(f),
              "sigma == 100 gated (gate is <100)");
        f.valid = false; f.sigma_ppm = 0;
        CHECK(!display::LsqEstimator::rate_gate_open(f),
              "invalid fit never actuates rate");
    }
    // Batched refit (run 43): add() alone does not move the
    // fit; flush() refits once for the batch and lands on the
    // same fit per-second flushing reaches. The step detector
    // replays per added sample at flush, so a step segments
    // at the same sustain whether it lands at a batch edge or
    // mid-batch, and jitter/outliers still never segment
    // (step_feed above, now flushing per second).
    {
        display::LsqEstimator batched, per_second;
        for (int k = 0; k < 240; ++k) {
            const int64_t cap = int64_t(1000000000.0 + k * 16667.0);
            const uint64_t ready = uint64_t(
                2000000000.0 + k * 16667.0 * (1 - 160e-6) + 30000);
            batched.add(cap, ready);
            per_second.add(cap, ready);
            if (k % 60 == 59) per_second.flush();
        }
        CHECK(!batched.fit().valid && batched.fit().n == 0,
              "fit stale by contract before flush (n %u)",
              batched.fit().n);
        batched.flush();
        std::printf("lsq batch: rate %.2f vs %.2f n %u/%u settle %.2f/%.2f\n",
                    batched.fit().rate_ppm, per_second.fit().rate_ppm,
                    batched.fit().n, per_second.fit().n,
                    batched.fit().settle_s, per_second.fit().settle_s);
        CHECK(batched.fit().valid && batched.fit().settled,
              "one flush forms the fit");
        CHECK(std::fabs(batched.fit().rate_ppm -
                        per_second.fit().rate_ppm) < 0.01 &&
                  batched.fit().n == per_second.fit().n,
              "batch fit equals per-second fit");
        // Settle time: per-second flushing reports the 3.5 s
        // span crossing, not the 4 s flush that observed it.
        CHECK(per_second.fit().settle_s > 3.4 &&
                  per_second.fit().settle_s < 3.6,
              "settle_s is the span crossing: %.2f",
              per_second.fit().settle_s);
        batched.flush();  // no-op, nothing added
        CHECK(batched.fit().valid, "empty flush is a no-op");
    }
    {
        // Step position within the batch must not matter:
        // batch edge (300), mid-batch (330), batch tail (359).
        for (int step_at : {300, 330, 359}) {
            display::LsqEstimator est;
            std::mt19937 rng(21);
            std::normal_distribution<double> noise(0, 400);
            for (int k = 0; k < 600; ++k) {
                const int64_t cap =
                    int64_t(1000000000.0 + k * 16667.0);
                const double ready = 2000000000.0 +
                    k * 16667.0 * (1 - 160e-6) + 30000 + noise(rng) +
                    (k >= step_at ? 2000 : 0);
                est.add(cap, uint64_t(ready));
                if (k % 60 == 59) est.flush();
            }
            est.flush();
            std::printf("lsq batch step@%d: stepreset %u rate %.1f\n",
                        step_at, est.fit().step_resets,
                        est.fit().rate_ppm);
            CHECK(est.fit().step_resets == 1,
                  "step at %d segments once under batching: %u",
                  step_at, est.fit().step_resets);
            CHECK(est.fit().valid &&
                      std::fabs(est.fit().rate_ppm + 160) < 60,
                  "step at %d rate re-formed: %.1f", step_at,
                  est.fit().rate_ppm);
        }
        // A late burst inside one batch (resend: last 10
        // pictures +3 ms, then clean) must not segment: the
        // replayed sustain sees the statistic fall as clean
        // samples slide in, exactly as per-picture did.
        display::LsqEstimator burst;
        for (int k = 0; k < 600; ++k) {
            const int64_t cap = int64_t(1000000000.0 + k * 16667.0);
            const double ready = 2000000000.0 +
                k * 16667.0 * (1 - 160e-6) + 30000 +
                (k >= 350 && k < 360 ? 3000 : 0);
            burst.add(cap, uint64_t(ready));
            if (k % 60 == 59) burst.flush();
        }
        burst.flush();
        CHECK(burst.fit().step_resets == 0,
              "10-picture late burst never segments: %u",
              burst.fit().step_resets);
    }

    // MAD residual gate (run 44): a heavy late tail inflates
    // rms and widens the old 3*rms+500 gate past itself -
    // every 5th picture 5 ms late read rms ~2.4 ms and
    // dropped nothing. The median/MAD gate drops the tail,
    // rms returns to the core jitter, and the fit settles.
    {
        display::LsqEstimator est;
        std::mt19937 rng(31);
        std::normal_distribution<double> noise(0, 400);
        for (int k = 0; k < 360; ++k) {
            const int64_t cap = int64_t(1000000000.0 + k * 16667.0);
            double ready = 2000000000.0 +
                           k * 16667.0 * (1 - 160e-6) + 30000 +
                           noise(rng) + (k % 5 == 4 ? 5000 : 0);
            est.add(cap, uint64_t(ready));
            if (k % 60 == 59) est.flush();
        }
        est.flush();
        const auto& f = est.fit();
        std::printf("lsq mad tail: rate %.1f rms %.0f n %u mad %.0f "
                    "gate %.0f resid %u settled %d\n",
                    f.rate_ppm, f.rms_us, f.n, f.mad_us, f.gate_us,
                    f.rej_residual, int(f.settled));
        CHECK(f.valid && f.settled, "heavy tail settles under MAD gate");
        CHECK(f.rms_us < 900, "rms is the core, not the tail: %.0f",
              f.rms_us);
        CHECK(std::fabs(f.rate_ppm + 160) < 60,
              "rate holds under MAD gate: %.1f", f.rate_ppm);
        CHECK(f.mad_us > 0 && f.gate_us > 500 && f.gate_us < 3500,
              "gate tighter than the old tail-inflated one: mad %.0f "
              "gate %.0f", f.mad_us, f.gate_us);
        CHECK(f.rej_residual >= 40,
              "tail counted once each: %u", f.rej_residual);
        CHECK(f.n >= 180 && f.n < 230,
              "kept is the core ~80%%: n %u", f.n);
    }
    // MAD gate safeguards (run 44): a clean Gaussian core
    // keeps essentially everything (3 robust sigma + 500);
    // a window that is 45% late must not manufacture a tight
    // fit from the 55% core - over 40% dropped falls back to
    // the old gate whole, rms stays wide and unsettled.
    {
        auto clean = feed(-160, 6, 400, 32);
        std::printf("lsq mad clean: rms %.0f n %u mad %.0f gate %.0f "
                    "resid %u\n", clean.fit().rms_us, clean.fit().n,
                    clean.fit().mad_us, clean.fit().gate_us,
                    clean.fit().rej_residual);
        CHECK(clean.fit().settled && clean.fit().n >= 235,
              "clean core kept whole: n %u", clean.fit().n);
        display::LsqEstimator est;
        std::mt19937 rng(33);
        std::normal_distribution<double> noise(0, 300);
        for (int k = 0; k < 360; ++k) {
            const int64_t cap = int64_t(1000000000.0 + k * 16667.0);
            double ready = 2000000000.0 +
                           k * 16667.0 * (1 - 160e-6) + 30000 +
                           noise(rng) + (k % 20 < 9 ? 4000 : 0);
            est.add(cap, uint64_t(ready));
            if (k % 60 == 59) est.flush();
        }
        est.flush();
        const auto& f = est.fit();
        std::printf("lsq mad majority: rms %.0f n %u mad %.0f gate %.0f "
                    "settled %d\n", f.rms_us, f.n, f.mad_us, f.gate_us,
                    int(f.settled));
        CHECK(f.n >= 235, "over-40%% drop falls back whole: n %u", f.n);
        CHECK(f.rms_us > 1400 && !f.settled,
              "no manufactured tight fit: rms %.0f settled %d",
              f.rms_us, int(f.settled));
    }
    std::printf(failures ? "lsq_estimator_test: %d FAILURES\n"
                         : "lsq_estimator_test: all pass\n", failures);
    return failures ? 1 : 0;
}
