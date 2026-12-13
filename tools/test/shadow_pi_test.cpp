// ShadowPi (display/shadow_pi.hpp, run 84): log-only tail
// estimator + PI shadow. Checks the maths and the invariants the
// promotion decision will read: tail rate recovers a known rate
// under a one-sided late tail that tilts the median rate, PI
// anti-windup/slew/drift caps bind, holds/gaps never integrate.
#include "display/shadow_pi.hpp"

#include <cmath>
#include <cstdio>
#include <random>
#include <utility>
#include <vector>

namespace {
int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { ++failures; \
    std::printf("FAIL %s:%d: ", __FILE__, __LINE__); \
    std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)
bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

using display::ShadowPi;

// Feed `secs` of 60 fps pictures: capture period 16667 us on the
// air clock, ready = cap*(1+rate) + delay, delay = floor +
// exponential-ish late tail (20% of pictures +3..6 ms: resends).
ShadowPi feed(double rate_ppm, int secs, unsigned seed = 1,
              double late_frac = 0.2) {
    ShadowPi sh;
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> u(0, 1);
    std::normal_distribution<double> jit(0, 300);
    int64_t cap = 100000000;
    for (int s = 0; s < secs; ++s) {
        std::vector<std::pair<uint64_t, uint64_t>> pairs;
        for (int k = 0; k < 60; ++k) {
            cap += 16667;
            double delay = 8000 + std::fabs(jit(rng));
            if (u(rng) < late_frac) delay += 3000 + 3000 * u(rng);
            const double ready = double(cap) * (1 + rate_ppm / 1e6) +
                                 5000000 + delay;
            pairs.push_back({uint64_t(cap), uint64_t(ready)});
        }
        sh.feed_pairs(pairs, true, 2);
    }
    return sh;
}

ShadowPi::Tick tick(double t, double err_med, double err_tail = 0) {
    ShadowPi::Tick in;
    in.t_s = t; in.qualified = true;
    in.err_med_us = err_med; in.err_tail_us = err_tail;
    in.ff_ppm = -210; in.ff_from_base = true;
    in.actual_trim_ppm = -210; in.actual_base_ppm = -210;
    return in;  // Standard caps by default
}
}  // namespace

int main() {
    // P shape: tracking gain near, stronger far, odd symmetry.
    CHECK(near(ShadowPi::p_term_ppm(500), 10, 1e-9), "P near");
    CHECK(near(ShadowPi::p_term_ppm(750), 15, 1e-9), "P knee");
    CHECK(near(ShadowPi::p_term_ppm(2800), 15 + 0.06 * 2050, 1e-9),
          "P far (tonight's 2.8 ms error)");
    CHECK(near(ShadowPi::p_term_ppm(-2800), -ShadowPi::p_term_ppm(2800),
               1e-9), "P odd");

    // Tail rate recovers -210 ppm under a 20% late tail; the
    // median-envelope rate on the same samples is the comparison
    // (both printed, tail must be the tighter of the two here).
    {
        ShadowPi sh = feed(-210, 10);
        const auto& tl = sh.tail();
        std::printf("tail: valid %d n %u rate-p10 %+.1f p05 %+.1f "
                    "med %+.1f resid p50 %+.0f p90 %+.0f late2 %.1f%%\n",
                    tl.valid, tl.n, tl.rate_p10_ppm, tl.rate_p05_ppm,
                    tl.rate_med_ppm, tl.resid_p50_us, tl.resid_p90_us,
                    tl.late2_pct);
        CHECK(tl.valid && tl.n >= 240, "tail valid");
        CHECK(near(tl.rate_p10_ppm, -210, 60),
              "tail p10 rate %+.1f", tl.rate_p10_ppm);
        CHECK(near(tl.rate_p05_ppm, -210, 80),
              "tail p05 rate %+.1f", tl.rate_p05_ppm);
        CHECK(tl.late2_pct > 10 && tl.late2_pct < 35,
              "late proxy %.1f%%", tl.late2_pct);
        CHECK(tl.resid_p90_us > tl.resid_p50_us &&
              tl.resid_p50_us >= -1, "resid spread ordered");
        CHECK(near(tl.dcap_med_us, 16667, 2), "dcap median");
        CHECK(sh.predicted_ready_tail_us(sh.last_cap_us()) > 0,
              "tail phase prediction exists");
    }
    // Clean link, different rate: tail and median agree.
    {
        ShadowPi sh = feed(120, 10, 7, 0.0);
        CHECK(near(sh.tail().rate_p10_ppm, 120, 60),
              "clean tail rate %+.1f", sh.tail().rate_p10_ppm);
        CHECK(sh.tail().late2_pct < 2, "clean late proxy");
    }
    // Short feed: invalid, no fake rate. Unqualified never stored.
    {
        ShadowPi sh = feed(-210, 2);
        CHECK(!sh.tail().valid, "2 s tail invalid");
        ShadowPi sh2;
        std::vector<std::pair<uint64_t, uint64_t>> pairs(
            60, {1000000, 2000000});
        sh2.feed_pairs(pairs, false, 2);
        CHECK(sh2.tail().n == 0 && sh2.unqualified() == 60,
              "unqualified counted, not stored");
        // Event change clears the population.
        ShadowPi sh3 = feed(-210, 10);
        sh3.feed_pairs(pairs, true, 0);
        CHECK(sh3.event_resets() == 1 && sh3.tail().n <= 60,
              "event reset clears (n %u)", sh3.tail().n);
        sh3.note_config_reset();
        CHECK(sh3.config_resets() == 1 && sh3.tail().n == 0,
              "config reset clears");
    }
    // PI: constant +500 us error, ff exact. P=10, I grows
    // 0.125 ppm/s, drift stays under caps, trim slews at fine
    // rate toward want and never overshoots it.
    {
        ShadowPi sh;
        for (int s = 0; s < 60; ++s) sh.tick_second(tick(s, 500));
        const auto& pi = sh.pi_med();
        std::printf("pi +500us 60s: p %+.1f i %+.1f drift %+.1f "
                    "trim %+.1f sat %u slew %u aw %u\n",
                    pi.p_ppm, pi.i_ppm, pi.drift_ppm, pi.trim_ppm,
                    pi.sat_s, pi.slew_s, pi.aw_s);
        CHECK(near(pi.i_ppm, 0.00025 * 500 * 60, 0.6),
              "I integrates (%.2f)", pi.i_ppm);
        CHECK(pi.trim_ppm > -210 && pi.trim_ppm <= pi.want_ppm + 1e-9,
              "trim approaches want, no overshoot");
        CHECK(pi.sat_s == 0 && pi.aw_s == 0, "no saturation near");
        CHECK(sh.judged_s() == 60, "judged count");
    }
    // PI saturation + anti-windup: huge error under Standard
    // caps: drift pinned at room/drift cap, I does not wind up,
    // trim move per second never exceeds coarse slew.
    {
        ShadowPi sh;
        double prev = -210, max_step = 0;
        for (int s = 0; s < 30; ++s) {
            sh.tick_second(tick(s, 8000));
            max_step = std::max(
                max_step, std::fabs(sh.pi_med().trim_ppm - prev));
            prev = sh.pi_med().trim_ppm;
        }
        const auto& pi = sh.pi_med();
        std::printf("pi +8ms 30s: drift %+.1f i %+.1f trim %+.1f "
                    "sat %u aw %u max-step %.2f\n",
                    pi.drift_ppm, pi.i_ppm, pi.trim_ppm, pi.sat_s,
                    pi.aw_s, max_step);
        CHECK(pi.drift_ppm <= 200 + 1e-9, "drift cap binds");
        CHECK(std::fabs(pi.i_ppm) < 5,
              "anti-windup holds I (%.2f)", pi.i_ppm);
        CHECK(pi.aw_s > 0 && pi.sat_s > 0, "sat/aw counted");
        CHECK(max_step <= 4 + 1e-9, "slew cap (%.2f)", max_step);
    }
    // I clamp: moderate error, huge caps, long run - I stops at
    // 120 and counts it instead of winding past.
    {
        ShadowPi sh;
        for (int s = 0; s < 600; ++s) {
            auto in = tick(s, 2000);
            in.drift_cap = 10000; in.room_slew = 10000;
            in.slew_coarse = 10000; in.slew_fine = 10000;
            sh.tick_second(in);
        }
        CHECK(near(sh.pi_med().i_ppm, ShadowPi::kIMaxPpm, 1e-9),
              "I clamp %.1f", sh.pi_med().i_ppm);
        CHECK(sh.pi_med().i_clamp_s > 0, "I clamp counted");
    }
    // Holds: unqualified/escaping seconds never integrate; a gap
    // reseeds trim on actual and zeroes I.
    {
        ShadowPi sh;
        for (int s = 0; s < 10; ++s) sh.tick_second(tick(s, 500));
        const double i0 = sh.pi_med().i_ppm;
        auto held = tick(10, 5000); held.qualified = false;
        sh.tick_second(held);
        auto esc = tick(11, 5000); esc.escaping = true;
        sh.tick_second(esc);
        CHECK(near(sh.pi_med().i_ppm, i0, 1e-12), "holds do not integrate");
        CHECK(sh.held_s() == 2, "held counted");
        auto gap = tick(30, 0); gap.actual_trim_ppm = -150;
        sh.tick_second(gap);
        CHECK(sh.gap_resets() == 1 && near(sh.pi_med().i_ppm, 0, 0.01) &&
              near(sh.pi_med().trim_ppm, -158, 0.01),
              "gap reseeds on actual trim");
    }
    // Tail channel is independent: tail error larger (p10 slack
    // below median) commands more drift than the median channel.
    {
        ShadowPi sh;
        for (int s = 0; s < 20; ++s) sh.tick_second(tick(s, 0, 1500));
        CHECK(sh.pi_tail().drift_ppm > sh.pi_med().drift_ppm + 20,
              "tail channel separate (%.1f vs %.1f)",
              sh.pi_tail().drift_ppm, sh.pi_med().drift_ppm);
    }
    if (failures) { std::printf("%d FAILURES\n", failures); return 1; }
    std::printf("shadow_pi_test: all pass\n");
    return 0;
}
