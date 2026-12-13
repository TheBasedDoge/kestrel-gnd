// ClockLock (display/clock_lock.hpp) against a simulated camera and screen: the
// camera's pictures arrive with jitter at their own rate, the screen's slack
// moves 1 us a second per ppm the trim is off the camera's rate.
#include "display/clock_lock.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

namespace {
const double kTarget = display::ClockLock::Config{}.target_slack_us;
int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { ++failures; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

struct Result {
    double final_slack, final_trim, max_step, settle_s, trim_spread, settled_step;
    int crossings;       // pictures past the deadline (a repeated refresh each)
    int crossings_late;  // the same once settled
};

// base: the trim that matches the camera (ppm); start: the first slack (us).
// fast: the Fast Settle FAST cell (set_settle_mode(1)), applied live before the run.
Result run(double base, double start_slack, double start_trim, double seconds, double jitter_us,
           unsigned seed = 1, bool fast = false) {
    const double P = 16667;
    std::mt19937 rng(seed);
    std::normal_distribution<double> noise(0, jitter_us);
    display::ClockLock lock(start_trim);
    if (fast) lock.set_settle_mode(1);
    double slack = start_slack, trim = start_trim, prev = trim, max_step = 0;
    Result r{0, 0, 0, -1, 0, 0, 0, 0};
    std::vector<double> late_trims;
    for (int s = 0; s < int(seconds); ++s) {
        std::vector<double> xs;
        for (int k = 0; k < 60; ++k) {
            slack += (trim - base) / 60.0;  // 1 us/s per ppm
            slack = std::fmod(slack + P, P);
            double x = slack + noise(rng);
            if (x < 0 || x >= P) {
                ++r.crossings;
                if (r.settle_s >= 0) ++r.crossings_late;
            }
            xs.push_back(std::fmod(x + P, P));
        }
        std::nth_element(xs.begin(), xs.begin() + 30, xs.end());
        trim = lock.update(s, xs[30], P);
        max_step = std::max(max_step, std::fabs(trim - prev));
        if (r.settle_s >= 0 && s > r.settle_s + 60) r.settled_step = std::max(r.settled_step, std::fabs(trim - prev));
        prev = trim;
        if (r.settle_s < 0 && std::fabs(slack - kTarget) < 300 && std::fabs(trim - base) < 5) r.settle_s = s;
        if (r.settle_s >= 0) late_trims.push_back(trim);
    }
    r.final_slack = slack;
    r.final_trim = trim;
    r.max_step = max_step;
    if (!late_trims.empty()) {
        auto [lo, hi] = std::minmax_element(late_trims.begin(), late_trims.end());
        r.trim_spread = *hi - *lo;
    }
    return r;
}

void report(const char *name, const Result &r) {
    std::printf("%-34s settle %5.0f s  slack %6.0f us  trim %7.1f ppm  step %.2f (settled %.2f)  spread %.1f  crossings %d (%d settled)\n",
                name, r.settle_s, r.final_slack, r.final_trim, r.max_step, r.settled_step, r.trim_spread, r.crossings, r.crossings_late);
}
}  // namespace

int main() {
    // First run: no trim learnt, the camera 250 ppm slow, slack half a frame off.
    auto a = run(250, 12000, 0, 1500, 500);
    report("first run, camera 250 ppm slow", a);
    CHECK(a.settle_s >= 0 && a.settle_s < 900, "settles within 15 min (%.0f)", a.settle_s);
    CHECK(std::fabs(a.final_slack - kTarget) < 400, "slack at the target (%.0f)", a.final_slack);
    CHECK(std::fabs(a.final_trim - 250) < 5, "trim at the camera's rate (%.1f)", a.final_trim);
    CHECK(a.max_step <= 4.0001, "never faster than the PCR follows (%.3f)", a.max_step);
    CHECK(a.crossings_late == 0, "no picture past the deadline once settled (%d)", a.crossings_late);
    CHECK(a.trim_spread < 30, "trim quiet once settled (%.1f)", a.trim_spread);
    CHECK(a.settled_step <= 1.0001, "a minute after settling: no faster than 1 ppm/s (%.3f)", a.settled_step);

    // Trim learnt before: only the phase to bring in, from either side.
    for (double start : {1500.0, 9000.0, 15500.0}) {
        auto b = run(250, start, 250, 600, 500, unsigned(start));
        char name[64];
        std::snprintf(name, sizeof name, "learnt trim, slack from %.0f", start);
        report(name, b);
        CHECK(b.settle_s >= 0 && b.settle_s < 300, "settles within 5 min (%.0f)", b.settle_s);
        CHECK(b.crossings_late == 0, "none past the deadline once settled (%d)", b.crossings_late);
        CHECK(b.max_step <= 4.0001, "slew kept (%.3f)", b.max_step);
    }

    // A camera faster than the screen, and heavier jitter.
    auto c = run(-250, 7000, 0, 1500, 900, 7);
    report("camera 250 ppm fast, 900 us jitter", c);
    CHECK(c.settle_s >= 0, "settles");
    CHECK(std::fabs(c.final_trim + 250) < 8, "trim at the camera's rate (%.1f)", c.final_trim);

    // An air unit seen before, 520 ppm from the last: its rate expected, the
    // trim slewed there (never a step: a PCR re-lock is a black screen).
    {
        const double P = 16667, base = 160;
        display::ClockLock k(-360);
        k.expect_rate(base);
        CHECK(std::fabs(k.trim_ppm() + 360) < 1e-9 && k.estimated(), "expect_rate does not move the trim at once");
        double slack = 2000, trim = k.trim_ppm(), prev = trim, max_step = 0, worst = 0;
        int settle = -1;
        for (int s = 0; s < 600; ++s) {
            slack = std::fmod(slack + (trim - base) + P, P);
            trim = k.update(s, slack, P);
            max_step = std::max(max_step, std::fabs(trim - prev));
            prev = trim;
            if (settle < 0 && std::fabs(slack - kTarget) < 300 && std::fabs(trim - base) < 5) settle = s;
            if (settle >= 0) worst = std::max(worst, std::fabs(slack - kTarget));
        }
        std::printf("%-34s settle %5d s  trim %7.1f ppm  step %.2f  worst after %.0f us\n", "known unit 520 ppm away", settle, trim, max_step, worst);
        CHECK(settle >= 0 && settle < 300, "rate and phase in within 5 min (%d)", settle);
        CHECK(std::fabs(trim - base) < 5, "trim at its rate (%.1f)", trim);
        CHECK(max_step <= 4.0001, "slew kept (%.3f)", max_step);
    }

    // A gap in the pictures restarts the estimate without a jump.
    display::ClockLock lock(100);
    double t = lock.update(0, kTarget, 16667);
    t = lock.update(10, kTarget, 16667);
    CHECK(std::fabs(t - 100) <= 4.0001, "a gap moves the trim at most one step (%.2f)", t);

    // Fast Settle FAST: the trim-step retune, same camera and seed as the first
    // run. Settles sooner, still lands on the camera's rate, and never
    // steps faster than its own 40 ppm/s slew.
    auto d = run(250, 12000, 0, 1500, 500, 1, true);
    report("fast settle, camera 250 ppm slow", d);
    CHECK(d.settle_s >= 0 && d.settle_s < a.settle_s, "fast settles sooner than standard (%.0f vs %.0f)", d.settle_s, a.settle_s);
    CHECK(std::fabs(d.final_slack - kTarget) < 400, "fast: slack at the target (%.0f)", d.final_slack);
    CHECK(std::fabs(d.final_trim - 250) < 5, "fast: trim at the camera's rate (%.1f)", d.final_trim);
    CHECK(d.max_step <= 40.0001, "fast: never faster than its 40 ppm/s slew (%.3f)", d.max_step);
    CHECK(d.crossings_late == 0, "fast: no picture past the deadline once settled (%d)", d.crossings_late);

    // Toggling Fast Settle live: the slew cap follows the toggle at once.
    {
        display::ClockLock k2(0);
        k2.set_settle_mode(1);
        double t1 = k2.update(0, 12000, 16667);  // far from the target: a full-slew step
        CHECK(std::fabs(t1) <= 40.0001 && std::fabs(t1) > 20.0, "fast steps up to its 40 ppm/s slew (%.2f)", t1);
        k2.set_settle_mode(0);
        double t2 = k2.update(1, 12000, 16667);
        CHECK(std::fabs(t2 - t1) <= 4.0001, "back to standard, steps capped at 4 ppm/s (%.2f)", t2 - t1);
    }

    // Wrap-escape latch (upstream f23dfe8): slack jittering across the
    // 0 / refresh wrap flips err's sign every second; the latch holds the
    // first escape direction, so the trim keeps moving one way.
    {
        display::ClockLock k3(0);
        double prev = 0;
        bool one_way = true;
        for (int s = 0; s < 3; ++s) {
            const double trim = k3.update(s, s % 2 ? 16467 : 200, 16667);
            if (trim <= prev) one_way = false;
            prev = trim;
        }
        CHECK(one_way, "wrap latch: trim escapes one way across the wrap (%.2f)", prev);
    }

    // Estimator robustness: ms-noise medians and ready-event steps
    // must not swing the camera-rate estimate to +-1000 ppm (the
    // 2026-12-10 flight: phase rotating, replaced frames, stutter
    // with Beam Racing OFF too).
    {
        display::ClockLock k4(100);
        double max_base = 0;
        for (int s = 0; s < 120; ++s) {
            // Median slack alternating +-5 ms (span 11 ms, p01 ~0),
            // with a 9 ms ready-event step every 27 s (degraded trip).
            double slack = 7000 + (s % 2 ? 5000 : -5000) + ((s / 27) % 2 ? 9000 : 0);
            slack = std::fmod(slack, 16667.0);
            if (slack < 0) slack += 16667;
            k4.update(s, slack, 16667);
            max_base = std::max(max_base, std::fabs(k4.base_ppm()));
        }
        CHECK(max_base <= 300, "estimate clamped to crystal range (%.0f ppm)", max_base);
        CHECK(std::fabs(k4.base_ppm() - 100) < 350,
              "estimate does not diverge under noise/steps (%.0f ppm)", k4.base_ppm());
    }

    // Qualification + watchdog: unqualified seconds hold the trim
    // and never enter the fit; event change clears the window;
    // base_ pinned at clamp >20 s resets loudly (diverged count).
    {
        display::ClockLock k5(0);
        for (int s = 0; s < 30; ++s) k5.update(s, 7000, 16667, true, 1);
        const double base_before = k5.base_ppm();
        for (int s = 30; s < 40; ++s) k5.update(s, 1000, 16667, false, 1);
        CHECK(k5.base_ppm() == base_before, "unqualified seconds do not move base (%.1f)", k5.base_ppm());
        display::ClockLock k6(0);
        k6.expect_rate(300);
        for (int s = 0; s < 30; ++s) k6.update(s, 7000 - s * 300.0 > 0 ? 7000 - s * 300.0 : 7000, 16667, true, 0);
        CHECK(k6.diverged() >= 1 || std::fabs(k6.base_ppm()) < 300,
              "watchdog resets a clamp-pinned estimate (base %.0f, diverged %u)",
              k6.base_ppm(), k6.diverged());
    }

    // Trim decomposition (run 25): trim = base (crystal, +-300
    // clamp) + drift (phase term, Fast cap 500). A persistent
    // phase error under Fast Settle legitimately takes trim past
    // +-300 (measured -367..-411, camera -120..-200) without base
    // leaving the crystal clamp; clamp/cap hits are counted.
    {
        display::ClockLock k7(-160);
        k7.set_settle_mode(1);
        k7.set_beam_race(true);  // beam target 4000
        // Slack median pinned 3.5 ms over target: err -3500 us,
        // drift -210 ppm at Fast gain 0.06, trim toward -370.
        for (int s = 0; s < 30; ++s) k7.update(s, 7500, 16667, true, 2);
        CHECK(std::fabs(k7.base_ppm()) <= 300,
              "base stays in crystal clamp (%.0f ppm)", k7.base_ppm());
        CHECK(k7.drift_ppm() < -150,
              "drift carries the phase error (%.0f ppm)", k7.drift_ppm());
        CHECK(k7.trim_ppm() < -300,
              "trim past -300 is base+drift, not crystal (%.0f ppm)", k7.trim_ppm());
    }
    {
        // Wild medians hit the fit clamp and are counted; base
        // itself never leaves +-300 (watchdog unchanged above).
        display::ClockLock k8(0);
        // Median ramping -400 us/s: raw fit +400 ppm, past the clamp.
        for (int s = 0; s < 30; ++s)
            k8.update(s, 15000 - 400.0 * s, 16667, true, 0);
        CHECK(k8.fit_clamp_hits() > 0, "fit clamp hits counted (%u)", k8.fit_clamp_hits());
        CHECK(std::fabs(k8.base_ppm()) <= 300,
              "base clamped under wild medians (%.0f ppm)", k8.base_ppm());
    }

    // Watchdog authority (run 34): off-target deadline scales
    // with drift authority, suppression holds it without
    // accumulating, and the fire records which watchdog/err.
    {
        using display::ClockLock;
        CHECK(ClockLock::off_target_deadline_s(3000, 200) == 22.5,
              "deadline scales: 3 ms at 200 ppm = 22.5 s");
        CHECK(ClockLock::off_target_deadline_s(1000, 500) == 20.0,
              "deadline floor 20 s");
        CHECK(ClockLock::off_target_deadline_s(-12248, 200) > 90,
              "Phase -6 bench err needs >90 s at Standard authority (%.0f)",
              ClockLock::off_target_deadline_s(-12248, 200));
        // Slack pinned 5.7 ms over target, estimated: deadline
        // ~43 s, so no reset at the old fixed 20 s, reset after.
        ClockLock k9(0);
        k9.expect_rate(0);
        for (int s = 0; s < 30; ++s) k9.update(s, 12748, 16667, true, 0);
        CHECK(k9.diverged() == 0,
              "off-target does not fire inside authority deadline");
        for (int s = 30; s < 60; ++s) k9.update(s, 12748, 16667, true, 0);
        CHECK(k9.diverged() >= 1 &&
              k9.last_watchdog() == ClockLock::Watchdog::OffTarget,
              "off-target fires past scaled deadline");
        CHECK(std::fabs(k9.last_watchdog_err_us() + 5748) < 1,
              "fire records err (%.0f us)", k9.last_watchdog_err_us());
        CHECK(k9.last_watchdog_deadline_s() > 40,
              "fire records deadline (%.0f s)", k9.last_watchdog_deadline_s());
        // Suppressed (Phase != 0 / camlock acquiring): never
        // fires, never accumulates.
        ClockLock k10(0);
        k10.expect_rate(0);
        for (int s = 0; s < 50; ++s)
            k10.update(s, 12748, 16667, true, 0, -1, true);
        CHECK(k10.diverged() == 0 && k10.off_target_s() == 0,
              "suppressed off-target neither fires nor accumulates (inside 60 s budget)");
        // Run 79: suppression budget exhausts; watchdog judges.
        for (int s = 50; s < 220; ++s)
            k10.update(s, 12748, 16667, true, 0, -1, true);
        CHECK(k10.diverged() >= 1,
              "suppression cap: watchdog eventually fires (diverged %u)",
              k10.diverged());
        // Clamp watchdog still fires under suppression, and
        // names itself.
        ClockLock k11(0);
        k11.expect_rate(300);
        for (int s = 0; s < 30; ++s)
            k11.update(s, 15000 - 300.0 * s, 16667, true, 0, -1, true);
        CHECK(k11.diverged() >= 1 &&
              k11.last_watchdog() == ClockLock::Watchdog::Clamp,
              "clamp watchdog fires under off-target suppression");
    }


    // LSQ actuation (run 35, cap run 72): cold base
    // movement rate-limited to 50 ppm/s, estimated-state
    // to CURRENT's 10 ppm/s (50 chased 91 ppm sigma noise
    // in flight), and a fit stale by >2 s stops
    // actuating instead of holding a fossil rate.
    {
        using display::ClockLock;
        ClockLock k12(0);
        k12.set_estimator(ClockLock::Estimator::Lsq4);
        std::vector<std::pair<uint64_t, uint64_t>> pairs;
        for (int k = 0; k < 240; ++k) {
            const uint64_t cap = uint64_t(1000000000.0 + k * 16667.0);
            const uint64_t ready = uint64_t(
                10000000.0 + k * 16667.0 * (1 - 160e-6) + 30000);
            pairs.push_back({cap, ready});
        }
        k12.feed_pictures(pairs, true, 2);
        CHECK(k12.lsq_fit().valid, "lsq shadow fit valid");
        k12.update(14.1, 4000, 16667, true, 2);
        CHECK(std::fabs(k12.base_ppm() + 48) < 1,
              "cold base blends 0.3 toward fit, -48 after 1 s (%.1f)", k12.base_ppm());
        k12.update(15.1, 4000, 16667, true, 2);
        CHECK(std::fabs(k12.base_ppm() + 58) < 1,
              "estimated base rate-limited to -58 after 2 s (%.1f)", k12.base_ppm());
        k12.update(17.1, 4000, 16667, true, 2);
        CHECK(std::fabs(k12.base_ppm() + 58) < 1,
              "stale fit does not actuate (base %.1f)", k12.base_ppm());
        CHECK(!k12.lsq_valid_at(17000000), "fit stale at t=17 s");
    }

    // Off-target watchdog judges fitted slack in Lsq4 (run 39):
    // median far off target with fitted on target never fires;
    // fitted far off with median on target fires past the
    // authority deadline and resets the fit (bounded fallback
    // via the screen's starvation watchdog). CURRENT judges
    // the median and ignores fitted entirely.
    {
        using display::ClockLock;
        auto run_wd = [](bool lsq_mode, double median, double fitted,
                         int seconds, ClockLock& lock) {
            lock.set_beam_race(true);  // beam target 4000
            if (lsq_mode) lock.set_estimator(ClockLock::Estimator::Lsq4);
            int k = 0;
            auto feed_second = [&]() {
                std::vector<std::pair<uint64_t, uint64_t>> pairs;
                for (int i = 0; i < 60; ++i, ++k) {
                    const uint64_t cap =
                        uint64_t(1000000000.0 + k * 16667.0);
                    const uint64_t ready = uint64_t(
                        10030000.0 + k * 16667.0 * (1 - 160e-6));
                    pairs.push_back({cap, ready});
                }
                lock.feed_pictures(pairs, true, 2);
            };
            for (int s = 0; s < 4; ++s) feed_second();
            for (int s = 0; s < seconds; ++s) {
                feed_second();
                lock.update(15.05 + s, median, 16667, true, 2, fitted);
                if (lock.diverged()) break;
            }
        };
        ClockLock ka(0);
        run_wd(true, 9000, 4000, 45, ka);
        CHECK(ka.diverged() == 0 && ka.off_target_s() == 0,
              "lsq watchdog: fitted on target, median off - no fire");
        ClockLock kb(0);
        run_wd(true, 4000, 9000, 60, kb);
        CHECK(kb.diverged() >= 1 &&
                  kb.last_watchdog() == ClockLock::Watchdog::OffTarget,
              "lsq watchdog: fitted off target fires");
        CHECK(std::fabs(kb.last_watchdog_err_us() + 5000) < 1,
              "lsq watchdog err is fitted err (%.0f)",
              kb.last_watchdog_err_us());
        CHECK(kb.lsq_fit().n == 0 && kb.lsq_watchdog_resets() == 1,
              "lsq watchdog fire resets the fit (n %u, resets %u)",
              kb.lsq_fit().n, kb.lsq_watchdog_resets());
        ClockLock kc(0);
        kc.expect_rate(0);
        run_wd(false, 4000, 9000, 10, kc);
        CHECK(kc.diverged() == 0 && kc.off_target_s() == 0,
              "current watchdog ignores fitted slack");
        // Config reset (run 39) clears the fit, keeps base.
        ClockLock kd(-160);
        run_wd(true, 4000, 4000, 5, kd);
        const double base_before = kd.base_ppm();
        kd.lsq_config_reset();
        CHECK(kd.lsq_fit().n == 0 && kd.lsq_fit().config_resets == 1,
              "config reset clears fit and counts");
        CHECK(kd.base_ppm() == base_before,
              "config reset keeps base (%.1f)", kd.base_ppm());
    }


    // Sigma-gated rate, phase early (run 42): a valid but
    // noisy 2 s fit (sigma hundreds of ppm) must not move
    // base, yet fitted-slack drift still actuates trim that
    // second; a clean early fit blends by (span/3.5)^2; a
    // settled noisy fit actuates at the run-72 capped,
    // sigma-scaled weight under the 10 ppm/s cap.
    {
        using display::ClockLock;
        auto feed_alt = [](ClockLock& lock, int seconds, double rate,
                           double jitter) {
            std::vector<std::pair<uint64_t, uint64_t>> pairs;
            for (int k = 0; k < seconds * 60; ++k) {
                const uint64_t cap = uint64_t(1000000000.0 + k * 16667.0);
                const uint64_t ready = uint64_t(
                    10030000.0 + k * 16667.0 * (1 + rate / 1e6) +
                    (k % 2 ? jitter : -jitter));
                pairs.push_back({cap, ready});
            }
            lock.feed_pictures(pairs, true, 2);
        };
        ClockLock kg(0);
        kg.set_beam_race(true);
        kg.set_estimator(ClockLock::Estimator::Lsq4);
        feed_alt(kg, 2, -160, 2500);
        CHECK(kg.lsq_fit().valid && !kg.lsq_rate_gate_open(),
              "noisy 2 s fit valid, rate gated (sigma %.0f)",
              kg.lsq_fit().sigma_ppm);
        // Fitted slack 3000 vs beam target 4000: drift +20 ppm
        // asked, trim slews +4 this second - phase actuates
        // while base holds at 0 and stays not-yet-estimated.
        const double trim_gated = kg.update(12.1, 4000, 16667, true, 2, 3000);
        CHECK(kg.base_ppm() == 0 && !kg.estimated(),
              "gated second holds base (%.1f)", kg.base_ppm());
        CHECK(kg.lsq_rate_gated_s() == 1, "gated second counted");
        CHECK(std::fabs(trim_gated - 4) < 0.01 && kg.drift_ppm() > 0,
              "phase drift actuates while rate gated (trim %.2f drift %.1f)",
              trim_gated, kg.drift_ppm());
        ClockLock kb2(0);
        kb2.set_estimator(ClockLock::Estimator::Lsq4);
        feed_alt(kb2, 2, -100, 0);
        CHECK(kb2.lsq_rate_gate_open(), "clean 2 s fit gate open");
        kb2.update(12.1, 4000, 16667, true, 2, 4000);
        const double w = display::LsqEstimator::rate_blend_weight(
            kb2.lsq_fit());
        CHECK(std::fabs(kb2.base_ppm() - w * -100) < 1,
              "early base blends capped (base %.1f w %.3f)",
              kb2.base_ppm(), w);
        CHECK(kb2.base_ppm() > -50, "blend under the cold cap");
        ClockLock ks(0);
        ks.set_estimator(ClockLock::Estimator::Lsq4);
        feed_alt(ks, 6, -160, 2000);
        CHECK(ks.lsq_fit().settled && ks.lsq_fit().sigma_ppm >= 100 &&
                  ks.lsq_rate_gate_open(),
              "settled noisy fit gate open (sigma %.0f)",
              ks.lsq_fit().sigma_ppm);
        ks.update(16.1, 4000, 16667, true, 2, 4000);
        const double ws = display::LsqEstimator::rate_blend_weight(
            ks.lsq_fit());
        CHECK(ws <= 0.3 && std::fabs(ks.base_ppm() - ws * -160) < 1,
              "settled noisy base blends capped/sigma-scaled "
              "(base %.1f w %.3f)", ks.base_ppm(), ws);
    }

    // Event-tag rate carry + settle metrics (run 43): a
    // degrade trip (event 2 -> 0) resets the fit but carries
    // the settled rate as a prior; the forming seconds drift
    // on the median at that base instead of holding trim with
    // zero drift, and the re-form is timed (evvalid/evsettle)
    // with settled duty counted since first settle.
    {
        using display::ClockLock;
        // One judged second of pairs at rate -160 ppm; delay
        // steps +9 ms on the whole-picture event. Ready clock
        // starts at 10 s so update() t aligns with ready/1e6.
        int k = 0;
        auto feed_second = [&](ClockLock& lock, int event,
                               bool qualified) {
            std::vector<std::pair<uint64_t, uint64_t>> pairs;
            for (int i = 0; i < 60; ++i, ++k) {
                const uint64_t cap =
                    uint64_t(1000000000.0 + k * 16667.0);
                const uint64_t ready = uint64_t(
                    10030000.0 + k * 16667.0 * (1 - 160e-6) +
                    (event == 0 ? 9000 : 0));
                pairs.push_back({cap, ready});
            }
            lock.feed_pictures(pairs, qualified, event);
            return 10.05 + k / 60.0;  // t just past batch end, s
        };
        ClockLock lock(0);
        lock.set_beam_race(true);  // beam target 4000
        lock.set_estimator(ClockLock::Estimator::Lsq4);
        double t = 0;
        for (int sec = 0; sec < 20; ++sec) {
            t = feed_second(lock, 2, true);
            lock.update(t, 4000, 16667, true, 2, 4000);
        }
        CHECK(lock.lsq_fit().settled, "settled before degrade");
        CHECK(std::fabs(lock.base_ppm() + 160) < 5,
              "base at camera rate (%.1f)", lock.base_ppm());
        CHECK(lock.lsq_settled_duty_pct() == 100 &&
                  lock.lsq_duty_judged_s() >= 1,
              "duty 100%% since first settle (%.0f%% %u/%u)",
              lock.lsq_settled_duty_pct(), lock.lsq_duty_settled_s(),
              lock.lsq_duty_judged_s());
        const unsigned judged_before = lock.lsq_judged_s();
        // Degrade trip: transition second unqualified, event 0.
        lock.set_beam_race(false);  // whole-picture target 7000
        t = feed_second(lock, 0, false);
        CHECK(lock.lsq_event_resets() == 1 &&
                  lock.lsq_event_carries() == 1,
              "event reset carried the rate (evreset %u evcarry %u)",
              lock.lsq_event_resets(), lock.lsq_event_carries());
        CHECK(lock.lsq_prior_valid() &&
                  std::fabs(lock.lsq_prior_ppm() + 160) < 5,
              "prior is the settled rate (%.1f)",
              lock.lsq_prior_ppm());
        CHECK(lock.lsq_fit().n == 0, "fit reset on event change");
        const double trim_before = lock.trim_ppm();
        lock.update(t, 9000, 16667, false, 0, -1);
        CHECK(lock.trim_ppm() == trim_before,
              "transition second still holds trim");
        // First qualified forming second: fit invalid (60
        // samples, ~1 s span), prior actuates base and drift
        // judges the median (9000 vs target 7000: drift < 0).
        t = feed_second(lock, 0, true);
        CHECK(!lock.lsq_fit().valid, "forming after degrade");
        const double trim_forming =
            lock.update(t, 9000, 16667, true, 0, -1);
        std::printf("carry forming: base %.1f drift %.1f trim %.1f->%.1f priors %u\n",
                    lock.base_ppm(), lock.drift_ppm(), trim_before,
                    trim_forming, lock.lsq_prior_s());
        CHECK(std::fabs(lock.base_ppm() + 160) < 5 && lock.estimated(),
              "forming base is the prior (%.1f)", lock.base_ppm());
        CHECK(lock.drift_ppm() < 0 && trim_forming < trim_before,
              "forming drift on median actuates (drift %.1f)",
              lock.drift_ppm());
        CHECK(lock.lsq_prior_s() == 1, "prior second counted");
        // Re-form: valid at the 2nd qualified feed, settled
        // at the 4th; evvalid/evsettle count judged seconds
        // from the transition feed (0) to those feeds.
        for (int sec = 0; sec < 3; ++sec) {
            t = feed_second(lock, 0, true);
            lock.update(t, 7000, 16667, true, 0, 7000);
        }
        CHECK(lock.lsq_fit().settled, "re-settled on whole event");
        CHECK(lock.lsq_last_ev_valid_s() == 2 &&
                  lock.lsq_last_ev_settle_s() == 4,
              "ev re-form timed (valid %d settle %d)",
              lock.lsq_last_ev_valid_s(), lock.lsq_last_ev_settle_s());
        CHECK(lock.lsq_judged_s() == judged_before + 5,
              "judged seconds counted per feed (%u)",
              lock.lsq_judged_s());
        CHECK(lock.lsq_settled_duty_pct() < 100 &&
                  lock.lsq_settled_duty_pct() > 0,
              "duty charges the re-form (%.0f%%)",
              lock.lsq_settled_duty_pct());
        // Restore (event 0 -> 2) carries again.
        lock.set_beam_race(true);
        t = feed_second(lock, 2, false);
        CHECK(lock.lsq_event_carries() == 2 &&
                  std::fabs(lock.lsq_prior_ppm() + 160) < 5,
              "restore carries too (evcarry %u prior %.1f)",
              lock.lsq_event_carries(), lock.lsq_prior_ppm());
        // Flap back before the fit re-forms: prior kept.
        t = feed_second(lock, 0, false);
        CHECK(lock.lsq_event_carries() == 3 &&
                  lock.lsq_prior_valid() &&
                  std::fabs(lock.lsq_prior_ppm() + 160) < 5,
              "flap keeps the prior (evcarry %u prior %.1f)",
              lock.lsq_event_carries(), lock.lsq_prior_ppm());
        // Config reset disarms the carry (scope pin).
        lock.lsq_config_reset();
        CHECK(!lock.lsq_prior_valid(),
              "config reset clears the prior");
        t = feed_second(lock, 0, true);
        const double trim_cfg = lock.update(t, 9000, 16667, true, 0, -1);
        CHECK(lock.drift_ppm() == 0,
              "post-config forming holds zero drift (%.1f)",
              lock.drift_ppm());
        (void)trim_cfg;
    }
    {
        // Cold lock, no rate to carry: event flip before any
        // valid fit arms nothing and forming holds as before.
        using display::ClockLock;
        ClockLock cold(0);
        cold.set_estimator(ClockLock::Estimator::Lsq4);
        int k = 0;
        auto feed_second = [&](int event, bool qualified) {
            std::vector<std::pair<uint64_t, uint64_t>> pairs;
            for (int i = 0; i < 60; ++i, ++k) {
                pairs.push_back(
                    {uint64_t(1000000000.0 + k * 16667.0),
                     uint64_t(10030000.0 +
                              k * 16667.0 * (1 - 160e-6))});
            }
            cold.feed_pictures(pairs, qualified, event);
            return 10.05 + k / 60.0;
        };
        double t = feed_second(2, true);   // forming, invalid
        t = feed_second(0, false);         // flip, nothing to carry
        CHECK(cold.lsq_event_resets() == 1 &&
                  cold.lsq_event_carries() == 0 &&
                  !cold.lsq_prior_valid(),
              "cold flip carries nothing (evcarry %u)",
              cold.lsq_event_carries());
        t = feed_second(0, true);
        const double trim = cold.update(t, 9000, 16667, true, 0, -1);
        CHECK(cold.drift_ppm() == 0 && trim == 0 && !cold.estimated(),
              "cold forming holds trim, zero drift");
        CHECK(cold.lsq_settled_duty_pct() == -1 &&
                  cold.lsq_last_ev_valid_s() == -1,
              "metrics empty before first settle/valid");
        // reset() clears session metrics and any prior.
        cold.reset();
        CHECK(cold.lsq_judged_s() == 0 &&
                  cold.lsq_settled_duty_pct() == -1,
              "reset clears settle metrics");
    }


    // SCHED (run 74): gain-scheduled acquisition over Standard
    // tracking. Golden traces first: Standard and Fast over the
    // run() plant must stay bit-identical to the pre-SCHED code
    // (captured at e030424), LSQ shadow computation included -
    // it is log-only and cannot move trim.
    {
        struct Golden { int s; double trim, base, drift; };
        const Golden kStd[] = {
            {29, 84.951423752226006, 198.84381432056003, 32.076915755365334},
            {59, 204.95142375222599, 237.99125420855535, 166.67000000000002},
            {89, 324.95142375222599, 272.62871942481161, 166.67000000000002},
            {119, 320.8088465565753, 277.38800483986608, 36.301001646127411},
            {149, 269.8088465565753, 254.08977019137581, 9.2369516489240784},
            {179, 258.79163537581167, 253.47870939699965, 3.6481377727599464},
            {209, 253.42786032604954, 251.54125450617508, 1.5312627244192119},
            {239, 251.252315917039, 248.1059630639725, -1.7675412612847141},
            {269, 252.88993351301181, 251.58682971396803, 1.4417439169039425},
            {299, 251.05464766940511, 253.28075249633147, 3.8165774481037809}};
        const Golden kFast[] = {
            {29, 234.62679920536283, 173.78968016012362, 66.506755518266431},
            {59, 266.6096339276487, 232.19116222923483, 39.36876343700969},
            {89, 256.300699123301, 246.78329788270034, 9.4718053912657343},
            {119, 249.12842782899244, 248.68411542717419, 0.4443124018182425},
            {149, 246.34617187435975, 248.51653813316912, -4.3684456548313753},
            {179, 255.52880319414351, 252.51578546708524, -2.3785399085309473},
            {209, 254.12361490989025, 251.43523620920007, -1.8057957192757021},
            {239, 238.948357614239, 248.06462302562679, -9.1162654113877934},
            {269, 254.59575439840492, 251.59589354298436, 2.9998608554205566},
            {299, 259.92717330374143, 253.47573661877223, 11.607739918779115}};
        // mode 0/1 golden; mode 0 with shadow fed (fitted slack
        // + pairs every second) must reproduce kStd exactly.
        for (int variant = 0; variant < 3; ++variant) {
            const Golden* g = variant == 1 ? kFast : kStd;
            const double P = 16667;
            std::mt19937 rng(1);
            std::normal_distribution<double> noise(0, 500);
            display::ClockLock lock(0);
            if (variant == 1) lock.set_settle_mode(1);
            double slack = 12000, trim = 0;
            int gi = 0, k = 0;
            for (int sec = 0; sec < 300; ++sec) {
                std::vector<double> xs;
                for (int i = 0; i < 60; ++i) {
                    slack += (trim - 250) / 60.0;
                    slack = std::fmod(slack + P, P);
                    xs.push_back(std::fmod(slack + noise(rng) + P, P));
                }
                std::nth_element(xs.begin(), xs.begin() + 30, xs.end());
                if (variant == 2) {
                    std::vector<std::pair<uint64_t, uint64_t>> pairs;
                    for (int i = 0; i < 60; ++i, ++k)
                        pairs.push_back({uint64_t(1000000000.0 + k * 16667.0),
                                         uint64_t(10030000.0 + k * 16667.0 * (1 - 160e-6))});
                    lock.feed_pictures(pairs, true, 0);
                    trim = lock.update(sec, xs[30], P, true, 0, xs[30] + 300);
                } else {
                    trim = lock.update(sec, xs[30], P);
                }
                if (gi < 10 && sec == g[gi].s) {
                    CHECK(trim == g[gi].trim && lock.base_ppm() == g[gi].base &&
                          lock.drift_ppm() == g[gi].drift,
                          "golden variant %d s %d bit-identical (trim %.17g base %.17g drift %.17g)",
                          variant, sec, trim, lock.base_ppm(), lock.drift_ppm());
                    ++gi;
                }
            }
            CHECK(gi == 10, "golden variant %d all checkpoints", variant);
            if (variant == 2)
                CHECK(lock.fitmed_ema_us() > 250 && lock.fitmed_ema_us() < 350,
                      "shadow fitmed EMA tracks fitted-median (%.0f)", lock.fitmed_ema_us());
        }
    }
    {
        using display::ClockLock;
        // Stored-value clamp: 3+ and negatives are Standard,
        // never Fast-by-!=0; 2 is SCHED.
        ClockLock kc(0);
        kc.set_settle_mode(3);
        CHECK(kc.settle_mode() == ClockLock::SettleMode::Standard, "stored 3 clamps to STANDARD");
        kc.set_settle_mode(-1);
        CHECK(kc.settle_mode() == ClockLock::SettleMode::Standard, "stored -1 clamps to STANDARD");
        kc.set_settle_mode(2);
        CHECK(kc.settle_mode() == ClockLock::SettleMode::Sched, "stored 2 is SCHED");
        kc.set_settle_mode(1);
        CHECK(kc.settle_mode() == ClockLock::SettleMode::Fast, "stored 1 is FAST");

        // Gain schedule + braking: fresh SCHED locks, beam
        // target 4000, drift at first second (drift_prev 0).
        auto first_drift = [](double slack) {
            ClockLock l(-160);
            l.set_beam_race(true);
            l.set_settle_mode(2);
            l.seed_saved_rate(-160);
            l.update(0, slack, 16667, true, 2);
            return l.drift_ppm();
        };
        CHECK(std::fabs(first_drift(3250) - 60) < 1,
              "gain floor 0.08 at err 750 (drift %.1f)", first_drift(3250));
        CHECK(std::fabs(first_drift(2500) - 203) < 3,
              "gain scheduled mid (drift %.1f)", first_drift(2500));
        CHECK(first_drift(1500) > 300 && first_drift(1500) <= 400,
              "room cap binds far, drift <= 400 (%.1f)", first_drift(1500));
        CHECK(first_drift(8000) < -300,
              "negative err, negative drift (%.1f)", first_drift(8000));
        // Braking: large positive drift, then err nearly gone -
        // predicted err flips sign and drift reverses before
        // the crossing.
        ClockLock lb(-160);
        lb.set_beam_race(true);
        lb.set_settle_mode(2);
        lb.seed_saved_rate(-160);
        lb.update(0, 0, 16667, true, 2);       // escape side, drift +313ish
        const double d1 = lb.drift_ppm();
        lb.update(1, 3900, 16667, true, 2);    // err +100, velocity high
        CHECK(d1 > 250 && lb.drift_ppm() < 0,
              "braking reverses drift before crossing (%.1f -> %.1f)", d1, lb.drift_ppm());
    }
    {
        using display::ClockLock;
        // Acquisition sim: beam target, saved prior, median
        // plant. SCHED settles to TRACK faster than Standard
        // reaches the band, overshoot bounded off the escape
        // side, step never past 40 ppm/s.
        auto sim = [](int mode, double err0, double jitter, unsigned seed,
                      int& settle, double& over, double& max_step,
                      ClockLock* out) {
            const double P = 16667, T = 4000, base = -160;
            std::mt19937 rng(seed);
            std::normal_distribution<double> noise(0, jitter);
            ClockLock lock(base);
            lock.set_beam_race(true);
            lock.set_settle_mode(mode);
            if (mode == 2) lock.seed_saved_rate(base);
            else lock.expect_rate(base);
            double slack = T - err0, trim = base, prev = trim;
            settle = -1; over = 0; max_step = 0;
            const int sign = err0 > 0 ? 1 : -1;
            int streak = 0;
            for (int sec = 0; sec < 400; ++sec) {
                std::vector<double> xs;
                for (int i = 0; i < 60; ++i) {
                    slack += (trim - base) / 60.0;
                    slack = std::fmod(slack + P, P);
                    xs.push_back(std::fmod(slack + noise(rng) + P, P));
                }
                std::nth_element(xs.begin(), xs.begin() + 30, xs.end());
                trim = lock.update(sec, xs[30], P, true, 2);
                max_step = std::max(max_step, std::fabs(trim - prev));
                prev = trim;
                const double err = T - slack;
                over = std::max(over, -sign * err);
                if (settle < 0) {
                    if (std::fabs(err) < 500 && std::fabs(trim - base) < 25) {
                        if (++streak >= 5) settle = sec - 4;
                    } else streak = 0;
                }
            }
            if (out) *out = lock;
            return lock;
        };
        for (double err0 : {-8000.0, -4000.0, -2000.0, 2000.0}) {
            int ss, sf, sc; double os, of, oc, ms, mf, mc;
            ClockLock done(0);
            sim(0, err0, 500, 7, ss, os, ms, nullptr);
            sim(1, err0, 500, 7, sf, of, mf, nullptr);
            sim(2, err0, 500, 7, sc, oc, mc, &done);
            std::printf("sched sim err0 %+.0f settle std %d fast %d sched %d (TRACK %d) over %.0f step %.1f\n",
                        err0, ss, sf, sc, done.last_acq_s(), oc, mc);
            CHECK(sc >= 0 && sc < ss, "sched settles faster than standard err0 %.0f (%d vs %d)", err0, sc, ss);
            CHECK(done.settle_track() && done.last_acq_s() > 0,
                  "sched reaches TRACK err0 %.0f (last-acq %d)", err0, done.last_acq_s());
            CHECK(oc < 750, "sched overshoot < 750 us err0 %.0f (%.0f)", err0, oc);
            CHECK(mc <= 40.0001, "sched step <= 40 ppm/s (%.2f)", mc);
        }
        // Escape side, no jitter: magnitude-from-raw-err
        // braking keeps overshoot near zero where the flat
        // +-refresh/2 command overshot ~1.2 ms.
        int sc; double oc, mc;
        ClockLock done(0);
        sim(2, 4000, 0, 3, sc, oc, mc, &done);
        std::printf("sched sim escape err0 +4000 settle %d over %.0f TRACK %d\n",
                    sc, oc, done.last_acq_s());
        CHECK(sc >= 0 && oc < 750, "escape-side overshoot bounded (settle %d over %.0f)", sc, oc);

        // TRACK bit-identical: copy a settled SCHED lock, flip
        // the copy to Standard, feed both the same plant -
        // traces must match exactly, second for second.
        ClockLock sched_lock(0);
        int s0; double o0, m0;
        sim(2, -4000, 500, 7, s0, o0, m0, &sched_lock);
        CHECK(sched_lock.settle_track(), "settled before TRACK identity check");
        ClockLock std_lock = sched_lock;
        std_lock.set_settle_mode(0);
        double slack_a = 4000, slack_b = 4000;
        double trim_a = sched_lock.trim_ppm(), trim_b = std_lock.trim_ppm();
        std::mt19937 rng_a(99), rng_b(99);
        std::normal_distribution<double> noise(0, 500);
        bool identical = true;
        for (int sec = 400; sec < 520; ++sec) {
            auto median = [&](double& slack, double trim, std::mt19937& rng) {
                std::vector<double> xs;
                for (int i = 0; i < 60; ++i) {
                    slack += (trim + 160) / 60.0;
                    slack = std::fmod(slack + 16667, 16667.0);
                    xs.push_back(std::fmod(slack + noise(rng) + 16667, 16667.0));
                }
                std::nth_element(xs.begin(), xs.begin() + 30, xs.end());
                return xs[30];
            };
            trim_a = sched_lock.update(sec, median(slack_a, trim_a, rng_a), 16667, true, 2);
            trim_b = std_lock.update(sec, median(slack_b, trim_b, rng_b), 16667, true, 2);
            if (trim_a != trim_b || sched_lock.base_ppm() != std_lock.base_ppm() ||
                sched_lock.drift_ppm() != std_lock.drift_ppm())
                identical = false;
        }
        CHECK(identical, "SCHED TRACK bit-identical to Standard from same state");
        CHECK(sched_lock.settle_track(), "still TRACK after identity run");
    }
    {
        using display::ClockLock;
        auto settled_sched = []() {
            ClockLock l(-160);
            l.set_beam_race(true);
            l.set_settle_mode(2);
            l.seed_saved_rate(-160);
            for (int sec = 0; sec < 30; ++sec) l.update(sec, 4000, 16667, true, 2);
            return l;
        };
        // Handoff guard: err in band but drift > 25 ppm stays
        // ACQUIRE (slack pinned 400 us off target).
        ClockLock lh(-160);
        lh.set_beam_race(true);
        lh.set_settle_mode(2);
        lh.seed_saved_rate(-160);
        for (int sec = 0; sec < 30; ++sec) lh.update(sec, 3600, 16667, true, 2);
        CHECK(!lh.settle_track() && std::fabs(lh.drift_ppm()) > 25,
              "in-band err with drift >25 stays ACQUIRE (drift %.1f)", lh.drift_ppm());
        for (int sec = 30; sec < 60; ++sec) lh.update(sec, 4000, 16667, true, 2);
        CHECK(lh.settle_track(), "settles once drift decays");

        // Re-entry hysteresis: one 3 ms jitter second no,
        // three sustained yes; event-tag flip alone no;
        // target step >1 ms yes, <=1 ms no.
        ClockLock l1 = settled_sched();
        CHECK(l1.settle_track(), "settled for hysteresis");
        l1.update(30, 7000, 16667, true, 2);
        l1.update(31, 4000, 16667, true, 2);
        CHECK(l1.settle_track() && l1.reacquire_count() == 0,
              "single jitter second does not re-enter");
        for (int sec = 32; sec < 35; ++sec) l1.update(sec, 7000, 16667, true, 2);
        CHECK(!l1.settle_track() && l1.reacquire_count() == 1,
              "3 sustained far seconds re-enter");
        ClockLock l2 = settled_sched();
        for (int sec = 30; sec < 40; ++sec) l2.update(sec, 4000, 16667, true, 0);
        CHECK(l2.settle_track() && l2.reacquire_count() == 0,
              "event-tag flip alone does not re-enter");
        ClockLock l3 = settled_sched();
        l3.note_target_step(1000);
        l3.update(30, 4000, 16667, true, 2);
        CHECK(l3.settle_track(), "1 ms target step does not re-enter");
        l3.note_target_step(2000);
        l3.update(31, 4000, 16667, true, 2);
        CHECK(!l3.settle_track() && l3.reacquire_count() == 1,
              "2 ms target step re-enters at once");
        // Flipping to SCHED mid-lock: in-band stays TRACK,
        // far enters ACQUIRE.
        ClockLock l4(-160);
        l4.set_beam_race(true);
        l4.expect_rate(-160);
        for (int sec = 0; sec < 10; ++sec) l4.update(sec, 4000, 16667, true, 2);
        l4.set_settle_mode(2);
        l4.update(10, 4000, 16667, true, 2);
        CHECK(l4.settle_track(), "flip to SCHED in-band is already tracking");
        ClockLock l5(-160);
        l5.set_beam_race(true);
        l5.expect_rate(-160);
        for (int sec = 0; sec < 10; ++sec) l5.update(sec, 8000, 16667, true, 2);
        l5.set_settle_mode(2);
        l5.update(10, 8000, 16667, true, 2);
        CHECK(!l5.settle_track(), "flip to SCHED far enters ACQUIRE");

        // Unqualified seconds hold timers and trim; escape
        // seconds never settle.
        ClockLock l6(-160);
        l6.set_beam_race(true);
        l6.set_settle_mode(2);
        l6.seed_saved_rate(-160);
        for (int sec = 0; sec < 5; ++sec) l6.update(sec, 8000, 16667, true, 2);
        const unsigned age = l6.acq_qualified_s();
        const double trim_before = l6.trim_ppm();
        for (int sec = 5; sec < 10; ++sec) l6.update(sec, 4000, 16667, false, 2);
        CHECK(l6.acq_qualified_s() == age && l6.trim_ppm() == trim_before,
              "unqualified seconds hold acq timer and trim");
        ClockLock l7(-160);
        l7.set_beam_race(true);
        l7.set_settle_mode(2);
        l7.seed_saved_rate(-160);
        for (int sec = 0; sec < 30; ++sec) l7.update(sec, 100, 16667, true, 2);
        CHECK(!l7.settle_track(), "escape seconds never settle");

        // Watchdog reset enters ACQUIRE; run 78 reseeds
        // base/prior from the LSQ shadow rate, not
        // clamp(trim) (that reseeded the trap flown).
        // (The clamp watchdog cannot fire here: SCHED's
        // precision base walks off the clamp instead of
        // pinning - the off-target watchdog is the one that
        // still guards a diverged SCHED lock.)
        ClockLock l8(0);
        l8.set_settle_mode(2);
        l8.expect_rate(0);
        for (int sec = 0; sec < 60 && !l8.diverged(); ++sec)
            l8.update(sec, 12748, 16667, true, 0);
        CHECK(l8.diverged() >= 1 && !l8.settle_track() &&
              l8.prior_ppm() == 0 && l8.prior_sigma_ppm() == 150,
              "watchdog enters ACQUIRE, prior from LSQ shadow (prior %.1f)",
              l8.prior_ppm());

        // Copy/assign carry settle state, prior, metrics, shadow.
        ClockLock l9 = settled_sched();
        l9.note_target_step(3000);
        l9.update(30, 4000, 16667, true, 2);
        ClockLock copy = l9;
        ClockLock assigned(0);
        assigned = l9;
        CHECK(copy.settle_state() == l9.settle_state() &&
              copy.prior_ppm() == l9.prior_ppm() &&
              copy.reacquire_count() == l9.reacquire_count() &&
              copy.lsq_shadow_base_ppm() == l9.lsq_shadow_base_ppm() &&
              assigned.settle_state() == l9.settle_state() &&
              assigned.last_acq_s() == l9.last_acq_s(),
              "copy/assign carry SCHED state");
    }
    {
        using display::ClockLock;
        // Prior holds base against noisy early fits: per-second
        // median noise 600 us, slack at target, saved prior
        // -160 - base within 15 ppm of prior at 10 s.
        ClockLock lp(-160);
        lp.set_beam_race(true);
        lp.set_settle_mode(2);
        lp.seed_saved_rate(-160);
        std::mt19937 rng(5);
        std::normal_distribution<double> med_noise(0, 600);
        for (int sec = 0; sec < 10; ++sec)
            lp.update(sec, 4000 + med_noise(rng), 16667, true, 2);
        CHECK(std::fabs(lp.base_ppm() + 160) < 15,
              "prior holds base at 10 s under median noise (base %.1f)", lp.base_ppm());
        // Stale prior releases: saved 0, camera -160, tight
        // fit - release counted, base converges.
        ClockLock ls(0);
        ls.set_beam_race(true);
        ls.set_settle_mode(2);
        ls.seed_saved_rate(0);
        double slack = 8000, trim = 0;
        for (int sec = 0; sec < 90; ++sec) {
            slack = std::fmod(slack + (trim + 160) + 16667, 16667.0);
            trim = ls.update(sec, slack, 16667, true, 2);
        }
        CHECK(ls.prior_released() && ls.prior_released_count() >= 1,
              "stale prior released");
        CHECK(std::fabs(ls.base_ppm() + 160) < 20,
              "base converges after release (%.1f)", ls.base_ppm());
        // Run 80 baseline: no saved rate -> -210/60 prior,
        // trim/base seeded there, NOT estimated, shadow
        // untrusted (baseline is logged centre, not a
        // measurement of this boot).
        ClockLock lb0(0);
        lb0.set_beam_race(true);
        lb0.set_settle_mode(2);
        lb0.seed_baseline_rate();
        CHECK(lb0.trim_ppm() == -210 && lb0.base_ppm() == -210 &&
              lb0.prior_ppm() == -210 && lb0.prior_sigma_ppm() == 60 &&
              !lb0.estimated() && !lb0.settle_track(),
              "baseline seed -210/60 unestimated (trim %.1f base %.1f sigma %.0f)",
              lb0.trim_ppm(), lb0.base_ppm(), lb0.prior_sigma_ppm());
        // Cold prior converges faster than today's blend.
        auto cold_time = [](int mode) {
            ClockLock l(0);
            l.set_beam_race(true);
            l.set_settle_mode(mode);
            double sl = 8000, tr = 0;
            for (int sec = 0; sec < 300; ++sec) {
                sl = std::fmod(sl + (tr + 160) + 16667, 16667.0);
                tr = l.update(sec, sl, 16667, true, 2);
                if (l.estimated() && std::fabs(l.base_ppm() + 160) < 20)
                    return sec;
            }
            return 300;
        };
        const int cold_sched = cold_time(2), cold_std = cold_time(0);
        std::printf("cold base within 20 ppm: sched %d s standard %d s\n",
                    cold_sched, cold_std);
        CHECK(cold_sched * 2 < cold_std,
              "cold SCHED base >=2x faster (%d vs %d)", cold_sched, cold_std);
        // Rearm preserves base: gap >3 s under SCHED keeps
        // estimated base as prior; Standard disowns as today.
        ClockLock lg(-160);
        lg.set_beam_race(true);
        lg.set_settle_mode(2);
        lg.seed_saved_rate(-160);
        for (int sec = 0; sec < 30; ++sec) lg.update(sec, 4000, 16667, true, 2);
        lg.update(40, 8000, 16667, true, 2);  // 11 s gap
        CHECK(lg.estimated() && std::fabs(lg.base_ppm() + 160) < 5 &&
              std::fabs(lg.prior_ppm() + 160) < 5 && !lg.settle_track(),
              "gap rearm preserves base as prior, re-acquires (base %.1f)", lg.base_ppm());
    }


    {
        using display::ClockLock;
        // Run 78 trap: near-uniform slack distribution, median
        // pinned near refresh/2 insensitive to trim (flown:
        // slack ~8.5 ms vs 6 target, base -300 clamp, drift
        // -300, trim -600, ACQUIRE 119 s, clamp watchdog
        // diverged, reset reseeded the trap). The median fit
        // reads phantom base ~= trim; prior seeded at the
        // clamp must not be tight, censored fit must not
        // confirm it, want must stay bounded, and the
        // anti-trap timeout must break the loop without a
        // divergence reset.
        ClockLock lp(0);
        lp.set_settle_mode(2);
        lp.seed_saved_rate(-298);
        CHECK(lp.prior_sigma_ppm() >= 150,
              "prior at clamp is loose, not tight (sigma %.0f)",
              lp.prior_sigma_ppm());
        ClockLock lt(-160);
        lt.set_beam_race(true);          // beam target 4000
        lt.set_settle_mode(2);
        lt.seed_saved_rate(-160);
        // LSQ shadow evidence: timestamps at true rate -160.
        std::mt19937 rng(5);
        std::normal_distribution<double> noise(0, 400);
        double min_trim = 0;
        for (int sec = 0; sec < 300; ++sec) {
            std::vector<std::pair<uint64_t, uint64_t>> pairs;
            for (int i = 0; i < 60; ++i) {
                const uint64_t k = uint64_t(sec * 60 + i);
                pairs.push_back({1000000000ULL + k * 16667ULL,
                                 10030000ULL + uint64_t(k * 16667.0 * (1 - 160e-6))});
            }
            lt.feed_pictures(pairs, true, 2);
            // Median pinned at 6500 (err -2500) whatever trim does.
            const double trim = lt.update(sec, 6500 + noise(rng), 16667,
                                          true, 2, 6500);
            min_trim = std::min(min_trim, trim);
        }
        std::printf("trap sim: min trim %.1f base %.1f traps %u diverged %u track %d\n",
                    min_trim, lt.base_ppm(), lt.acq_trap_count(),
                    lt.diverged(), int(lt.settle_track()));
        CHECK(min_trim > -550,
              "trap: trim bounded, never -600 (min %.1f)", min_trim);
        CHECK(lt.acq_trap_count() >= 1,
              "trap: anti-trap fired (count %u)", lt.acq_trap_count());
        CHECK(lt.diverged() == 0,
              "trap: no clamp-watchdog divergence (count %u)",
              lt.diverged());
        CHECK(lt.settle_track(),
              "trap: acquisition eventually gives up to TRACK");
    }

    {
        // Run 79 poison guards: clamp saved rate not save-trusted,
        // shadow not seeded from it; sane rate is.
        using display::ClockLock;
        ClockLock kp(0); kp.set_settle_mode(2); kp.seed_saved_rate(-298);
        CHECK(!kp.rate_trusted_for_save(), "clamp saved rate not trusted for save");
        ClockLock ks(0); ks.set_settle_mode(2); ks.seed_saved_rate(-160);
        CHECK(ks.rate_trusted_for_save(), "sane saved rate trusted for save");
    }

    if (failures) std::printf("%d failure(s)\n", failures);
    else std::printf("clock_lock: all checks passed\n");
    return failures ? 1 : 0;
}
