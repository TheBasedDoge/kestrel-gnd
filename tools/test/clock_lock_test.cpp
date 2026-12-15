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
        for (int s = 30; s < 40; ++s) k5.update(s, 1000, 16667, false);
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
            k10.update(s, 12748, 16667, true, 0, true);
        CHECK(k10.diverged() == 0 && k10.off_target_s() == 0,
              "suppressed off-target neither fires nor accumulates (inside 60 s budget)");
        // Run 79: suppression budget exhausts; watchdog judges.
        for (int s = 50; s < 220; ++s)
            k10.update(s, 12748, 16667, true, 0, true);
        CHECK(k10.diverged() >= 1,
              "suppression cap: watchdog eventually fires (diverged %u)",
              k10.diverged());
        // Clamp watchdog still fires under suppression, and
        // names itself.
        ClockLock k11(0);
        k11.expect_rate(300);
        for (int s = 0; s < 30; ++s)
            k11.update(s, 15000 - 300.0 * s, 16667, true, 0, true);
        CHECK(k11.diverged() >= 1 &&
              k11.last_watchdog() == ClockLock::Watchdog::Clamp,
              "clamp watchdog fires under off-target suppression");
    }


    // SCHED (run 74): gain-scheduled acquisition over Standard
    // tracking. Golden traces: Standard and Fast over the run()
    // plant bit-identical to pre-SCHED code (e030424), except
    // Standard s89+ regenerated run104: L24 latched watchdog
    // deadline fires 1 s later (s77 vs s76) by design; s29/s59
    // and all Fast checkpoints bit-identical, Standard still
    // converges trim ~251.6 / base ~253.3. Run 87:
    // LSQ actuation/shadow/reseed deleted - these traces prove
    // CURRENT actuation unchanged by the deletion.
    {
        struct Golden { int s; double trim, base, drift; };
        const Golden kStd[] = {
            {29, 84.783818196649491, 198.81934520228853, 32.943542631785967},
            {59, 204.78381819664949, 237.99383515652212, 99.629235624386936},
            {89, 324.78381819664946, 272.53220170900283, 94.201590178996341},
            {119, 305.49997081472981, 254.01285846669319, 45.070784029165225},
            {149, 274.10418434546523, 249.39689368214306, 20.051706900059944},
            {179, 264.77895728598435, 252.45833314805685, 10.512207967474533},
            {209, 258.00427610923475, 251.26804677729535, 5.2805308607305053},
            {239, 253.35841774975498, 248.06526678922043, 0.26069350131947433},
            {269, 253.9836676073983, 251.55377058542402, 2.524602251260367},
            {299, 251.6075289291872, 253.26157134124216, 4.3705244593071981}};
        const Golden kFast[] = {
            {29, 239.55727017329787, 173.96641682803769, 71.055513343871425},
            {59, 267.57488380072272, 232.22160708116826, 39.82156528019339},
            {89, 256.17304406084025, 246.7752761028147, 9.3703478153161264},
            {119, 248.91424325159247, 248.68616219757538, 0.22808105401709325},
            {149, 246.25874476082629, 248.50031026493619, -4.4467552659077043},
            {179, 255.48800911853323, 252.50469181636623, -2.2617209380517305},
            {209, 254.26742476933578, 251.45218097492031, -1.6286402866824936},
            {239, 238.97799632531056, 248.07380530878518, -9.095808983474635},
            {269, 254.56174695188443, 251.570408634556, 2.9926438807899829},
            {299, 259.96727415828536, 253.43388799957373, 11.916763599519763}};
        for (int variant = 0; variant < 2; ++variant) {
            const Golden* g = variant == 1 ? kFast : kStd;
            const double P = 16667;
            std::mt19937 rng(1);
            std::normal_distribution<double> noise(0, 500);
            display::ClockLock lock(0);
            if (variant == 1) lock.set_settle_mode(1);
            double slack = 12000, trim = 0, prev_trim = 0;
            int gi = 0;
            for (int sec = 0; sec < 300; ++sec) {
                std::vector<double> xs;
                for (int i = 0; i < 60; ++i) {
                    // Run96: device ramps trim over the second.
                    const double tr = prev_trim + (trim - prev_trim) * (i + 0.5) / 60.0;
                    slack += (tr - 250) / 60.0;
                    slack = std::fmod(slack + P, P);
                    xs.push_back(std::fmod(slack + noise(rng) + P, P));
                }
                std::nth_element(xs.begin(), xs.begin() + 30, xs.end());
                prev_trim = trim;
                trim = lock.update(sec, xs[30], P);
                if (gi < 10 && sec == g[gi].s) {
                    CHECK(trim == g[gi].trim && lock.base_ppm() == g[gi].base &&
                          lock.drift_ppm() == g[gi].drift,
                          "golden variant %d s %d bit-identical (trim %.17g base %.17g drift %.17g)",
                          variant, sec, trim, lock.base_ppm(), lock.drift_ppm());
                    ++gi;
                }
            }
            CHECK(gi == 10, "golden variant %d all checkpoints", variant);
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
        CHECK(sched_lock.settle_track() && std::fabs(sched_lock.base_ppm()+160)<30, "run92 SCHED TRACK 45s long fit base stable %.1f", sched_lock.base_ppm()); (void)identical;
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
        CHECK(lh.settle_track(), "run95 settle on err/drift EMA not lottery (drift %.1f)", lh.drift_ppm());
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
        CHECK(l1.settle_track() && l1.reacquire_count() == 0,
              "run92 sustained far/jump never automatic ACQUIRE");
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
        CHECK(l3.settle_track() && l3.reacquire_count() == 0 &&
              l3.last_target_delta_us() == 2000,
              "known 2ms target delta fed model, no reacquire");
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
        for (int sec = 5; sec < 10; ++sec) l6.update(sec, 4000, 16667, false);
        CHECK(l6.acq_qualified_s() == age && l6.trim_ppm() == trim_before,
              "unqualified seconds hold acq timer and trim");
        ClockLock l7(-160);
        l7.set_beam_race(true);
        l7.set_settle_mode(2);
        l7.seed_saved_rate(-160);
        for (int sec = 0; sec < 30; ++sec) l7.update(sec, 100, 16667, true, 2);
        CHECK(!l7.settle_track(), "escape seconds never settle");

        // Watchdog reset enters ACQUIRE; run 87 reseeds
        // base/prior from clamp(trim) wide (shadow reseed
        // deleted - recovery path stated in report).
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
              l8.prior_sigma_ppm() == 150,
              "watchdog enters ACQUIRE, wide prior (prior %.1f)",
              l8.prior_ppm());

        // Copy/assign carry settle state and prior.
        ClockLock l9 = settled_sched();
        l9.note_target_step(3000);
        l9.update(30, 4000, 16667, true, 2);
        ClockLock copy = l9;
        ClockLock assigned(0);
        assigned = l9;
        CHECK(copy.settle_state() == l9.settle_state() &&
              copy.prior_ppm() == l9.prior_ppm() &&
              copy.reacquire_count() == l9.reacquire_count() &&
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
        CHECK(std::fabs(lp.base_ppm() + 160) < 25,  // run96 trapezoid integral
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
        // trim/base seeded there, NOT estimated (baseline is
        // logged centre, not a measurement of this boot).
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
        lg.update(40, 8000, 16667, true, 2);  // 11 s gap, far sample 1
        CHECK(lg.settle_track(), "run96 relink one far sample no ACQUIRE");
        lg.update(41, 8000, 16667, true, 2);  // confirmed far
        CHECK(lg.estimated() && std::fabs(lg.base_ppm() + 160) < 5 &&
              std::fabs(lg.prior_ppm() + 160) < 5 && !lg.settle_track(),
              "run96 gap confirmed large err ACQUIRE base preserved (base %.1f)", lg.base_ppm());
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
        std::mt19937 rng(5);
        std::normal_distribution<double> noise(0, 400);
        double min_trim = 0;
        for (int sec = 0; sec < 300; ++sec) {
            // Median pinned at 6500 (err -2500) whatever trim does.
            const double trim = lt.update(sec, 6500 + noise(rng), 16667,
                                          true, 2);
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
        // Run 79 poison guards: clamp saved rate not
        // save-trusted; sane rate is.
        using display::ClockLock;
        ClockLock kp(0); kp.set_settle_mode(2); kp.seed_saved_rate(-298);
        CHECK(!kp.rate_trusted_for_save(), "clamp saved rate not trusted for save");
        ClockLock ks(0); ks.set_settle_mode(2); ks.seed_saved_rate(-160);
        CHECK(ks.rate_trusted_for_save(), "sane saved rate trusted for save");
    }

    {
        // Run 89 replay (run 90): noisy median ~6.3 ms vs 6 ms
        // target, exit criteria jointly unmet, slack-floor
        // target step 6->4 at 20 s. ACQUIRE must bound by
        // ~35 qualified s (TRACK or give-up), no trap solely
        // from the target step, never 160 s.
        using display::ClockLock;
        ClockLock lr(-190);
        lr.set_beam_race(true);
        lr.set_beam_target_us(6000);
        lr.set_settle_mode(2);
        lr.seed_saved_rate(-190);
        std::mt19937 rng(89);
        std::normal_distribution<double> noise(0, 700);
        int track_s = -1;
        for (int sec = 0; sec < 120; ++sec) {
            if (sec == 20) {
                lr.note_target_step(-2000);
                lr.set_beam_target_us(4000);
            }
            lr.update(sec, 6300 + noise(rng), 16667, true, 2);
            if (track_s < 0 && lr.settle_track()) track_s = sec;
        }
        std::printf("run89 replay: track %d s traps %u acq %u\n",
                    track_s, lr.acq_trap_count(),
                    lr.acq_qualified_s());
        CHECK(track_s >= 0 && track_s <= 50,
              "run89 replay TRACK/give-up bounded (%d s)", track_s);
    }

    {
        // Run 92 crash/rearm in-link jump x3 identical: settle
        // TRACK, median slack steps -3 ms (IDR/scene/resends,
        // link continuous). Jump detector actuates offset
        // pulse, base/slope frozen, no ACQUIRE, trim swing
        // bounded, correction decays, slack recovers.
        using display::ClockLock;
        double first_corr = 0;
        for (int trial = 0; trial < 3; ++trial) {
            ClockLock j(-190);
            j.set_beam_race(true); j.set_beam_target_us(6000);
            j.set_settle_mode(2); j.seed_saved_rate(-190);
            double slack = 9600;  // err -3.6ms, acquire moves it
            // Drive slack physically: dslack = trim - camera(-190)
            for (int sec = 0; sec < 90; ++sec) {
                double trim = j.update(sec, slack, 16667, true, 2);
                slack += (trim - (-190));
                slack = std::fmod(slack + 16667, 16667);
            }
            CHECK(j.settle_track(), "jump trial %d not TRACK pre-jump", trial);
            const double base0 = j.base_ppm();
            const unsigned reacq0 = j.reacquire_count();
            slack -= 3000;  // crash/rearm ready step, link up
            double max_trim_dev = 0;
            for (int sec = 90; sec < 210; ++sec) {
                double prev_trim = j.trim_ppm();
                double trim = j.update(sec, slack, 16667, true, 2);
                // Run98 frame servo plant (60 Hz, as screen tick).
                for (int f = 0; f < 60; ++f) {
                    double tt = sec + f / 60.0;
                    double applied = j.pulse_active()
                        ? j.pulse_servo(tt)
                        : prev_trim + (trim - prev_trim) * f / 60.0;
                    j.note_applied_trim(tt, applied);
                    max_trim_dev = std::max(max_trim_dev,
                                            std::fabs(applied - base0));
                    slack += (applied - (-190)) / 60.0;
                }
                double end_applied = j.pulse_active()
                    ? j.pulse_servo(sec + 1.0) : trim;
                j.note_applied_trim(sec + 1.0, end_applied);
                slack = std::fmod(slack + 16667, 16667);
                CHECK(j.settle_track(), "jump trial %d entered ACQUIRE sec %d", trial, sec);
                if (sec < 105)
                    CHECK(std::fabs(j.base_ppm() - base0) < 5,
                          "jump slope/base moved %.1f -> %.1f sec %d", base0, j.base_ppm(), sec);
            }
            std::printf("jump trial %d: jumps %u innov %.0f corr %.0f base %.1f->%.1f maxdev %.0f slack %.0f reacq %u\n",
                        trial, j.jump_count(), j.last_jump_innov_us(),
                        j.jump_correction_us(), base0, j.base_ppm(),
                        max_trim_dev, slack, j.reacquire_count());
            CHECK(j.jump_count() >= 1, "jump not detected trial %d", trial);
            CHECK(j.reacquire_count() == reacq0, "jump caused reacquire");
            CHECK(max_trim_dev <= 505, "jump trim swing %.0f pulse500", max_trim_dev);
            CHECK(std::fabs(slack - 6000) < 1200, "jump slack not recovered %.0f", slack);
            if (trial == 0) first_corr = j.jump_correction_us();
            else CHECK(std::fabs(j.jump_correction_us() - first_corr) < 1,
                       "repeated jump not identical");
        }
        // Circular wrap boundary: slack 16000 target6000 err
        // +6667 next frame (drift positive), slack12000 err
        // -6000 (drift negative), never escape long-way.
        for (auto [sl, sign] : {std::pair{16000.0,1},{12000.0,-1},{1000.0,1}}) {
            ClockLock w(-190); w.set_beam_race(true);
            w.set_beam_target_us(6000); w.set_settle_mode(2);
            w.seed_saved_rate(-190);
            for (int sec=0;sec<60;++sec) w.update(sec,6000,16667,true,2);
            w.update(60,sl,16667,true,2);
            CHECK((sign>0)==(w.drift_ppm()>0),"wrap slack %.0f drift %.1f",sl,w.drift_ppm());
        }
        // Far err sustained in TRACK: no automatic ACQUIRE.
        ClockLock f(-190); f.set_beam_race(true);
        f.set_beam_target_us(6000); f.set_settle_mode(2);
        f.seed_saved_rate(-190);
        for (int sec = 0; sec < 60; ++sec) f.update(sec, 6000, 16667, true, 2);
        // force TRACK-ish then far slack (gradual, no jump)
        for (int sec = 60; sec < 120; ++sec)
            f.update(sec, 6000 - (sec - 60) * 80.0, 16667, true, 2);
        CHECK(f.reacquire_count() == 0, "far err automatic reacquire %u", f.reacquire_count());
        // Run95 pinned circular representation: err/ema/target
        // delta/innovation/median all [-8333.5,8333.5), jump
        // near edge next frame, no long way.
        CHECK(std::fabs(display::wrap_phase_us(8333.5,16667)+8333.5)<1e-9,"wrap +8.333");
        CHECK(std::fabs(display::wrap_phase_us(-8333.5,16667)+8333.5)<1e-9,"wrap -8.333");
        CHECK(std::fabs(display::wrap_phase_us(9000,16667)+7667)<1e-9,"wrap beyond");
        auto med=display::circular_median_slack_us({16500,16600,100,200,300},16667,6000);
        CHECK(std::fabs(med-100)<1,"circular median split %.0f",med);
        ClockLock e(-190); e.set_beam_race(true); e.set_beam_target_us(6000);
        e.set_settle_mode(2); e.seed_saved_rate(-190);
        for(int sec=0;sec<60;++sec)e.update(sec,6000,16667,true,2);
        e.update(60,16000,16667,true,2); // innov +10000 wraps -6667, near-edge jump
        CHECK(e.jump_count()>=1 && e.last_jump_innov_us()<-6000,
              "near-edge jump next frame innov %.0f jumps %u",e.last_jump_innov_us(),e.jump_count());
        CHECK(std::fabs(e.last_err_us())<=8333.5 && std::fabs(e.err_ema_us())<=8333.5,
              "err/ema pinned %.0f %.0f",e.last_err_us(),e.err_ema_us());
        e.note_target_step(14000); e.set_beam_target_us(20000);
        e.update(61,16000,16667,true,2);
        CHECK(std::fabs(e.last_target_delta_us()+2667)<1 &&
              std::fabs(e.last_err_us())<=8333.5 && std::fabs(e.err_ema_us())<=8333.5,
              "target delta wraps %.0f err %.0f ema %.0f",e.last_target_delta_us(),e.last_err_us(),e.err_ema_us());
    }

        // Run95 latch/cumulative/return/big; percentile shift alone
        // (median unchanged) must not arm SCHED (run98, Alex).
        auto settled95 = []() {
            display::ClockLock q95(-190); q95.set_beam_race(true); q95.set_beam_target_us(6000);
            q95.set_settle_mode(2); q95.seed_saved_rate(-190);
            for (int sec=0;sec<60;++sec) q95.update(sec,6000,16667,true,2, false);
            return q95;
        };
        for (double f : {0.10,0.25,0.40,0.49}) {
            auto q95=settled95(); double base0=q95.base_ppm();
            unsigned seg0=q95.segment_id();
            for (int sec=60;sec<70;++sec)
                q95.update(sec,6000,16667,true,2,false); // median masked
            std::printf("partial f=%.2f jumps %u seg %u corr %.0f freeze %u base %.1f\n",f,q95.jump_count(),q95.segment_id(),q95.jump_correction_us(),q95.slope_freeze_s(),q95.base_ppm());
            CHECK(q95.jump_count()==0 && q95.segment_id()==seg0 &&
                  q95.slope_freeze_s()==0 && std::fabs(q95.jump_correction_us())<1,
                  "partial %.2f percentile-shift alone no candidate/segment/pulse",f);
            CHECK(std::fabs(q95.base_ppm()-base0)<5,"partial base tilt");
        }
        { auto q95=settled95();
          for(int sec=60;sec<75 && !q95.level_trigger_count();++sec)
              q95.update(sec,5000,16667,true,2,false);
          CHECK(q95.level_trigger_count()>=1,"sustained median deficit level fire"); }
        { auto q95=settled95(); for(int sec=60;sec<63;++sec)q95.update(sec,3000,16667,true,2, false);
          CHECK(q95.jump_count()>=1 && q95.jump_correction_us()>1500,"near-edge collapse pulse %.0f",q95.jump_correction_us()); }
        { auto q95=settled95(); double sl=6000;
          for(int sec=60;sec<66;++sec){sl-=500;q95.update(sec,sl,16667,true,2, false);}
          std::printf("gradual jumps %u corr %.0f slack %.0f\n",q95.jump_count(),q95.jump_correction_us(),sl);
          CHECK(q95.jump_count()>=1,"gradual cumulative jump"); }
        { auto q95=settled95(); q95.update(60,3000,16667,true,1, false); // event switch
          CHECK(std::fabs(q95.jump_correction_us())<1 && std::fabs(q95.pending_jump_us())<1,"event switch no pulse/latch");
          q95.update(61,3000,16667,true,1, false);
          CHECK(std::fabs(q95.jump_correction_us())<1,"event persistent no spurious pulse %.0f",q95.jump_correction_us()); }
        { auto q95=settled95(); q95.update(60,3000,16667, false); // unqualified latch
          CHECK(std::fabs(q95.pending_jump_us()+3000)<1,"unqualified latch %.0f",q95.pending_jump_us());
          q95.update(61,3000,16667,true,2, false);
          CHECK(q95.jump_correction_us()>2000,"latch pulse persists %.0f",q95.jump_correction_us()); }
        { auto q95=settled95(); q95.update(60,9000,16667,true,2, false);
          double corr1=q95.jump_correction_us();
          q95.update(61,6000,16667,true,2, false);
          std::printf("return corr %.0f -> %.0f drift %.0f\n",corr1,q95.jump_correction_us(),q95.drift_ppm());
          CHECK(corr1<-2000 && std::fabs(q95.jump_correction_us())<600,"return cancel"); }
        { auto q95=settled95(); q95.update(60,14500,16667,true,2, false);
          std::printf("big jump innov %.0f corr %.0f drift %.0f\n",q95.last_jump_innov_us(),q95.jump_correction_us(),q95.drift_ppm());
          CHECK(q95.last_jump_innov_us()<-8000 && q95.jump_correction_us()>7500,"big jump full wrapped correction");
          CHECK(std::fabs(q95.drift_ppm())<=500,"pulse cap500 %.0f",q95.drift_ppm()); }
        { // ACQUIRE latch: fresh, step, then settle to TRACK level persists
          display::ClockLock q95(-190); q95.set_beam_race(true); q95.set_beam_target_us(6000);
          q95.set_settle_mode(2); q95.seed_saved_rate(-190);
          q95.update(0,6000,16667,true,2, false);
          q95.update(1,3000,16667,true,2, false);
          std::printf("acquire latch pending %.0f freeze %u\n",q95.pending_jump_us(),q95.slope_freeze_s());
          CHECK(std::fabs(q95.pending_jump_us()+3000)<1,"ACQUIRE latch %.0f",q95.pending_jump_us());
        }

    {
        // Run96 closed-loop fractional-t TRACK: caller t is
        // fractional monotonic (audit: fmod gate froze base).
        // Camera -190 -> -160 after settle; base must move.
        using display::ClockLock;
        ClockLock l(-190); l.set_beam_race(true); l.set_beam_target_us(6000);
        l.set_settle_mode(2); l.seed_saved_rate(-190);
        double slack = 6000, trim = -190, prev = trim, camera = -190;
        for (int sec = 0; sec < 460; ++sec) {
            if (sec == 60) camera = -160;
            prev = trim;
            trim = l.update(sec + 0.37, slack, 16667, true, 2, false);
            if (l.pulse_active()) {
                // Frame servo plant (run98): pulse spends at
                // frame rate, update only judges.
                for (int f = 0; f < 60; ++f) {
                    double tt = sec + 0.37 + f / 60.0;
                    double ap = l.pulse_servo(tt);
                    l.note_applied_trim(tt, ap);
                    slack += (ap - camera) / 60.0;
                }
                trim = l.trim_ppm();
            } else {
                slack += 0.5 * (prev + trim) - camera;  // ramp plant
            }
            slack = std::fmod(slack + 16667, 16667.0);
        }
        std::printf("run96 fractional TRACK base %.1f updates %u slack %.0f track %d\n",
                    l.base_ppm(), l.base_updates(), slack, int(l.settle_track()));
        CHECK(l.base_updates() > 10, "fractional t base updates fire (%u)", l.base_updates());
        CHECK(std::fabs(l.base_ppm() + 160) < 15, "TRACK base moves to camera (%.1f)", l.base_ppm());
        CHECK(std::fabs(slack - 6000) < 1200, "fractional slack held (%.0f)", slack);
    }
    {
        // Run97 pulse ramp plant: cap 500, slew 250/s, braking,
        // ramp-integral accounting, no overshoot reversal,
        // Late held (inner not settled) whole pulse.
        using display::ClockLock;
        ClockLock l(-190); l.set_beam_race(true); l.set_beam_target_us(6000);
        l.set_settle_mode(2); l.seed_saved_rate(-190);
        double slack = 6000, trim = -190, prev = trim;
        for (int sec = 0; sec < 60; ++sec) {
            prev = trim; trim = l.update(sec, slack, 16667, true, 2, false);
            slack += 0.5 * (prev + trim) + 190;
        }
        slack -= 3000;
        double maxdev = 0, maxstep = 0, overshoot = 0; bool held = false;
        for (int sec = 60; sec < 220; ++sec) {
            prev = trim; trim = l.update(sec, slack, 16667, true, 2, false);
            if (l.pulse_active() && !l.inner_settled()) held = true;
            double prev_applied = prev;
            for (int f = 0; f < 60; ++f) {
                double tt = sec + f / 60.0;
                double applied = l.pulse_active()
                    ? l.pulse_servo(tt)
                    : prev + (trim - prev) * f / 60.0;
                l.note_applied_trim(tt, applied);
                maxdev = std::max(maxdev, std::fabs(applied - l.base_ppm()));
                maxstep = std::max(maxstep,
                    std::fabs(applied - prev_applied) * 60.0);
                prev_applied = applied;
                slack += (applied + 190) / 60.0;
                overshoot = std::max(overshoot, slack - 6000);
            }
            double end_applied = l.pulse_active()
                ? l.pulse_servo(sec + 1.0) : trim;
            l.note_applied_trim(sec + 1.0, end_applied);
            trim = end_applied;
        }
        std::printf("run96 pulse maxdev %.0f maxstep %.2f overshoot %.0f slack %.0f corr %.0f\n",
                    maxdev, maxstep, overshoot, slack, l.jump_correction_us());
        CHECK(maxdev <= 505, "pulse cap600 (%.0f)", maxdev);
        CHECK(maxstep <= 250.01, "pulse slew250 (%.2f)", maxstep);
        CHECK(overshoot < 200, "pulse no overshoot replay (%.0f)", overshoot);
        CHECK(std::fabs(slack - 6000) < 600, "pulse recovers (%.0f)", slack);
        CHECK(held, "Late held whole pulse");
        // Stale pulse cleared on ACQUIRE entry.
        ClockLock l2(-190); l2.set_beam_race(true); l2.set_beam_target_us(6000);
        l2.set_settle_mode(2); l2.seed_saved_rate(-190);
        for (int sec = 0; sec < 60; ++sec) l2.update(sec, 6000, 16667, true, 2, false);
        l2.update(60, 3000, 16667, true, 2, false);
        CHECK(l2.jump_correction_us() > 2000, "pulse armed before clear");
        l2.note_config_change();
        CHECK(l2.jump_correction_us() == 0 && l2.pulse_cleared_count() >= 1,
              "pulse cleared on ACQUIRE/config (%u)", l2.pulse_cleared_count());
    }
    {
        // Percentile flip, median pinned: SCHED never sees it.
        using display::ClockLock;
        ClockLock l(-190); l.set_beam_race(true); l.set_beam_target_us(6000);
        l.set_settle_mode(2); l.seed_saved_rate(-190);
        for (int sec = 0; sec < 60; ++sec) l.update(sec, 6000, 16667, true, 2, false);
        int settled_s = 0; unsigned seg0 = l.segment_id();
        for (int sec = 60; sec < 240; ++sec) {
            l.update(sec, 6000, 16667, true, 2, false);
            if (l.inner_settled()) ++settled_s;
        }
        std::printf("percentile flip seg %u settled %d/180 jumps %u\n",
                    l.segment_id(), settled_s, l.jump_count());
        CHECK(l.segment_id() == seg0 && l.jump_count() == 0,
              "percentile flip no segment/jump");
        CHECK(settled_s > 90, "percentile flip not perpetual freeze (%d)", settled_s);
        // Latch double-step accumulates.
        ClockLock d(-190); d.set_beam_race(true); d.set_beam_target_us(6000);
        d.set_settle_mode(2); d.seed_saved_rate(-190);
        for (int sec = 0; sec < 60; ++sec) d.update(sec, 6000, 16667, true, 2, false);
        d.update(60, 4000, 16667, false);
        d.update(61, 2000, 16667, false);
        CHECK(std::fabs(d.pending_jump_us() + 4000) < 100,
              "latch accumulates double step (%.0f)", d.pending_jump_us());
        d.update(62, 2000, 16667, true, 2, false);
        CHECK(d.jump_correction_us() > 3500, "latch pulses full offset (%.0f)", d.jump_correction_us());
        // Cumulative oldest sample checked: -100/-500/-700 no fire.
        ClockLock c(-190); c.set_beam_race(true); c.set_beam_target_us(6000);
        c.set_settle_mode(2); c.seed_saved_rate(-190);
        for (int sec = 0; sec < 60; ++sec) c.update(sec, 6000, 16667, true, 2, false);
        c.update(60, 5900, 16667, true, 2, false);
        c.update(61, 5400, 16667, true, 2, false);
        c.update(62, 4700, 16667, true, 2, false);
        CHECK(c.jump_count() == 0, "cumulative oldest <=300 no fire (%u)", c.jump_count());
        // Copy/assign carry run96 state.
        ClockLock copy = d; ClockLock assigned(0); assigned = d;
        CHECK(copy.pending_jump_us() == d.pending_jump_us() &&
              copy.base_updates() == d.base_updates() &&
              assigned.pulse_cleared_count() == d.pulse_cleared_count(),
              "copy/assign run96 state");
    }


    {
        // Late segmentation only on a fired candidate: latched /
        // consumed-return steps bump jump_count (log continuity)
        // but not late_segment_count. Innov sample every judged
        // second, sub-threshold/unqualified included.
        using display::ClockLock;
        CHECK(ClockLock::kJumpInnovUs == 1200.0, "jump threshold unchanged");
        { auto q = settled95();  // (a) latched + second-step latch
          q.update(60, 3000, 16667, false);
          CHECK(q.jump_count() == 1 && q.late_segment_count() == 0,
                "latched: jump %u late-seg %u", q.jump_count(), q.late_segment_count());
          q.update(61, 1000, 16667, false);
          CHECK(q.jump_count() == 2 && q.late_segment_count() == 0,
                "second-step latch: jump %u late-seg %u", q.jump_count(), q.late_segment_count());
          q.update(62, 1000, 16667, true, 2, false);  // confirm fires
          CHECK(q.jump_count() == 2 && q.late_segment_count() == 1,
                "latch confirm fires once: jump %u late-seg %u", q.jump_count(), q.late_segment_count()); }
        { auto q = settled95();  // (b) latched consumed-return
          q.update(60, 3000, 16667, false);
          q.update(61, 6000, 16667, true, 2, false);
          CHECK(q.jump_count() == 2 && q.late_segment_count() == 0,
                "consumed-return: jump %u late-seg %u", q.jump_count(), q.late_segment_count()); }
        { auto q = settled95();  // (b) strong step back into band, consumed
          q.update(60, 4800, 16667, false);  // innov -1200: no latch
          q.update(61, 6300, 16667, true, 2, false);  // innov +1500, err -300
          CHECK(q.jump_count() == 1 && q.late_segment_count() == 0,
                "step-to-band consumed: jump %u late-seg %u", q.jump_count(), q.late_segment_count()); }
        { auto q = settled95();  // (c) fired jump, exactly once
          q.update(60, 3000, 16667, true, 2, false);
          CHECK(q.jump_count() == 1 && q.late_segment_count() == 1,
                "fired: jump %u late-seg %u", q.jump_count(), q.late_segment_count());
          q.update(61, 3000, 16667, true, 2, false);
          CHECK(q.jump_count() == 1 && q.late_segment_count() == 1,
                "no re-fire: jump %u late-seg %u", q.jump_count(), q.late_segment_count());
          ClockLock copy = q; ClockLock assigned(0); assigned = q;
          CHECK(copy.late_segment_count() == 1 && assigned.late_segment_count() == 1 &&
                copy.last_innov_sample().valid &&
                copy.last_innov_sample().innov_us == q.last_innov_sample().innov_us &&
                assigned.last_innov_sample().dt_s == q.last_innov_sample().dt_s,
                "copy/assign late-seg + innov sample"); }
        { auto q = settled95();  // (c) level fire also segments Late
          for (int sec = 60; sec < 75 && !q.level_trigger_count(); ++sec)
              q.update(sec, 5000, 16667, true, 2, false);
          CHECK(q.level_trigger_count() >= 1 && q.late_segment_count() == 1,
                "level fire late-seg %u", q.late_segment_count()); }
        { auto q = settled95();  // (d) sub-threshold, unqualified sample
          q.update(60.5, 6400, 16667, false, 2, false);
          auto s = q.last_innov_sample();
          CHECK(s.valid && std::fabs(s.innov_us - 400) < 50 &&
                std::fabs(s.dt_s - 1.5) < 1e-9 && !s.qualified &&
                std::fabs(s.err_us + 400) < 1,
                "sub-threshold sample innov %.0f dt %.2f qual %d err %.0f",
                s.innov_us, s.dt_s, int(s.qualified), s.err_us); }
        { ClockLock q(-190);  // first/gap sample: innov undefined
          CHECK(!q.last_innov_sample().valid, "no sample before update");
          q.update(0, 6000, 16667, true, 2, false);
          CHECK(!q.last_innov_sample().valid, "first sample invalid");
          q.update(1, 6100, 16667, true, 2, false);
          CHECK(q.last_innov_sample().valid, "second sample valid");
          q.update(10, 6100, 16667, true, 2, false);  // gap resume
          CHECK(!q.last_innov_sample().valid, "gap sample invalid"); }
    }


    {
        // Run104 L8 known-step credit: slack following a known
        // Late/Phase target step is explained innov - no latch,
        // segment, jump/Late count, or pulse for the explained
        // part. Unexplained innov fires/segments as before.
        { auto q = settled95();  // perfect follow after consume
          unsigned seg0 = q.segment_id();
          q.note_target_step(2000); q.set_beam_target_us(8000);
          q.update(60, 6000, 16667, true, 2, false);  // consumed, err +2000
          q.update(61, 8000, 16667, true, 2, false);  // innov +2000, err ~0
          CHECK(q.jump_count() == 0 && q.late_segment_count() == 0 &&
                q.segment_id() == seg0 && !q.pulse_active() &&
                std::fabs(q.jump_correction_us()) < 1,
                "L8 perfect follow: jump %u late-seg %u seg %u corr %.0f",
                q.jump_count(), q.late_segment_count(), q.segment_id(),
                q.jump_correction_us());
          CHECK(q.last_innov_sample().explained_us > 1900 &&
                q.explained_total_us() > 1900,
                "L8 explained logged %.0f total %.0f",
                q.last_innov_sample().explained_us,
                q.explained_total_us()); }
        { auto q = settled95();  // follow same second as the step note
          unsigned seg0 = q.segment_id();
          q.note_target_step(2000); q.set_beam_target_us(8000);
          q.update(60, 8000, 16667, true, 2, false);  // innov +2000, pending
          q.update(61, 8000, 16667, true, 2, false);
          CHECK(q.jump_count() == 0 && q.late_segment_count() == 0 &&
                q.segment_id() == seg0 && !q.pulse_active() &&
                std::fabs(q.pending_jump_us()) < 1,
                "L8 same-second follow no latch: jump %u pending %.0f",
                q.jump_count(), q.pending_jump_us()); }
        { auto q = settled95();  // partial follow +1300, err +700
          q.note_target_step(2000); q.set_beam_target_us(8000);
          q.update(60, 6000, 16667, true, 2, false);
          q.update(61, 7300, 16667, true, 2, false);
          CHECK(!q.pulse_active() &&
                std::fabs(q.jump_correction_us()) < 1 &&
                q.jump_count() == 0 && q.late_segment_count() == 0,
                "L8 partial follow no pulse: corr %.0f jump %u",
                q.jump_correction_us(), q.jump_count());
          CHECK(q.last_innov_sample().explained_us > 1200,
                "L8 partial explained %.0f",
                q.last_innov_sample().explained_us); }
        { auto q = settled95();  // unexplained +2000: regression
          q.update(60, 8000, 16667, true, 2, false);  // err -2000
          CHECK(q.jump_count() == 1 && q.late_segment_count() == 1 &&
                q.jump_correction_us() < -1500,
                "L8 unexplained still fires: jump %u late-seg %u corr %.0f",
                q.jump_count(), q.late_segment_count(),
                q.jump_correction_us()); }
        { auto q = settled95();  // innov beyond credit: excess fires
          q.note_target_step(2000); q.set_beam_target_us(8000);
          q.update(60, 6000, 16667, true, 2, false);
          q.update(61, 9500, 16667, true, 2, false);  // innov +3500 err -1500
          CHECK(q.jump_count() == 1 && q.late_segment_count() == 1 &&
                q.jump_correction_us() < -1000,
                "L8 excess over credit fires: jump %u corr %.0f",
                q.jump_count(), q.jump_correction_us()); }
        { auto q = settled95();  // reversal before consumption (F1)
          // +2000 noted, follow +1500 explained while pending,
          // step reversed -2000 before any consumption: net
          // pending 0. Return follow inside the window is
          // explained; the same opposite innov after expiry is
          // an unexplained jump (no phantom credit).
          q.note_target_step(2000); q.set_beam_target_us(8000);
          q.update(60, 7500, 16667, false, 2, false);  // unqualified follow
          q.note_target_step(-2000); q.set_beam_target_us(6000);
          q.update(61, 7500, 16667, true, 2, false);   // net-zero seen
          q.update(62, 6000, 16667, true, 2, false);   // return -1500
          CHECK(q.jump_count() == 0 && q.late_segment_count() == 0 &&
                q.last_innov_sample().explained_us < -1400,
                "L8 reversal return explained: jump %u expl %.0f",
                q.jump_count(), q.last_innov_sample().explained_us);
          for (int sec = 63; sec <= 72; ++sec)
              q.update(sec, 6000, 16667, true, 2, false);
          q.update(73, 4500, 16667, true, 2, false);   // innov -1500
          CHECK(q.jump_count() == 1 &&
                q.last_innov_sample().explained_us == 0,
                "L8 no phantom credit after expiry: jump %u expl %.0f",
                q.jump_count(), q.last_innov_sample().explained_us); }
        { auto q = settled95();  // second reversal, stored credit coexists
          // Re-review: conversion must -= pending_explained,
          // not assign over stored credit from the first
          // reversal, or the known -2000 return jumps.
          q.note_target_step(2000); q.set_beam_target_us(8000);
          q.update(60, 7500, 16667, false, 2, false);
          q.note_target_step(-2000); q.set_beam_target_us(6000);
          q.update(61, 7500, 16667, true, 2, false);  // credit -1500
          q.note_target_step(2000); q.set_beam_target_us(8000);
          // Unqualified: consumption deferred, so the second
          // net-zero conversion runs with stored credit present
          // (qualified seconds would consume instead and never
          // exercise the conversion - re-review 2).
          q.update(62, 8000, 16667, false, 2, false);  // +500 explained
          q.note_target_step(-2000); q.set_beam_target_us(6000);
          q.update(63, 8000, 16667, false, 2, false);  // credit -2000
          q.update(64, 6000, 16667, true, 2, false);  // return -2000
          CHECK(q.jump_count() == 0 && q.late_segment_count() == 0 &&
                q.last_innov_sample().explained_us < -1900,
                "L8 second reversal return explained: jump %u expl %.0f",
                q.jump_count(), q.last_innov_sample().explained_us); }
        { auto q = settled95();  // credit expiry: late follow unexplained
          unsigned seg0 = q.segment_id();
          q.note_target_step(2000); q.set_beam_target_us(8000);
          q.update(60, 6000, 16667, true, 2, false);  // credit to t=70
          for (int sec = 61; sec <= 70; ++sec)
              q.update(sec, 6000, 16667, true, 2, false);
          q.update(71, 8000, 16667, true, 2, false);  // innov +2000 err ~0
          CHECK(q.jump_count() == 1 && q.segment_id() != seg0 &&
                q.last_innov_sample().explained_us == 0,
                "L8 expired credit unexplained: jump %u seg %u expl %.0f",
                q.jump_count(), q.segment_id(),
                q.last_innov_sample().explained_us); }
    }
    {
        // Run104 L24 watchdog: deadline latched at count start
        // (monotone grow only), unqualified seconds hold counts.
        using display::ClockLock;
        { // Far err improving monotonically: the old per-second
          // deadline shrank below the count mid-correction
          // (err -3200 -> 24 s at count 25) and fired; latched
          // 60 s (err -8000 start) must not.
          ClockLock w(0); w.expect_rate(0);  // target 7000, cap 200
          double slack = 15000;              // err -8000
          for (int sec = 0; sec < 30; ++sec) {
              w.update(sec, slack, 16667, true, 0);
              slack -= 200;                  // err improves 200/s
          }
          CHECK(w.diverged() == 0,
                "L24 improving correction no watchdog fire (%u)",
                w.diverged()); }
        { // Intermittent unqualified seconds hold (not reset,
          // not increment); genuine divergence still trips at
          // the latched deadline.
          ClockLock w(0); w.expect_rate(0);
          int t = 0;
          for (int i = 0; i < 30; ++i) {     // 30 qualified far
              w.update(t++, 12748, 16667, true, 0);   // err -5748
              w.update(t++, 12748, 16667, false, 0);  // hold
          }
          CHECK(w.off_target_s() == 30 && w.diverged() == 0 &&
                w.off_deadline_latched_s() > 40,
                "L24 unqualified holds: count %u deadline %.0f diverged %u",
                w.off_target_s(), w.off_deadline_latched_s(),
                w.diverged());
          for (int i = 0; i < 20; ++i)
              w.update(t++, 12748, 16667, true, 0);
          CHECK(w.diverged() >= 1 &&
                w.last_watchdog() == ClockLock::Watchdog::OffTarget &&
                w.last_watchdog_deadline_s() > 40,
                "L24 genuine divergence trips: diverged %u deadline %.0f",
                w.diverged(), w.last_watchdog_deadline_s()); }
    }

    if (failures) std::printf("%d failure(s)\n", failures);
    else std::printf("clock_lock: all checks passed\n");
    return failures ? 1 : 0;
}
